// ENGMODEL-OWNER-UNIT: FU-SHARC
//! SHARC+ execution hooks of [`Sharc`] (a child module of `exec`, so it sees the core's
//! internals). Called only when the target switch selects a SHARC+ core ([`Sharc::set_cpu`]);
//! the ADSP-2146x paths never reach them. The stall model's hooks are in `plus::exec_timing`.
//!
//! What is modelled (PRM rev 1.5): the instruction forms of the SHARC+ (sharc-isa
//! `target::decode`), 64-bit float computes (`plus::dp_exec`), byte-space data moves with
//! address scaling and the `(bw)`/`(sw)`/`(bwse)`/`(swse)` modifiers (PRM 6-9..6-12, Table 6-2),
//! SIMD and long-word accesses in byte space, 40-bit (extended-precision) normal-word accesses
//! in byte space (table 6-3: the 48-bit location of the byte address's normal word), bit-reversed
//! byte-space accesses of I0/I8 (table 6-2: the address is reversed after the space test, the
//! modifier and length scale down), B2W/W2B (table 6-4), MODIFY `(sw)`/`(nw)` scaling (table
//! 6-2), the ILAD interrupt for the accesses of table 6-12, system MMRs in byte space
//! (`plus_sys`), the core MMR CMMR_SYSCTL (`plus_sys`), SYNC, exclusive accesses as plain ones.
//! Not modelled, reported once each (`CoreSide::report`): the unaligned-access interrupt IICDI
//! (table 6-13), sub-word (`(bw)`/`(sw)`) accesses in byte space to a 40-bit block (table 6-3
//! rows 3-6).

use super::*;
use crate::core::DagStep;
use crate::plus::bytes::{self, Lane, Size};
use crate::plus::{dp_exec, ext, sysmem, PlusState};
use sharc_isa::target::{self, Cpu, Ext, MemMod, PlusOp, Scale, SubWord};

/// A data move of the current instruction (`Sharc::do_move`'s operands).
#[derive(Clone, Copy)]
pub(super) struct PlusMove<'a> {
    pub mv: &'a Move,
    /// The move's condition holds in PEx, in PEy.
    pub ex: bool,
    pub ey: bool,
    pub simd: bool,
}

/// Where a move's results go.
pub(super) struct MoveOut<'a> {
    pub regw: &'a mut Small<RegW, 8>,
    pub dag_upd: &'a mut Small<(usize, u32), 4>,
}

/// The address operands of a move.
#[derive(Clone, Copy)]
struct PlusAddr {
    /// Index register value (or the absolute address).
    base: u32,
    modv: u32,
    post: bool,
    ireg: Option<u8>,
}

impl PlusAddr {
    // TRLC-LINKS: REQ-SIM-002
    fn of(c: &Core, mv: &Move) -> PlusAddr {
        let ix = |i: u8| c.dag.i[i as usize & 15];
        let md = |m: u8| c.dag.m[m as usize & 15];
        let (base, modv, post, ireg) = match mv.addr {
            Addr::Post { i, m } => (ix(i), md(m), true, Some(i)),
            Addr::Pre { i, m } => (ix(i), md(m), false, Some(i)),
            Addr::PostImm { i, imm } => (ix(i), imm.cast_unsigned(), true, Some(i)),
            Addr::PreImm { i, imm } => (ix(i), imm.cast_unsigned(), false, Some(i)),
            Addr::Abs(a) => (a, 0, false, None),
        };
        PlusAddr {
            base,
            modv,
            post,
            ireg,
        }
    }
}

/// A byte-space access (PRM table 6-2).
struct ByteAcc<'a> {
    mv: &'a Move,
    a: PlusAddr,
    size: Size,
    se: bool,
    ex: bool,
    /// SIMD with the condition true in PEy: PEy accesses the next location (PRM 7-4 item 5).
    pey: bool,
    /// Bit-reverse addressing of I0 (MODE1.BR0) or I8 (BR8).
    bitrev: bool,
    /// A 40-bit (extended-precision) access: PX, or a data register with IMDW (table 6-3).
    wide: bool,
}

impl ByteAcc<'_> {
    // TRLC-LINKS: REQ-SIM-002, REQ-SIM-103
    /// A value in bytes from one in units of the access size: scaled up, or down for a
    /// bit-reversed access ("the scaling of the offset for bit-reverse addressing is in the
    /// opposite direction", PRM 6-10).
    fn scale(&self, v: u32) -> u32 {
        if self.bitrev {
            v.wrapping_shr(self.size.shift())
        } else {
            v.wrapping_shl(self.size.shift())
        }
    }
    // TRLC-LINKS: REQ-SIM-002, REQ-SIM-103
    /// The byte address accessed (pre-modify adds the scaled modifier first; a bit-reversed
    /// access reverses the result).
    fn lane(&self) -> Lane {
        let addr = if self.a.post {
            self.a.base
        } else {
            self.a.base.wrapping_add(self.scale(self.a.modv))
        };
        Lane {
            addr: if self.bitrev {
                Core::bitrev(addr)
            } else {
                addr
            },
            size: self.size,
        }
    }
}

// TRLC-LINKS: REQ-SIM-002
fn size_of(mm: MemMod, lw: bool) -> Size {
    match (mm.sub, lw) {
        (Some(SubWord::Byte), _) => Size::Byte,
        (Some(SubWord::Short), _) => Size::Short,
        (None, true) => Size::Long,
        (None, false) => Size::Word,
    }
}

/// One register's part of a byte-space move.
struct LaneAcc<'a> {
    acc: &'a ByteAcc<'a>,
    lane: Lane,
    reg: MoveReg,
}

/// The normal words (one to three) a byte-space lane spans.
#[derive(Clone, Copy, Default)]
struct Span {
    words: [u32; 3],
    n: usize,
}

/// The operands of a B2W/W2B.
struct PointerConv {
    breg: bool,
    to_byte: bool,
    src: usize,
    dst: usize,
}

impl Sharc {
    // TRLC-LINKS: REQ-SIM-008
    /// Select the processor the core models via [`sharc_chip::Chip`].
    /// Classic 5-stage cores run all tiers; SHARC+ runs in the reference interpreter tier.
    pub fn set_chip(&mut self, chip: sharc_chip::Chip) {
        let plus = chip.is_plus();
        if self.core.chip != chip {
            self.flush_code();
            self.core.icache = Default::default();
        }
        self.core.chip = chip;
        self.side.mem.chip = chip;
        self.plus = plus.then(|| Box::new(PlusState::new(Cpu::Adsp2156x)));
        if plus {
            self.slow_only = true;
            self.jit = false;
            if self.side.ext.is_none() {
                self.side.ext = Some(Box::new(sysmem::SysMem::default()));
            }
        }
        self.cache.clear();
        self.dcache.iter_mut().for_each(|e| *e = None);
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The processor the core models.
    #[inline]
    pub fn chip(&self) -> sharc_chip::Chip {
        self.core.chip
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Select the processor from a toolchain [`Cpu`]. Resolves via the ELF family code so this
    /// works identically with both the 2-variant and 4-variant `sharc-isa` `Cpu` enums.
    pub fn set_cpu(&mut self, cpu: Cpu) {
        let chip = sharc_chip::Chip::from_elf_flags(cpu.elf_family())
            .unwrap_or(sharc_chip::Chip::Adsp21469);
        self.set_chip(chip);
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The toolchain [`Cpu`] corresponding to the selected chip.
    pub fn cpu(&self) -> Cpu {
        Cpu::from_elf_flags(self.core.chip.spec().elf_family).unwrap_or_else(|| {
            if self.core.chip.is_plus() {
                Cpu::Adsp2156x
            } else {
                Cpu::Adsp2146x
            }
        })
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Decode for a SHARC+ core: the instruction and its SHARC+ parts (kept for `exec`).
    pub(super) fn decode_plus(&mut self, w: u64, visa: bool) -> Option<Insn> {
        let p = self.plus.as_mut()?;
        let space = if visa {
            sharc_isa::Space::Visa
        } else {
            sharc_isa::Space::Isa
        };
        let t = target::decode(w, space, p.cpu).ok();
        p.ext = t.map_or(Ext::default(), |t| t.ext);
        p.dp = t.and_then(|t| t.dp());
        t.map(|t| t.insn)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The 64-bit float part of the current instruction's compute on one PE, added to the
    /// writes of the rest (PRM table 3-13).
    pub(super) fn plus_compute(&self, pe: usize, w: &mut PeWrites, mode: Mode) {
        if let Some(op) = self.plus.as_ref().and_then(|p| p.dp) {
            let c = dp_exec::Ctx {
                pe: &self.core.pe[pe],
                op,
                mode,
            };
            dp_exec::exec(&c, w);
        }
    }

    // TRLC-LINKS: REQ-SIM-002, REQ-SIM-103
    /// A data move that needs byte-space handling on a SHARC+ core; `None` for a plain
    /// word-space move (the common path then performs it) and on the ADSP-2146x. The space is
    /// tested on the index after any bit reversal (PRM 6-10).
    pub(super) fn plus_move(
        &mut self,
        pm: PlusMove,
        out: &mut MoveOut,
        bus: &mut dyn SharcBus,
    ) -> Option<Result<(), MemErr>> {
        let mm = self.plus.as_ref()?.ext.mem;
        let a = PlusAddr::of(&self.core, pm.mv);
        let at = self.move_address(pm.mv);
        if at.0 == ext::SYSCTL && !self.in_byte_space(a) {
            self.sysctl_move(&pm, at, out);
            return Some(Ok(()));
        }
        if ext::is_cmmr(a.base) {
            return Some(self.cmmr_move(&pm, out));
        }
        self.note_exclusive(mm);
        if !self.in_byte_space(a) {
            return self.word_space_move(&pm, a, mm);
        }
        let acc = self.byte_acc(&pm, a, mm);
        if self.skip_imdw_subword(mm, &acc) {
            return Some(Ok(()));
        }
        self.charge_byte(&acc);
        Some(self.byte_move(&acc, out, bus))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// 40-bit `(bw)`/`(sw)` access in byte space (PRM table 6-3): not modelled.
    fn skip_imdw_subword(&mut self, mm: MemMod, acc: &ByteAcc) -> bool {
        if !(mm.sub.is_some() && self.imdw_byte(acc.lane().addr)) {
            return false;
        }
        if acc.ex || acc.pey {
            self.side.report(
                "40-bit (bw)/(sw) access in byte space (PRM table 6-3): not modelled".into(),
            );
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Exclusive accesses are plain ones on the ADSP-2156x (reported).
    fn note_exclusive(&mut self, mm: MemMod) {
        if mm.ex {
            self.side.report(
                "exclusive access on an ADSP-2156x core (PRM 9-4: semaphores on ADSP-SC57x/SC58x/\
                 SC59x only): performed as a plain access"
                    .into(),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-002, REQ-SIM-103
    /// Whether the move's index is in byte space, tested after any bit reversal (PRM 6-10).
    fn in_byte_space(&self, a: PlusAddr) -> bool {
        let probe = if self.bitrev_on(a.ireg) {
            Core::bitrev(a.base)
        } else {
            a.base
        };
        bytes::is_byte(probe)
    }

    // TRLC-LINKS: REQ-SIM-002, REQ-SIM-103
    /// The byte-space access of a move (PRM table 6-2).
    fn byte_acc<'a>(&self, pm: &PlusMove<'a>, a: PlusAddr, mm: MemMod) -> ByteAcc<'a> {
        let size = size_of(mm, pm.mv.lw);
        let mut acc = ByteAcc {
            mv: pm.mv,
            a,
            size,
            se: mm.se,
            ex: pm.ex,
            // long words override SIMD (as in the other spaces, table 6-13 note 2)
            pey: pm.simd && pm.ey && size != Size::Long,
            bitrev: self.bitrev_on(a.ireg),
            wide: false,
        };
        let at = acc.lane().addr;
        acc.wide = size == Size::Word && self.wide_reg(pm.mv, a.base, at);
        // "SIMD accesses to bank with the IMDW bit set results only in the explicit access
        // occurring irrespective of the size of the access" (PRM 7-8 item 6). A sub-word one is
        // left to `plus_move`, which reports it
        acc.pey &= mm.sub.is_some() || !self.imdw_byte(at);
        acc
    }

    // TRLC-LINKS: REQ-SIM-106, REQ-SIM-104
    /// A move outside byte space: its time outside L1, and ILAD for the accesses PRM table 6-12
    /// makes illegal there (`(bw)`/`(sw)` anywhere, `(lw)` in short-word space); the access
    /// "ignores the size information" (PRM 6-10) and the common path performs it.
    fn word_space_move(
        &mut self,
        pm: &PlusMove,
        a: PlusAddr,
        mm: MemMod,
    ) -> Option<Result<(), MemErr>> {
        if !pm.ex {
            return None;
        }
        let eff = if a.post {
            a.base
        } else {
            a.base.wrapping_add(a.modv)
        };
        self.charge_data(pm.mv, eff);
        let short_space = mem::space(eff) == Space::Sw;
        if mm.sub.is_some() || (pm.mv.lw && short_space) {
            self.raise_ilad();
        }
        None
    }

    // TRLC-LINKS: REQ-SIM-103
    /// Whether byte address `a` lies in an L1 block with IMDW (the block of its normal word).
    fn imdw_byte(&self, a: u32) -> bool {
        bytes::word_of(a).is_some_and(|(w, _)| self.imdw_nw(w))
    }

    // TRLC-LINKS: REQ-SIM-103
    /// Whether `w` is a normal-word address in an L1 block with IMDW.
    fn imdw_nw(&self, w: u32) -> bool {
        mem::space(w) == Space::Nw && self.core.imdw(w)
    }

    // TRLC-LINKS: REQ-SIM-103
    /// Whether a SIMD access at `addr` of a SHARC+ core makes no implicit access: a normal
    /// word in a block with IMDW, whatever the register (PRM 6-22).
    pub(super) fn plus_explicit_only(&self, addr: u32) -> bool {
        self.plus.is_some() && self.imdw_nw(addr)
    }

    // TRLC-LINKS: REQ-SIM-103
    /// Whether the move's register makes a normal-word access 40-bit: PX (index `base`), or a
    /// data register in a block with IMDW (the block of the byte address `at` accessed).
    fn wide_reg(&self, mv: &Move, base: u32, at: u32) -> bool {
        let MoveReg::Reg(u) = mv.reg else {
            return false;
        };
        let byte = if u == Ureg::PX { base } else { at };
        let w = bytes::word_of(byte).map_or(0, |w| w.0);
        self.core.width_for(Some(u), w, false) == Width::W48
    }

    // TRLC-LINKS: REQ-SIM-100, REQ-SIM-104
    /// The time outside L1 of an executed byte-space access.
    fn charge_byte(&mut self, acc: &ByteAcc) {
        if !acc.ex {
            return;
        }
        if let Some((w, _)) = bytes::word_of(acc.lane().addr) {
            self.charge_data(acc.mv, w);
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A move to or from a core MMR other than CMMR_SYSCTL (`plus::ext`): SHBTB_CFG and
    /// SHL1C_CFG are kept, others read 0 (reported).
    fn cmmr_move(&mut self, pm: &PlusMove, out: &mut MoveOut) -> Result<(), MemErr> {
        let a = PlusAddr::of(&self.core, pm.mv).base;
        if !pm.ex {
            return Ok(());
        }
        let known = matches!(a, ext::SHL1C_CFG | ext::SHBTB_CFG | ext::SHDBG_SECI_ID);
        if !known {
            self.side
                .report(format!("core MMR {a:#x}: not modelled (reads 0)"));
        }
        if pm.mv.write {
            let v = self.store32(pm.mv.reg);
            self.set_cmmr(a, v);
        } else if let MoveReg::Reg(u) = pm.mv.reg {
            let v = self.cmmr_value(a);
            out.regw.push_load(self.load_value(u, Width::W32, v as u64));
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The 32 bits a move of `r` stores.
    pub(super) fn store32(&self, r: MoveReg) -> u32 {
        self.store_value(r, Width::W32) as u32
    }

    // TRLC-LINKS: REQ-SIM-002, REQ-SIM-105
    /// A modelled CMMR's value (0 for the others).
    fn cmmr_value(&mut self, a: u32) -> u32 {
        match a {
            ext::SHDBG_SECI_ID => self.seci_id(false),
            ext::SHL1C_CFG => self.plus.as_ref().map_or(0, |p| p.shl1c_cfg),
            ext::SHBTB_CFG => self.plus.as_ref().map_or(0, |p| p.shbtb_cfg),
            _ => 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Write a modelled CMMR.
    fn set_cmmr(&mut self, a: u32, v: u32) {
        if a == ext::SHDBG_SECI_ID {
            self.seci_id(true);
            return;
        }
        if let Some(p) = self.plus.as_mut() {
            match a {
                ext::SHL1C_CFG => p.shl1c_cfg = v,
                ext::SHBTB_CFG => p.shbtb_cfg = v,
                _ => return,
            }
        }
        self.apply_btb_cfg();
        self.apply_cache_cfg();
    }

    // TRLC-LINKS: REQ-SIM-002
    /// SHBTB_CFG.DIS and INVAL (PRM table 31-2).
    fn apply_btb_cfg(&mut self) {
        if let Some(p) = self.plus.as_mut() {
            let cfg = p.shbtb_cfg;
            if cfg & ext::BTB_INVAL != 0 {
                p.btb = sharc_isa::btb::Btb::new(&sharc_isa::machine::SharcPlus);
            }
            p.btb.enabled = cfg & ext::BTB_DIS == 0;
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Bit-reverse addressing of the index register (MODE1.BR0/BR8).
    fn bitrev_on(&self, ireg: Option<u8>) -> bool {
        let m1 = self.core.eff_mode1();
        match ireg {
            Some(0) => m1 & M1::BR0 != 0,
            Some(8) => m1 & M1::BR8 != 0,
            _ => false,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A byte, short or normal-word move at a byte address (PRM table 6-2): the post- or
    /// pre-modifier and the circular buffer length count units of the access size.
    fn byte_move(
        &mut self,
        acc: &ByteAcc,
        out: &mut MoveOut,
        bus: &mut dyn SharcBus,
    ) -> Result<(), MemErr> {
        let lane = acc.lane();
        if !Self::lane_ok(lane, acc.pey) {
            self.side.report(format!(
                "{:?} access at byte address {:#x}: unaligned or outside the byte space (PRM \
                 table 6-13): interrupt not modelled; access ignored",
                lane.size, lane.addr
            ));
        } else if acc.ex || acc.pey {
            self.byte_access(acc, out.regw, bus)?;
        }
        if let (true, Some(i)) = (acc.a.post && acc.ex, acc.a.ireg) {
            let i = i as usize & 15;
            let step = DagStep {
                m: acc.scale(acc.a.modv),
                l: acc.scale(self.core.dag.l[i]),
                force_circ: false,
            };
            out.dag_upd.push((i, self.core.dag_step(i, step)));
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The access lies in the byte space and meets the alignment of PRM table 6-13.
    fn lane_ok(lane: Lane, simd: bool) -> bool {
        let last = lane.addr + lane.size.bytes() - 1;
        bytes::is_byte(lane.addr) && bytes::is_byte(last) && lane.aligned(simd)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The memory side of a byte-space move: PEx at the address, in SIMD PEy at the next
    /// location with the complementary register (PRM 7-4 item 5, 7-5).
    fn byte_access(
        &mut self,
        acc: &ByteAcc,
        regw: &mut Small<RegW, 8>,
        bus: &mut dyn SharcBus,
    ) -> Result<(), MemErr> {
        let lane = acc.lane();
        if acc.ex {
            let la = LaneAcc {
                acc,
                lane,
                reg: acc.mv.reg,
            };
            self.lane_access(&la, regw, bus)?;
        }
        let comp = match acc.mv.reg {
            MoveReg::Reg(u) => u
                .complement()
                .or_else(|| (acc.mv.write && u.is_dag()).then_some(u))
                .map(MoveReg::Reg),
            imm => Some(imm),
        };
        if let (true, Some(r)) = (acc.pey, comp) {
            let next = Lane {
                addr: lane.addr + lane.size.bytes(),
                ..lane
            };
            let la = LaneAcc {
                acc,
                lane: next,
                reg: r,
            };
            self.lane_access(&la, regw, bus)?;
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-002, REQ-SIM-103, REQ-SIM-105
    /// One register's access to `lane`: a system MMR, a 40-bit word, or the bytes of the normal
    /// words it spans.
    fn lane_access(
        &mut self,
        la: &LaneAcc,
        regw: &mut Small<RegW, 8>,
        bus: &mut dyn SharcBus,
    ) -> Result<(), MemErr> {
        if bytes::is_smmr(la.lane.addr) {
            self.smmr_lane(la, regw);
            return Ok(());
        }
        if la.acc.wide {
            return self.wide_access(la, regw, bus);
        }
        self.sub_word_access(la, regw, bus)
    }

    // TRLC-LINKS: REQ-SIM-002, REQ-SIM-104
    /// The normal words a lane spans, through the word alias of its bytes (L1, L2, DMC0);
    /// `None` (reported) for bytes without one.
    fn lane_words(&mut self, lane: Lane) -> Option<Span> {
        let mut out = Span::default();
        for k in lane.words() {
            let Some((w, _)) = bytes::word_of(k << 2) else {
                self.side.report(format!(
                    "byte address {:#x}: DMC0 bytes without a normal-word alias (DS-2156x table \
                     6): not modelled; access ignored",
                    lane.addr
                ));
                return None;
            };
            out.words[out.n] = w;
            out.n += 1;
        }
        Some(out)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A byte, short, normal or long-word access: the words read, the lane extracted or
    /// inserted, the words written back.
    fn sub_word_access(
        &mut self,
        la: &LaneAcc,
        regw: &mut Small<RegW, 8>,
        bus: &mut dyn SharcBus,
    ) -> Result<(), MemErr> {
        let (acc, lane, reg) = (la.acc, la.lane, la.reg);
        let Some(span) = self.lane_words(lane) else {
            return Ok(());
        };
        let w = if lane.size == Size::Long {
            Width::W64
        } else {
            Width::W32
        };
        let mut words = [0u32; 3];
        let n = span.n;
        for (k, &a) in span.words[..n].iter().enumerate() {
            let x = Xfer {
                addr: a,
                w: Width::W32,
            };
            words[k] = self.core.mem_read(x, &mut self.side, bus)? as u32;
        }
        if !acc.mv.write {
            if let MoveReg::Reg(u) = reg {
                regw.push_load(self.load_value(u, w, lane.extract(&words[..n], acc.se)));
            }
            return Ok(());
        }
        let v = self.store_value(reg, w);
        lane.insert(&mut words[..n], v);
        for (k, &a) in span.words[..n].iter().enumerate() {
            let m = MemWrite {
                addr: a,
                w: Width::W32,
                v: words[k] as u64,
            };
            self.core.mem_write(m, &mut self.side, bus)?;
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-103
    /// A 40-bit access in byte space (PRM table 6-3): the 48-bit location of normal word `w`
    /// (the byte address's word alias), as an extended-precision access at `w` in word space.
    /// The byte address must be on a normal-word boundary.
    fn wide_access(
        &mut self,
        la: &LaneAcc,
        regw: &mut Small<RegW, 8>,
        bus: &mut dyn SharcBus,
    ) -> Result<(), MemErr> {
        let Some(span) = self.lane_words(la.lane) else {
            return Ok(());
        };
        let w = span.words[0];
        if la.lane.addr & 3 != 0 {
            self.side.report(format!(
                "40-bit access at byte address {:#x} off a normal-word boundary (PRM table \
                 6-3): not modelled; access ignored",
                la.lane.addr
            ));
            return Ok(());
        }
        if la.acc.mv.write {
            let v = self.store_value(la.reg, Width::W48);
            let m = MemWrite {
                addr: w,
                w: Width::W48,
                v,
            };
            return self.core.mem_write(m, &mut self.side, bus);
        }
        if let MoveReg::Reg(u) = la.reg {
            let x = Xfer {
                addr: w,
                w: Width::W48,
            };
            let v = self.core.mem_read(x, &mut self.side, bus)?;
            regw.push_load(self.load_value(u, Width::W48, v));
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-104, REQ-SIM-105
    /// A move to or from a system MMR: 32-bit words on a word boundary (HWR register lists);
    /// other sizes are reported and ignored.
    fn smmr_lane(&mut self, la: &LaneAcc, regw: &mut Small<RegW, 8>) {
        let a = la.lane.addr;
        if la.lane.size != Size::Word || a & 3 != 0 || la.acc.wide {
            self.side.report(format!(
                "{:?} access to system MMR {a:#x}: only aligned 32-bit words are modelled",
                la.lane.size
            ));
            return;
        }
        if la.acc.mv.write {
            let v = self.store_value(la.reg, Width::W32) as u32;
            self.smmr_write(a, v);
        } else if let MoveReg::Reg(u) = la.reg {
            let v = self.smmr_read(a);
            regw.push_load(self.load_value(u, Width::W32, v as u64));
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The scaling shift of a MODIFY of the current instruction with `(sw)`/`(nw)` whose
    /// source index `is` holds a byte address (PRM table 6-2); 0 without scaling. An illegal
    /// one (table 6-12) raises ILAD and modifies unscaled.
    pub(super) fn plus_modify_shift(&mut self, is: usize) -> u32 {
        let Some(PlusOp::Scale(sc)) = self.plus.as_ref().map(|p| p.ext.op) else {
            return 0;
        };
        let i = self.core.dag.i[is];
        let long_or_short = matches!(mem::space(i), Space::Lw | Space::Sw);
        match (sc, bytes::is_byte(i)) {
            (Scale::Short, true) => 1,
            (Scale::Normal, true) => 2,
            (Scale::Normal, false) if !long_or_short => 0,
            _ => {
                // PRM table 6-12: (sw) outside byte space, (nw) in long- or short-word space
                self.raise_ilad();
                0
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The SHARC+ operations of the current instruction that act after its moves: the AZ of
    /// an exclusive access, B2W/W2B. SYNC orders memory accesses, which a single core of this
    /// model performs in program order: no effect.
    pub(super) fn plus_after(&mut self, ex: bool) {
        let Some(p) = self.plus.as_ref().filter(|_| ex) else {
            return;
        };
        let (excl, op) = (p.ext.mem.ex, p.ext.op);
        if excl {
            // a successful exclusive access sets AZ (PRM table 4-20: "ALU = 0 or exclusive
            // access successful: AZ = 1"); a single core's exclusive access always succeeds
            self.core.pe[0].astat |= A::AZ;
        }
        if let PlusOp::Conv {
            breg,
            to_byte,
            src,
            dst,
        } = op
        {
            self.convert_pointer(PointerConv {
                breg,
                to_byte,
                src: src as usize & 15,
                dst: dst as usize & 15,
            });
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// B2W/W2B (PRM table 6-4); on a B register the I register is not updated.
    fn convert_pointer(&mut self, c: PointerConv) {
        let class = if c.breg { 3 } else { 0 };
        let regs = if c.breg {
            &mut self.core.dag.b
        } else {
            &mut self.core.dag.i
        };
        let (r, illegal) = converted(regs[c.src], c.to_byte);
        regs[c.dst] = r;
        self.core.dag_written[0][class] |= 1 << c.dst;
        if illegal {
            self.raise_ilad();
        }
    }
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-106
/// The result of B2W (`to_byte` false) or W2B of pointer `v` (PRM table 6-4) and whether it is
/// illegal (table 6-12: either in long- or short-word space, B2W of a byte address without a
/// word equivalent). A word pointer's B2W and a byte pointer's W2B, and an illegal conversion,
/// keep the value.
fn converted(v: u32, to_byte: bool) -> (u32, bool) {
    if bytes::is_byte(v) {
        return match (to_byte, bytes::b2w(v)) {
            (true, _) => (v, false),
            (false, Some(w)) => (w, false),
            (false, None) => (v, true),
        };
    }
    if matches!(mem::space(v), Space::Lw | Space::Sw) {
        return (v, true);
    }
    let r = if to_byte { bytes::w2b(v) } else { None };
    (r.unwrap_or(v), false)
}
