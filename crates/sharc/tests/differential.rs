// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Differential tests of the fast tiers (predecoded blocks, JIT) against the reference
//! interpreter (`slow_only`): random programs of random instruction words (filtered to ones that
//! keep running inside the test's memory windows), counter and arithmetic DO loops, run in random
//! chunks; the complete core state, cycle count and data buffers must agree at every chunk
//! boundary, and the whole internal and external memory at the end. The `wild` programs also
//! switch circular buffering off and on (with the length registers left set), step by large
//! modifiers, run the core timer with its interrupt, access external data and write their own
//! code.
mod common;

use common::*;
use sharc::{NullBus, Sharc, Ureg};
use sharc_isa::insn::BitOp;
use sharc_isa::{decode, Addr, Cond, FormId, Insn, Kind, Move, MoveReg, Op, Space};

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }
    /// `below(n)` as the integer type it is used as (`n` fits that type).
    fn pick<T: TryFrom<u64>>(&mut self, n: u64) -> T
    where
        T::Error: std::fmt::Debug,
    {
        T::try_from(self.below(n)).expect("below(n) fits the type of n")
    }
    /// A random index of `0..n`.
    fn index(&mut self, n: usize) -> usize {
        usize::try_from(self.below(n as u64)).expect("below a usize")
    }
    /// A random word of `0..n`.
    fn word(&mut self, n: u32) -> u32 {
        u32::try_from(self.below(u64::from(n))).expect("below a u32")
    }
    /// A random count of `0..n`.
    fn count(&mut self, n: u16) -> u16 {
        u16::try_from(self.below(u64::from(n))).expect("below a u16")
    }
    /// A random register or condition number of `0..n`.
    fn number(&mut self, n: u8) -> u8 {
        u8::try_from(self.below(u64::from(n))).expect("below a u8")
    }
}

/// Circular buffer of index register `k`: (base, length). DAG1 and DAG2 registers are spread
/// over blocks 1 and 2 so that the same-block conflict occurs.
fn buffer(k: u8) -> (u32, u32) {
    let blk1 = 0xB_2000 + 0x40;
    let blk2 = 0xC_0000 + 0x40;
    // I3's buffer is in block 0, where internal code is fetched from (fetch block conflicts)
    let blk0 = 0x9_C000 + 0x40;
    let base = if k == 3 {
        blk0
    } else if (k & 4 == 0) == (k < 8) {
        blk1
    } else {
        blk2
    };
    (base + u32::from(k) * 0x100, 64)
}
const MAX_M: i32 = 8;

/// An instruction word and its size in address units (1 for ISA, parcels for VISA).
type Code = (u64, u32);

thread_local! {
    /// Encode for VISA code (short forms possible) instead of ISA.
    static VISA: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}
fn space() -> Space {
    if VISA.with(|v| v.get()) {
        Space::Visa
    } else {
        Space::Isa
    }
}
/// A slot for a 48-bit instruction encoded later (one word in ISA, three parcels in VISA).
fn placeholder() -> Code {
    (0, if space() == Space::Visa { 3 } else { 1 })
}

/// A 48-bit word as code of the current space.
fn code(w: u64) -> Code {
    match space() {
        Space::Isa => (w, 1),
        Space::Visa => (w, decode(w, Space::Visa).map_or(3, |i| i.size() as u32)),
    }
}

/// A random instruction the test can run: compute, data moves through the DAGs, immediate loads,
/// register transfers, modifies; any condition.
fn random_insn(r: &mut Rng) -> Code {
    random_insn_k(r, false)
}

/// `dsp`: unconditional, no DAG register loads (the loop-body shapes of DSP code).
fn random_insn_k(r: &mut Rng, dsp: bool) -> Code {
    loop {
        if let Some(c) = try_insn(r, dsp) {
            return c;
        }
    }
}

/// One random instruction word, kept when the test can run it (else None: draw again).
fn try_insn(r: &mut Rng, dsp: bool) -> Option<Code> {
    let sp = space();
    let mut i = decode(r.next() & 0xFFFF_FFFF_FFFF, sp)
        .ok()
        .filter(|i| i.mv.iter().flatten().all(move_ok))?;
    fix_kind(r, &mut i)?;
    let invalid = keep_op(r, &i)?;
    // most DSP code is unconditional
    if dsp || r.below(5) < 3 {
        i.cond = Cond::TRUE;
    }
    let loads_dag = matches!(i.kind, Kind::LoadImm { dst, .. } if !dst.is_dreg());
    if dsp && (loads_dag || invalid) {
        return None;
    }
    encoded(&i, sp)
}

/// A data move the test can run: a data register through a DAG with a small immediate.
fn move_ok(m: &Move) -> bool {
    let reg_ok = matches!(m.reg, MoveReg::Reg(u) if u.is_dreg());
    let addr_ok = match m.addr {
        Addr::Abs(_) => false,
        Addr::PostImm { imm, .. } | Addr::PreImm { imm, .. } => imm.abs() < MAX_M,
        _ => true,
    };
    reg_ok && addr_ok
}

/// Keep the kinds the test can run; DAG register loads get values inside the windows.
fn fix_kind(r: &mut Rng, i: &mut Insn) -> Option<()> {
    match i.kind {
        Kind::LoadImm { dst, .. } if !dst.is_dreg() => i.kind = dag_load(r, dst)?,
        ref k => kind_ok(k).then_some(())?,
    }
    Some(())
}

/// The load of a DAG register: I with an address in its buffer, M with a small value; None
/// for other registers.
fn dag_load(r: &mut Rng, dst: Ureg) -> Option<Kind> {
    let data = match dst.group() {
        1 => {
            let (b, l) = buffer(dst.index());
            b + r.word(l)
        }
        2 => small_m(r),
        _ => return None,
    };
    Some(Kind::LoadImm { dst, data })
}

/// A modifier value: -7..=7.
fn small_m(r: &mut Rng) -> u32 {
    let max = MAX_M.cast_unsigned() - 1;
    r.word(2 * max + 1).wrapping_sub(max)
}

/// A modifier value up to a buffer length either way.
fn wide_m(r: &mut Rng) -> u32 {
    (r.pick::<i32>(127) - 63).cast_unsigned()
}

/// Kinds kept as decoded: plain, NOP, data register loads and moves, small modifies.
fn kind_ok(k: &Kind) -> bool {
    match *k {
        Kind::Plain | Kind::Nop | Kind::LoadImm { .. } => true,
        Kind::UregMove { dst, src } => dst.is_dreg() && src.is_dreg(),
        Kind::Modify {
            imm,
            m,
            bitrev: false,
            ..
        } => m.is_some() || imm.abs() < MAX_M,
        _ => false,
    }
}

/// Keep most instructions without a compute out, and most undefined computes (rare in real
/// code); Some(invalid compute) when the instruction stays.
fn keep_op(r: &mut Rng, i: &Insn) -> Option<bool> {
    if matches!(i.op, Op::None) && r.below(4) != 0 {
        return None;
    }
    let invalid = matches!(i.op, Op::Compute(sharc_isa::compute::Compute::Invalid(_)))
        || matches!(
            i.op,
            Op::ShiftImm(sharc_isa::compute::ShiftImm::Invalid { .. })
        );
    if invalid && r.below(20) != 0 {
        return None;
    }
    Some(invalid)
}

/// The instruction encoded in space `sp`, when it encodes and decodes again.
fn encoded(i: &Insn, sp: Space) -> Option<Code> {
    let w = i.encode().ok()?;
    let d = decode(w, sp).ok()?;
    Some(match sp {
        Space::Isa => (w, 1),
        Space::Visa => (w, d.size() as u32),
    })
}

/// Address offset of `p[k]` from `p[at]`.
fn off(p: &[Code], at: usize, k: usize) -> i32 {
    p[at..k].iter().map(|c| c.1 as i32).sum()
}

/// `ureg <-> DM|PM(imm, Ii)` (type 15).
fn pre_imm(x: Xfer, u: Ureg, (i, imm): (u8, i32)) -> u64 {
    let mv = Move {
        pm: x.pm,
        write: x.write,
        addr: Addr::PreImm { i, imm },
        reg: MoveReg::Reg(u),
        lw: false,
    };
    insn(
        FormId::T15a,
        (Cond::TRUE, Op::None),
        ([Some(mv), None], Kind::Plain),
    )
}

/// A random number below `n` (at most 256).
fn small(r: &mut Rng, n: u32) -> u8 {
    u8::try_from(r.below(u64::from(n))).expect("below 256")
}

/// A load or store on DM or PM.
fn xfer(pm: bool, write: bool) -> Xfer {
    Xfer {
        pm,
        write,
        lw: false,
    }
}

/// The registers one piece of DAG traffic uses: index registers `i` and `j` (`jd`, `jp`: `j`'s
/// index on the DM and PM DAG), data register `k`, `i`'s buffer and a small offset.
struct Regs {
    i: u8,
    j: u8,
    jd: u8,
    jp: u8,
    k: u8,
    bi: u32,
    blen: u32,
    off: i32,
}

/// A program being generated: the random source, the code so far, and the jumps to resolve
/// once the program is laid out ((index, target index, condition, kind)).
struct Gen<'a> {
    r: &'a mut Rng,
    p: Vec<Code>,
    /// Long counter loops (runs of the JIT tests).
    long: bool,
    /// Also the traffic of `Gen::wild_traffic`.
    wild: bool,
    jumps: Vec<(usize, usize, Cond, Jk)>,
}

/// One kind of DAG traffic.
type Traffic = fn(&mut Gen<'_>, &Regs);

/// The kinds of DAG traffic, one chosen at random.
const TRAFFIC: [Traffic; 14] = [
    |g, x| g.index_copy(x),
    |g, x| g.index_through_dreg(x),
    |g, x| g.modifier_through_dreg(x),
    |g, x| g.index_spill(x),
    |g, x| g.index_spill(x),
    |g, x| g.modifier_length_through_memory(x),
    |g, x| g.pointer_store_load(x),
    |g, x| g.abs_data_move(x),
    |g, x| g.dreg_through_dag(x),
    |g, x| g.pointer_reload_post_modify(x),
    |g, x| g.dag_store_post_modify(x),
    |g, x| g.frame_return(x),
    |g, x| g.pc_store(x.jd),
    |g, x| g.clock_read(x.k),
];

impl Gen<'_> {
    fn push(&mut self, w: u64) {
        self.p.push(code(w));
    }

    fn push_random(&mut self) {
        let c = random_insn(self.r);
        self.p.push(c);
    }

    /// Register-file and DAG-register traffic of compiled C code (frames, pointers, modifiers),
    /// kept valid: index registers only ever hold buffer addresses, M registers small values and
    /// L registers 0 or their buffer length.
    fn dag_traffic(&mut self) {
        let i = small(self.r, 16);
        let j = small(self.r, 16);
        let k = small(self.r, 16);
        let (bi, blen) = buffer(i);
        let off = i32::from(small(self.r, 8));
        // index and modify registers of each bus's DAG (DM: 0-7, PM: 8-15)
        let regs = Regs {
            i,
            j,
            jd: j & 7,
            jp: 8 | (j & 7),
            k,
            bi,
            blen,
            off,
        };
        TRAFFIC[self.r.index(TRAFFIC.len())](self, &regs);
    }

    /// What leaves the test's windows or changes the machine around the program.
    fn wild_traffic(&mut self) {
        match self.r.below(10) {
            0..=2 => self.timer_traffic(),
            3 => {
                let op = [BitOp::Set, BitOp::Clr][self.r.pick::<usize>(2)];
                self.push(bit(op, Ureg::MODE1, sharc::regs::mode1::CBUFEN));
            }
            4 => {
                let (m, v) = (small(self.r, 16), wide_m(self.r));
                self.push(li(Ureg::m(m), v));
            }
            5 => {
                let (i, at) = (small(self.r, 8), small(self.r, 64));
                self.push(li(Ureg::i(i), EXT_DATA + u32::from(at)));
            }
            6 => {
                let (i, m) = (small(self.r, 16), small(self.r, 8));
                self.push(modify(i, i, (i & 8) | m));
            }
            _ => self.code_patch(),
        }
    }

    /// A length register left set, longer than the buffer, with circular buffering off: the
    /// accesses are linear, but MODIFY still wraps (PGR 6-12). Returns the index register and its MODIFY's
    /// modify register, which steps back.
    fn stale_length(&mut self) -> (u8, u8) {
        let i = small(self.r, 16);
        let l = 0x8000u32 << self.r.pick::<u32>(3);
        self.push(li(Ureg::l(i), l));
        // far enough into the RAM for the linear range of a loop; MODIFY wraps after some passes
        let at = buffer(i).0 + 0x2000;
        let ahead = self.r.pick::<u32>(100);
        self.push(li(Ureg::b(i), at));
        self.push(li(Ureg::i(i), at + ahead));
        self.push(bit(BitOp::Clr, Ureg::MODE1, sharc::regs::mode1::CBUFEN));
        let (n, back) = ((i & 8) | small(self.r, 8), 1 + self.r.pick::<i32>(7));
        self.push(li(Ureg::m(n), (-back).cast_unsigned()));
        (i, n)
    }

    /// A load or store through `i` with post-modify, and a MODIFY of `i` by `n`.
    fn walk(&mut self, (i, n): (u8, u8)) {
        let dag = i & 8;
        let (k, m) = (small(self.r, 16), dag | small(self.r, 8));
        let x = xfer(dag != 0, self.r.below(3) != 0);
        self.push(mem3((T, Op::None), x, (Ureg::r(k), post(i, m))));
        self.push(modify(i, i, n));
    }

    /// The core timer: its registers written while it runs, switched on and off, and read.
    fn timer_traffic(&mut self) {
        let v = self.r.pick::<u32>(200);
        let timen = sharc::regs::mode2::TIMEN;
        let k = small(self.r, 16);
        let w = match self.r.below(8) {
            0..=2 => li(Ureg::TCOUNT, v),
            3 => li(Ureg::TPERIOD, timer_period(self.r)),
            4 | 5 => bit(BitOp::Set, Ureg::MODE2, timen),
            6 => bit(BitOp::Clr, Ureg::MODE2, timen),
            _ => mov(Ureg::r(k), Ureg::TCOUNT),
        };
        self.push(w);
    }

    /// Code that writes code: a store of a random register, or of a chosen value in an M
    /// register, over the immediate of one of two loads that follow or precede the store.
    fn code_patch(&mut self) {
        let before = self.r.below(3) == 0;
        if before {
            self.patch_targets();
        }
        let to = |g: &Self, ahead: usize| {
            if before {
                g.p.len() - 2
            } else {
                g.p.len() + ahead
            }
        };
        if self.r.below(2) == 0 {
            let k = small(self.r, 16);
            let gap = self.r.pick::<usize>(4);
            self.patch_store(Ureg::r(k), to(self, 1 + gap));
            self.push_gap(gap);
        } else {
            let m = small(self.r, 16);
            let v = self.r.pick::<u32>(1 << 32);
            let gap = self.r.pick::<usize>(4);
            let t = to(self, 3 + gap);
            self.push(li(Ureg::m(m), v));
            self.patch_store(Ureg::m(m), t);
            let back = small_m(self.r);
            self.push(li(Ureg::m(m), back));
            self.push_gap(gap);
        }
        if !before {
            self.patch_targets();
        }
    }

    fn push_gap(&mut self, n: usize) {
        for _ in 0..n {
            self.push_random();
        }
    }

    /// Two data register loads: the immediate of one of them is an aligned 32-bit word.
    fn patch_targets(&mut self) {
        for _ in 0..2 {
            let (k, v) = (small(self.r, 16), self.r.pick::<u32>(1 << 32));
            self.push(li(Ureg::r(k), v));
        }
    }

    /// The store of `u` over the immediate of the load `p[to]` or `p[to + 1]`.
    fn patch_store(&mut self, u: Ureg, to: usize) {
        self.jumps
            .push((self.p.len(), to, Cond::TRUE, Jk::Patch(u)));
        self.p.push(placeholder());
    }

    /// A pointer stored, then loaded back through a post-modified index register; sometimes
    /// into that index register itself (the post-modify of the old value wins, PGR 2-6).
    fn pointer_reload_post_modify(&mut self, g: &Regs) {
        let i = if self.r.below(3) == 0 { g.jd } else { g.i };
        let m = small(self.r, 8);
        self.push(pre_imm(DM_WRITE, Ureg::i(i), (g.jd, 0)));
        self.push(mem3((T, Op::None), DM_READ, (Ureg::i(i), post(g.jd, m))));
    }

    /// The end of a C function: RFRAME (I7 = I6, I6 = DM(0, I6)) from a frame whose first word
    /// holds an address of I6's buffer.
    fn frame_return(&mut self, g: &Regs) {
        let (b, l) = buffer(6);
        let to = b + self.r.word(l);
        self.push(li(Ureg::r(g.k), to));
        self.push(pre_imm(DM_WRITE, Ureg::r(g.k), (6, 0)));
        self.push(rframe());
    }

    /// The return address of a C call stored through DM index register `i`.
    fn pc_store(&mut self, i: u8) {
        let m = small(self.r, 8);
        self.push(mem3((T, Op::None), DM_WRITE, (Ureg::PC, post(i, m))));
    }

    /// The emulation clock read into R`k`.
    fn clock_read(&mut self, k: u8) {
        self.push(mov(Ureg::r(k), Ureg::EMUCLK));
    }

    /// DAG registers stored through a post-modified index register.
    fn dag_store_post_modify(&mut self, g: &Regs) {
        let m = small(self.r, 8);
        let u = match self.r.below(3) {
            0 => Ureg::i(g.i),
            1 => Ureg::m(small(self.r, 16)),
            _ => Ureg::l(g.i),
        };
        self.push(mem3((T, Op::None), DM_WRITE, (u, post(g.jd, m))));
    }

    /// Ii = Ij (both point into buffers; the circular bounds are Ii's).
    fn index_copy(&mut self, g: &Regs) {
        self.push(mov(Ureg::i(g.i), Ureg::i(g.j)));
    }

    /// Rk = Ii, Ii = Rk.
    fn index_through_dreg(&mut self, g: &Regs) {
        self.push(mov(Ureg::r(g.k), Ureg::i(g.i)));
        if self.r.below(2) == 0 {
            self.push_random();
        }
        self.push(mov(Ureg::i(g.i), Ureg::r(g.k)));
    }

    /// Rk = small; Mm = Rk; Rk = Mm.
    fn modifier_through_dreg(&mut self, g: &Regs) {
        let m = small(self.r, 16);
        let v = small_m(self.r);
        self.push(li(Ureg::r(g.k), v));
        self.push(mov(Ureg::m(m), Ureg::r(g.k)));
        if self.r.below(2) == 0 {
            self.push(mov(Ureg::r(g.j), Ureg::m(m)));
        }
    }

    /// Spill and reload an index register through a frame: DM(off, Ij) = Ii, Ii = DM(off, Ij).
    fn index_spill(&mut self, g: &Regs) {
        let pm = self.r.below(4) == 0;
        let at = (if pm { g.jp } else { g.jd }, g.off);
        self.push(pre_imm(xfer(pm, true), Ureg::i(g.i), at));
        if self.r.below(2) == 0 {
            self.push_random();
        }
        // the frame pointer may have moved: reload from where the spill went
        self.push(pre_imm(xfer(pm, false), Ureg::i(g.i), at));
    }

    /// M and L registers through memory (pre-modify, no update).
    fn modifier_length_through_memory(&mut self, g: &Regs) {
        let m = small(self.r, 16);
        let u = if self.r.below(2) == 0 {
            Ureg::m(m)
        } else {
            Ureg::l(g.i)
        };
        self.push(pre_imm(DM_WRITE, u, (g.jd, -g.off)));
        self.push(pre_imm(DM_READ, u, (g.jd, -g.off)));
    }

    /// A pointer stored and read back at (Mm, Ij), no update.
    fn pointer_store_load(&mut self, g: &Regs) {
        let m = small(self.r, 8);
        let at = (Ureg::i(g.i), pre(g.jd, m));
        self.push(mem3((T, Op::None), DM_WRITE, at));
        self.push(mem3((T, Op::None), DM_READ, at));
    }

    /// Absolute-address data-register moves (inside a data buffer).
    fn abs_data_move(&mut self, g: &Regs) {
        // sometimes the last word of block 2's RAM: PEy's word in SIMD is not RAM
        let a = if self.r.below(8) == 0 {
            0xC_7FFF
        } else {
            g.bi + u32::try_from(self.r.below(u64::from(g.blen))).expect("small")
        };
        let w = self.r.below(2) == 0;
        self.push(abs_move(xfer(false, w), Ureg::r(g.k), a));
    }

    /// A data register to and from memory with a DAG register index: Rk = DM(off, Ii).
    fn dreg_through_dag(&mut self, g: &Regs) {
        let w = self.r.below(2) == 0;
        self.push(pre_imm(xfer(false, w), Ureg::r(g.k), (g.i & 7, g.off)));
    }

    /// Emit a random straight run or loop at the end of the program.
    fn segment(&mut self, depth: u32) {
        match self.r.below(10) {
            0..=1 if depth < 3 => self.counter_loop(depth),
            2 if depth < 2 => self.arith_loop(),
            _ => self.straight(),
        }
    }

    /// A counter loop; bodies of 1, 2 and 3+ instructions take different paths (PGR 4-60).
    fn counter_loop(&mut self, depth: u32) {
        let n = if self.long {
            2 + self.r.count(300)
        } else {
            1 + self.r.count(6)
        };
        let at = self.p.len();
        self.p.push(placeholder());
        let k = 1 + self.r.below(4);
        for _ in 0..k {
            self.segment(depth + 1);
        }
        // the loop must not end on a nested loop's end
        self.push_random();
        let rel = off(&self.p, at, self.p.len() - 1);
        self.p[at] = code(do_lce(n, rel));
    }

    /// An arithmetic loop (may run for long; the run is budget-limited).
    fn arith_loop(&mut self) {
        let conds = [
            Cond(0),
            Cond(1),
            Cond(2),
            Cond(3),
            Cond(4),
            Cond(16),
            Cond(17),
        ];
        let c = conds[self.r.index(conds.len())];
        let at = self.p.len();
        self.p.push(placeholder());
        for _ in 0..1 + self.r.below(5) {
            self.push_random();
        }
        let rel = off(&self.p, at, self.p.len() - 1);
        self.p[at] = code(do_until(c, rel));
    }

    /// Straight code: random instructions, sometimes a forward jump or DAG traffic before one.
    fn straight(&mut self) {
        for _ in 0..1 + self.r.below(8) {
            if self.r.below(6) == 0 {
                self.forward_jump();
            }
            if self.r.below(5) == 0 {
                self.dag_traffic();
            }
            if self.wild && self.r.below(6) == 0 {
                self.wild_traffic();
            }
            self.push_random();
        }
    }

    /// A forward jump, conditional or not: plain over the next 1-4 instructions, or delayed
    /// (JUMP (DB), CJUMP, JUMP (Mm, Ii) (DB)) past its two slots (sometimes only one slot inside
    /// this segment).
    fn forward_jump(&mut self) {
        let (c, rel, kind) = jump_kind(self.r);
        let skip = match kind {
            Jk::Plain => 1 + self.r.index(4),
            // the target index counts the I/M loads before an indirect jump
            _ => 3 + self.r.index(3),
        };
        let to = self.p.len() + skip;
        let to = match kind {
            Jk::Indirect(i, m) => {
                self.indirect_target_load(i, m, to + 2);
                to + 2
            }
            _ => to,
        };
        let k = if rel && !matches!(kind, Jk::Indirect(..)) {
            Jk::Rel(Box::new(kind.clone()))
        } else {
            kind.clone()
        };
        self.jumps.push((self.p.len(), to, c, k));
        self.p.push(placeholder());
        self.delay_slot(&kind);
    }

    /// Ii = target (resolved later), Mm = 0: the registers of an indirect jump.
    fn indirect_target_load(&mut self, i: u8, m: u8, to: usize) {
        self.jumps
            .push((self.p.len(), to, Cond::TRUE, Jk::LoadI(i)));
        self.p.push(placeholder());
        self.push(li(Ureg::m(m), 0));
    }

    /// The first slot after a jump: for an indirect jump it usually points the index register
    /// back at its buffer; a delayed jump usually gets a random instruction.
    fn delay_slot(&mut self, kind: &Jk) {
        match *kind {
            Jk::Indirect(i, _) if self.r.below(4) != 0 => self.push(li(Ureg::i(i), buffer(i).0)),
            Jk::Indirect(..) => self.push_random(),
            Jk::Plain => {}
            _ => match self.r.below(6) {
                0 => {}
                1 => self.pc_store(7),
                2 => self.clock_read(3),
                _ => self.push_random(),
            },
        }
    }

    /// DSP-style counter loops of unconditional instructions, with some setup between.
    fn dsp_loops(&mut self) {
        for _ in 0..1 + self.r.below(4) {
            for _ in 0..self.r.below(3) {
                self.push_random();
            }
            if self.wild {
                self.wild_traffic();
            }
            let stale = (self.wild && self.r.below(3) == 0).then(|| self.stale_length());
            let at = self.p.len();
            self.p.push(placeholder());
            if let Some(w) = stale {
                self.walk(w);
            }
            for _ in 0..1 + self.r.below(12) {
                let c = random_insn_k(self.r, true);
                self.p.push(c);
                if self.wild && self.r.below(12) == 0 {
                    self.wild_traffic();
                }
            }
            let rel = off(&self.p, at, self.p.len() - 1);
            self.p[at] = code(do_lce(2 + self.r.count(400), rel));
        }
    }
}

/// The condition, PC-relative choice and kind of a random forward jump.
fn jump_kind(r: &mut Rng) -> (Cond, bool, Jk) {
    let c = if r.below(3) == 0 {
        Cond::TRUE
    } else {
        Cond(r.number(32))
    };
    let rel = r.below(2) == 0;
    let kind = match r.below(4) {
        0 => Jk::Plain,
        1 => Jk::Db,
        2 => Jk::Cjump,
        _ => Jk::Indirect(8 + r.number(8), 8 + r.number(8)),
    };
    // CJUMP is unconditional here
    let c = if kind == Jk::Cjump { Cond::TRUE } else { c };
    (c, rel, kind)
}

/// A jump the generator lays out later.
#[derive(Clone, Debug, PartialEq)]
enum Jk {
    Plain,
    /// JUMP (DB).
    Db,
    /// CJUMP (always delayed).
    Cjump,
    /// JUMP (Mm, Ii) (DB) with Ii loaded with the target just before.
    Indirect(u8, u8),
    /// The load of Ii with the target address of an indirect jump.
    LoadI(u8),
    /// PC-relative form of the inner kind.
    Rel(Box<Jk>),
    /// Not a jump: the store of a register over the immediate of the target instruction.
    Patch(Ureg),
}

/// Address of `p[k]` when `p` is placed at `place`.
fn addr_of(p: &[Code], place: u32, k: usize) -> u32 {
    place + p[..k].iter().map(|c| c.1).sum::<u32>()
}

/// Encode the pending `jumps` of `prog` placed at `place`.
fn resolve_jumps(prog: &mut [Code], place: u32, jumps: Vec<(usize, usize, Cond, Jk)>) {
    for (at, to, c, k) in jumps {
        if let Jk::Patch(u) = k {
            let next = addr_of(prog, place, to + 1);
            let a = immediate_word(addr_of(prog, place, to))
                .or_else(|| immediate_word(next))
                .expect("one of two loads in a row has an aligned immediate");
            prog[at].0 = abs_move(DM_WRITE, u, a);
            continue;
        }
        let to = to.min(prog.len() - 1);
        let from_to = (addr_of(prog, place, at), addr_of(prog, place, to));
        let w = jump_word(c, k, from_to);
        // a jump must keep the size its placeholder had (3 parcels in VISA, 1 word in ISA)
        prog[at] = (w, prog[at].1);
    }
}

/// A direct branch kind to `target`.
fn branch(db: bool, target: sharc_isa::Target) -> Kind {
    Kind::Branch {
        call: false,
        la: false,
        db,
        ci: false,
        els: false,
        target,
    }
}

/// The inner kind of a jump, whether it is PC-relative, and its target operand for a jump at
/// address `a` to `t`.
fn jump_target(k: Jk, (a, t): (u32, u32)) -> (Jk, bool, sharc_isa::Target) {
    match k {
        Jk::Rel(k) => (*k, true, sharc_isa::Target::Rel(t as i32 - a as i32)),
        k => (k, false, sharc_isa::Target::Abs(t)),
    }
}

/// The PC-relative or the absolute form.
fn rel_form(rel: bool, (relative, absolute): (FormId, FormId)) -> FormId {
    if rel {
        relative
    } else {
        absolute
    }
}

/// The word of a jump of kind `k` at address `a` to `t`.
fn jump_word(c: Cond, k: Jk, (a, t): (u32, u32)) -> u64 {
    let (k, rel, target) = jump_target(k, (a, t));
    let none = [None, None];
    match k {
        Jk::Plain | Jk::Db => {
            let form = rel_form(rel, (FormId::T8aRel, FormId::T8a));
            insn(form, (c, Op::None), (none, branch(k == Jk::Db, target)))
        }
        Jk::Cjump => {
            let form = rel_form(rel, (FormId::T25aRel, FormId::T25a));
            insn(form, (c, Op::None), (none, Kind::Cjump(target)))
        }
        Jk::Indirect(i, m) => {
            let target = sharc_isa::Target::Indirect { i, m };
            insn(FormId::T9a, (c, Op::None), (none, branch(true, target)))
        }
        Jk::LoadI(i) => li(Ureg::i(i), t),
        Jk::Rel(_) | Jk::Patch(_) => unreachable!(),
    }
}

/// Code placements: internal ISA, internal VISA, external ISA, external VISA (DDR2).
const PLACES: [u32; 4] = [CODE, 0x12_4000, 0x20_0000, 0xA0_0000];

/// Code at `base` is VISA code.
fn is_visa(base: u32) -> bool {
    (0x10_0000..0x20_0000).contains(&base) || base >= 0x60_0000
}

/// The 32-bit data address of the immediate of the type 17 load at `a`, if it is one aligned
/// word: the low two of the three 16-bit units of an ISA word, the last two parcels in VISA.
fn immediate_word(a: u32) -> Option<u32> {
    let unit = if is_visa(a) { a + 1 } else { 3 * a };
    let word = match a {
        0x8_0000..0x10_0000 => 0x8_0000 + (3 * (a - 0x8_0000)) / 2,
        0x10_0000..0x20_0000 => 0x8_0000 + (unit - 0x10_0000) / 2,
        _ => unit / 2,
    };
    unit.is_multiple_of(2).then_some(word)
}

/// External data the wild programs point index registers at.
const EXT_DATA: u32 = 0x48_0000;

/// Write `prog` at `base` (internal or external, ISA or VISA).
fn load(s: &mut Sharc, base: u32, prog: &[Code]) {
    let place = (base >= 0x20_0000, is_visa(base));
    let mut a = base;
    for &(w, n) in prog {
        store_code(s, place, (a, w, n));
        a += n;
    }
}

/// Write one instruction `w` of `n` address units at `a`; `(external, visa)` placement.
fn store_code(s: &mut Sharc, (ext, visa): (bool, bool), (a, w, n): (u32, u64, u32)) {
    if !ext && !visa {
        s.load_pm48(a, &[w]).unwrap();
        return;
    }
    // VISA: parcels high first at consecutive addresses; external ISA: three 16-bit units, low
    // first
    let units: Vec<(u32, u64)> = if visa {
        (0..n)
            .map(|k| (a + k, (w >> (32 - 16 * k)) & 0xFFFF))
            .collect()
    } else {
        (0..3)
            .map(|k| (3 * a + k, (w >> (16 * k)) & 0xFFFF))
            .collect()
    };
    for (u, v) in units {
        if ext {
            s.side.ext.as_mut().unwrap().write(u, sharc::Width::W16, v);
        } else {
            s.side.mem.write(u, sharc::Width::W16, v).unwrap();
        }
    }
}

/// A bus with external-memory timing that depends on its history (open row, a busy port), so
/// both tiers must make the same `ext_wait` calls at the same times.
#[derive(Clone, Default)]
struct TimingBus {
    row: Option<u32>,
    busy_until: sim_core::Ps,
    calls: u64,
    /// An event some accesses schedule (it closes the open row when processed), so the
    /// time at which a tier hands control to the bus matters.
    pending: Option<sim_core::Ps>,
    events: u64,
}
impl sharc::SharcBus for TimingBus {
    fn iop_read(&mut self, _a: u32, _s: &mut sharc::CoreSide) -> u32 {
        0
    }
    fn iop_write(&mut self, _a: u32, _v: u32, _s: &mut sharc::CoreSide) {}
    fn next_event(&mut self) -> Option<sim_core::Ps> {
        self.pending
    }
    fn run_until(&mut self, t: sim_core::Ps, _s: &mut sharc::CoreSide) {
        if self.pending.is_some_and(|p| p <= t) {
            self.pending = None;
            self.row = None;
            self.events += 1;
        }
    }
    fn ext_wait(&mut self, acc: sharc::ExtTiming, _s: &mut sharc::CoreSide) -> sim_core::Ps {
        let sharc::ExtTiming { addr, at, .. } = acc;
        self.calls += 1;
        let row = addr >> 9;
        let start = at.max(self.busy_until);
        let t = if self.row == Some(row) { 3_000 } else { 17_000 };
        self.row = Some(row);
        self.busy_until = start + t;
        // every 7th access finds the port busy a little longer (a DMA burst)
        if self.calls.is_multiple_of(7) {
            self.busy_until += 5_000;
        }
        if self.calls.is_multiple_of(5) && self.pending.is_none() {
            self.pending = Some(at + 4_000);
        }
        start + t - at
    }
}

/// A core with `prog` at `place`, random DAG registers, data registers, data and modes.
fn setup(r: &mut Rng, prog: &[Code], (place, wild): (u32, bool)) -> Sharc {
    let mut s = machine(&[]);
    s.side.ext = Some(Box::new(sharc::ddr2::Ddr2X16::default()));
    load(&mut s, place, prog);
    s.core.pc = place;
    random_dags(r, &mut s);
    random_dregs(r, &mut s);
    random_data(r, &mut s);
    random_modes(r, &mut s);
    if wild {
        wild_modes(r, &mut s);
    }
    s
}

/// Cycles of the core timer: a few dozen, or so many that only a new TCOUNT brings an interrupt
/// soon.
fn timer_period(r: &mut Rng) -> u32 {
    20 + if r.below(2) == 0 {
        r.pick::<u32>(200)
    } else {
        r.pick::<u32>(50_000)
    }
}

/// Circular buffering off sometimes, and the timer interrupts taken sometimes: their service
/// routine counts in R9 of the interrupted program.
fn wild_modes(r: &mut Rng, s: &mut Sharc) {
    use sharc::regs::{ivt, mode1 as M1};
    if r.below(2) == 0 {
        s.core.mode1 &= !M1::CBUFEN;
        s.core.applied_mode1 &= !M1::CBUFEN;
    }
    let count = comp(alu(sharc_isa::compute::AluOp::Add, [9, 9, 8]));
    let isr = [count, rti(false), nop(), nop()];
    for v in [ivt::TMZHI, ivt::TMZLI] {
        s.load_pm48(0x8_C000 + 4 * u32::from(v), &isr).unwrap();
    }
    s.core.tperiod = timer_period(r);
    s.core.tcount = timer_period(r);
    if r.below(3) != 0 {
        s.core.mode2 |= sharc::regs::mode2::TIMEN;
    }
    if r.below(3) != 0 {
        s.core.mode1 |= M1::IRPTEN;
        s.core.applied_mode1 |= M1::IRPTEN;
        // TMZHI or TMZLI (IRPTL bits 4 and 22, PGR A-15)
        s.core.imask |= [1 << 4, 1 << 22][r.pick::<usize>(2)];
    }
}

/// Each DAG register on its buffer; some linear buffers (L = 0): the accesses walk away from
/// the window.
fn random_dags(r: &mut Rng, s: &mut Sharc) {
    for k in 0..16u8 {
        let (b, l) = buffer(k);
        let d = &mut s.core.dag;
        d.b[k as usize] = b;
        d.l[k as usize] = if r.below(4) == 0 { 0 } else { l };
        d.i[k as usize] = b + r.word(l);
        d.m[k as usize] = small_m(r);
    }
}

/// Data registers: small integers, floats near 1.0, any 40-bit value (PEy: rotated).
fn random_dregs(r: &mut Rng, s: &mut Sharc) {
    for n in 0..16usize {
        let v = match r.below(4) {
            0 => r.below(16),
            1 => (r.next() & 0xFF_FFFF_FF00) & !(0xFF << 32) | 0x3F << 32, // float near 1.0
            _ => r.next() & 0xFF_FFFF_FFFF,
        };
        s.core.pe[0].r[n] = v;
        s.core.pe[1].r[n] = v.rotate_left(13) & 0xFF_FFFF_FFFF;
    }
}

/// Random data in every buffer and its margins.
fn random_data(r: &mut Rng, s: &mut Sharc) {
    for k in 0..16u8 {
        let (b, l) = buffer(k);
        let words: Vec<u32> = (0..l + 2 * MAX_M as u32).map(|_| r.next() as u32).collect();
        s.write_dm32(b - MAX_M as u32, &words).unwrap();
    }
}

/// Modes: circular buffering always (keeps the accesses inside the windows), sometimes
/// rounding, truncation, saturation and SIMD; the instruction cache disabled or frozen
/// sometimes (PM conflicts, external fetches).
fn random_modes(r: &mut Rng, s: &mut Sharc) {
    let mut m1 = sharc::regs::mode1::CBUFEN;
    for (bit, p) in [
        (sharc::regs::mode1::RND32, 2),
        (sharc::regs::mode1::TRUNC, 4),
        (sharc::regs::mode1::ALUSAT, 4),
        (sharc::regs::mode1::PEYEN, 3),
    ] {
        if r.below(p) == 0 {
            m1 |= bit;
        }
    }
    s.core.mode1 = m1;
    s.core.applied_mode1 = m1;
    let m2 = [
        sharc::regs::mode2::CADIS,
        sharc::regs::mode2::CAFRZ,
        sharc::regs::mode2::EXTCADIS,
    ];
    if let Some(&b) = m2.get(r.index(6)) {
        s.core.mode2 |= b;
    }
}

/// The data memory of every buffer and its margins.
fn data(s: &Sharc) -> Vec<u32> {
    let mut v = Vec::new();
    for k in 0..16u8 {
        let (b, l) = buffer(k);
        v.extend((0..l + 2 * MAX_M as u32).map(|n| s.read_dm32(b - MAX_M as u32 + n).unwrap()));
    }
    v
}

/// Internal memory and the written external windows (code and data) are the same.
fn assert_same_memory(t: &mut Pair, ctx: &str) {
    for b in 0..4 {
        for k in 0..0x4_0000 {
            let (x, y) = (t.a.side.mem.short(b, k), t.b.side.mem.short(b, k));
            assert!(x == y, "block {b} short {k:#x}: {x:#x} {y:#x} {ctx}");
        }
    }
    for base in [0x30_0000, 0x50_0000, EXT_DATA - 0x4000] {
        for a in base..base + 0x8000 {
            let [x, y] = [&mut t.a, &mut t.b].map(|s| {
                let e = s.side.ext.as_mut().unwrap();
                e.read(a, sharc::Width::W32)
            });
            assert!(x == y, "external {a:#x}: {x:x?} {y:x?} {ctx}");
        }
    }
}

/// The reference interpreter (`a`) and the fast tiers (`b`), each with its own bus.
#[derive(Clone)]
struct Pair {
    a: Sharc,
    b: Sharc,
    busa: TimingBus,
    busb: TimingBus,
}

/// The kind of a sweep: the JIT on, DSP loops only, wild programs.
#[derive(Clone, Copy, Default)]
struct Sweep {
    jit: bool,
    dsp: bool,
    wild: bool,
}

/// What a comparison reports on a difference: the seed, the program and the tier settings.
struct Case {
    seed: u64,
    k: Sweep,
    prog: Vec<Code>,
    /// DIFF_VERBOSE: print the program, each chunk's start and a replay of a difference.
    verbose: bool,
}

/// A random program placed at `place` (sets the code space): DSP loops, or segments with long
/// counter loops for the JIT.
fn program(r: &mut Rng, place: u32, k: Sweep) -> Vec<Code> {
    VISA.with(|v| v.set(is_visa(place)));
    let mut g = Gen {
        r,
        p: Vec::new(),
        long: k.jit,
        wild: k.wild,
        jumps: Vec::new(),
    };
    if k.dsp {
        g.dsp_loops();
    } else {
        for _ in 0..1 + g.r.below(8) {
            g.segment(0);
        }
    }
    g.push(jump(T, JUMP, place));
    let (mut prog, jumps) = (g.p, g.jumps);
    resolve_jumps(&mut prog, place, jumps);
    prog
}

/// The program set up on both tiers, with breakpoints at random instruction addresses
/// sometimes (the fast tiers stop at them too).
fn pair(r: &mut Rng, place: u32, case: &Case) -> Pair {
    let mut a = setup(r, &case.prog, (place, case.k.wild));
    if r.below(3) == 0 {
        let addrs: Vec<u32> = (0..case.prog.len())
            .map(|k| addr_of(&case.prog, place, k))
            .collect();
        for _ in 0..1 + r.below(3) {
            a.breakpoints.insert(addrs[r.index(addrs.len())]);
        }
    }
    let mut b = a.clone();
    a.slow_only = true;
    b.slow_only = false;
    b.jit = case.k.jit;
    b.jit_promote_work = 0;
    Pair {
        a,
        b,
        busa: TimingBus::default(),
        busb: TimingBus::default(),
    }
}

/// Run a random program for `seed` on both tiers in 60 random chunks, comparing after each;
/// the fast tiers' statistics, and whether the program still runs at the end.
fn compare_k(seed: u64, k: Sweep) -> (sharc::exec::TierStats, bool) {
    let mut r = Rng(seed | 1);
    let place = PLACES[(seed >> 7) as usize % 4];
    let prog = program(&mut r, place, k);
    let case = Case {
        seed,
        k,
        prog,
        verbose: std::env::var_os("DIFF_VERBOSE").is_some(),
    };
    let mut t = pair(&mut r, place, &case);
    if case.verbose {
        list_program(&case.prog, place);
    }
    // a wild program may end in a memory fault or in an undefined instruction
    let running = (0..60).all(|step| run_chunk(&mut r, &mut t, (&case, step)));
    assert_same_memory(&mut t, &format!("seed {seed:#x}"));
    VISA.with(|v| v.set(false));
    (t.b.stats, running)
}

/// One chunk of random length on both tiers, then the comparison; false when the program ended.
fn run_chunk(r: &mut Rng, t: &mut Pair, (case, step): (&Case, usize)) -> bool {
    let verbose = case.verbose;
    if verbose {
        print_state(t, step);
    }
    let chunk = 1 + r.below(if step % 7 == 0 { 2000 } else { 60 });
    // DIFF_CHUNK=n: fixed run lengths (n = 1 finds the first differing instruction)
    let chunk = std::env::var("DIFF_CHUNK")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(chunk);
    let saved = verbose.then(|| t.clone());
    let st0 = t.b.stats;
    let xa = t.a.run(&mut t.busa, chunk, None);
    let xb = t.b.run(&mut t.busb, chunk, None);
    let differ = verbose
        && (xa.cycles != xb.cycles || format!("{:?}", t.a.core) != format!("{:?}", t.b.core));
    if let (true, Some(t0)) = (differ, saved) {
        eprintln!(
            "replay of step {step} one run(1) at a time; live b before {st0:?} after {:?}",
            t.b.stats
        );
        replay(t0, case.k.jit);
    }
    let ctx = format!("seed {:#x} step {step} pc {:#x}", case.seed, t.a.core.pc);
    assert_same_bus(t, &ctx);
    assert_eq!(
        xa.cycles, xb.cycles,
        "cycles: {ctx} {:?} prog {:x?}",
        t.b.stats, case.prog
    );
    assert_eq!(
        format!("{:?}", xa.reason),
        format!("{:?}", xb.reason),
        "{ctx}"
    );
    assert_same_state(t, &ctx, &case.prog);
    !matches!(xa.reason, sharc::Stop::Halt(_))
}

/// Both tiers made the same external-memory wait calls and processed the same bus events.
fn assert_same_bus(t: &Pair, ctx: &str) {
    assert_eq!(t.busa.calls, t.busb.calls, "ext_wait calls: {ctx}");
    assert_eq!(t.busa.events, t.busb.events, "bus events: {ctx}");
}

/// Both tiers end in the same core state and data memory.
fn assert_same_state(t: &Pair, ctx: &str, prog: &[Code]) {
    let (ca, cb) = (format!("{:?}", t.a.core), format!("{:?}", t.b.core));
    if ca != cb {
        let d: Vec<_> = ca
            .split(", ")
            .zip(cb.split(", "))
            .filter(|(x, y)| x != y)
            .take(6)
            .collect();
        panic!("core state differs: {ctx}\n{d:#?}\nprogram {prog:x?}");
    }
    assert!(data(&t.a) == data(&t.b), "data memory differs: {ctx}");
}

/// DIFF_VERBOSE: the program listing.
fn list_program(prog: &[Code], place: u32) {
    let mut at = place;
    for &(w, n) in prog {
        let t = decode(w, space()).map_or("?".to_string(), |i| {
            format!("{i} {:?} {:?}", i.kind, i.form)
        });
        eprintln!("{at:#08x} {w:012x} {t}");
        at += n;
    }
}

/// DIFF_VERBOSE: both tiers' position before a chunk.
fn print_state(t: &Pair, step: usize) {
    let (a, b) = (&t.a, &t.b);
    eprintln!(
        "step {step}: a pc {:#x} cyc {} insns {} delay {:?} | b pc {:#x} cyc {} insns {} delay {:?}",
        a.core.pc,
        a.side.cycles,
        a.core.insns,
        a.core.delay,
        b.core.pc,
        b.side.cycles,
        b.core.insns,
        b.core.delay
    );
}

/// DIFF_VERBOSE: replay a differing chunk from its start, in runs of 1..6 instructions and then
/// one instruction at a time.
fn replay(mut t0: Pair, jit: bool) {
    t0.a.slow_only = true;
    t0.b.slow_only = false;
    t0.b.jit = jit;
    for k in 1..7u64 {
        let mut t1 = t0.clone();
        let ca = t1.a.run(&mut t1.busa, k, None).cycles;
        let cb = t1.b.run(&mut t1.busb, k, None).cycles;
        eprintln!(
            "  run({k}): a +{ca} pc {:#x} | b +{cb} pc {:#x} {:?}",
            t1.a.core.pc, t1.b.core.pc, t1.b.stats
        );
    }
    for _ in 0..12 {
        replay_one(&mut t0);
    }
}

/// DIFF_VERBOSE: one instruction on both tiers, with the code parcels at the reference PC.
fn replay_one(t0: &mut Pair) {
    let (pa, pb) = (t0.a.core.pc, t0.b.core.pc);
    let w: Vec<u64> = (0..3)
        .map(|k| {
            t0.a.side
                .mem
                .read(pa + k, sharc::Width::W16)
                .unwrap_or(0xDEAD)
        })
        .collect();
    let ca = t0.a.run(&mut t0.busa, 1, None).cycles;
    let cb = t0.b.run(&mut t0.busb, 1, None).cycles;
    eprintln!(
        "  a {pa:#x} {w:04x?} +{ca} -> {:#x} | b {pb:#x} +{cb} -> {:#x} {:?}",
        t0.a.core.pc, t0.b.core.pc, t0.b.stats
    );
}

/// Compare DIFF_SEEDS (300) random programs (DIFF_SEED: just that one); the fast tiers must
/// have carried a good part of the work.
fn sweep(base: u64, k: Sweep) {
    let n = std::env::var("DIFF_SEEDS")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(300u64);
    if let Some(one) = std::env::var("DIFF_SEED")
        .ok()
        .and_then(|s| u64::from_str_radix(s.trim_start_matches("0x"), 16).ok())
    {
        compare_k(one, k);
        return;
    }
    let mut t = sharc::exec::TierStats::default();
    let mut running = 0;
    for seed in 0..n {
        let (s, runs) = compare_k(base.wrapping_mul(seed + 1), k);
        running += u64::from(runs);
        t.block += s.block;
        t.jit += s.jit;
        t.general += s.general;
    }
    eprintln!("tiers: {t:?}, {running} of {n} programs still running");
    assert_tiers_worked(&t, k.jit);
}

/// The fast tiers carried a good part of the work; without the `jit` feature the JIT tier runs
/// the blocks.
fn assert_tiers_worked(t: &sharc::exec::TierStats, jit: bool) {
    assert!(t.block + t.jit > t.general / 2, "{t:?}");
    if jit {
        assert_eq!(t.jit > 0, cfg!(feature = "jit"), "{t:?}");
    }
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-090
#[test]
fn blocks_match_interpreter_on_random_programs() {
    sweep(0x9E37_79B9_7F4A_7C15, Sweep::default());
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-090
#[test]
fn jit_matches_interpreter_on_random_programs() {
    let k = Sweep {
        jit: true,
        ..Sweep::default()
    };
    sweep(0xD1B5_4A32_D192_ED03, k);
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-090
#[test]
fn jit_matches_interpreter_on_random_dsp_loops() {
    let k = Sweep {
        jit: true,
        dsp: true,
        wild: false,
    };
    sweep(0xA076_1D64_78BD_642F, k);
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-090
#[test]
fn blocks_match_interpreter_on_wild_programs() {
    let k = Sweep {
        wild: true,
        ..Sweep::default()
    };
    sweep(0xE703_7ED1_A0B4_28DB, k);
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-090
#[test]
fn jit_matches_interpreter_on_wild_programs() {
    let k = Sweep {
        jit: true,
        dsp: false,
        wild: true,
    };
    sweep(0x8EBC_6AF0_9C88_C6E3, k);
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-090
#[test]
fn jit_matches_interpreter_on_wild_dsp_loops() {
    let k = Sweep {
        jit: true,
        dsp: true,
        wild: true,
    };
    sweep(0x5899_65CC_7537_4CC3, k);
}

/// Run `prog` on the interpreter and on the fast tiers with the JIT, both set up by `set`; the
/// core state and the memory agree. The fast tiers' core.
fn tiers_agree(prog: &[u64], set: impl Fn(&mut Sharc)) -> Sharc {
    let mut a = machine(prog);
    a.side.ext = Some(Box::new(sharc::ddr2::Ddr2X16::default()));
    set(&mut a);
    let mut b = a.clone();
    a.slow_only = true;
    b.slow_only = false;
    b.jit = true;
    b.jit_promote_work = 0;
    let mut t = Pair {
        a,
        b,
        busa: TimingBus::default(),
        busb: TimingBus::default(),
    };
    let xa = t.a.run(&mut t.busa, 20_000, None);
    let xb = t.b.run(&mut t.busb, 20_000, None);
    assert_eq!(xa, xb);
    assert_same_state(&t, "", &[]);
    assert_same_memory(&mut t, "");
    t.b
}

/// MODIFY wraps in the buffer of Bi and Li also with circular buffering off (PGR 6-12): a loop
/// whose accesses are linear leaves the range that they alone can reach.
// TRLC-LINKS: REQ-SIM-002, REQ-SIM-090
#[test]
fn modify_wraps_in_a_loop_without_circular_buffering() {
    let prog = [
        do_lce(200, 2),
        mem3((T, Op::None), DM_WRITE, (Ureg::r(1), post(1, 1))),
        modify(1, 1, 2),
        idle(),
    ];
    let base = 0xB_4000;
    let s = tiers_agree(&prog, |s| {
        s.core.mode1 &= !sharc::regs::mode1::CBUFEN;
        s.core.applied_mode1 = s.core.mode1;
        for (u, v) in [
            (Ureg::r(1), 0x1234_5678),
            (Ureg::b(1), base),
            (Ureg::i(1), base + 10),
            (Ureg::l(1), 0x1_0000),
            (Ureg::m(1), 0),
            (Ureg::m(2), 0u32.wrapping_sub(1)),
        ] {
            s.set_reg(u, v);
        }
    });
    assert!(s.core.idle);
    assert_eq!(s.reg(Ureg::i(1)), base + 0x1_0000 + 10 - 200);
}

/// TCOUNT written while the timer runs: the interrupt comes after the new count, in the middle
/// of a loop that the fast tiers would run for much longer (PGR 5-2).
// TRLC-LINKS: REQ-SIM-002, REQ-SIM-010, REQ-SIM-090
#[test]
fn timer_count_written_while_it_runs() {
    use sharc::regs::{ivt, mode1 as M1, mode2 as M2};
    let add = |n| comp(alu(sharc_isa::compute::AluOp::Add, [n, n, 8]));
    let prog = [li(Ureg::TCOUNT, 50), do_lce(2000, 1), add(1), idle()];
    let s = tiers_agree(&prog, |s| {
        // the service routine keeps the pass it interrupted
        let isr = [mov(Ureg::r(9), Ureg::r(1)), rti(false), nop(), nop()];
        s.load_pm48(0x8_C000 + 4 * u32::from(ivt::TMZHI), &isr)
            .unwrap();
        s.set_reg(Ureg::r(8), 1);
        s.core.tperiod = 100_000;
        s.core.tcount = 100_000;
        s.core.mode2 |= M2::TIMEN;
        s.core.mode1 |= M1::IRPTEN;
        s.core.applied_mode1 |= M1::IRPTEN;
        s.core.imask |= 1 << ivt::TMZHI;
    });
    assert_eq!(s.reg(Ureg::r(1)), 2000);
    assert!((30..60).contains(&s.reg(Ureg::r(9))));
}

/// A C call and return in a loop: the return address stored in a delay slot of CJUMP, the clock
/// read in the function, a conditional register move, and RFRAME in the last delay slot of the
/// return. All of it runs in blocks.
// TRLC-LINKS: REQ-SIM-002, REQ-SIM-010, REQ-SIM-090
#[test]
fn c_calls_run_in_blocks() {
    let (none, db) = ([None, None], true);
    let call = sharc_isa::Target::Abs(CODE + 7);
    let back = sharc_isa::Target::Indirect { i: 12, m: 14 };
    let push = |u| mem3((T, Op::None), DM_WRITE, (u, post(7, 7)));
    let prog = [
        do_lce(100, 5),
        insn(FormId::T25a, (T, Op::None), (none, Kind::Cjump(call))),
        push(Ureg::r(2)),
        push(Ureg::PC),
        mov_if(Cond(1), Ureg::r(5), Ureg::r(0)), // LT: not taken
        nop(),
        idle(),
        // the function: R0 = EMUCLK, back to the address after the store of the PC
        mov(Ureg::r(0), Ureg::EMUCLK),
        pre_imm(DM_READ, Ureg::i(12), (6, -1)),
        insn(FormId::T9a, (T, Op::None), (none, branch(db, back))),
        nop(),
        rframe(),
    ];
    let s = tiers_agree(&prog, |s| {
        for (u, v) in [
            (Ureg::i(6), 0xB_2100),
            (Ureg::i(7), 0xB_2100),
            (Ureg::m(7), 0u32.wrapping_sub(1)),
            (Ureg::m(14), 1),
        ] {
            s.set_reg(u, v);
        }
    });
    assert!(s.core.idle);
    assert_eq!(s.reg(Ureg::i(7)), 0xB_2100);
    assert!(s.reg(Ureg::r(0)) > 1000);
    let t = s.stats;
    assert!(t.general + t.step < 20, "{t:?}");
}

/// A store over an instruction of the running block in external memory: the new instruction is
/// executed, as from internal memory.
// TRLC-LINKS: REQ-SIM-002, REQ-SIM-090
#[test]
fn external_code_patched_in_its_own_block() {
    let place = 0x20_0000;
    let immediate = immediate_word(place + 1)
        .or_else(|| immediate_word(place + 2))
        .unwrap();
    let prog = [
        abs_move(DM_WRITE, Ureg::r(1), immediate),
        li(Ureg::r(2), 0x1111_1111),
        li(Ureg::r(3), 0x1111_1111),
        idle(),
    ];
    let s = tiers_agree(&[nop()], |s| {
        for (a, &w) in (place..).zip(&prog) {
            store_code(s, (true, false), (a, w, 1));
        }
        s.set_reg(Ureg::r(1), 0x2222_2222);
        s.core.pc = place;
    });
    let sum = s.reg(Ureg::r(2)).wrapping_add(s.reg(Ureg::r(3)));
    assert_eq!(sum, 0x3333_3333);
}

/// The DO before an unchanged body rewritten from an endless to a counted loop: the compiled
/// body of the first does not count, so it does not serve the second.
// TRLC-LINKS: REQ-SIM-002, REQ-SIM-090
#[test]
fn endless_loop_made_a_counted_one() {
    let add = comp(alu(sharc_isa::compute::AluOp::Add, [1, 1, 8]));
    let endless = [do_until(Cond::TRUE, 2), add, add, idle()];
    let counted = [do_lce(100, 2), add, add, idle()];
    let mut s = machine(&endless);
    s.jit = true;
    s.jit_promote_work = 0;
    s.run(&mut NullBus, 1000, None);
    s.load_pm48(CODE, &counted).unwrap();
    s.core.clone_from(&machine(&counted).core);
    s.set_reg(Ureg::r(8), 1);
    let x = s.run(&mut NullBus, 10_000, None);
    assert_eq!(x.reason, sharc::Stop::Idle);
    assert_eq!(s.reg(Ureg::r(1)), 200);
}

/// Code written while it is cached: the block is revalidated (or rebuilt) after the write.
// TRLC-LINKS: REQ-SIM-002, REQ-SIM-090
#[test]
fn code_writes_invalidate_blocks() {
    use sharc_isa::compute::AluOp;
    // loop: R1 = R1 + R2; DM(I0, M0) = R3 (I0 points at the code word of the add, as a 32-bit
    // write of its low half); JUMP back
    let prog = [
        comp(alu(AluOp::Add, [1, 1, 2])),
        comp(alu(AluOp::Add, [1, 1, 2])),
        jump(T, JUMP, CODE),
    ];
    for jit in [false, true] {
        let mut s = machine(&prog);
        s.jit = jit;
        s.set_reg(Ureg::r(2), 1);
        let mut bus = NullBus;
        s.run(&mut bus, 300, None);
        let r1 = s.reg(Ureg::r(1));
        assert!(r1 > 50, "{r1}");
        // replace the second add by R1 = R1 - R2 through a 48-bit write
        s.side
            .mem
            .write(
                CODE + 1,
                sharc::mem::Width::W48,
                comp(alu(AluOp::Sub, [1, 1, 2])),
            )
            .unwrap();
        // the loop now adds and subtracts: R1 stays within 1 of its value
        s.run(&mut bus, 300, None);
        let r1b = s.reg(Ureg::r(1));
        assert!(r1b.abs_diff(r1) <= 1, "{r1} {r1b} (jit {jit})");
    }
}

/// A loop polling a peripheral status register until an event changes it: the fast tier skips
/// iterations up to the event and ends in exactly the state the reference interpreter reaches.
// TRLC-LINKS: REQ-SIM-002, REQ-SIM-090
#[test]
fn poll_loops_fast_forward_exactly() {
    use sharc_isa::compute::AluOp;
    #[derive(Clone)]
    struct PollBus {
        at: sim_core::Ps,
        ready: bool,
        pure: bool,
    }
    impl sharc::SharcBus for PollBus {
        fn iop_read(&mut self, a: u32, _s: &mut sharc::CoreSide) -> u32 {
            if a == 0x1000 {
                self.ready as u32
            } else {
                0
            }
        }
        fn iop_write(&mut self, _a: u32, _v: u32, _s: &mut sharc::CoreSide) {}
        fn next_event(&mut self) -> Option<sim_core::Ps> {
            (!self.ready).then_some(self.at)
        }
        fn run_until(&mut self, t: sim_core::Ps, _s: &mut sharc::CoreSide) {
            if t >= self.at {
                self.ready = true;
            }
        }
        fn read_is_pure(&mut self, a: u32) -> bool {
            self.pure && a == 0x1000
        }
    }
    // top: R0 = DM(0x1000); R0 = PASS R0; IF EQ JUMP top; [R5 = R5 + R6 variant]; IDLE
    for counting in [false, true] {
        let mut prog = vec![
            abs_move(DM_READ, Ureg::r(0), 0x1000),
            comp(alu(AluOp::Pass, [0, 0, 0])),
        ];
        if counting {
            prog.push(comp(alu(AluOp::Add, [5, 5, 6])));
        }
        prog.push(jump(Cond(0), JUMP, CODE)); // IF EQ
        prog.push(idle());
        for pure in [true, false] {
            let bus0 = PollBus {
                at: 7_654_321_000,
                ready: false,
                pure,
            };
            let mut a = machine(&prog);
            a.set_reg(Ureg::r(6), 1);
            let mut b = a.clone();
            a.slow_only = true;
            let (mut ba, mut bb) = (bus0.clone(), bus0);
            let xa = a.run(&mut ba, 100_000_000, None);
            let xb = b.run(&mut bb, 100_000_000, None);
            assert_eq!(xa.cycles, xb.cycles, "counting {counting} pure {pure}");
            assert_eq!(format!("{:?}", a.core), format!("{:?}", b.core));
            assert!(a.core.idle);
            let skipped = b.stats.polled > 0;
            assert_eq!(skipped, pure && !counting, "{:?}", b.stats);
        }
    }
}

/// A spin loop on an internal-memory flag that a DMA write sets: skipped up to the DMA event,
/// ending in exactly the reference interpreter's state. Variants: the flag read by an absolute
/// address (general path) or through a DAG (block tier), and with a loop counter (not skipped).
// TRLC-LINKS: REQ-SIM-002, REQ-SIM-090
#[test]
fn memory_poll_loops_fast_forward_exactly() {
    use sharc_isa::compute::AluOp;
    #[derive(Clone)]
    struct DmaBus {
        at: sim_core::Ps,
        done: bool,
    }
    impl sharc::SharcBus for DmaBus {
        fn iop_read(&mut self, _a: u32, _s: &mut sharc::CoreSide) -> u32 {
            0
        }
        fn iop_write(&mut self, _a: u32, _v: u32, _s: &mut sharc::CoreSide) {}
        fn next_event(&mut self) -> Option<sim_core::Ps> {
            (!self.done).then_some(self.at)
        }
        fn internal_dma_from(&mut self, _now: sim_core::Ps) -> Option<sim_core::Ps> {
            (!self.done).then_some(self.at)
        }
        fn run_until(&mut self, t: sim_core::Ps, s: &mut sharc::CoreSide) {
            if !self.done && t >= self.at {
                self.done = true;
                s.dma_write(DATA, sharc::Width::W32, 7);
            }
        }
    }
    for (dag, counting) in [(false, false), (true, false), (false, true), (true, true)] {
        let mut prog = vec![li(Ureg::i(0), DATA), li(Ureg::m(0), 0)];
        let top = after(&prog);
        prog.push(if dag {
            mem3((T, Op::None), DM_READ, (Ureg::r(0), post(0, 0)))
        } else {
            abs_move(DM_READ, Ureg::r(0), DATA)
        });
        if counting {
            prog.push(comp(alu(AluOp::Add, [5, 5, 6])));
        }
        prog.push(comp(alu(AluOp::Pass, [0, 0, 0])));
        prog.push(jump(Cond(0), JUMP, top)); // IF EQ
        prog.push(idle());
        let bus0 = DmaBus {
            at: 3_210_987_000,
            done: false,
        };
        let mut a = machine(&prog);
        a.write_dm32(DATA, &[0]).unwrap();
        a.set_reg(Ureg::r(6), 1);
        let mut b = a.clone();
        a.slow_only = true;
        let (mut ba, mut bb) = (bus0.clone(), bus0);
        let xa = a.run(&mut ba, 100_000_000, None);
        let xb = b.run(&mut bb, 100_000_000, None);
        let ctx = format!("dag {dag} counting {counting} {:?}", b.stats);
        assert_eq!(xa.cycles, xb.cycles, "{ctx}");
        assert_eq!(format!("{:?}", a.core), format!("{:?}", b.core), "{ctx}");
        assert!(
            a.core.idle && a.reg(Ureg::r(0)) == 7,
            "{ctx} {:?} pc {:#x} insns {} r0 {}",
            xa.reason,
            a.core.pc,
            a.core.insns,
            a.reg(Ureg::r(0))
        );
        assert_eq!(b.stats.polled > 0, !counting, "{ctx}");
    }
}

/// A counting delay loop (`R0 = R0 - R1; IF GT JUMP top`) is skipped in whole passes and ends
/// exactly where the reference interpreter ends, for several counts and steps; with an event
/// in the middle of the count.
// TRLC-LINKS: REQ-SIM-002, REQ-SIM-090
#[test]
fn delay_loops_fast_forward_exactly() {
    use sharc_isa::compute::AluOp;
    #[derive(Clone)]
    struct Ev {
        at: sim_core::Ps,
        seen: u32,
    }
    impl sharc::SharcBus for Ev {
        fn iop_read(&mut self, _a: u32, _s: &mut sharc::CoreSide) -> u32 {
            0
        }
        fn iop_write(&mut self, _a: u32, _v: u32, _s: &mut sharc::CoreSide) {}
        fn next_event(&mut self) -> Option<sim_core::Ps> {
            (self.seen == 0).then_some(self.at)
        }
        fn run_until(&mut self, t: sim_core::Ps, _s: &mut sharc::CoreSide) {
            if self.seen == 0 && t >= self.at {
                self.seen = 1;
            }
        }
    }
    for (n, d) in [
        (5_000_000u32, 1u32),
        (999_999, 3),
        (7, 2),
        (1, 1),
        (0x7FFF_FFF0, 0x1000_0000),
    ] {
        let mut prog = vec![li(Ureg::r(0), n), li(Ureg::r(1), d), nop()];
        let top = after(&prog);
        prog.push(comp(alu(AluOp::Sub, [0, 0, 1])));
        prog.push(jump(Cond(18), JUMP, top)); // IF GT
        prog.push(idle());
        let mut a = machine(&prog);
        let mut b = a.clone();
        a.slow_only = true;
        let bus0 = Ev {
            at: 1_234_567_000,
            seen: 0,
        };
        let (mut ba, mut bb) = (bus0.clone(), bus0);
        let mut xa = a.run(&mut ba, 50_000_000, None);
        let mut xb = b.run(&mut bb, 50_000_000, None);
        while !a.core.idle {
            xa = a.run(&mut ba, 50_000_000, None);
            xb = b.run(&mut bb, 50_000_000, None);
        }
        let ctx = format!("n {n} d {d} {:?}", b.stats);
        assert_eq!(a.side.cycles, b.side.cycles, "{ctx}");
        assert_eq!(format!("{:?}", a.core), format!("{:?}", b.core), "{ctx}");
        assert_eq!(xa.cycles, xb.cycles, "{ctx}");
        if n > 100 {
            assert!(b.stats.polled > 0, "{ctx}");
        }
    }
}
