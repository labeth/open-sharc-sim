// ENGMODEL-OWNER-UNIT: FU-SHARC
//! A processing element (PEx or PEy): data register file with alternates, MR registers,
//! ASTAT/STKY, bit FIFO; and the dispatcher that runs one COMPUTE field on it (PGR ch. 3, 11).
//!
//! Computes read the register file as it was before the instruction and return their writes;
//! the core commits them in the precedence order of PGR 2-6 (DAG1/ureg > DAG2 > ALU > MUL >
//! shifter).

use crate::alu::{self, Flags, Mode, Out};
use crate::mul;
use crate::regs::astat as A;
use crate::shifter::{self, Bff, Y};
use sharc_isa::compute::{AluOp, Compute, MfAlu, MfMul, Mr, MulDst, MulMod, MulOp, ShiftImm};
use sharc_isa::Op;

/// One processing element.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Pe {
    /// Active data registers, 40 bits each.
    pub r: [u64; 16],
    /// Inactive (alternate) halves; swapped in when MODE1.SRRFL/SRRFH change (PGR 2-14).
    pub r_alt: [u64; 16],
    /// MR registers as named in instructions: [0] = MRF, [1] = MRB; MODE1.SRCU swaps their
    /// contents (PGR 3-39).
    pub mr: [u128; 2],
    pub astat: u32,
    pub stky: u32,
    pub bff: Bff,
}

impl Pe {
    // TRLC-LINKS: REQ-SIM-002
    /// Swap data registers `lo..lo + 8` with their alternates.
    pub(crate) fn swap_alternates(&mut self, lo: usize) {
        for k in lo..lo + 8 {
            std::mem::swap(&mut self.r[k], &mut self.r_alt[k]);
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The 32-bit fixed-point field of a register (bits 39-8).
    pub fn fx(&self, n: u8) -> u32 {
        (self.r[n as usize & 15] >> 8) as u32
    }
    // TRLC-LINKS: REQ-SIM-002
    /// ASTAT as read: SF reflects the bit FIFO write pointer (PGR 3-30, read-only).
    pub fn astat_read(&self) -> u32 {
        (self.astat & !A::SF) | if self.bff.wrp >= 32 { A::SF } else { 0 }
    }
}

/// Unit of a register write, for precedence (PGR 2-6).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Unit {
    Shifter = 0,
    Mul = 1,
    Alu = 2,
}

/// The writes a compute produces on one PE.
#[derive(Clone, Copy, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct PeWrites {
    pub regs: [(u8, u64, u8); 3],
    pub n: usize,
    /// MR write: (index 0 = MRF, 1 = MRB, value).
    pub mr: Option<(usize, u128)>,
    pub flags: Flags,
    pub bff: Bff,
    /// The compute used a floating-point multiplier (for the fixed-after-float stall, PGR 4-118).
    pub fmul: bool,
}

impl PeWrites {
    // TRLC-LINKS: REQ-SIM-002
    pub(crate) fn reg(&mut self, n: u8, v: u64, unit: Unit) {
        self.regs[self.n] = (n & 15, v & crate::float::MASK40, unit as u8);
        self.n += 1;
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Apply to the PE in precedence order (lowest first, so higher-precedence writes win).
    pub fn commit(&self, pe: &mut Pe) {
        // lowest precedence first: shifter, multiplier, ALU (PGR 2-6)
        for unit in 0..3u8 {
            for &(n, v, _) in self.regs[..self.n].iter().filter(|r| r.2 == unit) {
                pe.r[n as usize] = v;
            }
        }
        if let Some((i, v)) = self.mr {
            pe.mr[i] = v & mul::MR80;
        }
        pe.astat = self.flags.astat;
        // computes only set sticky bits; OR keeps bits set meanwhile by the DAGs (CB7S/CB15S on
        // a circular wrap in the same instruction)
        pe.stky |= self.flags.stky;
        pe.bff = self.bff;
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Map a multifunction multiplier half to the single-function operation (PGR table 12-12).
fn mf_mul(m: MfMul) -> MulOp {
    let ssfr = MulMod {
        xs: true,
        ys: true,
        frac: true,
        rnd: true,
    };
    let ssf = MulMod { rnd: false, ..ssfr };
    match m {
        MfMul::Mul => MulOp::Mul {
            dst: MulDst::Rn,
            m: ssfr,
        },
        MfMul::MrfAdd => MulOp::Mac {
            sub: false,
            acc: Mr::Mrf,
            to_rn: false,
            m: ssf,
        },
        MfMul::RmAdd => MulOp::Mac {
            sub: false,
            acc: Mr::Mrf,
            to_rn: true,
            m: ssfr,
        },
        MfMul::MrfSub => MulOp::Mac {
            sub: true,
            acc: Mr::Mrf,
            to_rn: false,
            m: ssf,
        },
        MfMul::RmSub => MulOp::Mac {
            sub: true,
            acc: Mr::Mrf,
            to_rn: true,
            m: ssfr,
        },
        MfMul::FMul => MulOp::FMul,
    }
}

/// The ALU operation of each multifunction ALU half (PGR table 12-11), in `MfAlu` order.
const MF_ALU: [AluOp; 11] = [
    AluOp::Add,
    AluOp::Sub,
    AluOp::Avg,
    AluOp::FAdd,
    AluOp::FSub,
    AluOp::FloatBy,
    AluOp::FixBy,
    AluOp::FAvg,
    AluOp::FAbs,
    AluOp::FMax,
    AluOp::FMin,
];

// TRLC-LINKS: REQ-SIM-002
fn mf_alu(a: MfAlu) -> AluOp {
    MF_ALU[a as usize]
}

/// One ALU or multiplier operation of a compute: `rn = rx op ry` in mode `m`.
#[derive(Clone, Copy, Debug)]
struct UnitOp<O> {
    op: O,
    rn: u8,
    rx: u8,
    ry: u8,
    m: Mode,
}

// TRLC-LINKS: REQ-SIM-002
/// The result of ALU operation `o` on the registers of `pe`, flags into `f`.
fn alu_out(pe: &Pe, o: UnitOp<AluOp>, f: &mut Flags) -> Out {
    let (op, m) = (o.op, o.m);
    if op.is_float() {
        let (x, y) = (pe.r[o.rx as usize], pe.r[o.ry as usize]);
        alu::float(alu::AluIn { op, x, y, m }, f)
    } else {
        alu::fixed(
            alu::AluIn {
                op,
                x: pe.fx(o.rx),
                y: pe.fx(o.ry),
                m,
            },
            f,
        )
    }
}

// TRLC-LINKS: REQ-SIM-002
/// The float product of registers `rx` and `ry` of `pe`, flags into `f`.
fn fmul_out<O>(pe: &Pe, o: UnitOp<O>, f: &mut Flags) -> u64 {
    mul::fmul([pe.r[o.rx as usize], pe.r[o.ry as usize]], o.m, f)
}

// TRLC-LINKS: REQ-SIM-002
/// Run one ALU operation into `w`.
fn run_alu(pe: &Pe, o: UnitOp<AluOp>, w: &mut PeWrites) {
    if let Some(v) = Out::reg40(alu_out(pe, o, &mut w.flags)) {
        w.reg(o.rn, v, Unit::Alu);
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Run one multiplier operation into `w`.
fn run_mul(pe: &Pe, o: UnitOp<MulOp>, w: &mut PeWrites) {
    if o.op == MulOp::FMul {
        let v = fmul_out(pe, o, &mut w.flags);
        w.reg(o.rn, v, Unit::Mul);
        w.fmul = true;
        return;
    }
    let a = mul::MulIn {
        op: o.op,
        x: pe.fx(o.rx),
        y: pe.fx(o.ry),
        mr: pe.mr,
    };
    let out = mul::fixed(a, &mut w.flags);
    if let Some(v) = out.rn {
        w.reg(o.rn, v, Unit::Mul);
    }
    if let Some((b, v)) = out.mr {
        w.mr = Some((b as usize, v));
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Execute a compute on one PE and commit it. Single ALU operations, floating-point multiplies
/// and multiplier/ALU multifunction operations write the PE directly (same result as `exec` +
/// `commit`: operands are read before any write, the ALU result wins over the multiplier's).
#[inline]
pub fn exec_commit(pe: &mut Pe, op: &Op, m: Mode) {
    let c = match *op {
        Op::Compute(c) => Some(c),
        Op::Short(s) => Some(s.to_compute()),
        _ => None,
    };
    let mut f = Flags {
        astat: pe.astat,
        stky: pe.stky,
    };
    if !c.is_some_and(|c| commit_direct(pe, (c, m), &mut f)) {
        let w = exec(pe, op, m);
        w.commit(pe);
        return;
    }
    pe.astat = f.astat;
    pe.stky = f.stky;
}

// TRLC-LINKS: REQ-SIM-002
/// Run and commit a compute that writes the PE directly; false for the others.
fn commit_direct(pe: &mut Pe, (c, m): (Compute, Mode), f: &mut Flags) -> bool {
    match c {
        Compute::Alu { op, rn, rx, ry } => {
            let out = alu_out(pe, UnitOp { op, rn, rx, ry, m }, f);
            set_reg(pe, rn, out.reg40());
        }
        Compute::Mul {
            op: MulOp::FMul,
            rn,
            rx,
            ry,
        } => {
            let v = fmul_out(
                pe,
                UnitOp {
                    op: (),
                    rn,
                    rx,
                    ry,
                    m,
                },
                f,
            );
            set_reg(pe, rn, Some(v));
        }
        Compute::MulAlu {
            mul: MfMul::FMul, ..
        } => fmul_alu(pe, (c, m), f),
        _ => return false,
    }
    true
}

// TRLC-LINKS: REQ-SIM-002
/// Register `rn` of `pe` takes the 40-bit value `v`, if any.
fn set_reg(pe: &mut Pe, rn: u8, v: Option<u64>) {
    if let Some(v) = v {
        pe.r[rn as usize & 15] = v & crate::float::MASK40;
    }
}

// TRLC-LINKS: REQ-SIM-002
/// A float multiply with an ALU operation: both read before either writes; the ALU result
/// wins on a shared destination.
fn fmul_alu(pe: &mut Pe, (c, m): (Compute, Mode), f: &mut Flags) {
    let Compute::MulAlu {
        alu: aa,
        rm,
        ra,
        xm,
        ym,
        xa,
        ya,
        ..
    } = c
    else {
        return;
    };
    let vm = fmul_out(
        pe,
        UnitOp {
            op: (),
            rn: rm,
            rx: xm,
            ry: ym,
            m,
        },
        f,
    );
    let o = UnitOp {
        op: mf_alu(aa),
        rn: ra,
        rx: xa,
        ry: ya,
        m,
    };
    let out = alu_out(pe, o, f);
    set_reg(pe, rm, Some(vm));
    set_reg(pe, ra, out.reg40());
}

// TRLC-LINKS: REQ-SIM-002
/// Execute the compute part of an instruction on one PE. `pe` is the state before the
/// instruction.
pub fn exec(pe: &Pe, op: &Op, m: Mode) -> PeWrites {
    let mut w = PeWrites {
        flags: Flags {
            astat: pe.astat,
            stky: pe.stky,
        },
        bff: pe.bff,
        ..Default::default()
    };
    match *op {
        Op::None => {}
        Op::Short(s) => exec_compute(pe, (s.to_compute(), m), &mut w),
        Op::Compute(c) => exec_compute(pe, (c, m), &mut w),
        Op::ShiftImm(ShiftImm::Op { op, rn, rx, data12 }) => {
            run_shift(pe, (op, rn, rx, Y::Imm(data12)), &mut w)
        }
        Op::ShiftImm(ShiftImm::Invalid { .. }) => {}
    }
    w
}

// TRLC-LINKS: REQ-SIM-002
/// Run shifter operation `op` (Rn, Rx) with `y` into `w`.
fn run_shift(pe: &Pe, (op, rn, rx, y): (sharc_isa::compute::ShiftOp, u8, u8, Y), w: &mut PeWrites) {
    let s = shifter::ShiftIn {
        op,
        x: pe.fx(rx),
        y,
        rn: pe.fx(rn),
        av: pe.astat & A::AV != 0,
    };
    if let Some(r) = shifter::exec(s, &mut w.bff, &mut w.flags) {
        w.reg(rn, (r as u64) << 8, Unit::Shifter);
    }
}

// TRLC-LINKS: REQ-SIM-002
fn exec_compute(pe: &Pe, (c, m): (Compute, Mode), w: &mut PeWrites) {
    match c {
        Compute::Nop | Compute::Invalid(_) => {}
        Compute::Alu { op, rn, rx, ry } => run_alu(pe, UnitOp { op, rn, rx, ry, m }, w),
        Compute::Mul { op, rn, rx, ry } => run_mul(pe, UnitOp { op, rn, rx, ry, m }, w),
        Compute::Shift { op, rn, rx, ry } => run_shift(pe, (op, rn, rx, Y::Reg(pe.fx(ry))), w),
        Compute::MrMove { to_mr, part, dreg } => mr_move(pe, (to_mr, part, dreg), w),
        _ => exec_multifunction(pe, (c, m), w),
    }
}

// TRLC-LINKS: REQ-SIM-002
/// A transfer between a data register and an MR part.
fn mr_move(pe: &Pe, (to_mr, part, dreg): (bool, sharc_isa::compute::MrPart, u8), w: &mut PeWrites) {
    let idx = (part.mr == Mr::Mrb) as usize;
    if to_mr {
        w.mr = Some((idx, mul::mr_write(pe.mr[idx], part, pe.fx(dreg))));
    } else {
        w.reg(dreg, mul::mr_read(pe.mr[idx], part), Unit::Mul);
    }
    mul::mr_move_flags(&mut w.flags);
}

// TRLC-LINKS: REQ-SIM-002
/// Dual add/subtract and the multifunction computes.
fn exec_multifunction(pe: &Pe, (c, m): (Compute, Mode), w: &mut PeWrites) {
    match c {
        Compute::DualAddSub {
            float,
            ra,
            rs,
            rx,
            ry,
        } => {
            let d = DualOp {
                float,
                ra,
                rs,
                rx,
                ry,
                m,
            };
            dual(pe, d, w)
        }
        Compute::MulAlu { .. } => mul_alu(pe, (c, m), w),
        Compute::MulDualAddSub { .. } => mul_dual(pe, (c, m), w),
        _ => {}
    }
}

// TRLC-LINKS: REQ-SIM-002
/// A multiplier operation with an ALU operation (fixed or float).
fn mul_alu(pe: &Pe, (c, m): (Compute, Mode), w: &mut PeWrites) {
    let Compute::MulAlu {
        mul: mm,
        alu: aa,
        rm,
        ra,
        xm,
        ym,
        xa,
        ya,
    } = c
    else {
        return;
    };
    let mo = UnitOp {
        op: mf_mul(mm),
        rn: rm,
        rx: xm,
        ry: ym,
        m,
    };
    run_mul(pe, mo, w);
    let ao = UnitOp {
        op: mf_alu(aa),
        rn: ra,
        rx: xa,
        ry: ya,
        m,
    };
    run_alu(pe, ao, w);
}

// TRLC-LINKS: REQ-SIM-002
/// A multiply with a dual add/subtract (fixed or float).
fn mul_dual(pe: &Pe, (c, m): (Compute, Mode), w: &mut PeWrites) {
    let Compute::MulDualAddSub {
        float,
        rm,
        ra,
        rs,
        xm,
        ym,
        xa,
        ya,
    } = c
    else {
        return;
    };
    let op = if float {
        MulOp::FMul
    } else {
        mf_mul(MfMul::Mul)
    };
    let mo = UnitOp {
        op,
        rn: rm,
        rx: xm,
        ry: ym,
        m,
    };
    run_mul(pe, mo, w);
    let d = DualOp {
        float,
        ra,
        rs,
        rx: xa,
        ry: ya,
        m,
    };
    dual(pe, d, w);
}

/// A dual add/subtract: `ra = rx + ry`, `rs = rx - ry`, fixed or float.
#[derive(Clone, Copy, Debug)]
struct DualOp {
    float: bool,
    ra: u8,
    rs: u8,
    rx: u8,
    ry: u8,
    m: Mode,
}

// TRLC-LINKS: REQ-SIM-002
/// Dual add/subtract: both ALU results, flags ORed (PGR 3-33).
fn dual(pe: &Pe, d: DualOp, w: &mut PeWrites) {
    let (add, sub) = if d.float {
        (AluOp::FAdd, AluOp::FSub)
    } else {
        (AluOp::Add, AluOp::Sub)
    };
    let base = w.flags;
    let mut fa = base;
    let mut fs = base;
    let unit = |op| UnitOp {
        op,
        rn: 0,
        rx: d.rx,
        ry: d.ry,
        m: d.m,
    };
    let oa = alu_out(pe, unit(add), &mut fa);
    let os = alu_out(pe, unit(sub), &mut fs);
    w.flags.astat = (base.astat & !A::ALU) | ((fa.astat | fs.astat) & A::ALU);
    w.flags.stky = fa.stky | fs.stky;
    // Ra before Rs: if both name the same register the subtraction result is kept (open
    // question #dual-same-reg)
    if let Some(v) = oa.reg40() {
        w.reg(d.ra, v, Unit::Alu);
    }
    if let Some(v) = os.reg40() {
        w.reg(d.rs, v, Unit::Alu);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::float::{from_f32, to_f32};

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn multifunction_float() {
        // F8 = F0*F4, F12 = F8 + F12 style (PGR 3-34): reads before writes
        let mut pe = Pe::default();
        pe.r[0] = from_f32(2.0);
        pe.r[4] = from_f32(3.0);
        pe.r[8] = from_f32(1.0);
        pe.r[12] = from_f32(10.0);
        let c = Compute::MulAlu {
            mul: MfMul::FMul,
            alu: MfAlu::FAdd,
            rm: 8,
            ra: 12,
            xm: 0,
            ym: 4,
            xa: 8,
            ya: 12,
        };
        let w = exec(&pe, &Op::Compute(c), Mode::default());
        w.commit(&mut pe);
        assert_eq!(to_f32(pe.r[8]), 6.0);
        assert_eq!(to_f32(pe.r[12]), 11.0);
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn precedence_alu_over_mul() {
        let mut pe = Pe::default();
        pe.r[0] = 2 << 8;
        pe.r[4] = 3 << 8;
        pe.r[8] = 5 << 8;
        pe.r[12] = 7 << 8;
        let c = Compute::MulAlu {
            mul: MfMul::Mul,
            alu: MfAlu::Add,
            rm: 1,
            ra: 1,
            xm: 0,
            ym: 4,
            xa: 8,
            ya: 12,
        };
        let w = exec(&pe, &Op::Compute(c), Mode::default());
        w.commit(&mut pe);
        assert_eq!(pe.r[1], 12 << 8);
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn dual_add_sub_or_flags() {
        let mut pe = Pe::default();
        pe.r[1] = 5 << 8;
        pe.r[2] = 5 << 8;
        let c = Compute::DualAddSub {
            float: false,
            ra: 3,
            rs: 4,
            rx: 1,
            ry: 2,
        };
        let w = exec(&pe, &Op::Compute(c), Mode::default());
        w.commit(&mut pe);
        assert_eq!((pe.r[3] >> 8, pe.r[4] >> 8), (10, 0));
        assert!(pe.astat & A::AZ != 0); // from the subtraction
    }
}
