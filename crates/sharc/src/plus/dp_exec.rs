// ENGMODEL-OWNER-UNIT: FU-SHARC
//! SHARC+ 64-bit float computes on a processing element: register pairs, status flags and
//! the dispatch of `sharc_isa::dp::DpOp` (PRM rev 1.5 Table 3-13, pages 20-22..20-36,
//! 23-2..23-4). The arithmetic is in `plus::dp`.
//!
//! A pair `Fx:y` (x odd, y = x - 1) holds the high word in the 32-bit field of the odd
//! register and the low word in the even one (PRM 3-25, figure 3-11).

use crate::alu::{Flags, Mode, Out};
use crate::float;
use crate::pe::{Pe, PeWrites, Unit};
use crate::plus::dp::{self, FixHow, Res, D, NAN64};
use crate::regs::{astat as A, stky as S};
use sharc_isa::dp::DpOp;

/// One 64-bit operation on one PE (the state before the instruction).
#[derive(Debug)]
pub struct Ctx<'a> {
    pub pe: &'a Pe,
    pub op: DpOp,
    pub mode: Mode,
}

impl Ctx<'_> {
    // TRLC-LINKS: REQ-SIM-002
    /// Register pair whose field (the even register) is `y`.
    fn pair(&self, y: u8) -> D {
        let p = (self.pe.fx(y | 1) as u64) << 32 | self.pe.fx(y & !1) as u64;
        dp::unpack(p)
    }
    // TRLC-LINKS: REQ-SIM-002
    fn dx(&self) -> D {
        self.pair(self.op.rx)
    }
    // TRLC-LINKS: REQ-SIM-002
    fn dy(&self) -> D {
        self.pair(self.op.ry)
    }
    // TRLC-LINKS: REQ-SIM-002
    /// A 32/40-bit float operand, widened.
    fn fl(&self, r: u8) -> D {
        dp::widen(float::unpack(self.pe.r[r as usize & 15], self.mode.rnd))
    }
    // TRLC-LINKS: REQ-SIM-002
    /// The fixed-point Ry.
    fn ry(&self) -> i32 {
        self.pe.fx(self.op.ry) as i32
    }
    // TRLC-LINKS: REQ-SIM-002
    fn trunc(&self) -> bool {
        self.mode.rnd.trunc
    }
    // TRLC-LINKS: REQ-SIM-002
    fn by(&self) -> bool {
        self.op.template().ends_with("BY Ry")
    }
}

// TRLC-LINKS: REQ-SIM-002
fn write_pair(w: &mut PeWrites, n: u8, v: u64) {
    w.reg(n & !1, (v as u32 as u64) << 8, Unit::Alu);
    w.reg(n | 1, (v >> 32) << 8, Unit::Alu);
}

// TRLC-LINKS: REQ-SIM-002
/// Set or clear status bits, and the sticky bits of those set.
fn status(f: &mut Flags, set: &[(u32, bool)], sticky: &[(u32, bool)]) {
    for &(b, on) in set {
        f.set(b, on);
    }
    for &(b, on) in sticky {
        if on {
            f.stky |= b;
        }
    }
}

// TRLC-LINKS: REQ-SIM-002
/// ALU flags of a 64-bit float result (PRM 20-22..20-27, 20-33..20-35).
fn alu_flags(f: &mut Flags, r: Res) {
    let zero = r.v & !(1 << 63) == 0;
    status(
        f,
        &[
            (A::AZ, zero || r.exc.underflow),
            (A::AN, r.v >> 63 != 0 && r.v != NAN64),
            (A::AV, r.exc.overflow),
            (A::AC, false),
            (A::AS, false),
            (A::AI, r.invalid),
            (A::AF, true),
        ],
        &[
            (S::AUS, r.exc.underflow),
            (S::AVS, r.exc.overflow),
            (S::AIS, r.invalid),
        ],
    );
}

// TRLC-LINKS: REQ-SIM-002
fn alu_res(c: &Ctx, w: &mut PeWrites, r: Res) {
    alu_flags(&mut w.flags, r);
    write_pair(w, c.op.rn, r.v);
}

// TRLC-LINKS: REQ-SIM-002
/// Multiplier flags of a 64-bit result (PRM 23-2..23-4).
fn mul_res(c: &Ctx, w: &mut PeWrites, r: Res) {
    status(
        &mut w.flags,
        &[
            (A::MN, r.v >> 63 != 0 && !dp::unpack(r.v).is_nan()),
            (A::MV, r.exc.overflow),
            (A::MU, r.exc.underflow),
            (A::MI, r.invalid),
        ],
        &[
            (S::MVS, r.exc.overflow),
            (S::MUS, r.exc.underflow),
            (S::MIS, r.invalid),
        ],
    );
    write_pair(w, c.op.rn, r.v);
    // the MR register is "not valid" afterwards (PRM 23-2): left as it was
    w.fmul = true;
}

// TRLC-LINKS: REQ-SIM-002
fn add(c: &Ctx, w: &mut PeWrites) {
    alu_res(c, w, dp::add(c.dx(), c.dy(), c.trunc()));
}

// TRLC-LINKS: REQ-SIM-002
fn sub(c: &Ctx, w: &mut PeWrites) {
    alu_res(c, w, dp::add(c.dx(), c.dy().negated(), c.trunc()));
}

// TRLC-LINKS: REQ-SIM-002
/// `COMP(Fx:y, Fz:w)` (PRM 20-24).
fn comp(c: &Ctx, w: &mut PeWrites) {
    let (un, eq, lt) = dp::cmp(c.dx(), c.dy());
    status(
        &mut w.flags,
        &[
            (A::AZ, eq),
            (A::AN, lt),
            (A::AV, false),
            (A::AC, false),
            (A::AS, false),
            (A::AI, un),
            (A::AF, true),
        ],
        &[(S::AIS, un)],
    );
    crate::alu::cacc_push(&mut w.flags, !(un || eq || lt));
}

// TRLC-LINKS: REQ-SIM-002
/// `-Fx:y`, `ABS Fx:y`, `PASS Fx:y` (PRM 20-25, 20-26): exact sign operations.
fn sign_op(c: &Ctx, w: &mut PeWrites) {
    let d = c.dx();
    let p = d.pack();
    let v = match (d.is_nan(), c.op.template()) {
        (true, _) => NAN64,
        (_, "Dn = -Dx") => p ^ 1 << 63,
        (_, "Dn = ABS Dx") => p & !(1 << 63),
        _ => p,
    };
    let r = Res {
        v,
        invalid: d.is_nan(),
        ..Res::default()
    };
    alu_res(c, w, r);
    if c.op.template() == "Dn = ABS Dx" {
        // ABS: AN cleared, AS = input negative (PRM 20-25)
        w.flags.set(A::AN, false);
        w.flags.set(A::AS, d.is_neg() && !d.is_nan());
    }
}

// TRLC-LINKS: REQ-SIM-002
/// `Rn = FIX/TRUNC Fx:y [BY Ry]` (PRM 20-28..20-32).
fn fix(c: &Ctx, w: &mut PeWrites) {
    let how = FixHow {
        scale: if c.by() { c.ry() } else { 0 },
        toward_zero: c.op.template().starts_with("Rn = TRUNC"),
        mode: c.mode,
    };
    let o = how.fix(c.dx());
    let fixed = match o.out {
        Out::Fixed(v) => Some(v),
        _ => None,
    };
    let v = fixed.unwrap_or(u32::MAX);
    status(
        &mut w.flags,
        &[
            (A::AZ, fixed == Some(0)),
            (A::AN, v >> 31 != 0),
            (A::AV, o.av),
            (A::AC, false),
            (A::AS, false),
            (A::AI, o.ai),
            (A::AF, true),
        ],
        &[(S::AUS, o.aus), (S::AVS, o.av), (S::AIS, o.ai)],
    );
    if let Some(r) = o.out.reg40() {
        w.reg(c.op.rn, r, Unit::Alu);
    }
}

// TRLC-LINKS: REQ-SIM-002
/// `Fm:n = FLOAT Rx [BY Ry]` (PRM 20-33, 20-34): FLOAT Rx is exact, AV cannot occur.
fn float_op(c: &Ctx, w: &mut PeWrites) {
    let scale = if c.by() { c.ry() } else { 0 };
    let r = dp::float_of(c.pe.fx(c.op.rx), scale, c.trunc());
    alu_res(c, w, r);
}

// TRLC-LINKS: REQ-SIM-002
/// `Fm:n = CVT Fx` (PRM 20-35): exact.
fn cvt_up(c: &Ctx, w: &mut PeWrites) {
    let d = c.fl(c.op.rx);
    let r = Res {
        v: d.pack(),
        invalid: d.is_nan(),
        ..Res::default()
    };
    alu_res(c, w, r);
}

// TRLC-LINKS: REQ-SIM-002
/// `Fn = CVT Fx:y` (PRM 20-36).
fn cvt_down(c: &Ctx, w: &mut PeWrites) {
    let (v, nan_in, exc) = dp::narrow(c.dx(), c.mode.rnd);
    status(
        &mut w.flags,
        &[
            (A::AZ, v & 0x7F_FFFF_FFFF == 0 && !nan_in),
            (A::AN, v >> 39 != 0 && v != float::NAN40),
            (A::AV, exc.overflow),
            (A::AC, false),
            (A::AS, false),
            (A::AI, nan_in),
            (A::AF, true),
        ],
        &[
            (S::AUS, exc.underflow),
            (S::AVS, exc.overflow),
            (S::AIS, nan_in),
        ],
    );
    let v = if c.mode.rnd.rnd32 { v & !0xFF } else { v };
    w.reg(c.op.rn, v, Unit::Alu);
}

// TRLC-LINKS: REQ-SIM-002
fn scalb(c: &Ctx, w: &mut PeWrites) {
    alu_res(c, w, dp::scalb(c.dx(), c.ry(), c.trunc()));
}

// TRLC-LINKS: REQ-SIM-002
fn mul_dd(c: &Ctx, w: &mut PeWrites) {
    mul_res(c, w, dp::mul(c.dx(), c.dy(), c.trunc()));
}

// TRLC-LINKS: REQ-SIM-002
fn mul_df(c: &Ctx, w: &mut PeWrites) {
    mul_res(c, w, dp::mul(c.dx(), c.fl(c.op.ry), c.trunc()));
}

// TRLC-LINKS: REQ-SIM-002
fn mul_ff(c: &Ctx, w: &mut PeWrites) {
    mul_res(c, w, dp::mul(c.fl(c.op.rx), c.fl(c.op.ry), c.trunc()));
}

type Handler = fn(&Ctx, &mut PeWrites);

/// The semantics of each `sharc_isa::dp::DP_OPS` template.
const HANDLERS: &[(&str, Handler)] = &[
    ("Dn = Dx + Dy", add),
    ("Dn = Dx - Dy", sub),
    ("COMP(Dx, Dy)", comp),
    ("Dn = -Dx", sign_op),
    ("Dn = ABS Dx", sign_op),
    ("Dn = PASS Dx", sign_op),
    ("Rn = FIX Dx", fix),
    ("Rn = FIX Dx BY Ry", fix),
    ("Rn = TRUNC Dx", fix),
    ("Rn = TRUNC Dx BY Ry", fix),
    ("Dn = FLOAT Rx", float_op),
    ("Dn = FLOAT Rx BY Ry", float_op),
    ("Dn = CVT Fx", cvt_up),
    ("Fn = CVT Dx", cvt_down),
    ("Dn = SCALB Dx BY Ry", scalb),
    ("Dn = Dx * Dy", mul_dd),
    ("Dn = Dx * Fy", mul_df),
    ("Dn = Fx * Fy", mul_ff),
];

// TRLC-LINKS: REQ-SIM-002
/// Run one 64-bit operation into `w`.
pub fn exec(c: &Ctx, w: &mut PeWrites) {
    let t = c.op.template();
    match HANDLERS.iter().find(|h| h.0 == t) {
        Some(&(_, h)) => h(c, w),
        None => unreachable!("64-bit operation {t} without semantics"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-002
    /// Every operation of the shared table has semantics here.
    #[test]
    fn every_op_has_a_handler() {
        for (_, _, t, _) in sharc_isa::dp::DP_OPS {
            assert!(HANDLERS.iter().any(|h| h.0 == *t), "{t}");
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A pair's high word is the odd register's 32-bit field (PRM 3-25, figure 3-11).
    #[test]
    fn register_pairs() {
        let mut pe = Pe::default();
        let x = 2.5f64.to_bits();
        pe.r[3] = (x >> 32) << 8;
        pe.r[2] = (x as u32 as u64) << 8;
        let op = DpOp::parse("F5:4 = F3:2 + F3:2").unwrap();
        let mut w = PeWrites::default();
        let c = Ctx {
            pe: &pe,
            op,
            mode: Mode::default(),
        };
        exec(&c, &mut w);
        w.commit(&mut pe);
        let r = (pe.fx(5) as u64) << 32 | pe.fx(4) as u64;
        assert_eq!(f64::from_bits(r), 5.0);
    }
}
