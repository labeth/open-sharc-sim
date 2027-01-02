// ENGMODEL-OWNER-UNIT: FU-SHARC
//! ALU operations, fixed and floating point (PGR 11-2..11-48, tables 3-2 and 3-3).

use crate::float::{self, Rnd, F, NAN40};
use crate::regs::{astat as A, stky as S};
use sharc_isa::compute::AluOp;

/// Mode bits the computation units use (effective MODE1).
#[derive(Clone, Copy, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Mode {
    pub alusat: bool,
    pub rnd: Rnd,
}

/// Working copy of one PE's status registers during a compute.
#[derive(Clone, Copy, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Flags {
    pub astat: u32,
    pub stky: u32,
}

impl Flags {
    // TRLC-LINKS: REQ-SIM-002
    pub(crate) fn set(&mut self, bit: u32, on: bool) {
        if on {
            self.astat |= bit;
        } else {
            self.astat &= !bit;
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    fn sticky(&mut self, bit: u32, on: bool) {
        if on {
            self.stky |= bit;
        }
    }
}

/// ALU result written to the register file.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Out {
    /// 32-bit fixed result (to bits 39-8, LSBs cleared).
    Fixed(u32),
    /// 40-bit float result.
    Float(u64),
    /// No result (COMP).
    None,
}

impl Out {
    // TRLC-LINKS: REQ-SIM-002
    /// The 40-bit register image.
    pub fn reg40(self) -> Option<u64> {
        match self {
            Out::Fixed(v) => Some((v as u64) << 8),
            Out::Float(v) => Some(v & float::MASK40),
            Out::None => None,
        }
    }
}

/// The operands of an ALU operation: `x` and `y` (32-bit fields for fixed point, 40-bit
/// register images for floating point) in mode `m`.
#[derive(Clone, Copy, Debug)]
pub struct AluIn<T> {
    pub op: AluOp,
    pub x: T,
    pub y: T,
    pub m: Mode,
}

/// The adder's result: sum, carry out, two's-complement overflow.
#[derive(Clone, Copy, Debug)]
struct Sum {
    r: u32,
    c: bool,
    v: bool,
}

// TRLC-LINKS: REQ-SIM-002
/// The adder: x + y + cin with carry out and two's-complement overflow (PGR 11-2: "AV set if the
/// XOR of the carries of the two most significant adder stages is 1").
fn adder(x: u32, y: u32, cin: u32) -> Sum {
    let wide = x as u64 + y as u64 + cin as u64;
    let r = wide as u32;
    let c_out = wide >> 32 != 0;
    let c_in31 = ((x & 0x7FFF_FFFF) as u64 + (y & 0x7FFF_FFFF) as u64 + cin as u64) >> 31 != 0;
    Sum {
        r,
        c: c_out,
        v: c_out != c_in31,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// The saturated result of an overflow (PGR 3-37): both operands had the same sign as `x`,
/// the result's sign flipped.
fn saturated(x: u32) -> u32 {
    if x as i32 >= 0 {
        0x7FFF_FFFF
    } else {
        0x8000_0000
    }
}

// TRLC-LINKS: REQ-SIM-002
/// ASTAT of a fixed-point result `s.r` with overflow `s.v` and carry `s.c`; AOS on overflow.
fn fixed_flags(f: &mut Flags, s: Sum) {
    f.set(A::AZ, s.r == 0);
    f.set(A::AN, s.r >> 31 != 0);
    f.set(A::AV, s.v);
    f.set(A::AC, s.c);
    f.set(A::AS, false);
    f.set(A::AI, false);
    f.set(A::AF, false);
    f.sticky(S::AOS, s.v);
}

// TRLC-LINKS: REQ-SIM-002
/// A logic or min/max result: no overflow, no carry.
fn logic_flags(f: &mut Flags, r: u32) {
    fixed_flags(
        f,
        Sum {
            r,
            c: false,
            v: false,
        },
    );
}

// TRLC-LINKS: REQ-SIM-002
pub(crate) fn cacc_push(f: &mut Flags, gt: bool) {
    let c = (f.astat >> 24) as u8;
    let c = (c >> 1) | (gt as u8) << 7;
    f.astat = (f.astat & 0x00FF_FFFF) | (c as u32) << 24;
}

// TRLC-LINKS: REQ-SIM-002
/// Fixed-point ALU operation on the 32-bit fields `a.x`, `a.y` (PGR 11-3..11-22).
pub fn fixed(a: AluIn<u32>, f: &mut Flags) -> Out {
    use AluOp::*;
    let ci = (f.astat & A::AC != 0) as u32;
    if let Some(ops) = adder_operands(&a, ci) {
        return arith(ops, a.m, f);
    }
    match a.op {
        Abs => abs(a.x, a.m, f),
        Avg => avg(a, f),
        Comp | CompU => compare(a, f),
        Pass | And | Or | Xor | Not | Min | Max | Clip => {
            let r = logic_value(a.op, a.x, a.y);
            logic_flags(f, r);
            Out::Fixed(r)
        }
        _ => unreachable!("float op in fixed ALU"),
    }
}

// TRLC-LINKS: REQ-SIM-002
/// The adder inputs (x, y, carry in) of the add-type operations.
fn adder_operands(a: &AluIn<u32>, ci: u32) -> Option<(u32, u32, u32)> {
    binary_operands(a, ci).or_else(|| unary_operands(a.op, a.x, ci))
}

// TRLC-LINKS: REQ-SIM-002
/// ADD, SUB and their carry forms.
fn binary_operands(a: &AluIn<u32>, ci: u32) -> Option<(u32, u32, u32)> {
    use AluOp::*;
    let (x, y) = (a.x, a.y);
    match a.op {
        Add => Some((x, y, 0)),
        Sub => Some((x, !y, 1)),
        AddCi => Some((x, y, ci)),
        SubCi => Some((x, !y, ci)),
        _ => None,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// PASS with carry, increment, decrement and negate.
fn unary_operands(op: AluOp, x: u32, ci: u32) -> Option<(u32, u32, u32)> {
    use AluOp::*;
    match op {
        PassCi => Some((x, 0, ci)),
        PassCiM1 => Some((x, 0xFFFF_FFFF, ci)),
        Inc => Some((x, 0, 1)),
        Dec => Some((x, 0xFFFF_FFFF, 0)),
        Neg => Some((0, !x, 1)),
        _ => None,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// An add-type operation, saturated on overflow when ALUSAT.
fn arith((x, y, cin): (u32, u32, u32), m: Mode, f: &mut Flags) -> Out {
    let s = adder(x, y, cin);
    let r = if s.v && m.alusat { saturated(x) } else { s.r };
    fixed_flags(f, Sum { r, ..s });
    Out::Fixed(r)
}

// TRLC-LINKS: REQ-SIM-002
/// ABS (PGR 11-14): AS = input sign; result, AN, AV, AC from the negation adder when the
/// input is negative (open question #abs-flags).
fn abs(x: u32, m: Mode, f: &mut Flags) -> Out {
    let negin = x >> 31 != 0;
    let s = if negin {
        adder(0, !x, 1)
    } else {
        Sum {
            r: x,
            c: false,
            v: false,
        }
    };
    let r = if s.v && m.alusat { 0x7FFF_FFFF } else { s.r };
    fixed_flags(f, Sum { r, ..s });
    f.set(A::AS, negin);
    Out::Fixed(r)
}

// TRLC-LINKS: REQ-SIM-002
/// AVG (PGR 11-6): (Rx + Ry)/2, rounding per MODE1.TRUNC; AV cleared, AC = adder carry.
fn avg(a: AluIn<u32>, f: &mut Flags) -> Out {
    let (x, y) = (a.x, a.y);
    let s = x as i32 as i64 + y as i32 as i64;
    let c = (x as u64 + y as u64) >> 32 != 0;
    let r = avg_round(s, a.m.rnd.trunc) as u32;
    fixed_flags(f, Sum { r, c, v: false });
    Out::Fixed(r)
}

// TRLC-LINKS: REQ-SIM-002
/// Half of `s`: an odd sum rounds toward zero with `trunc` (open question #avg-trunc), else
/// to the even neighbour.
fn avg_round(s: i64, trunc: bool) -> i64 {
    if s & 1 == 0 {
        return s >> 1;
    }
    if trunc {
        return if s < 0 { (s + 1) >> 1 } else { s >> 1 };
    }
    let lo = s >> 1; // floor
    if lo & 1 == 0 {
        lo
    } else {
        lo + 1
    }
}

// TRLC-LINKS: REQ-SIM-002
/// COMP and COMPU: AZ equal, AN less; the comparison accumulator.
fn compare(a: AluIn<u32>, f: &mut Flags) -> Out {
    let (x, y) = (a.x, a.y);
    let lt = if a.op == AluOp::Comp {
        (x as i32) < (y as i32)
    } else {
        x < y
    };
    let eq = x == y;
    f.set(A::AZ, eq);
    f.set(A::AN, lt);
    for b in [A::AV, A::AC, A::AS, A::AI, A::AF] {
        f.set(b, false);
    }
    cacc_push(f, !eq && !lt);
    Out::None
}

// TRLC-LINKS: REQ-SIM-002
/// PASS and the logic operations; MIN, MAX and CLIP.
fn logic_value(op: AluOp, x: u32, y: u32) -> u32 {
    use AluOp::*;
    match op {
        Pass => x,
        And => x & y,
        Or => x | y,
        Xor => x ^ y,
        Not => !x,
        _ => min_max_value(op, x, y),
    }
}

// TRLC-LINKS: REQ-SIM-002
/// MIN, MAX and CLIP (PGR 11-20..11-22): |x| < |y| ? x : (x >= 0 ? |y| : -|y|). The magnitude of
/// 0x80000000 is taken as 2^31 (docs/open-questions.md, #clip-minimum).
fn min_max_value(op: AluOp, x: u32, y: u32) -> u32 {
    match op {
        AluOp::Min => (x as i32).min(y as i32) as u32,
        AluOp::Max => (x as i32).max(y as i32) as u32,
        _ => {
            let ax = (x as i32 as i64).abs();
            let ay = (y as i32 as i64).abs();
            if ax < ay {
                x
            } else if (x as i32) >= 0 {
                ay as u32
            } else {
                (-ay) as u32
            }
        }
    }
}

// TRLC-LINKS: REQ-SIM-002
/// ASTAT and STKY of a floating-point result `res.v` (`res.invalid`: a NaN operand).
fn float_flags(f: &mut Flags, res: float::Res) {
    let (v, exc) = (res.v, res.exc);
    let zero = v & 0x7F_FFFF_FFFF == 0;
    f.set(A::AZ, zero || exc.underflow);
    f.set(A::AN, v >> 39 != 0 && v != NAN40);
    f.set(A::AV, exc.overflow);
    f.set(A::AC, false);
    f.set(A::AS, false);
    f.set(A::AI, res.invalid);
    f.set(A::AF, true);
    f.sticky(S::AUS, exc.underflow);
    f.sticky(S::AVS, exc.overflow);
    f.sticky(S::AIS, res.invalid);
}

// TRLC-LINKS: REQ-SIM-002
/// A result without exceptions.
fn res(v: u64, invalid: bool) -> float::Res {
    float::Res {
        v,
        invalid,
        exc: float::Exc::default(),
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Result of an exact operation (no rounding) honouring RND32 output truncation.
fn exact(f: F, r: Rnd) -> u64 {
    let v = float::pack(f);
    if r.rnd32 {
        v & !0xFF
    } else {
        v
    }
}

// TRLC-LINKS: REQ-SIM-002
/// FADD/FSUB/FABS(+/-)/FAVG (PGR 11-19..11-24).
#[inline]
fn float_addsub(a: AluIn<u64>, f: &mut Flags) -> Out {
    use AluOp::*;
    let op = a.op;
    let mut res = float::add_v(
        [a.x, a.y],
        float::AddOp {
            sub: matches!(op, FSub | FAbsSub),
            half: op == FAvg,
        },
        a.m.rnd,
    );
    if matches!(op, FAbsAdd | FAbsSub) && res.v != NAN40 {
        res.v &= !(1 << 39);
    }
    float_flags(f, res);
    if op == FAvg {
        // PGR 11-23: AV cleared, no AVS
        f.set(A::AV, false);
    }
    Out::Float(res.v)
}

/// The operands of a floating-point operation, classified: `x`, `y`, the register images
/// `xv`, `yv`, fixed-point Ry, and the mode.
#[derive(Clone, Copy, Debug)]
struct FloatIn {
    op: AluOp,
    x: F,
    y: F,
    xv: u64,
    ry: i32,
    m: Mode,
}

// TRLC-LINKS: REQ-SIM-002
/// Floating-point ALU operation on 40-bit register images (PGR 11-19..11-48).
pub fn float(a: AluIn<u64>, f: &mut Flags) -> Out {
    use AluOp::*;
    let r = a.m.rnd;
    if matches!(a.op, FAdd | FSub | FAbsAdd | FAbsSub | FAvg) {
        return float_addsub(a, f);
    }
    let fi = FloatIn {
        op: a.op,
        x: float::unpack(a.x, r),
        y: float::unpack(a.y, r),
        xv: a.x,
        ry: (a.y >> 8) as u32 as i32, // fixed-point Ry
        m: a.m,
    };
    match a.op {
        FComp | FNeg | FAbs | FPass | Copysign | FMin | FMax | FClip => float_sign_ops(&fi, f),
        Recips => recips(fi.x, f),
        Rsqrts => rsqrts(fi.x, f),
        _ => float_conversions(&fi, f),
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Comparison, sign and selection operations.
fn float_sign_ops(fi: &FloatIn, f: &mut Flags) -> Out {
    use AluOp::*;
    match fi.op {
        FComp => fcomp(fi.x, fi.y, f),
        FNeg | FAbs | FPass => fsign(fi, f),
        _ => {
            let nan = fi.x.is_nan() || fi.y.is_nan();
            let v = if nan { NAN40 } else { select(fi) };
            float_flags(f, res(v, nan));
            Out::Float(v)
        }
    }
}

// TRLC-LINKS: REQ-SIM-002
/// COPYSIGN, FMIN, FMAX and FCLIP of non-NaN operands.
fn select(fi: &FloatIn) -> u64 {
    if fi.op == AluOp::Copysign {
        (exact(fi.x, fi.m.rnd) & !(1 << 39)) | (fi.y.is_neg() as u64) << 39
    } else {
        min_max_clip(fi)
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Rounding, scaling, mantissa/exponent extraction and conversions.
fn float_conversions(fi: &FloatIn, f: &mut Flags) -> Out {
    use AluOp::*;
    match fi.op {
        FRnd => frnd(fi.xv, fi.m.rnd, f),
        Scalb => scalb(fi, f),
        Mant => mant(fi.x, f),
        Logb => logb(fi.x, fi.m, f),
        Fix | FixBy | Trunc | TruncBy => fix(fi.x, fix_how(fi), f),
        Float | FloatBy => float_of(fi, f),
        _ => unreachable!("fixed op in float ALU"),
    }
}

// TRLC-LINKS: REQ-SIM-002
/// How FIX, FIX BY, TRUNC and TRUNC BY convert.
fn fix_how(fi: &FloatIn) -> FixHow {
    use AluOp::*;
    let scale = if matches!(fi.op, FixBy | TruncBy) {
        fi.ry
    } else {
        0
    };
    FixHow {
        scale,
        always_trunc: matches!(fi.op, Trunc | TruncBy),
        m: fi.m,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// FCOMP: AZ equal, AN less, AI and AIS for a NaN; the comparison accumulator.
fn fcomp(x: F, y: F, f: &mut Flags) -> Out {
    let nan = x.is_nan() || y.is_nan();
    let (eq, lt) = if nan { (false, false) } else { fcmp(x, y) };
    f.set(A::AZ, eq);
    f.set(A::AN, lt);
    for b in [A::AV, A::AC, A::AS] {
        f.set(b, false);
    }
    f.set(A::AI, nan);
    f.set(A::AF, true);
    f.sticky(S::AIS, nan);
    cacc_push(f, !nan && !eq && !lt);
    Out::None
}

// TRLC-LINKS: REQ-SIM-002
/// FNEG, FABS (AS = input sign) and FPASS.
fn fsign(fi: &FloatIn, f: &mut Flags) -> Out {
    let x = fi.x;
    let v = match x {
        F::NaN => NAN40,
        _ => {
            let p = exact(x, fi.m.rnd);
            match fi.op {
                AluOp::FNeg => p ^ 1 << 39,
                AluOp::FAbs => p & !(1 << 39),
                _ => p,
            }
        }
    };
    float_flags(f, res(v, x.is_nan()));
    if fi.op == AluOp::FAbs {
        f.set(A::AS, x.is_neg());
    }
    Out::Float(v)
}

// TRLC-LINKS: REQ-SIM-002
/// FMIN, FMAX (MIN(+0, -0) = -0, PGR 11-42) and FCLIP (|x| < |y| ? x : copysign(|y|, x)) of
/// non-NaN operands.
fn min_max_clip(fi: &FloatIn) -> u64 {
    let (x, y, r) = (fi.x, fi.y, fi.m.rnd);
    let (eq, lt) = fcmp(x, y);
    match fi.op {
        AluOp::FMin => exact(min_of(x, y, (eq, lt)), r),
        AluOp::FMax => exact(max_of(x, y, (eq, lt)), r),
        _ => {
            let ay = fabs(y);
            let (_, lt) = fcmp(fabs(x), ay);
            if lt {
                exact(x, r)
            } else {
                (exact(ay, r) & !(1 << 39)) | (x.is_neg() as u64) << 39
            }
        }
    }
}

// TRLC-LINKS: REQ-SIM-002
/// The smaller of `x` and `y` (`cmp`: equal, x < y); of equal values the negative one.
fn min_of(x: F, y: F, (eq, lt): (bool, bool)) -> F {
    if eq {
        if x.is_neg() {
            x
        } else {
            y
        }
    } else if lt {
        x
    } else {
        y
    }
}

// TRLC-LINKS: REQ-SIM-002
/// The larger of `x` and `y` (`cmp`: equal, x < y); of equal values the positive one.
fn max_of(x: F, y: F, (eq, lt): (bool, bool)) -> F {
    if eq {
        if x.is_neg() {
            y
        } else {
            x
        }
    } else if lt {
        y
    } else {
        x
    }
}

// TRLC-LINKS: REQ-SIM-002
/// RND (PGR 11-33): round to a 32-bit boundary by the TRUNC mode. The operand keeps its 8
/// extension LSBs even with RND32 = 1: the input truncation of PGR 3-37 cannot apply to RND,
/// which would otherwise be a no-op. RND of a normal number cannot underflow (AZ of a zero
/// only, 11-27).
fn frnd(xv: u64, r: Rnd, f: &mut Flags) -> Out {
    let x = float::unpack(xv, Rnd { rnd32: false, ..r });
    let (v, exc) = match x {
        F::NaN => (NAN40, float::Exc::default()),
        F::Num { neg, exp, man } => float::round_pack(
            float::Exact {
                neg,
                exp,
                sig: man as u128,
                point: 31,
            },
            Rnd { rnd32: true, ..r },
            false,
        ),
        o => (float::pack(o), float::Exc::default()),
    };
    let exc = float::Exc {
        underflow: false,
        ..exc
    };
    float_flags(
        f,
        float::Res {
            v,
            invalid: x.is_nan(),
            exc,
        },
    );
    Out::Float(v)
}

// TRLC-LINKS: REQ-SIM-002
/// SCALB: the exponent plus fixed-point Ry.
fn scalb(fi: &FloatIn, f: &mut Flags) -> Out {
    let r = fi.m.rnd;
    let (v, exc) = match fi.x {
        F::NaN => (NAN40, float::Exc::default()),
        F::Num { neg, exp, man } => {
            let e = (exp as i64 + fi.ry as i64).clamp(-100_000, 100_000) as i32;
            float::round_pack(
                float::Exact {
                    neg,
                    exp: e,
                    sig: man as u128,
                    point: 31,
                },
                r,
                false,
            )
        }
        o => (exact(o, r), float::Exc::default()),
    };
    float_flags(
        f,
        float::Res {
            v,
            invalid: fi.x.is_nan(),
            exc,
        },
    );
    Out::Float(v)
}

// TRLC-LINKS: REQ-SIM-002
/// MANT (PGR 11-29): 1.31 unsigned magnitude with hidden bit; NaN/Inf -> all ones.
fn mant(x: F, f: &mut Flags) -> Out {
    let (res, av, ai) = match x {
        F::NaN => (0xFFFF_FFFF, false, true),
        F::Inf { .. } => (0xFFFF_FFFF, true, false),
        F::Zero { .. } => (0, false, false),
        F::Num { man, .. } => ((man as u32), false, false),
    };
    f.set(A::AZ, res == 0);
    f.set(A::AN, false);
    f.set(A::AV, av);
    f.set(A::AC, false);
    f.set(A::AS, x.is_neg());
    f.set(A::AI, ai);
    f.set(A::AF, true);
    f.sticky(S::AVS, av);
    f.sticky(S::AIS, ai);
    Out::Fixed(res)
}

// TRLC-LINKS: REQ-SIM-002
/// LOGB (PGR 11-30): the unbiased exponent; infinity and zero saturate with ALUSAT, else
/// give infinities.
fn logb(x: F, m: Mode, f: &mut Flags) -> Out {
    let (out, av, ai): (Out, bool, bool) = match x {
        F::NaN => (Out::Float(NAN40), false, true),
        F::Inf { .. } => (logb_limit(m.alusat, false), true, false),
        F::Zero { .. } => (logb_limit(m.alusat, true), true, false),
        F::Num { exp, .. } => (Out::Fixed(exp as u32), false, false),
    };
    logb_flags(f, out);
    f.set(A::AV, av);
    f.set(A::AC, false);
    f.set(A::AS, false);
    f.set(A::AI, ai);
    f.set(A::AF, true);
    f.sticky(S::AVS, av);
    f.sticky(S::AIS, ai);
    out
}

// TRLC-LINKS: REQ-SIM-002
/// AZ and AN of a LOGB result (a fixed-point one only).
fn logb_flags(f: &mut Flags, out: Out) {
    let fixed = matches!(out, Out::Fixed(_));
    let fixedv = match out {
        Out::Fixed(v) => v,
        Out::Float(v) => (v >> 8) as u32,
        Out::None => 0,
    };
    f.set(A::AZ, fixedv == 0 && fixed);
    f.set(A::AN, fixedv >> 31 != 0 && fixed);
}

// TRLC-LINKS: REQ-SIM-002
/// LOGB of infinity (`neg` false) or zero (`neg` true): the saturated exponent with ALUSAT,
/// else +/- infinity.
fn logb_limit(alusat: bool, neg: bool) -> Out {
    match (alusat, neg) {
        (true, false) => Out::Fixed(0x7FFF_FFFF),
        (true, true) => Out::Fixed(0x8000_0000),
        (false, _) => Out::Float(float::pack_inf(neg)),
    }
}

// TRLC-LINKS: REQ-SIM-002
/// FLOAT (PGR 11-35): always rounds at 40 bits; flags AZ/AN (+AV, AUS, AVS with scaling).
fn float_of(fi: &FloatIn, f: &mut Flags) -> Out {
    let by = fi.op == AluOp::FloatBy;
    let xi = (fi.xv >> 8) as u32 as i32;
    let scale = if by { fi.ry } else { 0 };
    let (v, exc) = if xi == 0 {
        (0, float::Exc::default())
    } else {
        let neg = xi < 0;
        let mag = (xi as i64).unsigned_abs() as u128;
        let e = (31 + scale as i64).clamp(-100_000, 100_000) as i32;
        float::round_pack(
            float::Exact {
                neg,
                exp: e,
                sig: mag,
                point: 31,
            },
            fi.m.rnd,
            true,
        )
    };
    f.set(A::AZ, v & 0x7F_FFFF_FFFF == 0 || exc.underflow);
    f.set(A::AN, v >> 39 != 0);
    f.set(A::AV, by && exc.overflow);
    f.set(A::AC, false);
    f.set(A::AS, false);
    f.set(A::AI, false);
    f.set(A::AF, true);
    if by {
        f.sticky(S::AUS, exc.underflow);
        f.sticky(S::AVS, exc.overflow);
    }
    Out::Float(v)
}

// TRLC-LINKS: REQ-SIM-002
fn fabs(x: F) -> F {
    match x {
        F::Zero { .. } => F::Zero { neg: false },
        F::Num { exp, man, .. } => F::Num {
            neg: false,
            exp,
            man,
        },
        F::Inf { .. } => F::Inf { neg: false },
        F::NaN => F::NaN,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Sign-aware total order key on magnitude.
fn order_key(v: F) -> (i8, i64, u64) {
    let sign = |neg: bool| if neg { -1 } else { 1 };
    match v {
        F::Zero { .. } | F::NaN => (0, 0, 0),
        F::Num { neg, exp, man } => (sign(neg), exp as i64, man),
        F::Inf { neg } => (sign(neg), i64::MAX, 0),
    }
}

// TRLC-LINKS: REQ-SIM-002
/// (equal, x < y) for non-NaN values; +0 == -0.
pub fn fcmp(x: F, y: F) -> (bool, bool) {
    let (sx, ex, mx) = order_key(x);
    let (sy, ey, my) = order_key(y);
    if (sx, ex, mx) == (sy, ey, my) {
        return (true, false);
    }
    let lt = match (sx, sy) {
        (a, b) if a != b => a < b,
        (1, _) => (ex, mx) < (ey, my),
        _ => (ex, mx) > (ey, my),
    };
    (false, lt)
}

/// How FIX/TRUNC converts: scaled by 2^`scale`, always toward zero (TRUNC), in mode `m`.
#[derive(Clone, Copy, Debug)]
struct FixHow {
    scale: i32,
    always_trunc: bool,
    m: Mode,
}

/// The result of a conversion to fixed point and its exceptions: overflow, invalid,
/// pre-rounded magnitude below one (AUS).
#[derive(Clone, Copy, Debug)]
struct FixOut {
    out: Out,
    av: bool,
    ai: bool,
    aus: bool,
}

// TRLC-LINKS: REQ-SIM-002
/// FIX / TRUNC (PGR 11-32..11-34).
fn fix(x: F, how: FixHow, f: &mut Flags) -> Out {
    // TRUNC instruction: toward zero; FIX: TRUNC=1 toward -infinity, TRUNC=0 nearest (PGR 11-32).
    let r = match x {
        F::NaN => fix_out(Out::Float(NAN40), (false, true)),
        F::Inf { neg } => fix_overflow(neg, how.m),
        F::Zero { .. } => fix_out(Out::Fixed(0), (false, false)),
        F::Num { neg, exp, man } => fix_num((neg, exp, man), how),
    };
    let fixedv = match r.out {
        Out::Fixed(v) => v,
        _ => 0xFFFF_FFFF,
    };
    f.set(A::AZ, fixedv == 0 && matches!(r.out, Out::Fixed(_)));
    f.set(A::AN, fixedv >> 31 != 0);
    f.set(A::AV, r.av);
    f.set(A::AC, false);
    f.set(A::AS, false);
    f.set(A::AI, r.ai);
    f.set(A::AF, true);
    f.sticky(S::AUS, r.aus);
    f.sticky(S::AVS, r.av);
    f.sticky(S::AIS, r.ai);
    r.out
}

// TRLC-LINKS: REQ-SIM-002
/// A conversion result with overflow `av` and invalid `ai`, no AUS.
fn fix_out(out: Out, (av, ai): (bool, bool)) -> FixOut {
    FixOut {
        out,
        av,
        ai,
        aus: false,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// An overflowing conversion: the saturated value with ALUSAT, else NaN (invalid).
fn fix_overflow(neg: bool, m: Mode) -> FixOut {
    if m.alusat {
        let v = if neg { 0x8000_0000 } else { 0x7FFF_FFFF };
        fix_out(Out::Fixed(v), (true, false))
    } else {
        fix_out(Out::Float(NAN40), (true, true))
    }
}

// TRLC-LINKS: REQ-SIM-002
/// FIX/TRUNC of a number `man * 2^(exp - 31)` scaled by 2^`how.scale`. AUS: "pre-rounded
/// result between -1.0 and 1.0 except -1, 1, 0" (PGR 11-34), only for |x| < 1.
fn fix_num((neg, exp, man): (bool, i32, u64), how: FixHow) -> FixOut {
    let e = exp as i64 + how.scale as i64;
    let big = e + 127 > 157;
    let mag = fix_round((neg, man, e), how);
    let lim: u128 = if neg { 0x8000_0000 } else { 0x7FFF_FFFF };
    let mut r = if mag > lim {
        fix_overflow(neg, how.m)
    } else {
        let v = if neg {
            (mag as i64).wrapping_neg() as u32
        } else {
            mag as u32
        };
        fix_out(Out::Fixed(v), (false, false))
    };
    r.av |= big;
    r.aus = e < 0;
    r
}

// TRLC-LINKS: REQ-SIM-002
/// The integer magnitude of `man * 2^(e - 31)` rounded per mode: toward zero (TRUNC
/// instruction), toward -infinity (FIX with TRUNC = 1), else to nearest even.
fn fix_round((neg, man, e): (bool, u64, i64), how: FixHow) -> u128 {
    use std::cmp::Ordering::*;
    let (q, rem_nonzero, half_cmp) = fix_shift(man, 31 - e);
    if how.always_trunc {
        return q;
    }
    let up = if how.m.rnd.trunc {
        neg && rem_nonzero
    } else {
        half_cmp == Greater || (half_cmp == Equal && q & 1 == 1)
    };
    q + up as u128
}

// TRLC-LINKS: REQ-SIM-002
/// `man` shifted right by `shift` bits (left when negative): the quotient, a nonzero
/// remainder, and the remainder against half.
fn fix_shift(man: u64, shift: i64) -> (u128, bool, std::cmp::Ordering) {
    if shift <= 0 {
        let sh = (-shift).min(64) as u32;
        let q = if sh >= 64 {
            u128::MAX
        } else {
            (man as u128) << sh
        };
        return (q, false, std::cmp::Ordering::Less);
    }
    if shift >= 64 {
        return (0u128, true, std::cmp::Ordering::Less);
    }
    let s = shift as u32;
    let q = (man as u128) >> s;
    let rem = (man as u128) & ((1u128 << s) - 1);
    let half = 1u128 << (s - 1);
    (q, rem != 0, rem.cmp(&half))
}

/// The flags of a reciprocal or square-root seed result: zero, negative, overflow, invalid.
#[derive(Clone, Copy, Debug)]
struct SeedFlags {
    az: bool,
    an: bool,
    av: bool,
    ai: bool,
}

impl SeedFlags {
    // TRLC-LINKS: REQ-SIM-002
    fn apply(self, f: &mut Flags) {
        f.set(A::AZ, self.az);
        f.set(A::AN, self.an);
        f.set(A::AV, self.av);
        f.set(A::AC, false);
        f.set(A::AS, false);
        f.set(A::AI, self.ai);
        f.set(A::AF, true);
        f.sticky(S::AVS, self.av);
        f.sticky(S::AIS, self.ai);
    }
}

// TRLC-LINKS: REQ-SIM-002
/// RECIPS seed (PGR 11-41): "8-bit accurate", mantissa from a ROM table indexed by the 7 MSBs
/// of the fraction, unbiased exponent -e - 1. The table is not published (open question
/// #recips); the model, shared with the toolchain's reference interpreter, is
/// `sharc_isa::seed::recips` (|seed * x - 1| <= 1/257 < 2^-8 for every input).
fn recips(x: F, f: &mut Flags) -> Out {
    let (v, av, ai, az) = match x {
        F::NaN => (NAN40, false, true, false),
        F::Zero { neg } => (float::pack_inf(neg), true, false, false),
        F::Inf { neg } => (float::pack_zero(neg), false, false, true),
        F::Num { neg, exp, man } => recips_num(neg, exp, man),
    };
    let an = x.is_neg() && !x.is_nan();
    SeedFlags { az, an, av, ai }.apply(f);
    f.sticky(S::AUS, az);
    Out::Float(v)
}

// TRLC-LINKS: REQ-SIM-002
/// The RECIPS seed of a number (zero when it underflows).
fn recips_num(neg: bool, exp: i32, man: u64) -> (u64, bool, bool, bool) {
    match sharc_isa::seed::recips(exp, man & 0x7FFF_FFFF) {
        None => (float::pack_zero(neg), false, false, true),
        Some((e, frac)) => (
            (neg as u64) << 39 | ((e + 127) as u64) << 31 | frac,
            false,
            false,
            false,
        ),
    }
}

// TRLC-LINKS: REQ-SIM-002
/// RSQRTS seed (PGR 11-43), "4-bit accurate"; ROM table not published (open question #recips):
/// the shared model `sharc_isa::seed::rsqrts`.
fn rsqrts(x: F, f: &mut Flags) -> Out {
    let (v, av, ai, az) = match x {
        F::NaN | F::Inf { neg: true } | F::Num { neg: true, .. } => (NAN40, false, true, false),
        F::Zero { neg } => (float::pack_inf(neg), true, false, false),
        F::Inf { neg: false } => (0, false, false, true),
        F::Num { exp, man, .. } => {
            let (e, frac) = sharc_isa::seed::rsqrts(exp, man & 0x7FFF_FFFF);
            (((e + 127) as u64) << 31 | frac, false, false, false)
        }
    };
    let an = matches!(x, F::Zero { neg: true });
    SeedFlags { az, an, av, ai }.apply(f);
    Out::Float(v)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::float::{from_f32, to_f32};
    use AluOp::*;

    fn run(op: AluOp, [x, y]: [u32; 2], (astat, sat): (u32, bool)) -> (Out, Flags) {
        let mut f = Flags { astat, stky: 0 };
        let m = Mode {
            alusat: sat,
            rnd: Rnd::default(),
        };
        let o = fixed(AluIn { op, x, y, m }, &mut f);
        (o, f)
    }

    fn float_m(op: AluOp, [x, y]: [u64; 2], m: Mode) -> (Out, Flags) {
        let mut f = Flags::default();
        let o = float(AluIn { op, x, y, m }, &mut f);
        (o, f)
    }

    fn fl(op: AluOp, x: f32, y: f32) -> (u64, Flags) {
        let (o, f) = float_m(op, [from_f32(x), from_f32(y)], Mode::default());
        (o.reg40().unwrap_or(0), f)
    }

    const NEG: fn(i32) -> u32 = |v| v as u32;

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn fixed_add_flags() {
        // PGR 11-2: AV from carries into and out of bit 31, AC carry out
        let (o, f) = run(Add, [0x7FFF_FFFF, 1], (0, false));
        assert_eq!(o, Out::Fixed(0x8000_0000));
        assert_eq!(f.astat & (A::AV | A::AN | A::AC | A::AZ), A::AV | A::AN);
        assert_eq!(f.stky, S::AOS);
        let (o, f) = run(Add, [0xFFFF_FFFF, 1], (0, false));
        assert_eq!(
            (o, f.astat & (A::AV | A::AC | A::AZ)),
            (Out::Fixed(0), A::AC | A::AZ)
        );
        // subtract with borrow: AC = no borrow
        let (o, f) = run(Sub, [5, 3], (0, false));
        assert_eq!((o, f.astat & A::AC), (Out::Fixed(2), A::AC));
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn fixed_results() {
        let cases = [
            (Add, [0x7FFF_FFFF, 1], (0, true), 0x7FFF_FFFF),
            (SubCi, [5, 3], (0, false), 1), // AC = 0 -> 5 - 3 - 1
            (AddCi, [5, 3], (A::AC, false), 9),
            (Neg, [0x8000_0000, 0], (0, true), 0x7FFF_FFFF),
            (Dec, [0x8000_0000, 0], (0, true), 0x8000_0000),
            (Clip, [10, 3], (0, false), 3),
            (Clip, [NEG(-10), 3], (0, false), NEG(-3)),
            (Clip, [2, NEG(-3)], (0, false), 2),
            (Min, [NEG(-1), 1], (0, false), 0xFFFF_FFFF),
        ];
        for (op, xy, st, want) in cases {
            assert_eq!(run(op, xy, st).0, Out::Fixed(want), "{op:?} {xy:x?}");
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn compare_and_cacc() {
        let (o, f) = run(Comp, [5, 3], (0x8000_0000, false));
        assert_eq!(o, Out::None);
        assert_eq!(f.astat & (A::AZ | A::AN), 0);
        assert_eq!(f.astat >> 24, 0xC0);
        let an = |op, xy| run(op, xy, (0, false)).1.astat & A::AN;
        assert_eq!(
            (an(CompU, [1, 0xFFFF_FFFF]), an(Comp, [1, 0xFFFF_FFFF])),
            (A::AN, 0)
        );
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn rnd_sees_extension_bits_in_rnd32() {
        // FLOAT R0 (0x3A83126F) gives a 40-bit result (PGR 11-39); RND with RND32 = 1 and
        // TRUNC = 0 rounds it to nearest at the 32-bit boundary (PGR 11-33).
        let mode = |trunc| Mode {
            alusat: false,
            rnd: Rnd { trunc, rnd32: true },
        };
        let fl = float_m(Float, [0x3A83_126Fu64 << 8, 0], mode(false))
            .0
            .reg40()
            .unwrap();
        assert_eq!(fl, 0x004E_6A0C_49BC);
        assert_eq!(
            float_m(FRnd, [fl, 0], mode(false)).0,
            Out::Float(0x004E_6A0C_4A00)
        );
        assert_eq!(
            float_m(FRnd, [fl, 0], mode(true)).0,
            Out::Float(0x004E_6A0C_4900)
        );
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn float_arithmetic() {
        let cases = [
            (FAdd, 1.5, 2.25, 3.75),
            (FAvg, 1.0, 2.0, 1.5),
            (FAbsSub, 1.0, 2.0, 1.0),
            (FClip, -5.0, 2.0, -2.0),
            (Copysign, 3.0, -1.0, -3.0),
        ];
        for (op, x, y, want) in cases {
            assert_eq!(to_f32(fl(op, x, y).0), want, "{op:?}");
        }
        assert_eq!(fl(FMin, 0.0, -0.0).0, 1 << 39);
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn float_to_fixed() {
        let (v, f) = fl(Fix, 2.5, 0.0);
        assert_eq!((v >> 8) as u32, 2); // nearest even
        assert_eq!(f.astat & A::AF, A::AF);
        let trunc = Mode {
            alusat: false,
            rnd: Rnd {
                trunc: true,
                rnd32: false,
            },
        };
        let d = Mode::default();
        let cases = [
            (Fix, [from_f32(-2.5), 0], trunc, NEG(-3)), // TRUNC=1: toward -infinity
            (Trunc, [from_f32(-2.5), 0], d, NEG(-2)),
            // FIX F by 31: 0.5 -> 0x40000000 (1.31)
            (FixBy, [from_f32(0.5), 31 << 8], d, 0x4000_0000),
            (Logb, [from_f32(8.0), 0], d, 3),
        ];
        for (op, xy, m, want) in cases {
            assert_eq!(float_m(op, xy, m).0, Out::Fixed(want), "{op:?}");
        }
        let (o, f) = float_m(Mant, [from_f32(-1.5), 0], d);
        assert_eq!((o, f.astat & A::AS), (Out::Fixed(0xC000_0000), A::AS));
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn fixed_to_float() {
        let d = Mode::default();
        let to_float = |op, xy| to_f32(float_m(op, xy, d).0.reg40().unwrap());
        assert_eq!(to_float(Float, [5u64 << 8, 0]), 5.0);
        let by = ((-31i32) as u32 as u64) << 8;
        assert_eq!(to_float(FloatBy, [0x4000_0000u64 << 8, by]), 0.5);
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn seeds() {
        let seed = |op, x| to_f32(fl(op, x, 0.0).0);
        let s = seed(Recips, 2.0);
        assert!((s - 0.5).abs() < 0.5 / 128.0, "{s}");
        let s = seed(Rsqrts, 4.0);
        assert!((s - 0.5).abs() < 0.5 / 8.0, "{s}");
    }

    /// Relative error of the seed of `op` for the 32-bit input with exponent field `be` and
    /// fraction `frac`, against 1/x or 1/sqrt(x), and the seed's unbiased exponent.
    fn seed_err(op: AluOp, be: u32, frac: u32) -> (f64, i32) {
        let x = f32::from_bits(be << 23 | frac);
        let v = float_m(op, [from_f32(x), 0], Mode::default())
            .0
            .reg40()
            .unwrap();
        let s = f64::from(to_f32(v));
        let want = match op {
            Recips => 1.0 / f64::from(x),
            _ => 1.0 / f64::from(x).sqrt(),
        };
        ((s / want - 1.0).abs(), ((v >> 31) & 0xFF) as i32 - 127)
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn seeds_meet_the_documented_accuracy_over_the_whole_mantissa() {
        // PGR 11-41: RECIPS is 8-bit accurate, exponent -e - 1; PGR 11-43: RSQRTS is 4-bit
        // accurate, exponent -floor(e/2) - 1. Each table interval's error is largest at its
        // ends, so both ends of every interval are checked, and a stride over the rest, for
        // even and odd, small and large exponents
        let mut worst = [0f64; 2];
        for be in [1u32, 2, 100, 126, 127, 128, 129, 200, 252] {
            for frac in seed_fractions() {
                worst = check_seeds(be, frac, worst);
            }
        }
        eprintln!(
            "worst seed error: RECIPS {:.3e}, RSQRTS {:.3e}",
            worst[0], worst[1]
        );
    }

    /// A stride over the fraction and both ends of every seed table interval.
    fn seed_fractions() -> impl Iterator<Item = u32> {
        (0..1u32 << 23)
            .step_by(997)
            .chain((0..128u32).flat_map(|i| [i << 16, (i << 16) | 0xFFFF]))
            .chain((0..64u32).flat_map(|i| [i << 17, (i << 17) | 0x1FFFF]))
    }

    /// Check both seeds of one input; the worst errors so far.
    fn check_seeds(be: u32, frac: u32, worst: [f64; 2]) -> [f64; 2] {
        let e = be as i32 - 127;
        let (r, er) = seed_err(Recips, be, frac);
        assert!(r < 1.0 / 256.0, "RECIPS {be} {frac:#x}: {r}");
        assert_eq!(er, -e - 1, "RECIPS exponent {be} {frac:#x}");
        let (q, eq) = seed_err(Rsqrts, be, frac);
        assert!(q < 1.0 / 16.0, "RSQRTS {be} {frac:#x}: {q}");
        let rsqrts_e = -e.div_euclid(2) - 1;
        assert_eq!(eq, rsqrts_e, "RSQRTS exponent {be} {frac:#x}");
        [worst[0].max(r), worst[1].max(q)]
    }
}
