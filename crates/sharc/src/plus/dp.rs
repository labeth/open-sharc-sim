// ENGMODEL-OWNER-UNIT: FU-SHARC
//! SHARC+ 64-bit floating-point arithmetic (SHARC+ Core Programming Reference rev 1.5, "PRM":
//! table 3-13 pp. 3-23..3-25, instruction pages 20-22..20-36 and 23-2..23-4). The register
//! side (pairs, flags, dispatch) is in `plus::dp_exec`.
//!
//! The format is IEEE binary64, with the processor's rules:
//! - denormal inputs are flushed to zero of the same sign;
//! - rounding is to nearest even, or toward zero with MODE1.TRUNC;
//! - a post-rounded overflow returns +/-infinity (nearest) or +/-NORM.MAX (toward zero);
//! - a post-rounded result with unbiased exponent < -1022 returns +/-zero;
//! - a NaN input returns all ones (multiplies: the NaN's sign, OR of both signs if both are
//!   NaNs, PRM 23-2 note).
//!
//! All arithmetic is exact on integers, then rounded once. Assumptions where the PRM is silent
//! are listed in docs/open-questions.md (SHARC+ section).

use crate::alu::{Mode, Out};
use crate::float::{self, Rnd, F};

/// All-ones NaN result.
pub const NAN64: u64 = u64::MAX;
const FRAC: u64 = (1 << 52) - 1;
/// Largest finite magnitude.
const NORM_MAX: u64 = 0x7FEF_FFFF_FFFF_FFFF;
const INF: u64 = 0x7FF0_0000_0000_0000;
const SIGN: u64 = 1 << 63;

/// A finite nonzero value: (-1)^neg * man * 2^(exp - 52), man in [2^52, 2^53).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fin {
    pub neg: bool,
    pub exp: i32,
    pub man: u64,
}

/// A classified 64-bit operand.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum D {
    Zero { neg: bool },
    Num(Fin),
    Inf { neg: bool },
    NaN { neg: bool },
}

impl D {
    // TRLC-LINKS: REQ-SIM-002
    pub fn is_neg(self) -> bool {
        match self {
            D::Num(f) => f.neg,
            D::Zero { neg } | D::Inf { neg } | D::NaN { neg } => neg,
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn is_nan(self) -> bool {
        matches!(self, D::NaN { .. })
    }
    // TRLC-LINKS: REQ-SIM-002
    /// The same value with the sign inverted.
    pub fn negated(self) -> D {
        match self {
            D::Num(f) => D::Num(Fin { neg: !f.neg, ..f }),
            D::Zero { neg } => D::Zero { neg: !neg },
            D::Inf { neg } => D::Inf { neg: !neg },
            n => n,
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Pack exactly (the significand already fits).
    pub fn pack(self) -> u64 {
        match self {
            D::Zero { neg } => sign(neg),
            D::Inf { neg } => sign(neg) | INF,
            D::NaN { .. } => NAN64,
            D::Num(f) => sign(f.neg) | ((f.exp + 1023) as u64) << 52 | (f.man & FRAC),
        }
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Classify a 64-bit value; a denormal flushes to zero (PRM 20-22).
pub fn unpack(v: u64) -> D {
    let neg = v & SIGN != 0;
    let e = ((v >> 52) & 0x7FF) as i32;
    let frac = v & FRAC;
    match (e, frac) {
        (0, _) => D::Zero { neg },
        (0x7FF, 0) => D::Inf { neg },
        (0x7FF, _) => D::NaN { neg },
        _ => D::Num(Fin {
            neg,
            exp: e - 1023,
            man: frac | 1 << 52,
        }),
    }
}

// TRLC-LINKS: REQ-SIM-002
fn sign(neg: bool) -> u64 {
    if neg {
        SIGN
    } else {
        0
    }
}

/// Exceptions of one rounding.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Exc {
    /// Post-rounded unbiased exponent > 1023.
    pub overflow: bool,
    /// Post-rounded unbiased exponent < -1022: returned as zero.
    pub underflow: bool,
}

/// An exact value to round: (-1)^neg * sig * 2^(exp - point), sig nonzero.
#[derive(Clone, Copy, Debug)]
pub struct Exact {
    pub neg: bool,
    pub exp: i32,
    pub sig: u128,
    pub point: u32,
}

// TRLC-LINKS: REQ-SIM-002
/// Whether round-to-nearest-even increments `kept` with remainder `rem` of `half` units.
fn nearest_up(kept: u128, rem: u128, half: u128) -> bool {
    rem > half || (rem == half && kept & 1 == 1)
}

// TRLC-LINKS: REQ-SIM-002
/// `sig` with `drop` low bits removed (to nearest even unless `trunc`).
fn drop_bits(sig: u128, drop: i32, trunc: bool) -> u128 {
    if drop <= 0 {
        return sig << (-drop) as u32;
    }
    let d = drop as u32;
    let kept = sig >> d;
    let up = !trunc && nearest_up(kept, sig & ((1u128 << d) - 1), 1u128 << (d - 1));
    kept + up as u128
}

impl Exact {
    // TRLC-LINKS: REQ-SIM-002
    /// Round to 53 significant bits and pack.
    pub fn round(self, trunc: bool) -> (u64, Exc) {
        let lead = 127 - self.sig.leading_zeros() as i32;
        let mut exp = self.exp + lead - self.point as i32;
        let mut man = drop_bits(self.sig, lead - 52, trunc);
        if man >> 53 != 0 {
            man >>= 1;
            exp += 1;
        }
        let mut exc = Exc::default();
        let v = if exp > 1023 {
            exc.overflow = true;
            sign(self.neg) | if trunc { NORM_MAX } else { INF }
        } else if exp < -1022 {
            exc.underflow = true;
            sign(self.neg)
        } else {
            sign(self.neg) | ((exp + 1023) as u64) << 52 | (man as u64 & FRAC)
        };
        (v, exc)
    }

    // TRLC-LINKS: REQ-SIM-002
    fn res(self, trunc: bool) -> Res {
        let (v, exc) = self.round(trunc);
        Res {
            v,
            invalid: false,
            exc,
        }
    }
}

/// The result of an arithmetic operation.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Res {
    pub v: u64,
    pub invalid: bool,
    pub exc: Exc,
}

impl Res {
    // TRLC-LINKS: REQ-SIM-002
    fn nan() -> Res {
        Res {
            v: NAN64,
            invalid: true,
            exc: Exc::default(),
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    fn exact(v: u64) -> Res {
        Res {
            v,
            ..Default::default()
        }
    }
}

// TRLC-LINKS: REQ-SIM-002
/// The special cases of an addition, `None` when both operands are finite and nonzero.
fn add_special(x: D, y: D) -> Option<Res> {
    Some(match (x, y) {
        (D::NaN { .. }, _) | (_, D::NaN { .. }) => Res::nan(),
        (D::Inf { neg: a }, D::Inf { neg: b }) if a != b => Res::nan(),
        (D::Inf { neg }, _) | (_, D::Inf { neg }) => Res::exact(sign(neg) | INF),
        // -0 only when both are -0
        (D::Zero { neg: a }, D::Zero { neg: b }) => Res::exact(sign(a && b)),
        (D::Zero { .. }, n) | (n, D::Zero { .. }) => Res::exact(n.pack()),
        (D::Num(_), D::Num(_)) => return None,
    })
}

// TRLC-LINKS: REQ-SIM-002
/// A significand shifted right by `d` bits, with 64 guard bits below it, and whether bits
/// were lost.
fn align(man: u64, d: u32) -> (u128, bool) {
    if d >= 120 {
        return (0, true);
    }
    let s = (man as u128) << 64;
    (s >> d, s & ((1u128 << d) - 1) != 0)
}

// TRLC-LINKS: REQ-SIM-002
/// The sum of two finite nonzero values.
fn add_fin(a: Fin, b: Fin, trunc: bool) -> Res {
    let (big, small) = if (a.exp, a.man) >= (b.exp, b.man) {
        (a, b)
    } else {
        (b, a)
    };
    let (s, sticky) = align(small.man, (big.exp - small.exp) as u32);
    let bm = (big.man as u128) << 64;
    let sum = if big.neg == small.neg {
        bm + s + sticky as u128
    } else {
        // the lost bits lie below the kept ones: subtract one more and mark sticky
        (bm - s - sticky as u128) | sticky as u128
    };
    if sum == 0 {
        // exact cancellation: +0
        return Res::exact(0);
    }
    Exact {
        neg: big.neg,
        exp: big.exp,
        sig: sum,
        point: 52 + 64,
    }
    .res(trunc)
}

// TRLC-LINKS: REQ-SIM-002
/// `x + y` (PRM 20-22); subtraction adds the negated operand (20-23). Opposite-signed
/// infinities are invalid.
pub fn add(x: D, y: D, trunc: bool) -> Res {
    match (add_special(x, y), x, y) {
        (Some(r), ..) => r,
        (None, D::Num(a), D::Num(b)) => add_fin(a, b, trunc),
        _ => unreachable!("add_special covers every non-finite pair"),
    }
}

// TRLC-LINKS: REQ-SIM-002
/// A NaN result of a multiply: the NaN input's sign, OR of both if both are NaNs (PRM 23-2).
fn mul_nan(neg: bool) -> Res {
    Res {
        v: NAN64 & !sign(!neg),
        ..Res::nan()
    }
}

// TRLC-LINKS: REQ-SIM-002
fn mul_special(x: D, y: D) -> Option<Res> {
    let neg = x.is_neg() != y.is_neg();
    Some(match (x, y) {
        (D::NaN { neg: a }, D::NaN { neg: b }) => mul_nan(a || b),
        (D::NaN { neg: a }, _) | (_, D::NaN { neg: a }) => mul_nan(a),
        (D::Inf { .. }, D::Zero { .. }) | (D::Zero { .. }, D::Inf { .. }) => Res::nan(),
        (D::Inf { .. }, _) | (_, D::Inf { .. }) => Res::exact(sign(neg) | INF),
        (D::Zero { .. }, _) | (_, D::Zero { .. }) => Res::exact(sign(neg)),
        (D::Num(_), D::Num(_)) => return None,
    })
}

// TRLC-LINKS: REQ-SIM-002
/// `x * y` (PRM 23-2..23-4); infinity times zero is invalid.
pub fn mul(x: D, y: D, trunc: bool) -> Res {
    match (mul_special(x, y), x, y) {
        (Some(r), ..) => r,
        (None, D::Num(a), D::Num(b)) => Exact {
            neg: a.neg != b.neg,
            exp: a.exp + b.exp,
            sig: a.man as u128 * b.man as u128,
            point: 104,
        }
        .res(trunc),
        _ => unreachable!("mul_special covers every non-finite pair"),
    }
}

// TRLC-LINKS: REQ-SIM-002
/// A 32/40-bit float operand as a 64-bit one (exact: its significand has at most 32 bits).
pub fn widen(f: F) -> D {
    match f {
        F::Zero { neg } => D::Zero { neg },
        F::Inf { neg } => D::Inf { neg },
        F::NaN => D::NaN { neg: true },
        F::Num { neg, exp, man } => D::Num(Fin {
            neg,
            exp,
            man: man << 21,
        }),
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Ordering key of a non-NaN operand (+0 == -0; flushed denormals are zeros).
fn order_key(d: D) -> (i8, i32, u64) {
    match d {
        D::Num(Fin {
            neg: false,
            exp,
            man,
        }) => (1, exp, man),
        D::Num(Fin {
            neg: true,
            exp,
            man,
        }) => (-1, -exp, !man),
        D::Inf { neg } => (if neg { -2 } else { 2 }, 0, 0),
        _ => (0, 0, 0),
    }
}

// TRLC-LINKS: REQ-SIM-002
/// `COMP(Fx:y, Fz:w)` (PRM 20-24): (unordered, equal, less).
pub fn cmp(x: D, y: D) -> (bool, bool, bool) {
    if x.is_nan() || y.is_nan() {
        return (true, false, false);
    }
    let (kx, ky) = (order_key(x), order_key(y));
    (false, kx == ky, kx < ky)
}

/// A significand split at the rounding point: the kept bits, the dropped ones, and half a
/// unit of the last kept bit.
#[derive(Clone, Copy, Debug)]
struct Split {
    kept: u128,
    rem: u128,
    half: u128,
}

/// How a FIX or TRUNC converts (PRM 20-28..20-32).
#[derive(Clone, Copy, Debug)]
pub struct FixHow {
    /// Ry added to the exponent first.
    pub scale: i32,
    /// TRUNC (always toward zero) rather than FIX (MODE1.TRUNC: toward -infinity, else
    /// nearest).
    pub toward_zero: bool,
    pub mode: Mode,
}

/// A FIX/TRUNC result: the fixed value (or the all-ones float of an invalid conversion), AV,
/// AI and AUS.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FixOut {
    pub out: Out,
    pub av: bool,
    pub ai: bool,
    pub aus: bool,
}

impl FixHow {
    // TRLC-LINKS: REQ-SIM-002
    fn nan_out(self) -> Out {
        Out::Float(if self.mode.rnd.rnd32 {
            float::NAN40 & !0xFF
        } else {
            float::NAN40
        })
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Overflow or an infinity: saturation with ALUSAT, else the all-ones float (invalid).
    fn overflow(self, neg: bool, aus: bool) -> FixOut {
        let sat = if neg { 0x8000_0000 } else { 0x7FFF_FFFF };
        let (out, ai) = if self.mode.alusat {
            (Out::Fixed(sat), false)
        } else {
            (self.nan_out(), true)
        };
        FixOut {
            out,
            av: true,
            ai,
            aus,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// FIX with MODE1.TRUNC rounds toward -infinity.
    fn floor(self) -> bool {
        !self.toward_zero && self.mode.rnd.trunc
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Whether dropping the low bits of `sp` rounds the magnitude of `f` up.
    fn round_up(self, f: Fin, sp: Split) -> bool {
        if self.floor() {
            f.neg && sp.rem != 0
        } else {
            !self.toward_zero && nearest_up(sp.kept, sp.rem, sp.half)
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The integer magnitude of `f * 2^scale`, rounded as the instruction and mode say.
    fn magnitude(self, f: Fin) -> u128 {
        let shift = 52 - (f.exp as i64 + self.scale as i64);
        if shift <= 0 {
            // a 53-bit significand shifted by more than 75 bits leaves the u128: an
            // overflow either way (u128::MAX), never the wrapped low bits
            let sh = (-shift).min(76) as u32;
            return if sh > 75 {
                u128::MAX
            } else {
                (f.man as u128) << sh
            };
        }
        if shift >= 64 {
            // |value| < 1: 0, or 1 toward -infinity for a negative value
            return (self.floor() && f.neg) as u128;
        }
        let s = shift as u32;
        let sp = Split {
            kept: (f.man as u128) >> s,
            rem: (f.man as u128) & ((1u128 << s) - 1),
            half: 1u128 << (s - 1),
        };
        sp.kept + self.round_up(f, sp) as u128
    }

    // TRLC-LINKS: REQ-SIM-002
    fn num(self, f: Fin) -> FixOut {
        let aus = (f.exp as i64 + self.scale as i64) < 0;
        let mag = self.magnitude(f);
        if mag > 0x7FFF_FFFF + f.neg as u128 {
            return self.overflow(f.neg, aus);
        }
        let v = if f.neg {
            (mag as i64).wrapping_neg() as u32
        } else {
            mag as u32
        };
        FixOut {
            out: Out::Fixed(v),
            av: false,
            ai: false,
            aus,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Convert `x` (PRM 20-28..20-32).
    pub fn fix(self, x: D) -> FixOut {
        let plain = |out| FixOut {
            out,
            av: false,
            ai: false,
            aus: false,
        };
        match x {
            D::NaN { .. } => FixOut {
                ai: true,
                ..plain(self.nan_out())
            },
            D::Inf { neg } => self.overflow(neg, false),
            D::Zero { .. } => plain(Out::Fixed(0)),
            D::Num(f) => self.num(f),
        }
    }
}

// TRLC-LINKS: REQ-SIM-002
/// `Fm:n = FLOAT Rx [BY Ry]` (PRM 20-33, 20-34).
pub fn float_of(x: u32, scale: i32, trunc: bool) -> Res {
    if x == 0 {
        return Res::exact(0);
    }
    // value = |x| * 2^scale
    Exact {
        neg: (x as i32) < 0,
        exp: scale,
        sig: (x as i32).unsigned_abs() as u128,
        point: 0,
    }
    .res(trunc)
}

// TRLC-LINKS: REQ-SIM-002
/// `Fm:n = SCALB Fx:y BY Ry` (PRM 20-27).
pub fn scalb(x: D, n: i32, trunc: bool) -> Res {
    match x {
        D::NaN { .. } => Res::nan(),
        D::Num(f) => Exact {
            neg: f.neg,
            exp: (f.exp as i64 + n as i64).clamp(-4000, 4000) as i32,
            sig: f.man as u128,
            point: 52,
        }
        .res(trunc),
        d => Res::exact(d.pack()),
    }
}

// TRLC-LINKS: REQ-SIM-002
/// `Fn = CVT Fx:y` (PRM 20-36): to the 32-bit or 40-bit format per RND32. Returns the 40-bit
/// register image, whether the input was a NaN, and the exceptions.
pub fn narrow(x: D, r: Rnd) -> (u64, bool, float::Exc) {
    let none = float::Exc::default();
    match x {
        D::NaN { .. } => (float::NAN40, true, none),
        D::Zero { neg } => (float::pack_zero(neg), false, none),
        D::Inf { neg } => (float::pack_inf(neg), false, none),
        D::Num(f) => {
            let (v, exc) = float::round_pack(
                float::Exact {
                    neg: f.neg,
                    exp: f.exp,
                    sig: f.man as u128,
                    point: 52,
                },
                r,
                false,
            );
            (v, false, exc)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn d(x: f64) -> D {
        unpack(x.to_bits())
    }
    fn v(r: Res) -> f64 {
        f64::from_bits(r.v)
    }
    const XS: [f64; 7] = [
        1.0,
        -3.5,
        1e300,
        1.0 + f64::EPSILON,
        0.1,
        -7e-300,
        123456.789,
    ];

    fn pairs() -> impl Iterator<Item = (f64, f64)> {
        XS.iter().flat_map(|&a| XS.iter().map(move |&b| (a, b)))
    }

    // TRLC-LINKS: REQ-SIM-003
    /// Normal operands round to nearest like IEEE binary64 (PRM 20-22, 20-23).
    #[test]
    fn add_matches_ieee_on_normal_values() {
        for (a, b) in pairs() {
            assert_eq!(v(add(d(a), d(b), false)), a + b, "{a} + {b}");
            assert_eq!(v(add(d(a), d(b).negated(), false)), a - b, "{a} - {b}");
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// PRM 23-2: products in the normal range round like IEEE binary64.
    #[test]
    fn mul_matches_ieee_on_normal_values() {
        let normal = |p: f64| p.is_finite() && (p == 0.0 || p.abs() >= f64::MIN_POSITIVE);
        for (a, b) in pairs().filter(|&(a, b)| normal(a * b)) {
            assert_eq!(v(mul(d(a), d(b), false)), a * b, "{a} * {b}");
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// TRUNC rounds toward zero; overflow then gives NORM.MAX, otherwise infinity (PRM 20-22).
    #[test]
    fn truncation_and_overflow() {
        assert_eq!(v(add(d(1.0), d(2f64.powi(-60) / 3.0), true)), 1.0);
        let big = add(d(f64::MAX), d(f64::MAX), false);
        assert!(big.exc.overflow && v(big) == f64::INFINITY);
        let big = add(d(f64::MAX), d(f64::MAX), true);
        assert!(big.exc.overflow && v(big) == f64::MAX);
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Denormal inputs are zeros; results below the normal range return zero; NaN results
    /// (PRM 20-22, 23-2 note).
    #[test]
    fn flush_and_nan_rules() {
        assert_eq!(d(f64::from_bits(1)), D::Zero { neg: false });
        let r = mul(d(f64::MIN_POSITIVE), d(0.5), false);
        assert!(r.exc.underflow && r.v == 0);
        let r = add(d(f64::INFINITY), d(f64::NEG_INFINITY), false);
        assert!(r.invalid && r.v == NAN64);
        assert_eq!(mul(d(f64::NAN), d(-2.0), false).v, NAN64 >> 1);
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn compare() {
        for (a, b, want) in [
            (1.0, 2.0, (false, false, true)),
            (0.0, -0.0, (false, true, false)),
            (-1.0, -2.0, (false, false, false)),
            (f64::NAN, 1.0, (true, false, false)),
        ] {
            assert_eq!(cmp(d(a), d(b)), want, "{a} {b}");
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn fix_rounding_and_saturation() {
        let how = |scale, toward_zero, alusat| FixHow {
            scale,
            toward_zero,
            mode: Mode {
                alusat,
                ..Mode::default()
            },
        };
        for (x, h, want) in [
            (2.5, how(0, false, false), 2),
            (3.5, how(0, false, false), 4),
            (-2.5, how(0, true, false), -2),
            (1.5, how(2, false, false), 6),
            (1e20, how(0, false, true), 0x7FFF_FFFF),
        ] {
            assert_eq!(h.fix(d(x)).out, Out::Fixed(want as u32), "{x}");
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Magnitudes far beyond 2^31 overflow whatever their low significand bits (1e300 has an
    /// even significand, 2^1000 a single bit): saturated with ALUSAT, the all-ones invalid
    /// result without (PRM 20-28..20-31).
    #[test]
    fn fix_overflow_of_huge_values() {
        let how = |alusat| FixHow {
            scale: 0,
            toward_zero: true,
            mode: Mode {
                alusat,
                ..Mode::default()
            },
        };
        for x in [
            1e300,
            -1e300,
            2f64.powi(1000),
            2f64.powi(80),
            2f64.powi(76) * 3.0,
        ] {
            let sat = if x < 0.0 { 0x8000_0000 } else { 0x7FFF_FFFF };
            assert_eq!(how(true).fix(d(x)).out, Out::Fixed(sat), "{x} ALUSAT");
            let r = how(false).fix(d(x));
            assert!(r.av && r.ai && matches!(r.out, Out::Float(_)), "{x}: {r:?}");
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn float_and_scalb() {
        assert_eq!(v(float_of(-7i32 as u32, 0, false)), -7.0);
        assert_eq!(v(float_of(3, -1, false)), 1.5);
        assert_eq!(v(scalb(d(3.0), 4, false)), 48.0);
    }
}
