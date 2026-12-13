// ENGMODEL-OWNER-UNIT: FU-SHARC
//! SHARC floating point: the 40-bit extended format and the 32-bit IEEE single format
//! (PGR 3-37..3-39, appendix C), with the processor's rounding, flush and special-value rules.
//!
//! A data register holds 40 bits: sign (39), biased exponent (38-31), fraction (30-0). The IEEE
//! single format is the upper 32 bits (fraction 23 bits, bits 7-0 zero).
//!
//! Rules modelled (PGR 3-37/38, ch. 11):
//! - Denormal inputs are flushed to zero of the same sign; no exception.
//! - With RND32 (MODE1 bit 16, table A-1) the 8 LSBs of every float input are cleared and the
//!   result is rounded to 23 fraction bits with bits 7-0 cleared; else rounding is at 31 bits.
//! - Rounding: TRUNC = 1 round toward zero, TRUNC = 0 round to nearest even.
//! - Post-rounded overflow: +/-infinity (nearest) or +/-NORM.MAX (toward zero); flag AV/MV.
//! - Post-rounded result with unbiased exponent < -126: +/-zero; flag AZ+AUS / MU+MUS.
//! - A NaN input returns all ones (0xFF_FFFF_FFFF) and flags invalid.
//!
//! All arithmetic is done on integers (exact, then one rounding).

/// All-ones NaN result (PGR 3-38: "return a quiet NAN (all 1s)").
pub const NAN40: u64 = 0xFF_FFFF_FFFF;
pub const MASK40: u64 = 0xFF_FFFF_FFFF;

/// Rounding parameters from MODE1.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Rnd {
    /// MODE1.TRUNC: round toward zero.
    pub trunc: bool,
    /// MODE1.RND32: 32-bit boundary.
    pub rnd32: bool,
}

/// Classified operand.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum F {
    Zero {
        neg: bool,
    },
    /// Value = (-1)^neg * man * 2^(exp - 31), man in [2^31, 2^32).
    Num {
        neg: bool,
        exp: i32,
        man: u64,
    },
    Inf {
        neg: bool,
    },
    NaN,
}

// TRLC-LINKS: REQ-SIM-003
impl F {
    // TRLC-LINKS: REQ-SIM-003
    pub fn is_neg(self) -> bool {
        match self {
            F::Zero { neg } | F::Num { neg, .. } | F::Inf { neg } => neg,
            F::NaN => false,
        }
    }
    // TRLC-LINKS: REQ-SIM-003
    pub fn is_nan(self) -> bool {
        self == F::NaN
    }
    // TRLC-LINKS: REQ-SIM-003
    pub fn is_inf(self) -> bool {
        matches!(self, F::Inf { .. })
    }
    // TRLC-LINKS: REQ-SIM-003
    pub fn is_zero(self) -> bool {
        matches!(self, F::Zero { .. })
    }
}

// TRLC-LINKS: REQ-SIM-003
/// Unpack a 40-bit register value as a float input. RND32 clears the 8 LSBs first (PGR 3-37);
/// a denormal flushes to zero (PGR 3-38).
pub fn unpack(v: u64, r: Rnd) -> F {
    let v = if r.rnd32 { v & !0xFF } else { v } & MASK40;
    let neg = v >> 39 != 0;
    let e = ((v >> 31) & 0xFF) as i32;
    let frac = v & 0x7FFF_FFFF;
    match e {
        0 => F::Zero { neg },
        255 if frac == 0 => F::Inf { neg },
        255 => F::NaN,
        _ => F::Num {
            neg,
            exp: e - 127,
            man: frac | 1 << 31,
        },
    }
}

// TRLC-LINKS: REQ-SIM-003
pub fn pack_zero(neg: bool) -> u64 {
    (neg as u64) << 39
}
// TRLC-LINKS: REQ-SIM-003
pub fn pack_inf(neg: bool) -> u64 {
    (neg as u64) << 39 | 0xFF << 31
}
// TRLC-LINKS: REQ-SIM-003
/// Largest finite magnitude in the active format.
pub fn pack_normmax(neg: bool, rnd32: bool) -> u64 {
    let frac = if rnd32 { 0x7FFF_FF00 } else { 0x7FFF_FFFF };
    (neg as u64) << 39 | 0xFE << 31 | frac
}

/// Exceptions of one rounding.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Exc {
    /// Post-rounded overflow (unbiased exponent > 127).
    pub overflow: bool,
    /// Post-rounded result too small (unbiased exponent < -126): flushed to zero.
    pub underflow: bool,
}

/// An exact value `(-1)^neg * sig * 2^(exp - point)` with `sig` nonzero.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Exact {
    pub neg: bool,
    pub exp: i32,
    pub sig: u128,
    pub point: u32,
}

// TRLC-LINKS: REQ-SIM-003
/// Round and pack an exact value. `bits40` forces 40-bit rounding regardless of RND32
/// (FLOAT, PGR 3-38).
pub fn round_pack(x: Exact, r: Rnd, bits40: bool) -> (u64, Exc) {
    debug_assert!(x.sig != 0);
    // normalize so the leading 1 is at bit `lead`
    let lead = 127 - x.sig.leading_zeros() as i32;
    let exp = x.exp + (lead - x.point as i32);
    let fbits: i32 = if r.rnd32 && !bits40 { 23 } else { 31 };
    // keep `fbits` fraction bits below the leading one
    let (man, carry) = round_sig(x.sig, (lead - fbits, fbits), r.trunc);
    let rounded = Rounded {
        neg: x.neg,
        exp: exp + carry,
        man,
        fbits,
    };
    pack_rounded(rounded, r, bits40)
}

// TRLC-LINKS: REQ-SIM-003
/// `sig` without its `drop` low bits (shifted left when `drop` is negative), rounded to
/// nearest even unless `trunc`; and 1 when the rounding carried out of the `fbits + 1`-bit
/// mantissa (which is then renormalized).
fn round_sig(sig: u128, (drop, fbits): (i32, i32), trunc: bool) -> (u128, i32) {
    if drop <= 0 {
        return (sig << (-drop) as u32, 0);
    }
    let d = drop as u32;
    let rem = sig & ((1u128 << d) - 1);
    let man = sig >> d;
    let half = 1u128 << (d - 1);
    let tie_odd = rem == half && man & 1 == 1;
    if trunc || !(rem > half || tie_odd) {
        return (man, 0);
    }
    let man = man + 1;
    if man >> (fbits + 1) != 0 {
        (man >> 1, 1)
    } else {
        (man, 0)
    }
}

/// A rounded mantissa (`fbits` fraction bits below its leading one) and exponent.
#[derive(Clone, Copy, Debug)]
struct Rounded {
    neg: bool,
    exp: i32,
    man: u128,
    fbits: i32,
}

// TRLC-LINKS: REQ-SIM-003
/// Pack a rounded value: overflow gives infinity (NORM.MAX when truncating), underflow a
/// zero.
fn pack_rounded(x: Rounded, r: Rnd, bits40: bool) -> (u64, Exc) {
    let mut exc = Exc::default();
    if x.exp > 127 {
        exc.overflow = true;
        let v = if r.trunc {
            pack_normmax(x.neg, r.rnd32 && !bits40)
        } else {
            pack_inf(x.neg)
        };
        return (v, exc);
    }
    if x.exp < -126 {
        exc.underflow = true;
        return (pack_zero(x.neg), exc);
    }
    let frac = (x.man as u64) & ((1u64 << x.fbits) - 1);
    let frac31 = frac << (31 - x.fbits);
    (
        (x.neg as u64) << 39 | ((x.exp + 127) as u64) << 31 | frac31,
        exc,
    )
}

// TRLC-LINKS: REQ-SIM-003
/// Pack a classified value without rounding (used by PASS, NEG, ABS, COPYSIGN, MIN, MAX, CLIP:
/// their inputs are already representable).
pub fn pack(f: F) -> u64 {
    match f {
        F::Zero { neg } => pack_zero(neg),
        F::Inf { neg } => pack_inf(neg),
        F::NaN => NAN40,
        F::Num { neg, exp, man } => {
            (neg as u64) << 39 | ((exp + 127) as u64) << 31 | (man & 0x7FFF_FFFF)
        }
    }
}

/// Result of an add-type operation: value, invalid flag, exceptions.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Res {
    pub v: u64,
    pub invalid: bool,
    pub exc: Exc,
}

impl Res {
    // TRLC-LINKS: REQ-SIM-003
    fn nan() -> Res {
        Res {
            v: NAN40,
            invalid: true,
            exc: Exc::default(),
        }
    }
    // TRLC-LINKS: REQ-SIM-003
    fn exact(v: u64) -> Res {
        Res {
            v,
            invalid: false,
            exc: Exc::default(),
        }
    }
}

// TRLC-LINKS: REQ-SIM-003
/// Host-float fast path for RND32 round-to-nearest (PGR 3-37): the processor then equals IEEE
/// single precision except for the flush and NaN rules, which are applied here. Returns `None`
/// for results near the underflow boundary (SHARC rounds at full precision before flushing, IEEE
/// at subnormal precision) so the exact path decides those.
#[inline]
fn fast32([xv, yv]: [u64; 2], is_mul: bool, f: impl Fn(f32, f32) -> f32) -> Option<Res> {
    // 40-bit operands with nonzero low bits: the exact path (RND32 rounds results, the inputs
    // keep their 40 bits)
    if (xv | yv) & 0xFF != 0 {
        return None;
    }
    let (a, b) = (flush32(xv), flush32(yv));
    if a.is_nan() || b.is_nan() {
        return Some(Res::nan());
    }
    let r = f(a, b);
    if r.is_nan() {
        return Some(Res::nan());
    }
    if near_underflow(r, (a, b), is_mul) {
        return None;
    }
    Some(host_res(r, (a, b)))
}

// TRLC-LINKS: REQ-SIM-003
/// The upper 32 bits of a register image as a host float, denormals flushed to zero.
fn flush32(v: u64) -> f32 {
    let b = (v >> 8) as u32;
    if b & 0x7F80_0000 == 0 {
        f32::from_bits(b & 0x8000_0000)
    } else {
        f32::from_bits(b)
    }
}

// TRLC-LINKS: REQ-SIM-003
/// A host result at or below the smallest normal, or a product of nonzero operands rounding
/// to zero (it underflowed: the flags differ).
fn near_underflow(r: f32, (a, b): (f32, f32), is_mul: bool) -> bool {
    let m = r.abs();
    let tiny = m != 0.0 && m <= f32::MIN_POSITIVE;
    let nonzero_ops = a != 0.0 && b != 0.0;
    let lost = is_mul && m == 0.0 && nonzero_ops;
    tiny || lost
}

// TRLC-LINKS: REQ-SIM-003
/// The register image of a host result `r` of finite or infinite `a`, `b`.
fn host_res(r: f32, (a, b): (f32, f32)) -> Res {
    let overflow = r.is_infinite() && a.is_finite() && b.is_finite();
    Res {
        v: (r.to_bits() as u64) << 8,
        invalid: false,
        exc: Exc {
            overflow,
            underflow: false,
        },
    }
}

/// An add-type operation: subtract, and halve the result before rounding (FAVG).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct AddOp {
    pub sub: bool,
    pub half: bool,
}

// TRLC-LINKS: REQ-SIM-003
/// x + y (or x - y) on register images, with the RND32 fast path.
pub fn add_v(xy: [u64; 2], op: AddOp, r: Rnd) -> Res {
    if r.rnd32 && !r.trunc {
        if let Some(x) = fast_add(xy, op) {
            return x;
        }
    }
    add([unpack(xy[0], r), unpack(xy[1], r)], op, r)
}

// TRLC-LINKS: REQ-SIM-003
/// The host-float fast path of an add-type operation (an average only when the sum does not
/// overflow).
fn fast_add(xy: [u64; 2], op: AddOp) -> Option<Res> {
    if op.half {
        fast32(xy, false, |a, b| a + b)
            .filter(|x| !x.exc.overflow && x.v != NAN40 || x.invalid)
            .and_then(|_| fast32(xy, false, |a, b| (a + b) * 0.5))
    } else if op.sub {
        fast32(xy, false, |a, b| a - b)
    } else {
        fast32(xy, false, |a, b| a + b)
    }
}

// TRLC-LINKS: REQ-SIM-003
/// x * y on register images, with the RND32 fast path.
pub fn mul_v(xv: u64, yv: u64, r: Rnd) -> Res {
    if r.rnd32 && !r.trunc {
        if let Some(x) = fast32([xv, yv], true, |a, b| a * b) {
            return x;
        }
    }
    mul(unpack(xv, r), unpack(yv, r), r)
}

// TRLC-LINKS: REQ-SIM-003
/// x + y (or x - y), optionally halved before rounding (PGR 11-23: "(Fx+Fy)/2 by decrementing the
/// exponent of the sum before rounding").
pub fn add([x, y]: [F; 2], op: AddOp, r: Rnd) -> Res {
    let y = if op.sub { negate(y) } else { y };
    match (x, y) {
        (F::Num { .. }, F::Num { .. }) => add_nums([x, y], op.half, r),
        (F::Zero { .. }, n @ F::Num { .. }) | (n @ F::Num { .. }, F::Zero { .. }) => {
            add_zero(n, op.half, r)
        }
        _ => add_special(x, y),
    }
}

// TRLC-LINKS: REQ-SIM-003
/// `-x`.
fn negate(x: F) -> F {
    match x {
        F::Zero { neg } => F::Zero { neg: !neg },
        F::Num { neg, exp, man } => F::Num {
            neg: !neg,
            exp,
            man,
        },
        F::Inf { neg } => F::Inf { neg: !neg },
        F::NaN => F::NaN,
    }
}

// TRLC-LINKS: REQ-SIM-003
/// Sums with a NaN, an infinity or two zeros.
fn add_special(x: F, y: F) -> Res {
    match (x, y) {
        (F::NaN, _) | (_, F::NaN) => Res::nan(),
        (F::Inf { neg: a }, F::Inf { neg: b }) => inf_sum(a, b),
        (F::Inf { neg }, _) | (_, F::Inf { neg }) => Res::exact(pack_inf(neg)),
        (F::Zero { neg: a }, F::Zero { neg: b }) => Res::exact(pack_zero(a && b)),
        _ => unreachable!("numbers are added by add_nums and add_zero"),
    }
}

// TRLC-LINKS: REQ-SIM-003
/// The sum of two infinities: invalid for opposite signs.
fn inf_sum(a: bool, b: bool) -> Res {
    if a != b {
        Res::nan()
    } else {
        Res::exact(pack_inf(a))
    }
}

// TRLC-LINKS: REQ-SIM-003
/// A number plus a zero: the number (halved and rounded for FAVG).
fn add_zero(n: F, half: bool, r: Rnd) -> Res {
    let (true, F::Num { neg, exp, man }) = (half, n) else {
        return Res::exact(pack(n));
    };
    let x = Exact {
        neg,
        exp: exp - 1,
        sig: man as u128,
        point: 31,
    };
    let (v, exc) = round_pack(x, r, false);
    Res {
        v,
        invalid: false,
        exc,
    }
}

/// Fraction bits below the larger operand's binary point extension in an exact sum.
const SUM_BASE: u32 = 64;

// TRLC-LINKS: REQ-SIM-003
/// The sum of two numbers: exact on a common exponent (the larger operand shifted left so no
/// bits are lost for differences up to 64; beyond that the smaller operand only matters as
/// sticky), then rounded.
fn add_nums([x, y]: [F; 2], half: bool, r: Rnd) -> Res {
    let (
        F::Num {
            neg: na,
            exp: ea,
            man: ma,
        },
        F::Num {
            neg: nb,
            exp: eb,
            man: mb,
        },
    ) = (x, y)
    else {
        unreachable!("two numbers")
    };
    let (big, small) = if (ea, ma) >= (eb, mb) {
        ((na, ea, ma), (nb, eb, mb))
    } else {
        ((nb, eb, mb), (na, ea, ma))
    };
    let ss = align_small(small.2, (big.1 - small.1) as u32);
    let bs = (big.2 as u128) << SUM_BASE;
    let (neg, sig) = signed_sum((big.0, bs), (small.0, ss));
    if sig == 0 {
        // exact cancellation gives +0 (round-to-nearest convention)
        return Res::exact(pack_zero(false));
    }
    let e = Exact {
        neg,
        exp: big.1 - half as i32,
        sig,
        point: 31 + SUM_BASE,
    };
    let (v, exc) = round_pack(e, r, false);
    Res {
        v,
        invalid: false,
        exc,
    }
}

// TRLC-LINKS: REQ-SIM-003
/// The smaller operand's mantissa on the larger one's exponent (`d` below it), with a
/// sticky bit for the bits shifted out.
fn align_small(man: u64, d: u32) -> u128 {
    if d >= SUM_BASE + 32 {
        return 1; // only sticky
    }
    let s = (man as u128) << SUM_BASE;
    let sh = s >> d;
    if sh << d != s {
        sh | 1
    } else {
        sh
    }
}

// TRLC-LINKS: REQ-SIM-003
/// The signed sum of two magnitudes with signs: (sign, magnitude).
fn signed_sum((nb, bs): (bool, u128), (ns, ss): (bool, u128)) -> (bool, u128) {
    if nb == ns {
        (nb, bs + ss)
    } else if bs >= ss {
        (nb, bs - ss)
    } else {
        (ns, ss - bs)
    }
}

// TRLC-LINKS: REQ-SIM-003
/// x * y (PGR 11-67).
pub fn mul(x: F, y: F, r: Rnd) -> Res {
    match (x, y) {
        (F::NaN, _) | (_, F::NaN) => Res::nan(),
        (F::Inf { .. }, F::Zero { .. }) | (F::Zero { .. }, F::Inf { .. }) => Res::nan(),
        (F::Inf { neg: a }, b) | (b, F::Inf { neg: a }) => Res::exact(pack_inf(a ^ b.is_neg())),
        (F::Zero { neg: a }, b) | (b, F::Zero { neg: a }) => Res::exact(pack_zero(a ^ b.is_neg())),
        (
            F::Num {
                neg: na,
                exp: ea,
                man: ma,
            },
            F::Num {
                neg: nb,
                exp: eb,
                man: mb,
            },
        ) => {
            let p = ma as u128 * mb as u128;
            let x = Exact {
                neg: na ^ nb,
                exp: ea + eb,
                sig: p,
                point: 62,
            };
            let (v, exc) = round_pack(x, r, false);
            Res {
                v,
                invalid: false,
                exc,
            }
        }
    }
}

// TRLC-LINKS: REQ-SIM-003
/// Unbiased exponent of a packed non-special value, for flag tests.
pub fn exp_of(v: u64) -> i32 {
    ((v >> 31) & 0xFF) as i32 - 127
}

// TRLC-LINKS: REQ-SIM-003
/// Convert an IEEE single (32 bits) to the register's 40-bit form.
pub fn from_f32(f: f32) -> u64 {
    (f.to_bits() as u64) << 8
}
// TRLC-LINKS: REQ-SIM-003
/// The upper 32 bits of a register as an IEEE single.
pub fn to_f32(v: u64) -> f32 {
    f32::from_bits((v >> 8) as u32)
}

#[cfg(test)]
mod tests {
    use super::*;

    const N40: Rnd = Rnd {
        trunc: false,
        rnd32: false,
    };
    const N32: Rnd = Rnd {
        trunc: false,
        rnd32: true,
    };

    const T40: Rnd = Rnd {
        trunc: true,
        rnd32: false,
    };
    const PLUS: AddOp = AddOp {
        sub: false,
        half: false,
    };
    const MINUS: AddOp = AddOp {
        sub: true,
        half: false,
    };

    fn f(x: f32) -> F {
        unpack(from_f32(x), N40)
    }

    fn f32n(x: f32) -> F {
        unpack(from_f32(x), N32)
    }

    /// An IEEE single result the processor also gives (finite, zero or normal).
    fn representable(want: f32) -> bool {
        want.is_finite() && (want == 0.0 || want.abs() >= f32::MIN_POSITIVE)
    }

    // TRLC-LINKS: REQ-SIM-003
    #[test]
    fn add_matches_ieee_single_in_rnd32() {
        // In RND32 round-to-nearest mode the processor is IEEE single compliant except for
        // denormals and NaN results (PGR 3-38).
        let vals = [
            1.0f32, -1.0, 3.5, 1e-3, 123456.78, -7.25e10, 1.0e-30, 3.4e38, 0.1, 0.2, 2.0e-38,
        ];
        for &a in &vals {
            for &b in &vals {
                check_ieee(a, b);
            }
        }
    }

    /// a + b, a - b and a * b agree with IEEE single where it is representable.
    fn check_ieee(a: f32, b: f32) {
        for (op, want, sign) in [(PLUS, a + b, '+'), (MINUS, a - b, '-')] {
            let r = add([f32n(a), f32n(b)], op, N32);
            if representable(want) {
                assert_eq!((to_f32(r.v), r.v & 0xFF), (want, 0), "{a} {sign} {b}");
            }
        }
        let m = mul(f32n(a), f32n(b), N32);
        if representable(a * b) {
            assert_eq!(to_f32(m.v), a * b, "{a} * {b}");
        }
    }

    // TRLC-LINKS: REQ-SIM-003
    #[test]
    fn fast_path_agrees_with_exact_path() {
        let mut seed = 0x1234_5678_9abc_def0u64;
        let mut rnd = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed
        };
        let special = [
            0u32,
            0x8000_0000,
            0x7F80_0000,
            0xFF80_0000,
            0x7FC0_0000,
            0x0000_0001,
            0x0080_0000,
            0x7F7F_FFFF,
            0x3F80_0000,
            0x0100_0000,
            0x00FF_FFFF,
        ];
        for k in 0..400_000u32 {
            let pick = |r: u64| -> u64 {
                let b = if r.is_multiple_of(7) {
                    special[(r >> 8) as usize % special.len()]
                } else {
                    (r >> 16) as u32
                };
                // narrow exponents often, to hit cancellation and the underflow boundary
                let b = if k.is_multiple_of(3) {
                    (b & 0x807F_FFFF) | (((r >> 40) as u32 % 6) << 23)
                } else {
                    b
                };
                // sometimes 40-bit operands (low bits set)
                (b as u64) << 8
                    | if r.is_multiple_of(11) {
                        (r >> 3) & 0xFF
                    } else {
                        0
                    }
            };
            let (x, y) = (pick(rnd()), pick(rnd()));
            for (sub, half) in [(false, false), (true, false), (false, true)] {
                let a = add_v([x, y], AddOp { sub, half }, N32);
                let b = add([unpack(x, N32), unpack(y, N32)], AddOp { sub, half }, N32);
                assert_eq!(a, b, "{x:#x} {y:#x} sub {sub} half {half}");
            }
            assert_eq!(
                mul_v(x, y, N32),
                mul(unpack(x, N32), unpack(y, N32), N32),
                "{x:#x} * {y:#x}"
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-003
    #[test]
    fn specials() {
        let inf = F::Inf { neg: false };
        assert!(add([inf, F::Inf { neg: true }], PLUS, N40).invalid);
        assert!(add([inf, inf], MINUS, N40).invalid);
        assert_eq!(add([inf, f(1.0)], PLUS, N40).v, pack_inf(false));
        assert!(mul(inf, F::Zero { neg: false }, N40).invalid);
    }

    // TRLC-LINKS: REQ-SIM-003
    #[test]
    fn nan_and_denormal() {
        assert_eq!(mul(F::NaN, f(1.0), N40).v, NAN40);
        // denormal input flushes to zero
        assert_eq!(unpack(0x00_0000_0100, N40), F::Zero { neg: false });
    }

    // TRLC-LINKS: REQ-SIM-003
    #[test]
    fn overflow_and_underflow() {
        // overflow: nearest -> inf, trunc -> NORM.MAX
        let big = f(3.0e38);
        let r = add([big, big], PLUS, N40);
        assert!(r.exc.overflow && r.v == pack_inf(false));
        let r = add([big, big], PLUS, T40);
        assert_eq!(r.v, pack_normmax(false, false));
        // underflow flushes to zero
        let r = mul(f(1e-30), f(1e-30), N40);
        assert!(r.exc.underflow && r.v == 0);
    }

    fn num(exp: i32, man: u64) -> F {
        F::Num {
            neg: false,
            exp,
            man,
        }
    }

    // TRLC-LINKS: REQ-SIM-003
    #[test]
    fn rounding_40bit_ties_even() {
        let one = num(0, 1 << 31);
        // 1 + 2^-32 is exactly half an LSB of the 31-bit fraction: ties to even -> 1.0
        assert_eq!(add([one, num(-32, 1 << 31)], PLUS, N40).v, pack(one));
        // 1 + 3*2^-33 -> rounds up to 1 + 2^-31; truncation keeps 1.0
        let t2 = num(-32, 3 << 30);
        assert_eq!(add([one, t2], PLUS, N40).v, pack(one) + 1);
        assert_eq!(add([one, t2], PLUS, T40).v, pack(one));
    }
}
