// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! Exact IEEE-style binary floating point (8-bit exponent, 23- or 31-bit fraction) for the
//! FIR/IIR accelerators: multiplication and addition are computed exactly and rounded once
//! with the accelerator's rounding mode (FIRCTL1/IIRCTL1 RND, HWR A-73). The 40-bit format is
//! the SHARC extended format: sign, 8-bit exponent, 31-bit fraction (PGR 23-x).

/// Rounding mode (FIR_RND/IIR_RND field values, HWR table A-45).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) enum Rnd {
    NearestEven,
    Zero,
    PosInf,
    NegInf,
    /// "round to nearest up": ties away from zero (open question)
    NearestAway,
    /// "round away from zero"
    Away,
}

impl Rnd {
    // TRLC-LINKS: REQ-SIM-003
    pub fn from_field(v: u32) -> Rnd {
        match v & 7 {
            1 => Rnd::Zero,
            2 => Rnd::PosInf,
            3 => Rnd::NegInf,
            4 => Rnd::NearestAway,
            5 => Rnd::Away,
            _ => Rnd::NearestEven,
        }
    }
}

/// Operation flags (FIRMACSTAT/IIRMACSTAT per unit: zero, infinity, invalid).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct Flags {
    pub zero: bool,
    pub inf: bool,
    pub invalid: bool,
}

/// Format: `frac` fraction bits (23 for 32-bit, 31 for 40-bit), exponent 8 bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct Fmt {
    pub frac: u32,
}

pub(crate) const F32: Fmt = Fmt { frac: 23 };
pub(crate) const F40: Fmt = Fmt { frac: 31 };

const BIAS: i32 = 127;

enum Val {
    Zero(bool),
    Inf(bool),
    Nan,
    /// sign, significand (with the hidden bit for normals), exponent: value = sig x 2^exp
    Fin(bool, u128, i32),
}

impl Fmt {
    // TRLC-LINKS: REQ-SIM-003
    fn bits(&self) -> u32 {
        self.frac + 9
    }
    // TRLC-LINKS: REQ-SIM-003
    fn unpack(&self, x: u64) -> Val {
        let s = x >> (self.bits() - 1) & 1 != 0;
        let e = ((x >> self.frac) & 0xFF) as i32;
        let f = (x & ((1u64 << self.frac) - 1)) as u128;
        match e {
            0 if f == 0 => Val::Zero(s),
            0 => Val::Fin(s, f, 1 - BIAS - self.frac as i32),
            255 if f == 0 => Val::Inf(s),
            255 => Val::Nan,
            _ => Val::Fin(s, f | 1 << self.frac, e - BIAS - self.frac as i32),
        }
    }
    // TRLC-LINKS: REQ-SIM-003
    fn pack(&self, s: bool, e: u64, f: u64) -> u64 {
        (s as u64) << (self.bits() - 1) | e << self.frac | f
    }
    // TRLC-LINKS: REQ-SIM-003
    pub fn nan(&self) -> u64 {
        // default quiet NaN (open question: the accelerator's NaN pattern)
        self.pack(false, 255, 1 << (self.frac - 1))
    }
    // TRLC-LINKS: REQ-SIM-003
    fn inf(&self, s: bool) -> u64 {
        self.pack(s, 255, 0)
    }
    // TRLC-LINKS: REQ-SIM-003
    fn max(&self, s: bool) -> u64 {
        self.pack(s, 254, (1 << self.frac) - 1)
    }

    // TRLC-LINKS: REQ-SIM-003
    /// Rounds sign x sig x 2^exp (sig != 0) to the format.
    fn round(&self, s: bool, (sig, exp): (u128, i32), mode: Rnd) -> u64 {
        let p = self.frac + 1; // significand bits
        let (sig, exp, sticky) = normalize(sig, exp, p + 2);
        // value = sig x 2^exp with sig in [2^(p+1), 2^(p+2)); the unbiased exponent of the
        // leading bit is exp + p + 1
        let lead = exp + p as i32 + 1;
        let emin = 1 - BIAS;
        let mut shift = 2u32; // drop the two extra bits
        if lead < emin {
            // subnormal: the result has fewer bits
            shift += (emin - lead) as u32;
        }
        let q = round_off((sig, shift), (s, sticky), mode);
        // q now has p bits (normal) or fewer (subnormal); a carry may add one bit
        if lead < emin {
            let e_res = if q >> self.frac != 0 {
                1 // rounded up into the smallest normal
            } else {
                0
            };
            return self.pack(s, e_res, (q & ((1 << self.frac) - 1)) as u64);
        }
        self.round_normal(s, (q, lead + BIAS), mode)
    }

    // TRLC-LINKS: REQ-SIM-003
    /// A rounded normal significand `q` with biased exponent `e_res`: renormalised after a
    /// carry; an overflow gives infinity or the largest finite value depending on the mode.
    fn round_normal(&self, s: bool, (mut q, mut e_res): (u128, i32), mode: Rnd) -> u64 {
        if q >> (self.frac + 1) != 0 {
            q >>= 1;
            e_res += 1;
        }
        if e_res >= 255 {
            return if overflows_to_inf(mode, s) {
                self.inf(s)
            } else {
                self.max(s)
            };
        }
        self.pack(s, e_res as u64, (q & ((1 << self.frac) - 1)) as u64)
    }

    // TRLC-LINKS: REQ-SIM-003
    pub fn mul(&self, (a, b): (u64, u64), mode: Rnd, fl: &mut Flags) -> u64 {
        let r = match (self.unpack(a), self.unpack(b)) {
            (Val::Nan, _) | (_, Val::Nan) => {
                fl.invalid = true;
                self.nan()
            }
            (Val::Inf(_), Val::Zero(_)) | (Val::Zero(_), Val::Inf(_)) => {
                fl.invalid = true;
                self.nan()
            }
            (Val::Inf(x), Val::Inf(y))
            | (Val::Inf(x), Val::Fin(y, ..))
            | (Val::Fin(x, ..), Val::Inf(y)) => self.inf(x != y),
            (Val::Zero(x), Val::Zero(y))
            | (Val::Zero(x), Val::Fin(y, ..))
            | (Val::Fin(x, ..), Val::Zero(y)) => self.pack(x != y, 0, 0),
            (Val::Fin(x, ma, ea), Val::Fin(y, mb, eb)) => {
                self.round(x != y, (ma * mb, ea + eb), mode)
            }
        };
        self.classify(r, fl);
        r
    }

    // TRLC-LINKS: REQ-SIM-003
    pub fn add(&self, (a, b): (u64, u64), mode: Rnd, fl: &mut Flags) -> u64 {
        let r = match (self.unpack(a), self.unpack(b)) {
            (Val::Nan, _) | (_, Val::Nan) => {
                fl.invalid = true;
                self.nan()
            }
            (Val::Inf(x), Val::Inf(y)) if x != y => {
                fl.invalid = true;
                self.nan()
            }
            (Val::Inf(x), _) | (_, Val::Inf(x)) => self.inf(x),
            (Val::Zero(x), Val::Zero(y)) => self.pack(zero_sum_sign(x, y, mode), 0, 0),
            (Val::Zero(_), Val::Fin(..)) => b & self.mask(),
            (Val::Fin(..), Val::Zero(_)) => a & self.mask(),
            (Val::Fin(sa, ma, ea), Val::Fin(sb, mb, eb)) => {
                self.add_fin((sa, ma, ea), (sb, mb, eb), mode)
            }
        };
        self.classify(r, fl);
        r
    }

    // TRLC-LINKS: REQ-SIM-003
    /// The rounded sum of two finite nonzero values (sign, significand, exponent).
    fn add_fin(&self, x: (bool, u128, i32), y: (bool, u128, i32), mode: Rnd) -> u64 {
        // align to the smaller exponent, keeping at most 100 bits of distance exact
        let ((hi_s, hi_m, hi_e), (lo_s, lo_m, lo_e)) = if x.2 >= y.2 { (x, y) } else { (y, x) };
        let d = (hi_e - lo_e) as u32;
        let (hm, lm, e, sticky) = if d <= 80 {
            (hi_m << d, lo_m, lo_e, false)
        } else {
            // the small operand only contributes a sticky bit below the guard bits
            (hi_m << 80, 1u128, hi_e - 80, true)
        };
        let _ = sticky;
        if hi_s == lo_s {
            self.round(hi_s, (hm + lm, e), mode)
        } else if hm > lm {
            self.round(hi_s, (hm - lm, e), mode)
        } else if lm > hm {
            self.round(lo_s, (lm - hm, e), mode)
        } else {
            // exact cancellation: +0, -0 toward -infinity
            self.pack(mode == Rnd::NegInf, 0, 0)
        }
    }

    // TRLC-LINKS: REQ-SIM-003
    fn mask(&self) -> u64 {
        (1u64 << self.bits()) - 1
    }

    // TRLC-LINKS: REQ-SIM-003
    fn classify(&self, r: u64, fl: &mut Flags) {
        match self.unpack(r) {
            Val::Zero(_) => fl.zero = true,
            Val::Inf(_) => fl.inf = true,
            _ => {}
        }
    }
}

// TRLC-LINKS: REQ-SIM-003
/// Normalises sig x 2^exp (sig != 0) to exactly `want` significant bits; the bits shifted
/// out are returned as a sticky flag.
fn normalize(mut sig: u128, mut exp: i32, want: u32) -> (u128, i32, bool) {
    let mut sticky = false;
    let nb = 128 - sig.leading_zeros();
    if nb > want {
        let sh = nb - want;
        sticky = sig & ((1u128 << sh) - 1) != 0;
        sig >>= sh;
        exp += sh as i32;
    } else if nb < want {
        let sh = want - nb;
        sig <<= sh;
        exp -= sh as i32;
    }
    (sig, exp, sticky)
}

// TRLC-LINKS: REQ-SIM-003
/// Drops the low `shift` bits of `sig` (sign `s`, `sticky`: nonzero bits already dropped),
/// rounding in `mode`.
fn round_off((sig, shift): (u128, u32), (s, sticky): (bool, bool), mode: Rnd) -> u128 {
    let (q, rem_bits, half) = split_low(sig, shift);
    let rem_nonzero = rem_bits != 0 || sticky;
    let inc = match mode {
        Rnd::NearestEven | Rnd::NearestAway => {
            shift < 129 && nearest_up(q, (rem_bits, half, sticky), mode == Rnd::NearestAway)
        }
        directed => directed_up(directed, s, rem_nonzero),
    };
    if inc {
        q + 1
    } else {
        q
    }
}

// TRLC-LINKS: REQ-SIM-003
/// `sig` split at bit `shift`: the kept high part, the dropped bits and half an ulp of the
/// kept part (0 when no bit of it lies within the 128 bits).
fn split_low(sig: u128, shift: u32) -> (u128, u128, u128) {
    let (q, rem_bits) = if shift >= 128 {
        (0u128, sig)
    } else {
        (sig >> shift, sig & ((1u128 << shift) - 1))
    };
    let half = if shift >= 129 {
        0
    } else {
        1u128 << (shift - 1)
    };
    (q, rem_bits, half)
}

// TRLC-LINKS: REQ-SIM-003
/// Whether a directed rounding mode (or away from zero) rounds an inexact result up.
fn directed_up(mode: Rnd, s: bool, rem_nonzero: bool) -> bool {
    match mode {
        Rnd::Zero => false,
        Rnd::PosInf => rem_nonzero && !s,
        Rnd::NegInf => rem_nonzero && s,
        Rnd::Away | Rnd::NearestEven | Rnd::NearestAway => rem_nonzero,
    }
}

// TRLC-LINKS: REQ-SIM-003
/// The sign of the sum of two zeros: +0 + -0 = +0 except toward -infinity (IEEE 754 §6.3).
fn zero_sum_sign(x: bool, y: bool, mode: Rnd) -> bool {
    if x == y {
        x
    } else {
        mode == Rnd::NegInf
    }
}

// TRLC-LINKS: REQ-SIM-003
/// Round to nearest: above half rounds up, a tie goes away (`away`) or to even.
fn nearest_up(q: u128, (rem_bits, half, sticky): (u128, u128, bool), away: bool) -> bool {
    if rem_bits > half || (rem_bits == half && sticky) {
        true
    } else if rem_bits == half && !sticky {
        away || q & 1 == 1
    } else {
        false
    }
}

// TRLC-LINKS: REQ-SIM-003
/// An overflow rounds to infinity (or else to the largest finite value).
fn overflows_to_inf(mode: Rnd, s: bool) -> bool {
    match mode {
        Rnd::NearestEven | Rnd::NearestAway | Rnd::Away => true,
        Rnd::Zero => false,
        Rnd::PosInf => !s,
        Rnd::NegInf => s,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn m(a: f32, b: f32, r: Rnd) -> f32 {
        f32::from_bits(F32.mul(
            (a.to_bits() as u64, b.to_bits() as u64),
            r,
            &mut Flags::default(),
        ) as u32)
    }
    fn a(a: f32, b: f32, r: Rnd) -> f32 {
        f32::from_bits(F32.add(
            (a.to_bits() as u64, b.to_bits() as u64),
            r,
            &mut Flags::default(),
        ) as u32)
    }
    // TRLC-LINKS: REQ-SIM-003
    #[test]
    fn matches_native_round_to_nearest() {
        // pseudo-random operands incl. subnormals
        let mut x: u32 = 0x1234_5678;
        for _ in 0..200_000 {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            let p = f32::from_bits(x);
            let q = f32::from_bits(x.rotate_left(11) ^ 0x8040_0000);
            if p.is_nan() || q.is_nan() {
                continue;
            }
            let (mn, an) = (p * q, p + q);
            assert_eq!(
                m(p, q, Rnd::NearestEven).to_bits(),
                mn.to_bits(),
                "{p:e}*{q:e}"
            );
            assert_eq!(
                a(p, q, Rnd::NearestEven).to_bits(),
                an.to_bits(),
                "{p:e}+{q:e}"
            );
        }
    }
    // TRLC-LINKS: REQ-SIM-003
    #[test]
    fn directed_modes() {
        // 0.1f32 x 10 = 1.0000000149...: inexact just above 1
        let up = f32::from_bits(0x3F80_0001);
        let one_up = f32::from_bits(1.0f32.to_bits() + 1);
        // tie: 1 + 2^-24 is halfway; away rounds up, even stays
        let h = f32::from_bits(0x3380_0000); // 2^-24
        let cases = [
            (m(0.1, 10.0, Rnd::Zero), 1.0),
            (m(0.1, 10.0, Rnd::NegInf), 1.0),
            (m(0.1, 10.0, Rnd::PosInf), up),
            (m(-0.1, 10.0, Rnd::Away), -up),
            (a(1.0, 1e-30, Rnd::PosInf), one_up),
            (a(1.0, 1e-30, Rnd::Zero), 1.0),
            (a(-1.0, -1e-30, Rnd::NegInf), -one_up),
            (a(f32::MAX, f32::MAX, Rnd::Zero), f32::MAX),
            (a(1.0, h, Rnd::NearestEven), 1.0),
            (a(1.0, h, Rnd::NearestAway), up),
        ];
        for (k, (got, want)) in cases.into_iter().enumerate() {
            assert_eq!(got, want, "case {k}");
        }
        assert!(a(f32::MAX, f32::MAX, Rnd::NearestEven).is_infinite());
        let mut f = Flags::default();
        F32.mul(
            (f32::INFINITY.to_bits() as u64, 0),
            Rnd::NearestEven,
            &mut f,
        );
        assert!(f.invalid);
    }
}
