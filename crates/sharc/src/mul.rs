// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Multiplier (PGR 3-13..3-20, 11-49..11-67): fixed-point multiply/accumulate into the 80-bit
//! MR registers, SAT, RND, MR transfers, and floating-point multiply.

use crate::alu::{Flags, Mode};
use crate::float::{self, NAN40};
use crate::regs::{astat as A, stky as S};
use sharc_isa::compute::{Mr, MrPart, MulDst, MulMod, MulOp};

/// 80-bit MR mask.
pub const MR80: u128 = (1u128 << 80) - 1;

// TRLC-LINKS: REQ-SIM-002
/// Sign-extend an 80-bit value to i128.
pub fn sx80(v: u128) -> i128 {
    ((v << 48) as i128) >> 48
}

/// Outcome of a multiplier operation.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct MulOut {
    /// Value for Rn (40-bit register image).
    pub rn: Option<u64>,
    /// New value of MRF (`false`) or MRB (`true`).
    pub mr: Option<(bool, u128)>,
}

// TRLC-LINKS: REQ-SIM-002
fn set(f: &mut Flags, bit: u32, on: bool) {
    if on {
        f.astat |= bit
    } else {
        f.astat &= !bit
    }
}

/// How a fixed-point multiplier result is read: signed (either operand), fractional, and
/// whether it can overflow (not for SAT).
#[derive(Clone, Copy, Debug)]
struct MulKind {
    signed: bool,
    frac: bool,
    mv_allowed: bool,
}

// TRLC-LINKS: REQ-SIM-002
/// Fixed-point result flags (PGR table A-6 MV/MU definitions; ch. 11 gives different bit counts
/// for fractional results, open question #mv-bits).
fn fixed_flags(f: &mut Flags, r: u128, k: MulKind) {
    let mv = k.mv_allowed && overflowed(r, k);
    let mu = k.frac && all_same(r, (79, 32), k.signed) && r & 0xFFFF_FFFF != 0;
    set(f, A::MN, (r >> 79) & 1 != 0);
    set(f, A::MV, mv);
    set(f, A::MU, mu);
    set(f, A::MI, false);
    if mv {
        f.stky |= S::MOS;
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Bits `hi..=lo` of `r` are all zero, or all ones for a signed result.
fn all_same(r: u128, (hi, lo): (u32, u32), signed: bool) -> bool {
    let n = hi - lo + 1;
    let field = (r >> lo) & ((1u128 << n) - 1);
    field == 0 || (signed && field == (1u128 << n) - 1)
}

// TRLC-LINKS: REQ-SIM-002
/// The result does not fit its format (the bits above it are not a sign extension).
fn overflowed(r: u128, k: MulKind) -> bool {
    match (k.signed, k.frac) {
        (true, true) => !all_same(r, (79, 63), true),
        (true, false) => !all_same(r, (79, 31), true),
        (false, true) => (r >> 64) & 0xFFFF != 0,
        (false, false) => (r >> 32) & 0xFFFF_FFFF_FFFF != 0,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Round to nearest at bit 32 (the MR1/MR0 boundary, PGR 3-16), ties to even, clearing MR0.
fn round32(r: u128) -> u128 {
    let low = r & 0xFFFF_FFFF;
    let mut hi = r >> 32;
    if low > 0x8000_0000 || (low == 0x8000_0000 && hi & 1 == 1) {
        hi += 1;
    }
    (hi << 32) & MR80
}

// TRLC-LINKS: REQ-SIM-002
/// The register-file part of an 80-bit result: bits 63-32 (fractional) or 31-0 (integer).
fn to_rn(r: u128, frac: bool) -> u64 {
    let v = if frac { (r >> 32) as u32 } else { r as u32 };
    (v as u64) << 8
}

// TRLC-LINKS: REQ-SIM-002
fn product(x: u32, y: u32, m: MulMod) -> u128 {
    let xi: i128 = if m.xs { x as i32 as i128 } else { x as i128 };
    let yi: i128 = if m.ys { y as i32 as i128 } else { y as i128 };
    let mut p = xi * yi;
    // PGR 3-14: both inputs fractional and signed -> shift left one bit
    if m.frac && m.xs && m.ys {
        p <<= 1;
    }
    (p as u128) & MR80
}

/// The operands of a fixed-point multiplier operation: the 32-bit fields `x`, `y` and the
/// current MRF and MRB.
#[derive(Clone, Copy, Debug)]
pub struct MulIn {
    pub op: MulOp,
    pub x: u32,
    pub y: u32,
    pub mr: [u128; 2],
}

impl MulIn {
    // TRLC-LINKS: REQ-SIM-002
    /// The value of MR register `r`.
    fn mr_of(&self, r: Mr) -> u128 {
        self.mr[(r == Mr::Mrb) as usize]
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Where a result goes: to Rn (`rn_out`, the part per `frac`) or to MR register `mr`.
fn result(r: u128, rn_out: bool, (frac, mr): (bool, Mr)) -> MulOut {
    if rn_out {
        MulOut {
            rn: Some(to_rn(r, frac)),
            mr: None,
        }
    } else {
        MulOut {
            rn: None,
            mr: Some((mr == Mr::Mrb, r)),
        }
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Execute a fixed-point multiplier operation.
pub fn fixed(a: MulIn, f: &mut Flags) -> MulOut {
    match a.op {
        MulOp::Mul { dst, m } => mul(a, (dst, m), f),
        MulOp::Mac { .. } => mac(a, f),
        MulOp::Sat { .. } => sat(a, f),
        MulOp::Rnd {
            src,
            to_rn: rn,
            signed,
        } => {
            let r = round32(a.mr_of(src));
            let k = MulKind {
                signed,
                frac: true,
                mv_allowed: true,
            };
            fixed_flags(f, r, k);
            result(r, rn, (true, src))
        }
        MulOp::Clear(mr) => {
            for b in [A::MN, A::MV, A::MU, A::MI] {
                set(f, b, false);
            }
            result(0, false, (false, mr))
        }
        MulOp::FMul => unreachable!("float multiply via fmul()"),
    }
}

// TRLC-LINKS: REQ-SIM-002
/// A multiply to Rn or an MR register.
fn mul(a: MulIn, (dst, m): (MulDst, MulMod), f: &mut Flags) -> MulOut {
    let mut r = product(a.x, a.y, m);
    if m.rnd {
        r = round32(r);
    }
    let k = MulKind {
        signed: m.xs || m.ys,
        frac: m.frac,
        mv_allowed: true,
    };
    fixed_flags(f, r, k);
    match dst {
        MulDst::Rn => result(r, true, (m.frac, Mr::Mrf)),
        MulDst::Mr(mr) => result(r, false, (m.frac, mr)),
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Multiply-accumulate (add or subtract the product) to Rn or the accumulator.
fn mac(a: MulIn, f: &mut Flags) -> MulOut {
    let MulOp::Mac {
        sub,
        acc,
        to_rn: rn,
        m,
    } = a.op
    else {
        return MulOut::default();
    };
    let p = sx80(product(a.x, a.y, m));
    let acc_v = sx80(a.mr_of(acc));
    let mut r = (if sub { acc_v - p } else { acc_v + p }) as u128 & MR80;
    if m.rnd {
        r = round32(r);
    }
    let k = MulKind {
        signed: m.xs || m.ys,
        frac: m.frac,
        mv_allowed: true,
    };
    fixed_flags(f, r, k);
    result(r, rn, (m.frac, acc))
}

// TRLC-LINKS: REQ-SIM-002
/// SAT: saturate MR to the format's limits (PGR table 3-4).
fn sat(a: MulIn, f: &mut Flags) -> MulOut {
    let MulOp::Sat {
        src,
        to_rn: rn,
        signed,
        frac,
    } = a.op
    else {
        return MulOut::default();
    };
    let r = saturate(a.mr_of(src), signed, frac);
    let k = MulKind {
        signed,
        frac,
        mv_allowed: false,
    };
    fixed_flags(f, r, k);
    result(r, rn, (frac, src))
}

// TRLC-LINKS: REQ-SIM-002
/// `u` saturated to the maximum values of PGR table 3-4.
fn saturate(u: u128, signed: bool, frac: bool) -> u128 {
    let v = sx80(u);
    match (signed, frac) {
        (true, true) => v.clamp(-(1i128 << 63), (1i128 << 63) - 1) as u128 & MR80,
        (true, false) => v.clamp(-(1i128 << 31), (1i128 << 31) - 1) as u128 & MR80,
        (false, true) => u.min((1u128 << 64) - 1),
        (false, false) => u.min(0xFFFF_FFFF),
    }
}

// TRLC-LINKS: REQ-SIM-002
/// MR register to data register (PGR 3-15 figure 3-3): MR2 is sign-extended from 16 bits.
pub fn mr_read(mr: u128, part: MrPart) -> u64 {
    let v = match part.part {
        0 => mr as u32,
        1 => (mr >> 32) as u32,
        _ => (mr >> 64) as u16 as i16 as i32 as u32,
    };
    (v as u64) << 8
}

// TRLC-LINKS: REQ-SIM-002
/// Data register (32-bit field) to MR part (PGR 3-15): MR1 writes sign-extend into MR2.
pub fn mr_write(mr: u128, part: MrPart, v: u32) -> u128 {
    match part.part {
        0 => (mr & !0xFFFF_FFFF) | v as u128,
        1 => {
            let ext: u128 = if v >> 31 != 0 { 0xFFFF } else { 0 };
            (mr & 0xFFFF_FFFF) | (v as u128) << 32 | ext << 64
        }
        _ => (mr & ((1u128 << 64) - 1)) | ((v & 0xFFFF) as u128) << 64,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// MR transfer flags: all multiplier flags cleared (PGR table 3-5).
pub fn mr_move_flags(f: &mut Flags) {
    for b in [A::MN, A::MV, A::MU, A::MI] {
        set(f, b, false);
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Floating-point multiply Fn = Fx * Fy (PGR 11-67).
pub fn fmul([xv, yv]: [u64; 2], m: Mode, f: &mut Flags) -> u64 {
    let r = float::mul_v(xv, yv, m.rnd);
    set(f, A::MN, r.v >> 39 != 0 && r.v != NAN40);
    set(f, A::MV, r.exc.overflow);
    set(f, A::MU, r.exc.underflow);
    set(f, A::MI, r.invalid);
    if r.exc.overflow {
        f.stky |= S::MVS;
    }
    if r.exc.underflow {
        f.stky |= S::MUS;
    }
    if r.invalid {
        f.stky |= S::MIS;
    }
    r.v
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mm([xs, ys, frac, rnd]: [bool; 4]) -> MulMod {
        MulMod { xs, ys, frac, rnd }
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn fractional_ssf_shift() {
        let mut f = Flags::default();
        // 0.5 * 0.5 = 0.25 in 1.31
        let o = fixed(
            MulIn {
                op: MulOp::Mul {
                    dst: MulDst::Rn,
                    m: mm([true, true, true, false]),
                },
                x: 0x4000_0000,
                y: 0x4000_0000,
                mr: [0, 0],
            },
            &mut f,
        );
        assert_eq!(o.rn, Some(0x2000_0000u64 << 8));
        // -1 * -1 overflows in 1.31 (PGR table A-6 MV)
        let o = fixed(
            MulIn {
                op: MulOp::Mul {
                    dst: MulDst::Rn,
                    m: mm([true, true, true, false]),
                },
                x: 0x8000_0000,
                y: 0x8000_0000,
                mr: [0, 0],
            },
            &mut f,
        );
        assert_eq!(o.rn, Some(0x8000_0000u64 << 8));
        assert!(f.astat & A::MV != 0 && f.stky & S::MOS != 0);
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn integer_and_mac() {
        let mut f = Flags::default();
        let o = fixed(
            MulIn {
                op: MulOp::Mul {
                    dst: MulDst::Mr(Mr::Mrf),
                    m: mm([true, true, false, false]),
                },
                x: (-3i32) as u32,
                y: 7,
                mr: [0, 0],
            },
            &mut f,
        );
        let (_, mrf) = o.mr.unwrap();
        assert_eq!(sx80(mrf), -21);
        assert!(f.astat & A::MN != 0);
        let o = fixed(
            MulIn {
                op: MulOp::Mac {
                    sub: true,
                    acc: Mr::Mrf,
                    to_rn: true,
                    m: mm([true, true, false, false]),
                },
                x: 2,
                y: 5,
                mr: [mrf, 0],
            },
            &mut f,
        );
        assert_eq!(o.rn, Some(((-31i32) as u32 as u64) << 8));
        // unsigned integer overflow region is bits 79-32
        let o = fixed(
            MulIn {
                op: MulOp::Mul {
                    dst: MulDst::Rn,
                    m: mm([false, false, false, false]),
                },
                x: 0xFFFF_FFFF,
                y: 2,
                mr: [0, 0],
            },
            &mut f,
        );
        assert_eq!(o.rn, Some(0xFFFF_FFFEu64 << 8));
        assert!(f.astat & A::MV != 0);
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn sat_rnd_moves() {
        let mut f = Flags::default();
        let big = (1u128 << 70) & MR80;
        let o = fixed(
            MulIn {
                op: MulOp::Sat {
                    src: Mr::Mrf,
                    to_rn: false,
                    signed: true,
                    frac: true,
                },
                x: 0,
                y: 0,
                mr: [big, 0],
            },
            &mut f,
        );
        assert_eq!(o.mr.unwrap().1, 0x7FFF_FFFF_FFFF_FFFF);
        let o = fixed(
            MulIn {
                op: MulOp::Rnd {
                    src: Mr::Mrb,
                    to_rn: true,
                    signed: true,
                },
                x: 0,
                y: 0,
                mr: [0, 0x1_8000_0000],
            },
            &mut f,
        );
        assert_eq!(o.rn, Some(2u64 << 8)); // tie to even: 1.5 -> 2
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn mr_moves() {
        let mr = mr_write(
            0,
            MrPart {
                mr: Mr::Mrf,
                part: 1,
            },
            0x8000_0000,
        );
        assert_eq!(mr >> 64, 0xFFFF);
        assert_eq!(
            mr_read(
                mr,
                MrPart {
                    mr: Mr::Mrf,
                    part: 2
                }
            ),
            0xFFFF_FFFFu64 << 8
        );
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn float_mul() {
        let mut f = Flags::default();
        let v = fmul(
            [float::from_f32(1.5), float::from_f32(-2.0)],
            Mode::default(),
            &mut f,
        );
        assert_eq!(float::to_f32(v), -3.0);
        assert!(f.astat & A::MN != 0);
    }
}
