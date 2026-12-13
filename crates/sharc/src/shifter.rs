// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Barrel shifter and bit FIFO (PGR 3-21..3-32, 11-56..11-91).

use crate::alu::Flags;
use crate::regs::astat as A;
use sharc_isa::compute::ShiftOp;

/// The y operand: the 32-bit fixed field of Ry, or the type 6 immediate (DATAEX:DATA).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Y {
    Reg(u32),
    Imm(u16),
}

/// Bit FIFO state of one PE (PGR 3-27).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Bff {
    pub fifo: u64,
    /// Write pointer, 0..=64 (7 bits stored).
    pub wrp: u32,
}

// TRLC-LINKS: REQ-SIM-002
fn set(f: &mut Flags, bit: u32, on: bool) {
    if on {
        f.astat |= bit
    } else {
        f.astat &= !bit
    }
}

impl Y {
    // TRLC-LINKS: REQ-SIM-002
    /// Shift count / bit position: SHF8 field (bits 15-8 of the register = low 8 bits of the
    /// fixed field) as a signed byte (PGR 3-23 fig. 3-4; open question #shift-y).
    fn shf8(self) -> i32 {
        match self {
            Y::Reg(v) => v as u8 as i8 as i32,
            Y::Imm(d) => d as u8 as i8 as i32,
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Bit position for BSET/BCLR/BTGL/BTST: immediates are 0..255 (PGR 11-61).
    fn bitpos(self) -> i32 {
        match self {
            Y::Reg(v) => v as u8 as i8 as i32,
            Y::Imm(d) => (d & 0xFF) as i32,
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    /// (bit6, len6) for FDEP/FEXT (PGR 3-24 fig. 3-5, 10-2 DATAEX).
    fn bitlen(self) -> (u32, u32) {
        let v = match self {
            Y::Reg(v) => v,
            Y::Imm(d) => d as u32,
        };
        (v & 0x3F, (v >> 6) & 0x3F)
    }
    // TRLC-LINKS: REQ-SIM-002
    /// bitlen for BITDEP/BITEXT: the lower 6 bits (PGR 11-87).
    fn len6(self) -> u32 {
        match self {
            Y::Reg(v) => v & 0x3F,
            Y::Imm(d) => (d & 0x3F) as u32,
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    fn data7(self) -> u32 {
        match self {
            Y::Reg(v) => v & 0x7F,
            Y::Imm(d) => (d & 0x7F) as u32,
        }
    }
}

// TRLC-LINKS: REQ-SIM-002
fn lshift(x: u32, n: i32) -> u32 {
    if n >= 32 || n <= -32 {
        0
    } else if n >= 0 {
        x << n
    } else {
        x >> -n
    }
}
// TRLC-LINKS: REQ-SIM-002
fn ashift(x: u32, n: i32) -> u32 {
    if n >= 32 {
        0
    } else if n <= -32 {
        ((x as i32) >> 31) as u32
    } else if n >= 0 {
        x << n
    } else {
        ((x as i32) >> -n) as u32
    }
}

// TRLC-LINKS: REQ-SIM-002
fn mask(len: u32) -> u64 {
    if len >= 64 {
        u64::MAX
    } else {
        (1u64 << len) - 1
    }
}

// TRLC-LINKS: REQ-SIM-002
/// FPACK (PGR 11-77): IEEE single in the 32-bit field to the 16-bit short float.
/// Returns (16-bit value, overflow).
pub fn fpack(x: u32) -> (u16, bool) {
    let s = (x >> 31) as u16;
    let e = (x >> 23) & 0xFF;
    let fr = x & 0x7F_FFFF;
    if e > 135 {
        return (s << 15 | 0x7FFF, true);
    }
    if e > 120 {
        return fpack_normal(s, e, fr);
    }
    if e > 109 {
        // denormal: hidden 1 plus fraction, right-shifted; keep (e - 110) upper bits
        let full = fr | 1 << 23; // 24 bits
        let keep = e - 109; // hidden 1 plus (e - 110) fraction bits
        let m = round_bits(full, 24 - keep) as u16;
        return (s << 15 | m, false);
    }
    (s << 15, false)
}

// TRLC-LINKS: REQ-SIM-002
/// FPACK of a value in the short float's normal range (sign `s`, exponent field `e`,
/// fraction `fr`): a rounding carry may overflow it.
fn fpack_normal(s: u16, e: u32, fr: u32) -> (u16, bool) {
    let mut e4 = ((e >> 7) << 3 | (e & 7)) as u16;
    let mut m = round_bits(fr, 12) as u16;
    if m >> 11 != 0 {
        m = 0;
        e4 += 1;
    }
    if e4 > 15 {
        return (s << 15 | 0x7FFF, true);
    }
    (s << 15 | e4 << 11 | m, false)
}

// TRLC-LINKS: REQ-SIM-002
/// `v` without its `drop` low bits, rounded to nearest even (rounding mode not stated: open
/// question #fpack-round).
fn round_bits(v: u32, drop: u32) -> u32 {
    if drop == 0 {
        return v;
    }
    let q = v >> drop;
    let rem = v & ((1 << drop) - 1);
    let half = 1 << (drop - 1);
    if rem > half || (rem == half && q & 1 == 1) {
        q + 1
    } else {
        q
    }
}

// TRLC-LINKS: REQ-SIM-002
/// FUNPACK (PGR 11-78): 16-bit short float to IEEE single.
pub fn funpack(v: u16) -> u32 {
    let s = (v >> 15) as u32;
    let e4 = ((v >> 11) & 0xF) as u32;
    let m = (v & 0x7FF) as u32;
    if e4 != 0 {
        let msb = e4 >> 3;
        let e8 = msb << 7 | (if msb == 0 { 0xF } else { 0 }) << 3 | (e4 & 7);
        return s << 31 | e8 << 23 | m << 12;
    }
    if m == 0 {
        return s << 31;
    }
    let n = m.leading_zeros() - 21; // leading zeros within 11 bits
    let e8 = 120 - n;
    let rest = (m << (n + 1)) & 0x7FF; // strip the hidden 1
    s << 31 | e8 << 23 | rest << 12
}

/// The operands of a shifter operation: the Rx fixed field `x`, `y`, the old Rn fixed field
/// `rn` (for the OR forms) and the AV flag (for EXP (EX)).
#[derive(Clone, Copy, Debug)]
pub struct ShiftIn {
    pub op: ShiftOp,
    pub x: u32,
    pub y: Y,
    pub rn: u32,
    pub av: bool,
}

// TRLC-LINKS: REQ-SIM-002
/// SZ, SV and SS.
fn szvs(f: &mut Flags, (sz, sv, ss): (bool, bool, bool)) {
    set(f, A::SZ, sz);
    set(f, A::SV, sv);
    set(f, A::SS, ss);
}

// TRLC-LINKS: REQ-SIM-002
/// SZ of a result `r`, SV `sv`, SS clear.
fn zs(f: &mut Flags, r: u32, sv: bool) {
    szvs(f, (r == 0, sv, false));
}

// TRLC-LINKS: REQ-SIM-002
/// Execute a shifter operation. Returns the new Rn fixed field, if any.
pub fn exec(s: ShiftIn, bff: &mut Bff, f: &mut Flags) -> Option<u32> {
    use ShiftOp::*;
    match s.op {
        Lshift | OrLshift | Ashift | OrAshift | Rot => shift(s, f),
        Bclr | Bset | Btgl | Btst => bit_op(s, f),
        Fdep | FdepSe | OrFdep | OrFdepSe | Fext | FextSe => field(s, f),
        Exp | ExpEx | Leftz | Lefto => exponent(s, f),
        Fpack | Funpack => pack(s, f),
        _ => bit_fifo(s, bff, f),
    }
}

// TRLC-LINKS: REQ-SIM-002
/// LSHIFT, ASHIFT (and their OR forms) and ROT.
fn shift(s: ShiftIn, f: &mut Flags) -> Option<u32> {
    use ShiftOp::*;
    let (op, x) = (s.op, s.x);
    if op == Rot {
        let n = s.y.shf8().rem_euclid(32) as u32;
        let r = x.rotate_left(n);
        zs(f, r, false);
        return Some(r);
    }
    let n = s.y.shf8();
    let r = if matches!(op, Lshift | OrLshift) {
        lshift(x, n)
    } else {
        ashift(x, n)
    };
    let r = if matches!(op, OrLshift | OrAshift) {
        r | s.rn
    } else {
        r
    };
    // PGR 11-56: SV set if the input is shifted left by more than 0 (open question
    // #lshift-sv: table A-6 describes significant bits lost instead)
    zs(f, r, n > 0);
    Some(r)
}

// TRLC-LINKS: REQ-SIM-002
/// BCLR, BSET, BTGL and BTST.
fn bit_op(s: ShiftIn, f: &mut Flags) -> Option<u32> {
    use ShiftOp::*;
    let (op, x) = (s.op, s.x);
    let p = s.y.bitpos();
    let inr = (0..=31).contains(&p);
    let b = if inr { 1u32 << p } else { 0 };
    let r = match op {
        Bclr => x & !b,
        Bset => x | b,
        Btgl => x ^ b,
        _ => x,
    };
    if op == Btst {
        // SZ set if the tested bit is 0 or the position is > 31 (PGR 11-62)
        szvs(f, (!inr || x & b == 0, p > 31, false));
        return None;
    }
    zs(f, r, p > 31);
    Some(r)
}

// TRLC-LINKS: REQ-SIM-002
/// FDEP (sign-extended, OR forms) and FEXT (sign-extended).
fn field(s: ShiftIn, f: &mut Flags) -> Option<u32> {
    use ShiftOp::*;
    let (bit, len) = s.y.bitlen();
    let r = match s.op {
        Fext | FextSe => fext(s, (bit, len)),
        _ => fdep(s, (bit, len)),
    };
    zs(f, r, bit + len > 32);
    Some(r)
}

// TRLC-LINKS: REQ-SIM-002
/// FDEP: the low `len` bits of x (sign-extended) at `bit` (ORed into Rn).
fn fdep(s: ShiftIn, (bit, len): (u32, u32)) -> u32 {
    use ShiftOp::*;
    let mut field = s.x as u64 & mask(len);
    let se = matches!(s.op, FdepSe | OrFdepSe);
    if se && len > 0 && (field >> (len - 1)) & 1 == 1 {
        field |= !mask(len);
    }
    let r = if bit >= 64 { 0 } else { (field << bit) as u32 };
    if matches!(s.op, OrFdep | OrFdepSe) {
        r | s.rn
    } else {
        r
    }
}

// TRLC-LINKS: REQ-SIM-002
/// FEXT: `len` bits of x from `bit` (sign-extended when the field fits).
fn fext(s: ShiftIn, (bit, len): (u32, u32)) -> u32 {
    let field = if bit >= 32 {
        0
    } else {
        ((s.x as u64) >> bit) & mask(len)
    };
    let mut r = field;
    let fits = len > 0 && bit + len <= 32;
    if s.op == ShiftOp::FextSe && fits && (field >> (len - 1)) & 1 == 1 {
        r |= !mask(len);
    }
    r as u32
}

// TRLC-LINKS: REQ-SIM-002
/// EXP (EX) and LEFTZ/LEFTO.
fn exponent(s: ShiftIn, f: &mut Flags) -> Option<u32> {
    use ShiftOp::*;
    let x = s.x;
    if matches!(s.op, Leftz | Lefto) {
        let c = if s.op == Leftz {
            x.leading_zeros()
        } else {
            (!x).leading_zeros()
        };
        szvs(f, (c == 0, c == 32, false));
        return Some(c);
    }
    let neg = x >> 31 != 0;
    let sign_bits = if neg {
        (!x).leading_zeros()
    } else {
        x.leading_zeros()
    };
    let ex = s.op == ExpEx;
    let e = if ex && s.av {
        1
    } else {
        -(sign_bits as i32 - 1)
    };
    let r = e as u32;
    szvs(f, (r == 0, false, if ex { s.av ^ neg } else { neg }));
    Some(r)
}

// TRLC-LINKS: REQ-SIM-002
/// FPACK and FUNPACK.
fn pack(s: ShiftIn, f: &mut Flags) -> Option<u32> {
    if s.op == ShiftOp::Funpack {
        szvs(f, (false, false, false));
        return Some(funpack(s.x as u16));
    }
    let (p, ov) = fpack(s.x);
    szvs(f, (false, ov, false));
    // the 16-bit result is extended into the 32-bit field (PGR 3-29; open question
    // #fpack-ext: sign extension chosen)
    Some(p as i16 as i32 as u32)
}

// TRLC-LINKS: REQ-SIM-002
/// The bit FIFO operations: BITDEP, BITEXT (NU), BFFWRP writes and reads.
fn bit_fifo(s: ShiftIn, bff: &mut Bff, f: &mut Flags) -> Option<u32> {
    use ShiftOp::*;
    match s.op {
        Bitdep => {
            bitdep(s, bff, f);
            None
        }
        Bitext | BitextNu => Some(bitext(s, bff, f)),
        BffwrpSet => {
            let v = s.y.data7();
            bff.wrp = v;
            szvs(f, (false, v > 64, false));
            None
        }
        _ => {
            szvs(f, (false, false, false));
            Some(bff.wrp)
        }
    }
}

// TRLC-LINKS: REQ-SIM-002
/// PGR 11-86: BFF |= FDEP Rx BY <64-(wrp+n)>:<n>; wrp += n.
fn bitdep(s: ShiftIn, bff: &mut Bff, f: &mut Flags) {
    let n = s.y.len6();
    let ov = n > 32 || bff.wrp + n > 64;
    if n > 0 && n <= 64 && bff.wrp + n <= 64 {
        let field = s.x as u64 & mask(n);
        bff.fifo |= field << (64 - (bff.wrp + n));
    }
    bff.wrp = (bff.wrp + n) & 0x7F;
    szvs(f, (false, ov, false));
}

// TRLC-LINKS: REQ-SIM-002
/// PGR 11-90: Rn = top n bits; BFF <<= n; wrp -= n (not with NU).
fn bitext(s: ShiftIn, bff: &mut Bff, f: &mut Flags) -> u32 {
    let n = s.y.len6();
    let ov = n > 32 || n > bff.wrp;
    let r = if n == 0 {
        0
    } else {
        (bff.fifo >> (64 - n.min(64))) as u32 & mask(n.min(32)) as u32
    };
    if s.op == ShiftOp::Bitext {
        bff.fifo = if n >= 64 { 0 } else { bff.fifo << n };
        bff.wrp = bff.wrp.wrapping_sub(n) & 0x7F;
    }
    szvs(f, (r == 0, ov, false));
    r
}

#[cfg(test)]
mod tests {
    use super::*;
    use ShiftOp::*;

    fn ex((op, x, y): (ShiftOp, u32, Y), st: (&mut Bff, &mut Flags)) -> Option<u32> {
        let s = ShiftIn {
            op,
            x,
            y,
            rn: 0,
            av: false,
        };
        exec(s, st.0, st.1)
    }

    fn run(op: ShiftOp, x: u32, y: Y) -> (Option<u32>, u32) {
        let mut f = Flags::default();
        let mut b = Bff::default();
        let r = ex((op, x, y), (&mut b, &mut f));
        (r, f.astat)
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn results() {
        let n14 = (-14i32) as u32;
        let cases = [
            (Lshift, 0x8000_0001, Y::Imm(0xFFF), Some(0x4000_0000)), // by -1
            (Ashift, 0x8000_0000, Y::Imm(0xFFC), Some(0xF800_0000)), // by -4
            (Lshift, 1, Y::Reg(40), Some(0)),
            (Rot, 0x8000_0001, Y::Imm(1), Some(3)),
            (Bset, 0, Y::Imm(31), Some(0x8000_0000)),
            // PGR fig. 3-7: R2 len6=8 bit6=16, R1 = 0xFF -> R0 = 0xFF0000
            (Fdep, 0xFF, Y::Reg(8 << 6 | 16), Some(0x00FF_0000)),
            // PGR 11-64 example
            (Fext, 0x00FF_0000, Y::Reg(8 << 6 | 16), Some(0xFF)),
            (FextSe, 0x0080_0000, Y::Reg(8 << 6 | 16), Some(0xFFFF_FF80)),
            (Exp, 0x0001_0000, Y::Imm(0), Some(n14)),
            (Exp, 0x4000_0000, Y::Imm(0), Some(0)),
            (Leftz, 0x0000_0100, Y::Imm(0), Some(23)),
            (Lefto, 0xFF00_0000, Y::Imm(0), Some(8)),
        ];
        for (op, x, y, want) in cases {
            assert_eq!(run(op, x, y).0, want, "{op:?} {x:#x} {y:?}");
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn flags() {
        let (r, a) = run(Bset, 0, Y::Imm(40));
        assert_eq!((r, a & A::SV), (Some(0), A::SV));
        let (_, a) = run(Btst, 4, Y::Imm(2));
        assert_eq!(a & A::SZ, 0);
        let (r, a) = run(Fdep, 0xF, Y::Reg(8 << 6 | 30));
        assert_eq!((r, a & A::SV), (Some(0xC000_0000), A::SV));
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn pack_unpack_round_trip() {
        for v in [1.0f32, -2.5, 0.125, 500.0, 3.0e-3, 4.0e-3] {
            let (p, ov) = fpack(v.to_bits());
            assert!(!ov);
            let u = f32::from_bits(funpack(p));
            assert!(
                (u - v).abs() <= v.abs() / 1024.0 + 1e-8,
                "{v} -> {p:#x} -> {u}"
            );
        }
        assert_eq!(fpack(1.0f32.to_bits()).0, 0x3800);
        assert_eq!(funpack(0x3800), 1.0f32.to_bits());
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn bit_fifo() {
        // PGR 3-28 listing: deposit then extract
        let mut f = Flags::default();
        let mut b = Bff::default();
        ex((BffwrpSet, 0, Y::Imm(0)), (&mut b, &mut f));
        ex((Bitdep, 0b101101, Y::Imm(6)), (&mut b, &mut f));
        ex((Bitdep, 0b111, Y::Imm(3)), (&mut b, &mut f));
        assert_eq!(b.wrp, 9);
        let r = ex((Bitext, 0, Y::Imm(4)), (&mut b, &mut f));
        assert_eq!(r, Some(0b1011));
        let r = ex((BitextNu, 0, Y::Imm(5)), (&mut b, &mut f));
        assert_eq!((r, b.wrp), (Some(0b01111), 5));
        let r = ex((Bitext, 0, Y::Imm(6)), (&mut b, &mut f));
        assert_eq!(r, Some(0b011110));
        assert!(f.astat & A::SV != 0); // more than available
    }
}
