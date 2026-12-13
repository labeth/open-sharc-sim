// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! A-law and µ-law companding per ITU-T G.711 (the SPORTs compand "according to the CCITT
//! G.711 specification", HWR 11-16). Linear values are 16-bit two's complement for µ-law
//! (14-bit magnitude range) and A-law (13-bit range), MSB-aligned as G.711 defines them.

// TRLC-LINKS: REQ-SIM-008
/// µ-law compression of a 16-bit linear sample.
pub fn ulaw_encode(pcm: i16) -> u8 {
    const BIAS: i32 = 0x84;
    const CLIP: i32 = 32635;
    let mut x = pcm as i32;
    let sign = if x < 0 { 0x80 } else { 0 };
    if x < 0 {
        x = -x;
    }
    x = x.min(CLIP) + BIAS;
    let mut exp = 7;
    let mut mask = 0x4000;
    while exp > 0 && x & mask == 0 {
        exp -= 1;
        mask >>= 1;
    }
    let mant = (x >> (exp + 3)) & 0x0F;
    !(sign | (exp << 4) | mant) as u8
}

// TRLC-LINKS: REQ-SIM-008
/// µ-law expansion to a 16-bit linear sample.
pub fn ulaw_decode(u: u8) -> i16 {
    let u = !u;
    let sign = u & 0x80;
    let exp = (u >> 4) & 7;
    let mant = (u & 0x0F) as i32;
    let x = (((mant << 3) + 0x84) << exp) - 0x84;
    (if sign != 0 { -x } else { x }) as i16
}

// TRLC-LINKS: REQ-SIM-008
/// A-law compression of a 16-bit linear sample.
pub fn alaw_encode(pcm: i16) -> u8 {
    let mut x = pcm as i32 >> 3; // 13-bit
    let sign = if x >= 0 { 0x80 } else { 0 };
    if x < 0 {
        x = -x - 1;
    }
    let (exp, mant) = if x < 32 {
        (0, x >> 1)
    } else {
        let mut e = 1;
        while e < 7 && x >= (64 << (e - 1)) {
            e += 1;
        }
        (e, (x >> e) & 0x0F)
    };
    let v = (sign | (exp << 4) | mant.min(15)) as u8;
    v ^ 0x55
}

// TRLC-LINKS: REQ-SIM-008
/// A-law expansion to a 16-bit linear sample.
pub fn alaw_decode(a: u8) -> i16 {
    let a = a ^ 0x55;
    let sign = a & 0x80;
    let exp = ((a >> 4) & 7) as i32;
    let mant = (a & 0x0F) as i32;
    let x = if exp == 0 {
        (mant << 4) + 8
    } else {
        ((mant << 4) + 0x108) << (exp - 1)
    };
    (if sign != 0 { x } else { -x }) as i16
}

#[cfg(test)]
mod tests {
    use super::*;
    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn g711_reference_points() {
        // G.711 table values
        assert_eq!((ulaw_encode(0), alaw_encode(0)), (0xFF, 0xD5));
        let ulaw = [0xFF, 0x80, 0x00].map(ulaw_decode);
        assert_eq!(ulaw, [0, 32124, -32124]);
        let alaw = [0xD5, 0xAA, 0x2A].map(alaw_decode);
        assert_eq!(alaw, [8, 32256, -32256]);
        // round trips stay within one quantisation step
        for x in (-32000i32..32000).step_by(97) {
            let u = ulaw_decode(ulaw_encode(x as i16)) as i32;
            let a = alaw_decode(alaw_encode(x as i16)) as i32;
            let step = (x.abs() / 16).max(16);
            assert!((u - x).abs() <= step, "u {x} {u}");
            assert!((a - x).abs() <= step, "a {x} {a}");
        }
    }
}
