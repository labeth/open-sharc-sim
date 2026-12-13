// ENGMODEL-OWNER-UNIT: FU-SHARC
//! The ADSP-2156x byte address space and its word aliases (DS-2156x rev D tables 2, 3 and 6
//! pp. 8-9, figure 4; PRM 6-9..6-16, Table 6-2 and Table 6-4).
//!
//! Internal L1 memory and L2 RAM have a byte address for every byte; the byte address of a
//! normal word is four times its normal-word address in both (block 0: byte 0x00240000 =
//! normal word 0x00090000; L2: byte 0x20000000 = normal word 0x08000000). DMC0 (L3) has bytes
//! 0x80000000-0xBFFFFFFF; its normal-word window 0x10000000-0x17FFFFFF aliases the first half
//! with an offset (byte 0x80000000 + 4k = normal word 0x10000000 + k, DS-2156x table 6), the
//! second half has no word alias. System MMRs (figure 4: 0x30000000-0x3FFFFFFF) exist in byte
//! space only. Bytes are little endian within a word (PRM 14-21: a `(swse)` load "reads
//! 16-bits from the two byte addressed memory locations at I0 and I0+1 in little endian
//! order"; PRM 36-5: "a normal-word load from a byte-address loads in little-endian format").
//! The mapped I/O spaces (DS-2156x table 5) are not modelled.

use super::sysmem;

/// Byte windows of the private L1 space and L2 RAM, where byte = 4 x normal word: (first
/// byte, last byte), DS-2156x tables 2 and 3 (the 8 Mbit L2 of the ADSP-21569).
const WINDOWS: [(u32, u32); 5] = [
    (0x0024_0000, 0x0026_FFFF), // L1 block 0 (1.5 Mbit)
    (0x002C_0000, 0x002E_FFFF), // L1 block 1 (1.5 Mbit)
    (0x0030_0000, 0x0031_FFFF), // L1 block 2 (1 Mbit)
    (0x0038_0000, 0x0039_FFFF), // L1 block 3 (1 Mbit)
    (0x2000_0000, 0x200F_FFFF), // L2 RAM
];
/// System MMR space (DS-2156x figure 4).
const SMMR: (u32, u32) = (0x3000_0000, 0x3FFF_FFFF);
/// DMC0 (DS-2156x table 6, figure 4: 1 GByte).
const DMC: (u32, u32) = (0x8000_0000, 0xBFFF_FFFF);

// TRLC-LINKS: REQ-SIM-002
/// Whether `a` is in L1 or L2 byte space (byte = 4 x normal word).
fn is_l1_l2_byte(a: u32) -> bool {
    WINDOWS.iter().any(|&(lo, hi)| (lo..=hi).contains(&a))
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-104
/// Whether `a` is a byte address (PRM 6-9: "Scaling occurs automatically for pointers in the
/// byte-addressed space").
pub fn is_byte(a: u32) -> bool {
    is_l1_l2_byte(a) || is_smmr(a) || (DMC.0..=DMC.1).contains(&a)
}

// TRLC-LINKS: REQ-SIM-105
/// Whether `a` is in the system MMR space.
pub fn is_smmr(a: u32) -> bool {
    (SMMR.0..=SMMR.1).contains(&a)
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-104
/// The normal-word address holding byte `a` and the byte's position in that word (0 = bits
/// 7-0); `None` for a byte without a word alias (system MMRs, the upper half of DMC0).
pub fn word_of(a: u32) -> Option<(u32, u32)> {
    if is_l1_l2_byte(a) {
        return Some((a >> 2, a & 3));
    }
    sysmem::dmc_nw_of_byte(a).map(|w| (w, a & 3))
}

// TRLC-LINKS: REQ-SIM-002
/// `B2W` (PRM table 6-4): the word pointer of a byte pointer; `None` when it has no word-space
/// equivalent (the instruction then keeps the value and raises ILAD).
pub fn b2w(a: u32) -> Option<u32> {
    word_of(a).map(|w| w.0)
}

// TRLC-LINKS: REQ-SIM-002
/// `W2B` (PRM table 6-4): the byte pointer of a normal-word pointer, `None` without one.
pub fn w2b(a: u32) -> Option<u32> {
    let l1_l2 = a
        .checked_mul(4)
        .filter(|&b| a < 0x1000_0000 && is_l1_l2_byte(b));
    l1_l2.or_else(|| sysmem::dmc_byte_of_nw(a))
}

/// Access sizes in byte space (PRM 6-9: "scaling is by the size of the access (except in the
/// case of (lw))", table 6-2: lw scales like nw).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Size {
    Byte,
    Short,
    Word,
    Long,
}

impl Size {
    // TRLC-LINKS: REQ-SIM-002
    /// The shift of the address scaling.
    pub fn shift(self) -> u32 {
        match self {
            Size::Byte => 0,
            Size::Short => 1,
            Size::Word | Size::Long => 2,
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Bytes accessed.
    pub fn bytes(self) -> u32 {
        match self {
            Size::Byte => 1,
            Size::Short => 2,
            Size::Word => 4,
            Size::Long => 8,
        }
    }
}

/// One byte-space access: its byte address and size.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lane {
    pub addr: u32,
    pub size: Size,
}

impl Lane {
    // TRLC-LINKS: REQ-SIM-002
    /// The normal words the access touches (an unaligned access spans two or three).
    pub fn words(self) -> std::ops::RangeInclusive<u32> {
        (self.addr >> 2)..=((self.addr + self.size.bytes() - 1) >> 2)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Whether the address meets PRM table 6-13: long words on a long-word boundary; in SIMD
    /// normal words on a normal-word boundary; byte and short accesses anywhere.
    pub fn aligned(self, simd: bool) -> bool {
        let need = match (self.size, simd) {
            (Size::Long, _) => 8,
            (Size::Word, true) => 4,
            _ => 1,
        };
        self.addr.is_multiple_of(need)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The accessed bytes from the words of [`Self::words`] (little endian), zero- or
    /// sign-extended (PRM 14-16..14-19, `(bwse)` / `(swse)`).
    pub fn extract(self, words: &[u32], se: bool) -> u64 {
        let all = words
            .iter()
            .rev()
            .fold(0u128, |acc, &w| acc << 32 | w as u128);
        let n = 8 * self.size.bytes();
        let v = (all >> (8 * (self.addr & 3))) as u64 & (u64::MAX >> (64 - n));
        let ext = 64 - n;
        if se && ext > 0 {
            (((v << ext) as i64) >> ext) as u64 & 0xFFFF_FFFF
        } else {
            v
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The words of [`Self::words`] with the accessed bytes replaced by `v`.
    pub fn insert(self, words: &mut [u32], v: u64) {
        let n = 8 * self.size.bytes();
        let sh = 8 * (self.addr & 3);
        let mask = (u64::MAX >> (64 - n)) as u128;
        let mut all = words
            .iter()
            .rev()
            .fold(0u128, |acc, &w| acc << 32 | w as u128);
        all = (all & !(mask << sh)) | (v as u128 & mask) << sh;
        for (k, w) in words.iter_mut().enumerate() {
            *w = (all >> (32 * k)) as u32;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-008
    /// DS-2156x table 2: the byte window of each L1 block is four times its normal-word one.
    #[test]
    fn l1_byte_windows_alias_normal_words() {
        for (b, want) in [
            (0x0024_0000, Some((0x0009_0000, 0))),
            (0x0026_FFFF, Some((0x0009_BFFF, 3))),
            (0x002C_0005, Some((0x000B_0001, 1))),
            (0x0030_0000, Some((0x000C_0000, 0))),
            (0x0039_FFFE, Some((0x000E_7FFF, 2))),
            (0x2000_0010, Some((0x0800_0004, 0))),
            (0x0027_0000, None),
            (0x0009_0000, None),
        ] {
            assert_eq!(word_of(b), want, "{b:#x}");
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// PRM table 6-4: B2W and W2B, `None` without an equivalent.
    #[test]
    fn pointer_conversion() {
        // L1; long-word space and system MMRs have no alias; DMC0: byte 0x80000000 + 4k is
        // normal word 0x10000000 + k (DS-2156x table 6), its upper half has no word alias
        let got = [
            b2w(0x0030_0008),
            w2b(0x000C_0002),
            w2b(0x0004_8000),
            b2w(0x3108_9000),
            b2w(0x8000_0010),
            w2b(0x1000_0004),
            b2w(0xA000_0000),
        ];
        let want = [
            Some(0x000C_0002),
            Some(0x0030_0008),
            None,
            None,
            Some(0x1000_0004),
            Some(0x8000_0010),
            None,
        ];
        assert_eq!(got, want);
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Little-endian lanes, sign extension (PRM 14-16..14-19), unaligned accesses across
    /// words (table 6-13).
    #[test]
    fn lanes() {
        let w = [0x8182_7F03, 0x1122_3344];
        let lane = |addr, size| Lane { addr, size };
        for (l, se, want) in [
            (lane(0x0030_0000, Size::Byte), false, 0x03),
            (lane(0x0030_0003, Size::Byte), true, 0xFFFF_FF81),
            (lane(0x0030_0002, Size::Short), true, 0xFFFF_8182),
            (lane(0x0030_0003, Size::Short), false, 0x4481),
            (lane(0x0030_0002, Size::Word), false, 0x3344_8182),
            (lane(0x0030_0000, Size::Long), false, 0x1122_3344_8182_7F03),
        ] {
            assert_eq!(l.extract(&w[..l.words().count()], se), want, "{l:?}");
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Stores replace only the accessed bytes, across words.
    #[test]
    fn inserts() {
        let mut w = [0x8182_7F03, 0x1122_3344];
        Lane {
            addr: 0x0030_0003,
            size: Size::Short,
        }
        .insert(&mut w, 0xABCD);
        assert_eq!(w, [0xCD82_7F03, 0x1122_33AB]);
        let long = Lane {
            addr: 0x0030_0004,
            size: Size::Long,
        };
        assert_eq!((long.aligned(false), long.words().count()), (false, 2));
    }
}
