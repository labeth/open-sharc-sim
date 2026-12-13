// ENGMODEL-OWNER-UNIT: FU-SHARC
//! External DDR2 behind the external port, x16 (ADSP-21469 DS; HWR 4-45..4-48): the storage
//! array as an [`ExtMem`]. Timing (port arbitration, page and refresh state) is not here: the
//! board answers `SharcBus::ext_wait` from the external port model (adsp2146x).
//!
//! Storage is in 16-bit units at absolute unit addresses. A data word of width W at address A
//! occupies units k*A .. k*A+k-1 (k = 1, 2, 3, 4 for 16/32/48/64 bits), least significant unit
//! first; an ISA instruction fetched at L is units 3L..3L+2 with Instr[15:0] first; a VISA fetch
//! at S reads units S, S+1, S+2 with the most significant parcel at S. Pages are allocated on
//! first write, so only written memory costs space.

use crate::mem::{ExtMem, Width};
use std::collections::BTreeMap;

const PAGE_BITS: u32 = 12;

/// x16 DDR2 storage.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
// TRLC-LINKS: REQ-SIM-002, REQ-SIM-009
pub struct Ddr2X16 {
    pages: BTreeMap<u32, Box<[u16]>>,
    /// Pages holding predecoded code, and the code generation (`ExtMem::code_gen`).
    #[cfg_attr(feature = "snapshot", serde(skip))]
    code: std::collections::BTreeSet<u32>,
    #[cfg_attr(feature = "snapshot", serde(skip, default = "crate::mem::next_gen"))]
    gen: u64,
    /// Reads of units never written (they read 0).
    pub unwritten_reads: u64,
    /// Data accesses other than 32-bit.
    pub odd_widths: u64,
}

impl Default for Ddr2X16 {
    // TRLC-LINKS: REQ-SIM-018
    fn default() -> Self {
        Ddr2X16 {
            pages: BTreeMap::new(),
            code: Default::default(),
            gen: crate::mem::next_gen(),
            unwritten_reads: 0,
            odd_widths: 0,
        }
    }
}

impl Ddr2X16 {
    // TRLC-LINKS: REQ-SIM-018
    fn unit(&mut self, u: u32) -> u16 {
        match self.pages.get(&(u >> PAGE_BITS)) {
            Some(p) => p[(u & ((1 << PAGE_BITS) - 1)) as usize],
            None => {
                self.unwritten_reads += 1;
                0
            }
        }
    }
    // TRLC-LINKS: REQ-SIM-018
    fn set_unit(&mut self, u: u32, v: u16) {
        if !self.code.is_empty() && self.code.contains(&(u >> PAGE_BITS)) {
            self.gen = crate::mem::next_gen();
        }
        let p = self
            .pages
            .entry(u >> PAGE_BITS)
            .or_insert_with(|| vec![0u16; 1 << PAGE_BITS].into_boxed_slice());
        p[(u & ((1 << PAGE_BITS) - 1)) as usize] = v;
    }
    // TRLC-LINKS: REQ-SIM-018
    /// Units occupied by a data word of width `w` at `addr`.
    fn span(addr: u32, w: Width) -> (u32, u32) {
        match w {
            Width::W16 => (addr, 1),
            Width::W32 => (addr.wrapping_mul(2), 2),
            Width::W48 => (addr.wrapping_mul(3), 3),
            Width::W64 => (addr.wrapping_mul(4), 4),
        }
    }
    // TRLC-LINKS: REQ-SIM-018
    /// Units in allocated pages.
    pub fn written_units(&self) -> usize {
        self.pages.len() << PAGE_BITS
    }
}

impl ExtMem for Ddr2X16 {
    // TRLC-LINKS: REQ-SIM-018
    fn read(&mut self, addr: u32, w: Width) -> Option<u64> {
        if !matches!(w, Width::W32) {
            self.odd_widths += 1;
        }
        let (u, n) = Self::span(addr, w);
        Some((0..n).fold(0u64, |a, i| a | (self.unit(u + i) as u64) << (16 * i)))
    }
    // TRLC-LINKS: REQ-SIM-018
    fn write(&mut self, addr: u32, w: Width, v: u64) -> bool {
        if !matches!(w, Width::W32) {
            self.odd_widths += 1;
        }
        let (u, n) = Self::span(addr, w);
        for i in 0..n {
            self.set_unit(u + i, (v >> (16 * i)) as u16);
        }
        true
    }
    // TRLC-LINKS: REQ-SIM-018
    fn fetch(&mut self, addr: u32, visa: bool) -> Option<u64> {
        Some(if visa {
            (self.unit(addr) as u64) << 32
                | (self.unit(addr + 1) as u64) << 16
                | self.unit(addr + 2) as u64
        } else {
            let u = addr.wrapping_mul(3);
            self.unit(u) as u64 | (self.unit(u + 1) as u64) << 16 | (self.unit(u + 2) as u64) << 32
        })
    }
    // TRLC-LINKS: REQ-SIM-018
    fn code_gen(&self) -> Option<u64> {
        Some(self.gen)
    }
    // TRLC-LINKS: REQ-SIM-018
    fn mark_code(&mut self, addr: u32, visa: bool, size: u32) {
        let (u, n) = if visa {
            (addr, size.max(1))
        } else {
            (addr.wrapping_mul(3), 3)
        };
        let mut new = false;
        for p in u >> PAGE_BITS..=(u + n - 1) >> PAGE_BITS {
            new |= self.code.insert(p);
        }
        if new {
            self.gen = crate::mem::next_gen();
        }
    }
    // TRLC-LINKS: REQ-SIM-018
    fn box_clone(&self) -> Box<dyn ExtMem> {
        Box::new(self.clone())
    }
    // TRLC-LINKS: REQ-SIM-018
    #[cfg(feature = "snapshot")]
    fn snapshot_any(&self) -> Option<&dyn std::any::Any> {
        Some(self)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-018
    /// Data word A is units 2A (low) and 2A+1; a VISA fetch at S = 2A reads the high-order
    /// parcel from unit 2A; an ISA fetch at L reads units 3L.. with Instr[15:0] first.
    #[test]
    fn ddr2_x16_mapping() {
        let mut m = Ddr2X16::default();
        m.write(0x30_0000, Width::W32, 0x1111_2222);
        m.write(0x30_0001, Width::W32, 0x3333_4444);
        let got = (
            m.read(0x30_0000, Width::W32),
            m.fetch(0x60_0000, true),
            m.fetch(0x20_0000, false),
        );
        let want = (
            Some(0x1111_2222),
            Some(0x2222_1111_4444),
            Some(0x4444_1111_2222),
        );
        assert_eq!(got, want);
        assert_eq!(m.unwritten_reads, 0);
        assert_eq!(m.read(0x40_0000, Width::W32), Some(0));
        assert_eq!(m.unwritten_reads, 2);
    }
}
