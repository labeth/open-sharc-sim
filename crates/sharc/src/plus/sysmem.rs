// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Memory of an ADSP-2156x outside the SHARC+ core: L2 RAM and the DDR3 SDRAM behind the DMC
//! (L3), with every address view the core has of them (DS-2156x rev D table 3 p. 9 for L2,
//! table 6 p. 9 for the DMC):
//!
//! | view | L2 RAM (8 Mbit) | DMC0 |
//! |---|---|---|
//! | byte (data) | 0x20000000-0x200FFFFF | 0x80000000-0xBFFFFFFF |
//! | normal word (data) | 0x08000000-0x0803FFFF | 0x10000000-0x17FFFFFF = bytes 0x80000000-0x9FFFFFFF |
//! | ISA (48-bit fetch) | 0x005C0000-0x005EAAAA | 0x00400000-0x004FFFFF = bytes 0x80000000-0x805FFFFF |
//! | VISA (16-bit fetch) | 0x00B80000-0x00BFFFFF | 0x00800000-0x00AFFFFF = bytes 0x80A00000-0x80FFFFFF |
//!
//! Storage is in 16-bit units at byte offsets from the start of each memory. A normal word is
//! two units, least significant first (bytes little endian, PRM 36-5); ISA instruction k of a
//! view is the six bytes from 6k, Instr[15:0] first (as the L1 48-bit view and sharc-romldr's
//! `4 x base + 6 x (a - base)`); a VISA fetch at short S reads units S, S+1, S+2 with the most
//! significant parcel at S (as in L1 short-word space). The DMC part is sparse (pages on first
//! write) and its size is a parameter ([`SysMem::with_dmc_bytes`], default 512 MByte: one 4 Gbit
//! x16 device); accesses past it fail (HWR 9-8: "an access to an unimplemented region of the
//! external memory space" gets an error response). Not modelled: the boot ROM views, the
//! mapped I/O windows (SPI2/OSPI0, DS table 5), the DMC bytes without a normal-word alias
//! (0xA0000000-0xBFFFFFFF; reported by the byte-space path).

use crate::mem::{ExtMem, Width};
use std::collections::BTreeMap;

/// The memories outside the core.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Target {
    L2,
    Dmc,
}

/// A location: memory and byte offset in it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Place {
    pub target: Target,
    pub off: u32,
}

impl Place {
    // TRLC-LINKS: REQ-SIM-102, REQ-SIM-104
    /// The system byte address of the location (the address the caches normalise to, PRM
    /// table 8-3).
    pub fn byte_addr(self) -> u32 {
        match self.target {
            Target::L2 => L2_BYTE + self.off,
            Target::Dmc => DMC_BYTE + self.off,
        }
    }
}

/// L2 RAM size in bytes (8 Mbit).
pub const L2_BYTES: u32 = 0x10_0000;
const L2_BYTE: u32 = 0x2000_0000;
const L2_NW: u32 = 0x0800_0000;
const L2_ISA: (u32, u32) = (0x5C_0000, 0x5E_AAAA);
const L2_VISA: (u32, u32) = (0xB8_0000, 0xBF_FFFF);
/// First byte of DMC0 and its size limit (1 GByte, DS-2156x figure 4).
const DMC_BYTE: u32 = 0x8000_0000;
const DMC_MAX: u32 = 0x4000_0000;
const DMC_NW: (u32, u32) = (0x1000_0000, 0x17FF_FFFF);
const DMC_ISA: (u32, u32) = (0x40_0000, 0x4F_FFFF);
const DMC_VISA: (u32, u32) = (0x80_0000, 0xAF_FFFF);
/// Byte offset in DMC0 of the first VISA parcel (byte 0x80A00000).
const DMC_VISA_OFF: u32 = 0xA0_0000;

// TRLC-LINKS: REQ-SIM-102, REQ-SIM-104
fn within(a: u32, (lo, hi): (u32, u32)) -> Option<u32> {
    (lo..=hi).contains(&a).then(|| a - lo)
}

// TRLC-LINKS: REQ-SIM-104
/// The location of normal-word data address `a` (DS-2156x tables 3, 6).
pub fn nw_place(a: u32) -> Option<Place> {
    if let Some(k) = within(a, (L2_NW, L2_NW + L2_BYTES / 4 - 1)) {
        return Some(Place {
            target: Target::L2,
            off: 4 * k,
        });
    }
    within(a, DMC_NW).map(|k| Place {
        target: Target::Dmc,
        off: 4 * k,
    })
}

// TRLC-LINKS: REQ-SIM-102
/// The location of ISA instruction address `a` (DS-2156x tables 3, 6): six bytes each.
pub fn isa_place(a: u32) -> Option<Place> {
    if let Some(k) = within(a, L2_ISA) {
        return Some(Place {
            target: Target::L2,
            off: 6 * k,
        });
    }
    within(a, DMC_ISA).map(|k| Place {
        target: Target::Dmc,
        off: 6 * k,
    })
}

// TRLC-LINKS: REQ-SIM-102
/// The location of VISA parcel address `a` (DS-2156x tables 3, 6): two bytes each.
pub fn visa_place(a: u32) -> Option<Place> {
    if let Some(k) = within(a, L2_VISA) {
        return Some(Place {
            target: Target::L2,
            off: 2 * k,
        });
    }
    within(a, DMC_VISA).map(|k| Place {
        target: Target::Dmc,
        off: DMC_VISA_OFF + 2 * k,
    })
}

// TRLC-LINKS: REQ-SIM-102
/// An instruction address outside L1: whether it is a VISA address, and its location.
pub fn fetch_place(pc: u32) -> Option<(bool, Place)> {
    match isa_place(pc) {
        Some(p) => Some((false, p)),
        None => visa_place(pc).map(|p| (true, p)),
    }
}

// TRLC-LINKS: REQ-SIM-102
/// Whether instruction address `pc` (outside L1) is in a VISA view.
pub fn is_visa(pc: u32) -> bool {
    visa_place(pc).is_some()
}

// TRLC-LINKS: REQ-SIM-100, REQ-SIM-104
/// The location of system byte address `b` (L2 RAM or DMC0).
pub fn byte_place(b: u32) -> Option<Place> {
    if let Some(off) = within(b, (L2_BYTE, L2_BYTE + L2_BYTES - 1)) {
        return Some(Place {
            target: Target::L2,
            off,
        });
    }
    within(b, (DMC_BYTE, DMC_BYTE + DMC_MAX - 1)).map(|off| Place {
        target: Target::Dmc,
        off,
    })
}

// TRLC-LINKS: REQ-SIM-102
/// The normal-word alias of system byte address `b` (L2 RAM or the first half of DMC0).
pub fn nw_of_byte(b: u32) -> Option<u32> {
    match within(b, (L2_BYTE, L2_BYTE + L2_BYTES - 1)) {
        Some(off) => Some(L2_NW + off / 4),
        None => dmc_nw_of_byte(b),
    }
}

// TRLC-LINKS: REQ-SIM-104
/// The normal-word alias of DMC byte address `b` (DS-2156x table 6), `None` outside the
/// aliased half.
pub fn dmc_nw_of_byte(b: u32) -> Option<u32> {
    let k = b.checked_sub(DMC_BYTE)?;
    (k < (DMC_NW.1 - DMC_NW.0 + 1) * 4).then(|| DMC_NW.0 + k / 4)
}

// TRLC-LINKS: REQ-SIM-104
/// The DMC byte address of normal word `a` (inverse of [`dmc_nw_of_byte`]).
pub fn dmc_byte_of_nw(a: u32) -> Option<u32> {
    within(a, DMC_NW).map(|k| DMC_BYTE + 4 * k)
}

/// Units per DMC page.
const PAGE_BITS: u32 = 12;

/// L2 RAM and DMC0 storage.
#[derive(Clone)]
pub struct SysMem {
    l2: Vec<u16>,
    dmc: BTreeMap<u32, Box<[u16]>>,
    dmc_bytes: u32,
}

impl std::fmt::Debug for SysMem {
    // TRLC-LINKS: REQ-SIM-104
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SysMem")
            .field("dmc_bytes", &self.dmc_bytes)
            .field("dmc_pages", &self.dmc.len())
            .finish_non_exhaustive()
    }
}

impl Default for SysMem {
    // TRLC-LINKS: REQ-SIM-104
    fn default() -> Self {
        SysMem::with_dmc_bytes(0x2000_0000)
    }
}

impl SysMem {
    // TRLC-LINKS: REQ-SIM-104
    /// Storage with `dmc_bytes` of DDR3 behind DMC0 (at most 1 GByte).
    pub fn with_dmc_bytes(dmc_bytes: u32) -> SysMem {
        SysMem {
            l2: vec![0; (L2_BYTES / 2) as usize],
            dmc: BTreeMap::new(),
            dmc_bytes: dmc_bytes.min(DMC_MAX),
        }
    }

    // TRLC-LINKS: REQ-SIM-104
    /// Whether `p` lies in the memory (the DMC size limits DMC0).
    pub fn holds(&self, p: Place) -> bool {
        match p.target {
            Target::L2 => p.off < L2_BYTES,
            Target::Dmc => p.off < self.dmc_bytes,
        }
    }

    // TRLC-LINKS: REQ-SIM-102, REQ-SIM-104
    /// The 16-bit unit at even byte offset `p.off` (unwritten DMC reads 0).
    pub fn unit(&self, p: Place) -> Option<u16> {
        if !self.holds(p) {
            return None;
        }
        let u = p.off / 2;
        Some(match p.target {
            Target::L2 => self.l2[u as usize],
            Target::Dmc => self
                .dmc
                .get(&(u >> PAGE_BITS))
                .map_or(0, |pg| pg[(u & ((1 << PAGE_BITS) - 1)) as usize]),
        })
    }

    // TRLC-LINKS: REQ-SIM-104
    /// Write the 16-bit unit at even byte offset `p.off`.
    pub fn set_unit(&mut self, p: Place, v: u16) -> bool {
        if !self.holds(p) {
            return false;
        }
        let u = p.off / 2;
        match p.target {
            Target::L2 => self.l2[u as usize] = v,
            Target::Dmc => {
                let pg = self
                    .dmc
                    .entry(u >> PAGE_BITS)
                    .or_insert_with(|| vec![0u16; 1 << PAGE_BITS].into_boxed_slice());
                pg[(u & ((1 << PAGE_BITS) - 1)) as usize] = v;
            }
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-102, REQ-SIM-104
    /// `n` units from `p`, least significant first.
    fn units(&self, p: Place, n: u32) -> Option<u64> {
        (0..n).try_fold(0u64, |acc, i| {
            let q = Place {
                off: p.off + 2 * i,
                ..p
            };
            Some(acc | (self.unit(q)? as u64) << (16 * i))
        })
    }

    // TRLC-LINKS: REQ-SIM-104
    /// Write `n` units from `p`, least significant first.
    fn set_units(&mut self, p: Place, n: u32, v: u64) -> bool {
        (0..n).all(|i| {
            let q = Place {
                off: p.off + 2 * i,
                ..p
            };
            self.set_unit(q, ((v >> (16 * i)) & 0xFFFF) as u16)
        })
    }

    // TRLC-LINKS: REQ-SIM-102
    /// The instruction word at instruction address `pc`: the 48-bit ISA word, or the three
    /// VISA parcels MSB-aligned.
    pub fn instruction(&self, pc: u32) -> Option<u64> {
        let (visa, p) = fetch_place(pc)?;
        if !visa {
            return self.units(p, 3);
        }
        let at = |i: u32| {
            self.unit(Place {
                off: p.off + 2 * i,
                ..p
            })
        };
        Some((at(0)? as u64) << 32 | (at(1).unwrap_or(0) as u64) << 16 | at(2).unwrap_or(0) as u64)
    }

    // TRLC-LINKS: REQ-SIM-102, REQ-SIM-104
    /// Where a word of width `w` at `addr` lies and how many units it takes: data in the
    /// normal-word views (32 and 64 bits), code in the ISA (48 bits) and VISA (16 bits) views
    /// (what the ELF loader writes).
    fn span(addr: u32, w: Width) -> Option<(Place, u32)> {
        match w {
            Width::W32 => nw_place(addr).map(|p| (p, 2)),
            Width::W64 => nw_place(addr & !1).map(|p| (p, 4)),
            Width::W48 => isa_place(addr).map(|p| (p, 3)),
            Width::W16 => visa_place(addr).map(|p| (p, 1)),
        }
    }
}

impl ExtMem for SysMem {
    // TRLC-LINKS: REQ-SIM-104
    fn read(&mut self, addr: u32, w: Width) -> Option<u64> {
        let (p, n) = Self::span(addr, w)?;
        self.units(p, n)
    }
    // TRLC-LINKS: REQ-SIM-104
    fn write(&mut self, addr: u32, w: Width, v: u64) -> bool {
        match Self::span(addr, w) {
            Some((p, n)) => self.set_units(p, n, v),
            None => false,
        }
    }
    // TRLC-LINKS: REQ-SIM-102
    fn fetch(&mut self, addr: u32, _visa: bool) -> Option<u64> {
        self.instruction(addr)
    }
    // TRLC-LINKS: REQ-SIM-104
    fn box_clone(&self) -> Box<dyn ExtMem> {
        Box::new(self.clone())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-104
    /// DS-2156x table 3: L2 RAM at normal words 0x08000000-0x0803FFFF; 64-bit words are pairs.
    #[test]
    fn l2_window() {
        let mut m = SysMem::default();
        assert!(m.write(0x0803_FFFF, Width::W32, 7) && !m.write(0x0804_0000, Width::W32, 7));
        assert_eq!(m.read(0x0803_FFFF, Width::W32), Some(7));
        assert!(m.write(0x0800_0010, Width::W64, 0x1_0000_0002));
        assert_eq!(m.read(0x0800_0011, Width::W32), Some(1));
    }

    // TRLC-LINKS: REQ-SIM-102, REQ-SIM-104
    /// DS-2156x tables 3 and 6: the views of one location agree. ISA 0x5C0001 is L2 bytes 6-11,
    /// normal words 0x08000001 (bytes 4-7) and 0x08000002 (bytes 8-11); ISA 0x400000 is DMC
    /// byte 0 = normal word 0x10000000; VISA 0x800000 is DMC byte 0xA00000.
    #[test]
    fn views_agree() {
        let mut m = SysMem::default();
        m.write(0x0800_0001, Width::W32, 0x2222_1111);
        m.write(0x0800_0002, Width::W32, 0x4444_3333);
        assert_eq!(m.fetch(0x5C_0001, false), Some(0x4444_3333_2222));
        m.write(0x1000_0000, Width::W32, 0xBBBB_AAAA);
        assert_eq!(m.fetch(0x40_0000, false), Some(0xBBBB_AAAA));
        assert!(m.write(0x80_0000, Width::W16, 0x1234));
        let off = Place {
            target: Target::Dmc,
            off: DMC_VISA_OFF,
        };
        assert_eq!(m.unit(off), Some(0x1234));
        assert_eq!(dmc_nw_of_byte(0x8000_0010), Some(0x1000_0004));
    }

    // TRLC-LINKS: REQ-SIM-104
    /// The DMC size limits the DMC views (HWR 9-8 error response past the device).
    #[test]
    fn dmc_size_limit() {
        let mut m = SysMem::with_dmc_bytes(0x100_0000);
        assert!(m.write(0x1000_0000 + 0x3F_FFFF, Width::W32, 1));
        assert!(!m.write(0x1000_0000 + 0x40_0000, Width::W32, 1));
        assert_eq!(m.read(0x1000_0000 + 0x40_0000, Width::W32), None);
    }
}
