// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Internal memory of the ADSP-21469 and the core-side services peripherals use (DMA into
//! internal RAM, interrupt requests, time).
//!
//! Internal memory (PGR 7-12..7-20, DS table 3): four blocks, each 64K rows of four 16-bit
//! columns (0x40000 short words). One physical location has four addresses:
//! - long word (64 bit)   LW 0x40000 + 0x10000*b + n:  shorts 4n..4n+3
//! - normal word (32 bit) NW 0x80000 + 0x20000*b + n:  shorts 2n..2n+1
//! - 48/40-bit word       NW 0x80000 + 0x20000*b + n:  shorts 3n..3n+2 (column rotation, 7-13);
//!   on the ADSP-2156x blocks 0 and 1 start their 48-bit view at the RAM instead (`locate48`)
//! - short word (16 bit)  SW 0x100000 + 0x40000*b + n: short n
//!
//! The lowest short holds the least significant bits (verified on the boot packing, HWR 24-17).
//! On the ADSP-21469, blocks 0 and 1 hold ROM in shorts 0x00000-0x1FFFF (reserved, not modelled:
//! unpublished content) and RAM in 0x24000-0x3BFFF; blocks 2 and 3 hold RAM in 0x0000-0xFFFF.

use sharc_chip::{Chip, Pm48Base};
use sim_core::{clock::Clock, Ps};

/// Shorts per block (64K rows x 4 columns).
pub const BLOCK_SHORTS: usize = 0x40000;

/// Address space of a 32-bit data address (PGR fig. 7-1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Space {
    /// I/O processor registers 0x0-0x3FFFF (peripherals below 0x30000, core registers above).
    Iop,
    Lw,
    Nw,
    Sw,
    /// External memory (0x200000 and up).
    Ext,
}

// TRLC-LINKS: REQ-SIM-002
pub fn space(addr: u32) -> Space {
    match addr {
        0..=0x3_FFFF => Space::Iop,
        0x4_0000..=0x7_FFFF => Space::Lw,
        0x8_0000..=0xF_FFFF => Space::Nw,
        0x10_0000..=0x1F_FFFF => Space::Sw,
        _ => Space::Ext,
    }
}

/// Region kind of a physical short location.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Region {
    Ram,
    Rom,
    Reserved,
    /// External memory of the ADSP-214xx addressed by a long word access, which it does not
    /// support (HWR 4-170, "External Memory Access Restrictions", item 1).
    ExternalLongWord,
}

// TRLC-LINKS: REQ-SIM-002
/// ADSP-2156x layout (DS-2156x table 2 p. 8): blocks 0 and 1 hold 1.5 Mbit of RAM at normal
/// words 0x90000-0x9BFFF and 0xB0000-0xBBFFF (shorts 0x20000-0x37FFF), blocks 2 and 3 1 Mbit
/// from the start; no ROM.
pub fn region_plus(block: usize, short: usize) -> Region {
    let (lo, hi) = ram_shorts(block, true);
    if (lo..=hi).contains(&short) {
        Region::Ram
    } else {
        Region::Reserved
    }
}

// TRLC-LINKS: REQ-SIM-002
/// DS table 3 layout for the ADSP-21469.
pub fn region(block: usize, short: usize) -> Region {
    let (lo, hi) = ram_shorts(block, false);
    if (lo..=hi).contains(&short) {
        Region::Ram
    } else if block < 2 && short <= 0x1_FFFF {
        Region::Rom
    } else {
        Region::Reserved
    }
}

/// An access to memory that does not exist as RAM.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Fault {
    pub addr: u32,
    pub region: Region,
}

/// Access widths.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Width {
    W16,
    W32,
    /// Three columns (48-bit instruction or 40-bit data in bits 47-8).
    W48,
    W64,
}

/// The four internal blocks.
#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct InternalMem {
    blocks: Vec<Vec<u16>>,
    /// Pages (of `CODE_PAGE` shorts) holding predecoded code, one bit each.
    code: Vec<u64>,
    /// Code generation: changes on every write to a code page and on every `mark_code`. Values
    /// are unique across all memories (a global counter), so a copy restored from a snapshot never
    /// matches a generation recorded after it diverged.
    // process-unique (next_gen): never saved, a restored copy gets a fresh one (its blocks
    // are rebuilt), so a value from another process cannot match one recorded here
    #[cfg_attr(feature = "snapshot", serde(skip, default = "next_gen"))]
    gen: u64,
    /// The processor whose internal memory map applies (`Sharc::set_chip`; not saved).
    #[cfg_attr(feature = "snapshot", serde(skip))]
    pub chip: Chip,
}

/// Shorts per code-tracking page.
pub const CODE_PAGE: usize = 256;
const PAGES: usize = 4 * BLOCK_SHORTS / CODE_PAGE;

static GEN: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
// TRLC-LINKS: REQ-SIM-002
/// A new code generation, unique in the process.
pub fn next_gen() -> u64 {
    GEN.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

impl Default for InternalMem {
    // TRLC-LINKS: REQ-SIM-002
    fn default() -> Self {
        InternalMem {
            blocks: vec![vec![0u16; BLOCK_SHORTS]; 4],
            code: vec![0; PAGES / 64],
            gen: next_gen(),
            chip: Chip::Adsp21469,
        }
    }
}

impl std::fmt::Debug for InternalMem {
    // TRLC-LINKS: REQ-SIM-002
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("InternalMem { 4 x 256K shorts }")
    }
}

/// A location in internal memory: block, first short, number of shorts.
pub type Loc = (usize, usize, usize);

// TRLC-LINKS: REQ-SIM-002
/// (block, first short) of the 48/40-bit word at normal-word address `addr`: the one mapping
/// of the 48-bit view, used by every 48-bit access (loads, stores, fetches, code tracking).
/// - ADSP-21469 (`plus` false; PGR 7-13, DS-21469 table 3): the view starts at the block start
///   (ROM), so `0x80000 + 0x20000*b + n` is shorts `3n..3n+2`.
/// - ADSP-2156x (`plus`; DS-2156x table 2 p. 8, PRM 7-11..7-12): blocks 0 and 1 have no ROM and
///   their 48-bit view starts at the RAM, ISA 0x90000/0xB0000 = NW 0x90000/0xB0000 = short
///   0x20000, so `0x90000 + 0x20000*b + k` is shorts `0x20000 + 3k..`; below that there is
///   nothing. Blocks 2 and 3 start at short 0 as on the 21469.
///
/// None outside normal-word space or past the end of the block.
#[inline]
pub fn locate48_for(addr: u32, chip: Chip) -> Option<(usize, usize)> {
    let o = addr.wrapping_sub(0x8_0000);
    if o >= 0x8_0000 {
        return None;
    }
    let (b, n) = ((o >> 17) as usize, (o & 0x1_FFFF) as usize);
    let s = match chip.spec().mem.pm48_base {
        Pm48Base::RamOffset {
            isa_base,
            ram_short,
        } if b < 2 => n.checked_sub(isa_base)? * 3 + ram_short,
        _ => 3 * n,
    };
    (s + 3 <= BLOCK_SHORTS).then_some((b, s))
}

// TRLC-LINKS: REQ-SIM-002
/// [`locate48_for`] for the ADSP-2156x (`plus`) or ADSP-21469 layout.
#[inline]
pub fn locate48(addr: u32, plus: bool) -> Option<(usize, usize)> {
    locate48_for(
        addr,
        if plus {
            Chip::Adsp21569
        } else {
            Chip::Adsp21469
        },
    )
}

// TRLC-LINKS: REQ-SIM-002
/// Inclusive physical SRAM bounds `(first, last)` of block `b` from `chip`'s description.
#[inline]
pub const fn ram_shorts_for(b: usize, chip: Chip) -> (usize, usize) {
    chip.spec().mem.ram_shorts(b)
}

// TRLC-LINKS: REQ-SIM-002
/// The RAM shorts (first, last) of block `b` in the ADSP-2156x (`plus`) or ADSP-21469 layout.
#[inline]
pub const fn ram_shorts(b: usize, plus: bool) -> (usize, usize) {
    ram_shorts_for(
        b,
        if plus {
            Chip::Adsp21569
        } else {
            Chip::Adsp21469
        },
    )
}

// TRLC-LINKS: REQ-SIM-002
/// Resolve an internal address of the given width to (block, first short, number of shorts)
/// using `chip`'s 48-bit view (`locate48_for`).
pub fn locate_for(addr: u32, w: Width, chip: Chip) -> Option<Loc> {
    match (space(addr), w) {
        (Space::Lw, Width::W64) => {
            let o = addr - 0x4_0000;
            Some(((o >> 16) as usize, 4 * (o & 0xFFFF) as usize, 4))
        }
        (Space::Nw, Width::W32) => {
            let o = addr - 0x8_0000;
            Some(((o >> 17) as usize, 2 * (o & 0x1_FFFF) as usize, 2))
        }
        (Space::Nw, Width::W64) => {
            // forced long word on a normal-word address: the aligned pair (open question #lw-odd)
            let o = (addr & !1) - 0x8_0000;
            Some(((o >> 17) as usize, 2 * (o & 0x1_FFFF) as usize, 4))
        }
        (Space::Nw, Width::W48) => locate48_for(addr, chip).map(|(b, s)| (b, s, 3)),
        (Space::Sw, Width::W16) => {
            let o = addr - 0x10_0000;
            Some(((o >> 18) as usize, (o & 0x3_FFFF) as usize, 1))
        }
        _ => None,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Resolve an internal address of the given width to (block, first short, number of shorts);
/// `plus` selects the ADSP-2156x 48-bit view (`locate48`).
pub fn locate(addr: u32, w: Width, plus: bool) -> Option<Loc> {
    locate_for(
        addr,
        w,
        if plus {
            Chip::Adsp21569
        } else {
            Chip::Adsp21469
        },
    )
}

// TRLC-LINKS: REQ-SIM-009
/// The 16-bit units one access of width `w` takes up.
pub(crate) const fn shorts(w: Width) -> usize {
    match w {
        Width::W16 => 1,
        Width::W32 => 2,
        Width::W48 => 3,
        Width::W64 => 4,
    }
}

/// The memory a stretch of code takes up, in 16-bit units of an internal block or of the
/// external memory.
#[derive(Clone, Copy, Debug)]
pub(crate) struct CodeSpan {
    /// Block and unit of the first instruction, and after the last one (jumps may lead from one
    /// block to another in between).
    first: (usize, usize),
    end: (usize, usize),
}

impl CodeSpan {
    /// Stands for the external memory where internal memory has its block number.
    const EXTERNAL: usize = usize::MAX;

    // TRLC-LINKS: REQ-SIM-002
    /// The units of the access of width `w` at `addr`: block, first unit, count.
    fn units(addr: u32, w: Width, chip: Chip) -> Option<Loc> {
        if space(addr) != Space::Ext {
            return locate_for(addr, w, chip);
        }
        let k = shorts(w);
        // the external memory counts its units in 32 bits
        let first = (k * addr as usize) & 0xFFFF_FFFF;
        Some((Self::EXTERNAL, first, k))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The instructions from `range.0` to `range.1` (an instruction has at most three units).
    pub(crate) fn new(range: (u32, u32), visa: bool, chip: Chip) -> Option<CodeSpan> {
        let w = if visa { Width::W16 } else { Width::W48 };
        let (block, first, _) = Self::units(range.0, w, chip)?;
        let last = Self::units(range.1, w, chip)?;
        Some(CodeSpan {
            first: (block, first),
            end: (last.0, last.1 + 3),
        })
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Whether a store at `addr` can write to the code; the implicit one of PEy in SIMD ends at
    /// most four units after it.
    pub(crate) fn reached(&self, addr: u32, w: Width, chip: Chip) -> bool {
        Self::units(addr, w, chip)
            .is_some_and(|(b, s, n)| (b, s + n + 4) > self.first && (b, s) < self.end)
    }
}

impl InternalMem {
    // TRLC-LINKS: REQ-SIM-002
    /// Feed every word of the four blocks to `h`.
    pub fn hash_contents(&self, h: &mut impl std::hash::Hasher) {
        std::hash::Hash::hash(&self.blocks, h);
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The region of a short location in this memory's chip map.
    #[inline]
    fn region_at(&self, b: usize, s: usize) -> Region {
        let map = &self.chip.spec().mem;
        if map.is_ram(b, s) {
            Region::Ram
        } else if map.is_rom(b, s) {
            Region::Rom
        } else {
            Region::Reserved
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Read `n` shorts starting at (block `b`, short `s`); fails outside RAM.
    fn get(&self, addr: u32, (b, s, n): Loc) -> Result<u64, Fault> {
        let mut v = 0u64;
        for k in (0..n).rev() {
            let r = self.region_at(b, s + k);
            if r != Region::Ram {
                return Err(Fault { addr, region: r });
            }
            v = v << 16 | self.blocks[b][s + k] as u64;
        }
        Ok(v)
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Write `n` shorts starting at (block `b`, short `s`); fails outside RAM.
    fn put(&mut self, addr: u32, (b, s, n): Loc, mut v: u64) -> Result<(), Fault> {
        for k in 0..n {
            let r = self.region_at(b, s + k);
            if r != Region::Ram {
                return Err(Fault { addr, region: r });
            }
        }
        for k in 0..n {
            self.blocks[b][s + k] = v as u16;
            v >>= 16;
        }
        self.touch(b, s, n);
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-002
    #[inline]
    fn is_code(&self, b: usize, s: usize) -> bool {
        let p = b * (BLOCK_SHORTS / CODE_PAGE) + s / CODE_PAGE;
        self.code[p / 64] >> (p % 64) & 1 != 0
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Whether normal-word address `addr` lies on a tracked code page in internal memory.
    #[inline]
    pub fn nw32_is_code(&self, addr: u32) -> bool {
        let o = addr.wrapping_sub(0x8_0000);
        if o >= 0x8_0000 {
            return false;
        }
        let b = (o >> 17) as usize;
        let s = 2 * (o & 0x1_FFFF) as usize;
        self.is_code(b, s)
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Note a write of `n` shorts at (b, s): a new generation if it hits a code page.
    #[inline]
    fn touch(&mut self, b: usize, s: usize, n: usize) {
        if self.is_code(b, s) || self.is_code(b, s + n - 1) {
            self.gen = next_gen();
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Raw block pointers and the code-page bitmap, for the JIT tier.
    pub(crate) fn raw(&mut self) -> ([*mut u16; 4], *const u64) {
        let p = |v: &mut Vec<u16>| v.as_mut_ptr();
        let [a, b, c, d] = &mut self.blocks[..] else {
            unreachable!("four blocks")
        };
        ([p(a), p(b), p(c), p(d)], self.code.as_ptr())
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Whether any short in `s0..s1` of block `b` is on a code page.
    pub fn any_code(&self, b: usize, s0: usize, s1: usize) -> bool {
        (s0 / CODE_PAGE..=(s1.max(s0 + 1) - 1) / CODE_PAGE)
            .any(|q| self.is_code(b, (q * CODE_PAGE).min(BLOCK_SHORTS - 1)))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The current code generation (see `mark_code`).
    #[inline]
    pub fn gen(&self) -> u64 {
        self.gen
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Track writes to the shorts `s..s+n` of block `b` (they hold predecoded code). Starts a
    /// new generation, which the caller records after reading the code.
    pub fn mark_code(&mut self, b: usize, s: usize, n: usize) {
        let per = BLOCK_SHORTS / CODE_PAGE;
        let mut new = false;
        for q in s / CODE_PAGE..=(s + n.max(1) - 1) / CODE_PAGE {
            let p = b * per + q.min(per - 1);
            new |= self.code[p / 64] >> (p % 64) & 1 == 0;
            self.code[p / 64] |= 1 << (p % 64);
        }
        // writes to a page already tracked start new generations themselves
        if new {
            self.gen = next_gen();
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Fast 32-bit normal-word access path: `Some((block, short))` when `addr` is a normal-word
    /// address backed by RAM in the layout `plus` selects.
    #[inline]
    pub fn nw32(addr: u32, plus: bool) -> Option<(usize, usize)> {
        Self::nw32_for(
            addr,
            if plus {
                Chip::Adsp21569
            } else {
                Chip::Adsp21469
            },
        )
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Normal-word fast path with chip-specific SRAM bounds from [`sharc_chip::MemMap`].
    #[inline]
    pub fn nw32_for(addr: u32, chip: Chip) -> Option<(usize, usize)> {
        let o = addr.wrapping_sub(0x8_0000);
        if o >= 0x8_0000 {
            return None;
        }
        let b = (o >> 17) as usize;
        let s = 2 * (o & 0x1_FFFF) as usize;
        let (lo, hi) = ram_shorts_for(b, chip);
        (s >= lo && s < hi).then_some((b, s))
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Normal-word fast path in this memory's chip map.
    #[inline]
    pub fn nw32_ram(&self, addr: u32) -> Option<(usize, usize)> {
        Self::nw32_for(addr, self.chip)
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Resolve only complete SRAM accesses, for code tracking and alias diagnostics.
    #[inline]
    pub fn locate_ram(&self, addr: u32, w: Width) -> Option<Loc> {
        let (b, s, n) = locate_for(addr, w, self.chip)?;
        (self.region_at(b, s) == Region::Ram && self.region_at(b, s + n - 1) == Region::Ram)
            .then_some((b, s, n))
    }
    // TRLC-LINKS: REQ-SIM-002
    #[inline]
    pub fn rd32(&self, b: usize, s: usize) -> u32 {
        let m = &self.blocks[b];
        m[s] as u32 | (m[s + 1] as u32) << 16
    }
    // TRLC-LINKS: REQ-SIM-002
    #[inline]
    pub fn wr32(&mut self, b: usize, s: usize, v: u32) {
        let m = &mut self.blocks[b];
        m[s] = v as u16;
        m[s + 1] = (v >> 16) as u16;
        self.touch(b, s, 2);
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Read an internal location: `addr` must be of the space matching `w` (W64 also accepts
    /// NW addresses for forced long word). Returns the value right-aligned.
    pub fn read(&self, addr: u32, w: Width) -> Result<u64, Fault> {
        let loc = locate_for(addr, w, self.chip).ok_or(Fault {
            addr,
            region: Region::Reserved,
        })?;
        self.get(addr, loc)
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn write(&mut self, addr: u32, w: Width, v: u64) -> Result<(), Fault> {
        let loc = locate_for(addr, w, self.chip).ok_or(Fault {
            addr,
            region: Region::Reserved,
        })?;
        self.put(addr, loc, v)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Fast 48-bit instruction read at a normal-word address (same result as `read(.., W48)`).
    #[inline]
    pub fn read48(&self, addr: u32) -> Result<u64, Fault> {
        if let Some((b, s)) = locate48_for(addr, self.chip).filter(|&(b, s)| self.ram_span(b, s)) {
            let m = &self.blocks[b];
            return Ok(m[s] as u64 | (m[s + 1] as u64) << 16 | (m[s + 2] as u64) << 32);
        }
        self.read(addr, Width::W48)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The first and last of three shorts at (block `b`, short `s`) are RAM.
    fn ram_span(&self, b: usize, s: usize) -> bool {
        self.region_at(b, s) == Region::Ram && self.region_at(b, s + 2) == Region::Ram
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Raw short access by (block, index), for loaders and debuggers. Ignores the region map.
    pub fn short(&self, block: usize, idx: usize) -> u16 {
        self.blocks[block][idx]
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn set_short(&mut self, block: usize, idx: usize, v: u16) {
        self.blocks[block][idx] = v;
        self.touch(block, idx, 1);
    }
}

/// Kind of a core access to external memory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum ExtAccess {
    Read,
    Write,
    /// Instruction fetch (ISA 48-bit or VISA parcels).
    Fetch,
}

/// External memory as seen by the core and by DMA (DDR2/AMI arrays installed by the board).
/// Addresses are processor addresses 0x200000-0x0FFFFFFF; the device applies the external
/// port's word packing (DS tables 4, 5).
pub trait ExtMem: Send {
    fn read(&mut self, addr: u32, w: Width) -> Option<u64>;
    fn write(&mut self, addr: u32, w: Width, v: u64) -> bool;
    // TRLC-LINKS: REQ-SIM-002
    /// Instruction fetch: 48-bit ISA word, or the VISA parcels at `addr` MSB-aligned.
    fn fetch(&mut self, _addr: u32, _visa: bool) -> Option<u64> {
        None
    }
    fn box_clone(&self) -> Box<dyn ExtMem>;
    // TRLC-LINKS: REQ-SIM-002
    /// Code generation for predecoded external code: changes on every write to memory marked
    /// with `mark_code` (values from `mem::next_gen`). `None` (default): writes are not
    /// tracked, so external code is not cached.
    fn code_gen(&self) -> Option<u64> {
        None
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Track writes to the instruction of `size` units (VISA parcels, or one ISA word) at
    /// `addr`.
    fn mark_code(&mut self, _addr: u32, _visa: bool, _size: u32) {}
    // TRLC-LINKS: REQ-SIM-020
    /// The device as `Any`, so a snapshot (feature `snapshot`) can save the devices it knows
    /// (DDR2 or SDRAM); others are not saved.
    #[cfg(feature = "snapshot")]
    fn snapshot_any(&self) -> Option<&dyn std::any::Any> {
        None
    }
}

/// Save the installed memory type and its contents; unknown devices are absent. `Absent` and
/// `Ddr2` are saved to the bytes of an `Option<Ddr2X16>`, the form before there was an SDRAM: an
/// older snapshot loads, and an older reader refuses an SDRAM instead of misreading it.
#[cfg(feature = "snapshot")]
pub(crate) mod ext_ser {
    use super::ExtMem;
    use crate::ddr2::{Ddr2X16, SdramX16};
    use serde::{Deserialize, Deserializer, Serialize, Serializer};
    #[derive(Serialize, Deserialize)]
    enum Device<D, S> {
        Absent,
        Ddr2(D),
        Sdram(S),
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn serialize<S: Serializer>(e: &Option<Box<dyn ExtMem>>, s: S) -> Result<S::Ok, S::Error> {
        let d = e.as_ref().and_then(|e| e.snapshot_any()).and_then(|a| {
            a.downcast_ref::<Ddr2X16>()
                .map(Device::Ddr2)
                .or_else(|| a.downcast_ref::<SdramX16>().map(Device::Sdram))
        });
        d.unwrap_or(Device::Absent).serialize(s)
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn deserialize<'de, D: Deserializer<'de>>(
        d: D,
    ) -> Result<Option<Box<dyn ExtMem>>, D::Error> {
        Ok(match Device::<Ddr2X16, SdramX16>::deserialize(d)? {
            Device::Absent => None,
            Device::Ddr2(m) => Some(Box::new(m)),
            Device::Sdram(m) => Some(Box::new(m)),
        })
    }
}

/// serde for `sharc_isa::Ureg` (feature `snapshot`): its 7-bit code.
#[cfg(feature = "snapshot")]
pub(crate) mod ureg_ser {
    use serde::{Deserialize, Deserializer, Serialize, Serializer};
    use sharc_isa::Ureg;
    // TRLC-LINKS: REQ-SIM-002
    pub fn serialize<S: Serializer>(u: &Ureg, s: S) -> Result<S::Ok, S::Error> {
        u.0.serialize(s)
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<Ureg, D::Error> {
        Ok(Ureg(u8::deserialize(d)?))
    }
}

impl Clone for Box<dyn ExtMem> {
    // TRLC-LINKS: REQ-SIM-002
    fn clone(&self) -> Self {
        self.box_clone()
    }
}

impl std::fmt::Debug for dyn ExtMem {
    // TRLC-LINKS: REQ-SIM-002
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("ExtMem")
    }
}

/// Programmable-interrupt and pin inputs collected between instructions.
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct IrqInputs {
    /// IVT indices to latch once (bit i = IVT index i).
    pub latch: u64,
    /// Level-held requests (re-latched while high, PGR 4-34).
    pub level: u64,
    /// IRQ0-2 pin levels (true = high = inactive; active low, PGR 4-121).
    pub irq_pin_high: [bool; 3],
    /// FLAG0-15 input pin levels.
    pub flag_in: u16,
    /// A boot peripheral requested the boot idle state.
    pub boot_idle: bool,
}

/// Core-side services visible to peripherals while the core runs (the board wraps this in the
/// peripheral crate's link trait).
#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct CoreSide {
    pub mem: InternalMem,
    pub irq: IrqInputs,
    /// SYSCTL as last written by the core (HWR A-5).
    pub sysctl: u32,
    /// Core clock.
    pub clock: Clock,
    /// Cycle count and the time at which `clock` became valid (for clock changes).
    pub cycles: u64,
    base_cycles: u64,
    base_ps: Ps,
    /// Unimplemented behaviour seen (deduplicated messages).
    pub unimpl: Vec<String>,
    /// External memory device, if the board installed one.
    #[cfg_attr(feature = "snapshot", serde(with = "ext_ser"))]
    pub ext: Option<Box<dyn ExtMem>>,
    /// Wait time of the external accesses of the instruction being executed
    /// (`SharcBus::ext_wait`).
    pub ext_ps: Ps,
    /// Cycle count at which the last executed step (instruction or interrupt entry) started,
    /// in every tier: a run can end past its limit only by finishing a step that started at or
    /// before it (`last_step_start`).
    #[cfg_attr(feature = "snapshot", serde(skip))]
    pub last_step_cycles: u64,
    /// Internal accesses of the instruction being executed that lost their block to DMA
    /// (`SharcBus::block_conflict`).
    pub blk_conflicts: u32,
    /// Core writes to peripheral IOP registers (they can start DMA at once).
    pub iop_writes: u64,
    /// Core reads of peripheral IOP registers, and the address of the last one.
    pub iop_reads: u64,
    pub last_iop_read: u32,
    /// Core data writes that changed internal memory, or went to peripheral registers or
    /// external memory, and core accesses to external memory (for poll detection: a write of
    /// the value already stored does not count).
    pub mem_writes: u64,
    pub ext_accesses: u64,
}

impl Default for CoreSide {
    // TRLC-LINKS: REQ-SIM-002
    fn default() -> Self {
        CoreSide::new(Clock::new(450_000_000))
    }
}

impl CoreSide {
    // TRLC-LINKS: REQ-SIM-002
    pub fn new(clock: Clock) -> Self {
        CoreSide {
            mem: InternalMem::default(),
            irq: IrqInputs {
                irq_pin_high: [true; 3],
                ..Default::default()
            },
            sysctl: 0,
            clock,
            cycles: 0,
            base_cycles: 0,
            base_ps: 0,
            unimpl: Vec::new(),
            ext: None,
            ext_ps: 0,
            last_step_cycles: 0,
            blk_conflicts: 0,
            iop_writes: 0,
            iop_reads: 0,
            last_iop_read: 0,
            mem_writes: 0,
            ext_accesses: 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-002, REQ-SIM-010
    /// Current core time.
    /// Stall cycles of the instruction from external waits and block conflicts; resets them.
    pub fn take_mem_stalls(&mut self) -> u32 {
        let ps = std::mem::take(&mut self.ext_ps);
        let mut n = 0;
        if ps > 0 {
            n = self.clock.ps_to_cycles(ps);
            if self.clock.cycles_to_ps(n) < ps {
                n += 1;
            }
        }
        n as u32 + std::mem::take(&mut self.blk_conflicts)
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Time at which the last executed step (instruction or interrupt entry) started
    /// (`last_step_cycles`; at the current clock, not earlier than the last clock change).
    pub fn last_step_start(&self) -> Ps {
        self.time_of(self.last_step_cycles)
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn now(&self) -> Ps {
        self.base_ps + self.clock.cycles_to_ps(self.cycles - self.base_cycles)
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Time at which cycle count `c` (>= the current base) starts.
    pub fn time_of(&self, c: u64) -> Ps {
        self.base_ps + self.clock.cycles_to_ps(c.saturating_sub(self.base_cycles))
    }
    // TRLC-LINKS: REQ-SIM-002, REQ-SIM-010
    /// Cycle count reached at time `t`.
    pub fn cycles_at(&self, t: Ps) -> u64 {
        if t <= self.base_ps {
            return self.base_cycles;
        }
        self.base_cycles + self.clock.ps_to_cycles(t - self.base_ps)
    }
    // TRLC-LINKS: REQ-SIM-002, REQ-SIM-010
    /// Cycles completed by time `t`: the core cycles that end at or before `t`. The fast tiers
    /// run only instructions that start before a DMA access can begin: one whose cycle merely
    /// contains `t` already overlaps it (`SharcBus::block_conflict` checks the core cycle).
    pub fn cycles_before(&self, t: Ps) -> u64 {
        let c = self.cycles_at(t);
        if c > self.base_cycles && self.time_of(c) > t {
            c - 1
        } else {
            c
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    /// CCLK changed (PMCTL): rebase the cycle/time conversion.
    pub fn clock_changed(&mut self, hz: u64) {
        self.base_ps = self.now();
        self.base_cycles = self.cycles;
        self.clock = Clock::new(hz);
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Programmable interrupt Pn (n = 0..18) as a one-shot latch.
    pub fn irq_latch(&mut self, p: u8) {
        self.irq.latch |= 1 << crate::regs::ivt::p(p);
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Programmable interrupt Pn as a level-held request.
    pub fn irq_line(&mut self, p: u8, level: bool) {
        let bit = 1u64 << crate::regs::ivt::p(p);
        if level {
            self.irq.level |= bit;
        } else {
            self.irq.level &= !bit;
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    /// SPORT error interrupt SPERRI, level-held (IVT 5).
    pub fn sperri(&mut self, level: bool) {
        let bit = 1u64 << crate::regs::ivt::SPERRI;
        if level {
            self.irq.level |= bit;
        } else {
            self.irq.level &= !bit;
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    /// IRQ0-2 pin level (`high` = inactive).
    pub fn irq_pin(&mut self, n: u8, high: bool) {
        if let Some(p) = self.irq.irq_pin_high.get_mut(n as usize) {
            *p = high;
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    /// All FLAG0-15 pin levels at once (bit n = FLAGn), as the chip resolves them.
    pub fn flag_pins(&mut self, levels: u16) {
        self.irq.flag_in = levels;
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn flag_in(&mut self, n: u8, level: bool) {
        if level {
            self.irq.flag_in |= 1 << n;
        } else {
            self.irq.flag_in &= !(1 << n);
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    /// The boot peripheral requests the boot idle state (HWR 24-25).
    pub fn boot_idle(&mut self) {
        self.irq.boot_idle = true;
    }

    // TRLC-LINKS: REQ-SIM-002
    /// DMA read (no core side effects). `addr` is a processor address of the space matching
    /// `w`; external addresses go to the installed external memory.
    pub fn dma_read(&mut self, addr: u32, w: Width) -> Option<u64> {
        if space(addr) == Space::Ext {
            return self.ext.as_mut()?.read(addr, w);
        }
        self.mem.read(addr, w).ok()
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn dma_write(&mut self, addr: u32, w: Width, v: u64) -> bool {
        if space(addr) == Space::Ext {
            return self.ext.as_mut().is_some_and(|e| e.write(addr, w, v));
        }
        self.mem.write(addr, w, v).is_ok()
    }

    // TRLC-LINKS: REQ-SIM-002
    /// An external data read of the core timed at `acc.at`: the bus's wait is added to
    /// `ext_ps`, and the value comes from the installed external memory or else the bus (0,
    /// reported, when neither serves it).
    pub(crate) fn ext_load(&mut self, acc: ExtTiming, bus: &mut dyn SharcBus) -> u64 {
        if !bus.ext_enabled(acc.addr, false, self) {
            return 0;
        }
        self.ext_ps += bus.ext_wait(acc, self);
        let v = match self.ext.as_mut() {
            Some(e) => e.read(acc.addr, acc.w),
            None => bus.ext_read(acc.addr, acc.w, self),
        };
        v.unwrap_or_else(|| {
            self.report(format!("external read {:#x} not served", acc.addr));
            0
        })
    }

    // TRLC-LINKS: REQ-SIM-002
    /// An external data write of `v` by the core timed at `acc.at`, as `ext_load`.
    pub(crate) fn ext_store(&mut self, acc: ExtTiming, v: u64, bus: &mut dyn SharcBus) {
        if !bus.ext_enabled(acc.addr, true, self) {
            return;
        }
        self.ext_ps += bus.ext_wait(acc, self);
        let (addr, w) = (acc.addr, acc.w);
        let ok = match self.ext.as_mut() {
            Some(e) => e.write(addr, w, v),
            None => bus.ext_write(MemWrite { addr, w, v }, self),
        };
        if !ok {
            self.report(format!("external write {addr:#x} not served"));
        }
    }

    // TRLC-LINKS: REQ-SIM-009
    /// Record an unimplemented or unknown behaviour (once per message).
    pub fn report(&mut self, msg: String) {
        if !self.unimpl.contains(&msg) {
            self.unimpl.push(msg);
        }
    }
}

/// One memory write of the core: the data `v` of width `w` at `addr`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MemWrite {
    pub addr: u32,
    pub w: Width,
    pub v: u64,
}

/// One external access of the core to be timed: kind `k` and width `w` at `addr`, starting
/// at `at` (see [`SharcBus::ext_wait`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ExtTiming {
    pub addr: u32,
    pub k: ExtAccess,
    pub w: Width,
    pub at: Ps,
}

/// What the core needs from the rest of the chip: IOP peripheral registers (below 0x30000) and
/// external memory. Implemented by the board on top of the peripheral crate.
pub trait SharcBus {
    fn iop_read(&mut self, addr: u32, side: &mut CoreSide) -> u32;
    fn iop_write(&mut self, addr: u32, v: u32, side: &mut CoreSide);
    // TRLC-LINKS: REQ-SIM-002, REQ-SIM-010
    /// The access would hang the core (full/empty buffer, HWR 11-44): retry later.
    fn iop_stall(&mut self, _addr: u32, _write: bool) -> bool {
        false
    }
    // TRLC-LINKS: REQ-SIM-002
    /// External memory data or instruction access (the external port maps the address).
    fn ext_read(&mut self, _addr: u32, _w: Width, _side: &mut CoreSide) -> Option<u64> {
        None
    }
    // TRLC-LINKS: REQ-SIM-002
    fn ext_write(&mut self, _wr: MemWrite, _side: &mut CoreSide) -> bool {
        false
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Controller gate for CPU accesses. Debugger reads bypass the controller.
    fn ext_enabled(&mut self, _addr: u32, _write: bool, _side: &mut CoreSide) -> bool {
        true
    }
    // TRLC-LINKS: REQ-SIM-002, REQ-SIM-010
    /// External instruction fetch: 48-bit word for ISA (`visa` false) or the three parcels at
    /// `addr` (MSB-aligned) for VISA (DS table 5).
    /// Extra time the core is held by an external access of kind `k` starting at `at` (port
    /// arbitration against DMA, SDRAM page and refresh state; adsp2146x `ext_core_wait`). The
    /// core charges ceil(total wait / CCLK) stall cycles per instruction. Default: none.
    fn ext_wait(&mut self, _acc: ExtTiming, _side: &mut CoreSide) -> Ps {
        0
    }
    // TRLC-LINKS: REQ-SIM-002
    /// True if a DMA access holds the internal block of `addr` during the core cycle at `at`:
    /// the core data access takes one extra cycle (PGR 7-20; adsp2146x `core_block_conflict`).
    fn block_conflict(&mut self, _addr: u32, _at: Ps) -> bool {
        false
    }
    // TRLC-LINKS: REQ-SIM-002
    /// True if reading peripheral register `addr` has no side effects and its value can change
    /// only at a bus event (`next_event`). The core then skips the iterations of a loop that
    /// only polls that register up to the next event, with the same result as running them.
    /// Default: false (no skipping).
    fn read_is_pure(&mut self, _addr: u32) -> bool {
        false
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Time up to which a core read of peripheral register `addr` has no side effect and
    /// returns the same value (`None`: a read has a side effect, or its value may change
    /// sooner; always `None` for a register that advances with time on its own, such as a
    /// running counter), provided the core writes no peripheral register and the board calls no
    /// input in between. The core then skips poll-loop passes that read only such registers
    /// up to the earliest of these times and the next event. Default: `read_is_pure` registers,
    /// up to the next event.
    fn iop_stable_until(&mut self, addr: u32) -> Option<Ps> {
        if self.read_is_pure(addr) {
            Some(self.next_event().unwrap_or(Ps::MAX))
        } else {
            None
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Earliest time at or after `now` at which a DMA may access internal memory (`None`:
    /// never). The fast tiers, which do not consult `block_conflict`, run only before it.
    fn internal_dma_from(&mut self, _now: Ps) -> Option<Ps> {
        None
    }
    // TRLC-LINKS: REQ-SIM-002
    fn ext_fetch(&mut self, _addr: u32, _visa: bool, _side: &mut CoreSide) -> Option<u64> {
        None
    }
    // TRLC-LINKS: REQ-SIM-002
    /// A FLAGS pin output changed: `Some(level)` while FLGnO = 1, `None` when it becomes an
    /// input again (PGR table A-5).
    fn flag_out(&mut self, _n: u8, _level: Option<bool>, _side: &mut CoreSide) {}
    // TRLC-LINKS: REQ-SIM-002
    /// Earliest pending peripheral event.
    fn next_event(&mut self) -> Option<Ps> {
        None
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Process peripheral events up to and including time `t`.
    fn run_until(&mut self, _t: Ps, _side: &mut CoreSide) {}
}

/// A bus with nothing attached: IOP peripheral reads return 0 and are reported.
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct NullBus;

impl SharcBus for NullBus {
    // TRLC-LINKS: REQ-SIM-002
    fn iop_read(&mut self, addr: u32, side: &mut CoreSide) -> u32 {
        side.report(format!("IOP read {addr:#07x} with no peripherals attached"));
        0
    }
    // TRLC-LINKS: REQ-SIM-002
    fn iop_write(&mut self, addr: u32, v: u32, side: &mut CoreSide) {
        side.report(format!(
            "IOP write {addr:#07x} = {v:#x} with no peripherals attached"
        ));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn aliasing() {
        // PGR listing 7-1: LW 0x4C000 = NW 0x98000/0x98001 = SW 0x130000..0x130003
        let mut m = InternalMem::default();
        m.write(0x4_C000, Width::W64, 0x4444_3333_2222_1111)
            .unwrap();
        assert_eq!(m.read(0x9_8000, Width::W32).unwrap(), 0x2222_1111);
        assert_eq!(m.read(0x9_8001, Width::W32).unwrap(), 0x4444_3333);
        assert_eq!(m.read(0x13_0002, Width::W16).unwrap(), 0x3333);
        // 48-bit word n of block 0 = shorts 3n..3n+2: 0x8C000 <-> NW32 0x92000 (boot DMA target)
        m.write(0x9_2000, Width::W32, 0x2222_1111).unwrap();
        m.write(0x9_2001, Width::W32, 0x4444_3333).unwrap();
        assert_eq!(m.read(0x8_C000, Width::W48).unwrap(), 0x3333_2222_1111);
        assert_eq!(m.read(0x8_C001, Width::W48).unwrap() & 0xFFFF, 0x4444);
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn locate48_21469_rule_unchanged() {
        // the 21469 view: 0x80000 + 0x20000*b + n -> shorts 3n of block b, for every address
        for addr in (0x8_0000u32..0x10_0000)
            .step_by(7)
            .chain([0x9_5554, 0x9_5555, 0xF_FFFF])
        {
            let o = addr - 0x8_0000;
            let s = 3 * (o & 0x1_FFFF) as usize;
            let want = (s + 3 <= BLOCK_SHORTS).then_some(((o >> 17) as usize, s));
            assert_eq!(locate48(addr, false), want, "{addr:#x}");
        }
        assert_eq!(locate48(0x7_FFFF, false), None);
        assert_eq!(locate48(0x10_0000, false), None);
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn locate48_plus_block_boundaries() {
        // DS-2156x table 2: ISA 0x90000-0x97FFF / 0xB0000-0xB7FFF are the 1.5 Mbit RAM of
        // blocks 0/1 (short 0x20000-0x37FFF); 0xC0000-0xC5554 / 0xE0000-0xE5554 blocks 2/3
        let mut want = vec![
            (0xC_0000, Some((2, 0))),
            (0xC_5554, Some((2, 0xFFFC))),
            (0xE_5554, Some((3, 0xFFFC))),
            (0x7_FFFF, None),
        ];
        for (b, isa0) in [(0usize, 0x9_0000u32), (1, 0xB_0000)] {
            want.extend([
                (isa0, Some((b, 0x2_0000))),
                (isa0 + 1, Some((b, 0x2_0003))),
                // the old limit: instruction 10922 used to land at short 0x38000 (reserved)
                (isa0 + 0x2AAA, Some((b, 0x2_7FFE))),
                (isa0 + 0x7FFF, Some((b, 0x3_7FFD))),
                // no 48-bit view below the RAM
                (isa0 - 1, None),
                (isa0 - 0x1_0000, None),
                // past the RAM (reserved in region_plus) but inside the block; past the block
                (isa0 + 0x8000, Some((b, 0x3_8000))),
                (isa0 + 0xD555, None),
            ]);
        }
        for (addr, w) in want {
            assert_eq!(locate48(addr, true), w, "{addr:#x}");
        }
    }

    /// A memory with the ADSP-2156x layout.
    fn plus_mem() -> InternalMem {
        InternalMem {
            chip: Chip::Adsp21569,
            ..InternalMem::default()
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn plus_48bit_view_aliases() {
        let mut m = plus_mem();
        m.write(0x9_0000, Width::W32, 0x2222_1111).unwrap();
        m.write(0x9_0001, Width::W32, 0x4444_3333).unwrap();
        m.write(0xB_0000, Width::W48, 0x0605_0403_0201).unwrap();
        m.write(0x9_7FFF, Width::W48, 0xAAAA_BBBB_CCCC).unwrap();
        // ISA 0x90000 = NW 0x90000/0x90001 = LW 0x48000 = SW 0x120000.. (= byte 0x240000);
        // ISA 0xB0000 = NW 0xB0000; the last instruction ends at the last NW of the block
        let reads = [
            (0x9_0000, Width::W48, 0x3333_2222_1111),
            (0x4_8000, Width::W64, 0x4444_3333_2222_1111),
            (0x12_0000, Width::W16, 0x1111),
            (0xB_0000, Width::W32, 0x0403_0201),
            (0x9_BFFF, Width::W32, 0xAAAA_BBBB),
        ];
        for (a, w, v) in reads {
            assert_eq!(m.read(a, w), Ok(v), "{a:#x}");
        }
        assert_eq!(m.read48(0x9_0000), Ok(0x3333_2222_1111));
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn plus_48bit_view_bounds() {
        let mut m = plus_mem();
        // the last instruction of a block's RAM works; one past it and one before the first
        // instruction fault (DS-2156x table 2)
        for (first, last) in [
            (0x9_0000u32, 0x9_7FFF),
            (0xB_0000, 0xB_7FFF),
            (0xC_0000, 0xC_5554),
        ] {
            m.write(last, Width::W48, 0xAAAA_BBBB_CCCC).unwrap();
            assert_eq!(m.read48(last), Ok(0xAAAA_BBBB_CCCC));
            for bad in [last + 1, first - 1] {
                assert!(m.write(bad, Width::W48, 1).is_err(), "{bad:#x}");
                assert!(m.read48(bad).is_err(), "{bad:#x}");
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn nw32_follows_the_ram_map() {
        let cases = [
            ((0x9_0000, true), Some((0, 0x2_0000))),
            ((0x9_BFFF, true), Some((0, 0x3_7FFE))),
            ((0x9_C000, true), None),
            ((0x9_0000, false), None),
            ((0x9_C000, false), Some((0, 0x3_8000))),
            ((0xC_8000, true), None),
        ];
        for ((a, plus), want) in cases {
            assert_eq!(InternalMem::nw32(a, plus), want, "{a:#x} {plus}");
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn rom_and_reserved_fault() {
        let m = InternalMem::default();
        assert!(m.read(0x8_0000, Width::W48).is_err());
        assert!(m.read(0xC_8000, Width::W32).is_err());
        assert!(m.read(0xC_7FFF, Width::W32).is_ok());
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn time() {
        let mut s = CoreSide::new(Clock::new(400_000_000));
        s.cycles = 400;
        assert_eq!(s.now(), 1_000_000);
        s.clock_changed(200_000_000);
        s.cycles += 200;
        assert_eq!(s.now(), 2_000_000);
        assert_eq!(s.cycles_at(2_000_000), 600);
    }
}
