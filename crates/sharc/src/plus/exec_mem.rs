// ENGMODEL-OWNER-UNIT: FU-SHARC
//! SHARC+ memory-system hooks of [`Sharc`] (a child module of `exec`): instruction fetch from
//! L2 and L3 through the I-cache, the access time of data outside L1 through the DM and PM
//! caches, the SHL1C_CFG cache commands, and the system MMRs of SEC0 and DMC0. Called only on a
//! SHARC+ core ([`Sharc::set_cpu`]).
//!
//! Time of an access outside L1 (`plus::ext::MemTiming`, estimates to calibrate on silicon):
//! L2: an uncached read `l2_read`, a posted write `l2_write`, a line fill or write-back
//! `line_fill`; DMC0: `dmc_fabric` plus the DDR3 time of `plus::dmc` (one BL8 burst per word,
//! four per line; posted writes wait `l2_write`). A cache hit costs nothing (PRM 8-7 "cache
//! hits do not stall the pipe"), a cross-check hit two cycles (8-8), a miss its line fill after
//! the write-back of a dirty victim, a through access (both ways locked) the uncached time. An
//! instruction fetch outside L1 without the I-cache costs an uncached read.

use super::*;
use crate::plus::cache::Cache;
use crate::plus::cache::{Outcome, LINE_BYTES};
use crate::plus::dmc::DdrAccess;
use crate::plus::icache::ICache;
use crate::plus::sysmem::{self, Place, Target};
use crate::plus::{ext, PlusState};

/// The kind of an access outside L1, for its time.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Xs {
    Read,
    Write,
    LineFill,
    LineWrite,
}

impl Sharc {
    // TRLC-LINKS: REQ-SIM-107
    /// The SHARC+ state (caches, DMC, SEC, `MemTiming`), `None` on an ADSP-2146x core.
    pub fn plus_state(&self) -> Option<&PlusState> {
        self.plus.as_deref()
    }

    // TRLC-LINKS: REQ-SIM-107
    /// The SHARC+ state for configuration (`MemTiming` calibration).
    pub fn plus_state_mut(&mut self) -> Option<&mut PlusState> {
        self.plus.as_deref_mut()
    }

    // TRLC-LINKS: REQ-SIM-102
    /// Whether external instruction address `pc` is a VISA address: the SHARC+ L2/L3 views
    /// (DS-2156x tables 3, 6), else the ADSP-21469 rule (external VISA from 0x600000, DS table 5).
    pub fn ext_is_visa(&self, pc: u32) -> bool {
        if self.plus.is_some() {
            sysmem::is_visa(pc)
        } else {
            self.chip()
                .spec()
                .mem
                .ext_visa_base
                .is_some_and(|base| pc >= base)
        }
    }

    // TRLC-LINKS: REQ-SIM-104
    /// Time of an access of kind `k` at `p`.
    fn outside_ps(&mut self, p: Place, k: Xs) -> Ps {
        let at = self.side.now() + self.side.ext_ps;
        let clock = self.side.clock;
        let Some(ps) = self.plus.as_mut() else {
            return 0;
        };
        let t = ps.mem_timing;
        let cyc = |n: u32| clock.cycles_to_ps(n as u64);
        match (p.target, k) {
            (Target::L2, Xs::Read) => cyc(t.l2_read),
            (_, Xs::Write) => {
                Self::ddr_touch(ps, p, at);
                cyc(t.l2_write)
            }
            (Target::L2, _) => cyc(t.line_fill),
            (Target::Dmc, _) => {
                if !ps.dmc.initialised() {
                    self.side.report(
                        "DMC0 access before DMC_STAT.INITDONE: timed with the estimated \
                         MemTiming::ddr_default (silicon waits for the initialisation, HWR 9-7)"
                            .into(),
                    );
                }
                let a = DdrAccess {
                    off: p.off,
                    read: k != Xs::LineWrite,
                    bursts: if k == Xs::Read { 1 } else { 4 },
                    at,
                };
                cyc(t.dmc_fabric) + ps.dmc.cost(a, &t)
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-104
    /// A posted DMC write still opens its row.
    fn ddr_touch(ps: &mut PlusState, p: Place, at: Ps) {
        if p.target == Target::Dmc {
            let a = DdrAccess {
                off: p.off,
                read: false,
                bursts: 1,
                at,
            };
            let t = ps.mem_timing;
            ps.dmc.cost(a, &t);
        }
    }

    // TRLC-LINKS: REQ-SIM-100
    /// Time of writing back dirty `line` (byte address / 64).
    fn writeback_ps(&mut self, line: u32) -> Ps {
        match sysmem::byte_place(line * LINE_BYTES) {
            Some(p) => self.outside_ps(p, Xs::LineWrite),
            None => 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-100, REQ-SIM-104
    /// The wait of an executed data access to normal word `w` outside L1, as a memory stall.
    pub(super) fn charge_data(&mut self, mv: &Move, w: u32) {
        let Some(p) = sysmem::nw_place(w) else {
            return;
        };
        let ps = match self.cache_access(mv, p) {
            Some(ps) => ps,
            None if mv.write => self.outside_ps(p, Xs::Write),
            None => self.outside_ps(p, Xs::Read),
        };
        self.side.ext_ps += ps;
    }

    // TRLC-LINKS: REQ-SIM-100
    /// Time of a cached access to `p` over the move's bus (PRM 8-7, 8-8), `None` when that
    /// bus's cache is off.
    fn cache_access(&mut self, mv: &Move, p: Place) -> Option<Ps> {
        let line = p.byte_addr() / LINE_BYTES;
        let clock = self.side.clock;
        let ps = self.plus.as_mut()?;
        let (native, other) = if mv.pm {
            (ps.pm_cache.as_mut()?, ps.dm_cache.as_ref())
        } else {
            (ps.dm_cache.as_mut()?, ps.pm_cache.as_ref())
        };
        if !native.holds(line) && other.is_some_and(|c| c.holds(line)) {
            // cross-check hit: two extra stall cycles (PRM 8-8)
            return Some(clock.cycles_to_ps(2));
        }
        Some(match native.access(line, mv.write) {
            Outcome::Hit => 0,
            Outcome::Miss { writeback } => {
                let wb = writeback.map_or(0, |v| self.writeback_ps(v));
                wb + self.outside_ps(p, Xs::LineFill)
            }
            Outcome::Through if mv.write => self.outside_ps(p, Xs::Write),
            Outcome::Through => self.outside_ps(p, Xs::Read),
        })
    }

    // TRLC-LINKS: REQ-SIM-102
    /// An instruction fetch outside L1 on a SHARC+ core: through the I-cache when SHL1C_CFG
    /// enables it, else an uncached read; addresses without an L2/L3 instruction view stop.
    pub(super) fn plus_fetch_ext(&mut self, pc: u32) -> Result<(u64, bool), Stop> {
        let Some((visa, p)) = sysmem::fetch_place(pc) else {
            return Err(Stop::Halt(format!(
                "instruction fetch at {pc:#x}: no L2 or L3 instruction view (DS-2156x tables \
                 3, 6)"
            )));
        };
        self.side.ext_accesses += 1;
        let cached = self.plus.as_ref().is_some_and(|ps| ps.icache.is_some());
        let word = if cached {
            self.fetch_cached(pc, p)
        } else {
            self.side.ext_ps += self.outside_ps(p, Xs::Read);
            self.ext_instruction(pc)
        };
        word.map(|w| (w, visa))
            .ok_or_else(|| Stop::Halt(format!("instruction fetch at {pc:#x}: no memory")))
    }

    // TRLC-LINKS: REQ-SIM-102
    /// The instruction word at `pc` from memory (no cache, no timing).
    fn ext_instruction(&mut self, pc: u32) -> Option<u64> {
        self.side.ext.as_mut()?.fetch(pc, false)
    }

    // TRLC-LINKS: REQ-SIM-102
    /// A fetch through the I-cache: the one or two lines of the six bytes from `p` (an ISA
    /// word, or three VISA parcels) are looked up and filled on a miss; the word then comes
    /// from the cached copies. A through access reads memory.
    fn fetch_cached(&mut self, pc: u32, p: Place) -> Option<u64> {
        let b = p.byte_addr();
        let mut through = false;
        for line in b / LINE_BYTES..=(b + 5) / LINE_BYTES {
            through |= !self.icache_line(line);
        }
        if through {
            return self.ext_instruction(pc);
        }
        let ic = self.plus.as_ref()?.icache.as_ref()?;
        let u = |i: u32| ic.unit(b + 2 * i).map(u64::from);
        Some(if sysmem::is_visa(pc) {
            u(0)? << 32 | u(1)? << 16 | u(2)?
        } else {
            u(0)? | u(1)? << 16 | u(2)? << 32
        })
    }

    // TRLC-LINKS: REQ-SIM-102
    /// Look up I-cache line `line` (system byte address / 64), filling it on a miss and
    /// charging the time; false for a through access.
    fn icache_line(&mut self, line: u32) -> bool {
        let ic = self.plus.as_mut().and_then(|ps| ps.icache.as_mut());
        let (Some(out), Some(at)) = (
            ic.map(|c| c.access(line)),
            sysmem::byte_place(line * LINE_BYTES),
        ) else {
            return false;
        };
        match out {
            Outcome::Hit => true,
            Outcome::Miss { .. } => {
                self.side.ext_ps += self.outside_ps(at, Xs::LineFill);
                let units = self.line_units(line * LINE_BYTES);
                if let Some(ic) = self.plus.as_mut().and_then(|ps| ps.icache.as_mut()) {
                    ic.fill(line, units);
                }
                true
            }
            Outcome::Through => {
                self.side.ext_ps += self.outside_ps(at, Xs::Read);
                false
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-102
    /// The 32 units of the line at system byte address `b`, through the normal-word alias.
    fn line_units(&mut self, b: u32) -> [u16; 32] {
        let mut u = [0u16; 32];
        for k in 0..16 {
            let w = sysmem::nw_of_byte(b + 4 * k)
                .and_then(|a| self.side.ext.as_mut()?.read(a, Width::W32))
                .unwrap_or(0);
            u[2 * k as usize] = (w & 0xFFFF) as u16;
            u[2 * k as usize + 1] = ((w >> 16) & 0xFFFF) as u16;
        }
        u
    }

    // TRLC-LINKS: REQ-SIM-100, REQ-SIM-101
    /// SHL1C_CFG (PRM table 33-2): per cache (I: bits 0-6, DM: 8-15, PM: 16-23) enable, size,
    /// way locks, invalidate and write-back. A cache keeps its lines while it stays enabled at
    /// the same size; an invalidation takes `cache_inval` cycles ("about 32 cycles", PRM 8-12)
    /// plus the write-back of each dirty line when the WB bit is set too.
    pub(super) fn apply_cache_cfg(&mut self) {
        let Some(ps) = self.plus.as_mut() else {
            return;
        };
        let cfg = ps.shl1c_cfg;
        let old = ps.icache.take();
        let mut ic = old.as_ref().map(|c| c.tags.clone());
        let mut dirty = Vec::new();
        let mut inval = configure(&mut ic, cfg, &mut dirty);
        ps.icache = ic.map(|t| refill(old, t));
        inval |= configure(&mut ps.dm_cache, cfg >> 8, &mut dirty);
        inval |= configure(&mut ps.pm_cache, cfg >> 16, &mut dirty);
        let n = if inval { ps.mem_timing.cache_inval } else { 0 };
        let mut t = self.side.clock.cycles_to_ps(n as u64);
        for line in dirty {
            t += self.writeback_ps(line);
        }
        self.side.ext_ps += t;
    }
}

// TRLC-LINKS: REQ-SIM-100, REQ-SIM-101
// ENGMODEL-LINKS: EVT-SHC-LOCK, EVT-SHC-UNLOCK, TR-SHC-LOCK-INVALID, TR-SHC-LOCK-CLEAN, TR-SHC-LOCK-DIRTY
// ENGMODEL-LINKS: TR-SHC-UNLOCK-INVALID, TR-SHC-UNLOCK-CLEAN, TR-SHC-UNLOCK-DIRTY
/// One cache's byte `f` of SHL1C_CFG applied to `c`: enable and size (a new, empty cache when
/// enabled anew or resized), way locks, invalidation (with write-back of the dirty lines into
/// `dirty` when WB is set). Returns whether it invalidated.
fn configure(c: &mut Option<Cache>, f: u32, dirty: &mut Vec<u32>) -> bool {
    if f & 1 == 0 {
        *c = None;
        return false;
    }
    let size = (f >> ext::SIZ_SHIFT) & 3;
    let cache = match c.take() {
        Some(k) if k.size_code == size => k,
        _ => Cache::new(size),
    };
    let cache = c.insert(cache);
    cache.locked = [f & ext::LCK0 != 0, f & (ext::LCK0 << 1) != 0];
    let inval = f & ext::INV != 0;
    if inval {
        dirty.extend(cache.invalidate(f & ext::WB != 0));
    }
    inval
}

// TRLC-LINKS: REQ-SIM-102
/// The I-cache with tags `t`, keeping the line copies of `old` when its tags carried over.
fn refill(old: Option<ICache>, t: Cache) -> ICache {
    match old {
        Some(mut o) if o.tags.size_code == t.size_code => {
            o.tags = t;
            o
        }
        _ => {
            let mut n = ICache::new(t.size_code);
            n.tags = t;
            n
        }
    }
}
