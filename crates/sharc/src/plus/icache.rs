// ENGMODEL-OWNER-UNIT: FU-SHARC
//! The SHARC+ L1 instruction cache (PRM rev 1.5 table 8-1 p. 8-1, "Instruction Cache
//! Operation" p. 8-6; SHL1C_CFG table 33-2): code fetched from L2 or L3 through the ISA and
//! VISA views goes through it when SHL1C_CFG.ICAEN is set. Geometry, replacement and locking
//! are those of the data caches ([`super::cache::Cache`]); it is read-only (no write policy).
//!
//! The cache keeps its own copy of each line, so a program that writes new code into L2 or L3
//! keeps running the old code from the cache until it invalidates it (ICAINV; PRM 8-11: "once
//! DMA updates the buffer in L3, the stale copy in L1-cache must be invalidated"). An
//! instruction straddling two lines needs both ("Misaligned accesses are treated as a single
//! access in cases of a cache hits. No stall is generated for a misaligned hit. Miss-processing
//! may take longer if fetching two lines is required.").

use super::cache::{Cache, Outcome, LINE_BYTES};

/// 16-bit units per line.
const UNITS: usize = (LINE_BYTES / 2) as usize;

/// The I-cache: tags and line copies.
#[derive(Clone, Debug)]
pub struct ICache {
    pub tags: Cache,
    data: Vec<[u16; UNITS]>,
    /// Line look-ups that hit and that missed (PFM_CNTR3/4 count the same, PRM table 11-3).
    pub hits: u64,
    pub misses: u64,
}

impl ICache {
    // TRLC-LINKS: REQ-SIM-102
    /// An empty I-cache of 128 Kbit << `size_code`.
    pub fn new(size_code: u32) -> ICache {
        let tags = Cache::new(size_code);
        let data = vec![[0; UNITS]; 2 * tags.sets()];
        ICache {
            tags,
            data,
            hits: 0,
            misses: 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-102
    /// Look up `line` (byte address / 64) for a fetch. On a miss the caller fills the line
    /// with [`Self::fill`]; on a through access (both ways locked) it reads memory directly.
    pub fn access(&mut self, line: u32) -> Outcome {
        let o = self.tags.access(line, false);
        if o == Outcome::Hit {
            self.hits += 1;
        } else {
            self.misses += 1;
        }
        o
    }

    // TRLC-LINKS: REQ-SIM-102
    /// Store the contents of `line` just allocated by a miss.
    pub fn fill(&mut self, line: u32, units: [u16; UNITS]) {
        if let Some(k) = self.tags.slot(line) {
            self.data[k] = units;
        }
    }

    // TRLC-LINKS: REQ-SIM-102
    /// The cached 16-bit unit at even byte address `b`, if its line is held.
    pub fn unit(&self, b: u32) -> Option<u16> {
        let k = self.tags.slot(b / LINE_BYTES)?;
        Some(self.data[k][((b % LINE_BYTES) / 2) as usize])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-102
    /// A filled line serves its units until it is invalidated.
    #[test]
    fn fill_serves_until_invalidated() {
        let mut c = ICache::new(0);
        assert_eq!(c.access(3), Outcome::Miss { writeback: None });
        let mut units = [0u16; UNITS];
        units[5] = 0xBEEF;
        c.fill(3, units);
        assert_eq!(c.access(3), Outcome::Hit);
        assert_eq!(c.unit(3 * 64 + 10), Some(0xBEEF));
        c.tags.invalidate(false);
        assert_eq!(c.unit(3 * 64 + 10), None);
    }
}
