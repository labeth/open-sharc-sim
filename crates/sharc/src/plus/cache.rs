// ENGMODEL-OWNER-UNIT: FU-SHARC
//! SHARC+ L1 caches (PRM rev 1.5 chapter 8: tables 8-1 and 8-2 p. 8-1, table 8-3 p. 8-6,
//! "Cache Miss Cases" and "Coherency Between DM and PM Caches" pp. 8-7..8-8, "Locking" and
//! "Cache Invalidation" pp. 8-10..8-12; SHL1C_CFG table 33-2).
//!
//! The I-cache and the DM and PM data caches cache accesses outside L1 (L2, L3): two ways,
//! 512-bit (64-byte) lines, LRU replacement; the data caches are write-allocate and write-back
//! (the default policy). A size of 128, 256, 512 or 1024 Kbit is selected per cache
//! (ICASIZ/DMCASIZ/PMCASIZ); the address is the normalised byte address (table 8-3: offset
//! bits 5-0, index bits above, tag the rest). A miss fills an invalid way if there is one,
//! else the least recently used way, writing it back first if it is dirty (p. 8-7 "Read Miss"
//! 1-3). Way locking (p. 8-10): a valid line of a locked way is not replaced, an invalid line of
//! a locked way is filled first (way 0 when both are), and a miss with both ways locked and
//! valid is a through access without a fill.
//!
//! Each line is in one of three states (behavior machine SM-SIM-SHARC-CACHE-LINE): invalid,
//! clean, dirty. Not modelled: range registers (locking, non-cacheable and write-through
//! ranges), the type-1 rule for both buses missing on one line (p. 8-8), the L1 space the
//! caches take (the toolchain's mem/adsp21569.mem leaves it out).

/// State of one cache line.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum LineState {
    #[default]
    Invalid,
    Clean,
    /// Written since the fill (data caches only).
    Dirty,
}

/// One cache line: its state and its line number (byte address / 64).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Line {
    state: LineState,
    tag: u32,
}

impl Line {
    // TRLC-LINKS: REQ-SIM-100
    fn valid(self) -> bool {
        self.state != LineState::Invalid
    }
}

/// What an access did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    Hit,
    /// A line fill, after writing back the replaced line when it was dirty (`writeback`: its
    /// line number).
    Miss {
        writeback: Option<u32>,
    },
    /// Both ways locked and valid: served from memory without a fill (p. 8-10).
    Through,
}

/// Bytes per line (PRM tables 8-1, 8-2: 512 bits).
pub const LINE_BYTES: u32 = 64;

/// One cache (I, DM or PM).
#[derive(Clone, Debug)]
pub struct Cache {
    /// SHL1C_CFG size field it was built for (0-3: 128 Kbit << n).
    pub size_code: u32,
    sets: Vec<[Line; 2]>,
    mru: Vec<u8>,
    /// SHL1C_CFG way lock bits (way 0, way 1).
    pub locked: [bool; 2],
}

impl Cache {
    // TRLC-LINKS: REQ-SIM-100
    // ENGMODEL-LINKS: STATE-SHC-INVALID
    /// An empty cache of 128 Kbit << `size_code` (PRM tables 8-1, 8-2): every line invalid.
    pub fn new(size_code: u32) -> Cache {
        let bytes = (128 * 1024 / 8) << (size_code & 3);
        let sets = bytes / LINE_BYTES as usize / 2;
        Cache {
            size_code: size_code & 3,
            sets: vec![[Line::default(); 2]; sets],
            mru: vec![0; sets],
            locked: [false; 2],
        }
    }

    // TRLC-LINKS: REQ-SIM-100
    /// Number of sets (lines per way; table 8-3: 128 for 128 Kbit).
    pub fn sets(&self) -> usize {
        self.sets.len()
    }

    // TRLC-LINKS: REQ-SIM-100
    fn index(&self, line: u32) -> usize {
        line as usize % self.sets.len()
    }

    // TRLC-LINKS: REQ-SIM-100
    fn way_of(&self, line: u32) -> Option<usize> {
        let s = &self.sets[self.index(line)];
        (0..2).find(|&w| s[w].valid() && s[w].tag == line)
    }

    // TRLC-LINKS: REQ-SIM-100
    /// Whether the cache holds `line`.
    pub fn holds(&self, line: u32) -> bool {
        self.way_of(line).is_some()
    }

    // TRLC-LINKS: REQ-SIM-100
    // ENGMODEL-LINKS: STATE-SHC-INVALID, STATE-SHC-CLEAN, STATE-SHC-DIRTY
    /// The state of `line` (invalid when the cache does not hold it).
    pub fn state(&self, line: u32) -> LineState {
        self.way_of(line)
            .map_or(LineState::Invalid, |w| self.sets[self.index(line)][w].state)
    }

    // TRLC-LINKS: REQ-SIM-100
    /// Slot (2 x set + way) of `line` while the cache holds it, for a data array beside the tags.
    pub fn slot(&self, line: u32) -> Option<usize> {
        self.way_of(line).map(|w| 2 * self.index(line) + w)
    }

    // TRLC-LINKS: REQ-SIM-100
    /// The way a miss in `set` fills, `None` when both ways are locked and valid (p. 8-10).
    fn victim(&self, set: usize) -> Option<usize> {
        let s = &self.sets[set];
        let free = |w: usize| !s[w].valid();
        let locked_free = (0..2).find(|&w| self.locked[w] && free(w));
        let any_free = (0..2).find(|&w| free(w));
        let lru = 1 - self.mru[set] as usize;
        let open = (0..2).find(|&w| !self.locked[w]);
        let replace = if self.locked[lru] { open } else { Some(lru) };
        locked_free.or(any_free).or(replace)
    }

    // TRLC-LINKS: REQ-SIM-100
    // ENGMODEL-LINKS: EVT-SHC-READ-MISS, EVT-SHC-WRITE-MISS, EVT-SHC-WRITE, EVT-SHC-EVICT
    // ENGMODEL-LINKS: TR-SHC-FILL, TR-SHC-FILL-WRITE, TR-SHC-EVICT-CLEAN, TR-SHC-EVICT-DIRTY, TR-SHC-WRITE-HIT, TR-SHC-WRITE-DIRTY
    /// An access to `line` (a write marks it dirty).
    pub fn access(&mut self, line: u32, write: bool) -> Outcome {
        let set = self.index(line);
        let (way, outcome) = match self.way_of(line) {
            Some(w) => (w, Outcome::Hit),
            None => {
                let Some(w) = self.victim(set) else {
                    return Outcome::Through;
                };
                let new = Line {
                    state: LineState::Clean,
                    tag: line,
                };
                let old = std::mem::replace(&mut self.sets[set][w], new);
                let writeback = (old.state == LineState::Dirty).then_some(old.tag);
                (w, Outcome::Miss { writeback })
            }
        };
        if write {
            self.sets[set][way].state = LineState::Dirty;
        }
        self.mru[set] = way as u8;
        outcome
    }

    // TRLC-LINKS: REQ-SIM-101
    // ENGMODEL-LINKS: EVT-SHC-INVALIDATE, EVT-SHC-WBI
    // ENGMODEL-LINKS: TR-SHC-INVALIDATE, TR-SHC-INVALIDATE-DIRTY, TR-SHC-WBI-CLEAN, TR-SHC-WBI-DIRTY
    /// Invalidate every line (SHL1C_CFG ICAINV/DMCAINV/PMCAINV, p. 8-11); with `writeback`
    /// (the WB bit set too) dirty lines are written back first. Returns the lines written back.
    pub fn invalidate(&mut self, writeback: bool) -> Vec<u32> {
        let mut written = Vec::new();
        for l in self.sets.iter_mut().flatten() {
            if writeback && l.state == LineState::Dirty {
                written.push(l.tag);
            }
            *l = Line::default();
        }
        written
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-100
    /// PRM table 8-2: 128 Kbit = 256 lines of 64 bytes in two ways.
    #[test]
    fn geometry() {
        assert_eq!(Cache::new(0).sets(), 128);
        assert_eq!(Cache::new(3).sets(), 1024);
    }

    // TRLC-LINKS: REQ-SIM-100
    /// A miss fills, a second access hits; a dirty line replaced by LRU is written back
    /// (PRM 8-7 "Read Miss" 1-3, "Write Miss").
    #[test]
    fn miss_hit_and_writeback() {
        let mut c = Cache::new(0);
        let sets = 128;
        let seq = [(0, true), (0, false), (sets, false), (2 * sets, false)];
        let got = seq.map(|(l, w)| c.access(l, w));
        let miss = |writeback| Outcome::Miss { writeback };
        assert_eq!(got, [miss(None), Outcome::Hit, miss(None), miss(Some(0))]);
    }

    // TRLC-LINKS: REQ-SIM-100, REQ-SIM-101
    /// Line states: a read fill is clean, a write makes it dirty, write-back invalidation
    /// writes it and empties it.
    #[test]
    fn line_states() {
        let mut c = Cache::new(0);
        c.access(5, false);
        let clean = c.state(5);
        c.access(5, true);
        let dirty = c.state(5);
        let written = c.invalidate(true);
        let states = [clean, dirty, c.state(5)];
        assert_eq!(
            states,
            [LineState::Clean, LineState::Dirty, LineState::Invalid]
        );
        assert_eq!(written, [5]);
    }

    // TRLC-LINKS: REQ-SIM-100
    /// PRM 8-10 way locking: with way 0 locked a valid way-0 line stays; with both locked
    /// and valid a miss is a through access.
    #[test]
    fn way_locking() {
        let mut c = Cache::new(0);
        c.locked = [true, false];
        c.access(0, false); // invalid line of the locked way first: way 0
        c.access(128, false); // way 1
        c.access(256, false); // replaces way 1, never way 0
        assert!(c.holds(0) && c.holds(256) && !c.holds(128));
        c.locked = [true, true];
        assert_eq!(c.access(384, false), Outcome::Through);
    }
}
