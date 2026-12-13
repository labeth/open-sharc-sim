// ENGMODEL-OWNER-UNIT: FU-SHARC
//! SHARC+ branch predictor and branch target buffer (PRM rev 1.5 pp. 4-11..4-13, table 4-4;
//! register reset values table 31-1: SHBTB_CFG = 0, so the BTB is on with return and indirect
//! prediction).
//!
//! 256 entries, 2 ways x 128 sets, each with the branch address (tag), the target and a 2-bit
//! saturating counter; LRU replacement. A hit predicts taken when the counter is 2 or 3. The
//! counter moves toward the outcome when the branch resolves; a branch that missed gets an
//! entry. Not published, chosen here (docs/open-questions.md, SHARC+ section): the set index
//! (the low 7 bits of the branch address), a new entry's counter (2 for a taken branch, 1 for
//! a not-taken one), and RTS prediction as always right (the hardware return prediction from
//! the PC stack, enabled at reset).
//!
//! Cycles lost (table 4-4, non-delayed / delayed): predicted taken and taken with the right
//! target 2/0; predicted not taken and not taken 0; predicted taken but not taken 11/11;
//! predicted not taken (or no entry) but taken: 11/9 for a conditional branch, 6/4 for an
//! unconditional one; a wrong target, found at the M1 stage, 6/4 (PRM 4-11: "the six stages of
//! the pipeline from the Fetch (F1) to Decode (D2) stages are flushed").

const SETS: usize = 128;

/// One BTB entry.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Entry {
    valid: bool,
    pc: u32,
    target: u32,
    counter: u8,
}

/// A resolved branch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Branch {
    pub pc: u32,
    pub taken: bool,
    /// The target when taken.
    pub target: u32,
    pub conditional: bool,
    pub delayed: bool,
    /// The BTB does not predict it (masked, PRM 4-13 "BTB Scenarios When Prediction Is
    /// Ignored", or an RTI / JUMP (CI) / hardware loop, PRM 4-11).
    pub masked: bool,
}

impl Branch {
    // TRLC-LINKS: REQ-SIM-002
    /// Cycles lost without a usable prediction (table 4-4 last column).
    fn unpredicted(&self) -> u32 {
        match (self.taken, self.conditional, self.delayed) {
            (false, ..) => 0,
            (true, true, false) => 11,
            (true, true, true) => 9,
            (true, false, false) => 6,
            (true, false, true) => 4,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Cycles lost when the entry predicted `pred` with target `target`.
    fn predicted(&self, pred: bool, target: u32) -> u32 {
        match (pred, self.taken) {
            (true, true) if target == self.target => 2 * !self.delayed as u32,
            (true, true) => 6 - 2 * self.delayed as u32,
            (true, false) => 11,
            (false, false) => 0,
            (false, true) => self.unpredicted(),
        }
    }
}

/// The branch target buffer.
#[derive(Clone, Debug)]
pub struct Btb {
    /// SHBTB_CFG.DIS clear (the reset state).
    pub enabled: bool,
    sets: Vec<[Entry; 2]>,
    /// The way used last in each set (LRU of two ways).
    mru: Vec<u8>,
}

impl Default for Btb {
    // TRLC-LINKS: REQ-SIM-002
    fn default() -> Self {
        Btb {
            enabled: true,
            sets: vec![[Entry::default(); 2]; SETS],
            mru: vec![0; SETS],
        }
    }
}

impl Btb {
    // TRLC-LINKS: REQ-SIM-002
    fn set(pc: u32) -> usize {
        pc as usize % SETS
    }

    // TRLC-LINKS: REQ-SIM-002
    fn lookup(&self, pc: u32) -> Option<usize> {
        let s = &self.sets[Self::set(pc)];
        (0..2).find(|&w| s[w].valid && s[w].pc == pc)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Resolve a branch: the cycles it loses and the BTB update.
    pub fn resolve(&mut self, b: &Branch) -> u32 {
        if b.masked || !self.enabled {
            return b.unpredicted();
        }
        let set = Self::set(b.pc);
        let Some(way) = self.lookup(b.pc) else {
            self.allocate(b);
            return b.unpredicted();
        };
        let e = &mut self.sets[set][way];
        let cost = b.predicted(e.counter >= 2, e.target);
        e.counter = if b.taken {
            (e.counter + 1).min(3)
        } else {
            e.counter.saturating_sub(1)
        };
        if b.taken {
            e.target = b.target;
        }
        self.mru[set] = way as u8;
        cost
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Enter a branch that missed, replacing the least recently used way.
    fn allocate(&mut self, b: &Branch) {
        let set = Self::set(b.pc);
        let way = 1 - self.mru[set] as usize;
        self.sets[set][way] = Entry {
            valid: true,
            pc: b.pc,
            target: b.target,
            counter: if b.taken { 2 } else { 1 },
        };
        self.mru[set] = way as u8;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn br(taken: bool, conditional: bool) -> Branch {
        Branch {
            pc: 0x9_0100,
            taken,
            target: 0x9_0200,
            conditional,
            delayed: false,
            masked: false,
        }
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Table 4-4: an unconditional jump misses once (6), then hits (2); delayed 4, then 0.
    #[test]
    fn unconditional_jump_learns() {
        let mut b = Btb::default();
        let j = br(true, false);
        let costs: Vec<u32> = (0..3).map(|_| b.resolve(&j)).collect();
        assert_eq!(costs, [6, 2, 2]);
        let mut b = Btb::default();
        let d = Branch { delayed: true, ..j };
        assert_eq!([b.resolve(&d), b.resolve(&d)], [4, 0]);
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Table 4-4: a conditional branch, taken then not taken then taken: miss 11, mispredict
    /// 11/11, and a not-taken branch predicted not taken costs nothing.
    #[test]
    fn conditional_branch_predictions() {
        let mut b = Btb::default();
        let costs = [true, false, false, false, true].map(|t| b.resolve(&br(t, true)));
        assert_eq!(costs, [11, 11, 0, 0, 11]);
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A changed target (indirect branch) is found at M1: 6/4; masked branches are not
    /// predicted.
    #[test]
    fn wrong_target_and_masking() {
        let mut b = Btb::default();
        let j = br(true, false);
        b.resolve(&j);
        let moved = Branch {
            target: 0x9_0300,
            ..j
        };
        assert_eq!(b.resolve(&moved), 6);
        let masked = Branch { masked: true, ..j };
        assert_eq!(b.resolve(&masked), 6);
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Two ways per set: two branches 128 words apart both stay; a third evicts the least
    /// recently used.
    #[test]
    fn two_way_lru() {
        let mut b = Btb::default();
        let at = |pc| Branch {
            pc,
            ..br(true, false)
        };
        let (x, y, z) = (at(0x9_0000), at(0x9_0080), at(0x9_0100));
        let first = [x, y, x, y].map(|j| b.resolve(&j));
        assert_eq!(first, [6, 6, 2, 2]);
        b.resolve(&z); // evicts x (y was used last)
        assert_eq!([b.resolve(&y), b.resolve(&x)], [2, 6]);
    }
}
