// SPDX-License-Identifier: GPL-3.0-or-later
// ENGMODEL-OWNER-UNIT: FU-SHARC
//! The instruction fetch a SHARC+ data access conflicts with (a child module of `exec`).
//!
//! SHARC+ Core Programming Reference rev 1.5 ("PRM"), "Instruction Data Bus Conflicts" pp.
//! 4-48..4-50: a PM-bus data access of instruction n (at M1) conflicts with the fetch of
//! instruction n+5 (at F1, table 4-19); the 32-entry instruction-conflict cache (16 sets by
//! address bits 3-0, two entries, LRU, figure 4-9) holds that fetched instruction. The ADSP-2146x
//! rule is the same with n+2 (5-stage pipeline, PGR 4-80). The fetch address is matched in F1
//! (table 4-1), so n+5 is taken along the path the sequencer fetches: through the delayed
//! branch's slots and back to the top of the innermost loop while it goes back. Branches
//! resolved later and arithmetic loop terminations are not looked ahead (the loop is taken to
//! go back), see docs/open-questions.md #sp-pm-conflict.

use super::*;

/// Instruction distance of the conflicting fetch on the SHARC+ (PRM table 4-19).
pub(crate) const PLUS_CONFLICT_DIST: u32 = 5;

/// The sequencer's fetch position while looking ahead.
#[derive(Clone, Copy)]
struct Ahead {
    pc: u32,
    /// Times the walk went back to the innermost loop's top.
    wraps: u32,
    /// Delayed branch still pending.
    delay: Option<Delay>,
}

impl Sharc {
    // TRLC-LINKS: REQ-SIM-108
    /// Address and word of the instruction whose fetch a data access of the instruction just
    /// executed conflicts with: n+5 on the SHARC+ (from `next`, the instruction after it on
    /// the executed path), n+2 on the ADSP-2146x.
    pub(super) fn conflict_fetch(
        &mut self,
        at: InsnAt,
        next: u32,
        bus: &mut dyn SharcBus,
    ) -> (u32, u64) {
        if self.plus.is_none() {
            return self.n_plus_2(at, bus);
        }
        let mut a = Ahead {
            pc: next,
            wraps: 0,
            delay: self.core.delay,
        };
        for _ in 1..PLUS_CONFLICT_DIST {
            a = self.fetch_step(a, bus);
        }
        (a.pc, self.peek_word(a.pc, bus).map_or(0, |x| x.0))
    }

    // TRLC-LINKS: REQ-SIM-108
    /// The fetch after the one at `a.pc`.
    fn fetch_step(&mut self, a: Ahead, bus: &mut dyn SharcBus) -> Ahead {
        if let Some(d) = a.delay {
            // a delay slot: the branch target follows the last one (as `end_slot`)
            let (pc, delay) = if d.slots <= 1 {
                (d.target, None)
            } else {
                let rest = Delay {
                    slots: d.slots - 1,
                    target: d.target,
                };
                (a.pc + self.seq_size(a.pc, bus), Some(rest))
            };
            return Ahead { pc, delay, ..a };
        }
        if let Some(top) = self.loop_wrap(a) {
            return Ahead {
                pc: top,
                wraps: a.wraps + 1,
                ..a
            };
        }
        Ahead {
            pc: a.pc + self.seq_size(a.pc, bus),
            ..a
        }
    }

    // TRLC-LINKS: REQ-SIM-108
    /// The innermost loop's top when `a.pc` is its end and the loop goes back there: a counter
    /// loop while iterations remain after `a.wraps` passes, any other loop always.
    fn loop_wrap(&self, a: Ahead) -> Option<u32> {
        let e = self.core.loop_top()?;
        let back = e.end() == a.pc && (e.term() != Cond::LCE.0 || e.count > a.wraps + 1);
        back.then(|| self.core.pcstk_top() & 0xFF_FFFF)
    }
}
