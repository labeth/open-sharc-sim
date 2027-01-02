// ENGMODEL-OWNER-UNIT: FU-SIM-CORE
//! Deterministic event queue. Events at the same time fire in insertion order.

use crate::Ps;
use std::cmp::Reverse;
use std::collections::BinaryHeap;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct EventId(pub u64);

#[derive(Debug, Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Entry<E> {
    at: Ps,
    seq: u64,
    ev: E,
}
impl<E> PartialEq for Entry<E> {
    // TRLC-LINKS: REQ-SIM-021, REQ-SIM-022
    fn eq(&self, o: &Self) -> bool {
        (self.at, self.seq) == (o.at, o.seq)
    }
}
impl<E> Eq for Entry<E> {}
impl<E> PartialOrd for Entry<E> {
    // TRLC-LINKS: REQ-SIM-021, REQ-SIM-022
    fn partial_cmp(&self, o: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(o))
    }
}
impl<E> Ord for Entry<E> {
    // TRLC-LINKS: REQ-SIM-021, REQ-SIM-022
    fn cmp(&self, o: &Self) -> std::cmp::Ordering {
        (self.at, self.seq).cmp(&(o.at, o.seq))
    }
}

/// A queue of events of type `E` (usually a per-chip enum). Cancelled events are skipped lazily.
/// `Clone` (for `E: Clone`) so whole-board snapshots can be plain clones of each chip.
#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
// ENGMODEL-LINKS: IF-SIM-KERNEL
pub struct Scheduler<E> {
    heap: BinaryHeap<Reverse<Entry<E>>>,
    seq: u64,
    #[cfg_attr(
        feature = "snapshot",
        serde(serialize_with = "crate::snap::sorted_set")
    )]
    cancelled: std::collections::HashSet<u64>,
}

impl<E> Default for Scheduler<E> {
    // TRLC-LINKS: REQ-SIM-021, REQ-SIM-022
    fn default() -> Self {
        Scheduler {
            heap: BinaryHeap::new(),
            seq: 0,
            cancelled: Default::default(),
        }
    }
}

impl<E> Scheduler<E> {
    // TRLC-LINKS: REQ-SIM-021, REQ-SIM-022
    pub fn new() -> Self {
        Self::default()
    }
    // TRLC-LINKS: REQ-SIM-021, REQ-SIM-022
    pub fn at(&mut self, at: Ps, ev: E) -> EventId {
        let seq = self.seq;
        self.seq += 1;
        self.heap.push(Reverse(Entry { at, seq, ev }));
        EventId(seq)
    }
    // TRLC-LINKS: REQ-SIM-021, REQ-SIM-022
    pub fn cancel(&mut self, id: EventId) {
        self.cancelled.insert(id.0);
    }
    // TRLC-LINKS: REQ-SIM-021, REQ-SIM-022
    fn skip_cancelled(&mut self) {
        // cores ask for the next event before every instruction; mostly nothing is cancelled
        if self.cancelled.is_empty() {
            return;
        }
        while let Some(Reverse(e)) = self.heap.peek() {
            if self.cancelled.remove(&e.seq) {
                self.heap.pop();
            } else {
                break;
            }
        }
    }
    // TRLC-LINKS: REQ-SIM-021, REQ-SIM-022
    /// Time of the next live event.
    pub fn next_time(&mut self) -> Option<Ps> {
        self.skip_cancelled();
        self.heap.peek().map(|Reverse(e)| e.at)
    }
    // TRLC-LINKS: REQ-SIM-021, REQ-SIM-022
    /// Pop the next live event if it is due at or before `now`.
    pub fn pop_due(&mut self, now: Ps) -> Option<(Ps, E)> {
        self.skip_cancelled();
        match self.heap.peek() {
            Some(Reverse(e)) if e.at <= now => {
                let Reverse(e) = self.heap.pop().unwrap();
                Some((e.at, e.ev))
            }
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    // TRLC-LINKS: REQ-SIM-021, REQ-SIM-022
    #[test]
    fn order_and_cancel() {
        let mut s = Scheduler::new();
        s.at(10, "b");
        let c = s.at(5, "x");
        s.at(5, "a");
        s.at(10, "c");
        s.cancel(c);
        let mut got = vec![];
        while let Some((_, e)) = s.pop_due(100) {
            got.push(e);
        }
        assert_eq!(got, ["a", "b", "c"]);
    }
}
