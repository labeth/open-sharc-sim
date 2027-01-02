// ENGMODEL-OWNER-UNIT: FU-SIM-CORE
//! Which pins of a chip its software has driven, for the check against a list of allowed pins
//! (software that drives a pin it should not).

use sim_core::Ps;

/// A pin that the chip drove at some time of the run.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DrivenPin {
    /// As the chip's manual names it: `P3_1` (host), `DAI5`, `DPI2`, `FLAG3` (DSP), `P0.15`
    /// (panel MCU).
    pub pin: String,
    /// The first time.
    pub at: Ps,
    /// The pin function that drove it.
    pub by: String,
    /// When the board first drove the pin as well.
    pub fight: Option<Ps>,
}

/// The first time of something, per pin of a port or a chip.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct FirstTimes(Vec<Option<(Ps, u16)>>);

impl FirstTimes {
    // TRLC-LINKS: REQ-SIM-110
    /// Note `what` for pin `n` at `at`, unless something was noted for it before.
    pub fn note(&mut self, n: usize, at: Ps, what: u16) {
        if self.0.len() <= n {
            self.0.resize(n + 1, None);
        }
        self.0[n].get_or_insert((at, what));
    }

    // TRLC-LINKS: REQ-SIM-110
    /// What was noted first for pin `n`, and when.
    pub fn get(&self, n: usize) -> Option<(Ps, u16)> {
        self.0.get(n).copied().flatten()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-110
    #[test]
    fn only_the_first_time_counts() {
        let mut f = FirstTimes::default();
        assert_eq!(f.get(3), None);
        f.note(3, 10, 1);
        f.note(3, 20, 2);
        assert_eq!((f.get(3), f.get(2), f.get(9)), (Some((10, 1)), None, None));
    }
}
