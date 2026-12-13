// ENGMODEL-OWNER-UNIT: FU-SIM-CORE
//! Exact cycle <-> picosecond conversion for a clock of any integer frequency.

use crate::{Ps, PS_PER_S};

/// A clock with an integer frequency in Hz. Conversions are exact (no drift): cycle n starts at
/// floor(n * 1e12 / hz) ps.
///
/// Speed: hz / 1e12 is reduced by their gcd to num / den at construction (204 MHz: 51/250000).
/// Both conversions then use one u64 multiply and one u64 divide whenever the product fits in
/// 64 bits (every simulated time below ~10^14 s at 204 MHz), and fall back to the u128 formula
/// otherwise. Exactness: multiplying numerator and denominator of a fraction by the same factor
/// g = gcd(hz, 1e12) does not change it, so ceil(t * hz / 1e12) = ceil(t * num / den) and
/// floor(n * 1e12 / hz) = floor(n * den / num) for every t and n; the fast path computes these
/// with exact integer arithmetic when nothing overflows, which `checked_mul` guarantees.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "snapshot", serde(from = "ClockRepr", into = "ClockRepr"))]
pub struct Clock {
    pub hz: u64,
    /// hz / gcd(hz, 1e12)
    num: u64,
    /// 1e12 / gcd(hz, 1e12)
    den: u64,
}

/// Serialised form: only the frequency (the reduced fraction is derived).
#[cfg(feature = "snapshot")]
#[derive(serde::Serialize, serde::Deserialize)]
struct ClockRepr {
    hz: u64,
}
#[cfg(feature = "snapshot")]
impl From<ClockRepr> for Clock {
    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-021
    fn from(r: ClockRepr) -> Self {
        Clock::new(r.hz)
    }
}
#[cfg(feature = "snapshot")]
impl From<Clock> for ClockRepr {
    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-021
    fn from(c: Clock) -> Self {
        ClockRepr { hz: c.hz }
    }
}

// TRLC-LINKS: REQ-SIM-012, REQ-SIM-021
const fn gcd(mut a: u64, mut b: u64) -> u64 {
    while b != 0 {
        let t = a % b;
        a = b;
        b = t;
    }
    a
}

impl Clock {
    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-021
    pub const fn new(hz: u64) -> Self {
        let g = gcd(hz, PS_PER_S);
        Clock {
            hz,
            num: hz / g,
            den: PS_PER_S / g,
        }
    }
    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-021
    /// Time at which cycle `n` starts.
    #[inline]
    pub fn cycles_to_ps(&self, n: u64) -> Ps {
        match n.checked_mul(self.den) {
            Some(x) => x / self.num,
            None => ((n as u128 * PS_PER_S as u128) / self.hz as u128) as Ps,
        }
    }
    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-021
    /// Clock edges in (0, t]: edges come at time_of_edge(1), time_of_edge(2), ... A counter
    /// that was at its reference edge at time 0 has advanced this many times by `t`.
    #[inline]
    pub fn edges_by(&self, t: Ps) -> u64 {
        match t.checked_mul(self.num) {
            Some(x) => x / self.den,
            None => ((t as u128 * self.hz as u128) / PS_PER_S as u128) as u64,
        }
    }
    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-021
    /// Time of edge n (ceil(n * 1e12 / hz)): the earliest t with edges_by(t) >= n. Exact:
    /// edges_by(time_of_edge(n)) = n and edges_by(time_of_edge(n) - 1) = n - 1.
    #[inline]
    pub fn time_of_edge(&self, n: u64) -> Ps {
        match n.checked_mul(self.den) {
            Some(x) => x.div_ceil(self.num),
            None => ((n as u128 * PS_PER_S as u128).div_ceil(self.hz as u128)) as Ps,
        }
    }
    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-021
    /// Number of whole cycles that have started by time `t` (the cycle in progress counts).
    #[inline]
    pub fn ps_to_cycles(&self, t: Ps) -> u64 {
        match t.checked_mul(self.num) {
            Some(x) => x.div_ceil(self.den),
            None => ((t as u128 * self.hz as u128).div_ceil(PS_PER_S as u128)) as u64,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The original u128 formulas: the reference the fast paths must equal bit for bit.
    fn ref_cycles_to_ps(hz: u64, n: u64) -> Ps {
        ((n as u128 * PS_PER_S as u128) / hz as u128) as Ps
    }
    fn ref_ps_to_cycles(hz: u64, t: Ps) -> u64 {
        ((t as u128 * hz as u128).div_ceil(PS_PER_S as u128)) as u64
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-021
    #[test]
    fn round_trip() {
        for hz in [204_000_000u64, 450_000_000, 120_000_000, 12_000_000, 48_000] {
            let c = Clock::new(hz);
            for n in [0u64, 1, 2, 3, 1000, 123_456_789] {
                let t = c.cycles_to_ps(n);
                assert_eq!(c.ps_to_cycles(t), n, "hz {hz} n {n}");
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-021
    #[test]
    fn edges_and_their_times_agree() {
        for hz in [
            204_000_000u64,
            12_000_000,
            1_000_000,
            48_000,
            32_768,
            29_142_857,
            PS_PER_S,
        ] {
            let c = Clock::new(hz);
            for n in [1u64, 2, 3, 9, 444, 445, 889, 32_768, 123_456_789] {
                let t = c.time_of_edge(n);
                assert_eq!(c.edges_by(t), n, "hz {hz} n {n}");
                assert_eq!(c.edges_by(t - 1), n - 1, "hz {hz} n {n}");
                assert_eq!(
                    c.edges_by(t),
                    ((t as u128 * hz as u128) / PS_PER_S as u128) as u64
                );
            }
        }
        assert_eq!(Clock::new(1_000_000).time_of_edge(9), 9_000_000);
        assert_eq!(Clock::new(32_768).time_of_edge(32_768), PS_PER_S);
    }

    /// The clocks in use (CPU, PCLK, panel, DSP, audio, slow clocks) and edge cases.
    const TEST_CLOCKS: [u64; 22] = [
        12_000_000,
        25_000_000,
        120_000_000,
        204_000_000,
        450_000_000,
        102_000_000,
        51_000_000,
        17_000_000,
        29_142_857,
        12_288_000,
        24_576_000,
        11_289_600,
        3_072_000,
        1_536_000,
        48_000,
        44_100,
        32_768,
        1_000_000,
        1,
        999_999_999_989, // prime-ish: gcd 1 with 1e12
        PS_PER_S,
        3 * PS_PER_S,
    ];

    /// Both conversions of clock `c` (at `hz`) at `t` equal the u128 reference.
    fn check_ref(c: &Clock, hz: u64, t: u64) {
        assert_eq!(
            c.ps_to_cycles(t),
            ref_ps_to_cycles(hz, t),
            "ps_to_cycles hz {hz} t {t}"
        );
        assert_eq!(
            c.cycles_to_ps(t),
            ref_cycles_to_ps(hz, t),
            "cycles_to_ps hz {hz} n {t}"
        );
    }

    /// Values next to 0, 2^63, 2^64 and the fast-path limits of both conversions.
    fn check_limits(c: &Clock, hz: u64) {
        for k in 0..2_000u64 {
            for t in [k, u64::MAX - k, (1u64 << 63) - k, (1u64 << 63) + k] {
                check_ref(c, hz, t);
            }
            for lim in [u64::MAX / c.num, u64::MAX / c.den] {
                check_ref(c, hz, lim.wrapping_sub(k));
                check_ref(c, hz, lim.wrapping_add(k));
            }
        }
    }

    /// Random value `r`: full range, simulated-time range (< 1e6 s), small values, and the
    /// start of a random cycle with one ps either side. Returns the number of checks.
    fn check_random(c: &Clock, hz: u64, r: u64) -> u64 {
        check_ref(c, hz, r);
        check_ref(c, hz, r % (1_000_000 * PS_PER_S));
        check_ref(c, hz, r % 1_000_000_000);
        let t = c.cycles_to_ps(r % (1u64 << 40));
        check_ref(c, hz, t);
        check_ref(c, hz, t.wrapping_add(1));
        check_ref(c, hz, t.wrapping_sub(1));
        7
    }

    // TRLC-LINKS: REQ-SIM-012, REQ-SIM-021
    /// Randomised equality with the u128 reference for the clocks in use (CPU, PCLK, panel,
    /// DSP, audio, slow clocks), over random times, times next to cycle boundaries, and values
    /// near 2^64 where the fast path must hand over to the u128 path.
    #[test]
    fn fast_path_equals_reference() {
        let mut x: u64 = 0x9E37_79B9_7F4A_7C15;
        let mut rnd = || {
            // xorshift64*
            x ^= x >> 12;
            x ^= x << 25;
            x ^= x >> 27;
            x.wrapping_mul(0x2545_F491_4F6C_DD1D)
        };
        let mut checked = 0u64;
        for hz in TEST_CLOCKS {
            let c = Clock::new(hz);
            check_limits(&c, hz);
            for _ in 0..50_000 {
                checked += check_random(&c, hz, rnd());
            }
        }
        assert!(checked > 1_000_000);
    }
}
