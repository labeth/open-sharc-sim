// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! How a converter on DAI pins uses its wires, where it may differ from what a program assumes: the
//! edge of the bit clock on which it changes its signals, the polarity and length of its frame sync, and
//! the bits between frame sync and data, for each data pin on its own.
//!
//! A SPORT samples data and frame sync on the edge that SPCTL.CKRE selects (0 falling, 1 rising) and
//! changes its own signals on the other (HWR 82-000469-01 rev 1.1, 11-34, A-162). Both sides therefore
//! have to change on the same edge. If they do not, every bit is read in the moment in which it changes,
//! and no manual says what is read then: [`Meeting`] names the readings. A frame sync of the other
//! polarity than SPCTL.LFS expects starts the frame at its other edge (A-163).

use crate::sport::{AudioClockPins, Timing};
use crate::sru::{dest, sig};
use crate::Adsp2146x;
use sim_core::Ps;

/// SPCTL.CKRE (table A-84).
const CKRE: u32 = 1 << 12;
/// SPCTLN.FSED (table A-85).
const FSED: u32 = 1 << 2;

/// An edge of the bit clock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Edge {
    Rising,
    Falling,
}

/// What is read of a bit in the moment in which it changes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Meeting {
    /// The bit before: all words arrive one bit late.
    #[default]
    Late,
    /// The bit after the expected one: all words arrive one bit early.
    Early,
    /// The bit before or the right one, by chance (the same in each run).
    Either,
}

/// The converter's frame sync: its active level and for how many bits it lasts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct FrameSync {
    pub active_low: bool,
    pub bits: u32,
}

/// What a clock on DAI pins says of its owner. `None`: not declared, it suits every program.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct ClockForm {
    pub changes_on: Option<Edge>,
    pub meeting: Meeting,
    pub frame_sync: Option<FrameSync>,
}

/// The start of a frame and its bits.
type Sent = (Ps, Vec<bool>);

/// The form of each clock and data pin, and what was last sent on each data pin.
#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct Wires {
    /// by frame-sync pin
    clock: [ClockForm; 21],
    /// bits from the frame sync to the converter's first data bit, by data pin
    delay: [u32; 21],
    /// by data pin: the start and the bits of the last two frames that the DSP sent there
    sent: std::collections::BTreeMap<u8, [Sent; 2]>,
}

/// Three frames in a row on a wire: before, now, after.
type Wire<'a> = [&'a [bool]; 3];

// TRLC-LINKS: REQ-SIM-112
/// Bit `at` of `now`, counted from its start; a bit that no frame holds reads as 0.
fn bit([before, now, after]: Wire, at: i64) -> bool {
    let len = now.len() as i64;
    let (frame, k) = match at {
        i64::MIN..0 => (before, at + len),
        k if k < len => (now, k),
        k => (after, k - len),
    };
    usize::try_from(k)
        .ok()
        .and_then(|k| frame.get(k))
        .copied()
        .unwrap_or(false)
}

// TRLC-LINKS: REQ-SIM-112
/// The input of SPORT `n`, where `first` is that of SPORT 0.
fn of_sport(first: u16, n: usize) -> u16 {
    u16::try_from(n).map_or(first, |n| first + n)
}

// TRLC-LINKS: REQ-SIM-112
/// A coin that falls the same way in each run.
fn coin(at: Ps, k: i64) -> bool {
    let mut x = (at ^ k.cast_unsigned().wrapping_mul(0x9E37_79B9_7F4A_7C15)) | 1;
    for _ in 0..2 {
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
    }
    x >> 32 & 1 != 0
}

impl Meeting {
    // TRLC-LINKS: REQ-SIM-112
    /// How many bits late bit `k` of the frame at `at` is read.
    fn late(self, at: Ps, k: i64) -> i64 {
        match self {
            Meeting::Late => 1,
            Meeting::Early => -1,
            Meeting::Either => i64::from(coin(at, k)),
        }
    }
}

/// How a SPORT and the device on a data pin stand to each other.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Step {
    /// bits from the frame sync to the device's first data bit
    delay: i64,
    /// bits by which the SPORT's frame starts after the device's
    pub(crate) skew: u32,
    /// what each reads of the other's bits, if both change on different edges
    meeting: Option<Meeting>,
}

impl Step {
    // TRLC-LINKS: REQ-SIM-112
    /// Nothing between them: the frames go through as they are.
    pub(crate) fn plain(self) -> bool {
        self.delay == 0 && self.skew == 0 && self.meeting.is_none()
    }

    // TRLC-LINKS: REQ-SIM-112
    /// The SPORT reads bits of the device's next frame.
    pub(crate) fn needs_next(self) -> bool {
        i64::from(self.skew) + i64::from(self.meeting == Some(Meeting::Early)) > self.delay
    }

    // TRLC-LINKS: REQ-SIM-112
    /// The frame that the SPORT reads at `at` from the device's frames.
    pub(crate) fn read(self, at: Ps, wire: Wire) -> Vec<bool> {
        self.shifted(at, wire, i64::from(self.skew) - self.delay)
    }

    // TRLC-LINKS: REQ-SIM-112
    /// The frame that the device takes from the SPORT's frames, of which the middle one began at `at`.
    fn taken(self, at: Ps, wire: Wire) -> Vec<bool> {
        self.shifted(at, wire, self.delay - i64::from(self.skew))
    }

    // TRLC-LINKS: REQ-SIM-112
    fn shifted(self, at: Ps, wire: Wire, by: i64) -> Vec<bool> {
        let late = |k| self.meeting.map_or(0, |m| m.late(at, k));
        (0..wire[1].len() as i64)
            .map(|k| bit(wire, k + by - late(k)))
            .collect()
    }
}

impl Adsp2146x {
    // TRLC-LINKS: REQ-SIM-112
    /// Declare how the owner of the clock on `pins` ([`Adsp2146x::set_audio_clock`]) drives it. Call it
    /// before the SPORTs are enabled.
    pub fn set_clock_form(&mut self, pins: AudioClockPins, form: ClockForm) {
        if let Some(f) = self.audio.wires.clock.get_mut(pins.fs as usize) {
            *f = form;
        }
    }

    // TRLC-LINKS: REQ-SIM-112
    /// Declare that the device on data pin `pin` sends, or expects, its first data bit `bits` bits after
    /// the frame sync. The device itself then sees frames that begin with that bit.
    pub fn set_data_delay(&mut self, pin: u8, bits: u32) {
        if let Some(d) = self.audio.wires.delay.get_mut(pin as usize) {
            *d = bits;
        }
    }

    // TRLC-LINKS: REQ-SIM-112
    /// The form of the clock whose frame sync reaches SPORT `n` from a DAI pin.
    fn clock_form(&mut self, n: usize) -> ClockForm {
        let s = self.sru_trace(of_sport(dest::SP_FS, n));
        let pin = s.wrapping_sub(sig::DAI_PB1).wrapping_add(1);
        let form = self.audio.wires.clock.get(pin as usize);
        form.copied().unwrap_or_default()
    }

    // TRLC-LINKS: REQ-SIM-112
    /// What SPORT `n` and the owner of its clock read of each other's bits; `None`: they fit, or the
    /// owner's edge is not declared.
    fn meeting(&mut self, n: usize) -> Option<Meeting> {
        let s = self.sru_trace(of_sport(dest::SP_CLK, n));
        let pin = u8::try_from(s.wrapping_sub(sig::DAI_PB1).wrapping_add(1)).ok()?;
        let fs = *self.audio_clk_pin.get(&pin)?;
        let form = self.audio.wires.clock.get(fs as usize)?;
        let ours = if self.sport_ctl(n).0 & CKRE != 0 {
            Edge::Falling
        } else {
            Edge::Rising
        };
        (form.changes_on? != ours).then_some(form.meeting)
    }

    // TRLC-LINKS: REQ-SIM-112
    /// Bits from the start of the converter's frame to the edge on which slave SPORT `n` starts its own,
    /// which is the `falling` or the rising one.
    pub(crate) fn polarity_skew(&mut self, n: usize, falling: bool) -> u32 {
        match self.clock_form(n).frame_sync {
            Some(fs) if fs.active_low != falling => fs.bits,
            _ => 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-112
    /// Bits by which slave SPORT `n` in multichannel mode starts late and stays late, because it was enabled
    /// within an active frame sync with FSED = 0 (HWR 11-62, A-85: the level starts it). `t` is its timing
    /// without that.
    pub(crate) fn level_start(&mut self, n: usize, t: &Timing, falling: bool) -> u32 {
        let Some(fs) = self.clock_form(n).frame_sync else {
            return 0;
        };
        if self.sport_ctl(n).1 & FSED != 0 {
            return 0;
        }
        let active = if fs.active_low == falling {
            fs.bits
        } else {
            t.frame_bits.saturating_sub(fs.bits)
        };
        let at = t.next_bit(t.start);
        if at < active {
            at
        } else {
            0
        }
    }

    // TRLC-LINKS: REQ-SIM-112
    /// Say at the start of SPORT `n` what does not fit between it and the owner of its clock.
    pub(crate) fn check_wires(&mut self, n: usize) {
        if let Some(m) = self.meeting(n) {
            self.info(format!(
                "SPORT{n} samples on the edge on which the owner of its clock changes its signals (CKRE, \
                 HWR 11-34); shown as {m:?}"
            ));
        }
        let skew = self.sport_skew(n);
        if skew != 0 {
            self.info(format!(
                "SPORT{n} starts its frames {skew} bits after the owner of its clock (LFS, FSED, HWR A-163, \
                 11-62)"
            ));
        }
    }

    // TRLC-LINKS: REQ-SIM-112
    /// How SPORT `n` and the device on data pin `pin` stand to each other.
    pub(crate) fn step(&mut self, n: usize, pin: u8) -> Step {
        Step {
            delay: i64::from(self.audio.wires.delay[pin as usize]),
            skew: self.sport_skew(n),
            meeting: self.meeting(n),
        }
    }

    // TRLC-LINKS: REQ-SIM-112
    /// What the device on data pin `pin` takes when SPORT `n` has sent the frame `now` that began at `at`:
    /// the start and the bits of a frame. A device that is not in step gets each frame when the next one is
    /// complete, as it may need its first bits.
    pub(crate) fn as_taken(&mut self, (n, pin): (usize, u8), at: Ps, now: &[bool]) -> Option<Sent> {
        let step = self.step(n, pin);
        if step.plain() {
            return Some((at, now.to_vec()));
        }
        let sent = self.audio.wires.sent.entry(pin).or_default();
        let [before, last] = std::mem::take(sent);
        let taken = step.taken(last.0, [&before.1, &last.1, now]);
        let start = last.0;
        *sent = [last, (at, now.to_vec())];
        if taken.is_empty() {
            return None;
        }
        Some((start.saturating_sub(self.bits_long(n, step.skew)), taken))
    }

    // TRLC-LINKS: REQ-SIM-112
    /// How long `bits` bits of SPORT `n` last.
    pub(crate) fn bits_long(&self, n: usize, bits: u32) -> Ps {
        self.sport_bit_period(n).map_or(0, |(num, den)| {
            Ps::try_from(u128::from(bits) * num / den).unwrap_or(Ps::MAX)
        })
    }

    // TRLC-LINKS: REQ-SIM-112
    /// Forget what was sent (a chip reset); what the board declared stays.
    pub(crate) fn wires_reset(&mut self) {
        self.audio.wires.sent.clear();
    }
}
