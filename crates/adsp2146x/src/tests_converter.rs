// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! What a wrong assumption about the converter does to the words: SPORT1 as a slave of a converter's
//! clock, 8 slots of 32 bits, receiving on DAI pin 4 or sending on DAI pin 5.

use crate::tests::T;
use crate::{
    AudioClockPins, AudioPeer, ClockForm, Edge, ExtAudioClock, FrameReq, FrameSync, Meeting,
};
use sim_core::signal::AudioFrame;
use sim_core::Ps;
use std::cell::RefCell;
use std::rc::Rc;

const START: Ps = 1_000_000;
const PERIOD: Ps = 20_833_333;
const FRAME: i64 = 256;
const RECEIVE: u8 = 4;
const SEND: u8 = 5;
const CKRE: u32 = 1 << 12;
const LFS: u32 = 1 << 16;
const FSED: u32 = 1 << 2;

/// What the converter does and what the program assumes.
#[derive(Clone, Copy, Default)]
struct Case {
    form: ClockForm,
    delay: u32,
    /// SPCTL bits beside the common ones
    ctl: u32,
    ctln: u32,
    mfd: u32,
    /// when the program enables the SPORT
    enabled: Ps,
}

// TRLC-LINKS: REQ-SIM-112
/// Word `i` of a sequence in which no two places look alike.
fn word(i: u32) -> u32 {
    let x = i.wrapping_add(1).wrapping_mul(0x9E37_79B1);
    (x ^ (x >> 15)).wrapping_mul(0x85EB_CA77)
}

// TRLC-LINKS: REQ-SIM-112
fn bits(words: impl IntoIterator<Item = u32>) -> Vec<bool> {
    let each = words.into_iter();
    each.flat_map(|w| (0..32).rev().map(move |k| w >> k & 1 != 0))
        .collect()
}

type Frames = Rc<RefCell<Vec<AudioFrame>>>;

/// A converter whose frame `f` holds the words 8 f to 8 f + 7, and which notes what it takes.
struct Converter(Frames);

impl AudioPeer for Converter {
    // TRLC-LINKS: REQ-SIM-112
    fn tx(&mut self, _pin: u8, frame: &AudioFrame) {
        self.0.borrow_mut().push(frame.clone());
    }
    // TRLC-LINKS: REQ-SIM-112
    fn rx(&mut self, _pin: u8, r: FrameReq) -> AudioFrame {
        let f = u32::try_from((r.at + PERIOD / 2).saturating_sub(START) / PERIOD).unwrap();
        assert!(
            r.at.abs_diff(START + u64::from(f) * PERIOD) < 200,
            "a frame of the converter's own"
        );
        AudioFrame {
            at: r.at,
            slots: (0..8).map(|s| word(8 * f + s)).collect(),
            slot_bits: r.slot_bits,
        }
    }
}

// TRLC-LINKS: REQ-SIM-112
/// Where 64 bits of `got` stand in `sent`, as bits after (positive) or before the start of a frame.
fn offset(sent: &[bool], got: &[bool]) -> Option<i64> {
    let at = sent.windows(64).position(|w| w == &got[..64])? as i64;
    Some((at + FRAME / 2).rem_euclid(FRAME) - FRAME / 2)
}

// TRLC-LINKS: REQ-SIM-112
/// SPORT1 on the converter's clock, enabled for `case` with 64 words of DMA.
fn run(case: Case, direction: u32) -> (T, Frames) {
    let mut t = T::noboot();
    // SPORT1: CLK_I = DAI pin 2, FS_I = pin 3, DA_I = pin 4 (HWR table 10-9 to 10-11); its data output is
    // on pin 5 after reset
    for (register, shift, width, source) in
        [(0x2430, 5, 5, 1), (0x2450, 5, 5, 2), (0x2440, 12, 6, 3)]
    {
        let mask = ((1u32 << width) - 1) << shift;
        let old = t.rd(register);
        t.wr(register, old & !mask | source << shift);
    }
    let taken: Frames = Default::default();
    for pin in [RECEIVE, SEND] {
        t.c.audio.push((pin, Box::new(Converter(taken.clone()))));
        t.p.set_data_delay(pin, case.delay);
    }
    let pins = AudioClockPins {
        fs: 3,
        clk: Some(2),
    };
    t.p.set_clock_form(pins, case.form);
    let clock = ExtAudioClock {
        origin: START,
        period_num: PERIOD,
        period_den: 1,
        bits_per_frame: u32::try_from(FRAME).unwrap(),
    };
    t.p.set_audio_clock(pins, Some(clock), &mut t.c);
    for i in 0..64 {
        t.c.wr(0x9A000 + i, word(i));
    }
    t.run(case.enabled);
    t.wn("SP1CS0", 0xFF);
    t.wn("IISP1A", if direction == 0 { 0x9B000 } else { 0x9A000 });
    t.wn("IMSP1A", 1);
    t.wn("CSP1A", 64);
    t.wn("SPCTLN1", case.ctln);
    t.wn("SPCTL1", (31 << 4) | (1 << 18) | direction | case.ctl);
    t.wn("SPMCTL1", 1 | (case.mfd << 1) | (7 << 5));
    t.run(20 * PERIOD);
    (t, taken)
}

// TRLC-LINKS: REQ-SIM-112
/// How many bits after the right one the DSP starts to read, and the converter; `None`: the words are
/// broken.
fn offsets(case: Case) -> [Option<i64>; 2] {
    let (t, _) = run(case, 0);
    // from the second frame on: the bits before the first one are not known
    let got = bits((8..16).map(|i| t.c.rd(0x9B000 + i)));
    let read = offset(&bits((0..512).map(word)), &got);
    let (_, taken) = run(case, 1 << 25);
    let frame = taken.borrow()[3].clone();
    [read, offset(&bits((0..64).map(word)), &bits(frame.slots))]
}

// TRLC-LINKS: REQ-SIM-112
fn edge(edge: Edge, meeting: Meeting, ctl: u32) -> Case {
    Case {
        form: ClockForm {
            changes_on: Some(edge),
            meeting,
            frame_sync: None,
        },
        ctl,
        ..Case::default()
    }
}

// TRLC-LINKS: REQ-SIM-112
fn frame_sync(active_low: bool, bits: u32, ctl: u32) -> Case {
    Case {
        form: ClockForm {
            frame_sync: Some(FrameSync { active_low, bits }),
            ..ClockForm::default()
        },
        ctl,
        ctln: FSED,
        ..Case::default()
    }
}

// TRLC-LINKS: REQ-SIM-112
#[test]
fn a_clock_that_says_nothing_of_itself_fits() {
    assert_eq!(offsets(Case::default()), [Some(0); 2]);
}

// TRLC-LINKS: REQ-SIM-112
#[test]
fn both_sides_must_change_on_the_same_edge() {
    use Edge::{Falling, Rising};
    for meeting in [Meeting::Late, Meeting::Early, Meeting::Either] {
        assert_eq!(offsets(edge(Rising, meeting, 0)), [Some(0); 2]);
        assert_eq!(offsets(edge(Falling, meeting, CKRE)), [Some(0); 2]);
        let wrong = match meeting {
            Meeting::Late => [Some(-1); 2],
            Meeting::Early => [Some(1); 2],
            Meeting::Either => [None; 2],
        };
        assert_eq!(offsets(edge(Falling, meeting, 0)), wrong, "{meeting:?}");
        assert_eq!(offsets(edge(Rising, meeting, CKRE)), wrong, "{meeting:?}");
    }
}

// TRLC-LINKS: REQ-SIM-112
#[test]
fn a_frame_sync_of_the_other_polarity_starts_the_frame_at_its_end() {
    for (low, lfs) in [(false, 0), (true, LFS)] {
        assert_eq!(offsets(frame_sync(low, 1, lfs)), [Some(0); 2]);
        assert_eq!(offsets(frame_sync(low, 5, lfs ^ LFS)), [Some(5), Some(-5)]);
    }
}

// TRLC-LINKS: REQ-SIM-112
#[test]
fn the_delay_to_the_first_bit_must_be_the_same_on_both_sides() {
    for (delay, mfd) in [(0, 0), (1, 1), (0, 1), (1, 0), (2, 1)] {
        let case = Case {
            delay,
            mfd,
            ..Case::default()
        };
        let early = i64::from(mfd) - i64::from(delay);
        assert_eq!(offsets(case), [Some(early), Some(-early)], "{delay} {mfd}");
    }
}

// TRLC-LINKS: REQ-SIM-112
#[test]
fn a_start_within_the_frame_sync_shifts_every_frame_unless_fsed_is_set() {
    let started = |ctln, bits, phase| {
        let enabled = START + 5 * PERIOD + phase;
        let case = frame_sync(false, bits, 0);
        offsets(Case {
            ctln,
            enabled,
            ..case
        })
    };
    let [read, taken] = started(0, 100, PERIOD / 8);
    let late = read.unwrap();
    assert!((32..40).contains(&late), "{late} bits");
    assert_eq!(taken, Some(-late));
    for (ctln, bits, phase) in [
        (FSED, 100, PERIOD / 8),
        (0, 100, PERIOD / 2),
        (0, 1, PERIOD / 8),
    ] {
        assert_eq!(
            started(ctln, bits, phase),
            [Some(0); 2],
            "{ctln} {bits} {phase}"
        );
    }
}

/// Of the wrong polarity the level is active outside the short frame sync, that is nearly always.
// TRLC-LINKS: REQ-SIM-112
#[test]
fn without_fsed_a_wrong_polarity_starts_the_port_at_once() {
    let case = Case {
        ctln: 0,
        ..frame_sync(true, 1, 0)
    };
    assert_ne!(offsets(case)[0], Some(1));
}

// TRLC-LINKS: REQ-SIM-112
#[test]
fn what_does_not_fit_is_said_in_the_log() {
    let said = |case, what: &str| {
        let (t, _) = run(case, 0);
        t.p.log.iter().any(|l| l.msg.contains(what))
    };
    let wrong_edge = edge(Edge::Falling, Meeting::Late, 0);
    assert!(said(wrong_edge, "the edge on which the owner"));
    assert!(!said(Case::default(), "the owner of its clock"));
    assert!(said(
        frame_sync(true, 1, 0),
        "starts its frames 1 bits after"
    ));
}
