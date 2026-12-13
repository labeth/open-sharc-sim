// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Poll-loop fast-forward on the shape of a main loop that waits for a receive DMA: each pass
//! reads a flag in internal memory, calls a function through the ABI's call sequence (stack
//! pushes of the same values every pass), which reads the DMA index register and a second
//! peripheral register. The DMA advances the index while the loop runs.
//!
//! The fast tiers must skip passes only up to the time the reads stay stable
//! (`SharcBus::iop_stable_until`), and end exactly where the reference interpreter ends: the
//! first read of each new index value comes at the same cycle in both.

use sharc::{CoreSide, Sharc, SharcBus};
use sim_core::Ps;

const II: u32 = 0x1080;
const OTHER: u32 = 0x1081;
/// How long a DMA word holds internal memory.
const CONFLICT: Ps = 20_000;

const PROG: &str = "    .section .text;
    .global _start;
_start:
    M5 = 0;
    M6 = 1;
    M7 = -1;
    M13 = 0;
    M14 = 1;
    M15 = -1;
    I7 = __stack_end;
    MODIFY(I7, -1);
    I6 = I7;
    R4 = DM(_target);
_wait:
    R0 = DM(_pending);
    R0 = PASS R0;
    IF NE JUMP _done;
    R5 = DM(_count);
    R5 = R5 + R6;
    DM(_count) = R5;
    R5 = 0;
    R2 = I6;
    I6 = I7;
    CJUMP _rx_pending (DB);
    DM(I7, M7) = R2;
    DM(I7, M7) = PC;
    R0 = PASS R0;
    IF EQ JUMP _wait;
_done:
    IDLE;
    JUMP _done;
_rx_pending:
    I4 = 0x1080;
    R1 = DM(0, I4);
    R3 = DM(0x1081);
    R0 = 0;
    COMP(R1, R4);
    IF GE R0 = R0 + 1;
    I12 = DM(M7, I6);
    JUMP (M14, I12) (DB);
    NOP;
    RFRAME;
    .section .data;
    .global _pending;
_pending:
    .space 1;
    .global _count;
_count:
    .space 1;
    .global _target;
_target:
    .space 1;
";

fn build(src: &str) -> Vec<u8> {
    let (obj, d) = sharc_as::assemble_str("poll.s", src, &sharc_as::Options::default());
    let obj = obj.unwrap_or_else(|| panic!("assembly failed: {:?}", d.errors));
    let memtext = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../../open-sharc-toolchain/crates/sharc-ld/mem/adsp21469.mem"
    ))
    .unwrap();
    let mem = sharc_ld::memory::MemoryMap::parse(&memtext).unwrap();
    let out = sharc_ld::link(
        &[sharc_ld::Input {
            name: "poll.s".into(),
            obj,
        }],
        &mem,
        &sharc_ld::Options::default(),
    )
    .unwrap_or_else(|e| panic!("link: {}", e.0));
    out.exe.to_bytes()
}

/// A receive DMA writing one word every `period` from `start` (`words` in all): the index
/// register counts them. With `events`, each word is a bus event (as on the chip); without,
/// only `iop_stable_until` tells the core when the index changes.
#[derive(Clone)]
struct DmaBus {
    start: Ps,
    period: Ps,
    words: u64,
    events: bool,
    /// the second register is stable (else its reads may change: no skipping)
    other_stable: bool,
    /// another DMA holds internal memory for `CONFLICT` half a word period after each word: a
    /// core access then takes an extra cycle (`block_conflict`), so the pass around it is
    /// longer, with nothing else changed
    conflicts: bool,
    /// time of the last peripheral read or event
    last: Ps,
    /// first read of each index value: (value, time)
    seen: Vec<(u32, Ps)>,
}

impl DmaBus {
    fn new(events: bool, other_stable: bool) -> Self {
        DmaBus {
            start: 3_000_000_000,
            period: 1_600_000,
            words: 40,
            events,
            other_stable,
            conflicts: false,
            last: 0,
            seen: Vec::new(),
        }
    }
    /// Words written by time `t`.
    fn done(&self, t: Ps) -> u64 {
        if t < self.start {
            0
        } else {
            ((t - self.start) / self.period + 1).min(self.words)
        }
    }
    /// Time of the next index change after `t`.
    fn next_word(&self, t: Ps) -> Option<Ps> {
        let n = self.done(t);
        (n < self.words).then(|| self.start + n * self.period)
    }
}

impl SharcBus for DmaBus {
    fn iop_read(&mut self, addr: u32, side: &mut CoreSide) -> u32 {
        let t = side.now();
        self.last = t;
        match addr {
            II => {
                let v = 0x9_0000 + u32::try_from(self.done(t)).unwrap();
                if self.seen.last().is_none_or(|&(w, _)| w != v) {
                    self.seen.push((v, t));
                }
                v
            }
            OTHER => 0x55,
            _ => 0,
        }
    }
    fn iop_write(&mut self, _addr: u32, _v: u32, _side: &mut CoreSide) {}
    fn iop_stable_until(&mut self, addr: u32) -> Option<Ps> {
        match addr {
            II => Some(self.next_word(self.last).unwrap_or(Ps::MAX)),
            OTHER if self.other_stable => Some(Ps::MAX),
            _ => None,
        }
    }
    fn block_conflict(&mut self, _addr: u32, at: Ps) -> bool {
        // another DMA channel (say a transmit DMA), half a word period after each word
        let s = self.start + self.period / 2;
        if !self.conflicts || at < s {
            return false;
        }
        (at - s) % self.period < CONFLICT && (at - s) / self.period < self.words
    }
    fn internal_dma_from(&mut self, now: Ps) -> Option<Ps> {
        if !self.conflicts {
            return None;
        }
        let s = self.start + self.period / 2;
        if now < s {
            return Some(s);
        }
        let k = (now - s) / self.period;
        let w = s + k * self.period;
        if now < w + CONFLICT && k < self.words {
            Some(now)
        } else {
            (k + 1 < self.words).then(|| w + self.period)
        }
    }
    fn run_until(&mut self, t: Ps, _side: &mut CoreSide) {
        self.last = self.last.max(t);
    }
    fn next_event(&mut self) -> Option<Ps> {
        if self.events {
            self.next_word(self.last)
        } else {
            None
        }
    }
}

/// The reference run, the fast run and their buses.
type Runs = (Sharc, Sharc, DmaBus, DmaBus);

/// The poll program loaded, waiting for 30 words (R6: the counter step; 0: the store writes the
/// value already stored).
fn load_prog(step: u32) -> Sharc {
    let elf = build(PROG);
    let mut a = Sharc::new(450_000_000);
    let info = sharc::elf::load_elf(&mut a, &elf).unwrap();
    let target = info.lookup_symbol("_target").unwrap();
    a.write_dm32(target, &[0x9_0000 + 30]).unwrap();
    a.set_reg(sharc::Ureg::r(6), step);
    a
}

/// Run both cores to IDLE with the same cycles: in one run, or (`chunk`) in slices of this
/// length as a board does, with the same cycles after every slice.
fn run_tiers(t: &mut Runs, chunk: Option<Ps>) {
    let (a, b, ba, bb) = t;
    let Some(d) = chunk else {
        let xa = a.run(ba, 10_000_000, None);
        let xb = b.run(bb, 10_000_000, None);
        assert_eq!(xa.reason, sharc::Stop::Idle);
        assert_eq!(xb.reason, sharc::Stop::Idle);
        assert_eq!(xa.cycles, xb.cycles);
        return;
    };
    let mut until = d;
    while !(a.core.idle && b.core.idle) && until < 10_000_000_000 {
        a.run(ba, u64::MAX, Some(until));
        b.run(bb, u64::MAX, Some(until));
        assert_eq!(a.side.cycles, b.side.cycles, "slice to {until}");
        until += d;
    }
    assert!(a.core.idle && b.core.idle);
}

/// Runs the loop until it sees `target` words (or `count_changes`: it also increments a
/// counter in memory every pass) on the reference interpreter and on the fast tiers.
/// `chunk`: run in slices of this length, as a board does (else in one run).
fn run_both(bus0: &DmaBus, count_changes: bool, chunk: Option<Ps>) -> Runs {
    let mut a = load_prog(count_changes as u32);
    let mut b = a.clone();
    a.slow_only = true;
    b.no_skip = false;
    let mut t = (a, b, bus0.clone(), bus0.clone());
    run_tiers(&mut t, chunk);
    t
}

/// Both tiers end in the same core state, having seen each index value first at the same time.
fn assert_same_end((a, b, ba, bb): &Runs, ctx: &str) {
    assert_eq!(format!("{:?}", a.core), format!("{:?}", b.core), "{ctx}");
    assert_eq!(ba.seen, bb.seen, "{ctx}");
}

// TRLC-LINKS: REQ-SIM-020
#[test]
fn poll_loop_with_dma_in_progress_skips_exactly_to_each_index_change() {
    for (events, conflicts, chunk) in [
        (true, false, None),
        (false, false, None),
        (true, true, None),
        (true, true, Some(1_700_000)),
        (true, false, Some(700_000)),
    ] {
        let mut bus = DmaBus::new(events, true);
        bus.conflicts = conflicts;
        let t = run_both(&bus, false, chunk);
        let (a, b, ba, _) = &t;
        let ctx = format!(
            "events {events} conflicts {conflicts} chunk {chunk:?} {:?}",
            b.stats
        );
        // the first read of every new index value at the same time: the skip stopped exactly
        // at each change
        assert_same_end(&t, &ctx);
        assert_eq!(a.side.cycles, b.side.cycles, "{ctx}");
        assert_eq!(ba.seen.len(), 31, "{ctx}");
        assert!(b.stats.polled > 0, "{ctx}");
        // passes were skipped in nearly all of the 30 word periods
        if chunk.is_none() {
            assert!(b.stats.polled * 2 > b.core.insns, "{ctx}");
        }
    }
}

// TRLC-LINKS: REQ-SIM-020
#[test]
fn poll_loop_not_skipped_with_an_unstable_read_or_a_memory_change() {
    for (other_stable, count_changes) in [(false, false), (true, true)] {
        let t = run_both(&DmaBus::new(true, other_stable), count_changes, None);
        let ctx = format!("other stable {other_stable} counting {count_changes}");
        assert_same_end(&t, &ctx);
        assert_eq!(t.1.stats.polled, 0, "{ctx}");
    }
}

/// A wait with a timeout: each pass reads the peripheral register and calls a function that
/// reads EMUCLK; the loop leaves when the elapsed count passes a limit. Its core state repeats
/// at every visit, but the clock does not: no pass may be skipped past the timeout.
const TIMEOUT: &str = "    .section .text;
    .global _start;
_start:
    M7 = -1;
    M14 = 1;
    I7 = __stack_end;
    MODIFY(I7, -1);
    I6 = I7;
    R4 = 0x12345;
    R3 = 5000;
    R10 = EMUCLK;
_wait:
    I4 = 0x1080;
    R0 = DM(0, I4);
    COMP(R0, R4);
    IF EQ JUMP _done;
    R2 = I6;
    I6 = I7;
    CJUMP _clk (DB);
    DM(I7, M7) = R2;
    DM(I7, M7) = PC;
    R0 = R0 - R10;
    COMPU(R0, R3);
    IF GT JUMP _done;
    JUMP _wait;
_done:
    IDLE;
    JUMP _done;
_clk:
    R0 = EMUCLK;
    I12 = DM(M7, I6);
    JUMP (M14, I12) (DB);
    NOP;
    RFRAME;
";

// TRLC-LINKS: REQ-SIM-020
#[test]
fn poll_loop_with_a_clock_timeout_is_not_skipped_past_it() {
    let elf = build(TIMEOUT);
    let mut a = Sharc::new(450_000_000);
    sharc::elf::load_elf(&mut a, &elf).unwrap();
    let mut b = a.clone();
    a.slow_only = true;
    b.no_skip = false;
    let mut bus = DmaBus::new(false, true);
    bus.start = 1_000_000_000_000; // the index never changes here
    let (mut ba, mut bb) = (bus.clone(), bus);
    let xa = a.run(&mut ba, 10_000_000, None);
    let xb = b.run(&mut bb, 10_000_000, None);
    assert_eq!(
        (xa.reason, xb.reason),
        (sharc::Stop::Idle, sharc::Stop::Idle)
    );
    assert_eq!(xa.cycles, xb.cycles);
    assert_eq!(format!("{:?}", a.core), format!("{:?}", b.core));
    // the timeout came after about 5000 cycles
    assert!((5_000..6_000).contains(&xa.cycles), "{}", xa.cycles);
}

// TRLC-LINKS: REQ-SIM-020
/// With a trace hook (the profiler) the core steps every instruction, and still skips the
/// poll passes (`Sharc::trace_skipped`): the profile (cycles per address and loop, folded call
/// stacks, idle) and the end state are exactly those of stepping every pass
/// (`SHARC_NO_SKIP`), with or without peripheral DMA events, in one run or in slices.
#[test]
fn traced_poll_loop_skips_with_the_same_profile() {
    use sharc::profile::Profiler;
    for (events, chunk) in [(true, None), (false, None), (true, Some(1_700_000))] {
        let bus = DmaBus::new(events, true);
        let mut a = load_prog(0);
        a.slow_only = false;
        a.no_skip = true;
        let mut b = a.clone();
        b.no_skip = false;
        untraced_skip_is_off(&b, &bus);
        let pa = Profiler::attach(&mut a, None, None);
        let pb = Profiler::attach(&mut b, None, None);
        let mut t = (a, b, bus.clone(), bus);
        run_tiers(&mut t, chunk);
        let ctx = format!("events {events} chunk {chunk:?} {:?}", t.1.stats);
        assert_same_end(&t, &ctx);
        assert_skipped_traced(&t, &ctx);
        assert_same_profile(&pa.lock().unwrap(), &pb.lock().unwrap(), &ctx);
    }
}

/// A trace hook that does not take skipped passes: nothing is skipped.
fn untraced_skip_is_off(b: &Sharc, bus: &DmaBus) {
    let mut c = b.clone();
    c.trace = Some(Box::new(|_: &sharc::TraceEvent| {}));
    let mut bc = bus.clone();
    c.run(&mut bc, 10_000_000, None);
    assert!(c.core.idle && c.stats.polled == 0, "{:?}", c.stats);
}

/// The stepping run (`a`) skipped nothing, the traced fast run (`b`) skipped most passes.
fn assert_skipped_traced((a, b, _, _): &Runs, ctx: &str) {
    assert!(a.core.idle, "{ctx}");
    assert_eq!(a.stats.polled, 0, "{ctx}");
    assert!(b.stats.polled * 2 > b.core.insns, "{ctx}");
    assert!(b.stats.step * 10 < a.stats.step, "{ctx}");
}

/// The same profile: cycles per address and loop, folded call stacks (with the callee's
/// frame), idle, interrupt entries and blocks.
fn assert_same_profile(pa: &sharc::profile::Profiler, pb: &sharc::profile::Profiler, ctx: &str) {
    assert_eq!(pa.per_pc, pb.per_pc, "{ctx}");
    assert_eq!(pa.per_loop, pb.per_loop, "{ctx}");
    assert_eq!(pa.folded, pb.folded, "{ctx}");
    assert_eq!(
        (pa.idle, pa.interrupt_entry, &pa.blocks),
        (pb.idle, pb.interrupt_entry, &pb.blocks),
        "{ctx}"
    );
    // the callee's frame is in the stacks
    assert!(
        pa.folded.keys().any(|k| k.matches(';').count() == 1),
        "{:?}",
        pa.folded
    );
}
