// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Instruction execution, the sequencer (branches, delay slots, loops, stacks), interrupts,
//! the core timer, and the run API (PGR ch. 4, 5, 6, 9).
//!
//! Model: one instruction is executed atomically. Every operand is read before any result is
//! written (PGR 2-6); results are committed in the precedence order DAG1/ureg > DAG2 > ALU >
//! multiplier > shifter. Pipeline effects visible to software are modelled explicitly: two delay
//! slots after (DB) branches with interrupts held off (PGR 4-22), one-instruction effect latency
//! of system registers (PGR A-31), arithmetic DO UNTIL termination tested on the status of the
//! instruction three before the loop end (PGR 4-53, 4-58), and interrupt recognition timing
//! (PGR 4-31). Cycle counts follow the stall rules of PGR 4-109..4-120 where modelled; see the
//! crate README for the list.

use crate::alu::Mode;
use crate::core::{
    Core, Delay, IsrFrame, LoopEntry, MemErr, Prefetch, PrefetchKind, RegW, Uv, Xfer,
};
use crate::float::Rnd;
use crate::mem::{self, CoreSide, MemWrite, SharcBus, Space, Width};
use crate::pe::{self, PeWrites};
use crate::regs::{astat as A, ivt, mode1 as M1, mode2 as M2, stky as S, sysctl as SC};
use crate::same_word::{self, Access, SameWord};
use sharc_isa::machine::Extra;
use sharc_isa::{Addr, Cond, Insn, Kind, Move, MoveReg, Op, Target, Ureg};
use sim_core::Ps;
use std::collections::{BTreeSet, HashMap};

#[path = "fast.rs"]
pub(crate) mod fast;
#[path = "plus/exec.rs"]
mod plus_exec;
#[path = "plus/exec_fetch.rs"]
mod plus_fetch;
#[path = "plus/exec_mem.rs"]
mod plus_mem;
#[path = "plus/exec_sys.rs"]
mod plus_sys;
#[path = "plus/exec_timing.rs"]
mod plus_timing;
use fast::{Block, BCACHE};
use plus_exec::{MoveOut, PlusMove};
use plus_timing::Ended;

/// Why a run stopped.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Stop {
    /// The cycle or time budget is used up.
    Budget,
    /// The core is idle and nothing is scheduled before the limit.
    Idle,
    /// A breakpoint address was reached (the instruction there has not executed).
    Breakpoint(u32),
    /// EMUIDLE executed with `Sharc::software_breakpoints` set.
    EmuIdle,
    /// The simulation cannot continue (fetch outside RAM, undefined opcode in strict mode).
    Halt(String),
}

/// Result of a run.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Exit {
    pub cycles: u64,
    pub reason: Stop,
}

/// Extra cycles of one instruction beyond its single issue cycle, by cause (PGR 4-109..4-120).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Cost {
    /// Taken branches, calls, returns (3 lost cycles, 1 with DB).
    pub branch: u32,
    /// DAG register load before address generation.
    pub dag: u32,
    /// MODE1/MODE2 writes, status stack push/pop.
    pub mode: u32,
    /// Loop set-up and exit, returns into loop ends, JUMP (LA).
    pub loops: u32,
    /// IOP register access waits.
    pub iop: u32,
    /// Data/control hazards: multiplier operands, float multiply then fixed operand, conditional
    /// branch after a compute, DM/PM block conflict.
    pub hazard: u32,
    /// External memory waits and internal block conflicts with DMA (`SharcBus::ext_wait`,
    /// `SharcBus::block_conflict`).
    pub mem: u32,
}

impl Cost {
    // TRLC-LINKS: REQ-SIM-002
    pub fn total(&self) -> u32 {
        self.branch + self.dag + self.mode + self.loops + self.iop + self.hazard + self.mem
    }
}

// ENGMODEL-LINKS: IF-TRACE
/// One traced event.
#[derive(Clone, Debug)]
pub enum TraceEvent {
    /// An instruction executed at `pc` (cycle count before it).
    Insn {
        pc: u32,
        word: u64,
        insn: Insn,
        cycle: u64,
    },
    /// The instruction at `pc` completed, taking `cycles` in total (1 + `cost`).
    Retired {
        pc: u32,
        cycles: u32,
        cost: Cost,
        loop_end: Option<u32>,
    },
    /// The core idled for `cycles` (no instruction executed).
    Idle { cycles: u64 },
    /// Interrupt `ivt` entered; `ret` was pushed.
    Interrupt { ivt: u8, ret: u32, cycle: u64 },
}

pub type TraceFn = Box<dyn FnMut(&TraceEvent) + Send>;

/// Poll passes fast-forwarded while a trace hook is attached (`Sharc::trace_skipped`): the
/// events of `pass` (one whole pass, as delivered to the trace hook just before; `Insn` and
/// `Retired` only) repeat `passes` more times, each pass `period` cycles after the one before
/// (the cycle stamps in `pass` are those of the recorded pass). A consumer that applies `pass`
/// `passes` times sees what stepping the passes would have delivered.
#[derive(Clone, Debug)]
pub struct Skipped {
    pub pass: Vec<TraceEvent>,
    pub passes: u64,
    pub period: u64,
}

pub type SkippedFn = Box<dyn FnMut(&Skipped) + Send>;

/// Reset kinds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ResetKind {
    /// Power-on/hardware reset: core registers to reset values.
    Hard,
    /// SYSCTL.SRST software reset (PLL and PMCTL unaffected, PGR A-45).
    Soft,
}

/// The SHARC: core state plus core-side services.
pub struct Sharc {
    pub core: Core,
    pub side: CoreSide,
    pub breakpoints: BTreeSet<u32>,
    /// Halt on undefined opcodes, accesses to unbacked internal memory and PGR loop rules with
    /// undefined hardware behaviour (`LoopRule::undefined`) instead of reporting them.
    pub strict: bool,
    pub trace: Option<TraceFn>,
    /// With `trace`: receives the poll passes skipped while tracing (the profiler sets both).
    /// Without it the core skips no pass while a trace hook is attached.
    pub trace_skipped: Option<SkippedFn>,
    cache: HashMap<(u64, bool), Option<Insn>, std::hash::BuildHasherDefault<WordHasher>>,
    dcache: Vec<Option<(u64, bool, Option<Insn>)>>,
    /// Predecoded instructions by PC for the fast tier (validated by the instruction word).
    pcache: Vec<Pre>,
    /// Predecoded blocks of the fast tier, direct-mapped by start PC.
    blocks: Vec<Option<Box<Block>>>,
    /// Disable the fast tiers (for differential testing).
    pub slow_only: bool,
    /// The SHARC+ state when the target switch selects a SHARC+ core (`set_cpu`); `None` for
    /// the ADSP-2146x.
    plus: Option<Box<crate::plus::PlusState>>,
    /// Enable the JIT tier.
    pub jit: bool,
    /// Print the tier statistics and the host time spent in `run` when the core is dropped
    /// (`SHARC_STATS`).
    pub stats_on_drop: bool,
    /// With `stats_on_drop`: fetch-block conflict stalls (`fetch_block_conflict`) by
    /// instruction address, to find the code that pays them.
    pub fb_stalls: Option<Box<HashMap<u32, u64>>>,
    /// Same-DAG loads executed (`LoopRule::SameDagLoad`, a warning), for harnesses to report.
    pub same_dag_loads: u64,
    /// The instructions whose DM and PM accesses met in one word, when they are watched
    /// (`Sharc::watch_same_word`).
    pub same_word: Option<Box<SameWord>>,
    /// Never fast-forward poll or delay loops (`SHARC_NO_SKIP`; for bisecting).
    pub no_skip: bool,
    /// State log for comparing tiers (`SHARC_RUNLOG`, see `RunLog`).
    runlog: Option<Box<RunLog>>,
    /// Instructions a loop body must have run in the block tier before the JIT compiles it
    /// (compiling costs about as much as interpreting this many; default 50 000).
    pub jit_promote_work: u64,
    /// Instructions executed per tier.
    pub stats: TierStats,
    /// Violations of the PGR's program-structure rules seen so far (see `LoopRule`); each
    /// distinct one is also reported once (`CoreSide::report`, stderr).
    pub violations: Vec<Violation>,
    /// The run stops with this: a violation of a rule whose hardware behaviour is undefined, in
    /// strict mode, or an EMUIDLE.
    halt: Option<Stop>,
    /// An emulator is attached: EMUIDLE stops the run. Else it is a NOP (PGR 8-6).
    pub software_breakpoints: bool,
    /// Loop bodies already checked: (top, end) -> the code generation and the addresses of
    /// the last three instructions.
    linted: HashMap<(u32, u32), (u64, [u32; 3])>,
    /// Immediate CALLs from the last three instructions of a counter loop whose return is
    /// pending: (PC stack depth after the call, call address, loop top, loop end).
    lr_watch: Vec<(u32, u32, u32, u32)>,
    /// `SHARC_JIT_PROF`: per-core profile of the slow paths, printed when the core is dropped.
    prof: Option<Box<Prof>>,
    /// The breakpoint set the cached blocks were built for.
    bp_seen: BTreeSet<u32>,
    /// Poll-loop detection: the last visit of each recent peripheral read point (at most
    /// `POLL_READS`), and the last backward branch target.
    poll: Vec<PollMark>,
    poll_br: Option<PollMark>,
    /// Peripheral reads seen by `poll_check`, and the cycle up to which each of the last
    /// `POLL_READS` of them stays stable (`SharcBus::iop_stable_until`), by `poll_reads % POLL_READS`.
    poll_reads: u64,
    poll_stable: [Option<u64>; POLL_READS],
    /// Bumped by whatever can make a pass differ from the next without a trace in the core
    /// state or the access counters: bus events processed, memory waits or block conflicts,
    /// IOP stalls. Poll marks of an older epoch never match.
    poll_epoch: u64,
    /// Instructions that read a time-counting register (`reads_clock`) so far.
    clock_reads: u64,
    /// The external fetch the block tier was refused, by address and cycle: the bus is not asked
    /// again for it.
    fetch_refused: Option<(u32, u64)>,
    /// JIT compiler and code memory (created on first use).
    jitc: Option<Box<crate::jit::Jit>>,
    /// The latest trace events (while a trace hook is attached), for `Sharc::trace_skipped`:
    /// `journal[0]` is event number `jbase`.
    journal: std::collections::VecDeque<TraceEvent>,
    jbase: u64,
    /// Stall cycles of the instruction being executed, by cause.
    cost: Cost,
}

impl Clone for Sharc {
    // TRLC-LINKS: REQ-SIM-002
    fn clone(&self) -> Self {
        Sharc {
            core: self.core.clone(),
            side: self.side.clone(),
            breakpoints: self.breakpoints.clone(),
            strict: self.strict,
            trace: None,
            trace_skipped: None,
            cache: HashMap::default(),
            dcache: vec![None; DCACHE],
            pcache: vec![Pre::EMPTY; PCACHE],
            blocks: vec![None; BCACHE],
            slow_only: self.slow_only,
            plus: self.plus.clone(),
            jit: self.jit,
            stats_on_drop: false,
            fb_stalls: None,
            same_dag_loads: self.same_dag_loads,
            same_word: self.same_word.clone(),
            no_skip: self.no_skip,
            runlog: None,
            jit_promote_work: self.jit_promote_work,
            prof: None,
            violations: self.violations.clone(),
            halt: None,
            software_breakpoints: self.software_breakpoints,
            linted: HashMap::default(),
            lr_watch: Vec::new(),
            stats: TierStats::default(),
            bp_seen: BTreeSet::new(),
            poll: Vec::new(),
            poll_br: None,
            poll_reads: 0,
            poll_stable: [None; POLL_READS],
            poll_epoch: 0,
            clock_reads: 0,
            fetch_refused: None,
            jitc: None,
            journal: Default::default(),
            jbase: 0,
            cost: Cost::default(),
        }
    }
}

impl std::fmt::Debug for Sharc {
    // TRLC-LINKS: REQ-SIM-002
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Sharc")
            .field("pc", &format_args!("{:#x}", self.core.pc))
            .finish()
    }
}

const DCACHE: usize = 1 << 14;
const PCACHE: usize = 1 << 16;

/// Peripheral reads one pass of a skipped poll loop may make.
const POLL_READS: usize = 4;

/// Trace events kept for `Sharc::trace_skipped` (a skipped pass while tracing has at most half
/// as many instructions).
const JOURNAL: usize = 1 << 13;

// TRLC-LINKS: REQ-SIM-002
/// Whether `i` reads a core register that advances with time (`Core::counts_time`): a loop
/// that does may leave by a timeout, so it never repeats exactly. (Peripheral registers that
/// advance with time are unstable by `SharcBus::iop_stable_until`.)
fn reads_clock(i: &Insn) -> bool {
    let t = Core::counts_time;
    let mv =
        i.mv.iter()
            .flatten()
            .any(|m| m.write && matches!(m.reg, MoveReg::Reg(u) if t(u)));
    mv || matches!(i.kind, Kind::UregMove { src, .. } if t(src))
}

// TRLC-LINKS: REQ-SIM-002
/// Slot of the `n`-th peripheral read in `Sharc::poll_stable`.
// the remainder is below POLL_READS: no truncation
#[allow(clippy::cast_possible_truncation)]
fn poll_slot(n: u64) -> usize {
    (n % POLL_READS as u64) as usize
}

/// State at a peripheral read of a possible poll loop.
#[derive(Clone, Debug)]
struct PollMark {
    pc: u32,
    addr: u32,
    /// `Sharc::poll_reads` and `Sharc::poll_epoch` then.
    reads: u64,
    epoch: u64,
    clock_reads: u64,
    /// The core state with the running counters cleared (shared: a mark is kept and
    /// returned at once, see `poll_swap`, and a copy of the core is not small). None: the pass
    /// that ended here could not repeat (`quiet_poll_pass`), so nothing is compared with this
    /// visit; a loop that starts here is skipped one pass later.
    core: Option<std::sync::Arc<Core>>,
    cycles: u64,
    insns: u64,
    iop_reads: u64,
    iop_writes: u64,
    mem_writes: u64,
    ext: u64,
    irptl: u32,
    lirptl: u32,
    /// JIT instructions so far (compiled code is not counted in the access counters).
    jit: u64,
    /// Trace events delivered so far (`Sharc::jbase` + journal length).
    jpos: u64,
}

// TRLC-LINKS: REQ-SIM-002
/// Whether the pass from mark `p` to mark `now` repeats: the same point, epoch and clock
/// reads, no bus access or memory change but the pass's own stable reads (all seen here, none
/// by single steps), no JIT instruction and no interrupt latched in between.
fn same_poll_pass(p: &PollMark, now: &PollMark, iop: bool) -> bool {
    p.epoch == now.epoch && quiet_poll_pass(p, now, iop)
}

// TRLC-LINKS: REQ-SIM-002
/// `same_poll_pass` but for what happened around the core in between (the epoch: a bus event, a
/// memory wait): the pass did nothing itself that keeps it from repeating.
fn quiet_poll_pass(p: &PollMark, now: &PollMark, iop: bool) -> bool {
    let marks = |m: &PollMark| {
        (
            m.pc,
            m.addr,
            m.clock_reads,
            m.jit,
            m.iop_writes,
            m.mem_writes,
            m.ext,
            m.irptl,
            m.lirptl,
        )
    };
    if marks(p) != marks(now) || now.cycles <= p.cycles {
        return false;
    }
    let reads = now.reads - p.reads;
    let reads_ok = now.iop_reads - p.iop_reads == reads && reads <= POLL_READS as u64;
    reads_ok && (iop || reads == 0)
}

// TRLC-LINKS: REQ-SIM-002
/// The registers (Rn, Rm) of an unconditional `Rn = Rn - Rm` (Rm another register) with no
/// data move.
fn countdown_sub(i1: Insn) -> Option<(u8, u8)> {
    use sharc_isa::compute::{AluOp, Compute};
    let (true, [None, None], Kind::Plain) = (i1.cond.is_true(), i1.mv, i1.kind) else {
        return None;
    };
    let c = match i1.op {
        Op::Compute(c) => c,
        Op::Short(sc) => sc.to_compute(),
        _ => return None,
    };
    match c {
        Compute::Alu {
            op: AluOp::Sub,
            rn,
            rx,
            ry,
        } if rn == rx && rn != ry => Some((rn, ry)),
        _ => None,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Why the core state itself keeps the fast tiers out: a delay slot, idle, a pending
/// interrupt, effect latency, MODE1 still to apply or a prefetch.
fn core_unquiet(c: &Core) -> Option<&'static str> {
    Some(if c.delay.is_some() {
        "delay slot"
    } else if c.idle {
        "idle"
    } else if c.pending_irq.is_some() {
        "pending interrupt"
    } else if !c.latent.is_empty() {
        "effect latency"
    } else if c.mode1 != c.applied_mode1 {
        "MODE1 alternates"
    } else if !c.prefetch.is_empty() {
        "prefetch"
    } else {
        return None;
    })
}

/// The state of one fast-tier run (`Sharc::turbo`): its cycle limit, whether it executed an
/// instruction, the peripheral reads seen, and what it started with (latched interrupts,
/// peripheral writes, breakpoints set).
struct TurboRun {
    limit: u64,
    ran: bool,
    reads0: u64,
    irptl0: u32,
    lirptl0: u32,
    iop0: u64,
    any_bp: bool,
}

/// A general-path instruction that executed at `pc` in `cycles` issue cycles (`branch`: a
/// branch instruction).
#[derive(Clone, Copy, Debug)]
struct Executed {
    pc: u32,
    cycles: u32,
    branch: bool,
}

/// Where a poll check runs: after the instruction at `pc` read a peripheral register (`iop`),
/// or at the target `pc` of a backward branch; skips end at cycle `limit` at the latest.
#[derive(Clone, Copy, Debug)]
struct PollAt {
    pc: u32,
    limit: u64,
    iop: bool,
}

/// Poll passes to skip: `k` passes of `period` cycles and `per_insns` instructions, the
/// delay-loop register and its decrement (`count`) and, with a trace hook, the pass's events.
struct PollSkip {
    k: u64,
    period: u64,
    per_insns: u64,
    count: Option<(usize, u32)>,
    pass: Option<Vec<TraceEvent>>,
}

/// Instructions executed by each tier.
#[derive(Clone, Copy, Debug, Default)]
pub struct TierStats {
    /// Predecoded blocks.
    pub block: u64,
    /// Compiled blocks.
    pub jit: u64,
    /// The general path inside the fast loop.
    pub general: u64,
    /// Single steps (`step_one`): interrupts entries excluded; of these, from external memory.
    pub step: u64,
    pub step_ext: u64,
    /// Instructions skipped by poll-loop fast-forward.
    pub polled: u64,
    /// Host time spent in `run` (with `Sharc::stats_on_drop` only), nanoseconds.
    pub host_ns: u64,
}

/// A predecoded instruction of the fast tier.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Pre {
    pc: u32,
    word: u64,
    visa: bool,
    insn: Option<Insn>,
    size: u32,
}

impl Pre {
    const EMPTY: Pre = Pre {
        pc: u32::MAX,
        word: 0,
        visa: false,
        insn: None,
        size: 1,
    };
}

/// Multiplicative hasher for instruction words (the default SipHash dominates small lookups).
#[derive(Debug, Default)]
pub struct WordHasher(u64);

impl std::hash::Hasher for WordHasher {
    // TRLC-LINKS: REQ-SIM-002
    fn finish(&self) -> u64 {
        self.0
    }
    // TRLC-LINKS: REQ-SIM-002
    fn write(&mut self, b: &[u8]) {
        for &x in b {
            self.0 = (self.0.rotate_left(5) ^ x as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    fn write_u64(&mut self, v: u64) {
        self.0 = (self.0.rotate_left(5) ^ v).wrapping_mul(0x9E37_79B9_7F4A_7C15);
    }
    // TRLC-LINKS: REQ-SIM-002
    fn write_u8(&mut self, v: u8) {
        self.0 = (self.0.rotate_left(5) ^ v as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15);
    }
}

/// Snapshot of the full state (registers, memory, time), for save/restore.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Snapshot {
    pub core: Core,
    pub side: CoreSide,
}

impl Default for RegW {
    // TRLC-LINKS: REQ-SIM-002
    fn default() -> Self {
        RegW {
            reg: Ureg(0),
            val: Uv::W32(0),
        }
    }
}

/// A fixed-capacity list (no allocation on the instruction path).
#[derive(Clone, Copy, Debug)]
struct Small<T: Copy + Default, const N: usize> {
    a: [T; N],
    n: usize,
}

impl<T: Copy + Default, const N: usize> Small<T, N> {
    // TRLC-LINKS: REQ-SIM-002
    fn new() -> Self {
        Small {
            a: [T::default(); N],
            n: 0,
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    fn push(&mut self, v: T) {
        self.a[self.n] = v;
        self.n += 1;
    }
    // TRLC-LINKS: REQ-SIM-002
    fn iter(&self) -> std::slice::Iter<'_, T> {
        self.a[..self.n].iter()
    }
}

/// Flow decision of one instruction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Flow {
    Seq,
    /// Non-delayed transfer to an address.
    Jump(u32),
}

/// The status a condition code is evaluated on: ASTAT of one PE, the FLAG inputs, the loop
/// counter CURLCNTR and MODE1.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CondState {
    pub astat: u32,
    pub flags: u32,
    pub curlcntr: u32,
    pub mode1: u32,
}

// TRLC-LINKS: REQ-SIM-002
/// Evaluate a condition code on given status (PGR table 4-37 and footnotes on 4-93),
/// defaulting condition 14 to `SF` (ADSP-214xx).
pub fn cond_on(c: Cond, st: CondState) -> bool {
    cond_on_chip(c, st, sharc_chip::Cond14::BitFifoSf)
}

// TRLC-LINKS: REQ-SIM-002
/// Evaluate a condition code using the chip's condition-14 rule (`sharc_chip::Cond14`).
pub fn cond_on_chip(c: Cond, st: CondState, cond14: sharc_chip::Cond14) -> bool {
    match c.0 & 31 {
        14 => cond14_val(st, cond14),
        30 => !cond14_val(st, cond14),
        15 => st.curlcntr != 1, // NOT LCE
        31 => true,
        n @ 0..=13 => base_cond(n, st),
        n => !base_cond(n - 16, st),
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Condition code 14 per chip (PGR table 10-4 footnote 1).
fn cond14_val(st: CondState, cond14: sharc_chip::Cond14) -> bool {
    match cond14 {
        sharc_chip::Cond14::BitFifoSf => st.astat & A::SF != 0,
        sharc_chip::Cond14::BusMaster => true,
        sharc_chip::Cond14::Unavailable => false,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Whether `insn` is supported by `spec`'s ISA and condition-code table (PGR tables 1-2, 3-9,
/// 10-4). Enforced here so chip restrictions hold regardless of the sibling `sharc-isa` version.
pub(crate) fn chip_accepts_insn(spec: &sharc_chip::ChipSpec, insn: &Insn) -> bool {
    if !spec.isa.has_modify_to && matches!(insn.kind, Kind::Modify { is, id, .. } if is != id) {
        return false;
    }
    if !spec.isa.has_bit_fifo && uses_bit_fifo(&insn.op) {
        return false;
    }
    let uses14 = |c: Cond| matches!(c.0, 14 | 30);
    let in_term = matches!(insn.kind, Kind::Do { term, .. } if uses14(term));
    !(spec.isa.cond14 == sharc_chip::Cond14::Unavailable && (uses14(insn.cond) || in_term))
}

// TRLC-LINKS: REQ-SIM-002
/// Whether `op` is one of the shifter bit-FIFO operations (PGR 3-27, table 3-9).
fn uses_bit_fifo(op: &Op) -> bool {
    use sharc_isa::compute::{Compute, ShiftImm, ShiftOp};
    let s = match *op {
        Op::Compute(Compute::Shift { op, .. }) => op,
        Op::ShiftImm(ShiftImm::Op { op, .. }) => op,
        _ => return false,
    };
    matches!(
        s,
        ShiftOp::Bitdep
            | ShiftOp::Bitext
            | ShiftOp::BitextNu
            | ShiftOp::BffwrpSet
            | ShiftOp::BffwrpGet
    )
}

/// The ASTAT bit each of the codes 0-14 tests (0: codes LT, LE and FLAGn_IN, which are not
/// a single bit).
const COND_BIT: [u32; 15] = [
    A::AZ,
    0,
    0,
    A::AC,
    A::AV,
    A::MV,
    A::MN,
    A::SV,
    A::SZ,
    0,
    0,
    0,
    0,
    A::BTF,
    // code 14: SF on ADSP-214xx (bit FIFO); BM on bus-master parts (open question #cond14)
    A::SF,
];

// TRLC-LINKS: REQ-SIM-002
/// A condition code 0-14 (16-30 are their negations).
fn base_cond(code: u8, st: CondState) -> bool {
    match code {
        1 => lt_le(st).0,
        2 => lt_le(st).1,
        9..=12 => st.flags >> (2 * (code - 9) as u32) & 1 != 0,
        _ => st.astat & COND_BIT[code as usize] != 0,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// LT and LE: fixed-point uses AN xor AV unless ALUSAT (PGR 4-93 footnote 2); a float -0 is
/// not less than zero.
fn lt_le(st: CondState) -> (bool, bool) {
    let b = |m: u32| st.astat & m != 0;
    let (az, an, af) = (b(A::AZ), b(A::AN), b(A::AF));
    let fixneg = fixed_negative(st);
    let fneg = af && an;
    (fixneg || (fneg && !az), fixneg || fneg || az)
}

// TRLC-LINKS: REQ-SIM-002
/// A fixed-point result below zero: AN, inverted by an overflow unless ALUSAT.
fn fixed_negative(st: CondState) -> bool {
    let b = |m: u32| st.astat & m != 0;
    let alusat = st.mode1 & M1::ALUSAT != 0;
    !b(A::AF) && (b(A::AN) ^ (b(A::AV) && !alusat))
}

/// What a run may use: from cycle `start`, at most `max_cycles` cycles and not past time
/// `until`.
#[derive(Clone, Copy, Debug)]
struct RunBudget {
    start: u64,
    max_cycles: u64,
    until: Option<Ps>,
}

/// Binary state log of one core for comparing the tiers on a whole program
/// (`SHARC_RUNLOG=prefix`: file `prefix.N` for the N-th core created; `tools/sharc-runlog-diff`
/// compares two). A record per `run` return, and inside the cycle window
/// `SHARC_RUNLOG_FINE=from-to` also per instruction (reference), per block and per general-path
/// instruction (fast tiers). Record: cycles u64, instructions u64, PC u32, kind u8, state hash
/// u64, little-endian (29 bytes). With `SHARC_RUNLOG_FULL=cycles` every `run` return that enters
/// another span of that many cycles also writes a record with the hash of the whole core state
/// and internal memory (`full_hash`), for comparing two builds.
pub struct RunLog {
    w: std::io::BufWriter<std::fs::File>,
    fine: (u64, u64),
    /// The cycles between two `RunLog::FULL` records (0: none), and the span of the last one.
    full: u64,
    span: u64,
}

impl RunLog {
    pub const RUN: u8 = 0;
    pub const STEP: u8 = 1;
    pub const BLOCK: u8 = 2;
    pub const GENERAL: u8 = 3;
    pub const FULL: u8 = 4;
    pub const RECORD: usize = 29;

    // TRLC-LINKS: REQ-SIM-002
    fn from_env() -> Option<Box<RunLog>> {
        static NEXT: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
        let prefix = std::env::var("SHARC_RUNLOG").ok()?;
        let n = NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let path = format!("{prefix}.{n}");
        let f = std::fs::File::create(&path)
            .map_err(|e| eprintln!("sharc: run log {path}: {e}"))
            .ok()?;
        let fine = std::env::var("SHARC_RUNLOG_FINE")
            .ok()
            .and_then(|s| {
                let (a, b) = s.split_once('-')?;
                Some((a.parse().ok()?, b.parse().ok()?))
            })
            .unwrap_or((0, 0));
        let full = std::env::var("SHARC_RUNLOG_FULL").ok();
        Some(Box::new(RunLog {
            w: std::io::BufWriter::new(f),
            fine,
            full: full.and_then(|s| s.parse().ok()).unwrap_or(0),
            span: 0,
        }))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Whether a `RunLog::FULL` record is due at `cycles`.
    fn full_due(&mut self, cycles: u64) -> bool {
        let span = cycles.checked_div(self.full).unwrap_or(0);
        std::mem::replace(&mut self.span, span) != span
    }

    // TRLC-LINKS: REQ-SIM-002
    fn write(&mut self, r: &RunRecord) {
        use std::io::Write;
        let mut b = [0u8; Self::RECORD];
        b[0..8].copy_from_slice(&r.cycles.to_le_bytes());
        b[8..16].copy_from_slice(&r.insns.to_le_bytes());
        b[16..20].copy_from_slice(&r.pc.to_le_bytes());
        b[20] = r.kind;
        b[21..29].copy_from_slice(&r.hash.to_le_bytes());
        let _ = self.w.write_all(&b);
    }
}

/// One record of the run log.
struct RunRecord {
    cycles: u64,
    insns: u64,
    pc: u32,
    kind: u8,
    hash: u64,
}

impl std::fmt::Debug for RunLog {
    // TRLC-LINKS: REQ-SIM-002
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RunLog").field("fine", &self.fine).finish()
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Hash of the architectural core state (registers, sequencer stacks, modes, interrupts,
/// delay slots and effect latencies; not memory): equal states hash equal in every tier.
pub fn state_hash(c: &Core) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    for p in &c.pe {
        p.r.hash(&mut h);
        p.mr.hash(&mut h);
        p.astat.hash(&mut h);
        p.stky.hash(&mut h);
    }
    let d = &c.dag;
    (d.i, d.m, d.l, d.b).hash(&mut h);
    (
        c.pc, c.mode1, c.mode2, c.irptl, c.imask, c.lirptl, c.lcntr, c.ustat, c.px,
    )
        .hash(&mut h);
    c.pcstk[..(c.pcstkp as usize).min(c.pcstk.len())].hash(&mut h);
    for l in &c.loops[..c.lsp.min(c.loops.len())] {
        (l.laddr, l.count).hash(&mut h);
    }
    (c.ssp, c.idle, c.latent.len()).hash(&mut h);
    c.delay.map(|d| (d.slots, d.target)).hash(&mut h);
    h.finish()
}

/// Hashes the text written to it.
struct TextHash(std::collections::hash_map::DefaultHasher);

impl std::fmt::Write for TextHash {
    // TRLC-LINKS: REQ-SIM-002
    fn write_str(&mut self, s: &str) -> std::fmt::Result {
        std::hash::Hasher::write(&mut self.0, s.as_bytes());
        Ok(())
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Hash of everything `state_hash` leaves out as well: every field of the core (instruction
/// cache, hazard sources, condition history, clock, timer) and the internal memory. Equal in
/// every tier and in every build that simulates the same.
pub fn full_hash(s: &Sharc) -> u64 {
    use std::fmt::Write;
    use std::hash::Hasher;
    let mut h = TextHash(Default::default());
    let _ = write!(h, "{:?}", s.core);
    s.side.mem.hash_contents(&mut h.0);
    h.0.finish()
}

/// A program-structure rule of the PGR (hardware loops, chapter 4).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum LoopRule {
    /// A JUMP or CALL among the last three instructions of a loop (PGR 4-55; an immediate CALL
    /// is allowed there except in one-instruction and one-pass two-instruction loops, 4-74).
    BranchAtEnd,
    /// Nested loops ending at the same address (PGR 4-70).
    SharedEnd,
    /// An arithmetic outer loop ending less than two addresses after an inner loop (PGR 4-70).
    OuterArithEnd,
    /// IDLE or EMUIDLE at a place the PGR excludes (PGR 4-56).
    IdlePlacement,
    /// CURLCNTR loaded from memory at e-4 of a counter loop (PGR 4-56).
    CurlcntrLoad,
    /// IF NOT LCE right after a write to CURLCNTR (PGR 4-56).
    NotLceAfterCurlcntr,
    /// A VISA loop whose last four instructions are not all 48-bit (PGR 4-54).
    VisaEnd,
    /// JUMP (LA) out of an inner loop to the last instruction of an arithmetic outer loop
    /// (PGR 4-70).
    LaToOuterEnd,
    /// PUSH/POP of the loop or PC stack, or a write to PCSTK, PCSTKP or LADDR, inside a loop
    /// body (PGR 4-56, 4-75: "may adversely affect" the loop).
    LoopResource,
    /// A store of a DAG register (I, M, L, B) through an index register of its own DAG
    /// (PGR 9-13 type 3, 9-56 type 15, 6-17 "DAG Instruction Restrictions").
    SameDagStore,
    /// A load into the index register the move post-modifies (`I0 = DM(I0, M1)`): the load and
    /// the write-back conflict (PGR 9-13, 6-17).
    SameDagPostLoad,
    /// Any other load of a DAG register through an index register of its own DAG (PGR 9-13,
    /// 9-56), a pre-modify load for example: a warning, not an error, counted in
    /// `Sharc::same_dag_loads`.
    SameDagLoad,
    /// An immediate CALL among the last three instructions of a counter loop returned without
    /// RTS (LR): the hardware decrements the loop counter twice (PGR 4-74); not modelled.
    CallWithoutLr,
    /// A jump without (LA) from inside a loop to outside it, or JUMP (LA) with no loop or to
    /// inside the loop (PGR 9-xx type 8: "use (LA) if the jump transfers execution outside of
    /// a loop"). The loop stays on the stacks: defined, but almost always a program error.
    LoopAbort,
    /// A change of flow, IDLE, DO or IF NOT LCE among the last eleven instructions of a SHARC+
    /// loop whose DO has the F1-active mode bit `(F)` (PRM 4-37: such loops are not safe to
    /// run F1-active).
    F1LoopFlow,
}

impl LoopRule {
    // TRLC-LINKS: REQ-SIM-002
    /// Hardware behaviour is undefined (an error in strict mode), not just suspicious.
    pub fn undefined(self) -> bool {
        !matches!(
            self,
            LoopRule::LoopAbort | LoopRule::LoopResource | LoopRule::SameDagLoad
        )
    }
    // TRLC-LINKS: REQ-SIM-002
    fn text(self) -> &'static str {
        LOOP_RULE_TEXT[self as usize]
    }
}

/// The message of each `LoopRule`, in declaration order.
const LOOP_RULE_TEXT: [&str; 15] = [
    "branch among the last three instructions of a loop (PGR 4-55)",
    "nested loops share an end address (PGR 4-70)",
    "arithmetic outer loop ends less than two addresses after the inner loop (PGR 4-70)",
    "IDLE/EMUIDLE where a loop does not allow it (PGR 4-56)",
    "CURLCNTR loaded from memory at e-4 of a counter loop (PGR 4-56)",
    "IF NOT LCE right after a CURLCNTR write (PGR 4-56)",
    "VISA loop with a short instruction among its last four (PGR 4-54)",
    "JUMP (LA) to the last instruction of an arithmetic outer loop (PGR 4-70)",
    "loop or PC stack manipulated inside a loop body (PGR 4-56, 4-75)",
    "store of a DAG register through an index register of its own DAG (PGR 9-13, 9-56, 6-17)",
    "load into the index register its move post-modifies (PGR 9-13, 6-17)",
    "load of a DAG register through an index register of its own DAG (PGR 9-13, 9-56)",
    "CALL in the last three instructions of a counter loop returned without RTS (LR) \
     (PGR 4-74: the counter decrements twice; not modelled)",
    "loop left or (LA) used against the PGR's loop-abort rule (PGR type 8)",
    "change of flow, IDLE, DO or IF NOT LCE among the last eleven instructions of an F1-active \
     loop (PRM 4-37)",
];

/// One violation: the rule, the offending instruction and the loop (top, end).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Violation {
    pub rule: LoopRule,
    pub pc: u32,
    pub top: u32,
    pub end: u32,
}

/// Slow-path profile of one core (`SHARC_JIT_PROF`).
#[derive(Default, Debug)]
struct Prof {
    /// Instructions the fast loop ran on the general path, by normalised form.
    general: HashMap<String, u64>,
    /// Single steps outside the fast tier, by reason.
    step: HashMap<String, u64>,
}

// TRLC-LINKS: REQ-SIM-002
/// An instruction's text with register numbers and constants normalised (`R6 = DM(I4, M5)`
/// becomes `Rn = DM(In, Mn)`), prefixed by its kind.
fn prof_key(insn: &Insn) -> String {
    let t = format!("{insn}");
    let mut out = String::new();
    let mut tok = String::new();
    let flush = |tok: &mut String, out: &mut String| {
        if tok.is_empty() {
            return;
        }
        let b = tok.as_bytes();
        let regs = ["R", "F", "I", "M", "B", "L", "S"];
        if b[0].is_ascii_digit() {
            out.push('#');
        } else if regs.iter().any(|p| {
            tok.len() > p.len()
                && tok.starts_with(p)
                && tok[p.len()..].bytes().all(|c| c.is_ascii_digit())
        }) {
            out.push_str(&tok[..1]);
            out.push('n');
        } else {
            out.push_str(tok);
        }
        tok.clear();
    };
    for ch in t.chars() {
        if ch.is_ascii_alphanumeric() || ch == '_' {
            tok.push(ch);
        } else {
            flush(&mut tok, &mut out);
            out.push(ch);
        }
    }
    flush(&mut tok, &mut out);
    let kind = format!("{:?}", insn.kind);
    let kind: String = kind.chars().take_while(|c| c.is_alphanumeric()).collect();
    format!("[{kind}] {out}")
}

impl Drop for Sharc {
    // TRLC-LINKS: REQ-SIM-002
    fn drop(&mut self) {
        if let Some(p) = self.prof.take() {
            print_prof(&p);
        }
        if self.stats_on_drop {
            self.print_stats();
        }
        if let Some(w) = &self.same_word {
            eprintln!("sharc: {}", w.summary());
        }
    }
}

// TRLC-LINKS: REQ-SIM-002
/// The slow-path profile on stderr (`SHARC_JIT_PROF`).
fn print_prof(p: &Prof) {
    for (title, m) in [
        ("general-path instructions", &p.general),
        ("single steps", &p.step),
    ] {
        let mut v: Vec<_> = m.iter().collect();
        v.sort_by_key(|x| std::cmp::Reverse(*x.1));
        let total: u64 = m.values().sum();
        eprintln!("sharc profile: {title}, {total} in all (top 40):");
        for (k, n) in v.iter().take(40) {
            eprintln!("  {n:>12}  {k}");
        }
    }
}

impl Sharc {
    // TRLC-LINKS: REQ-SIM-002
    /// The run statistics on stderr (`stats_on_drop`).
    fn print_stats(&self) {
        let s = &self.stats;
        let t = s.host_ns as f64 * 1e-9;
        eprintln!(
            "sharc stats: {} instructions, {} cycles, {:.2} s in run: {:.1} MIPS; {s:?}",
            self.core.insns,
            self.side.cycles,
            t,
            self.core.insns as f64 / t.max(1e-9) * 1e-6
        );
        if let Some(m) = &self.fb_stalls {
            print_fb_stalls(m);
        }
    }
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-010
/// The fetch-block conflict stalls by instruction address, most first.
fn print_fb_stalls(m: &HashMap<u32, u64>) {
    let total: u64 = m.values().sum();
    let mut v: Vec<_> = m.iter().collect();
    v.sort_by_key(|x| std::cmp::Reverse(*x.1));
    eprintln!(
        "sharc stats: {total} fetch-block conflict stalls (DM access to the code's \
         block, PGR 4-110) at {} instructions; top:",
        m.len()
    );
    for (pc, n) in v.iter().take(30) {
        eprintln!("  {pc:#08x} {n:>12}");
    }
}

impl Default for Sharc {
    // TRLC-LINKS: REQ-SIM-002
    fn default() -> Self {
        Sharc::new(450_000_000)
    }
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-010
impl Sharc {
    // TRLC-LINKS: REQ-SIM-002
    pub fn new(cclk_hz: u64) -> Sharc {
        let mut s = Sharc {
            core: Core::default(),
            side: CoreSide::new(sim_core::clock::Clock::new(cclk_hz)),
            breakpoints: BTreeSet::new(),
            strict: false,
            trace: None,
            trace_skipped: None,
            cache: HashMap::default(),
            dcache: vec![None; DCACHE],
            pcache: vec![Pre::EMPTY; PCACHE],
            blocks: vec![None; BCACHE],
            slow_only: std::env::var_os("SHARC_SLOW").is_some(),
            plus: None,
            jit: std::env::var_os("SHARC_JIT").is_some(),
            stats_on_drop: std::env::var_os("SHARC_STATS").is_some(),
            fb_stalls: std::env::var_os("SHARC_STATS").map(|_| Box::default()),
            same_dag_loads: 0,
            same_word: std::env::var_os("SHARC_SAME_WORD").map(|_| Box::default()),
            no_skip: std::env::var_os("SHARC_NO_SKIP").is_some(),
            runlog: RunLog::from_env(),
            prof: std::env::var_os("SHARC_JIT_PROF").map(|_| Box::default()),
            violations: Vec::new(),
            halt: None,
            software_breakpoints: false,
            linted: HashMap::default(),
            lr_watch: Vec::new(),
            jit_promote_work: 50_000,
            stats: TierStats::default(),
            bp_seen: BTreeSet::new(),
            poll: Vec::new(),
            poll_br: None,
            poll_reads: 0,
            poll_stable: [None; POLL_READS],
            poll_epoch: 0,
            clock_reads: 0,
            fetch_refused: None,
            jitc: None,
            journal: Default::default(),
            jbase: 0,
            cost: Cost::default(),
        };
        s.reset(ResetKind::Hard);
        s
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Reset the core (memory is kept). The PC is set to the reset vector of the IVT selected
    /// by SYSCTL.IIVT (cleared by reset: ROM 0x80004); a boot peripheral then calls
    /// [`CoreSide::boot_idle`] (HWR 24-25).
    pub fn reset(&mut self, kind: ResetKind) {
        let _ = kind;
        self.core.reset();
        self.side.sysctl = self.core.sysctl;
        // the FLAG pin levels belong to the pins, not the core: a reset keeps them
        let flag_in = self.side.irq.flag_in;
        self.side.irq = Default::default();
        self.side.irq.irq_pin_high = [true; 3];
        self.side.irq.flag_in = flag_in;
        self.core.pc = self.core.ivt_base() + 4 * ivt::RSTI as u32;
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Drop all predecoded and compiled code (it is also revalidated on use; this frees it).
    pub fn flush_code(&mut self) {
        self.blocks.iter_mut().for_each(|b| *b = None);
        self.pcache.iter_mut().for_each(|p| *p = Pre::EMPTY);
    }

    // TRLC-LINKS: REQ-SIM-020
    pub fn snapshot(&self) -> Snapshot {
        Snapshot {
            core: self.core.clone(),
            side: self.side.clone(),
        }
    }
    // TRLC-LINKS: REQ-SIM-020
    pub fn restore(&mut self, s: &Snapshot) {
        let chip = self.core.chip;
        self.core = s.core.clone();
        self.core.chip = chip;
        self.side = s.side.clone();
        self.side.mem.chip = chip;
        self.flush_code();
    }

    // ------------------------------------------------------------------ loading

    // TRLC-LINKS: REQ-SIM-002
    /// Write 48-bit instruction words at a normal-word address (internal memory).
    pub fn load_pm48(&mut self, addr: u32, words: &[u64]) -> Result<(), mem::Fault> {
        for (k, &w) in words.iter().enumerate() {
            self.side.mem.write(addr + k as u32, Width::W48, w)?;
        }
        Ok(())
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Write 32-bit data words at normal-word addresses.
    pub fn write_dm32(&mut self, addr: u32, words: &[u32]) -> Result<(), mem::Fault> {
        for (k, &w) in words.iter().enumerate() {
            self.side.mem.write(addr + k as u32, Width::W32, w as u64)?;
        }
        Ok(())
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn read_dm32(&self, addr: u32) -> Option<u32> {
        self.side.mem.read(addr, Width::W32).ok().map(|v| v as u32)
    }

    // ------------------------------------------------------------------ registers (debug)

    // TRLC-LINKS: REQ-SIM-002
    /// Read a universal register as a 32-bit value (data registers: fixed-point field).
    pub fn reg(&self, u: Ureg) -> u32 {
        self.core.ureg_read(u, &self.side, self.core.pc).to_w32()
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Read a data register's 40 bits (`pe` 0 = R, 1 = S).
    pub fn r40(&self, pe: usize, n: usize) -> u64 {
        self.core.pe[pe].r[n]
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Write a universal register from a debugger.
    pub fn set_reg(&mut self, u: Ureg, v: u32) {
        let mut bus = mem::NullBus;
        self.core.ureg_write(
            RegW {
                reg: u,
                val: Uv::W32(v),
            },
            &mut self.side,
            &mut bus,
        );
    }

    // ------------------------------------------------------------------ run

    // TRLC-LINKS: REQ-SIM-002
    /// Run until `max_cycles` have elapsed, time `until` is reached, a breakpoint is hit, or the
    /// core idles with nothing scheduled. Peripheral events are processed between instructions
    /// whenever their time has come (no more than one instruction late).
    pub fn run(&mut self, bus: &mut dyn SharcBus, max_cycles: u64, until: Option<Ps>) -> Exit {
        let r = if !self.stats_on_drop {
            self.run_inner(bus, max_cycles, until)
        } else {
            let t0 = std::time::Instant::now();
            let r = self.run_inner(bus, max_cycles, until);
            self.stats.host_ns += t0.elapsed().as_nanos() as u64;
            r
        };
        self.log_state(RunLog::RUN);
        self.log_full();
        r
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Append the hash of the whole state to the run log when one is due
    /// (`SHARC_RUNLOG_FULL`).
    fn log_full(&mut self) {
        let cycles = self.side.cycles;
        if !self.runlog.as_mut().is_some_and(|l| l.full_due(cycles)) {
            return;
        }
        let r = RunRecord {
            cycles,
            insns: self.core.insns,
            pc: self.core.pc,
            kind: RunLog::FULL,
            hash: full_hash(self),
        };
        if let Some(l) = &mut self.runlog {
            l.write(&r);
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Append the core state to the run log (`SHARC_RUNLOG`), if any: always for `RunLog::RUN`,
    /// for the finer kinds only inside the `SHARC_RUNLOG_FINE` cycle window.
    #[inline]
    fn log_state(&mut self, kind: u8) {
        let Some(l) = &mut self.runlog else {
            return;
        };
        if kind != RunLog::RUN && !(l.fine.0..l.fine.1).contains(&self.side.cycles) {
            return;
        }
        l.write(&RunRecord {
            cycles: self.side.cycles,
            insns: self.core.insns,
            pc: self.core.pc,
            kind,
            hash: state_hash(&self.core),
        });
    }

    // TRLC-LINKS: REQ-SIM-002
    fn run_inner(&mut self, bus: &mut dyn SharcBus, max_cycles: u64, until: Option<Ps>) -> Exit {
        // the board may have called inputs since the last run: what the reads before them
        // said about stability no longer holds (a pass with a read after them still can)
        self.poll_stable = [None; POLL_READS];
        let b = RunBudget {
            start: self.side.cycles,
            max_cycles,
            until,
        };
        let mut first = true;
        loop {
            if let Some(reason) = self.run_pass(bus, &b, first) {
                return Exit {
                    cycles: self.side.cycles - b.start,
                    reason,
                };
            }
            first = false;
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// One pass of the run loop: a fast-tier run or one step (or an idle skip). `Some` when
    /// the run stops.
    fn run_pass(&mut self, bus: &mut dyn SharcBus, b: &RunBudget, first: bool) -> Option<Stop> {
        self.sync_bus(bus);
        if let Some(r) = self.run_stop(b, first) {
            return Some(r);
        }
        if !self.slow_only && self.quiet() {
            let limit = self.turbo_limit(bus, b);
            match self.turbo(bus, limit) {
                Ok(true) => return None,
                Ok(false) => {}
                Err(e) => return Some(e),
            }
        }
        self.prof_step();
        self.step_pass(bus, b)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The budget is used up, a breakpoint is reached (not at the first pass, nor while
    /// idle) or a halt is pending.
    fn run_stop(&mut self, b: &RunBudget, first: bool) -> Option<Stop> {
        let used = self.side.cycles - b.start;
        if used >= b.max_cycles || b.until.is_some_and(|t| self.side.now() >= t) {
            return Some(Stop::Budget);
        }
        if !first && !self.core.idle && self.breakpoints.contains(&self.core.pc) {
            return Some(Stop::Breakpoint(self.core.pc));
        }
        self.halt.take()
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The cycle up to which the budget lets the run go.
    fn budget_limit(&self, b: &RunBudget) -> u64 {
        let limit = b.start.saturating_add(b.max_cycles);
        match b.until {
            Some(t) => limit.min(self.side.cycles_at(t)),
            None => limit,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The limit of a fast-tier run: the budget, the next bus event, the core timer and the
    /// first internal-memory DMA access.
    fn turbo_limit(&mut self, bus: &mut dyn SharcBus, b: &RunBudget) -> u64 {
        let mut limit = self.budget_limit(b);
        if let Some(t) = bus.next_event() {
            limit = limit.min(self.side.cycles_at(t));
        }
        if let Some(c) = self.timer_cycles_to_expiry() {
            limit = limit.min(self.side.cycles + c);
        }
        if let Some(t) = bus.internal_dma_from(self.side.now()) {
            limit = limit.min(self.side.cycles_before(t));
        }
        limit
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Count a single step in the slow-path profile, by the reason the fast tier stood aside.
    fn prof_step(&mut self) {
        if self.prof.is_none() {
            return;
        }
        let why = if self.slow_only {
            "slow_only".to_string()
        } else {
            match self.unquiet() {
                Some(r) => r.to_string(),
                None => format!("quiet, fast tier declined at {:#x}", self.core.pc),
            }
        };
        if let Some(p) = &mut self.prof {
            *p.step.entry(why).or_insert(0) += 1;
        }
    }

    // TRLC-LINKS: REQ-SIM-040
    /// With a trace hook the fast tiers stand aside, but poll loops are still skipped
    /// (`Sharc::trace_skipped`) where they would be without it.
    fn traced_skips(&self) -> bool {
        let hooked = self.trace.is_some() && self.trace_skipped.is_some();
        hooked && !self.slow_only && self.quiet_untraced()
    }

    // TRLC-LINKS: REQ-SIM-002
    /// One step of the run loop, or an idle skip when the core cannot execute.
    fn step_pass(&mut self, bus: &mut dyn SharcBus, b: &RunBudget) -> Option<Stop> {
        self.side.last_step_cycles = self.side.cycles;
        let traced = self.traced_skips();
        let from = (self.core.pc, self.side.iop_reads);
        match self.step_one(bus) {
            Ok(c) => {
                self.advance(c as u64);
                self.log_state(RunLog::STEP);
                if traced {
                    self.traced_poll(bus, from, b);
                }
                None
            }
            // idle (or an IOP stall): skip to the next event that can change state
            Err(Stop::Idle) | Err(Stop::Budget) => self.idle_skip(bus, b),
            Err(other) => Some(other),
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The cycle an idle core (or a stalled one) skips to: the budget, the next bus event
    /// (at least one cycle on) or the core timer.
    fn idle_target(&mut self, bus: &mut dyn SharcBus, b: &RunBudget) -> u64 {
        let mut target = self.budget_limit(b);
        if let Some(t) = bus.next_event() {
            target = target.min(self.side.cycles_at(t).max(self.side.cycles + 1));
        }
        if let Some(c) = self.timer_cycles_to_expiry() {
            target = target.min(self.side.cycles + c);
        }
        target
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Skip idle time up to the next event that can change state; `Stop::Idle` when nothing
    /// is scheduled and no interrupt can wake the core.
    fn idle_skip(&mut self, bus: &mut dyn SharcBus, b: &RunBudget) -> Option<Stop> {
        let target = self.idle_target(bus, b);
        let n = target.saturating_sub(self.side.cycles).max(1);
        let nothing_due = bus.next_event().is_none() && self.timer_cycles_to_expiry().is_none();
        if nothing_due && self.core.idle && self.core.recognize().is_none() {
            return Some(Stop::Idle);
        }
        if self.core.idle {
            self.emit(TraceEvent::Idle { cycles: n });
        }
        self.advance(n);
        None
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Deliver a trace event to the hook, and keep it for `Sharc::trace_skipped`.
    #[inline]
    fn emit(&mut self, e: TraceEvent) {
        let Some(t) = &mut self.trace else {
            return;
        };
        t(&e);
        if self.journal.len() == JOURNAL {
            self.journal.pop_front();
            self.jbase += 1;
        }
        self.journal.push_back(e);
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The trace events from number `from` to `to` (one poll pass of `insns` instructions),
    /// if all are still kept and are exactly those instructions' `Insn` and `Retired` events.
    fn journal_pass(&self, from: u64, to: u64, insns: u64) -> Option<Vec<TraceEvent>> {
        let end = self.jbase + self.journal.len() as u64;
        if from < self.jbase || to > end || to - from != 2 * insns {
            return None;
        }
        let a = usize::try_from(from - self.jbase).ok()?;
        let b = usize::try_from(to - self.jbase).ok()?;
        let v: Vec<TraceEvent> = self.journal.range(a..b).cloned().collect();
        let paired = v.chunks(2).all(|w| {
            matches!(
                w,
                [TraceEvent::Insn { pc: x, .. }, TraceEvent::Retired { pc: y, .. }] if x == y
            )
        });
        paired.then_some(v)
    }

    // TRLC-LINKS: REQ-SIM-040
    /// Poll detection on the stepped path (a trace hook attached), after a step from `pc0`
    /// that started quiet: the same checks as the fast tier's general path, with the same
    /// limit.
    fn traced_poll(&mut self, bus: &mut dyn SharcBus, from: (u32, u64), b: &RunBudget) {
        if !self.breakpoints.is_empty() || self.no_skip {
            return;
        }
        let (pc0, reads0) = from;
        let iop = self.side.iop_reads != reads0;
        let back = self.core.pc < pc0 && self.core.delay.is_none();
        if !iop && !back {
            return;
        }
        let limit = self.poll_limit(bus, b);
        let at = if iop { pc0 } else { self.core.pc };
        self.poll_check(bus, PollAt { pc: at, limit, iop });
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The limit of a poll skip on the stepped path: the budget, the core timer and the next
    /// event.
    fn poll_limit(&mut self, bus: &mut dyn SharcBus, b: &RunBudget) -> u64 {
        let mut limit = self.budget_limit(b);
        if let Some(c) = self.timer_cycles_to_expiry() {
            limit = limit.min(self.side.cycles + c);
        }
        limit.min(self.event_limit(bus))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Poll-loop fast-forward. Called after an instruction at `pc` read a peripheral register
    /// (`iop`), or at the target of a backward branch. If the previous visit of this point
    /// (same instruction and register) is one pass back, every peripheral read of that pass
    /// is stable (`SharcBus::iop_stable_until`, at most `POLL_READS` reads), nothing but those
    /// reads touched the bus or changed memory in between (writes of the value already stored,
    /// such as a call's stack pushes, are allowed), no interrupt latched, and the whole core
    /// state (except the running counters) is the same as then, every further pass until the
    /// earliest of the next event and the reads' stable limits repeats exactly: skip them,
    /// advancing time, instruction count and the core timer as executing them would.
    fn poll_check(&mut self, bus: &mut dyn SharcBus, at: PollAt) {
        // `iop`: after a peripheral read (that read must be stable); else at the target of a
        // backward branch (a loop that may poll internal memory: only an interrupt or a DMA
        // can change what it reads, and both come at or after the limit)
        // skipped iterations would pass breakpoints unnoticed
        if !self.breakpoints.is_empty() || self.no_skip {
            return;
        }
        let addr = if at.iop {
            self.side.last_iop_read
        } else {
            u32::MAX
        };
        if at.iop && !self.note_poll_read(bus, addr) {
            return;
        }
        let now = self.poll_visit(at, addr);
        let Some(p) = self.poll_swap(&now, at.iop) else {
            return;
        };
        let Some(skip) = self.poll_skip(&p, &now, at) else {
            return;
        };
        self.apply_poll_skip(skip);
        // the next detection starts from here; the other marks are from before the skip
        let m = PollMark {
            cycles: self.side.cycles,
            insns: self.core.insns,
            ..now
        };
        if at.iop {
            self.poll.clear();
            self.poll.push(m);
        } else {
            self.poll_br = Some(m);
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Record the stable limit of the peripheral read of `addr` just done; false (and the
    /// read marks forgotten) when the register is not stable.
    fn note_poll_read(&mut self, bus: &mut dyn SharcBus, addr: u32) -> bool {
        let st = bus.iop_stable_until(addr).map(|t| {
            if t == Ps::MAX {
                u64::MAX
            } else {
                self.side.cycles_at(t)
            }
        });
        self.poll_reads += 1;
        self.poll_stable[poll_slot(self.poll_reads)] = st;
        if st.is_none() {
            self.poll.clear();
        }
        st.is_some()
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The poll mark of this visit, with the core if the pass that ends here may repeat.
    fn poll_visit(&self, at: PollAt, addr: u32) -> PollMark {
        let now = self.poll_mark(at.pc, addr);
        let core = self
            .may_repeat(&now, at.iop)
            .then(|| std::sync::Arc::new(self.poll_state()));
        PollMark { core, ..now }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The pass that ends at `now` may repeat, going by what it did itself: a loop whose last
    /// pass met a bus event is skipped again without delay. Also at the first visit of a
    /// peripheral read.
    fn may_repeat(&self, now: &PollMark, iop: bool) -> bool {
        let before = if iop {
            let at = |m: &&PollMark| m.pc == now.pc && m.addr == now.addr;
            self.poll.iter().find(at)
        } else {
            self.poll_br.as_ref()
        };
        before.map_or(iop, |p| quiet_poll_pass(p, now, iop))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The poll mark of this visit of `pc` (peripheral register `addr`), without the core.
    fn poll_mark(&self, pc: u32, addr: u32) -> PollMark {
        let s = &self.side;
        PollMark {
            pc,
            addr,
            reads: self.poll_reads,
            epoch: self.poll_epoch,
            clock_reads: self.clock_reads,
            core: None,
            cycles: s.cycles,
            insns: self.core.insns,
            iop_reads: s.iop_reads,
            iop_writes: s.iop_writes,
            mem_writes: s.mem_writes,
            ext: s.ext_accesses,
            irptl: self.core.irptl,
            lirptl: self.core.lirptl,
            jit: self.stats.jit,
            jpos: self.jbase + self.journal.len() as u64,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Store the mark of this visit and return the one of the previous visit of the same
    /// point, if any.
    fn poll_swap(&mut self, now: &PollMark, iop: bool) -> Option<PollMark> {
        if !iop {
            return self.poll_br.replace(now.clone());
        }
        let k = self
            .poll
            .iter()
            .position(|m| m.pc == now.pc && m.addr == now.addr);
        if let Some(k) = k {
            return Some(std::mem::replace(&mut self.poll[k], now.clone()));
        }
        if self.poll.len() == POLL_READS {
            self.poll.remove(0);
        }
        self.poll.push(now.clone());
        None
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The passes to skip after the pass from mark `p` to mark `now`, if it repeats.
    fn poll_skip(&mut self, p: &PollMark, now: &PollMark, at: PollAt) -> Option<PollSkip> {
        if !same_poll_pass(p, now, at.iop) {
            return None;
        }
        let (was, is) = (p.core.as_ref()?, now.core.as_ref()?);
        let limit = self.stable_limit(p, now, at.limit)?;
        let period = now.cycles - p.cycles;
        let per_insns = now.insns - p.insns;
        // whole iterations that end at or before the limit (the next event, timer expiry, ...)
        let mut k = limit.saturating_sub(now.cycles) / period;
        // a counting delay loop changes one register: `top: Rn = Rn - Rm; IF GT JUMP top`
        let mut count = None;
        if was != is {
            let cd = self.countdown(at.pc, was, is);
            let (rn, left) = cd.filter(|_| !at.iop)?;
            k = k.min(left);
            count = Some(rn);
        }
        if k == 0 {
            return None;
        }
        let pass = self.skip_pass(p, now, per_insns)?;
        Some(PollSkip {
            k,
            period,
            per_insns,
            count,
            pass,
        })
    }

    // TRLC-LINKS: REQ-SIM-002
    /// `limit`, lowered to the stable limits of the reads of the pass; None if one is not
    /// stable.
    fn stable_limit(&self, p: &PollMark, now: &PollMark, limit: u64) -> Option<u64> {
        let mut limit = limit;
        for n in p.reads + 1..=now.reads {
            limit = limit.min(self.poll_stable[poll_slot(n)]?);
        }
        Some(limit)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// With a trace hook: the pass's events, to repeat (`Some(None)` without a hook; None
    /// when they cannot be repeated: not all of them are still kept, or not only
    /// instructions, since an interrupt or idle period does not repeat).
    fn skip_pass(
        &self,
        p: &PollMark,
        now: &PollMark,
        insns: u64,
    ) -> Option<Option<Vec<TraceEvent>>> {
        if self.trace.is_none() {
            return Some(None);
        }
        self.trace_skipped.as_ref()?;
        self.journal_pass(p.jpos, now.jpos, insns).map(Some)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Skip `s.k` passes: advance time, instruction count and the core timer as executing
    /// them would.
    fn apply_poll_skip(&mut self, s: PollSkip) {
        let PollSkip {
            k,
            period,
            per_insns,
            count,
            pass,
        } = s;
        self.advance(k * period);
        // periodic: the last step of the skipped passes starts k periods after the one just run
        self.side.last_step_cycles += k * period;
        self.core.insns += k * per_insns;
        if let Some((rn, d)) = count {
            // each skipped pass subtracted d from Rn with the same flags
            let r = (self.core.pe[0].r[rn] >> 8) as u32;
            self.core.pe[0].r[rn] = (r.wrapping_sub(d.wrapping_mul(k as u32)) as u64) << 8;
        }
        self.stats.polled += k * per_insns;
        if let (Some(pass), Some(t)) = (pass, &mut self.trace_skipped) {
            t(&Skipped {
                pass,
                passes: k,
                period,
            });
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A delay loop at `top`: `Rn = Rn - Rm` (fixed point, SISD, no ALUSAT) then
    /// `IF GT JUMP top` (no delay slots), in its steady state: the state at the two visits
    /// differs in Rn only, by Rm > 0, and the flags are those of a result >= 1. Returns
    /// ((n, Rm), passes that can be skipped: each leaves a result >= 1, so the same flags and
    /// a taken jump).
    fn countdown(&mut self, top: u32, prev: &Core, now: &Core) -> Option<((usize, u32), u64)> {
        if now.mode1 & (M1::PEYEN | M1::ALUSAT) != 0 {
            return None;
        }
        let (rn, ry) = self.countdown_loop(top)?;
        let (rn, ry) = (rn as usize, ry as usize);
        let d = (now.pe[0].r[ry] >> 8) as u32;
        let r = (now.pe[0].r[rn] >> 8) as u32;
        let r0 = (prev.pe[0].r[rn] >> 8) as u32;
        if (d as i32) <= 0 || (r as i32) <= 0 || r0.wrapping_sub(d) != r {
            return None;
        }
        // nothing else changed between the visits
        let mut c = prev.clone();
        c.pe[0].r[rn] = now.pe[0].r[rn];
        if c != *now {
            return None;
        }
        // the flags of a positive result of a subtraction without borrow
        if now.pe[0].astat & A::ALU != A::AC {
            return None;
        }
        // passes whose result stays >= 1
        let left = ((r - 1) / d) as u64;
        Some(((rn, d), left))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The registers (Rn, Rm) of a delay loop `top: Rn = Rn - Rm; IF GT JUMP top` at `top`.
    fn countdown_loop(&mut self, top: u32) -> Option<(u8, u8)> {
        let mut nb = mem::NullBus;
        let (w1, v1) = self.peek_word(top, &mut nb).ok()?;
        let i1 = self.decode(w1, v1)?;
        let s1 = if v1 { i1.size() as u32 } else { 1 };
        let (w2, v2) = self.peek_word(top + s1, &mut nb).ok()?;
        let i2 = self.decode(w2, v2)?;
        let regs = countdown_sub(i1)?;
        self.jumps_back(&i2, top, s1).then_some(regs)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// `IF GT JUMP top` (no delay slots, no compute) at `top + s1`.
    fn jumps_back(&self, i2: &Insn, top: u32, s1: u32) -> bool {
        let to_top = match i2.kind {
            Kind::Branch {
                call: false,
                la: false,
                db: false,
                ci: false,
                els: false,
                target,
            } => self.target(top + s1, target) == top,
            _ => false,
        };
        to_top && i2.cond == Cond(18) && i2.op == Op::None // GT
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The core state without the running counters (instruction count, EMUCLK, the core
    /// timer count).
    fn poll_state(&self) -> Core {
        let mut c = self.core.clone();
        c.insns = 0;
        c.emuclk = 0;
        c.tcount = 0;
        c
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Cycle count of the next bus event or possible DMA access to internal memory.
    pub(super) fn event_limit(&mut self, bus: &mut dyn SharcBus) -> u64 {
        let now = self.side.now();
        let mut l = u64::MAX;
        if let Some(t) = bus.next_event() {
            l = l.min(self.side.cycles_at(t));
        }
        if let Some(t) = bus.internal_dma_from(now) {
            l = l.min(self.side.cycles_before(t));
        }
        l
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The fast tier may run: nothing pending that the per-step bookkeeping of `step_one` would
    /// act on (inputs, interrupts, effect latency, alternate swaps, delay slots, idle, trace).
    /// Why the fast tier may not run (`None`: `quiet`), for the profile.
    fn unquiet(&self) -> Option<&'static str> {
        if self.trace.is_some() {
            return Some("trace");
        }
        self.untraced_unquiet()
    }

    // TRLC-LINKS: REQ-SIM-002
    fn quiet(&self) -> bool {
        self.trace.is_none() && self.quiet_untraced()
    }

    // TRLC-LINKS: REQ-SIM-040
    /// `quiet` but for the trace hook.
    fn quiet_untraced(&self) -> bool {
        self.untraced_unquiet().is_none()
    }

    // TRLC-LINKS: REQ-SIM-040
    /// Why the core is not quiet, the trace hook aside.
    fn untraced_unquiet(&self) -> Option<&'static str> {
        core_unquiet(&self.core).or_else(|| self.irq_unquiet())
    }

    // TRLC-LINKS: REQ-SIM-002
    /// An interrupt input, boot idle, enabled IRQ pins or an interrupt recognized.
    fn irq_unquiet(&self) -> Option<&'static str> {
        let c = &self.core;
        let i = &self.side.irq;
        Some(if i.latch != 0 || i.level != 0 {
            "IRQ input"
        } else if i.boot_idle {
            "boot idle"
        } else if c.sysctl & (7 * SC::IRQ0EN) != 0 {
            "SYSCTL IRQ pins"
        } else if c.recognize().is_some() {
            "interrupt recognized"
        } else {
            return None;
        })
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Fast tier: run predecoded instructions until `limit` cycles (the next point at which the
    /// bus, the timer or the caller needs control), a breakpoint, or until the state is no
    /// longer quiet. Executes exactly what `step_one` would. Returns whether it executed any
    /// instruction.
    fn turbo(&mut self, bus: &mut dyn SharcBus, limit: u64) -> Result<bool, Stop> {
        let mut t = TurboRun {
            limit,
            ran: false,
            reads0: self.side.iop_reads,
            irptl0: self.core.irptl,
            lirptl0: self.core.lirptl,
            iop0: self.side.iop_writes,
            any_bp: false,
        };
        // blocks end before breakpoint addresses: rebuild them when the set changes
        if self.breakpoints != self.bp_seen {
            self.bp_seen = self.breakpoints.clone();
            self.blocks.iter_mut().for_each(|b| *b = None);
        }
        t.any_bp = !self.breakpoints.is_empty();
        while self.side.cycles < t.limit && self.turbo_step(bus, &mut t)? {}
        Ok(t.ran)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// One block or one general-path instruction of the fast tier; false when the run ends.
    fn turbo_step(&mut self, bus: &mut dyn SharcBus, t: &mut TurboRun) -> Result<bool, Stop> {
        let pc = self.core.pc;
        if t.ran && t.any_bp && self.breakpoints.contains(&pc) {
            return Ok(false);
        }
        if let Some(go) = self.turbo_block(bus, t, pc) {
            return Ok(go);
        }
        self.turbo_general(bus, t, pc)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A predecoded block (or its compiled code) at `pc`: None when there is none or its
    /// first instruction needs the general path, else whether the run goes on.
    fn turbo_block(&mut self, bus: &mut dyn SharcBus, t: &mut TurboRun, pc: u32) -> Option<bool> {
        if self.core.mode1 & fast::MODE1_SLOW != 0 {
            return None;
        }
        let k = self.block(pc)?;
        self.cost = Cost::default();
        if self.jit && !(t.any_bp && self.breakpoints.contains(&pc)) {
            let r = self.run_jit(k, t.limit - self.side.cycles);
            if r.insns > 0 {
                self.advance(r.cycles);
                t.ran = true;
                return Some(true);
            }
        }
        let r = self.run_block(k, t.limit - self.side.cycles, bus);
        (r.insns > 0).then(|| self.after_block(bus, t, r))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Account a block that ran; whether the run goes on.
    fn after_block(&mut self, bus: &mut dyn SharcBus, t: &mut TurboRun, r: fast::Ran) -> bool {
        self.stats.block += r.insns;
        self.advance(r.cycles);
        self.log_state(RunLog::BLOCK);
        // external accesses may have moved bus events earlier; without them the bus was not
        // called, and its next event and DMA access only come closer as time goes on
        if r.ext {
            t.limit = t.limit.min(self.event_limit(bus));
        }
        if r.back_jump {
            let at = self.core.pc;
            self.poll_check(
                bus,
                PollAt {
                    pc: at,
                    limit: t.limit,
                    iop: false,
                },
            );
        }
        t.ran = true;
        !(self.irq_latched_since(t) || self.core.delay.is_some())
    }

    // TRLC-LINKS: REQ-SIM-002
    /// An interrupt latched since the fast-tier run started.
    fn irq_latched_since(&self, t: &TurboRun) -> bool {
        self.core.irptl != t.irptl0 || self.core.lirptl != t.lirptl0
    }

    // TRLC-LINKS: REQ-SIM-002
    /// One instruction through the general path of the fast tier; whether the run goes on.
    fn turbo_general(
        &mut self,
        bus: &mut dyn SharcBus,
        t: &mut TurboRun,
        pc: u32,
    ) -> Result<bool, Stop> {
        let Some(e) = self.general_fetch(bus, pc) else {
            return Ok(false);
        };
        let Some(insn) = e.insn else {
            return Ok(false);
        };
        self.prof_general(&insn);
        self.cost = Cost::default();
        self.side.ext_ps = 0;
        self.side.blk_conflicts = 0;
        self.side.last_step_cycles = self.side.cycles;
        self.clock_reads += reads_clock(&insn) as u64;
        let branch = matches!(insn.kind, Kind::Branch { .. });
        match self.exec(InsnAt { pc, size: e.size }, &insn, bus) {
            Ok(cycles) => {
                if !self.after_general(bus, t, Executed { pc, cycles, branch }) {
                    return Ok(false);
                }
            }
            Err(MemErr::Stall) => {
                self.poll_epoch += 1;
                return Ok(false);
            }
            Err(MemErr::Fault(f)) => {
                return Err(Stop::Halt(format!(
                    "{:?} memory access at {:#x} (pc {pc:#x})",
                    f.region, f.addr
                )));
            }
        }
        // a peripheral register write can start DMA before the limit computed from
        // `internal_dma_from`: recompute it
        Ok(!(self.irq_latched_since(t) || self.side.iop_writes != t.iop0 || !self.quiet()))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The predecoded instruction at `pc` for the general path (None: not fetchable here).
    fn general_fetch(&mut self, bus: &mut dyn SharcBus, pc: u32) -> Option<Pre> {
        let (word, visa) = match mem::space(pc) {
            Space::Nw => (self.side.mem.read48(pc).ok()?, false),
            Space::Sw => self.fetch(pc, bus).ok()?,
            _ => return None,
        };
        Some(self.predecoded(pc, word, visa))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The decoded instruction `word` at `pc`, from the predecode cache when it holds it.
    fn predecoded(&mut self, pc: u32, word: u64, visa: bool) -> Pre {
        let k = (pc as usize) & (PCACHE - 1);
        let e = self.pcache[k];
        if e.pc == pc && e.word == word && e.visa == visa {
            return e;
        }
        let insn = self.decode(word, visa);
        let size = match (visa, insn) {
            (true, Some(i)) => i.size() as u32,
            _ => 1,
        };
        let n = Pre {
            pc,
            word,
            visa,
            insn,
            size,
        };
        self.pcache[k] = n;
        n
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Count a general-path instruction in the slow-path profile, with where its data
    /// accesses go (peripheral registers cannot run in blocks).
    fn prof_general(&mut self, insn: &Insn) {
        if self.prof.is_none() {
            return;
        }
        let mut key = prof_key(insn);
        for m in insn.mv.iter().flatten() {
            key.push_str(&format!(" @{:?}", mem::space(self.move_addr(m))));
        }
        if let Some(p) = &mut self.prof {
            *p.general.entry(key).or_insert(0) += 1;
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The address a data move accesses with the current DAG registers.
    fn move_addr(&self, m: &Move) -> u32 {
        let d = &self.core.dag;
        match m.addr {
            Addr::Abs(a) => a,
            Addr::Post { i, .. } | Addr::PostImm { i, .. } => d.i[i as usize],
            Addr::Pre { i, m } => d.i[i as usize].wrapping_add(d.m[m as usize]),
            Addr::PreImm { i, imm } => d.i[i as usize].wrapping_add(imm.cast_unsigned()),
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Account a general-path instruction that executed; false when a halt ends the run.
    fn after_general(&mut self, bus: &mut dyn SharcBus, t: &mut TurboRun, x: Executed) -> bool {
        self.cost.mem = self.side.take_mem_stalls();
        self.poll_epoch += (self.cost.mem != 0) as u64;
        let c = (x.cycles + self.cost.total()) as u64;
        self.advance(c);
        self.stats.general += 1;
        self.log_state(RunLog::GENERAL);
        t.ran = true;
        if self.halt.is_some() {
            return false;
        }
        // the instruction may have scheduled an earlier bus event (IOP access, external
        // wait); `step` would process it before the next instruction
        t.limit = t.limit.min(self.event_limit(bus));
        // or have written TCOUNT of the running timer
        if let Some(c) = self.timer_cycles_to_expiry() {
            t.limit = t.limit.min(self.side.cycles + c);
        }
        if self.side.iop_reads != t.reads0 {
            t.reads0 = self.side.iop_reads;
            self.poll_check(
                bus,
                PollAt {
                    pc: x.pc,
                    limit: t.limit,
                    iop: true,
                },
            );
        } else if self.core.pc < x.pc && x.branch && self.core.delay.is_none() {
            let at = self.core.pc;
            self.poll_check(
                bus,
                PollAt {
                    pc: at,
                    limit: t.limit,
                    iop: false,
                },
            );
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Execute one instruction (or one interrupt entry). Breakpoints are ignored. In strict
    /// mode an instruction that breaks a PGR rule with undefined behaviour executes, then the
    /// next call returns `Stop::Halt`. An EMUIDLE that stops executes, then returns
    /// `Stop::EmuIdle`.
    pub fn step(&mut self, bus: &mut dyn SharcBus) -> Result<u32, Stop> {
        if let Some(stop) = self.halt.take() {
            return Err(stop);
        }
        self.sync_bus(bus);
        self.side.last_step_cycles = self.side.cycles;
        let r = self.step_one(bus);
        if let Ok(c) = r {
            self.advance(c as u64);
            if self.halt == Some(Stop::EmuIdle) {
                self.halt = None;
                return Err(Stop::EmuIdle);
            }
        }
        r
    }

    // TRLC-LINKS: REQ-SIM-002
    fn sync_bus(&mut self, bus: &mut dyn SharcBus) {
        if let Some(t) = bus.next_event() {
            let now = self.side.now();
            if t <= now {
                self.poll_epoch += 1;
                bus.run_until(now, &mut self.side);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Advance time by `n` cycles: cycle count, emulation clock, core timer.
    fn advance(&mut self, n: u64) {
        self.side.cycles += n;
        self.core.emuclk = self.core.emuclk.wrapping_add(n);
        self.timer(n);
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Core timer (PGR 5-2): TCOUNT decrements each cycle while TIMEN; reaching zero latches
    /// TMZHI and TMZLI; the next cycle reloads TPERIOD.
    fn timer(&mut self, mut n: u64) {
        let c = &mut self.core;
        if c.eff_mode2() & M2::TIMEN == 0 {
            return;
        }
        while n > 0 {
            if c.timer_reload {
                c.tcount = c.tperiod;
                c.timer_reload = false;
                n -= 1;
                continue;
            }
            if c.tcount as u64 > n {
                c.tcount -= n as u32;
                return;
            }
            n -= c.tcount.max(1) as u64;
            c.tcount = c.tcount.wrapping_sub(c.tcount.max(1));
            if c.tcount == 0 {
                c.raise(ivt::TMZHI);
                c.raise(ivt::TMZLI);
                c.timer_reload = true;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-002, REQ-SIM-010
    fn timer_cycles_to_expiry(&self) -> Option<u64> {
        let c = &self.core;
        if c.eff_mode2() & M2::TIMEN == 0 {
            return None;
        }
        Some(if c.timer_reload {
            1
        } else {
            c.tcount.max(1) as u64
        })
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Collect interrupt inputs from the core side (PGR 4-34, 4-121).
    fn apply_inputs(&mut self) {
        if !self.inputs_pending() {
            return;
        }
        self.raise_requests();
        // IRQ0-2 pins (FLAG0-2 when SYSCTL.IRQxEN, HWR A-6), edge or level per MODE2.IRQxE
        let m2 = self.core.eff_mode2();
        for n in 0..3usize {
            self.irq_pin(n, m2);
        }
        if self.side.irq.boot_idle {
            self.enter_boot_idle();
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// An interrupt request, boot idle or enabled IRQ pins to look at.
    fn inputs_pending(&self) -> bool {
        let inp = &self.side.irq;
        let requests = inp.latch != 0 || inp.level != 0;
        requests || inp.boot_idle || self.core.sysctl & (7 * SC::IRQ0EN) != 0
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Latch the requested interrupts that are not in service (the one-shot requests are
    /// consumed).
    fn raise_requests(&mut self) {
        let c = &mut self.core;
        let inp = &mut self.side.irq;
        let mut r = inp.latch | inp.level;
        inp.latch = 0;
        while r != 0 {
            let i = r.trailing_zeros() as u8;
            r &= r - 1;
            if i < ivt::COUNT && !c.in_service(i) {
                c.raise(i);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// IRQ pin `n` when enabled: an edge (MODE2.IRQnE) or an active low level not in service
    /// raises its interrupt.
    fn irq_pin(&mut self, n: usize, m2: u32) {
        let high = self.side.irq.irq_pin_high[n];
        let c = &mut self.core;
        if c.sysctl & (SC::IRQ0EN << n) != 0 {
            let idx = ivt::IRQ0I - n as u8;
            let edge = m2 >> n & 1 != 0;
            let fire = if edge {
                c.irq_pin_prev[n] && !high
            } else {
                !high && !c.in_service(idx)
            };
            if fire {
                c.raise(idx);
            }
        }
        c.irq_pin_prev[n] = high;
    }

    // ENGMODEL-LINKS: FLOW-CHIP-STEP
    // TRLC-LINKS: REQ-SIM-002
    /// HWR 24-25: valid boot modes set IIVT; the sequencer idles at the reset vector and the
    /// boot peripheral's interrupt is serviced regardless of masks (PGR 4-29). The return
    /// address is the instruction after the reset vector.
    fn enter_boot_idle(&mut self) {
        let c = &mut self.core;
        self.side.irq.boot_idle = false;
        c.sysctl |= SC::IIVT;
        self.side.sysctl = c.sysctl;
        c.boot = true;
        c.idle = true;
        c.pc = c.ivt_base() + 4 * ivt::RSTI as u32 + 1;
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Enter interrupt `i` (PGR 4-28). On a SHARC+ every interrupt but EMUI and RSTI pushes
    /// the status stack (PRM 4-9, 4-73), on the ADSP-2146x only the IRQ pins and the core timer (PGR
    /// 4-14, 4-15).
    fn service(&mut self, i: u8) -> u32 {
        let every = self.plus.is_some() && i > ivt::RSTI;
        let c = &mut self.core;
        let ret = c.pc;
        c.pc_push(ret | 1 << 25);
        let sts = every
            || matches!(
                i,
                ivt::IRQ0I | ivt::IRQ1I | ivt::IRQ2I | ivt::TMZHI | ivt::TMZLI
            );
        if sts {
            c.sts_push();
        }
        c.clear_latch(i);
        c.set_in_service(i, true);
        c.isr.push(IsrFrame { ivt: i, sts });
        c.pc = c.vector(i);
        c.idle = false;
        c.boot = false;
        c.delay = None;
        // the instructions in the pipeline are aborted and fetched again after return
        c.prefetch.clear();
        // effect latency is counted in cycles, not instructions (PGR A-31): the entry's branch
        // cycles have passed when the first ISR instruction executes, so it already sees the
        // MODE1 the status push and MMASK made (and every earlier write)
        c.latent.clear();
        self.emit(TraceEvent::Interrupt {
            ivt: i,
            ret,
            cycle: self.side.cycles,
        });
        // four cycles of branching (table 4-9); IRQ pins add a synchronisation cycle (4-32)
        if self.plus.is_some() {
            // "eleven cycles of branching to the interrupt vector follow the recognition
            // cycle" (PRM 4-70)
            11
        } else if matches!(i, ivt::IRQ0I | ivt::IRQ1I | ivt::IRQ2I) {
            5
        } else {
            4
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Fetch the instruction word at `pc` (ISA 48-bit at a normal-word address, or the VISA
    /// parcels at a short-word address, MSB-aligned).
    fn fetch(&mut self, pc: u32, bus: &mut dyn SharcBus) -> Result<(u64, bool), Stop> {
        match mem::space(pc) {
            Space::Nw => self.side.mem.read48(pc).map(|w| (w, false)).map_err(|f| {
                Stop::Halt(format!(
                    "instruction fetch at {pc:#x}: {:?} memory",
                    f.region
                ))
            }),
            Space::Sw if self.chip().spec().isa.has_visa => self.fetch_visa(pc),
            Space::Ext if pc < self.chip().spec().mem.ext_fetch_limit => self.fetch_ext(pc, bus),
            _ => Err(Stop::Halt(format!(
                "instruction fetch from {pc:#x} (not instruction memory)"
            ))),
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The three VISA parcels at short-word address `pc`, MSB-aligned.
    fn fetch_visa(&mut self, pc: u32) -> Result<(u64, bool), Stop> {
        let first = self.side.mem.read(pc, Width::W16).map_err(|f| {
            Stop::Halt(format!(
                "instruction fetch at {pc:#x}: {:?} memory",
                f.region
            ))
        })?;
        let p1 = self.side.mem.read(pc + 1, Width::W16).unwrap_or(0);
        let p2 = self.side.mem.read(pc + 2, Width::W16).unwrap_or(0);
        Ok((first << 32 | p1 << 16 | p2, true))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// An instruction fetch from external memory, through the instruction cache (PGR 4-82).
    fn fetch_ext(&mut self, pc: u32, bus: &mut dyn SharcBus) -> Result<(u64, bool), Stop> {
        if self.plus.is_some() {
            return self.plus_fetch_ext(pc);
        }
        let visa = self.ext_is_visa(pc);
        let m2 = self.core.eff_mode2();
        let cache = m2 & (M2::CADIS | M2::EXTCADIS) == 0;
        if cache {
            if let Some(w) = self.core.icache.lookup(pc) {
                return Ok((w, visa));
            }
        }
        let w = self.ext_fetch_word(pc, visa, bus);
        if let (true, Some(w)) = (cache && m2 & M2::CAFRZ == 0, w) {
            self.core.icache.fill(pc, w);
        }
        w.map(|w| (w, visa))
            .ok_or_else(|| Stop::Halt(format!("external instruction fetch at {pc:#x} not served")))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The external instruction word at `pc`, timed by the bus.
    fn ext_fetch_word(&mut self, pc: u32, visa: bool, bus: &mut dyn SharcBus) -> Option<u64> {
        let refused = self.fetch_refused.take() == Some((pc, self.side.cycles));
        if refused || !bus.ext_enabled(pc, false, &mut self.side) {
            return None;
        }
        let at = self.side.now() + self.side.ext_ps;
        let wt = if visa { Width::W16 } else { Width::W48 };
        self.side.ext_accesses += 1;
        self.side.ext_ps += bus.ext_wait(
            mem::ExtTiming {
                addr: pc,
                k: mem::ExtAccess::Fetch,
                w: wt,
                at,
            },
            &mut self.side,
        );
        match self.side.ext.as_mut() {
            Some(e) => e.fetch(pc, visa),
            None => bus.ext_fetch(pc, visa, &mut self.side),
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    fn decode(&mut self, w: u64, visa: bool) -> Option<Insn> {
        if self.plus.is_some() {
            return self.decode_plus(w, visa);
        }
        // direct-mapped cache in front of the map (keyed by the word itself, so self-modified
        // code is decoded afresh)
        let k = ((w ^ (w >> 17) ^ (w >> 31)) as usize ^ visa as usize) & (DCACHE - 1);
        if let Some((cw, cv, ci)) = self.dcache[k] {
            if cw == w && cv == visa {
                return ci;
            }
        }
        let r = self.decode_slow(w, visa);
        self.dcache[k] = Some((w, visa, r));
        r
    }

    // TRLC-LINKS: REQ-SIM-002
    fn decode_slow(&mut self, w: u64, visa: bool) -> Option<Insn> {
        let spec = self.chip().spec();
        if visa && !spec.isa.has_visa {
            return None;
        }
        let cpu = self.cpu();
        *self.cache.entry((w, visa)).or_insert_with(|| {
            let space = if visa {
                sharc_isa::Space::Visa
            } else {
                sharc_isa::Space::Isa
            };
            let insn = sharc_isa::target::decode(w, space, cpu).ok()?.insn;
            chip_accepts_insn(spec, &insn).then_some(insn)
        })
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Mode bits for the computation units from the effective MODE1.
    fn mode(&self) -> Mode {
        let m = self.core.eff_mode1();
        Mode {
            alusat: m & M1::ALUSAT != 0,
            rnd: Rnd {
                trunc: m & M1::TRUNC != 0,
                rnd32: m & M1::RND32 != 0,
            },
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Condition test in one PE with effective registers.
    fn cond(&self, c: Cond, pe: usize) -> bool {
        if c.is_true() {
            return true;
        }
        let core = &self.core;
        let flags = core.eff(Ureg::FLAGS, core.flags_read(&self.side));
        let cur = core.loop_top().map_or(0xFFFF_FFFF, |l| l.count);
        let st = CondState {
            astat: core.eff_astat(pe),
            flags,
            curlcntr: cur,
            mode1: core.eff_mode1(),
        };
        cond_on_chip(c, st, core.spec().isa.cond14)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Execute one step: interrupt entry, an idle check, or one instruction.
    fn step_one(&mut self, bus: &mut dyn SharcBus) -> Result<u32, Stop> {
        self.side.ext_ps = 0;
        self.side.blk_conflicts = 0;
        self.apply_inputs();
        if self.plus.is_some() {
            self.plus_sec_input();
        }
        if !self.core.latent.is_empty() {
            self.core.age_latent();
        }
        if self.core.eff_mode1() != self.core.applied_mode1 {
            self.core.apply_alternates();
        }
        if let Some(i) = self.irq_to_service() {
            return Ok(self.service(i));
        }
        self.idle_gate()?;
        let pc = self.core.pc;
        let (word, visa) = self.next_word(pc, bus)?;
        let Some(insn) = self.decode(word, visa) else {
            return self.undefined_opcode(pc, word);
        };
        self.emit(TraceEvent::Insn {
            pc,
            word,
            insn,
            cycle: self.side.cycles,
        });
        let size = if visa { insn.size() as u32 } else { 1 };
        self.cost = Cost::default();
        let loop_end = self.core.loop_top().map(|l| l.end());
        self.clock_reads += reads_clock(&insn) as u64;
        let r = self.exec(InsnAt { pc, size }, &insn, bus);
        self.retire(pc, loop_end, r)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The interrupt to enter now: outside a delay slot the pending or a newly recognized
    /// one; in a delay slot it is only recognized, and processed after the delayed branch
    /// (PGR table 4-10).
    fn irq_to_service(&mut self) -> Option<u8> {
        if self.core.delay.is_none() {
            return self
                .core
                .pending_irq
                .take()
                .or_else(|| self.core.recognize());
        }
        if self.core.pending_irq.is_none() {
            self.core.pending_irq = self.core.recognize();
        }
        None
    }

    // TRLC-LINKS: REQ-SIM-002
    /// An idle core stays idle (`Stop::Idle`) unless an interrupt is pending: IDLE in a delay
    /// slot wakes when the interrupt is recognized; it is serviced after the slots (loader
    /// manual 5-31 FINAL_INIT; open question #idle-db).
    fn idle_gate(&mut self) -> Result<(), Stop> {
        if !self.core.idle {
            return Ok(());
        }
        if self.core.pending_irq.is_none() {
            return Err(Stop::Idle);
        }
        self.core.idle = false;
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The instruction word at `pc`: from the prefetch queue (dropping what is before it) or
    /// fetched (the queue cleared).
    fn next_word(&mut self, pc: u32, bus: &mut dyn SharcBus) -> Result<(u64, bool), Stop> {
        if let Some(word) = self.prefetch_word(pc) {
            return Ok(word);
        }
        self.fetch(pc, bus)
    }

    // TRLC-LINKS: REQ-SIM-002
    fn prefetch_word(&mut self, pc: u32) -> Option<(u64, bool)> {
        let now = self.core.insns;
        if !self.core.keeps_loop_words() {
            return self.prefetch_idle_word(pc);
        }
        let hit = self.core.loop_word(now, pc);
        self.core
            .prefetch
            .retain(|p| matches!(p.kind, PrefetchKind::Loop { at, .. } if at >= now));
        hit
    }

    // TRLC-LINKS: REQ-SIM-002
    fn prefetch_idle_word(&mut self, pc: u32) -> Option<(u64, bool)> {
        while !self.core.prefetch.is_empty() {
            let p = self.core.prefetch.remove(0);
            if pc == p.addr {
                return Some((p.word, p.kind == PrefetchKind::Visa));
            }
        }
        None
    }

    // TRLC-LINKS: REQ-SIM-002
    /// An undefined opcode: a halt in strict mode, else reported and treated as a NOP of one
    /// parcel/word.
    fn undefined_opcode(&mut self, pc: u32, word: u64) -> Result<u32, Stop> {
        let msg = format!("undefined opcode {word:#014x} at {pc:#x}");
        if self.strict {
            return Err(Stop::Halt(msg));
        }
        self.side.report(msg);
        self.core.pc = pc + 1;
        self.core.insns += 1;
        self.cost.mem = self.side.take_mem_stalls(); // its fetch
        Ok(1 + self.cost.mem)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Account the stepped instruction at `pc` (`r`: its issue cycles or a memory error).
    fn retire(
        &mut self,
        pc: u32,
        loop_end: Option<u32>,
        r: Result<u32, MemErr>,
    ) -> Result<u32, Stop> {
        match r {
            Ok(c) => {
                self.cost.mem = self.side.take_mem_stalls();
                self.poll_epoch += (self.cost.mem != 0) as u64;
                self.stats.step += 1;
                self.stats.step_ext += (pc >= 0x20_0000) as u64;
                let total = c + self.cost.total();
                self.emit(TraceEvent::Retired {
                    pc,
                    cycles: total,
                    cost: self.cost,
                    loop_end,
                });
                Ok(total)
            }
            Err(MemErr::Stall) => {
                self.poll_epoch += 1;
                Err(Stop::Budget)
            }
            Err(MemErr::Fault(f)) => Err(Stop::Halt(format!(
                "{:?} memory access at {:#x} (pc {pc:#x})",
                f.region, f.addr
            ))),
        }
    }

    // ------------------------------------------------------------------ execution

    // TRLC-LINKS: REQ-SIM-002
    /// Execute `insn` at `at`. Returns its cycle count (always 1: the cost of stalls and lost
    /// branch cycles is in `self.cost`).
    fn exec(&mut self, at: InsnAt, insn: &Insn, bus: &mut dyn SharcBus) -> Result<u32, MemErr> {
        let was_slot = self.core.delay.is_some();
        let info = self.exec_prologue(insn);
        // SHARC+: the 11-stage stall model replaces the 5-stage DAG and hazard rules
        let plus_lb = self.plus_prologue(insn, &info);
        // the block of a DM-bus data access, from the registers before the instruction
        let dm_blk = self.dm_block(insn);
        self.lint_same_dag(at.pc, insn);
        let e = Ex {
            at,
            insn,
            c: self.exec_conds(insn),
        };
        // ---- compute (reads the state before the instruction)
        let mut p = self.compute_writes(&e);
        // ---- data moves (memory reads/writes now; register writes collected)
        self.data_moves(&e, &mut p, bus)?;
        // ---- register transfers read their sources before any result is written (PGR 2-6)
        let pre = self.pre_read(&e);
        self.commit(p, bus);
        if self.plus.is_some() {
            self.plus_after(e.c.cx || e.c.cy);
        }
        // ---- kind-specific
        let (flow, emu_idle) = self.exec_kind(&e, pre, bus)?;
        // ---- sequencing
        let next = self.next_pc(&e, flow, was_slot);
        self.access_conflicts(&e, FetchAfter { dm_blk, next }, bus);
        // history for arithmetic loops (only needed while one is active)
        self.record_hist();
        self.core.pc = next;
        self.core.insns += 1;
        self.finish_insn(insn, e.c.ex, &info);
        if let Some(lb) = plus_lb {
            let ended = Ended {
                pc: at.pc,
                insn,
                info: &info,
                ex: e.c.ex,
                lb,
            };
            self.plus_end(&ended);
        }
        if emu_idle && self.software_breakpoints {
            self.halt.get_or_insert(Stop::EmuIdle);
        } else if emu_idle {
            self.side.report(format!("EMUIDLE at {:#x}", at.pc));
        }
        Ok(1)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// DAG load stalls, the DAG write history and hazard stalls; the compute's register use.
    fn exec_prologue(&mut self, insn: &Insn) -> ComputeInfo {
        self.cost.dag += self.dag_stall(insn);
        self.core.dag_written[1] = self.core.dag_written[0];
        self.core.dag_written[0] = [0; 4];
        let info = compute_info(&insn.op);
        self.hazards(insn, &info);
        info
    }

    // TRLC-LINKS: REQ-SIM-002
    /// SHARC+: the stall model's cost of the instruction replaces the DAG and hazard stalls;
    /// the loop state before it.
    fn plus_prologue(
        &mut self,
        insn: &Insn,
        info: &ComputeInfo,
    ) -> Option<plus_timing::LoopBefore> {
        self.plus.as_ref()?;
        self.cost.dag = 0;
        self.cost.hazard = self.plus_begin(insn, info);
        Some(self.plus_loop_before())
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The conditions of the instruction in each PE.
    fn exec_conds(&self, insn: &Insn) -> Conds {
        let simd = self.core.simd();
        let cx = self.cond(insn.cond, 0);
        let cy = simd && self.cond(insn.cond, 1);
        let bcond = cx && (!simd || cy);
        let els = matches!(
            insn.kind,
            Kind::Branch { els: true, .. } | Kind::Return { els: true, .. }
        );
        // compute and moves: per-PE condition, inverted for ELSE clauses (PGR table 4-50)
        let (ex, ey) = if els {
            (!cx, simd && !(self.cond(insn.cond, 1)))
        } else {
            (cx, cy)
        };
        Conds {
            simd,
            cx,
            cy,
            ex,
            ey,
            bcond,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The compute results of each PE where its condition holds.
    fn compute_writes(&self, e: &Ex) -> Pending {
        let mode = self.mode();
        let op = &e.insn.op;
        let run = |pe: usize, go: bool| {
            (go && *op != Op::None).then(|| pe::exec(&self.core.pe[pe], op, mode))
        };
        let (wx, wy) = (run(0, e.c.ex), run(1, e.c.ey));
        let (wx, wy) = if self.plus.is_some() {
            let f = |k: usize, w: Option<PeWrites>| {
                w.map(|mut w| {
                    self.plus_compute(k, &mut w, mode);
                    w
                })
            };
            (f(0, wx), f(1, wy))
        } else {
            (wx, wy)
        };
        Pending {
            wx,
            wy,
            regw: Small::new(),
            dag_upd: Small::new(),
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The data moves: memory accesses now, register writes into `p`.
    fn data_moves(
        &mut self,
        e: &Ex,
        p: &mut Pending,
        bus: &mut dyn SharcBus,
    ) -> Result<(), MemErr> {
        // type 1: the DM access is complete before the PM access to the same block (PGR 7-20)
        let mut dm = Small::new();
        for (mv, regw) in e.insn.mv.iter().zip([&mut dm, &mut p.regw]) {
            if let Some(mv) = mv {
                let pm = PlusMove {
                    mv,
                    ex: e.c.ex,
                    ey: e.c.ey,
                    simd: e.c.simd,
                };
                let mut out = MoveOut {
                    regw,
                    dag_upd: &mut p.dag_upd,
                };
                self.do_move(pm, &mut out, bus)?;
            }
        }
        // written last, so the register loads of DM (DAG1) win (PGR 2-6)
        for &w in dm.iter() {
            p.regw.push(w);
        }
        self.judge_same_word(e);
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-009
    /// Watch the instructions whose DM and PM accesses meet in one word (`SHARC_SAME_WORD=1`): each
    /// place is reported once and kept in `same_word`. Those that could meet take the general path.
    pub fn watch_same_word(&mut self) {
        self.same_word = Some(Box::default());
        self.blocks = vec![None; BCACHE];
    }

    // TRLC-LINKS: REQ-SIM-009
    /// Reports the accesses of `e` if they met here for the first time.
    fn judge_same_word(&mut self, e: &Ex) {
        let met = self.same_word.as_mut().and_then(|w| w.judge(e.at.pc));
        if let Some(met) = met {
            let msg = format!("{met} at {:#x}: {}", e.at.pc, e.insn);
            eprintln!("sharc: {msg}");
            self.side.report(msg);
        }
    }

    // TRLC-LINKS: REQ-SIM-009
    /// Notes the words that access `a` reaches, for `judge_same_word`.
    fn note_same_word(&mut self, a: &MoveAccess) {
        let mem = &self.side.mem;
        let Some(watch) = &mut self.same_word else {
            return;
        };
        let second = if a.pm.mv.write {
            a.second_store().map(|_| a.addr.wrapping_add(a.k))
        } else {
            a.second_load()
        };
        let words = [a.pm.ex.then_some(a.addr), second]
            .map(|at| at.and_then(|at| Some((at, same_word::place_in(at, a.w, mem)?))));
        watch.note(Access {
            pm: a.pm.mv.pm,
            write: a.pm.mv.write,
            words,
        });
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The sources of a register transfer or swap, read before any result is written.
    fn pre_read(&self, e: &Ex) -> PreRead {
        let pc = e.at.pc;
        match e.insn.kind {
            Kind::UregMove { dst, src } => {
                let v = self.core.ureg_read(src, &self.side, pc);
                let vy = dst.complement().map(|d| {
                    (
                        d,
                        self.core
                            .ureg_read(src.complement().unwrap_or(src), &self.side, pc),
                    )
                });
                PreRead::Ureg(UregXfer { dst, v, vy })
            }
            Kind::Swap { dreg, cdreg } => PreRead::Swap(
                self.core.pe[0].r[dreg as usize],
                self.core.pe[1].r[cdreg as usize],
            ),
            _ => PreRead::None,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Commit the compute results, then the move results (higher precedence).
    fn commit(&mut self, p: Pending, bus: &mut dyn SharcBus) {
        if let Some(w) = p.wx {
            w.commit(&mut self.core.pe[0]);
        }
        if let Some(w) = p.wy {
            w.commit(&mut self.core.pe[1]);
        }
        for &RegW { reg, val } in p.regw.iter() {
            self.core.ureg_write(RegW { reg, val }, &mut self.side, bus);
            if is_mode_reg(reg) {
                self.cost.mode += self.machine().extra(Extra::ModeWrite);
            }
        }
        for &(ix, v) in p.dag_upd.iter() {
            self.core.dag.i[ix] = v;
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The kind-specific part of the instruction: its flow and whether it is EMUIDLE.
    fn exec_kind(
        &mut self,
        e: &Ex,
        pre: PreRead,
        bus: &mut dyn SharcBus,
    ) -> Result<(Flow, bool), MemErr> {
        match e.insn.kind {
            Kind::Plain | Kind::Nop => Ok((Flow::Seq, false)),
            Kind::EmuIdle => Ok((Flow::Seq, true)),
            Kind::Branch { .. } | Kind::Return { .. } | Kind::Cjump(_) => {
                Ok((self.exec_transfer(e, bus), false))
            }
            Kind::Do { .. } | Kind::Stack(_) | Kind::Idle | Kind::Rframe => {
                self.exec_sequencer(e, bus).map(|()| (Flow::Seq, false))
            }
            _ => {
                self.exec_register(e, pre, bus);
                Ok((Flow::Seq, false))
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Branches, returns and CJUMP.
    fn exec_transfer(&mut self, e: &Ex, bus: &mut dyn SharcBus) -> Flow {
        match e.insn.kind {
            Kind::Branch { .. } => self.exec_branch(e, bus),
            Kind::Return { .. } => self.exec_return(e),
            Kind::Cjump(t) => self.exec_cjump(e, t),
            _ => Flow::Seq,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// DO, stack operations, IDLE and RFRAME.
    fn exec_sequencer(&mut self, e: &Ex, bus: &mut dyn SharcBus) -> Result<(), MemErr> {
        match e.insn.kind {
            Kind::Do { .. } => self.exec_do(e, bus),
            Kind::Stack(s) => self.exec_stack(s, e.at.seq()),
            Kind::Idle => self.exec_idle(e.at.seq(), bus),
            Kind::Rframe => return self.exec_rframe(bus),
            _ => {}
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Register transfers, swaps, MODIFY, immediate loads and bit operations.
    fn exec_register(&mut self, e: &Ex, pre: PreRead, bus: &mut dyn SharcBus) {
        match (e.insn.kind, pre) {
            (Kind::UregMove { .. }, PreRead::Ureg(x)) => {
                self.cost.mode += self.ureg_move(x, &e.c, bus);
            }
            (Kind::Swap { dreg, cdreg }, PreRead::Swap(r, s)) => {
                self.exec_swap((dreg, cdreg), (r, s), &e.c)
            }
            (Kind::Modify { .. }, _) => self.exec_modify(e),
            (Kind::LoadImm { .. }, _) => self.exec_load_imm(e, bus),
            (Kind::Bit { .. }, _) => self.exec_bit(e, bus),
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A taken branch or call (`bcond`): the call's return address, loop abort (LA) and clear
    /// interrupt (CI).
    fn exec_branch(&mut self, e: &Ex, bus: &mut dyn SharcBus) -> Flow {
        let Kind::Branch {
            call,
            la,
            db,
            ci,
            target,
            ..
        } = e.insn.kind
        else {
            return Flow::Seq;
        };
        if !e.c.bcond {
            return Flow::Seq;
        }
        let pc = e.at.pc;
        let t = self.target(pc, target);
        if call {
            self.push_call(e.at, db, bus);
        } else {
            self.lint_jump(pc, t, la);
        }
        if la {
            self.cost.loops += 1; // JUMP (LA) stalls one cycle (PGR 4-119)
                                  // loop abort: pop the loop and PC stacks once (PGR 4-71)
            self.core.loop_pop();
            self.core.pc_pop();
        }
        if ci {
            self.clear_interrupt();
        }
        self.branch(t, db)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Push the return address of a call (after the delay slots of a delayed one).
    fn push_call(&mut self, at: InsnAt, db: bool, bus: &mut dyn SharcBus) {
        let ret = if db {
            self.after_slots(at, bus)
        } else {
            at.seq()
        };
        self.core.pc_push(ret | 1 << 24);
        if !db {
            self.watch_call(at.pc);
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A taken RTS or RTI (`bcond`).
    fn exec_return(&mut self, e: &Ex) -> Flow {
        let Kind::Return { rti, db, lr, .. } = e.insn.kind else {
            return Flow::Seq;
        };
        if !e.c.bcond {
            return Flow::Seq;
        }
        if !rti {
            self.lint_return(lr);
            self.lint_rts_in_loop(e.at.pc);
        }
        let t = self.core.pc_pop() & 0xFF_FFFF;
        if self.core.loop_top().is_some_and(|l| l.end() == t) {
            self.cost.loops += 1; // return to a loop's last instruction (PGR 4-119)
        }
        if rti {
            self.rti();
        }
        self.branch(t, db)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// RTS inside a loop body returns to the loop's top (the PC stack top).
    fn lint_rts_in_loop(&mut self, pc: u32) {
        let Some((top, end)) = self.loop_range() else {
            return;
        };
        if (top..=end).contains(&pc) {
            self.violate(Violation {
                rule: LoopRule::LoopAbort,
                pc,
                top,
                end,
            });
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// PGR table 9-2: JUMP (DB), R2 = I6 (S2 = I6 in SIMD), I6 = I7.
    fn exec_cjump(&mut self, e: &Ex, t: Target) -> Flow {
        let target = self.target(e.at.pc, t);
        let i6 = self.core.dag.i[6];
        self.core.pe[0].r[2] = (i6 as u64) << 8;
        if e.c.simd {
            self.core.pe[1].r[2] = (i6 as u64) << 8;
        }
        self.core.dag.i[6] = self.core.dag.i[7];
        self.core.dag_written[0][0] |= 1 << 6;
        self.branch(target, true)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// DO UNTIL: PGR 4-46: top of loop on the PC stack; end address, termination and type on
    /// the loop address stack; LCNTR onto the loop counter stack.
    fn exec_do(&mut self, e: &Ex, bus: &mut dyn SharcBus) {
        let Kind::Do { count, term, rel } = e.insn.kind else {
            return;
        };
        let pc = e.at.pc;
        let f1 = self.plus_f1_do();
        let end = pc.wrapping_add(rel.cast_unsigned()) & 0xFF_FFFF;
        let counted = self.load_loop_count(count, pc);
        let counter = counted || term == Cond::LCE;
        let len = end.wrapping_sub(pc);
        let kind = loop_kind(counter, len);
        let lint = LoopLint {
            top: e.at.seq(),
            end,
            counter,
            count: self.core.lcntr,
            f1,
        };
        self.lint_loop(lint, bus);
        self.core.pc_push(e.at.seq());
        let lc = self.core.lcntr;
        self.core.loop_push(LoopEntry {
            laddr: end | (term.0 as u32) << 24 | kind << 29,
            count: lc,
        });
        self.plus_loop_pushed(crate::plus::LoopMode { f1, count: lc });
        if counter && matches!(len, 1 | 2 | 4) {
            self.cost.loops += 1; // PGR 4-119
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Load LCNTR from the count of a type 12 DO; whether there is one.
    fn load_loop_count(&mut self, count: Option<sharc_isa::insn::LoopCount>, pc: u32) -> bool {
        let Some(c) = count else {
            return false;
        };
        self.core.lcntr = match c {
            sharc_isa::insn::LoopCount::Imm(n) => n as u32,
            sharc_isa::insn::LoopCount::Ureg(u) => self.core.ureg_read(u, &self.side, pc).to_w32(),
        };
        true
    }

    // TRLC-LINKS: REQ-SIM-002
    /// PUSH/POP of the loop, status and PC stacks, FLUSH CACHE.
    fn exec_stack(&mut self, s: sharc_isa::insn::StackOps, seq: u32) {
        self.stack_loop(s);
        self.stack_status(s);
        if s.push_pc {
            self.core.pc_push(seq);
        }
        if s.pop_pc {
            self.core.pc_pop();
        }
        if s.flush_cache {
            self.core.icache.flush();
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// PUSH LOOP (the current loop entry with LCNTR) and POP LOOP.
    fn stack_loop(&mut self, s: sharc_isa::insn::StackOps) {
        if s.push_loop {
            let lc = self.core.lcntr;
            let e = LoopEntry {
                laddr: self.core.loop_top().map_or(0, |l| l.laddr),
                count: lc,
            };
            let mode = self.plus_loop_top();
            self.core.loop_push(e);
            self.plus_loop_pushed(mode);
        }
        if s.pop_loop {
            self.core.loop_pop();
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// PUSH STS and POP STS.
    fn stack_status(&mut self, s: sharc_isa::insn::StackOps) {
        if s.push_sts {
            self.core.sts_push();
            self.cost.mode += 1;
        }
        if s.pop_sts {
            self.core.sts_pop();
            self.cost.mode += 1;
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// IDLE: the sequencer has fetched the next instructions before suspending (PGR table
    /// 4-12); a delay slot after IDLE executes the word fetched then (loader manual 5-31: the
    /// IVT DMA overwrites the kernel while it idles). A word a loop has fetched before a store
    /// rewrote it stays the one fetched.
    fn exec_idle(&mut self, seq: u32, bus: &mut dyn SharcBus) {
        self.core.idle = true;
        let now = self.core.insns;
        let mut words = Vec::with_capacity(3);
        let mut a = seq;
        for at in now + 1..=now + 3 {
            let fetched = self.core.loop_word(at, a);
            let Some((w, v)) = fetched.or_else(|| self.fetch(a, bus).ok()) else {
                break;
            };
            let n = if v {
                self.decode(w, v).map_or(1, |i| i.size() as u32)
            } else {
                1
            };
            let kind = if v {
                PrefetchKind::Visa
            } else {
                PrefetchKind::Isa
            };
            words.push(Prefetch {
                addr: a,
                word: w,
                kind,
            });
            a += n;
        }
        self.core.prefetch = words;
    }

    // TRLC-LINKS: REQ-SIM-002
    /// RFRAME: I7 = I6, I6 = DM(0, I6).
    fn exec_rframe(&mut self, bus: &mut dyn SharcBus) -> Result<(), MemErr> {
        let i6 = self.core.dag.i[6];
        let w = self.core.width_for(None, i6, false);
        let v = self
            .core
            .mem_read(Xfer { addr: i6, w }, &mut self.side, bus)?;
        self.core.dag.i[7] = i6;
        self.core.dag.i[6] = v as u32;
        self.core.dag_written[0][0] |= 1 << 6 | 1 << 7;
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-002
    /// SWAP (PGR table 4-40): `regs` (Rx in PEx, its complement in PEy) take `vals` (read
    /// before the instruction) crosswise.
    fn exec_swap(&mut self, regs: (u8, u8), vals: (u64, u64), c: &Conds) {
        let ((dreg, cdreg), (r, s)) = (regs, vals);
        if c.cx {
            self.core.pe[0].r[dreg as usize] = s;
        }
        if if c.simd { c.cy } else { c.cx } {
            self.core.pe[1].r[cdreg as usize] = r;
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// MODIFY/BITREV: type 7 is conditional (OR of both PEs in SIMD, PGR table 4-39), type
    /// 19 not.
    fn exec_modify(&mut self, e: &Ex) {
        let Kind::Modify {
            is,
            id,
            m,
            imm,
            bitrev,
        } = e.insn.kind
        else {
            return;
        };
        if m.is_some() && !(e.c.cx || e.c.cy) {
            return;
        }
        let (is, id) = (is as usize, id as usize);
        let v = self.modified(is, ModifyBy { m, imm, bitrev });
        self.core.dag.i[id] = v;
        self.core.dag_written[0][0] |= 1 << id;
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Index register `is` modified as `by` says.
    fn modified(&mut self, is: usize, by: ModifyBy) -> u32 {
        let sh = if self.plus.is_some() {
            self.plus_modify_shift(is)
        } else {
            0
        };
        match by.m {
            Some(m) => self.core.dag_update(is, self.core.dag.m[m as usize], true),
            None if by.bitrev => {
                Core::bitrev(self.core.dag.i[is].wrapping_add(by.imm.cast_unsigned()))
            }
            None if sh != 0 => {
                let step = crate::core::DagStep {
                    m: (by.imm.cast_unsigned()).wrapping_shl(sh),
                    l: self.core.dag.l[is].wrapping_shl(sh),
                    force_circ: true,
                };
                self.core.dag_step(is, step)
            }
            None => self.core.dag_update(is, by.imm.cast_unsigned(), true),
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Type 17 immediate load of a register (and its complement in SIMD).
    fn exec_load_imm(&mut self, e: &Ex, bus: &mut dyn SharcBus) {
        let Kind::LoadImm { dst, data } = e.insn.kind else {
            return;
        };
        self.core.ureg_write(
            RegW {
                reg: dst,
                val: Uv::W32(data),
            },
            &mut self.side,
            bus,
        );
        if let (true, Some(c)) = (e.c.simd, dst.complement()) {
            self.core.ureg_write(
                RegW {
                    reg: c,
                    val: Uv::W32(data),
                },
                &mut self.side,
                bus,
            );
        }
        if is_mode_reg(dst) {
            self.cost.mode += self.machine().extra(Extra::ModeWrite);
        }
        self.core.dag_written[0][(dst.group().wrapping_sub(1) & 3) as usize] |=
            if dst.is_dag() { 1 << dst.index() } else { 0 };
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Type 18 bit operation (and on the complement register in SIMD).
    fn exec_bit(&mut self, e: &Ex, bus: &mut dyn SharcBus) {
        let Kind::Bit { op, sreg, data } = e.insn.kind else {
            return;
        };
        let b = BitAt {
            op,
            sreg,
            data,
            pc: e.at.pc,
        };
        self.bit_op(b, false, bus);
        if let (true, Some(c)) = (e.c.simd, sreg.complement()) {
            self.bit_op(BitAt { sreg: c, ..b }, true, bus);
        }
        self.cost.mode += sharc_isa::machine::bit_op_extra(self.machine(), (op, sreg, data));
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The address of the next instruction: a non-delayed branch's target, the target of a
    /// delayed branch after its last slot, the loop top at a loop end that goes back, or the
    /// next one in sequence.
    fn next_pc(&mut self, e: &Ex, flow: Flow, was_slot: bool) -> u32 {
        if let Flow::Jump(t) = flow {
            // a non-delayed branch, return or RTI loses three cycles: the pipeline is
            // flushed and the effect latency of every write so far (one cycle, PGR A-31
            // tables A-10/A-11) has passed at the target
            self.core.latent.clear();
            self.core.prefetch.clear();
            return t;
        }
        if was_slot {
            if let Some(t) = self.end_slot() {
                return t;
            }
        }
        self.loop_back(e.at.pc).unwrap_or(e.at.seq())
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A delay slot executed: the delayed branch's target after the last one.
    fn end_slot(&mut self) -> Option<u32> {
        let d = self.core.delay?;
        if d.slots <= 1 {
            self.core.delay = None;
            return Some(d.target);
        }
        self.core.delay = Some(Delay {
            slots: d.slots - 1,
            target: d.target,
        });
        None
    }

    // TRLC-LINKS: REQ-SIM-002
    /// At the end of the innermost loop: the loop top when the loop goes back.
    fn loop_back(&mut self, pc: u32) -> Option<u32> {
        let e = self.core.loop_top()?;
        if e.end() != pc {
            return None;
        }
        let c = self.loop_end(e)?;
        self.cost.loops += c;
        Some(self.core.pcstk_top() & 0xFF_FFFF)
    }

    // TRLC-LINKS: REQ-SIM-002, REQ-SIM-108
    /// Fetch conflicts of the instruction's data accesses (where its condition holds), from
    /// internal code only: with the fetch of n+2 (PGR 4-80), n+5 on the SHARC+ (PRM 4-48).
    fn access_conflicts(&mut self, e: &Ex, a: FetchAfter, bus: &mut dyn SharcBus) {
        let pm = e.insn.mv.iter().flatten().any(|m| m.pm);
        if !conflicts_apply(e, pm || a.dm_blk.is_some()) {
            return;
        }
        let (f, w) = self.conflict_fetch(e.at, a.next, bus);
        if pm {
            let m2 = self.core.eff_mode2();
            self.cost.hazard += self.core.icache.pm_conflict(m2, f, w);
        }
        if a.dm_blk.is_some() {
            self.cost.hazard += self.fetch_block_conflict(e.at.pc, f, a.dm_blk);
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    fn record_hist(&mut self) {
        self.core.hist.rotate_right(1);
        self.core.hist[0] = crate::core::CondSnap {
            astat: [self.core.pe[0].astat_read(), self.core.pe[1].astat_read()],
            // the FLAGS pin view is only needed by arithmetic loops (FLAGx_IN terminations)
            flags: if self
                .core
                .loop_top()
                .is_some_and(|l| l.term() != 15 && l.term() != 31)
            {
                self.core.flags_read(&self.side)
            } else {
                self.core.flags
            },
            curlcntr: self.core.loop_top().map_or(0xFFFF_FFFF, |l| l.count),
        };
    }

    // TRLC-LINKS: REQ-SIM-002
    fn finish_insn(&mut self, insn: &Insn, ex: bool, info: &ComputeInfo) {
        self.core.prev = crate::core::PrevInsn {
            alu_mul_dst: if ex { info.alu_mul_dst } else { 0 },
            fmul: ex && info.fmul,
            compute: (ex && info.any) || matches!(insn.kind, Kind::Bit { .. }),
            mul: ex && info.mul,
            iop_write: self.iop_write(insn),
        };
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The instruction wrote a peripheral register: a store to one, or a store while IOP
    /// access cycles were charged.
    fn iop_write(&self, insn: &Insn) -> bool {
        peripheral_store(insn) || (self.cost.iop > 0 && insn.mv.iter().flatten().any(|m| m.write))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// End-of-loop processing for the instruction at the loop end address. Returns `Some(extra
    /// cycles)` when the loop goes back to the top, `None` when it terminates (stacks popped).
    fn loop_end(&mut self, e: LoopEntry) -> Option<u32> {
        let term = Cond(e.term());
        let done = if term == Cond::LCE {
            self.count_down(e)
        } else if term == Cond::TRUE {
            false // FOREVER
        } else {
            self.arith_loop_done(term)
        };
        if !done {
            return Some(0);
        }
        self.core.loop_pop();
        self.core.pc_pop();
        if term != Cond::LCE {
            // two fetched instructions are flushed on arithmetic loop exit (PGR 4-58)
            self.cost.loops += 2;
        }
        None
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Counter loop: CURLCNTR == 1 expires; else decrement (PGR 4-51; the hardware does this
    /// when the end instruction is fetched, open question #loop-early).
    fn count_down(&mut self, e: LoopEntry) -> bool {
        if e.count == 1 {
            return true;
        }
        if let Some(i) = self.core.lsp.checked_sub(1) {
            self.core.loops[i].count = e.count.wrapping_sub(1);
        }
        false
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Arithmetic loop: the condition on the status after the instruction executed three
    /// instructions before this one (PGR 4-53 table 4-15, 4-58, loader manual 5-32), in both
    /// PEs in SIMD.
    fn arith_loop_done(&self, term: Cond) -> bool {
        let simd = self.core.simd();
        let h = self.core.hist[2];
        let m1 = self.core.eff_mode1();
        let st = |astat: u32| CondState {
            astat,
            flags: h.flags,
            curlcntr: h.curlcntr,
            mode1: m1,
        };
        let c14 = self.core.spec().isa.cond14;
        let tx = cond_on_chip(term, st(h.astat[0]), c14);
        let ty = cond_on_chip(term, st(h.astat[1]), c14);
        tx && (!simd || ty)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Branch target address.
    fn target(&self, pc: u32, t: Target) -> u32 {
        match t {
            Target::Abs(a) => a & 0xFF_FFFF,
            Target::Rel(r) => pc.wrapping_add(r.cast_unsigned()) & 0xFF_FFFF,
            Target::Indirect { i, m } => {
                self.core.dag.i[i as usize].wrapping_add(self.core.dag.m[m as usize]) & 0xFF_FFFF
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Address of instruction n+2 after the instruction at `at` (sequential) and its word.
    pub(super) fn n_plus_2(&mut self, at: InsnAt, bus: &mut dyn SharcBus) -> (u32, u64) {
        let n1 = at.pc + at.size;
        let n2 = n1 + self.seq_size(n1, bus);
        (n2, self.peek_word(n2, bus).map_or(0, |x| x.0))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Size of the instruction at `pc` for sequential fetch (a VISA parcel count, else 1).
    pub(super) fn seq_size(&mut self, pc: u32, bus: &mut dyn SharcBus) -> u32 {
        match self.peek_word(pc, bus) {
            Ok((w, true)) => self.decode(w, true).map_or(1, |i| i.size() as u32),
            _ => 1,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A data move of a DAG register through an index register of the same DAG (PGR 9-13,
    /// 9-56, 6-17): stores and post-modify self-loads are errors, other loads warnings.
    fn lint_same_dag(&mut self, pc: u32, insn: &Insn) {
        for m in insn.mv.iter().flatten() {
            if let Some(rule) = self.same_dag_rule(m) {
                self.violate(Violation {
                    rule,
                    pc,
                    top: 0,
                    end: 0,
                });
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The rule a move of a DAG register through an index register of its own DAG breaks
    /// (a load counted in `same_dag_loads`).
    fn same_dag_rule(&mut self, m: &Move) -> Option<LoopRule> {
        let (MoveReg::Reg(u), Some(i)) = (m.reg, m.addr.ireg()) else {
            return None;
        };
        if !matches!(u.group(), 1..=4) || (u.index() < 8) != (i < 8) {
            return None;
        }
        let post = matches!(m.addr, Addr::Post { .. } | Addr::PostImm { .. });
        Some(if m.write {
            LoopRule::SameDagStore
        } else if post && u.group() == 1 && u.index() == i {
            LoopRule::SameDagPostLoad
        } else {
            self.same_dag_loads += 1;
            LoopRule::SameDagLoad
        })
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The internal memory block of the instruction's DM-bus data access, if any (addresses
    /// from the registers before the instruction).
    fn dm_block(&self, insn: &Insn) -> Option<u32> {
        let d = &self.core.dag;
        insn.mv.iter().flatten().filter(|m| !m.pm).find_map(|m| {
            let a = match m.addr {
                Addr::Post { i, .. } | Addr::PostImm { i, .. } => d.i[i as usize],
                Addr::Pre { i, m } => d.i[i as usize].wrapping_add(d.m[m as usize]),
                Addr::PreImm { i, imm } => d.i[i as usize].wrapping_add(imm.cast_unsigned()),
                Addr::Abs(a) => a,
            };
            fast::mem_block(a)
        })
    }

    // TRLC-LINKS: REQ-SIM-002, REQ-SIM-108
    /// A DM-bus data access to the internal block the sequencer fetches from: the block is
    /// single-ported, DM wins and the fetch (`fetch`: of n+2, n+5 on the SHARC+, as for the
    /// PM-bus conflict) takes the next cycle; the cache does not help (PGR 4-83 "Block
    /// Conflicts", 7-20 rule 1; PRM 7-13 priorities 2 and 4). One cycle. Internal code only
    /// (open question #fetch-block).
    fn fetch_block_conflict(&mut self, pc: u32, fetch: u32, dm_blk: Option<u32>) -> u32 {
        let hit = fast::mem_block(fetch) == dm_blk;
        if hit {
            self.count_fb_stall(pc, 1);
        }
        hit as u32
    }

    // TRLC-LINKS: REQ-SIM-002, REQ-SIM-010
    /// Count `n` fetch-block conflict stalls of the instruction at `pc` (`SHARC_STATS`).
    #[inline]
    pub(crate) fn count_fb_stall(&mut self, pc: u32, n: u64) {
        if let Some(m) = &mut self.fb_stalls {
            *m.entry(pc).or_insert(0) += n;
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The instruction word at `pc` without timing or cache effects.
    fn peek_word(&mut self, pc: u32, bus: &mut dyn SharcBus) -> Result<(u64, bool), Stop> {
        match mem::space(pc) {
            Space::Ext => {
                let visa = self.ext_is_visa(pc);
                let w = match self.side.ext.as_mut() {
                    Some(e) => e.fetch(pc, visa),
                    None => bus.ext_fetch(pc, visa, &mut self.side),
                };
                w.map(|w| (w, visa))
                    .ok_or_else(|| Stop::Halt(format!("external instruction fetch at {pc:#x}")))
            }
            _ => self.fetch(pc, bus),
        }
    }

    // ------------------------------------------------------------------ PGR rules

    // TRLC-LINKS: REQ-SIM-002
    /// Record a violation; report each distinct one once; in strict mode a rule with undefined
    /// behaviour stops the run after this instruction.
    fn violate(&mut self, v: Violation) {
        let msg = v.message();
        if !self.violations.contains(&v) {
            self.report_violation(v, &msg);
        }
        if self.strict && v.rule.undefined() && self.halt.is_none() {
            self.halt = Some(Stop::Halt(msg));
        }
    }

    // TRLC-LINKS: REQ-SIM-009
    /// Keep (up to 1000) and report a violation seen for the first time.
    fn report_violation(&mut self, v: Violation, msg: &str) {
        if self.violations.len() < 1000 {
            self.violations.push(v);
        }
        let kind = if self.strict && v.rule.undefined() {
            "error"
        } else {
            "warning"
        };
        eprintln!("sharc: {kind}: {msg}");
        self.side.report(msg.to_string());
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The innermost active loop's (top, end), the top from the PC stack, when the code now
    /// running belongs to that loop's frame. A subroutine or ISR entered from inside the loop
    /// has pushed a return address over the loop's top-of-loop entry: PCSTK bit 24 (pushed by
    /// a CALL) or bit 25 (pushed by interrupt servicing) is set in it, never in an entry
    /// pushed by DO (PGR table A-3, 4-46). That code is not in the loop body (the termination
    /// check compares fetch addresses with the loop stack's end address only, PGR 4-67), so no
    /// range then: its branches neither leave nor stay in the loop.
    fn loop_range(&self) -> Option<(u32, u32)> {
        let l = self.core.loop_top()?;
        let top = self.core.pcstk_top();
        if top & (1 << 24 | 1 << 25) != 0 {
            return None;
        }
        Some((top & 0xFF_FFFF, l.end()))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Whether a jump from `pc` to `t` leaves the innermost loop's body.
    pub(super) fn leaves_loop(&self, pc: u32, t: u32) -> bool {
        self.loop_range()
            .is_some_and(|(top, end)| (top..=end).contains(&pc) && !(top..=end).contains(&t))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A taken JUMP from `pc` to `t` (`la`: with loop abort): (LA) exactly when it leaves the
    /// loop (PGR type 8).
    fn lint_jump(&mut self, pc: u32, t: u32, la: bool) {
        let Some((top, end)) = self.loop_range() else {
            if la {
                let (top, end) = (0, 0);
                let rule = LoopRule::LoopAbort;
                self.violate(Violation { rule, pc, top, end });
            }
            return;
        };
        let rule = if la {
            self.la_rule(t, top, end)
        } else {
            self.leaves_loop(pc, t).then_some(LoopRule::LoopAbort)
        };
        if let Some(rule) = rule {
            self.violate(Violation { rule, pc, top, end });
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The rule a JUMP (LA) to `t` from the loop `top..=end` breaks: a target inside the loop,
    /// or the last instruction of an arithmetic outer loop.
    fn la_rule(&self, t: u32, top: u32, end: u32) -> Option<LoopRule> {
        if (top..=end).contains(&t) {
            return Some(LoopRule::LoopAbort);
        }
        self.to_outer_arith_end(t).then_some(LoopRule::LaToOuterEnd)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// `t` is the end of the next outer loop, an arithmetic one.
    fn to_outer_arith_end(&self, t: u32) -> bool {
        let lsp = self.core.lsp;
        if lsp < 2 {
            return false;
        }
        let outer = self.core.loops[lsp - 2];
        outer.end() == t && !is_counter_or_forever(outer.term())
    }

    // TRLC-LINKS: REQ-SIM-002
    /// An immediate CALL at `pc` just pushed its return: watch it if it is among the last three
    /// instructions of a counter loop (it must return with RTS (LR), PGR 4-74).
    fn watch_call(&mut self, pc: u32) {
        let Some(l) = self.core.loop_top() else {
            return;
        };
        if l.term() != Cond::LCE.0 {
            return;
        }
        // the loop top is below the return address just pushed
        let p = self.core.pcstkp as usize;
        if p < 2 {
            return;
        }
        let top = self.core.pcstk[(p - 2).min(self.core.pcstk.len() - 1)] & 0xFF_FFFF;
        let end = l.end();
        let last3 = match self.linted.get(&(top, end)) {
            Some(e) => e.1.contains(&pc),
            None => end.wrapping_sub(pc) < 3,
        };
        if last3 && (top..=end).contains(&pc) {
            self.lr_watch.push((self.core.pcstkp, pc, top, end));
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// An RTS (`lr`: with loop reentry) about to pop the PC stack.
    fn lint_return(&mut self, lr: bool) {
        let p = self.core.pcstkp;
        while self.lr_watch.last().is_some_and(|w| w.0 > p) {
            self.lr_watch.pop();
        }
        let Some(&(d, pc, top, end)) = self.lr_watch.last() else {
            return;
        };
        if d != p {
            return;
        }
        self.lr_watch.pop();
        if !lr {
            let rule = LoopRule::CallWithoutLr;
            self.violate(Violation { rule, pc, top, end });
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The instructions of `top..=end` (`None`: the end is not an instruction boundary, or the
    /// body is unreadable or very long).
    fn loop_body(
        &mut self,
        top: u32,
        end: u32,
        bus: &mut dyn SharcBus,
    ) -> Option<Vec<(u32, Insn)>> {
        let mut v = Vec::new();
        let mut a = top;
        while a <= end && v.len() < 4096 {
            let (w, visa) = self.peek_word(a, bus).ok()?;
            let i = self.decode(w, visa)?;
            v.push((a, i));
            a += if visa { i.size() as u32 } else { 1 };
        }
        (v.last()?.0 == end).then_some(v)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Check a loop the DO at `top - 1` is about to start against the PGR's loop rules (4-55,
    /// 4-56, 4-70, 4-74): the nesting now, the body once per code generation.
    fn lint_loop(&mut self, l: LoopLint, bus: &mut dyn SharcBus) {
        self.lint_nesting(l.top, l.end);
        let key = (l.top, l.end);
        let gen = self.code_gen(l.top);
        if self.linted.get(&key).is_some_and(|e| e.0 == gen) {
            return;
        }
        let Some(body) = self.loop_body(l.top, l.end, bus) else {
            self.linted.insert(key, (gen, [u32::MAX; 3]));
            return;
        };
        self.linted.insert(key, (gen, last_three(&body)));
        let visa = mem::space(l.top) == Space::Sw || self.ext_is_visa(l.top);
        for k in 0..body.len() {
            self.lint_body_insn(
                &l,
                BodyAt {
                    body: &body,
                    k,
                    visa,
                },
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The loops already active around a new loop `top..=end`: a shared end, or an arithmetic
    /// outer loop ending right after it (PGR 4-70).
    fn lint_nesting(&mut self, top: u32, end: u32) {
        let outer: Vec<LoopEntry> = self.core.loops[..self.core.lsp].to_vec();
        let pc = top.wrapping_sub(1);
        for e in outer {
            let rule = if e.end() == end {
                Some(LoopRule::SharedEnd)
            } else {
                outer_arith_end_close(e, end).then_some(LoopRule::OuterArithEnd)
            };
            if let Some(rule) = rule {
                self.violate(Violation { rule, pc, top, end });
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The code generation of the memory `top` is in.
    fn code_gen(&self, top: u32) -> u64 {
        if mem::space(top) == Space::Ext {
            self.side
                .ext
                .as_ref()
                .and_then(|e| e.code_gen())
                .unwrap_or(0)
        } else {
            self.side.mem.gen()
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The loop rules of one body instruction (`b.k`), in the order they are reported.
    fn lint_body_insn(&mut self, l: &LoopLint, b: BodyAt) {
        let (a, i) = b.body[b.k];
        let n = b.body.len();
        let rules = [
            (b.visa_end(), LoopRule::VisaEnd),
            (loop_resource(&i), LoopRule::LoopResource),
            (b.last3() && bad_end_branch(&i, l, n), LoopRule::BranchAtEnd),
            (b.idle_misplaced(&i, l.counter), LoopRule::IdlePlacement),
            (b.curlcntr_load(&i, l.counter), LoopRule::CurlcntrLoad),
            (l.f1 && b.f1_window(&i), LoopRule::F1LoopFlow),
        ];
        for (hit, rule) in rules {
            if hit {
                self.violate(Violation {
                    rule,
                    pc: a,
                    top: l.top,
                    end: l.end,
                });
            }
        }
        if let Some(next) = b.lce_after_curlcntr() {
            self.violate(Violation {
                rule: LoopRule::NotLceAfterCurlcntr,
                pc: next,
                top: l.top,
                end: l.end,
            });
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Address after the two delay slots of a (DB) branch at `at`.
    fn after_slots(&mut self, at: InsnAt, bus: &mut dyn SharcBus) -> u32 {
        // the slots are in the same space as the branch: VISA in internal short-word space or
        // in external memory from 0x600000 (DS table 5)
        let mut a = at.pc + at.size;
        for _ in 0..2 {
            // the sizes only: no fetch timing and no cache update (the slots are fetched
            // normally when they execute)
            let s = match self.peek_word(a, bus) {
                Ok((w, true)) => self.decode(w, true).map_or(1, |i| i.size() as u32),
                _ => 1,
            };
            a += s;
        }
        a & 0xFF_FFFF
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Take a branch: delayed (two slots, one lost cycle) or immediate (three lost cycles).
    fn branch(&mut self, t: u32, db: bool) -> Flow {
        if let Some(d) = &mut self.core.delay {
            // a branch inside the delay slots replaces the pending target (PGR 4-23)
            d.target = t;
            return Flow::Seq;
        }
        if db {
            self.core.delay = Some(Delay {
                slots: 2,
                target: t,
            });
            self.cost.branch += 1;
            Flow::Seq
        } else {
            self.cost.branch += 3;
            Flow::Jump(t)
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// RTI: end the current interrupt (PGR 4-28).
    fn rti(&mut self) {
        if let Some(f) = self.core.isr.pop() {
            self.core.set_in_service(f.ivt, false);
            self.core.clear_latch(f.ivt);
            if f.sts {
                self.core.sts_pop();
            }
        } else if let Some(i) = (0..ivt::COUNT).find(|&i| self.core.in_service(i)) {
            self.core.set_in_service(i, false);
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// JUMP (CI): turn the current interrupt into a subroutine (PGR 4-36).
    fn clear_interrupt(&mut self) {
        if let Some(f) = self.core.isr.pop() {
            self.core.set_in_service(f.ivt, false);
            self.core.clear_latch(f.ivt);
            if f.sts {
                self.core.sts_pop();
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-002, REQ-SIM-010
    /// DAG register load stall cycles for an instruction generating addresses (PGR 4-111):
    /// two cycles after a load of the same I/B/L number (M: same register) in the previous
    /// instruction, one cycle if one instruction lies between.
    fn dag_stall(&self, insn: &Insn) -> u32 {
        let w = self.core.dag_written;
        if w[0] == [0; 4] && w[1] == [0; 4] {
            return 0;
        }
        let (regs, n) = dag_regs(insn);
        let regs = &regs[..n];
        if dag_hit(regs, &w[0]) {
            2
        } else if dag_hit(regs, &w[1]) {
            1
        } else {
            0
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Type 5 universal register transfer with SIMD semantics (PGR tables 4-40..4-44): the
    /// destination takes the source where the condition holds in PEx, the complement
    /// destination its complement source where it holds in PEy (SIMD). Returns the MODE1/MODE2
    /// write stall.
    fn ureg_move(&mut self, x: UregXfer, c: &Conds, bus: &mut dyn SharcBus) -> u32 {
        if c.cx {
            self.core.ureg_write(
                RegW {
                    reg: x.dst,
                    val: x.v,
                },
                &mut self.side,
                bus,
            );
            if x.dst.is_dag() {
                let class = (x.dst.group() - 1) as usize;
                self.core.dag_written[0][class] |= 1 << x.dst.index();
            }
        }
        if let (true, true, Some((d, vv))) = (c.simd, c.cy, x.vy) {
            self.core
                .ureg_write(RegW { reg: d, val: vv }, &mut self.side, bus);
        }
        if c.cx && is_mode_reg(x.dst) {
            self.machine().extra(Extra::ModeWrite)
        } else {
            0
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Type 18 bit operation on a system register (PGR 9-79). `y`: the PEy complement.
    fn bit_op(&mut self, b: BitAt, y: bool, bus: &mut dyn SharcBus) {
        use sharc_isa::insn::BitOp::*;
        let v = self.core.sreg_read(b.sreg, &self.side, b.pc);
        let data = b.data;
        match b.op {
            Set | Clr | Tgl => {
                let n = match b.op {
                    Set => v | data,
                    Clr => v & !data,
                    _ => v ^ data,
                };
                self.core.ureg_write(
                    RegW {
                        reg: b.sreg,
                        val: Uv::W32(n),
                    },
                    &mut self.side,
                    bus,
                );
            }
            Tst | Xor => {
                let t = if b.op == Tst {
                    v & data == data
                } else {
                    v == data
                };
                let a = &mut self.core.pe[y as usize].astat;
                if t {
                    *a |= A::BTF;
                } else {
                    *a &= !A::BTF;
                }
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// One data move with SISD/SIMD/broadcast semantics (PGR 6-25..6-28, 4-103..4-106).
    fn do_move(
        &mut self,
        pm: PlusMove,
        out: &mut MoveOut,
        bus: &mut dyn SharcBus,
    ) -> Result<(), MemErr> {
        if let Some(r) = self.plus_move(pm, out, bus) {
            return r;
        }
        let (addr, upd) = self.move_address(pm.mv);
        let a = self.move_access(pm, addr);
        if a.sp == Space::Iop {
            self.cost.iop += iop_wait(pm.mv.write, addr);
        }
        self.note_same_word(&a);
        if pm.mv.write {
            self.move_store(&a, bus)?;
        } else {
            self.move_load(&a, out, bus)?;
        }
        // post-modify: update if the condition holds in either PE (PGR 4-103)
        if let Some((iu, m)) = upd.filter(|_| pm.ex || (pm.simd && pm.ey)) {
            let n = self.core.dag_update(iu, m, false);
            out.dag_upd.push((iu, n));
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The address of a move and its post-modify (index register, modifier).
    fn move_address(&self, mv: &Move) -> (u32, Option<(usize, u32)>) {
        let c = &self.core;
        match mv.addr {
            Addr::Post { i, m } => (
                self.post_address(i),
                Some((i as usize, c.dag.m[m as usize])),
            ),
            Addr::Pre { i, m } => (c.dag.i[i as usize].wrapping_add(c.dag.m[m as usize]), None),
            Addr::PostImm { i, imm } => (
                self.post_address(i),
                Some((i as usize, imm.cast_unsigned())),
            ),
            Addr::PreImm { i, imm } => {
                (c.dag.i[i as usize].wrapping_add(imm.cast_unsigned()), None)
            }
            Addr::Abs(a) => (a, None),
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The address of a post-modify access through I`i`: bit-reversed for I0 and I8 when
    /// MODE1.BR0/BR8.
    fn post_address(&self, i: u8) -> u32 {
        let m1 = self.core.eff_mode1();
        let a = self.core.dag.i[i as usize];
        let br = match i {
            0 => m1 & M1::BR0 != 0,
            8 => m1 & M1::BR8 != 0,
            _ => false,
        };
        if br {
            Core::bitrev(a)
        } else {
            a
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// How a move at `addr` accesses memory (an unaligned forced long word raises its
    /// interrupt, PGR 7-28).
    fn move_access<'a>(&mut self, pm: PlusMove<'a>, addr: u32) -> MoveAccess<'a> {
        let mv = pm.mv;
        let m1 = self.core.eff_mode1();
        let reg = match mv.reg {
            MoveReg::Reg(u) => Some(u),
            MoveReg::Imm(_) => None,
        };
        let w = self.core.width_for(reg, addr, mv.lw);
        let sp = mem::space(addr);
        self.check_unaligned_lw(mv, addr, sp);
        let implicit_ok = pm.simd && implicit_access(w, sp) && !self.plus_explicit_only(addr);
        MoveAccess {
            pm,
            addr,
            w,
            sp,
            reg,
            comp: reg.and_then(|u| u.complement()),
            bdcst: broadcast(mv, reg, m1),
            implicit_ok,
            k: if sp == Space::Sw { 2 } else { 1 },
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// An unaligned forced long word (odd normal-word address) with MODE2.U64MAE: sticky
    /// U64MA and the illegal access interrupt (PGR 7-28).
    fn check_unaligned_lw(&mut self, mv: &Move, addr: u32, sp: Space) {
        let odd_lw = mv.lw && sp == Space::Nw && addr & 1 != 0;
        if odd_lw && self.core.eff_mode2() & M2::U64MAE != 0 {
            self.core.pe[0].stky |= S::U64MA;
            self.core.raise(ivt::IICDI);
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// An explicit store in PEx, and the implicit one of the complement (or shared DAG /
    /// immediate) in PEy. Instructions of the innermost loop that the classic 5-stage pipeline
    /// has fetched already still execute as fetched (`loop_fetches`).
    fn move_store(&mut self, a: &MoveAccess, bus: &mut dyn SharcBus) -> Result<(), MemErr> {
        let mv = a.pm.mv;
        let fetched = self.fetched_before(a);
        if a.pm.ex {
            let v = self.store_value(mv.reg, a.w);
            self.write_move_slot(
                MemWrite {
                    addr: a.addr,
                    w: a.w,
                    v,
                },
                bus,
            )?;
        }
        if let Some(src) = a.second_store() {
            let v = self.store_value(src, a.w);
            let addr = a.addr.wrapping_add(a.k);
            self.write_move_slot(MemWrite { addr, w: a.w, v }, bus)?;
        }
        for p in fetched {
            if self.code_word(p.addr).map(|w| w.0) != Some(p.word) {
                self.core.keep_loop_word(p);
            }
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The instructions in the pipeline that the store `a` may rewrite.
    fn fetched_before(&mut self, a: &MoveAccess) -> Vec<Prefetch> {
        let idle_words = !self.core.prefetch.is_empty() && !self.core.keeps_loop_words();
        if idle_words || !self.stores_in_loop(a) {
            return Vec::new();
        }
        self.loop_fetches(self.core.pc)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Whether the store `a` can reach the code of the innermost loop it is in (classic SHARC).
    fn stores_in_loop(&self, a: &MoveAccess) -> bool {
        let Some(code) = self.loop_code().filter(|_| self.plus.is_none()) else {
            return false;
        };
        let inside = |r: (u32, u32)| (r.0..=r.1).contains(&self.core.pc);
        self.loop_range().is_some_and(inside) && code.reached(a.addr, a.w, self.chip())
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The memory that holds the code of the innermost loop.
    pub(super) fn loop_code(&self) -> Option<mem::CodeSpan> {
        let (top, end) = self.loop_range()?;
        let visa = mem::space(top) == Space::Sw || self.ext_is_visa(top);
        mem::CodeSpan::new((top, end), visa, self.chip())
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The three instructions the 5-stage pipeline has fetched when the one at `pc` executes, as
    /// far as they are in the innermost loop (PGR 4-58; EE-345 listing 7 relies on it). A loop that ends before
    /// them fetches other addresses, and their entries go unused.
    fn loop_fetches(&mut self, pc: u32) -> Vec<Prefetch> {
        let Some((top, end)) = self.loop_range() else {
            return Vec::new();
        };
        let mut out = Vec::with_capacity(3);
        let mut addr = pc;
        for k in 0..4 {
            let at = self.core.insns + k;
            let fetched = self.core.loop_word(at, addr);
            let Some((word, visa)) = fetched.or_else(|| self.code_word(addr)) else {
                break;
            };
            if k > 0 {
                out.push(Prefetch {
                    addr,
                    word,
                    kind: PrefetchKind::Loop { at, visa },
                });
            }
            let size = if visa {
                self.decode(word, visa).map_or(1, |i| i.size() as u32)
            } else {
                1
            };
            addr = if addr == end { top } else { addr + size };
        }
        out
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Write one move slot. While a rewritten instruction still executes as fetched
    /// (`PrefetchKind::Loop`) and its block has switched back to 32-bit mode (e.g. `FINAL_INIT` clearing `SYSCTL.IMDW0`), a write
    /// that now lands in internal ROM or reserved space is ignored as on silicon instead of
    /// halting.
    fn write_move_slot(&mut self, wr: MemWrite, bus: &mut dyn SharcBus) -> Result<(), MemErr> {
        let r = self.core.mem_write(wr, &mut self.side, bus);
        if let Err(MemErr::Fault(f)) = r {
            if self.core.loop_word(self.core.insns, self.core.pc).is_some()
                && wr.addr == self.core.pc
                && matches!(f.region, mem::Region::Rom | mem::Region::Reserved)
            {
                return Ok(());
            }
        }
        r
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A load into a register in PEx (in either PE for a register without complement in
    /// SIMD), and the broadcast or implicit load of its complement.
    fn move_load(
        &mut self,
        a: &MoveAccess,
        out: &mut MoveOut,
        bus: &mut dyn SharcBus,
    ) -> Result<(), MemErr> {
        let Some(u) = a.reg else {
            return Ok(());
        };
        let do_x = if a.pm.simd && a.comp.is_none() {
            a.pm.ex || a.pm.ey
        } else {
            a.pm.ex
        };
        if do_x {
            let v = self.core.mem_read(
                Xfer {
                    addr: a.addr,
                    w: a.w,
                },
                &mut self.side,
                bus,
            )?;
            out.regw.push_load(self.load_value(u, a.w, v));
        }
        let (Some(cu), Some(addr)) = (a.comp, a.second_load()) else {
            return Ok(());
        };
        let v = self
            .core
            .mem_read(Xfer { addr, w: a.w }, &mut self.side, bus)?;
        out.regw.push_load(self.load_value(cu, a.w, v));
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The memory image of a register for a store of width `w`.
    fn store_value(&self, r: MoveReg, w: Width) -> u64 {
        let c = &self.core;
        let u = match r {
            MoveReg::Imm(d) => return store_imm(d, w),
            MoveReg::Reg(u) => u,
        };
        let v = c.ureg_read(u, &self.side, c.pc);
        match w {
            Width::W16 => v.to_w32() as u64 & 0xFFFF,
            Width::W32 => v.to_w32() as u64,
            Width::W48 => store48(v),
            Width::W64 => self.store64(u, v),
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The long-word image of register `u` (value `v`): the register pair of a data or DAG
    /// register, USTATx with its complement (PGR 2-13), PX itself, else `v` in both halves.
    fn store64(&self, u: Ureg, v: Uv) -> u64 {
        let c = &self.core;
        if u == Ureg::PX {
            return c.px;
        }
        let lo = v.to_w32() as u64;
        let hi: u64 = if u.is_dreg() || u.is_cdreg() || u.is_dag() {
            c.ureg_read(Ureg(u.0 ^ 1), &self.side, c.pc).to_w32() as u64
        } else if let Some(cu) = u.complement().filter(|_| u.is_sreg()) {
            c.ureg_read(cu, &self.side, c.pc).to_w32() as u64
        } else {
            lo
        };
        hi << 32 | lo
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Register writes for a load of width `w` into register `u`: the register's own and,
    /// for a long word into a data or DAG register, the neighbour's.
    fn load_value(&self, u: Ureg, w: Width, v: u64) -> LoadRegs {
        let val = match w {
            Width::W16 => Uv::W32(self.load16(v)),
            Width::W32 => Uv::W32(v as u32),
            Width::W48 => load48(u, v),
            Width::W64 => return load64(u, v),
        };
        (None, RegW { reg: u, val })
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A short word, sign-extended when MODE1.SSE.
    fn load16(&self, v: u64) -> u32 {
        if self.core.eff_mode1() & M1::SSE != 0 {
            v as u16 as i16 as i32 as u32
        } else {
            v as u16 as u32
        }
    }
}

/// The register writes of a load: the neighbour register's (written first), the register's.
type LoadRegs = (Option<RegW>, RegW);

impl Small<RegW, 8> {
    // TRLC-LINKS: REQ-SIM-002
    /// Collect the register writes of a load, in order.
    fn push_load(&mut self, (hi, lo): LoadRegs) {
        if let Some(h) = hi {
            self.push(h);
        }
        self.push(lo);
    }
}

// TRLC-LINKS: REQ-SIM-002
/// A 48-bit load: PX takes the word, a data register the 40-bit value, others the top 32 bits.
fn load48(u: Ureg, v: u64) -> Uv {
    if u == Ureg::PX {
        Uv::Px(v << 16)
    } else if u.is_dreg() || u.is_cdreg() {
        Uv::D40(v >> 8)
    } else {
        Uv::W32((v >> 16) as u32)
    }
}

// TRLC-LINKS: REQ-SIM-002
/// A long-word load: PX takes it whole; a data or DAG register the low half, the neighbour
/// register the upper half (PGR 6-7, 6-8).
fn load64(u: Ureg, v: u64) -> LoadRegs {
    if u == Ureg::PX {
        return (
            None,
            RegW {
                reg: u,
                val: Uv::Px(v),
            },
        );
    }
    let hi = (u.is_dreg() || u.is_cdreg() || u.is_dag()).then_some(RegW {
        reg: Ureg(u.0 ^ 1),
        val: Uv::W32((v >> 32) as u32),
    });
    (
        hi,
        RegW {
            reg: u,
            val: Uv::W32(v as u32),
        },
    )
}

// TRLC-LINKS: REQ-SIM-002
/// The memory image of an immediate store: uncomplemented sources replicate into both halves
/// of a long word (PGR 2-13).
fn store_imm(d: u32, w: Width) -> u64 {
    match w {
        Width::W64 => (d as u64) << 32 | d as u64,
        Width::W48 => (d as u64) << 16,
        _ => d as u64,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// The 48-bit image of a register value.
fn store48(v: Uv) -> u64 {
    match v {
        Uv::Px(p) => p >> 16,
        Uv::D40(d) => d << 8,
        Uv::W32(x) => (x as u64) << 16,
    }
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-010
/// The extra cycles of an IOP access: core registers 2 cycles, peripheral reads 8 cycles
/// (PGR table 7-2), writes none.
fn iop_wait(write: bool, addr: u32) -> u32 {
    match (write, addr >= 0x3_0000) {
        (true, _) => 0,
        (false, true) => 1,
        (false, false) => 7,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// A move of this width to this space has the implicit access of PEy in SIMD (32- and 16-bit
/// accesses to internal or external memory).
fn implicit_access(w: Width, sp: Space) -> bool {
    matches!(w, Width::W32 | Width::W16) && matches!(sp, Space::Nw | Space::Sw | Space::Ext)
}

// TRLC-LINKS: REQ-SIM-002
/// A broadcast load (PGR 6-27): a data register loaded through I1 on the DM bus with
/// MODE1.BDCST1, or through I9 on the PM bus with BDCST9.
fn broadcast(mv: &Move, reg: Option<Ureg>, m1: u32) -> bool {
    let is_d = reg.is_some_and(|u| u.is_dreg() || u.is_cdreg());
    if mv.write || !is_d {
        return false;
    }
    match (mv.addr.ireg(), mv.pm) {
        (Some(1), false) => m1 & M1::BDCST1 != 0,
        (Some(9), true) => m1 & M1::BDCST9 != 0,
        _ => false,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// The I and M registers (M: none for an immediate modifier) an instruction generates
/// addresses with, and their count.
fn dag_regs(insn: &Insn) -> ([(u8, Option<u8>); 3], usize) {
    let mut regs: [(u8, Option<u8>); 3] = [(16, None); 3];
    let mut n = 0;
    for mv in insn.mv.iter().flatten() {
        if let Some(r) = addr_dag_regs(mv.addr) {
            regs[n] = r;
            n += 1;
        }
    }
    if let Kind::Branch {
        target: Target::Indirect { i, m },
        ..
    } = insn.kind
    {
        regs[n] = (i, Some(m));
        n += 1;
    }
    if let Kind::Modify { is, m, .. } = insn.kind {
        regs[n] = (is, m);
        n += 1;
    }
    (regs, n)
}

// TRLC-LINKS: REQ-SIM-002
/// The I and M registers of an address.
fn addr_dag_regs(a: Addr) -> Option<(u8, Option<u8>)> {
    match a {
        Addr::Post { i, m } | Addr::Pre { i, m } => Some((i, Some(m))),
        Addr::PostImm { i, .. } | Addr::PreImm { i, .. } => Some((i, None)),
        Addr::Abs(_) => None,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// One of `regs` was written as recorded in `w` (I, M, L, B bits).
fn dag_hit(regs: &[(u8, Option<u8>)], w: &[u16; 4]) -> bool {
    regs.iter().any(|&(i, m)| {
        let ib = 1u16 << i;
        (w[0] | w[2] | w[3]) & ib != 0 || m.is_some_and(|m| w[1] & (1 << m) != 0)
    })
}

/// Register use of a compute, for hazard stalls.
#[derive(Clone, Copy, Debug, Default)]
pub struct ComputeInfo {
    /// Multiplier x and y operands.
    pub mul_xy: Option<(u8, u8)>,
    /// Reads a fixed-point operand.
    pub fixed: bool,
    pub fmul: bool,
    pub mul: bool,
    pub any: bool,
    /// Registers written by the ALU or multiplier.
    pub alu_mul_dst: u16,
}

// TRLC-LINKS: REQ-SIM-002
/// Classify a compute (PGR 4-111, 4-118).
pub fn compute_info(op: &Op) -> ComputeInfo {
    let c = match *op {
        Op::None => return ComputeInfo::default(),
        Op::Compute(c) => c,
        Op::Short(s) => s.to_compute(),
        Op::ShiftImm(_) => {
            return ComputeInfo {
                fixed: true,
                any: true,
                ..Default::default()
            }
        }
    };
    let mut i = ComputeInfo {
        any: true,
        ..Default::default()
    };
    alu_info(c, &mut i);
    mul_info(c, &mut i);
    i
}

// TRLC-LINKS: REQ-SIM-002
/// The register use of the ALU, shifter and dual add/subtract computes.
fn alu_info(c: sharc_isa::compute::Compute, i: &mut ComputeInfo) {
    use sharc_isa::compute::{AluOp, Compute as C};
    match c {
        C::Alu { op, rn, .. } => {
            i.fixed = !op.is_float() || matches!(op, AluOp::Float | AluOp::FloatBy);
            i.alu_mul_dst = 1 << rn;
        }
        C::Shift { .. } => i.fixed = true,
        C::DualAddSub { float, ra, rs, .. } => {
            i.fixed = !float;
            i.alu_mul_dst = 1 << ra | 1 << rs;
        }
        C::Nop | C::Invalid(_) => i.any = false,
        _ => {}
    }
}

// TRLC-LINKS: REQ-SIM-002
/// The register use of the multiplier computes (alone, with an MR transfer, or with the
/// ALU).
fn mul_info(c: sharc_isa::compute::Compute, i: &mut ComputeInfo) {
    use sharc_isa::compute::{Compute as C, MfMul};
    match c {
        C::Mul { .. } => mul_op_info(c, i),
        C::MrMove { to_mr, dreg, .. } => {
            i.mul = true;
            i.fixed = to_mr;
            if !to_mr {
                i.alu_mul_dst = 1 << dreg;
            }
        }
        C::MulAlu {
            mul,
            rm,
            ra,
            xm,
            ym,
            ..
        } => {
            i.mul = true;
            i.fmul = mul == MfMul::FMul;
            i.fixed = !i.fmul;
            i.mul_xy = Some((xm, ym));
            i.alu_mul_dst = 1 << rm | 1 << ra;
        }
        C::MulDualAddSub {
            float,
            rm,
            ra,
            rs,
            xm,
            ym,
            ..
        } => {
            i.mul = true;
            i.fmul = float;
            i.fixed = !float;
            i.mul_xy = Some((xm, ym));
            i.alu_mul_dst = 1 << rm | 1 << ra | 1 << rs;
        }
        _ => {}
    }
}

// TRLC-LINKS: REQ-SIM-002
/// The register use of a multiplier operation alone.
fn mul_op_info(c: sharc_isa::compute::Compute, i: &mut ComputeInfo) {
    use sharc_isa::compute::{Compute as C, MulOp};
    let C::Mul { op, rn, rx, ry } = c else {
        return;
    };
    i.mul = true;
    let fmul = matches!(op, MulOp::FMul);
    match op {
        MulOp::FMul => {
            i.fmul = true;
            i.mul_xy = Some((rx, ry));
        }
        MulOp::Mul { .. } | MulOp::Mac { .. } => {
            i.fixed = true;
            i.mul_xy = Some((rx, ry));
        }
        _ => {}
    }
    if fmul || op.writes_rn() {
        i.alu_mul_dst = 1 << rn;
    }
}

impl Sharc {
    // TRLC-LINKS: REQ-SIM-002
    /// Data and control hazard stalls (PGR 4-110..4-118).
    fn hazards(&mut self, insn: &Insn, info: &ComputeInfo) {
        let prev = self.core.prev;
        // both multiplier operands produced by the ALU/multiplier in the previous instruction
        self.cost.hazard += mul_operand_stall(&prev, info);
        // fixed-point operand after a floating-point multiply (PGR 4-118)
        self.cost.hazard += u32::from(prev.fmul && info.fixed);
        self.cost.hazard += cond_branch_stall(insn, &prev);
        // DM and PM accesses to the same internal block (PGR 7-20)
        self.cost.hazard += self.block_pair_stall(insn);
        // back-to-back IOP peripheral writes (PGR 7-9)
        if prev.iop_write && peripheral_store(insn) {
            self.cost.iop += 1;
        }
    }

    // TRLC-LINKS: REQ-SIM-002, REQ-SIM-010
    /// DM and PM accesses of a type 1 instruction to the same internal block: one cycle.
    fn block_pair_stall(&self, insn: &Insn) -> u32 {
        let (Some(a), Some(b)) = (insn.mv[0], insn.mv[1]) else {
            return 0;
        };
        let ba = self.move_block(&a);
        u32::from(ba.is_some() && ba == self.move_block(&b))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The internal block a move's index register points into.
    fn move_block(&self, m: &Move) -> Option<u32> {
        let i = m.addr.ireg()? as usize;
        let a = self.core.dag.i[i];
        match mem::space(a) {
            Space::Lw => Some((a - 0x4_0000) >> 16),
            Space::Nw => Some((a - 0x8_0000) >> 17),
            Space::Sw => Some((a - 0x10_0000) >> 18),
            _ => None,
        }
    }
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-010
/// Both multiplier operands produced by the ALU or multiplier in the previous instruction:
/// one cycle.
fn mul_operand_stall(prev: &crate::core::PrevInsn, info: &ComputeInfo) -> u32 {
    let Some((x, y)) = info.mul_xy else {
        return 0;
    };
    let d = prev.alu_mul_dst;
    u32::from(d >> x & 1 != 0 && d >> y & 1 != 0)
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-010
/// A conditional branch after a compute (PGR 4-115): one cycle, one more for multiplier flags
/// after a multiplier operation.
fn cond_branch_stall(insn: &Insn, prev: &crate::core::PrevInsn) -> u32 {
    let transfer = matches!(insn.kind, Kind::Branch { .. } | Kind::Return { .. });
    let conditional = !insn.cond.is_true() && insn.cond.0 != 15;
    if !(transfer && conditional && prev.compute) {
        return 0;
    }
    1 + u32::from(matches!(insn.cond.0, 5 | 6 | 21 | 22) && prev.mul)
}

// TRLC-LINKS: REQ-SIM-002
/// A store to a peripheral register (absolute address below the core registers).
fn peripheral_store(insn: &Insn) -> bool {
    insn.mv
        .iter()
        .flatten()
        .any(|m| m.write && matches!(m.addr, Addr::Abs(a) if a < 0x3_0000))
}

// TRLC-LINKS: REQ-SIM-002
/// MODE1 or MODE2: a write stalls one cycle.
fn is_mode_reg(u: Ureg) -> bool {
    u == Ureg::MODE1 || u == Ureg::MODE2
}

// TRLC-LINKS: REQ-SIM-002
/// The loop type bits of LADDR (PGR A-3): counter loops of one, two, three or more
/// instructions, arithmetic loops of one or more.
fn loop_kind(counter: bool, len: u32) -> u32 {
    if !counter {
        return if len == 1 { 0b001 } else { 0 };
    }
    match len {
        1 => 0b010,
        2 => 0b100,
        3 => 0b110,
        _ => 0b111,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// A loop termination that is not arithmetic: counter expired (LCE) or FOREVER.
fn is_counter_or_forever(term: u8) -> bool {
    term == Cond::LCE.0 || term == Cond::TRUE.0
}

// TRLC-LINKS: REQ-SIM-002
/// An arithmetic outer loop `e` that ends one address after the new loop's `end`.
fn outer_arith_end_close(e: LoopEntry, end: u32) -> bool {
    !is_counter_or_forever(e.term()) && e.end() > end && e.end() < end + 2
}

// TRLC-LINKS: REQ-SIM-002
/// The addresses of the last three instructions of a loop body (last first).
fn last_three(body: &[(u32, Insn)]) -> [u32; 3] {
    let mut last = [u32::MAX; 3];
    for (k, &(a, _)) in body.iter().rev().take(3).enumerate() {
        last[k] = a;
    }
    last
}

// TRLC-LINKS: REQ-SIM-002
/// PUSH/POP of the loop or PC stack, or a write to PCSTK, PCSTKP or LADDR (PGR 4-56, 4-75).
fn loop_resource(i: &Insn) -> bool {
    let r = |u: Ureg| matches!(u, Ureg::PCSTK | Ureg::PCSTKP | Ureg::LADDR);
    let stack = match i.kind {
        Kind::Stack(st) => moves_loop_or_pc(st),
        Kind::UregMove { dst, .. } | Kind::LoadImm { dst, .. } => r(dst),
        _ => false,
    };
    stack
        || i.mv
            .iter()
            .flatten()
            .any(|m| !m.write && matches!(m.reg, MoveReg::Reg(u) if r(u)))
}

// TRLC-LINKS: REQ-SIM-002
/// PUSH/POP LOOP or PUSH/POP PCSTK.
fn moves_loop_or_pc(st: sharc_isa::insn::StackOps) -> bool {
    let lp = st.push_loop || st.pop_loop;
    let pc = st.push_pc || st.pop_pc;
    lp || pc
}

// TRLC-LINKS: REQ-SIM-002
/// A branch not allowed among the last three instructions of a loop: any jump; an
/// immediate CALL only in one-instruction and one-pass two-instruction loops (PGR 4-74).
fn bad_end_branch(i: &Insn, l: &LoopLint, n: usize) -> bool {
    match i.kind {
        Kind::Branch { call: false, .. } | Kind::Cjump(_) => true,
        Kind::Branch { call: true, db, .. } => {
            let one_pass_pair = n == 2 && l.counter && l.count == 1;
            db || n == 1 || one_pass_pair
        }
        _ => false,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// A load of CURLCNTR from memory.
fn loads_curlcntr(i: &Insn) -> bool {
    i.mv.iter()
        .flatten()
        .any(|m| !m.write && m.reg == MoveReg::Reg(Ureg::CURLCNTR))
}

// TRLC-LINKS: REQ-SIM-002
/// A write of CURLCNTR (load, transfer or immediate).
fn writes_curlcntr(i: &Insn) -> bool {
    loads_curlcntr(i)
        || matches!(i.kind, Kind::UregMove { dst, .. } | Kind::LoadImm { dst, .. }
            if dst == Ureg::CURLCNTR)
}

// TRLC-LINKS: REQ-SIM-002
/// The k-th instruction is the fifth last of a body of `n` (more than four).
fn fifth_last(n: usize, k: usize) -> bool {
    n > 4 && k == n - 5
}

/// One instruction of a loop body being checked.
struct BodyAt<'a> {
    body: &'a [(u32, Insn)],
    k: usize,
    /// VISA code.
    visa: bool,
}

impl BodyAt<'_> {
    // TRLC-LINKS: REQ-SIM-002
    /// Among the last three instructions.
    fn last3(&self) -> bool {
        self.k + 3 >= self.body.len()
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A VISA loop whose last four instructions are not all 48-bit (PGR 4-54).
    fn visa_end(&self) -> bool {
        self.visa && self.k + 4 >= self.body.len() && self.body[self.k].1.size() != 3
    }

    // TRLC-LINKS: REQ-SIM-002
    /// IDLE or EMUIDLE where the PGR excludes it (PGR 4-56): in short counter loops, at the
    /// fifth last instruction, or among the last three of an arithmetic loop.
    fn idle_misplaced(&self, i: &Insn, counter: bool) -> bool {
        if !matches!(i.kind, Kind::Idle | Kind::EmuIdle) {
            return false;
        }
        let (n, k) = (self.body.len(), self.k);
        if !counter {
            return fifth_last(n, k) || self.last3();
        }
        match n {
            0..=3 => true,
            4 => k == 3,
            _ => fifth_last(n, k),
        }
    }

    // TRLC-LINKS: REQ-SIM-002, REQ-SIM-009
    /// What keeps a loop from running F1-active, among its last eleven instructions (all of a
    /// shorter body): a change of flow, IDLE, a DO or IF NOT LCE (PRM 4-37, 4-40).
    fn f1_window(&self, i: &Insn) -> bool {
        let breaks = matches!(
            i.kind,
            Kind::Branch { .. }
                | Kind::Cjump(_)
                | Kind::Return { .. }
                | Kind::Idle
                | Kind::EmuIdle
                | Kind::Do { .. }
        );
        self.k + 11 >= self.body.len() && (breaks || i.cond == Cond(15))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// CURLCNTR loaded from memory at e-4 of a counter loop (PGR 4-56).
    fn curlcntr_load(&self, i: &Insn, counter: bool) -> bool {
        counter && fifth_last(self.body.len(), self.k) && loads_curlcntr(i)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The address of an IF NOT LCE right after this instruction writes CURLCNTR (PGR 4-56).
    fn lce_after_curlcntr(&self) -> Option<u32> {
        let (_, i) = self.body[self.k];
        let (next, ni) = *self.body.get(self.k + 1)?;
        (writes_curlcntr(&i) && ni.cond.0 == 15).then_some(next)
    }
}

/// A loop the DO at `top - 1` starts: `top..=end`, a counter loop (`counter`) with LCNTR
/// `count`.
#[derive(Clone, Copy, Debug)]
struct LoopLint {
    top: u32,
    end: u32,
    counter: bool,
    count: u32,
    /// The SHARC+ mode bit `(F)` of the DO.
    f1: bool,
}

impl Violation {
    // TRLC-LINKS: REQ-SIM-002
    /// The report text.
    fn message(&self) -> String {
        let (pc, top, end) = (self.pc, self.top, self.end);
        if top == 0 && end == 0 {
            format!("{} at {pc:#x}", self.rule.text())
        } else {
            format!("{} at {pc:#x} (loop {top:#x}..={end:#x})", self.rule.text())
        }
    }
}

/// What decides an instruction's fetch conflicts besides the instruction: the internal block
/// of its DM-bus data access and the address of the instruction after it.
#[derive(Clone, Copy, Debug)]
struct FetchAfter {
    dm_blk: Option<u32>,
    next: u32,
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-108
/// Whether an executed instruction's data accesses (`any`) can conflict with a fetch: its
/// condition holds and it runs from internal memory (PGR 4-80; PRM table 1-1: the conflict
/// cache serves no external fetch).
fn conflicts_apply(e: &Ex, any: bool) -> bool {
    let executed = e.c.ex || e.c.ey;
    executed && any && matches!(mem::space(e.at.pc), Space::Nw | Space::Sw)
}

/// An instruction's place: at `pc`, `size` words (ISA) or parcels (VISA) long.
#[derive(Clone, Copy, Debug)]
pub(crate) struct InsnAt {
    pub pc: u32,
    pub size: u32,
}

impl InsnAt {
    // TRLC-LINKS: REQ-SIM-002
    /// The next instruction in sequence.
    fn seq(&self) -> u32 {
        self.pc.wrapping_add(self.size) & 0xFF_FFFF
    }
}

/// The conditions of an instruction: SIMD, the IF condition in PEx and PEy, the per-PE
/// condition of computes and moves (inverted for ELSE clauses) and that of a branch.
#[derive(Clone, Copy, Debug)]
struct Conds {
    simd: bool,
    cx: bool,
    cy: bool,
    ex: bool,
    ey: bool,
    bcond: bool,
}

/// An instruction being executed.
struct Ex<'a> {
    at: InsnAt,
    insn: &'a Insn,
    c: Conds,
}

/// Results computed before any is written: the computes' of each PE and the moves' register
/// writes and post-modifies.
struct Pending {
    wx: Option<PeWrites>,
    wy: Option<PeWrites>,
    regw: Small<RegW, 8>,
    dag_upd: Small<(usize, u32), 4>,
}

/// Register sources read before the instruction writes anything.
enum PreRead {
    None,
    Ureg(UregXfer),
    /// The swapped data registers of PEx and PEy.
    Swap(u64, u64),
}

/// A type 5 transfer: `dst` takes `v`; with a complement destination, `vy` is it and the
/// value of the complement source.
#[derive(Clone, Copy, Debug)]
struct UregXfer {
    dst: Ureg,
    v: Uv,
    vy: Option<(Ureg, Uv)>,
}

/// How MODIFY changes an index register: by M register `m`, else by `imm` (bit-reversed
/// with `bitrev`).
#[derive(Clone, Copy, Debug)]
struct ModifyBy {
    m: Option<u8>,
    imm: i32,
    bitrev: bool,
}

/// A type 18 bit operation of the instruction at `pc`.
#[derive(Clone, Copy, Debug)]
struct BitAt {
    op: sharc_isa::insn::BitOp,
    sreg: Ureg,
    data: u32,
    pc: u32,
}

/// How a data move accesses memory: the address and width, its space, the register and its
/// complement, broadcast, the implicit access of PEy (`implicit_ok`) and its address step.
struct MoveAccess<'a> {
    pm: PlusMove<'a>,
    addr: u32,
    w: Width,
    sp: Space,
    reg: Option<Ureg>,
    comp: Option<Ureg>,
    bdcst: bool,
    implicit_ok: bool,
    k: u32,
}

impl MoveAccess<'_> {
    // TRLC-LINKS: REQ-SIM-002
    /// The source of the implicit PEy store in SIMD mode (PGR 2-13, 6-4, 6-26; PRM 7-4):
    /// the complement register when one exists, the same DAG register (shared by both PEs,
    /// using its pre-modify value), or the same immediate.
    fn second_store(&self) -> Option<MoveReg> {
        if !(self.implicit_ok && self.pm.ey) {
            return None;
        }
        match (self.comp, self.pm.mv.reg) {
            (Some(cu), _) => Some(MoveReg::Reg(cu)),
            (None, MoveReg::Reg(u)) if u.is_dag() => Some(self.pm.mv.reg),
            (None, MoveReg::Imm(_)) => Some(self.pm.mv.reg),
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The address of the second load of a move into a data register: a broadcast reads the
    /// same address (in PEy in SIMD, else PEx), an implicit SIMD load the next one.
    fn second_load(&self) -> Option<u32> {
        if self.bdcst {
            let go = if self.pm.simd { self.pm.ey } else { self.pm.ex };
            return go.then_some(self.addr);
        }
        (self.implicit_ok && self.pm.ey).then(|| self.addr.wrapping_add(self.k))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn conditions() {
        let st = |[astat, flags, curlcntr, mode1]: [u32; 4]| CondState {
            astat,
            flags,
            curlcntr,
            mode1,
        };
        let cases = [
            // fixed-point LT uses AN xor AV unless ALUSAT (PGR 4-93 footnote 2)
            (1, st([A::AN, 0, 0, 0]), true),
            (1, st([A::AN | A::AV, 0, 0, 0]), false),
            (1, st([A::AN | A::AV, 0, 0, M1::ALUSAT]), true),
            // float -0 is not less than zero
            (1, st([A::AF | A::AN | A::AZ, 0, 0, 0]), false),
            (2, st([A::AF | A::AN | A::AZ, 0, 0, 0]), true), // LE
            (18, st([A::AF, 0, 0, 0]), true),                // GT for positive float
            (15, st([0, 0, 2, 0]), true),                    // NOT LCE
            (15, st([0, 0, 1, 0]), false),
            (9, st([0, 1, 0, 0]), true), // FLAG0_IN
        ];
        for (c, s, want) in cases {
            assert_eq!(cond_on(Cond(c), s), want, "code {c} on {s:?}");
        }
    }
}
