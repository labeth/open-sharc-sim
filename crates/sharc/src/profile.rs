// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Cycle profiler fed by the trace hook: cycles per instruction address, function, source line
//! and hardware loop; the stall breakdown; folded call stacks for flame graphs; and a DSP-load
//! meter per audio block (the share of cycles not spent idle between two entries of the
//! interrupt that starts a block).
//!
//! Usage: `let p = Profiler::attach(&mut sim, Some(block_ivt));` ... run ...
//! `p.lock().unwrap().report(info)`.
//!
//! Function attribution of call stacks follows calls dynamically: CALL and CJUMP push the
//! callee (resolved by the first instruction executed after the call and its delay slots), and
//! so does a delayed JUMP with a store of PC in one of its delay slots (the ABI's indirect call,
//! `JUMP (M13, I13) (DB)` with `DM(I7, M7) = PC` in the second slot),
//! RTS and RFRAME (the ABI's return, `open-sharc-toolchain/docs/abi.md`) pop, interrupts push
//! `[IVT name]` and RTI pops.
//!
//! A poll loop the core fast-forwards (`Sharc::trace_skipped`, set by `attach`) counts as if its passes had been
//! stepped: the pass is replayed once from the current call stack, and if that leaves the
//! stack as it was, its cycles are added once per skipped pass; otherwise every pass is
//! replayed.

use crate::elf::DebugInfo;
use crate::exec::{Cost, Sharc, Skipped, TraceEvent};
use crate::regs::ivt;
use sharc_isa::target::Cpu;
use sharc_isa::Kind;
use std::collections::{BTreeMap, HashMap};
use std::sync::{Arc, Mutex};

/// Cycles with their stall breakdown.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Cycles {
    pub total: u64,
    pub insns: u64,
    pub branch: u64,
    pub dag: u64,
    pub mode: u64,
    pub loops: u64,
    pub iop: u64,
    pub hazard: u64,
    /// External memory waits and DMA block conflicts.
    pub mem: u64,
}

impl Cycles {
    /// `n` executions of an instruction of `c` cycles.
    fn add(&mut self, c: u32, cost: &Cost, n: u64) {
        self.total += c as u64 * n;
        self.insns += n;
        self.branch += cost.branch as u64 * n;
        self.dag += cost.dag as u64 * n;
        self.mode += cost.mode as u64 * n;
        self.loops += cost.loops as u64 * n;
        self.iop += cost.iop as u64 * n;
        self.hazard += cost.hazard as u64 * n;
        self.mem += cost.mem as u64 * n;
    }
    pub fn stalls(&self) -> u64 {
        self.branch + self.dag + self.mode + self.loops + self.iop + self.hazard + self.mem
    }
}

/// One audio block: cycles from one block interrupt entry to the next.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Block {
    pub start_cycle: u64,
    pub total: u64,
    pub idle: u64,
}

impl Block {
    /// DSP load (0..1): busy share of the block period.
    pub fn load(&self) -> f64 {
        if self.total == 0 {
            0.0
        } else {
            (self.total - self.idle) as f64 / self.total as f64
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Pending {
    /// A call: push the callee when the instruction after `slots` more instructions runs.
    Call { slots: i32 },
    /// A delayed jump: becomes a call if one of its `slots` remaining delay slots stores PC.
    Jump { slots: i32 },
}

/// Whether `insn` stores PC to memory (the return-address push of a call).
fn stores_pc(insn: &sharc_isa::Insn) -> bool {
    insn.mv
        .iter()
        .flatten()
        .any(|m| m.write && m.reg == sharc_isa::MoveReg::Reg(sharc_isa::Ureg::PC))
}

/// One retired instruction: at `pc`, `cycles` with their stall breakdown, in the loop ending
/// at `loop_end`.
#[derive(Clone, Copy, Debug)]
struct Retire {
    pc: u32,
    cycles: u32,
    cost: Cost,
    loop_end: Option<u32>,
}

/// The cycles of an interrupt entry: four on the ADSP-2146x (PGR table 4-9), eleven on the SHARC+
/// core (PRM 4-70).
fn entry_cycles(cpu: Cpu) -> u32 {
    match cpu {
        Cpu::Adsp2146x => 4,
        Cpu::Adsp2156x => 11,
    }
}

/// The profile.
#[derive(Debug, Default)]
pub struct Profiler {
    pub per_pc: HashMap<u32, Cycles>,
    /// Cycles of instructions inside a hardware loop, by the loop's end address.
    pub per_loop: HashMap<u32, Cycles>,
    pub idle: u64,
    pub interrupt_entry: u64,
    /// Folded stacks (frames joined by ';') -> cycles.
    pub folded: HashMap<String, u64>,
    stack: Vec<String>,
    /// Kind of each stack entry: true = pushed by an interrupt.
    stack_irq: Vec<bool>,
    pending: Option<Pending>,
    names: Option<Arc<DebugInfo>>,
    block_ivt: Option<u8>,
    /// Cycles of an interrupt entry.
    entry: u32,
    pub blocks: Vec<Block>,
    cur: Option<Block>,
    last_cycle: u64,
}

impl Profiler {
    /// Attach a new profiler to `sim` (replacing its trace hook). `block_ivt`: the IVT index of
    /// the interrupt that starts each audio block, for the load meter.
    pub fn attach(
        sim: &mut Sharc,
        names: Option<DebugInfo>,
        block_ivt: Option<u8>,
    ) -> Arc<Mutex<Profiler>> {
        let p = Arc::new(Mutex::new(Profiler {
            names: names.map(Arc::new),
            block_ivt,
            entry: entry_cycles(sim.cpu()),
            stack: vec!["[start]".into()],
            stack_irq: vec![false],
            ..Default::default()
        }));
        let q = p.clone();
        sim.trace = Some(Box::new(move |e: &TraceEvent| q.lock().unwrap().event(e)));
        let q = p.clone();
        sim.trace_skipped = Some(Box::new(move |s: &Skipped| q.lock().unwrap().skipped(s)));
        p
    }

    fn name(&self, pc: u32) -> String {
        match self.names.as_ref().and_then(|n| n.symbol(pc)) {
            Some((s, _)) => s.to_string(),
            None => format!("{pc:#x}"),
        }
    }

    fn key(&self) -> String {
        self.stack.join(";")
    }

    /// Feed one trace event.
    pub fn event(&mut self, e: &TraceEvent) {
        match e {
            TraceEvent::Insn {
                pc, insn, cycle, ..
            } => {
                self.last_cycle = *cycle;
                self.insn(*pc, insn);
            }
            TraceEvent::Retired {
                pc,
                cycles,
                cost,
                loop_end,
            } => {
                let k = self.key();
                let r = Retire {
                    pc: *pc,
                    cycles: *cycles,
                    cost: *cost,
                    loop_end: *loop_end,
                };
                self.retired(r, k, 1);
            }
            TraceEvent::Idle { cycles } => self.idled(*cycles),
            TraceEvent::Interrupt { ivt: i, cycle, .. } => self.interrupt(*i, *cycle),
        }
    }

    /// `cycles` of idle time, counted in the current block.
    fn idled(&mut self, cycles: u64) {
        self.idle += cycles;
        *self.folded.entry("[idle]".into()).or_insert(0) += cycles;
        if let Some(b) = &mut self.cur {
            b.total += cycles;
            b.idle += cycles;
        }
    }

    /// Interrupt `i` entered at `cycle`: its entry cycles, a new block at the block
    /// interrupt, and the interrupt's frame.
    fn interrupt(&mut self, i: u8, cycle: u64) {
        self.interrupt_entry += u64::from(self.entry);
        if Some(i) == self.block_ivt {
            if let Some(b) = self.cur.take() {
                self.blocks.push(b);
            }
            self.cur = Some(Block {
                start_cycle: cycle,
                ..Default::default()
            });
        }
        if let Some(b) = &mut self.cur {
            b.total += u64::from(self.entry);
        }
        self.stack.push(format!("[{}]", ivt::name(i)));
        self.stack_irq.push(true);
    }

    /// The call-stack bookkeeping of an executed instruction.
    fn insn(&mut self, pc: u32, insn: &sharc_isa::Insn) {
        self.advance_pending(pc, insn);
        self.note_transfer(insn);
    }

    /// A pending call pushes its callee when its delay slots have run; a delayed jump
    /// becomes a call when a slot stores PC.
    fn advance_pending(&mut self, pc: u32, insn: &sharc_isa::Insn) {
        match self.pending {
            Some(Pending::Call { slots }) if slots <= 0 => {
                let n = self.name(pc);
                self.stack.push(n);
                self.stack_irq.push(false);
                self.pending = None;
            }
            Some(Pending::Call { slots }) => {
                self.pending = Some(Pending::Call { slots: slots - 1 })
            }
            Some(Pending::Jump { slots }) if slots <= 0 => self.pending = None,
            Some(Pending::Jump { slots }) => {
                self.pending = Some(if stores_pc(insn) {
                    Pending::Call { slots: slots - 1 }
                } else {
                    Pending::Jump { slots: slots - 1 }
                })
            }
            None => {}
        }
    }

    /// Calls and delayed jumps start pending; returns and RFRAME pop a frame.
    fn note_transfer(&mut self, insn: &sharc_isa::Insn) {
        match insn.kind {
            Kind::Branch { call: true, db, .. } => {
                self.pending = Some(Pending::Call {
                    slots: if db { 2 } else { 0 },
                });
            }
            Kind::Branch {
                call: false,
                db: true,
                ..
            } => self.pending = Some(Pending::Jump { slots: 2 }),
            Kind::Cjump(_) => self.pending = Some(Pending::Call { slots: 2 }),
            Kind::Rframe | Kind::Return { rti: false, .. } => self.pop(false),
            Kind::Return { rti: true, .. } => self.pop(true),
            _ => {}
        }
    }

    /// `n` retirements of instruction `r` under the folded stack `key`.
    fn retired(&mut self, r: Retire, key: String, n: u64) {
        self.per_pc
            .entry(r.pc)
            .or_default()
            .add(r.cycles, &r.cost, n);
        if let Some(e) = r.loop_end {
            self.per_loop
                .entry(e)
                .or_default()
                .add(r.cycles, &r.cost, n);
        }
        *self.folded.entry(key).or_insert(0) += r.cycles as u64 * n;
        if let Some(b) = &mut self.cur {
            b.total += r.cycles as u64 * n;
        }
    }

    /// Feed poll passes the core skipped (`Sharc::trace_skipped`).
    pub fn skipped(&mut self, s: &Skipped) {
        let plain = s
            .pass
            .iter()
            .all(|e| matches!(e, TraceEvent::Insn { .. } | TraceEvent::Retired { .. }));
        if !plain {
            self.replay(&s.pass, s.passes);
            return;
        }
        if s.passes == 0 {
            return;
        }
        let same = self.skipped_plain(s);
        if !same {
            self.replay(&s.pass, s.passes - 1);
        }
        if let Some(TraceEvent::Insn { cycle, .. }) = s
            .pass
            .iter()
            .rev()
            .find(|e| matches!(e, TraceEvent::Insn { .. }))
        {
            self.last_cycle = cycle + s.passes * s.period;
        }
    }

    /// Feed the events of `pass` `n` times.
    fn replay(&mut self, pass: &[TraceEvent], n: u64) {
        for _ in 0..n {
            pass.iter().for_each(|e| self.event(e));
        }
    }

    /// The first skipped pass of instructions only, from the current stack; all of them when
    /// the pass leaves the stack as it found it (it repeats identically). Whether it did.
    fn skipped_plain(&mut self, s: &Skipped) -> bool {
        let s0 = (self.stack.clone(), self.stack_irq.clone(), self.pending);
        let mut ret = Vec::new();
        for e in &s.pass {
            match e {
                TraceEvent::Insn { pc, insn, .. } => self.insn(*pc, insn),
                TraceEvent::Retired {
                    pc,
                    cycles,
                    cost,
                    loop_end,
                } => {
                    let r = Retire {
                        pc: *pc,
                        cycles: *cycles,
                        cost: *cost,
                        loop_end: *loop_end,
                    };
                    ret.push((r, self.key()));
                }
                _ => unreachable!(),
            }
        }
        let same = (&self.stack, &self.stack_irq, self.pending) == (&s0.0, &s0.1, s0.2);
        let n = if same { s.passes } else { 1 };
        for (r, key) in ret {
            self.retired(r, key, n);
        }
        same
    }

    fn pop(&mut self, irq: bool) {
        // pop to the innermost frame of the matching kind; keep the root
        if let Some(k) = self.stack_irq.iter().rposition(|&x| x == irq) {
            if k > 0 {
                self.stack.truncate(k);
                self.stack_irq.truncate(k);
            }
        }
    }

    /// Flame-graph input ("folded stacks": `frame;frame;frame cycles` per line).
    pub fn folded(&self) -> String {
        let mut v: Vec<_> = self.folded.iter().collect();
        v.sort();
        v.iter().map(|(k, c)| format!("{k} {c}\n")).collect()
    }

    /// Cycles per function (by symbol of each executed address).
    pub fn per_function(&self, info: Option<&DebugInfo>) -> Vec<(String, Cycles)> {
        let mut m: BTreeMap<String, Cycles> = BTreeMap::new();
        for (pc, c) in &self.per_pc {
            let n = info
                .and_then(|i| i.symbol(*pc))
                .map(|(s, _)| s.to_string())
                .unwrap_or_else(|| "?".into());
            merge(m.entry(n).or_default(), c);
        }
        let mut v: Vec<_> = m.into_iter().collect();
        v.sort_by(|a, b| b.1.total.cmp(&a.1.total));
        v
    }

    /// Cycles per source line.
    pub fn per_line(&self, info: &DebugInfo) -> Vec<(String, u32, Cycles)> {
        let mut m: BTreeMap<(String, u32), Cycles> = BTreeMap::new();
        for (pc, c) in &self.per_pc {
            if let Some(l) = info.line(*pc) {
                merge(m.entry((l.file.to_string(), l.line)).or_default(), c);
            }
        }
        let mut v: Vec<_> = m.into_iter().map(|((f, l), c)| (f, l, c)).collect();
        v.sort_by(|a, b| b.2.total.cmp(&a.2.total));
        v
    }

    /// Text report: totals, stall breakdown, top functions, lines and loops, DSP load.
    pub fn report(&self, info: Option<&DebugInfo>, top: usize) -> String {
        let mut s = self.report_totals();
        s += "\nfunctions (cycles, instructions, stalls):\n";
        for (n, c) in self.per_function(info).iter().take(top) {
            s += &format!("  {:>12} {:>10} {:>8}  {n}\n", c.total, c.insns, c.stalls());
        }
        if let Some(i) = info {
            s += "\nsource lines:\n";
            for (f, l, c) in self.per_line(i).iter().take(top) {
                s += &format!("  {:>12}  {f}:{l}\n", c.total);
            }
        }
        s += &self.report_loops(info, top);
        s += &self.report_load();
        s
    }

    /// The cycle totals and the stall breakdown.
    fn report_totals(&self) -> String {
        let mut all = Cycles::default();
        for c in self.per_pc.values() {
            merge(&mut all, c);
        }
        let busy = all.total + self.interrupt_entry;
        let mut s = format!(
            "cycles: {} executing ({} instructions), {} interrupt entry, {} idle\n",
            all.total, all.insns, self.interrupt_entry, self.idle
        );
        s += &format!(
            "stalls: branch {} dag {} mode {} loop {} iop {} hazard {} memory {} (total {}, {:.1}% of busy)\n",
            all.branch,
            all.dag,
            all.mode,
            all.loops,
            all.iop,
            all.hazard,
            all.mem,
            all.stalls(),
            100.0 * all.stalls() as f64 / busy.max(1) as f64
        );
        s
    }

    /// The top hardware loops by end address.
    fn report_loops(&self, info: Option<&DebugInfo>, top: usize) -> String {
        let mut loops: Vec<_> = self.per_loop.iter().collect();
        loops.sort_by(|a, b| b.1.total.cmp(&a.1.total));
        if loops.is_empty() {
            return String::new();
        }
        let mut s = String::from("\nhardware loops (by end address):\n");
        for (e, c) in loops.iter().take(top) {
            let at = info
                .and_then(|i| i.line(**e))
                .map(|l| format!("{}:{}", l.file, l.line))
                .unwrap_or_default();
            s += &format!("  {:>12} {:>10}  end {e:#x} {at}\n", c.total, c.insns);
        }
        s
    }

    /// The DSP load per audio block.
    fn report_load(&self) -> String {
        if self.blocks.is_empty() {
            return String::new();
        }
        let loads: Vec<f64> = self.blocks.iter().map(|b| b.load()).collect();
        let max = loads.iter().cloned().fold(0.0, f64::max);
        let avg = loads.iter().sum::<f64>() / loads.len() as f64;
        format!(
            "\nDSP load per block ({} blocks): average {:.1}%, maximum {:.1}%\n",
            loads.len(),
            100.0 * avg,
            100.0 * max
        )
    }
}

fn merge(a: &mut Cycles, b: &Cycles) {
    a.total += b.total;
    a.insns += b.insns;
    a.branch += b.branch;
    a.dag += b.dag;
    a.mode += b.mode;
    a.loops += b.loops;
    a.iop += b.iop;
    a.hazard += b.hazard;
    a.mem += b.mem;
}
