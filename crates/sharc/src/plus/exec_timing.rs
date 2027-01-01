// ENGMODEL-OWNER-UNIT: FU-SHARC
//! The SHARC+ stall model's hooks into [`Sharc::exec`] (a child module of `exec`): what an
//! instruction needs before it issues and what it produced, for `plus::timing`; and the flush
//! cycles of taken branches and loop exits in place of the ADSP-2146x values (PRM rev 1.5
//! Table 3-13, Tables 4-36..4-43).

use super::*;
use crate::core::LoopEntry;
use crate::plus::timing::{self, Uses, Writes};
use sharc_isa::btb;
use sharc_isa::compute::{Compute as C, MfAlu, MfMul, MulOp};
use sharc_isa::dp::DpOp;
use sharc_isa::machine::{Adsp2146x, Machine, SharcPlus};

/// Loop state before an instruction (for the loop-exit flush, table 4-41).
#[derive(Clone, Copy)]
pub(super) struct LoopBefore {
    lsp: usize,
    entry: Option<LoopEntry>,
    top: u32,
}

/// The instruction that ended, for [`Sharc::plus_end`].
pub(super) struct Ended<'a> {
    pub pc: u32,
    pub insn: &'a Insn,
    pub info: &'a ComputeInfo,
    /// Its condition held (in PEx).
    pub ex: bool,
    pub lb: LoopBefore,
}

// TRLC-LINKS: REQ-SIM-010
fn bit(r: u8) -> u16 {
    1 << (r & 15)
}

// TRLC-LINKS: REQ-SIM-010
/// The compute of an operation field, if any.
fn compute_of(op: &Op) -> Option<C> {
    match *op {
        Op::Compute(c) => Some(c),
        Op::Short(s) => Some(s.to_compute()),
        _ => None,
    }
}

// TRLC-LINKS: REQ-SIM-010
/// Data registers a 64-bit operation reads (pairs where its template has `D`).
fn dp_reads(d: DpOp) -> u16 {
    let t = d.template();
    let pair = |r: u8| bit(r & !1) | bit(r | 1);
    let x = if t.contains("Dx") {
        pair(d.rx)
    } else {
        bit(d.rx)
    };
    let y = match (t.contains("Dy"), t.contains("Fy") || t.contains("Ry")) {
        (true, _) => pair(d.ry),
        (_, true) => bit(d.ry),
        _ => 0,
    };
    x | y
}

// TRLC-LINKS: REQ-SIM-010
/// Data registers a compute reads (conservative: every operand field).
fn compute_reads(c: C) -> u16 {
    match c {
        C::Alu { rx, ry, .. } | C::Mul { rx, ry, .. } | C::DualAddSub { rx, ry, .. } => {
            bit(rx) | bit(ry)
        }
        C::Shift { rn, rx, ry, .. } => bit(rn) | bit(rx) | bit(ry),
        C::MrMove {
            to_mr: true, dreg, ..
        } => bit(dreg),
        C::MulAlu { xm, ym, xa, ya, .. } | C::MulDualAddSub { xm, ym, xa, ya, .. } => {
            bit(xm) | bit(ym) | bit(xa) | bit(ya)
        }
        _ => 0,
    }
}

// TRLC-LINKS: REQ-SIM-010
fn op_reads(op: &Op, dp: Option<DpOp>) -> u16 {
    if let Some(d) = dp {
        return dp_reads(d);
    }
    match *op {
        Op::ShiftImm(sharc_isa::compute::ShiftImm::Op { rn, rx, .. }) => bit(rn) | bit(rx),
        _ => compute_of(op).map_or(0, compute_reads),
    }
}

// TRLC-LINKS: REQ-SIM-010
/// Registers a multifunction compute writes through two-cycle units (its multiplier half
/// always, its ALU half when floating point), and whether its multiply is a float one.
fn multifunction_writes(c: C) -> (u16, bool) {
    match c {
        C::MulAlu {
            mul, alu, rm, ra, ..
        } => {
            let m = if matches!(mul, MfMul::MrfAdd | MfMul::MrfSub) {
                0
            } else {
                bit(rm)
            };
            let fa = matches!(alu, MfAlu::FAdd | MfAlu::FSub);
            (m | if fa { bit(ra) } else { 0 }, mul == MfMul::FMul)
        }
        C::MulDualAddSub {
            float, rm, ra, rs, ..
        } => (bit(rm) | if float { bit(ra) | bit(rs) } else { 0 }, float),
        _ => (0, false),
    }
}

// TRLC-LINKS: REQ-SIM-010
/// Registers written by a two-cycle unit (table 4-36 row 1: floating-point ALU, any
/// multiplier operation), and whether by a floating-point multiply.
fn two_cycle_writes(op: &Op) -> (u16, bool) {
    match compute_of(op) {
        Some(C::Alu { op, rn, .. }) if op.is_float() => (bit(rn), false),
        Some(C::Mul { op, rn, .. }) if op.writes_rn() => (bit(rn), op == MulOp::FMul),
        Some(C::DualAddSub {
            float: true,
            ra,
            rs,
            ..
        }) => (bit(ra) | bit(rs), false),
        Some(C::MrMove {
            to_mr: false, dreg, ..
        }) => (bit(dreg), false),
        Some(c) => multifunction_writes(c),
        None => (0, false),
    }
}

// TRLC-LINKS: REQ-SIM-010
/// Registers whose reads stall one cycle (table 4-43 row 4; MODE1STK has no 2146x code).
fn slow_read(u: Ureg) -> bool {
    const SLOW: [Ureg; 15] = [
        Ureg::IRPTL,
        Ureg::IMASKP,
        Ureg::LADDR,
        Ureg::CURLCNTR,
        Ureg::LCNTR,
        Ureg::PCSTK,
        Ureg::PCSTKP,
        Ureg::MODE1,
        Ureg::FLAGS,
        Ureg::ASTATX,
        Ureg::ASTATY,
        Ureg::STKYX,
        Ureg::STKYY,
        Ureg::FADDR,
        Ureg::DADDR,
    ];
    SLOW.contains(&u)
}

// TRLC-LINKS: REQ-SIM-010
fn is_data(u: Ureg) -> bool {
    u.is_dreg() || u.is_cdreg()
}

// TRLC-LINKS: REQ-SIM-109
/// Whether a register transfer from data register `src` stays in its PE: to a register of the
/// same group, the same register file (R to R, S to S). Table 4-43 row 1 delays a fresh
/// two-cycle result moved to "any register outside the relevant PE", so R to S and S to R are
/// delayed too.
fn same_pe(src: Ureg, dst: Ureg) -> bool {
    src.group() == dst.group()
}

// TRLC-LINKS: REQ-SIM-010
/// DAG registers an instruction uses for addresses and branch targets, by class I, M.
fn dag_uses(insn: &Insn) -> [u16; 4] {
    let mut d = [0u16; 4];
    let mut add = |i: u8, m: Option<u8>| {
        d[0] |= bit(i);
        d[1] |= m.map_or(0, bit);
    };
    for mv in insn.mv.iter().flatten() {
        match mv.addr {
            Addr::Post { i, m } | Addr::Pre { i, m } => add(i, Some(m)),
            Addr::PostImm { i, .. } | Addr::PreImm { i, .. } => add(i, None),
            Addr::Abs(_) => {}
        }
    }
    match insn.kind {
        Kind::Branch {
            target: Target::Indirect { i, m },
            ..
        }
        | Kind::Cjump(Target::Indirect { i, m }) => add(i, Some(m)),
        Kind::Modify { is, m, .. } => add(is, m),
        _ => {}
    }
    d
}

// TRLC-LINKS: REQ-SIM-010, REQ-SIM-109
/// What an instruction needs (tables 4-36..4-43).
fn uses_of(insn: &Insn, info: &ComputeInfo, dp: Option<DpOp>) -> Uses {
    let dag = dag_uses(insn);
    let mut u = Uses {
        reads: op_reads(&insn.op, dp),
        fixed_alu: info.fixed && !info.mul,
        mul_xy: info.mul_xy,
        dp: dp.is_some(),
        dag,
        i67: dag[0] & (1 << 6 | 1 << 7) != 0,
        ..Default::default()
    };
    match insn.kind {
        Kind::UregMove { dst, src } => {
            let out = is_data(src) && !same_pe(src, dst);
            u.moved_out |= if out { bit(src.index()) } else { 0 };
            u.slow_read = slow_read(src);
            u.i67 |= src == Ureg::i(6) || src == Ureg::i(7);
        }
        // `Rd <-> Sc`: each register moves to the other PE (table 4-43 row 1)
        Kind::Swap { dreg, cdreg } => u.moved_out |= bit(dreg) | bit(cdreg),
        _ => {}
    }
    let stored = |m: &&Move| matches!((m.write, m.reg), (true, MoveReg::Reg(r)) if slow_read(r));
    u.slow_read |= insn.mv.iter().flatten().any(|m| stored(&m));
    u
}

// TRLC-LINKS: REQ-SIM-010
/// Data registers a 64-bit operation writes (a pair, or Rn/Fn).
fn dp_writes(d: DpOp) -> u16 {
    if d.template().starts_with('D') {
        bit(d.rn & !1) | bit(d.rn | 1)
    } else {
        bit(d.rn)
    }
}

// TRLC-LINKS: REQ-SIM-010
/// Data registers loaded by the instruction's moves or register transfers (table 4-37
/// "load").
fn loads_of(insn: &Insn) -> u16 {
    let moved = insn
        .mv
        .iter()
        .flatten()
        .filter_map(|mv| match (mv.write, mv.reg) {
            (false, MoveReg::Reg(r)) => Some(r),
            _ => None,
        });
    let set = match insn.kind {
        Kind::LoadImm { dst, .. } | Kind::UregMove { dst, .. } => Some(dst),
        _ => None,
    };
    moved
        .chain(set)
        .filter(|r| r.is_dreg())
        .fold(0, |m, r| m | bit(r.index()))
}

impl Sharc {
    // TRLC-LINKS: REQ-SIM-010
    /// Stall cycles of the current instruction before it issues (data, control and DAG
    /// hazards; tables 4-36..4-40, 4-43), charged as hazard stalls.
    pub(super) fn plus_begin(&mut self, insn: &Insn, info: &ComputeInfo) -> u32 {
        let t = self.side.cycles;
        let Some(p) = self.plus.as_mut() else {
            return 0;
        };
        let s = p.hist.stall(t, &uses_of(insn, info, p.dp));
        p.issue = t + s as u64;
        s
    }

    // TRLC-LINKS: REQ-SIM-010
    /// The loop state before the current instruction.
    pub(super) fn plus_loop_before(&self) -> LoopBefore {
        LoopBefore {
            lsp: self.core.lsp,
            entry: self.core.loop_top(),
            top: self.core.pcstk_top() & 0xFF_FFFF,
        }
    }

    // TRLC-LINKS: REQ-SIM-010
    /// The branch of the instruction for the BTB, if it is one; `None` for RTI (7 cycles,
    /// table 4-40 note **) and RTS (predicted from the PC stack, taken as right: 2/0).
    fn plus_branch(&self, e: &Ended) -> Option<btb::Branch> {
        let (delayed, ci) = match e.insn.kind {
            Kind::Branch { db, ci, .. } => (db, ci),
            Kind::Cjump(_) => (true, false),
            _ => return None,
        };
        let target = self.core.delay.as_ref().map_or(self.core.pc, |d| d.target);
        // PRM 4-13 3b: branches in the last three instructions of a loop are not predicted;
        // 4-11: nor JUMP (CI)
        let in_tail = e.lb.entry.is_some_and(|l| l.end().wrapping_sub(e.pc) < 3);
        Some(btb::Branch {
            pc: e.pc,
            taken: self.cost.branch > 0,
            target,
            conditional: !e.insn.cond.is_true(),
            delayed,
            masked: ci || in_tail,
        })
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Flush cycles of a return (table 4-40 note **; RTS from the return prediction).
    fn return_cost(&self, e: &Ended) -> Option<u32> {
        match e.insn.kind {
            Kind::Return { rti: true, .. } => Some(7 * (self.cost.branch > 0) as u32),
            Kind::Return { db, .. } => Some(2 * (self.cost.branch > 0 && !db) as u32),
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Flush cycles of a branch (table 4-4 with the BTB, 4-39, 4-40 note **) and of a loop
    /// exit or abort (tables 4-41, 4-42), in place of the ADSP-2146x values.
    fn plus_flushes(&mut self, e: &Ended) {
        if let Some(c) = self.return_cost(e) {
            self.cost.branch = c;
        } else if let Some(b) = self.plus_branch(e) {
            let btb = &mut self.plus.as_mut().expect("SHARC+ core").btb;
            self.cost.branch = btb.resolve(&b);
        }
        self.cost.loops = self.plus_loop_cost(e);
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Flush cycles of a loop abort (table 4-42) and of a loop that ends at this instruction
    /// (table 4-41).
    fn plus_loop_cost(&self, e: &Ended) -> u32 {
        let la = matches!(e.insn.kind, Kind::Branch { la: true, .. }) && self.cost.loops > 0;
        let abort = if la { timing::loop_abort_cost() } else { 0 };
        let ended =
            e.lb.entry
                .filter(|l| self.core.lsp < e.lb.lsp && l.end() == e.pc);
        let exit = ended.map_or(0, |l| timing::loop_exit_cost(self.plus_loop_exit(l, e)));
        abort + exit
    }

    // TRLC-LINKS: REQ-SIM-010
    /// The loop `l` that ends at `e`, with the mode its DO recorded (PRM 4-37: MODE2.SLOWLOOP
    /// overrides `(F)`).
    fn plus_loop_exit(&self, l: LoopEntry, e: &Ended) -> timing::LoopExit {
        let mode = self
            .plus
            .as_ref()
            .and_then(|p| p.loops.get(e.lb.lsp.wrapping_sub(1)))
            .copied()
            .unwrap_or_default();
        timing::LoopExit {
            len: l.end().wrapping_sub(e.lb.top) + 1,
            arith: l.term() != 15 && l.term() != 31,
            f1: mode.f1 && self.core.mode2 & crate::regs::mode2::SLOWLOOP == 0,
            count: mode.count,
        }
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Whether the DO being executed has the SHARC+ mode bit `(F)` (PRM 15-23); false on the
    /// ADSP-2146x.
    pub(crate) fn plus_f1_do(&self) -> bool {
        self.plus
            .as_ref()
            .is_some_and(|p| p.ext.op == sharc_isa::target::PlusOp::F1Loop)
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Record the mode of the loop stack entry just pushed (a DO, or PUSH LOOP); nothing on
    /// the ADSP-2146x.
    pub(crate) fn plus_loop_pushed(&mut self, mode: crate::plus::LoopMode) {
        let i = self.core.lsp.wrapping_sub(1);
        if let Some(m) = self.plus.as_mut().and_then(|p| p.loops.get_mut(i)) {
            *m = mode;
        }
    }

    // TRLC-LINKS: REQ-SIM-002, REQ-SIM-010
    /// The shared timing model of the simulated core (`sharc_isa::machine`).
    pub(crate) fn machine(&self) -> &'static dyn Machine {
        if self.plus.is_some() {
            &SharcPlus
        } else {
            &Adsp2146x
        }
    }

    // TRLC-LINKS: REQ-SIM-010
    /// The mode of the loop stack's top entry (default on the ADSP-2146x or an empty stack).
    pub(crate) fn plus_loop_top(&self) -> crate::plus::LoopMode {
        let i = self.core.lsp.wrapping_sub(1);
        self.plus
            .as_ref()
            .and_then(|p| p.loops.get(i))
            .copied()
            .unwrap_or_default()
    }

    // TRLC-LINKS: REQ-SIM-010
    /// What the instruction produced (the inputs of the following stall checks).
    fn plus_writes(&self, e: &Ended, dp: Option<DpOp>, cond_fresh: bool) -> Writes {
        let mut w = Writes {
            compute: e.ex && e.info.any,
            cjump: matches!(e.insn.kind, Kind::Cjump(_) | Kind::Rframe),
            ..Default::default()
        };
        // DAG registers written by loads and transfers (not immediates, table 4-38 row 4)
        if !matches!(e.insn.kind, Kind::LoadImm { .. }) {
            w.dag = self.core.dag_written[0];
            w.dag_cond = cond_fresh;
        }
        if !e.ex {
            return w;
        }
        let (fp, fmul) = two_cycle_writes(&e.insn.op);
        let dpw = dp.map_or(0, dp_writes);
        // a conditional fixed-point compute on a condition set just before (table 4-36)
        let cond_fixed = if cond_fresh { e.info.alu_mul_dst } else { 0 };
        Writes {
            fp: fp | cond_fixed,
            fp_fmul: fmul,
            alu_mul: e.info.alu_mul_dst,
            any: e.info.alu_mul_dst | fp | dpw | loads_of(e.insn),
            dp: dpw,
            ..w
        }
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Finish the cost of the current instruction on a SHARC+ core: its own 64-bit cycles
    /// (table 3-13) and the flushes; and record what it produced.
    pub(super) fn plus_end(&mut self, e: &Ended) {
        let Some(p) = self.plus.as_ref() else {
            return;
        };
        let (t, dp) = (p.issue, p.dp);
        let cond_fresh = !e.insn.cond.is_true() && p.hist.cond_at == Some(p.prev_issue);
        if e.ex {
            self.cost.hazard += dp.map_or(0, |d| timing::dp_own_stalls(d.template()));
        }
        self.plus_flushes(e);
        let w = self.plus_writes(e, dp, cond_fresh);
        if let Some(p) = self.plus.as_mut() {
            p.hist.record(t, &w);
            p.prev_issue = t;
        }
    }
}
