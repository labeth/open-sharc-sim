// SPDX-License-Identifier: GPL-3.0-or-later
// ENGMODEL-OWNER-UNIT: FU-SHARC
//! SHARC+ core: the PM-bus / instruction-fetch conflict and register transfers of fresh
//! two-cycle results (SHARC+ Core Programming Reference rev 1.5, "PRM").
//!
//! - PRM pp. 4-48..4-50 "Instruction Data Bus Conflicts", table 4-19, figure 4-9: a PM-bus data
//!   access conflicts with the fetch of instruction n+5; a miss stalls one cycle and loads n+5
//!   into the 32-entry instruction-conflict cache, a hit costs nothing (table 4-35 row 1). The
//!   ADSP-2146x keeps n+2 (tests/icache.rs).
//! - PRM table 4-43 row 1: a floating-point compute or multiplier result moved to a register
//!   outside its PE right after it is produced stalls one cycle; within the PE it does not.
mod common;

use common::*;
use sharc::{NullBus, Ureg};
use sharc_isa::compute::AluOp;
use sharc_isa::target::Cpu;
use sharc_isa::{FormId, Kind, Op};

/// A SHARC+ core with `prog` at CODE and I8/M8 set for the PM read `pm_read()`.
fn plus(prog: &[u64]) -> sharc::Sharc {
    let mut s = sharc::Sharc::new(400_000_000);
    s.set_cpu(Cpu::Adsp2156x);
    s.load_pm48(CODE, prog).unwrap();
    s.core.sysctl |= sharc::regs::sysctl::IIVT;
    s.core.pc = CODE;
    s.core.dag.i[8] = DATA;
    s.core.dag.m[8] = 0;
    s
}

/// `R1 = PM(I8, M8)` (type 3).
fn pm_read() -> u64 {
    mem3((T, Op::None), PM_READ, (Ureg::r(1), post(8, 8)))
}

/// Cycles of each step until the PC reaches `end`, with the PC of each step.
fn steps(s: &mut sharc::Sharc, end: u32) -> Vec<(u32, u32)> {
    let mut bus = NullBus;
    let mut out = Vec::new();
    while s.core.pc != end && out.len() < 200 {
        let at = s.core.pc;
        out.push((at, s.step(&mut bus).unwrap()));
    }
    out
}

// TRLC-LINKS: REQ-SIM-108
/// PRM table 4-19: straight-line code. The PM read at CODE+1 stalls once and caches the
/// instruction five after it (CODE+6), not the one two after it (the ADSP-2146x n+2).
#[test]
fn pm_conflict_caches_n_plus_5() {
    let mut prog = vec![nop(), pm_read()];
    prog.extend([nop(); 8]);
    let mut s = plus(&prog);
    let c = steps(&mut s, CODE + 9);
    let pm = c.iter().find(|x| x.0 == CODE + 1).unwrap().1;
    let ic = &s.core.icache;
    assert_eq!(
        (pm, ic.contains(CODE + 6), ic.contains(CODE + 3)),
        (2, true, false),
        "{c:?}"
    );
}

// TRLC-LINKS: REQ-SIM-108
/// The conflicting fetch follows the loop back (PRM table 4-1 F1: the fetch address is matched
/// against the cache). Loop `top: PM read; nop; nop; end: nop` three times: in the first pass
/// n+5 is top+1 (miss, stall), in the second it hits, in the last the loop does not go back
/// and n+5 is the instruction at top+5 (miss, stall).
#[test]
fn pm_conflict_follows_the_loop() {
    let body = 4;
    let mut prog = vec![do_lce(3, body) | 1 << 23, pm_read()];
    prog.extend([nop(); 9]);
    let top = CODE + 1;
    let mut s = plus(&prog);
    let c = steps(&mut s, top + body as u32 + 2);
    let pm: Vec<u32> = c.iter().filter(|x| x.0 == top).map(|x| x.1).collect();
    let ic = &s.core.icache;
    assert_eq!(
        (pm, ic.contains(top + 1), ic.contains(top + 5)),
        (vec![2, 1, 2], true, true),
        "{c:?}"
    );
}

/// Cycles of the transfer `xfer` right after `F1 = F2 + F3`.
fn after_fadd(xfer: u64) -> u32 {
    let mut s = plus(&[comp(alu(AluOp::FAdd, [1, 2, 3])), xfer, nop()]);
    let c = steps(&mut s, CODE + 2);
    c[1].1
}

// TRLC-LINKS: REQ-SIM-109
/// PRM table 4-43 row 1: the fresh float result moved within its PE (`R5 = R1`) does not
/// stall; moved to the other PE (`S5 = R1`, `R1 <-> S5`) or out of the register file
/// (`USTAT1 = R1`) it stalls one cycle.
#[test]
fn fresh_result_transfers_by_pe() {
    let swap = ctl(FormId::T5SwapA, T, Kind::Swap { dreg: 1, cdreg: 5 });
    let got = [
        mov(Ureg::r(5), Ureg::r(1)),
        mov(Ureg::s(5), Ureg::r(1)),
        swap,
        mov(Ureg::USTAT1, Ureg::r(1)),
    ]
    .map(after_fadd);
    assert_eq!(got, [1, 2, 2, 2]);
}
