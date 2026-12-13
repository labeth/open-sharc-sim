// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Cycle counts from the PGR stall examples (4-110..4-120).
mod common;
use common::*;
use sharc::exec::Cost;
use sharc::{NullBus, TraceEvent, Ureg};
use sharc_isa::compute::{AluOp::*, Compute, MfAlu, MfMul, MulOp};
use sharc_isa::Cond;
use std::sync::{Arc, Mutex};

/// Run `prog` to its last instruction; return the cost of each retired instruction.
fn costs(prog: &[u64]) -> Vec<(u32, Cost)> {
    let mut s = machine(prog);
    let log = Arc::new(Mutex::new(vec![]));
    let l2 = log.clone();
    s.trace = Some(Box::new(move |e: &TraceEvent| {
        if let TraceEvent::Retired { pc, cost, .. } = e {
            l2.lock().unwrap().push((*pc - CODE, *cost));
        }
    }));
    let mut bus = NullBus;
    let end = CODE + prog.len() as u32 - 1;
    while s.core.pc != end {
        s.step(&mut bus).unwrap();
    }
    let v = log.lock().unwrap().clone();
    v
}

// TRLC-LINKS: REQ-SIM-010
#[test]
fn multiplier_operands_from_previous_alu() {
    // PGR 4-111: F0 = F0+F4, F1 = F0-F4; F0 = F0*F1 stalls one cycle
    let dual = Compute::DualAddSub {
        float: true,
        ra: 0,
        rs: 1,
        rx: 0,
        ry: 4,
    };
    let fm = mul(MulOp::FMul, [0, 0, 1]);
    let c = costs(&[comp(dual), comp(fm), nop()]);
    assert_eq!(c[1].1.hazard, 1);
    // one operand only: no stall
    let c = costs(&[
        comp(alu(FAdd, [0, 0, 4])),
        comp(mul(MulOp::FMul, [2, 0, 3])),
        nop(),
    ]);
    assert_eq!(c[1].1.hazard, 0);
}

// TRLC-LINKS: REQ-SIM-010
#[test]
fn fixed_after_float_multiply() {
    // PGR 4-118: F0 = F0*F4; F5 = FLOAT R1 stalls
    let c = costs(&[
        comp(mul(MulOp::FMul, [0, 0, 4])),
        comp(alu(Float, [5, 1, 0])),
        comp(alu(Dec, [5, 5, 0])),
        nop(),
    ]);
    assert_eq!((c[1].1.hazard, c[2].1.hazard), (1, 0));
}

// TRLC-LINKS: REQ-SIM-010
#[test]
fn conditional_branch_after_compute() {
    // PGR 4-115: R0 = R0 - 1; IF NE RTS stalls a cycle (plus the RTS's 3 lost cycles)
    let mut s = machine(&[]);
    s.core.pc_push(CODE + 3);
    let prog = [
        comp(alu(Dec, [0, 0, 0])),
        rts(Cond(16), false),
        nop(),
        nop(),
    ];
    s.load_pm48(CODE, &prog).unwrap();
    s.core.pe[0].r[0] = 5 << 8;
    let mut bus = NullBus;
    s.step(&mut bus).unwrap();
    assert_eq!(s.step(&mut bus).unwrap(), 1 + 1 + 3);
}

// TRLC-LINKS: REQ-SIM-010
#[test]
fn multiplier_flag_branch_after_multiply() {
    // PGR 4-116: R0 = R0*R1 (SSI); IF MV CALL stalls two cycles
    let m = mul(
        MulOp::Mul {
            dst: sharc_isa::compute::MulDst::Rn,
            m: sharc_isa::compute::MulMod {
                xs: true,
                ys: true,
                frac: false,
                rnd: false,
            },
        },
        [0, 0, 1],
    );
    let c = costs(&[comp(m), jump(Cond(5), CALL, CODE + 3), nop(), nop()]);
    assert_eq!(c[1].1.hazard, 2);
}

// TRLC-LINKS: REQ-SIM-010
#[test]
fn dag_load_stalls() {
    // PGR listing 4-7: M0 = 1; DM(I2, M0) = R1 stalls 2; with one instruction between, 1
    let st = |i, m| {
        mem3(
            (Cond::TRUE, sharc_isa::Op::None),
            DM_WRITE,
            (Ureg::r(1), post(i, m)),
        )
    };
    let c = costs(&[
        li(Ureg::i(2), DATA),
        nop(),
        nop(),
        li(Ureg::m(0), 1),
        st(2, 0),
        nop(),
    ]);
    assert_eq!(c[4].1.dag, 2);
    let c = costs(&[
        li(Ureg::i(2), DATA),
        nop(),
        nop(),
        li(Ureg::m(0), 1),
        li(Ureg::r(0), 8),
        st(2, 0),
        nop(),
    ]);
    assert_eq!(c[5].1.dag, 1);
    // M3 written, M0 used: no stall (M registers stall only when the same register is reused)
    let c = costs(&[
        li(Ureg::i(3), DATA),
        nop(),
        nop(),
        li(Ureg::m(3), 1),
        st(3, 0),
        nop(),
    ]);
    assert_eq!(c[4].1.dag, 0);
}

// TRLC-LINKS: REQ-SIM-010
#[test]
fn multifunction_constraint_example() {
    // multifunction with operands from an unrelated earlier instruction: no hazard
    let mf = Compute::MulAlu {
        mul: MfMul::FMul,
        alu: MfAlu::FAdd,
        rm: 8,
        ra: 12,
        xm: 0,
        ym: 4,
        xa: 8,
        ya: 12,
    };
    let c = costs(&[li(Ureg::r(0), 0), nop(), comp(mf), nop()]);
    assert_eq!(c[2].1.total(), 0);
}

// TRLC-LINKS: REQ-SIM-010
#[test]
fn dm_access_to_the_code_block() {
    // PGR 4-83 ("Block Conflicts") and 7-20 rule 1: a DM-bus data access to the internal block
    // the sequencer fetches from conflicts with the fetch (single-ported block, DM first); the
    // cache does not hide it. Code runs from block 0 (CODE); data in block 0 costs a cycle,
    // data in block 1 (DATA) does not. Same in every tier.
    let prog = |addr: u32| {
        vec![
            li(Ureg::i(0), addr),
            li(Ureg::m(0), 1),
            nop(),
            nop(),
            mem3(
                (Cond::TRUE, sharc_isa::Op::None),
                DM_READ,
                (Ureg::r(1), post(0, 0)),
            ),
            mem3(
                (Cond::TRUE, sharc_isa::Op::None),
                DM_WRITE,
                (Ureg::r(1), post(0, 0)),
            ),
            nop(),
            nop(),
        ]
    };
    for (addr, extra) in [(0x9_C000, 1), (DATA, 0)] {
        let c = costs(&prog(addr));
        // the load (4) and the store (5)
        for k in [4, 5] {
            assert_eq!(c[k].1.hazard, extra, "{addr:#x} insn {k}: {:?}", c[k].1);
        }
        // the fast tiers agree on the total
        let (mut a, mut b) = (machine(&prog(addr)), machine(&prog(addr)));
        a.slow_only = true;
        let (xa, xb) = (a.run(&mut NullBus, 9, None), b.run(&mut NullBus, 9, None));
        assert_eq!(
            (xa.cycles, a.core.insns),
            (xb.cycles, b.core.insns),
            "{addr:#x}"
        );
    }
}

// TRLC-LINKS: REQ-SIM-010
#[test]
fn fetch_block_stall_counts_agree_in_every_tier() {
    // a counter loop loading from block 0 (the code's block) through a circular buffer: the
    // stall counter (SHARC_STATS) gives the same per-instruction counts in the interpreter, the
    // blocks and the JIT
    let prog = vec![
        li(Ureg::i(0), 0x9_C000),
        li(Ureg::b(0), 0x9_C000),
        li(Ureg::l(0), 16),
        li(Ureg::m(0), 1),
        bit(
            sharc_isa::insn::BitOp::Set,
            Ureg::MODE1,
            sharc::regs::mode1::CBUFEN,
        ),
        do_lce(200, 2),
        comp(alu(Add, [2, 2, 1])),
        mem3(
            (Cond::TRUE, sharc_isa::Op::None),
            DM_READ,
            (Ureg::r(1), post(0, 0)),
        ),
        nop(),
        nop(),
    ];
    let mut counts = vec![];
    for (slow, jit) in [(true, false), (false, false), (false, true)] {
        let mut s = machine(&prog);
        s.slow_only = slow;
        s.jit = jit;
        s.jit_promote_work = 0;
        s.fb_stalls = Some(Box::default());
        let _ = s.run(&mut NullBus, 2000, None);
        let m = s.fb_stalls.take().unwrap();
        let mut v: Vec<(u32, u64)> = m.into_iter().collect();
        v.sort();
        counts.push((v, s.stats.jit));
    }
    assert_eq!(counts[0].0, vec![(CODE + 7, 200)], "reference");
    assert_eq!(counts[1].0, counts[0].0, "blocks");
    assert_eq!(counts[2].0, counts[0].0, "JIT");
    // without the `jit` feature the third tier runs the blocks
    assert_eq!(
        counts[2].1 > 0,
        cfg!(feature = "jit"),
        "the JIT ran the loop"
    );
}

// TRLC-LINKS: REQ-SIM-010
#[test]
fn last_step_start_is_exact_in_every_tier() {
    // a run ends past its budget only by finishing a step that started before it: every tier
    // reports that step's start (`CoreSide::last_step_cycles`) like a step-by-step reference
    let prog = vec![
        li(Ureg::i(0), 0x9_C000),
        li(Ureg::b(0), 0x9_C000),
        li(Ureg::l(0), 16),
        li(Ureg::m(0), 1),
        bit(
            sharc_isa::insn::BitOp::Set,
            Ureg::MODE1,
            sharc::regs::mode1::CBUFEN,
        ),
        do_lce(500, 2),
        comp(alu(Add, [2, 2, 1])),
        mem3(
            (Cond::TRUE, sharc_isa::Op::None),
            DM_READ,
            (Ureg::r(1), post(0, 0)),
        ),
        nop(),
        nop(),
    ];
    for budget in [3u64, 9, 10, 11, 40, 41, 333, 700, 1001] {
        let mut r = machine(&prog);
        r.slow_only = true;
        let mut start = 0;
        while r.side.cycles < budget {
            start = r.side.cycles;
            r.step(&mut NullBus).unwrap();
        }
        for (slow, jit) in [(true, false), (false, false), (false, true)] {
            let mut s = machine(&prog);
            s.slow_only = slow;
            s.jit = jit;
            s.jit_promote_work = 0;
            let _ = s.run(&mut NullBus, budget, None);
            let what = format!("budget {budget} slow {slow} jit {jit}");
            assert_eq!(s.side.cycles, r.side.cycles, "{what}: end");
            assert_eq!(s.side.last_step_cycles, start, "{what}: last step start");
            assert!(start < budget, "{what}");
            assert_eq!(s.side.last_step_start(), s.side.time_of(start));
        }
    }
}
