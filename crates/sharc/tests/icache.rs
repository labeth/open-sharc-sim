// ENGMODEL-OWNER-UNIT: FU-SHARC
//! The instruction cache for internal PM-bus conflicts (PGR 4-80..4-84, Tables 4-30..4-33): an
//! instruction with a PM data access conflicts with the fetch of instruction n+2; a miss stalls
//! one cycle and loads n+2 into the cache, a hit costs nothing. MODE2.CADIS disables the cache
//! (every conflict stalls), CAFRZ freezes it (no loads), FLUSH CACHE empties it. All tiers agree.
mod common;

use common::*;
use sharc::regs::mode2 as M2;
use sharc::{NullBus, Ureg};
use sharc_isa::insn::StackOps;
use sharc_isa::Op;

/// Cycles of the PM-accessing instruction in each of three passes of
/// `top: dual (PM read); [FLUSH CACHE;] NOP; JUMP top` on the reference interpreter.
fn pm_costs(mode2: u32, flush: bool) -> Vec<u32> {
    let passes = 3;
    let mut prog = vec![
        li(Ureg::i(0), DATA),
        li(Ureg::m(0), 0),
        li(Ureg::i(8), DATA + 0x10),
        li(Ureg::m(8), 0),
        // no DAG load stall on the first pass
        nop(),
        nop(),
    ];
    let top = CODE + prog.len() as u32;
    prog.push(dual(Op::None, (false, 0, 0, 0), (false, 8, 8, 1)));
    if flush {
        prog.push(stack(StackOps {
            flush_cache: true,
            ..Default::default()
        }));
    }
    prog.push(nop());
    prog.push(jump(T, JUMP, top));
    let mut s = machine(&prog);
    s.core.mode2 |= mode2;
    s.slow_only = true;
    let mut bus = NullBus;
    let mut out = Vec::new();
    for _ in 0..200 {
        if out.len() == passes {
            break;
        }
        let at = s.core.pc;
        let c = s.step(&mut bus).unwrap();
        if at == top {
            out.push(c);
        }
    }
    out
}

// TRLC-LINKS: REQ-SIM-010
#[test]
fn pm_conflict_miss_then_hit() {
    let c = pm_costs(0, false);
    assert_eq!(c[0], c[1] + 1, "{c:?}");
    assert_eq!(c[1], c[2], "{c:?}");
}

// TRLC-LINKS: REQ-SIM-010
#[test]
fn pm_conflict_cache_disabled_frozen_flushed() {
    let base = pm_costs(0, false);
    // CADIS: every conflict stalls
    assert_eq!(pm_costs(M2::CADIS, false), vec![base[0]; 3]);
    // CAFRZ on an empty cache: nothing is loaded, every conflict stalls
    assert_eq!(pm_costs(M2::CAFRZ, false), vec![base[0]; 3]);
    // EXTCADIS does not affect internal code
    assert_eq!(pm_costs(M2::EXTCADIS, false), base);
    // FLUSH CACHE in the loop: a miss every pass
    let f = pm_costs(0, true);
    assert_eq!(f[0], f[1], "{f:?}");
    assert_eq!(f[0], base[0], "{f:?}");
}

/// The fast tiers charge the same conflicts over a long run (blocks and the JIT).
// TRLC-LINKS: REQ-SIM-010
#[test]
fn pm_conflict_all_tiers() {
    for m2 in [0, M2::CADIS, M2::CAFRZ] {
        let prog = [
            li(Ureg::i(0), DATA),
            li(Ureg::m(0), 1),
            li(Ureg::l(0), 32),
            li(Ureg::b(0), DATA),
            li(Ureg::i(8), DATA + 0x100),
            li(Ureg::m(8), 1),
            li(Ureg::l(8), 32),
            li(Ureg::b(8), DATA + 0x100),
            bit(sharc_isa::insn::BitOp::Set, Ureg::MODE1, 1 << 24),
            do_lce(5000, 3),
            dual(Op::None, (false, 0, 0, 0), (false, 8, 8, 1)),
            nop(),
            dual(Op::None, (false, 0, 0, 2), (true, 8, 8, 3)),
            idle(),
        ];
        let mut res = Vec::new();
        for (slow, jit) in [(true, false), (false, false), (false, true)] {
            let mut s = machine(&prog);
            s.core.mode2 |= m2;
            s.slow_only = slow;
            s.jit = jit;
            s.jit_promote_work = 0;
            let mut bus = NullBus;
            let x = s.run(&mut bus, 10_000_000, None);
            res.push((x.cycles, format!("{:?}", s.core), s.stats.jit > 0));
        }
        assert_eq!((res[1].0, res[2].0), (res[0].0, res[0].0), "mode2 {m2:#x}");
        assert_eq!((&res[1].1, &res[2].1), (&res[0].1, &res[0].1));
        // without the `jit` feature the third tier runs the blocks
        assert_eq!(
            res[2].2,
            cfg!(feature = "jit"),
            "the JIT ran (mode2 {m2:#x})"
        );
    }
}
