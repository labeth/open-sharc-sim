//! DAG registers moved through an index register of their own DAG (PGR 9-13 type 3, 9-56 type
//! 15, 6-17): stores and post-modify self-loads are errors (they stop a strict run), other loads
//! are counted warnings; cross-DAG moves are fine.

mod common;

use common::*;
use sharc::exec::LoopRule;
use sharc::{NullBus, Stop, Ureg, Width};
use sharc_isa::{Addr, Cond, FormId, Kind, Move, MoveReg, Op};

/// `ureg <-> DM|PM(addr)` in `form`: (pm, write), (register, address).
fn mv(form: FormId, (pm, write): (bool, bool), (u, addr): (Ureg, Addr)) -> u64 {
    let m = Move {
        pm,
        write,
        addr,
        reg: MoveReg::Reg(u),
        lw: false,
    };
    insn(form, (Cond::TRUE, Op::None), ([Some(m), None], Kind::Plain))
}

/// Run the one move (index registers point at data in block 1); the rules seen, the same-DAG
/// load count, and the stop reason of a strict run.
fn run(w: u64) -> (Vec<LoopRule>, u64, Stop) {
    let prog = [w, nop(), nop(), nop()];
    let prep = |s: &mut sharc::Sharc| {
        for k in 0..16 {
            s.core.dag.i[k] = DATA + 0x100;
            s.core.dag.m[k] = 1;
        }
        s.side
            .mem
            .write(DATA + 0x100, Width::W32, u64::from(DATA))
            .unwrap();
    };
    let mut s = machine(&prog);
    prep(&mut s);
    let _ = s.run(&mut NullBus, 4, None);
    let v = s.violations.iter().map(|v| v.rule).collect();
    let n = s.same_dag_loads;
    let mut t = machine(&prog);
    prep(&mut t);
    t.strict = true;
    let r = t.run(&mut NullBus, 4, None).reason;
    (v, n, r)
}

/// The strict run stopped on a PGR rule.
fn halted(r: &Stop) -> bool {
    matches!(r, Stop::Halt(m) if m.contains("PGR"))
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-009
#[test]
fn same_dag_stores_are_errors() {
    for (form, pm, idx, addr) in [
        (FormId::T3a, false, 7, Addr::Post { i: 7, m: 7 }),
        (FormId::T3a, false, 6, Addr::Pre { i: 6, m: 2 }),
        (FormId::T3a, true, 12, Addr::Post { i: 12, m: 14 }),
        (FormId::T15a, false, 6, Addr::PreImm { i: 6, imm: -2 }),
        (FormId::T15a, true, 9, Addr::PreImm { i: 9, imm: 1 }),
    ] {
        let base = if idx < 8 { 0 } else { 8 };
        for u in [
            Ureg::i(base),
            Ureg::m(base + 1),
            Ureg::l(base + 3),
            Ureg::b(base + 2),
        ] {
            let (v, n, r) = run(mv(form, (pm, true), (u, addr)));
            assert_eq!(v, [LoopRule::SameDagStore], "{form:?} {u:?} {addr:?}");
            assert_eq!(n, 0);
            assert!(halted(&r), "{form:?} {u:?}: {r:?}");
        }
    }
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-009
#[test]
fn post_modify_self_load_is_an_error() {
    let (v, _, r) = run(mv(
        FormId::T3a,
        (false, false),
        (Ureg::i(0), Addr::Post { i: 0, m: 1 }),
    ));
    assert_eq!(v, [LoopRule::SameDagPostLoad]);
    assert!(halted(&r));
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-009
#[test]
fn other_same_dag_loads_are_counted_warnings() {
    for (form, pm, u, addr) in [
        (
            FormId::T15a,
            false,
            Ureg::i(6),
            Addr::PreImm { i: 6, imm: 0 },
        ),
        (
            FormId::T15a,
            false,
            Ureg::b(3),
            Addr::PreImm { i: 0, imm: 2 },
        ),
        (FormId::T3a, false, Ureg::m(4), Addr::Pre { i: 4, m: 0 }),
        (FormId::T3a, true, Ureg::l(9), Addr::Post { i: 12, m: 14 }),
    ] {
        let (v, n, r) = run(mv(form, (pm, false), (u, addr)));
        assert_eq!(v, [LoopRule::SameDagLoad], "{u:?} {addr:?}");
        assert_eq!(n, 1);
        assert!(!halted(&r), "a warning must not stop a run: {r:?}");
    }
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-009
#[test]
fn cross_dag_moves_are_fine() {
    for (pm, write, u, addr) in [
        (false, true, Ureg::i(12), Addr::Pre { i: 1, m: 2 }),
        (true, false, Ureg::l(7), Addr::Pre { i: 12, m: 12 }),
        (false, true, Ureg::r(3), Addr::Post { i: 6, m: 6 }),
    ] {
        let (v, n, r) = run(mv(FormId::T3a, (pm, write), (u, addr)));
        assert!(v.is_empty(), "{u:?} {addr:?}: {v:?}");
        assert_eq!(n, 0);
        assert!(!halted(&r));
    }
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-009
#[test]
fn type_15b_in_visa_code() {
    // VISA (16/32-bit) form of `DM(<data7>, Ia) = ureg`: internal VISA code at 0x124000
    let w = mv(
        FormId::T15b,
        (false, true),
        (Ureg::i(1), Addr::PreImm { i: 6, imm: 3 }),
    );
    let n = sharc_isa::decode(w, sharc_isa::Space::Visa)
        .map(|i| i.size())
        .unwrap_or(3) as u32;
    let mut s = machine(&[]);
    for k in 0..16 {
        s.core.dag.i[k] = DATA + 0x100;
    }
    for k in 0..n {
        let parcel = (w >> (32 - 16 * k)) & 0xFFFF;
        s.side.mem.write(0x12_4000 + k, Width::W16, parcel).unwrap();
    }
    s.core.pc = 0x12_4000;
    s.slow_only = true;
    let _ = s.step(&mut NullBus);
    let v: Vec<LoopRule> = s.violations.iter().map(|v| v.rule).collect();
    assert_eq!(v, [LoopRule::SameDagStore]);
}
