// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Instructions the pipeline has fetched already when a store rewrites them, in the reference,
//! block and JIT tiers, and the bytes a snapshot saves them to.
mod common;
use common::*;
use sharc::mem::Width;
use sharc::{NullBus, Sharc, Stop, Ureg};
use sharc_isa::compute::AluOp;
use sharc_isa::{Cond, Op};

const TIERS: [(bool, bool); 3] = [(true, false), (false, false), (false, true)];

fn run_tier(prog: &[u64], (slow, jit): (bool, bool), px: u64) -> Sharc {
    let mut s = machine(prog);
    s.slow_only = slow;
    s.jit = jit;
    s.jit_promote_work = 0;
    s.core.px = px << 16;
    let stop = s.run(&mut NullBus, 2000, None);
    assert_eq!(stop.reason, Stop::Idle, "slow={slow} jit={jit}");
    s
}

// TRLC-LINKS: REQ-SIM-002
/// A store rewrites the instruction `ahead` places after it in the loop: up to three places the old one
/// still runs in this pass, from four places on the new one does. The second pass runs the new one.
#[test]
fn a_rewritten_instruction_ahead_runs_as_fetched() {
    let old = comp(alu(AluOp::Add, [7, 7, 8]));
    let new = comp(alu(AluOp::Add, [6, 6, 8]));
    for ahead in 1..=6u32 {
        let mut prog = vec![li(Ureg::r(8), 1), do_lce(2, 7)];
        let body = CODE + 2;
        prog.push(abs_move(PM_WRITE, Ureg::PX, body + ahead));
        prog.extend((1..7).map(|k| if k == ahead { old } else { nop() }));
        prog.push(idle());
        let want = if ahead <= 3 { (1, 1) } else { (0, 2) };
        for tier in TIERS {
            let s = run_tier(&prog, tier, new);
            assert_eq!((fx(&s, 7), fx(&s, 6)), want, "ahead={ahead} {tier:?}");
        }
    }
}

// TRLC-LINKS: REQ-SIM-002
/// A one-instruction loop that writes itself again in each pass: every pass is fetched three
/// instructions before it runs, so the first rewriting shows in the fifth pass.
#[test]
fn each_pass_runs_the_word_of_its_own_fetch() {
    let new = comp(alu(AluOp::Add, [6, 6, 8]));
    for (passes, want) in [(4u16, 0), (5, 1), (9, 5)] {
        let prog = [
            li(Ureg::r(8), 1),
            do_lce(passes, 1),
            abs_move(PM_WRITE, Ureg::PX, CODE + 2),
            idle(),
        ];
        for tier in TIERS {
            let s = run_tier(&prog, tier, new);
            assert_eq!(fx(&s, 6), want, "passes={passes} {tier:?}");
        }
    }
}

// TRLC-LINKS: REQ-SIM-002
/// The compiled loop that stores to another loop's code drops what it knew of that code: the
/// JIT tier runs here, and the rewritten instruction takes effect.
#[test]
fn a_compiled_loop_that_writes_code_is_noticed() {
    let target = 0xA_C100u32; // pm48 view of 0xB_2180 (normal word)
    let (old, new) = (li(Ureg::r(5), 0x11), li(Ureg::r(5), 0x22));
    let prog = [
        jump(T, CALL, target),
        li(Ureg::i(4), 0xB_2180 - 41),
        li(Ureg::m(4), 1),
        li(Ureg::r(0), u32::try_from(new & 0xFFFF_FFFF).unwrap()),
        do_lce(6, 3), // entered often enough for the inner loop to be compiled
        do_lce(7, 1),
        mem3((T, Op::None), DM_WRITE, (Ureg::r(0), post(4, 4))),
        nop(),
        jump(T, CALL, target),
        idle(),
    ];
    for (slow, jit) in TIERS {
        let mut s = machine(&prog);
        s.slow_only = slow;
        s.jit = jit;
        s.jit_promote_work = 0;
        s.load_pm48(target, &[old, rts(T, false)]).unwrap();
        let stop = s.run(&mut NullBus, 2000, None);
        assert_eq!((stop.reason, fx(&s, 5)), (Stop::Idle, 0x22), "{slow} {jit}");
        assert!(!jit || s.stats.jit > 0, "{:?}", s.stats);
    }
}

// TRLC-LINKS: REQ-SIM-002
/// A word kept for a loop that has ended does not stand in for the next loop's: the store in the
/// second loop rewrites an instruction that is the same number of instructions away.
#[test]
fn a_loop_just_left_keeps_no_word_of_the_next() {
    let (old, new) = (
        comp(alu(AluOp::Add, [7, 7, 8])),
        comp(alu(AluOp::Add, [6, 6, 8])),
    );
    let second = CODE + 6;
    let prog = [
        li(Ureg::r(8), 1),
        li(Ureg::r(9), 0),
        do_lce(1, 1),
        abs_move(PM_WRITE, Ureg::PX, CODE + 3),
        do_lce(1, 3),
        abs_move(PM_WRITE, Ureg::PX, second),
        old,
        nop(),
        idle(),
    ];
    for tier in TIERS {
        let s = run_tier(&prog, tier, new);
        assert_eq!((fx(&s, 7), fx(&s, 6)), (1, 0), "{tier:?}");
    }
}

// TRLC-LINKS: REQ-SIM-002
/// VISA: a store makes the next instruction a longer one; the pipeline goes on at the addresses
/// of the short one it has fetched, and a second store reaches the one after it too late.
#[test]
fn a_store_that_changes_an_instructions_size_leaves_the_fetched_ones() {
    const BASE: u32 = 0x12_4000;
    const STORE16: u32 = 0x9030; // DM(I0, M0) = R0
    const NOP32: u32 = 0x0180;
    let inc = |r| {
        let op = sharc_isa::compute::ShortCompute {
            op: 5,
            rn: r,
            rx: r,
        };
        let w = insn(
            sharc_isa::FormId::T2c,
            (T, Op::Short(op)),
            ([None, None], sharc_isa::Kind::Plain),
        );
        u32::try_from(w >> 32).unwrap()
    };
    let long = |w: u64| [32, 16, 0].map(|b| u32::try_from(w >> b & 0xFFFF).unwrap());
    let mut words = Vec::new();
    words.extend(long(do_lce(1, 17)));
    words.extend(long(abs_move(DM_WRITE, Ureg::r(3), BASE + 6)));
    words.extend([STORE16, inc(1)]);
    (0..4).for_each(|_| words.extend(long(nop())));
    words.extend(long(idle()));
    for (slow, jit) in TIERS {
        let mut s = machine(&[]);
        for (a, w) in (BASE..).zip(&words) {
            s.side.mem.write(a, Width::W16, u64::from(*w)).unwrap();
        }
        s.core.pc = BASE;
        s.core.pe[0].r[3] = u64::from(NOP32) << 8;
        s.core.pe[0].r[0] = u64::from(inc(2)) << 8;
        s.core.dag.i[0] = BASE + 7;
        s.core.dag.m[0] = 0;
        (s.slow_only, s.jit) = (slow, jit);
        let stop = s.run(&mut NullBus, 200, None);
        assert_eq!(
            (stop.reason, fx(&s, 1), fx(&s, 2)),
            (Stop::Idle, 1, 0),
            "{slow} {jit}"
        );
    }
}

// TRLC-LINKS: REQ-SIM-002
/// A loop that jumps from one memory block to the next: stores to its code are noticed in both.
#[test]
fn a_loop_over_two_memory_blocks_runs_what_it_fetched() {
    let add = |r| comp(alu(AluOp::Add, [r, r, 8]));
    let low = |w: u64| u32::try_from(w & 0xFFFF_FFFF).unwrap();
    let first = [
        li(Ureg::r(8), 1),
        li(Ureg::r(0), low(add(6))),
        li(Ureg::r(1), low(add(4))),
        do_lce(2, 0xE_0004 - 0xC_00FF),
        abs_move(DM_WRITE, Ureg::r(0), 0xC_0183), // the low word of 0xC_0102
        nop(),
        add(7),
        jump(T, JUMP, 0xE_0000),
    ];
    let second = [
        abs_move(DM_WRITE, Ureg::r(1), 0xE_0003), // the low word of 0xE_0002
        nop(),
        add(5),
        nop(),
        nop(),
        idle(),
    ];
    for (slow, jit) in TIERS {
        let mut s = machine(&[]);
        s.load_pm48(0xC_00FC, &first).unwrap();
        s.load_pm48(0xE_0000, &second).unwrap();
        s.core.pc = 0xC_00FC;
        (s.slow_only, s.jit) = (slow, jit);
        let stop = s.run(&mut NullBus, 200, None);
        let got = [7, 6, 5, 4].map(|r| fx(&s, r));
        assert_eq!((stop.reason, got), (Stop::Idle, [1; 4]), "{slow} {jit}");
    }
}

// TRLC-LINKS: REQ-SIM-002
/// IDLE keeps the next three words in the order of their addresses, and the one a store in the
/// loop has rewritten since as it was fetched.
#[test]
fn idle_keeps_what_the_loop_has_fetched() {
    let old = comp(alu(AluOp::Add, [7, 7, 8]));
    let prog = [
        do_lce(2, 6),
        abs_move(PM_WRITE, Ureg::PX, CODE + 3),
        idle(),
        old,
        nop(),
        nop(),
        nop(),
    ];
    let mut s = machine(&prog);
    s.core.px = comp(alu(AluOp::Add, [6, 6, 8])) << 16;
    for _ in 0..3 {
        s.step(&mut NullBus).unwrap();
    }
    let kept: Vec<_> = s.core.prefetch.iter().map(|p| (p.addr, p.word)).collect();
    let want = [(CODE + 3, old), (CODE + 4, nop()), (CODE + 5, nop())];
    assert_eq!(kept, want);
}

// TRLC-LINKS: REQ-SIM-002
/// Condition 14 does not exist on the ADSP-21371 (PGR table 10-4), as a loop's end neither.
#[test]
fn strict_21371_refuses_condition_14_as_a_loop_end() {
    for (chip, halts) in [
        (sharc::Chip::Adsp21371, true),
        (sharc::Chip::Adsp21469, false),
    ] {
        let mut s = machine(&[do_until(Cond(14), 1), nop(), idle()]);
        s.set_chip(chip);
        s.strict = true;
        let stop = s.run(&mut NullBus, 50, None);
        assert_eq!(
            matches!(stop.reason, Stop::Halt(_)),
            halts,
            "{chip}: {stop:?}"
        );
    }
}

#[cfg(feature = "snapshot")]
mod snapshots {
    use super::*;
    use sharc::core::{Prefetch, PrefetchKind};

    // TRLC-LINKS: REQ-SIM-020
    /// The words fetched before an IDLE keep the bytes of `(addr, word, visa)`; a word of a loop has a
    /// value no `bool` has, so that an older reader refuses it.
    #[test]
    fn fetched_words_keep_their_bytes() {
        for (visa, kind) in [(false, PrefetchKind::Isa), (true, PrefetchKind::Visa)] {
            let p = Prefetch {
                addr: 0x9_0001,
                word: 0x1234_5678_9ABC,
                kind,
            };
            let b = postcard::to_stdvec(&p).unwrap();
            assert_eq!(b, postcard::to_stdvec(&(p.addr, p.word, visa)).unwrap());
            assert_eq!(postcard::from_bytes::<Prefetch>(&b), Ok(p));
        }
        let p = Prefetch {
            addr: 1,
            word: 2,
            kind: PrefetchKind::Loop { at: 3, visa: false },
        };
        let b = postcard::to_stdvec(&p).unwrap();
        assert!(postcard::from_bytes::<(u32, u64, bool)>(&b).is_err());
        assert_eq!(postcard::from_bytes::<Prefetch>(&b), Ok(p));
    }

    // TRLC-LINKS: REQ-SIM-020
    /// A core saved and restored after any number of steps of a self-rewriting loop goes on as
    /// the one that was not.
    #[test]
    fn a_run_goes_on_from_any_step() {
        let prog = [
            li(Ureg::r(8), 1),
            do_lce(6, 1),
            abs_move(PM_WRITE, Ureg::PX, CODE + 2),
            idle(),
        ];
        let new = comp(alu(AluOp::Add, [6, 6, 8]));
        let whole = run_tier(&prog, (true, false), new);
        for steps in 0..8 {
            let mut s = machine(&prog);
            s.core.px = new << 16;
            for _ in 0..steps {
                s.step(&mut NullBus).unwrap();
            }
            let b = postcard::to_stdvec(&s.snapshot()).unwrap();
            let mut t = machine(&[]);
            t.restore(&postcard::from_bytes(&b).unwrap());
            let _ = t.run(&mut NullBus, 2000, None);
            assert_eq!(fx(&t, 6), fx(&whole, 6), "after {steps} steps");
        }
    }
}
