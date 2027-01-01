// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Instructions the pipeline has fetched already when a store rewrites them, in the reference,
//! block and JIT tiers, and the bytes a snapshot saves them to.
mod common;
use common::*;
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
