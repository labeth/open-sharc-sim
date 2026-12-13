//! The PGR's program-structure rules for hardware loops (4-55, 4-56, 4-70, 4-74, type 8 (LA)):
//! violations are reported (a warning), and in strict mode the ones with undefined hardware
//! behaviour stop the run.

mod common;

use common::*;
use sharc::exec::LoopRule;
use sharc::{NullBus, Sharc, Stop, Ureg, Width};
use sharc_isa::compute::AluOp;
use sharc_isa::{Cond, Op};

/// Run `prog` (with `prep` applied) for a while in every tier; return the violations (the same
/// in each tier) and the stop reason in strict mode.
fn check(prog: &[u64], prep: impl Fn(&mut Sharc)) -> (Vec<LoopRule>, Stop) {
    let mut seen: Option<Vec<LoopRule>> = None;
    for slow in [true, false] {
        let mut s = machine(prog);
        prep(&mut s);
        s.slow_only = slow;
        let _ = s.run(&mut NullBus, 3000, None);
        let mut v: Vec<LoopRule> = s.violations.iter().map(|v| v.rule).collect();
        v.dedup();
        if let Some(p) = &seen {
            assert_eq!(p, &v, "tiers disagree");
        }
        seen = Some(v);
    }
    let mut s = machine(prog);
    prep(&mut s);
    s.strict = true;
    let x = s.run(&mut NullBus, 3000, None);
    (seen.unwrap(), x.reason)
}

fn halted(r: &Stop) -> bool {
    matches!(r, Stop::Halt(m) if m.contains("PGR"))
}

/// `JUMP self`, the end of each test program.
fn park(at: usize) -> u64 {
    jump(T, JUMP, CODE + at as u32)
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-009
#[test]
fn branch_in_last_three_instructions() {
    // 0: LCNTR = 3, DO 4 UNTIL LCE; 1: R0 = R0 + 1; 2: NOP; 3: JUMP 4; 4: NOP; 5: park
    let prog = [
        do_lce(3, 4),
        comp(alu(AluOp::Add, [0, 0, 1])),
        nop(),
        jump(T, JUMP, CODE + 4),
        nop(),
        park(5),
    ];
    let (v, r) = check(&prog, |_| {});
    assert_eq!(v, [LoopRule::BranchAtEnd]);
    assert!(halted(&r), "{r:?}");
    // the same jump earlier in a longer loop is fine
    let prog = [
        do_lce(3, 6),
        jump(T, JUMP, CODE + 2),
        nop(),
        nop(),
        nop(),
        nop(),
        nop(),
        park(7),
    ];
    let (v, r) = check(&prog, |_| {});
    assert!(v.is_empty(), "{v:?}");
    assert!(!halted(&r));
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-009
#[test]
fn nested_loops_sharing_an_end() {
    let prog = [do_lce(2, 4), do_lce(2, 3), nop(), nop(), nop(), park(5)];
    let (v, r) = check(&prog, |_| {});
    assert!(v.contains(&LoopRule::SharedEnd), "{v:?}");
    assert!(halted(&r));
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-009
#[test]
fn arithmetic_outer_loop_ends_too_close() {
    // outer DO UNTIL EQ ends at 5, inner counter loop at 4: needs >= 6
    let prog = [
        do_until(Cond(0), 5),
        do_lce(2, 3),
        nop(),
        nop(),
        nop(),
        nop(),
        park(6),
    ];
    let (v, r) = check(&prog, |s| s.core.pe[0].astat = sharc::regs::astat::AZ);
    assert!(v.contains(&LoopRule::OuterArithEnd), "{v:?}");
    assert!(halted(&r));
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-009
#[test]
fn idle_in_a_short_counter_loop() {
    let prog = [do_lce(2, 2), nop(), idle(), park(3)];
    let (v, r) = check(&prog, |_| {});
    assert_eq!(v, [LoopRule::IdlePlacement]);
    assert!(halted(&r));
    // IDLE at e-4 of a longer loop, and fine elsewhere in it
    let at = |k: usize| {
        let mut p = vec![do_lce(2, 6)];
        p.extend((1..=6).map(|j| if j == k { idle() } else { nop() }));
        p.push(park(7));
        p
    };
    assert_eq!(check(&at(2), |_| {}).0, [LoopRule::IdlePlacement]);
    assert!(check(&at(1), |_| {}).0.is_empty());
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-009
#[test]
fn curlcntr_load_at_e_minus_4() {
    // body 1..=6; e-4 is 2
    let mut prog = vec![do_lce(3, 6), nop()];
    prog.push(abs_move(DM_READ, Ureg::CURLCNTR, DATA));
    prog.extend([nop(), nop(), nop(), nop(), park(7)]);
    let (v, r) = check(&prog, |s| s.side.mem.write(DATA, Width::W32, 2).unwrap());
    assert_eq!(v, [LoopRule::CurlcntrLoad]);
    assert!(halted(&r));
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-009
#[test]
fn not_lce_after_curlcntr_write() {
    let prog = [
        do_lce(3, 6),
        li(Ureg::r(0), 2),
        mov(Ureg::CURLCNTR, Ureg::r(0)),
        comp_if(Cond(15), alu(AluOp::Add, [1, 1, 1])),
        nop(),
        nop(),
        nop(),
        park(7),
    ];
    let (v, r) = check(&prog, |_| {});
    assert_eq!(v, [LoopRule::NotLceAfterCurlcntr]);
    assert!(halted(&r));
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-009
#[test]
fn leaving_a_loop_without_la_is_a_warning() {
    // jump out of a loop without (LA): reported, but defined (the loop stays on the stacks)
    let prog = [
        do_lce(3, 6),
        jump(T, JUMP, CODE + 8),
        nop(),
        nop(),
        nop(),
        nop(),
        nop(),
        nop(),
        park(8),
    ];
    let (v, r) = check(&prog, |_| {});
    assert_eq!(v, [LoopRule::LoopAbort]);
    assert!(!halted(&r), "{r:?}");
    // with (LA) it is the PGR's way out
    let mut ok = prog;
    ok[1] = jump_la(T, CODE + 8);
    assert!(check(&ok, |_| {}).0.is_empty());
    // (LA) outside any loop
    let prog = [jump_la(T, CODE + 1), park(1)];
    assert_eq!(check(&prog, |_| {}).0, [LoopRule::LoopAbort]);
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-009
#[test]
fn rts_inside_a_loop_body_is_a_warning() {
    // CALL 3 from outside, then a loop whose body returns
    let prog = [
        jump(T, CALL, CODE + 2),
        park(1),
        do_lce(3, 7),
        nop(),
        rts(T, false),
        nop(),
        nop(),
        nop(),
        park(8),
    ];
    let (v, _) = check(&prog, |_| {});
    assert!(v.contains(&LoopRule::LoopAbort), "{v:?}");
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-009
#[test]
fn clean_nested_loops() {
    let prog = [
        do_lce(2, 6),
        do_lce(3, 3),
        nop(),
        comp(alu(AluOp::Add, [0, 0, 1])),
        nop(),
        nop(),
        nop(),
        park(7),
    ];
    let (v, r) = check(&prog, |_| {});
    assert!(v.is_empty(), "{v:?}");
    assert!(!halted(&r));
    let _ = Op::None;
}

/// `RTS (LR)` / `RTS (DB)` returns.
fn ret(db: bool, lr: bool) -> u64 {
    insn(
        sharc_isa::FormId::T11aRts,
        (T, Op::None),
        (
            [None, None],
            sharc_isa::Kind::Return {
                rti: false,
                db,
                lr,
                els: false,
            },
        ),
    )
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-009
#[test]
fn call_in_last_three_must_return_with_lr() {
    // the shape of a sampler kernel's end-of-loop test: COMP(F8, F11); IF GE CALL sub; NOP;
    // end: NOP, the subroutine returning with RTS (DB). The hardware decrements the loop
    // counter twice (PGR 4-74); the model ends loops atomically, so it must say so.
    let prog = |lr: bool| {
        vec![
            do_lce(40, 6),
            nop(),
            nop(),
            comp(alu(AluOp::FComp, [0, 8, 11])),
            jump(Cond(25), CALL, CODE + 8), // IF GE CALL sub
            nop(),
            nop(),
            park(7),
            // sub:
            if lr {
                ret(false, true)
            } else {
                ret(true, false)
            },
            nop(),
            nop(),
        ]
    };
    let (v, r) = check(&prog(false), |_| {});
    assert_eq!(v, [LoopRule::CallWithoutLr]);
    assert!(halted(&r), "{r:?}");
    // with RTS (LR) it is the PGR's pattern
    let (v, r) = check(&prog(true), |_| {});
    assert!(v.is_empty(), "{v:?}");
    assert!(!halted(&r));
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-009
#[test]
fn visa_loop_ends_in_48_bit_instructions() {
    // internal VISA at 0x124000: DO; NOP; NOP; R13 = NOT R14 (16 bits); NOP; NOP(end); park
    let at = 0x12_4000u32;
    let run = |short_at_end: bool| {
        let mut s = machine(&[]);
        let mut a = at;
        let mut put = |w: u64, n: u32| {
            for k in 0..n {
                let parcel = (w >> (32 - 16 * k)) & 0xFFFF;
                s.side.mem.write(a + k, Width::W16, parcel).unwrap();
            }
            a += n;
        };
        let short = 0xC4DE_0000_0000u64;
        let body: Vec<(u64, u32)> = if short_at_end {
            vec![(nop(), 3), (nop(), 3), (short, 1), (nop(), 3), (nop(), 3)]
        } else {
            vec![(short, 1), (nop(), 3), (nop(), 3), (nop(), 3), (nop(), 3)]
        };
        let len: u32 = body.iter().map(|b| b.1).sum();
        put(do_lce(3, len as i32), 3);
        for (w, n) in body {
            put(w, n);
        }
        let end = at + 3 + len;
        put(jump(T, JUMP, end), 3);
        s.core.pc = at;
        let _ = s.run(&mut NullBus, 2000, None);
        s.violations.iter().map(|v| v.rule).collect::<Vec<_>>()
    };
    assert_eq!(run(true), [LoopRule::VisaEnd]);
    assert!(run(false).is_empty());
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-009
#[test]
fn la_to_the_end_of_an_arithmetic_outer_loop() {
    let prog = [
        do_until(Cond(0), 8),
        do_lce(3, 5),
        jump_la(T, CODE + 8),
        nop(),
        nop(),
        nop(),
        nop(),
        nop(),
        nop(),
        park(9),
    ];
    let (v, r) = check(&prog, |_| {});
    assert_eq!(v, [LoopRule::LaToOuterEnd]);
    assert!(halted(&r));
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-009
#[test]
fn stack_manipulation_inside_a_loop_is_a_warning() {
    use sharc_isa::insn::StackOps;
    let ops = |push: bool| StackOps {
        push_loop: false,
        pop_loop: false,
        push_sts: false,
        pop_sts: false,
        push_pc: push,
        pop_pc: !push,
        flush_cache: false,
    };
    let prog = [
        do_lce(2, 6),
        stack(ops(true)),
        stack(ops(false)),
        nop(),
        nop(),
        nop(),
        nop(),
        park(7),
    ];
    let (v, r) = check(&prog, |_| {});
    assert_eq!(v, [LoopRule::LoopResource]);
    assert!(!halted(&r));
}

/// A loop at CODE+20..=CODE+26 interrupted by the core timer; the ISR (CODE+8) calls a
/// subroutine (CODE+12) that counts in R9. The ISR and subroutine lie between the ISR's
/// return address and the loop end, as in compiled code where library routines sit below the
/// interrupted function. `body` and `isr` replace the loop body's first two instructions and
/// the ISR's first one.
fn isr_in_loop(body: [u64; 2], isr: u64) -> (Vec<LoopRule>, Stop, u32) {
    use sharc::regs::{ivt, mode1 as M1, mode2 as M2};
    use sharc_isa::insn::BitOp;
    let vec = 0x8_C000 + 4 * ivt::TMZLI as u32;
    let mut prog = vec![
        li(Ureg::r(8), 1),
        li(Ureg::r(10), 3),
        li(Ureg::TPERIOD, 40),
        li(Ureg::TCOUNT, 40),
        li(Ureg::IMASK, 3 | 1 << 22), // TMZLI
        bit(BitOp::Set, Ureg::MODE1, M1::IRPTEN),
        bit(BitOp::Set, Ureg::MODE2, M2::TIMEN),
        jump(T, JUMP, CODE + 20),
        isr,        // 8: ISR
        rti(false), // 9
        nop(),
        nop(),
        comp(alu(AluOp::Add, [9, 9, 8])), // 12: subroutine
        rts(T, false),                    // 13
    ];
    while prog.len() < 20 {
        prog.push(nop());
    }
    prog.push(do_lce(1000, 6)); // 20: loop body 21..=26
    prog.extend(body);
    prog.extend([nop(), nop(), nop(), nop()]);
    prog.push(park(27));
    let prep = |s: &mut Sharc| {
        s.load_pm48(vec, &[jump(T, JUMP, CODE + 8), nop(), nop(), nop()])
            .unwrap();
    };
    let (v, r) = check(&prog, prep);
    let mut s = machine(&prog);
    prep(&mut s);
    let _ = s.run(&mut NullBus, 3000, None);
    (v, r, fx(&s, 9))
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-009
#[test]
fn isr_with_calls_inside_a_loop_is_clean() {
    // the ISR's CALL/RTS run with the interrupted loop on the stacks; the PC stack top is the
    // subroutine's return address, not the loop's top (PCSTK bits 24/25, PGR table A-3)
    let call = jump(T, CALL, CODE + 12);
    let (v, r, n) = isr_in_loop([nop(), nop()], call);
    assert!(n >= 5, "ISR ran {n} times");
    assert!(v.is_empty(), "{v:?}");
    assert!(!halted(&r), "{r:?}");
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-009
#[test]
fn illegal_exits_with_an_isr_inside_a_loop_still_warn() {
    let call = jump(T, CALL, CODE + 12);
    // the loop body jumps out without (LA) after three ISRs (R9 - R10 = 0)
    let out = [
        comp(alu(AluOp::Sub, [0, 9, 10])),
        jump(Cond::EQ, JUMP, CODE + 27),
    ];
    let (v, _, n) = isr_in_loop(out, call);
    assert!(n >= 3, "ISR ran {n} times");
    assert_eq!(v, [LoopRule::LoopAbort]);
    // JUMP (LA) in an ISR entered from a loop: no loop in the ISR's own frame (type 8: "do not
    // use (LA) if there is no loop"); it would pop the interrupted loop and the return address
    let (v, _, _) = isr_in_loop([nop(), nop()], jump_la(T, CODE + 9));
    assert!(v.contains(&LoopRule::LoopAbort), "{v:?}");
}
