// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Sequencer tests from PGR ch. 4 examples: delayed branches, loops, interrupts, stacks.
mod common;
use common::*;
use sharc::regs::{astat as A, ivt, mode1 as M1, mode2 as M2};
use sharc::{NullBus, Ureg};
use sharc_isa::compute::AluOp::*;
use sharc_isa::insn::{BitOp, StackOps};
use sharc_isa::Cond;

// TRLC-LINKS: REQ-SIM-002
#[test]
fn arithmetic_loop_pgr_4_53() {
    // PGR 4-53: R7=14; R6=10; R5=6; DO label UNTIL EQ; ... after termination R5=0, R6=4, R7=8
    let prog = [
        li(Ureg::r(7), 14),
        li(Ureg::r(6), 10),
        li(Ureg::r(5), 6),
        li(Ureg::r(1), 1),
        do_until(Cond::EQ, 6),
        comp(alu(Sub, [6, 6, 1])),
        comp(alu(Sub, [7, 7, 1])),
        comp(alu(Sub, [5, 5, 1])),
        nop(),
        nop(),
        nop(), // label
        nop(),
    ];
    let mut s = machine(&prog);
    run_to(&mut s, CODE + 11, 1000);
    assert_eq!((fx(&s, 5), fx(&s, 6), fx(&s, 7)), (0, 4, 8));
    assert_eq!(s.core.lsp, 0);
    assert_eq!(s.core.pcstkp, 0);
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn arithmetic_loop_condition_in_last_three_gives_one_more_pass() {
    // loader manual 5-32: a condition achieved within the last three instructions of a loop
    // branches back to the top one final time
    let prog = [
        li(Ureg::r(1), 1),
        li(Ureg::r(5), 3),
        li(Ureg::m(1), 1),
        do_until(Cond::EQ, 4),
        modify(1, 1, 1), // count passes in I1 (no ALU flags)
        nop(),
        nop(),
        comp(alu(Sub, [5, 5, 1])), // end: EQ when R5 reaches 0
        nop(),
    ];
    let mut s = machine(&prog);
    run_to(&mut s, CODE + 8, 1000);
    // R5 hits 0 on pass 3 at the loop end; one more pass follows
    assert_eq!(s.reg(Ureg::i(1)), 4);
    assert_eq!(fx(&s, 5), (-1i32).cast_unsigned());
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn counter_loop_and_nesting() {
    // LCNTR = 3, DO outer; LCNTR = 4, DO inner; R0 = R0 + R1
    let prog = [
        li(Ureg::r(1), 1),
        li(Ureg::r(0), 0),
        do_lce(3, 3),
        do_lce(4, 1),
        comp(alu(Add, [0, 0, 1])),
        comp(alu(Add, [2, 2, 1])), // outer end
        nop(),
    ];
    let mut s = machine(&prog);
    run_to(&mut s, CODE + 6, 1000);
    assert_eq!((fx(&s, 0), fx(&s, 2)), (12, 3));
    assert_eq!(s.reg(Ureg::LCNTR), 4); // 5-stage: LCNTR keeps its value (PGR 4-52)
    assert_eq!(
        (s.reg(Ureg::CURLCNTR), s.reg(Ureg::LADDR)),
        (0xFFFF_FFFF, 0xFFFF_FFFF)
    );
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn delayed_branch_and_call_return_address() {
    // CALL sub (DB): the two slots execute, return to the third address (PGR 4-20)
    let sub = CODE + 10;
    let prog = [
        jump(Cond::TRUE, CALL_DB, sub),
        li(Ureg::r(1), 1),
        li(Ureg::r(2), 2),
        li(Ureg::r(3), 3), // return address
        nop(),
        nop(),
        nop(),
        nop(),
        nop(),
        nop(),
        mov(Ureg::r(4), Ureg::PCSTK), // sub: read the return address
        rts(Cond::TRUE, false),
    ];
    let mut s = machine(&prog);
    let cycles = run_to(&mut s, CODE + 4, 100);
    assert_eq!((fx(&s, 1), fx(&s, 2), fx(&s, 3)), (1, 2, 3));
    assert_eq!(fx(&s, 4) & 0xFF_FFFF, CODE + 3);
    // CALL(DB) 1+1, two slots 2, sub 1, RTS 1+3, R3 1 = 10 cycles (PGR tables 4-5, 4-7)
    assert_eq!(cycles, 10);
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn mode1_effect_latency() {
    // PGR A-31: an ALU op right after the MODE1 write is not affected
    let prog = [
        li(Ureg::r(1), 0x7FFF_FFFF),
        li(Ureg::r(2), 1),
        bit(BitOp::Set, Ureg::MODE1, M1::ALUSAT),
        comp(alu(Add, [3, 1, 2])),
        comp(alu(Add, [4, 1, 2])),
        nop(),
    ];
    let mut s = machine(&prog);
    run_to(&mut s, CODE + 5, 100);
    assert_eq!(fx(&s, 3), 0x8000_0000);
    assert_eq!(fx(&s, 4), 0x7FFF_FFFF);
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn timer_interrupt_status_stack() {
    // core timer (PGR 5-2) with TMZLI; IRQ/timer entries push the status stack (PGR 4-14)
    let vec = 0x8_C000 + 4 * ivt::TMZLI as u32;
    let mut s = machine(&[]);
    let isr = [comp(alu(Add, [9, 9, 8])), rti(false), nop(), nop()];
    s.load_pm48(vec, &isr).unwrap();
    let prog = [
        li(Ureg::r(8), 1),
        li(Ureg::TPERIOD, 9),
        li(Ureg::TCOUNT, 9),
        li(Ureg::IMASK, 3 | 1 << 22), // TMZLI is IRPTL bit 22
        bit(BitOp::Set, Ureg::MODE1, M1::IRPTEN | M1::ALUSAT),
        bit(BitOp::Set, Ureg::MODE2, M2::TIMEN),
    ];
    let mut p = prog.to_vec();
    // a loop of NOPs
    for _ in 0..60 {
        p.push(nop());
    }
    s.load_pm48(CODE, &p).unwrap();
    let mut bus = NullBus;
    let mut entries = 0;
    for n in 0..200 {
        if n >= 80 && s.core.isr.is_empty() {
            break;
        }
        if s.core.pc == vec {
            entries += 1;
            // MMASK default clears PEYEN only; ALUSAT stays
            assert!(s.core.ssp == 1);
        }
        s.step(&mut bus).unwrap();
    }
    assert!(entries >= 4, "{entries}");
    assert_eq!(fx(&s, 9), entries);
    assert_eq!(s.core.ssp, 0);
    assert!(s.core.mode1 & M1::ALUSAT != 0);
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn idle_in_delay_slot_final_init_pattern() {
    // Loader manual 5-31: JUMP x (DB); IDLE; IMASK = 0. The interrupt that ends the IDLE is
    // serviced after the slots with x pushed, although IMASK was cleared in slot 2.
    let p1 = 0x8_C000 + 4 * ivt::p(1) as u32;
    let x = CODE + 20;
    let mut s = machine(&[]);
    s.load_pm48(p1, &[rti(false), nop(), nop(), nop()]).unwrap();
    let mut prog = vec![
        li(Ureg::IMASK, 3 | 1 << 12), // P1I
        bit(BitOp::Set, Ureg::MODE1, M1::IRPTEN),
        nop(),
        jump(Cond::TRUE, JUMP_DB, x),
        idle(),
        li(Ureg::IMASK, 0),
    ];
    while prog.len() < 20 {
        prog.push(nop());
    }
    prog.push(li(Ureg::r(0), 0x55)); // x
    prog.push(nop());
    s.load_pm48(CODE, &prog).unwrap();
    let mut bus = NullBus;
    for _ in 0..5 {
        s.step(&mut bus).unwrap();
    }
    assert!(s.core.idle);
    assert_eq!(s.step(&mut bus), Err(sharc::Stop::Idle));
    s.side.irq_latch(1);
    // wake, slot 2 executes, then the branch completes and the interrupt is serviced
    s.step(&mut bus).unwrap(); // IMASK = 0 (slot 2)
    assert_eq!(s.core.imask, 3);
    s.step(&mut bus).unwrap(); // interrupt entry
    assert_eq!(s.core.pc, p1);
    assert_eq!(s.core.pcstk_top() & 0xFF_FFFF, x);
    s.step(&mut bus).unwrap(); // RTI
    assert_eq!(s.core.pc, x);
    s.step(&mut bus).unwrap();
    assert_eq!(fx(&s, 0), 0x55);
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn simd_compute_and_moves() {
    // PGR 3-41 listing 3-6 and table 6-4: in SIMD both PEs compute; DM(I0,M0)=R0 stores R0 at
    // I0 and S0 at I0+1
    let prog = [
        li(Ureg::r(1), 5),
        li(Ureg::s(1), 7),
        li(Ureg::r(2), 1),
        li(Ureg::s(2), 2),
        bit(BitOp::Set, Ureg::MODE1, M1::PEYEN),
        li(Ureg::i(0), DATA),
        li(Ureg::m(0), 2),
        comp(alu(Add, [0, 1, 2])),
        mem3(
            (Cond::TRUE, sharc_isa::Op::None),
            DM_WRITE,
            (Ureg::r(0), post(0, 0)),
        ),
        nop(),
    ];
    let mut s = machine(&prog);
    run_to(&mut s, CODE + 9, 100);
    assert_eq!((fx(&s, 0), sfx(&s, 0)), (6, 9));
    assert_eq!(s.read_dm32(DATA), Some(6));
    assert_eq!(s.read_dm32(DATA + 1), Some(9));
    assert_eq!(s.reg(Ureg::i(0)), DATA + 2);
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn simd_conditional_branch_and() {
    // branches need the condition true in both PEs (PGR table 4-48)
    // (registers loaded before SIMD: in SIMD a load of S1 also loads R1, its complement)
    let prog = [
        li(Ureg::r(1), 0),
        li(Ureg::s(1), 1),
        bit(BitOp::Set, Ureg::MODE1, M1::PEYEN),
        comp(alu(Pass, [1, 1, 0])), // AZ in PEx only
        jump(Cond::EQ, JUMP, CODE + 8),
        li(Ureg::r(3), 1),                      // executed: branch not taken
        comp_if(Cond::EQ, alu(Inc, [4, 4, 0])), // PEx only
        nop(),
        nop(),
    ];
    let mut s = machine(&prog);
    run_to(&mut s, CODE + 8, 100);
    assert_eq!(fx(&s, 3), 1);
    assert_eq!((fx(&s, 4), sfx(&s, 4)), (1, 0));
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn status_stack_mmask_and_btf() {
    let prog = [
        li(Ureg::MMASK, M1::ALUSAT),
        bit(BitOp::Set, Ureg::MODE1, M1::ALUSAT | M1::CBUFEN),
        nop(),
        stack(StackOps {
            push_sts: true,
            ..Default::default()
        }),
        nop(),
        bit(BitOp::Tst, Ureg::MODE1, M1::ALUSAT),
        stack(StackOps {
            pop_sts: true,
            ..Default::default()
        }),
        nop(),
        nop(),
    ];
    let mut s = machine(&prog);
    run_to(&mut s, CODE + 6, 100);
    // PUSH STS cleared ALUSAT via MMASK; BIT TST saw it clear
    assert_eq!(s.core.pe[0].astat & A::BTF, 0);
    run_to(&mut s, CODE + 8, 100);
    assert!(s.core.mode1 & M1::ALUSAT != 0);
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn circular_buffer_dag_and_cb7() {
    // PGR fig. 6-6 with I7: B7 = DATA, L7 = 11, M7 = 4; wrap raises CB7S
    let prog = [
        li(Ureg::b(7), DATA),
        li(Ureg::l(7), 11),
        li(Ureg::m(7), 4),
        bit(BitOp::Set, Ureg::MODE1, M1::CBUFEN),
        nop(),
        mem3(
            (Cond::TRUE, sharc_isa::Op::None),
            DM_READ,
            (Ureg::r(0), post(7, 7)),
        ),
        mem3(
            (Cond::TRUE, sharc_isa::Op::None),
            DM_READ,
            (Ureg::r(0), post(7, 7)),
        ),
        mem3(
            (Cond::TRUE, sharc_isa::Op::None),
            DM_READ,
            (Ureg::r(0), post(7, 7)),
        ),
        nop(),
    ];
    let mut s = machine(&prog);
    run_to(&mut s, CODE + 8, 100);
    assert_eq!(s.reg(Ureg::i(7)), DATA + 1);
    assert!(s.core.pe[0].stky & sharc::regs::stky::CB7S != 0);
    assert!(s.core.latched(ivt::CB7I));
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn loop_abort_jump_la() {
    let prog = [
        li(Ureg::r(1), 1),
        do_lce(100, 3),
        comp(alu(Add, [0, 0, 1])),
        jump_la(Cond::TRUE, CODE + 5),
        nop(), // loop end
        nop(),
    ];
    let mut s = machine(&prog);
    run_to(&mut s, CODE + 5, 100);
    assert_eq!(fx(&s, 0), 1);
    assert_eq!((s.core.lsp, s.core.pcstkp), (0, 0));
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn final_init_patch_sees_imdw_of_before_the_instruction() {
    // Loader manual 5-30..5-32 (FINAL_INIT): with SYSCTL.IMDW0 = 1, the patch instruction
    // `R0 = R0 - R0, DM(I4,M5) = R9, PM(I12,M13) = R11` (0x39732D802000) writes R9 as a 40-bit
    // word to 0x8C004 while its PM move restores SYSCTL (IMDW0 = 0) from R11. All moves of one
    // instruction see SYSCTL as it was before it (one-cycle effect latency, PGR A-45).
    use sharc::regs::sysctl as SC;
    let prog = [
        li(Ureg::r(9), 0xB16B_0000),
        li(Ureg::i(4), 0x8_C004),
        li(Ureg::m(5), 0),
        li(Ureg::i(12), 0x3_0024),
        li(Ureg::m(13), 0),
        li(Ureg::r(11), SC::IIVT),
        li(Ureg::r(1), SC::IIVT | SC::IMDW0),
        abs_move(DM_WRITE, Ureg::r(1), 0x3_0024), // DM(SYSCTL) = R1 (IMDW0 = 1)
        nop(),
        0x3973_2D80_2000,
        nop(),
    ];
    let mut s = machine(&prog);
    run_to(&mut s, CODE + 10, 100);
    assert_eq!(s.core.sysctl, SC::IIVT);
    assert_eq!(
        s.side.mem.read(0x8_C004, sharc::mem::Width::W48).unwrap(),
        0xB16B_0000_0000
    );
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn type5_transfer_reads_before_compute_writes() {
    // `R9 = PASS R12, R11 = R9`: R11 gets the old R9 (PGR 2-6, loader manual 5-31)
    let mv = insn(
        sharc_isa::FormId::T5a,
        (Cond::TRUE, sharc_isa::Op::Compute(alu(Pass, [9, 12, 0]))),
        (
            [None, None],
            sharc_isa::Kind::UregMove {
                dst: Ureg::r(11),
                src: Ureg::r(9),
            },
        ),
    );
    let prog = [li(Ureg::r(9), 0xB16B_0000), li(Ureg::r(12), 4), mv, nop()];
    let mut s = machine(&prog);
    run_to(&mut s, CODE + 3, 10);
    assert_eq!((fx(&s, 9), fx(&s, 11)), (4, 0xB16B_0000));
}

/// A SIMD main loop (`R10 = R10 + R8`, PEy too) under a timer interrupt (TMZLI pushes the
/// status stack, and the default MMASK clears PEYEN in the ISR). Runs until `n` entries.
fn simd_under_timer(isr: &[u64], n: u32) -> sharc::Sharc {
    let vec = 0x8_C000 + 4 * ivt::TMZLI as u32;
    let mut s = machine(&[]);
    s.load_pm48(vec, isr).unwrap();
    let mut p = vec![
        li(Ureg::r(8), 1),
        li(Ureg::TPERIOD, 9),
        li(Ureg::TCOUNT, 9),
        li(Ureg::IMASK, 3 | 1 << 22),
        bit(BitOp::Set, Ureg::MODE1, M1::IRPTEN | M1::PEYEN),
        bit(BitOp::Set, Ureg::MODE2, M2::TIMEN),
    ];
    p.extend((0..200).map(|_| comp(alu(Add, [10, 10, 8]))));
    s.load_pm48(CODE, &p).unwrap();
    s.core.pe[1].r[8] = 1 << 8;
    let mut bus = NullBus;
    let mut entries = 0;
    for _ in 0..400 {
        entries += u32::from(s.core.pc == vec);
        if entries > n {
            break;
        }
        s.step(&mut bus).unwrap();
    }
    assert!(entries > n, "{entries}");
    s
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn isr_sees_mmask_mode1_at_once() {
    // PGR A-31: effect latency is counted in cycles; the interrupt entry's branch cycles
    // pass before the first ISR instruction, which already runs SISD (MMASK cleared PEYEN)
    let s = simd_under_timer(&[comp(alu(Add, [9, 9, 8])), rti(false), nop(), nop()], 3);
    assert!(fx(&s, 9) >= 3);
    assert_eq!(sfx(&s, 9), 0, "an ISR instruction ran in SIMD");
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn restored_mode1_after_non_delayed_rti() {
    // a non-delayed RTI loses three cycles: the first instruction at the return address
    // runs with the restored MODE1 (SIMD), so PEx and PEy count the same
    let s = simd_under_timer(&[comp(alu(Add, [9, 9, 8])), rti(false), nop(), nop()], 3);
    assert!(fx(&s, 10) > 10);
    assert_eq!(fx(&s, 10), sfx(&s, 10));
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn restored_mode1_after_jump_ci() {
    // JUMP (CI) pops the status stack (MODE1 back to SIMD) and branches without delay: the
    // target runs in SIMD
    let vec = 0x8_C000 + 4 * ivt::TMZLI as u32;
    let ci = sharc_isa::Kind::Branch {
        call: false,
        la: false,
        db: false,
        ci: true,
        els: false,
        target: sharc_isa::Target::Abs(vec + 2),
    };
    let jump_ci = insn(
        sharc_isa::FormId::T8a,
        (Cond::TRUE, sharc_isa::Op::None),
        ([None, None], ci),
    );
    let s = simd_under_timer(
        &[
            comp(alu(Add, [9, 9, 8])),
            jump_ci,
            comp(alu(Add, [11, 11, 8])),
            rts(Cond::TRUE, false),
        ],
        3,
    );
    assert!(fx(&s, 11) >= 3);
    assert_eq!(fx(&s, 11), sfx(&s, 11), "the (CI) target ran SISD");
    assert_eq!(sfx(&s, 9), 0);
}
