// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Which interrupts push the status stack: the IRQ pins and the core timer on the ADSP-2146x (PGR
//! 4-14, 4-15), all but EMUI and RSTI on a SHARC+ (PRM 4-9, 4-73). RTI pops what the entry has pushed.

mod common;

use common::*;
use sharc::regs::{astat, ivt, mode1};
use sharc::{NullBus, Sharc};
use sharc_isa::compute::AluOp;
use sharc_isa::target::Cpu;

const MODE1: u32 = mode1::PEYEN | mode1::IRPTEN | mode1::NESTM;

// TRLC-LINKS: REQ-SIM-002
/// A core in SIMD, zero flags set in both elements, that has the interrupts of `list` latched and
/// enabled. The handler of each computes, which clears the flags, and returns.
fn core(plus: bool, list: &[u8]) -> Sharc {
    let mut s = Sharc::new(400_000_000);
    if plus {
        s.set_cpu(Cpu::Adsp2156x);
    }
    s.core.sysctl |= sharc::regs::sysctl::IIVT;
    s.load_pm48(CODE + 0x400, &[nop(); 40]).unwrap();
    s.core.pc = CODE + 0x400;
    s.core.mode1 = MODE1;
    for pe in &mut s.core.pe {
        pe.r[8] = 1 << 8;
        pe.astat = astat::AZ;
    }
    // every mask bit; those of LIRPTL are its bits 10 to 19
    (s.core.imask, s.core.lirptl) = (u32::MAX, 0x3FF << 10);
    let handler = [comp(alu(AluOp::Add, [9, 9, 8])), rti(false), nop(), nop()];
    for &i in list {
        s.load_pm48(s.core.vector(i), &handler).unwrap();
        s.core.raise(i);
    }
    s
}

// TRLC-LINKS: REQ-SIM-002
/// Runs `s` until its handlers have run `n` times and no interrupt is in service; the depth of the
/// status stack in the deepest one.
fn serve(s: &mut Sharc, n: u32) -> usize {
    let mut deepest = 0;
    for _ in 0..100 {
        s.step(&mut NullBus).unwrap();
        deepest = deepest.max(s.core.ssp);
        if fx(s, 9) == n && s.core.isr.is_empty() {
            return deepest;
        }
    }
    panic!("{} of {n} handlers ran", fx(s, 9));
}

// TRLC-LINKS: REQ-SIM-002
/// The program's MODE1 and flags are as they were.
fn kept(s: &Sharc) -> bool {
    s.core.mode1 == MODE1 && s.core.pe.iter().all(|pe| pe.astat == astat::AZ)
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn every_interrupt_of_a_sharc_plus_pushes_the_status() {
    let served = |i: &u8| ![ivt::NONE, ivt::EMUI, ivt::RSTI].contains(i);
    for i in ivt::PLUS_TABLE.into_iter().filter(served) {
        let mut s = core(true, &[i]);
        assert_eq!(serve(&mut s, 1), 1, "interrupt {i}");
        assert!(kept(&s), "interrupt {i}");
    }
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn five_interrupts_of_the_2146x_push_the_status() {
    let pushing = [ivt::TMZHI, ivt::IRQ2I, ivt::IRQ1I, ivt::IRQ0I, ivt::TMZLI];
    for i in pushing.into_iter().chain([ivt::CB7I, ivt::SFT0I]) {
        let mut s = core(false, &[i]);
        let pushes = pushing.contains(&i);
        assert_eq!(serve(&mut s, 1), usize::from(pushes), "interrupt {i}");
        assert_eq!(kept(&s), pushes, "interrupt {i}");
    }
}

/// An interrupt inside another one: SIMD is on again after both.
// TRLC-LINKS: REQ-SIM-002
#[test]
fn a_nested_interrupt_of_a_sharc_plus_gives_the_status_back() {
    let mut s = core(true, &[ivt::TMZLI]);
    while s.core.isr.is_empty() {
        s.step(&mut NullBus).unwrap();
    }
    let handler = [comp(alu(AluOp::Add, [9, 9, 8])), rti(false), nop(), nop()];
    s.load_pm48(s.core.vector(ivt::ILOPI), &handler).unwrap();
    s.core.raise(ivt::ILOPI);
    assert_eq!(serve(&mut s, 2), 2);
    assert!(kept(&s));
}
