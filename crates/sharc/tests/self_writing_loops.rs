// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Random loops that rewrite their own code, in internal and external memory: the block and the
//! JIT tier end in the same state, at the same cycle, as the reference interpreter.
mod common;
use common::*;
use sharc::ddr2::{Ddr2X16, SdramX16};
use sharc::mem::Width;
use sharc::{Chip, ExtMem, NullBus, Sharc, Ureg};
use sharc_isa::compute::AluOp;
use sharc_isa::Op;

/// Where the code goes, and the same place as 32-bit words: internal code at the edge of a page
/// of the code tracker, or external memory of the chip.
#[derive(Clone, Copy, Debug)]
enum Place {
    Internal(u32),
    Ddr2,
    Sdram,
}

impl Place {
    fn base(self) -> u32 {
        match self {
            Place::Internal(a) => a,
            Place::Ddr2 | Place::Sdram => 0x20_0000,
        }
    }

    /// The 32-bit word that holds the low half of the (even-numbered) instruction at `pc`.
    fn word_of(self, pc: u32) -> u32 {
        match self {
            Place::Internal(_) => (pc & !0x1_FFFF) + (pc & 0x1_FFFF) / 2 * 3,
            Place::Ddr2 | Place::Sdram => pc / 2 * 3,
        }
    }

    fn load(self, prog: &[u64]) -> Sharc {
        let mut s = machine(&[]);
        s.core.pc = self.base();
        let mut m: Box<dyn ExtMem> = match self {
            Place::Internal(a) => {
                s.load_pm48(a, prog).unwrap();
                return s;
            }
            Place::Ddr2 => Box::new(Ddr2X16::default()),
            Place::Sdram => {
                s.set_chip(Chip::Adsp21489);
                Box::new(SdramX16::for_chip(Chip::Adsp21489))
            }
        };
        for (k, w) in (0u32..).zip(prog) {
            for i in 0..3 {
                m.write(
                    3 * (self.base() + k) + i,
                    Width::W16,
                    (w >> (16 * i)) & 0xFFFF,
                );
            }
        }
        s.side.ext = Some(m);
        s
    }
}

fn below(seed: &mut u64, n: u32) -> u32 {
    *seed ^= *seed << 13;
    *seed ^= *seed >> 7;
    *seed ^= *seed << 17;
    u32::try_from(*seed >> 33).unwrap() % n
}

/// `Rn = imm`: two of them differ in the low 32 bits only, so one 32-bit store makes another.
fn load_imm(seed: &mut u64) -> u64 {
    li(Ureg::r(5), 1 << below(seed, 8))
}

/// Two nested loops of random length, the inner one over the whole body or its first part, of
/// stores, register loads, additions and instructions only the general path runs; each store rewrites a random even-numbered register load of the body.
fn program(place: Place, seed: &mut u64) -> Vec<u64> {
    let (len, inner) = (4 + 2 * below(seed, 4), 1 + below(seed, 9));
    // two and more instructions, or all
    let inner_len = [len, 2 + below(seed, len - 2)][below(seed, 2) as usize];
    let first = place.base() + 6;
    let mut p = vec![
        li(Ureg::r(0), 0x100),
        li(Ureg::r(1), 0x200),
        li(Ureg::m(4), 0),
        nop(),
        do_lce(6, i32::try_from(len + 1).unwrap()),
        do_lce(
            u16::try_from(inner).unwrap(),
            i32::try_from(inner_len).unwrap() - 1,
        ),
    ];
    for k in 0..len {
        let target = first + 2 * below(seed, len / 2);
        let store = abs_move(
            DM_WRITE,
            Ureg::r(u8::try_from(below(seed, 2)).unwrap()),
            place.word_of(target),
        );
        p.push(match (k % 2, below(seed, 4)) {
            (0, _) => load_imm(seed),
            (_, 0 | 1) => store,
            (_, 2) => li(Ureg::USTAT1, k),
            _ => comp(alu(AluOp::Add, [6, 6, 5])),
        });
    }
    p.extend([
        comp(alu(AluOp::Add, [7, 7, 6])),
        mem3((T, Op::None), DM_READ, (Ureg::r(2), post(4, 4))),
        idle(),
    ]);
    p
}

fn end_state(mut s: Sharc, (slow, jit): (bool, bool)) -> (String, u64) {
    s.slow_only = slow;
    s.jit = jit;
    s.jit_promote_work = 0;
    s.core.dag.i[4] = DATA;
    let stop = s.run(&mut NullBus, 20_000, None);
    (format!("{:?} {:?}", stop.reason, s.core), s.side.cycles)
}

/// The random program number `n` at `place` ends alike in every tier.
fn check_program(place: Place, n: u64) {
    let mut seed = n.wrapping_mul(0x9E37_79B9_7F4A_7C15);
    let p = program(place, &mut seed);
    let want = end_state(place.load(&p), (true, false));
    for tier in [(false, false), (false, true)] {
        let got = end_state(place.load(&p), tier);
        assert_eq!(got, want, "{place:?} program {n} {tier:?}");
    }
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-018
#[test]
fn every_tier_ends_as_the_reference_interpreter() {
    let edge = 0xA_C100 - 12; // the page of 256 shorts from 0xA_C100 on starts inside the body
    for place in [
        Place::Internal(CODE),
        Place::Internal(edge),
        Place::Ddr2,
        Place::Sdram,
    ] {
        (1..=150).for_each(|n| check_program(place, n));
    }
}
