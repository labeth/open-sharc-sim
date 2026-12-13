// ENGMODEL-OWNER-UNIT: FU-SHARC
//! The ADSP-2146x core state saves to the same bytes as before the SHARC+ target switch
//! existed: a fixed program's snapshot hashes to the value recorded on the simulator without
//! SHARC+ support (main 54ac287).
#![cfg(feature = "snapshot")]

mod common;

use common::*;
use sharc::mem::Width;
use sharc::{NullBus, Ureg};
use sharc_isa::compute::AluOp;
use sharc_isa::{Cond, Op};

fn fnv(b: &[u8]) -> u64 {
    b.iter().fold(0xcbf2_9ce4_8422_2325u64, |h, &x| {
        (h ^ x as u64).wrapping_mul(0x100_0000_01b3)
    })
}

// TRLC-LINKS: REQ-SIM-020
#[test]
fn snapshot_bytes_of_a_2146x_run_are_unchanged() {
    let prog = [
        li(Ureg::r(1), 0x4040_0000),
        li(Ureg::r(2), 0x3F80_0000),
        li(Ureg::i(0), DATA),
        li(Ureg::m(0), 1),
        do_lce(5, 3),
        comp(alu(AluOp::FAdd, [1, 1, 2])),
        mem3((Cond::TRUE, Op::None), DM_WRITE, (Ureg::r(1), post(0, 0))),
        comp(alu(AluOp::Add, [3, 3, 2])),
        nop(),
    ];
    let mut s = machine(&prog);
    s.side.mem.write(DATA + 7, Width::W32, 0x1234_5678).unwrap();
    let _ = s.run(&mut NullBus, 400, None);
    let b = postcard::to_stdvec(&s.snapshot()).expect("serialize");
    eprintln!("GOLDEN {:#018x} {} bytes", fnv(&b), b.len());
    assert_eq!(fnv(&b), GOLDEN);
}

/// FNV-1a of the snapshot bytes on main 54ac287.
const GOLDEN: u64 = 0xc2a8_ca52_090a_4f53;
