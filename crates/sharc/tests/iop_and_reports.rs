// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Peripheral register accesses happen once per executed access (also across a buffer-hang
//! stall and not at all when the condition is false), and unmodelled behaviour is reported with
//! the program counter and address.
mod common;
use common::*;
use sharc::mem::{CoreSide, SharcBus};
use sharc::{NullBus, Stop, Ureg};
use sharc_isa::compute::AluOp::*;
use sharc_isa::{Cond, Op};

#[derive(Default)]
struct Counting {
    reads: Vec<u32>,
    writes: Vec<(u32, u32)>,
    stall_left: u32,
}
impl SharcBus for Counting {
    fn iop_read(&mut self, addr: u32, _side: &mut CoreSide) -> u32 {
        self.reads.push(addr);
        0x1234_0000 | addr
    }
    fn iop_write(&mut self, addr: u32, v: u32, _side: &mut CoreSide) {
        self.writes.push((addr, v));
    }
    fn iop_stall(&mut self, addr: u32, _write: bool) -> bool {
        if addr == 0x1003 && self.stall_left > 0 {
            self.stall_left -= 1;
            true
        } else {
            false
        }
    }
}

// TRLC-LINKS: REQ-SIM-007
#[test]
fn iop_register_accessed_once_per_executed_access() {
    let prog = [
        abs_move(DM_READ, Ureg::r(0), 0x1000),  // R0 = DM(0x1000)
        abs_move(DM_WRITE, Ureg::r(0), 0x1001), // DM(0x1001) = R0
        li(Ureg::i(0), 0x1002),
        li(Ureg::m(0), 0),
        li(Ureg::r(2), 1),
        comp(alu(Pass, [2, 2, 2])), // AZ = 0
        mem3((Cond::EQ, Op::None), DM_READ, (Ureg::r(1), post(0, 0))), // not executed
        abs_move(DM_READ, Ureg::r(3), 0x1003), // stalls three times (HWR 11-41)
        nop(),
    ];
    let mut s = machine(&prog);
    let mut bus = Counting {
        stall_left: 3,
        ..Default::default()
    };
    let mut stalls = 0;
    while s.core.pc != CODE + 8 {
        match s.step(&mut bus) {
            Ok(_) => {}
            Err(Stop::Budget) => stalls += 1,
            Err(e) => panic!("{e:?}"),
        }
        assert!(stalls < 10);
    }
    assert_eq!(stalls, 3);
    assert_eq!(bus.reads, vec![0x1000, 0x1003]);
    assert_eq!(bus.writes, vec![(0x1001, 0x1234_1000)]);
    assert_eq!(fx(&s, 3), 0x1234_1003);
}

// TRLC-LINKS: REQ-SIM-009
#[test]
fn unmodelled_behaviour_is_reported_with_pc_and_address() {
    // an undefined opcode (000 00011 is unassigned, PGR 10-5..10-29) is reported with its PC
    let mut s = machine(&[0x0300_0000_0000, nop()]);
    let mut bus = NullBus;
    s.step(&mut bus).unwrap();
    assert!(
        s.side
            .unimpl
            .iter()
            .any(|m| m.contains("undefined opcode") && m.contains("0x90000")),
        "{:?}",
        s.side.unimpl
    );
    // an access to unbacked block 0 ROM (DS table 3) stops with the address and the PC
    let mut s = machine(&[abs_move(DM_READ, Ureg::r(0), 0x8_0010)]);
    match s.step(&mut bus) {
        Err(Stop::Halt(m)) => assert!(m.contains("0x80010") && m.contains("pc 0x90000"), "{m}"),
        o => panic!("{o:?}"),
    }
}
