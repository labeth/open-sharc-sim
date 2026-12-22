// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Memory, DAG and VISA tests from PGR ch. 2, 6, 7 and 9 examples.
mod common;
use common::*;
use sharc::regs::{ivt, mode1 as M1, mode2 as M2, sysctl};
use sharc::{NullBus, Ureg, Width};
use sharc_isa::compute::{AluOp::*, ShortCompute};
use sharc_isa::insn::BitOp;
use sharc_isa::{Cond, FormId, Kind, Op, Target};

// TRLC-LINKS: REQ-SIM-002
#[test]
fn long_word_neighbour_pairs() {
    // PGR listing 6-1: DM(0x98000) = R0 (LW) stores R0 low, R1 high; R15 = DM(0x98003)(LW) loads
    // the aligned pair: 0x98002 -> R15, 0x98003 -> R14
    let prog = [
        li(Ureg::r(0), 0x1111_1111),
        li(Ureg::r(1), 0x2222_2222),
        abs_move(
            Xfer {
                lw: true,
                ..DM_WRITE
            },
            Ureg::r(0),
            0x9_8000,
        ),
        li(Ureg::r(2), 0x3333_3333),
        li(Ureg::r(3), 0x4444_4444),
        abs_move(
            Xfer {
                lw: true,
                ..DM_WRITE
            },
            Ureg::r(2),
            0x9_8002,
        ),
        abs_move(
            Xfer {
                lw: true,
                ..DM_READ
            },
            Ureg::r(15),
            0x9_8003,
        ),
        nop(),
    ];
    let mut s = machine(&prog);
    run_to(&mut s, CODE + 7, 50);
    assert_eq!(
        s.side.mem.read(0x4_C000, Width::W64).unwrap(),
        0x2222_2222_1111_1111
    );
    assert_eq!((fx(&s, 15), fx(&s, 14)), (0x3333_3333, 0x4444_4444));
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn ustat_lw_store_and_uncomplemented_replication() {
    // PGR 2-13: DM(LW) = USTAT1 stores USTAT1 and USTAT2; an uncomplemented register (LCNTR)
    // is replicated in both halves
    let prog = [
        li(Ureg::USTAT1, 0xAAAA_0001),
        li(Ureg::USTAT2, 0xBBBB_0002),
        abs_move(DM_WRITE, Ureg::USTAT1, 0x5_C000),
        li(Ureg::LCNTR, 0xABBA_ABBA),
        abs_move(DM_WRITE, Ureg::LCNTR, 0x5_C001),
        nop(),
    ];
    let mut s = machine(&prog);
    run_to(&mut s, CODE + 5, 50);
    assert_eq!(
        s.side.mem.read(0x5_C000, Width::W64).unwrap(),
        0xBBBB_0002_AAAA_0001
    );
    assert_eq!(
        s.side.mem.read(0x5_C001, Width::W64).unwrap(),
        0xABBA_ABBA_ABBA_ABBA
    );
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn px_48bit_and_dreg_transfers() {
    // PGR 2-10, 2-11: PX = DM(nw) is a 48-bit transfer; R = PX takes PX bits 63-24
    let prog = [
        abs_move(DM_READ, Ureg::PX, 0x9_0000 + 8), // reads the instruction at CODE+8
        mov(Ureg::r(4), Ureg::PX),
        li(Ureg::PX2, 0x5555_5555),
        li(Ureg::PX1, 0x9A00_0000),
        mov(Ureg::r(1), Ureg::PX),
        nop(),
        nop(),
        nop(),
        0x1234_5678_9ABC, // data word at CODE+8
    ];
    let mut s = machine(&prog);
    run_to(&mut s, CODE + 5, 50);
    assert_eq!(s.r40(0, 4), 0x12_3456_789A);
    assert_eq!(s.r40(0, 1), 0x55_5555_559A); // PGR 2-11 listing
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn broadcast_load_bdcst1() {
    // PGR 6-25: R0 = DM(I1, M1) with BDCST1 loads R0 and S0 (SISD too)
    let prog = [
        li(Ureg::i(1), DATA),
        li(Ureg::m(1), 1),
        bit(BitOp::Set, Ureg::MODE1, M1::BDCST1),
        nop(),
        mem3((Cond::TRUE, Op::None), DM_READ, (Ureg::r(0), post(1, 1))),
        nop(),
    ];
    let mut s = machine(&prog);
    s.write_dm32(DATA, &[0xCAFE]).unwrap();
    run_to(&mut s, CODE + 5, 50);
    assert_eq!((fx(&s, 0), sfx(&s, 0)), (0xCAFE, 0xCAFE));
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn short_word_sign_extension() {
    // PGR 3-37: SSE sign-extends short-word loads
    let prog = [
        abs_move(DM_READ, Ureg::r(0), 0x18_0000),
        bit(BitOp::Set, Ureg::MODE1, M1::SSE),
        nop(),
        abs_move(DM_READ, Ureg::r(1), 0x18_0000),
        nop(),
    ];
    let mut s = machine(&prog);
    s.side.mem.write(0x18_0000, Width::W16, 0x8001).unwrap();
    run_to(&mut s, CODE + 4, 50);
    assert_eq!((fx(&s, 0), fx(&s, 1)), (0x8001, 0xFFFF_8001));
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn imdw_40bit_access() {
    // PGR listing 6-5: with IMDW1 set, NW accesses to block 1 by data registers are 40-bit
    let prog = [
        li(Ureg::USTAT1, sysctl::IMDW0 << 1),
        abs_move(DM_WRITE, Ureg::USTAT1, 0x3_0024),
        nop(),
        abs_move(DM_WRITE, Ureg::r(5), 0xA_C000),
        nop(),
    ];
    let mut s = machine(&prog);
    s.core.pe[0].r[5] = 0x12_3456_789A;
    run_to(&mut s, CODE + 4, 50);
    assert_eq!(
        s.side.mem.read(0xA_C000, Width::W48).unwrap(),
        0x1234_5678_9A00
    );
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn premodify_and_bitreverse() {
    // PGR listing 6-7: BR0 outputs the bit-reversed I0 (0x83000 -> DM(0xC1000)); I0 then
    // post-modifies normally. Pre-modify does not update I.
    let prog = [
        li(Ureg::i(0), 0x8_3000),
        li(Ureg::m(0), 0x400_0000),
        bit(BitOp::Set, Ureg::MODE1, M1::BR0),
        nop(),
        mem3((Cond::TRUE, Op::None), DM_READ, (Ureg::r(1), post(0, 0))),
        li(Ureg::i(2), 0xC_1000),
        li(Ureg::m(2), 1),
        nop(),
        nop(),
        mem3((Cond::TRUE, Op::None), DM_READ, (Ureg::r(2), pre(2, 2))),
        nop(),
    ];
    let mut s = machine(&prog);
    s.write_dm32(0xC_1000, &[7, 9]).unwrap();
    run_to(&mut s, CODE + 10, 50);
    assert_eq!(fx(&s, 1), 7);
    assert_eq!(s.reg(Ureg::i(0)), 0x408_3000);
    assert_eq!(fx(&s, 2), 9);
    assert_eq!(s.reg(Ureg::i(2)), 0xC_1000);
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn visa_program_in_short_word_space() {
    // VISA (PGR 4-7, 10-1): 16-bit short computes and a 16-bit NOP at short-word addresses; a
    // JUMP from ISA space switches to VISA space (PGR 4-5)
    let sw = 0x13_8000u32; // block 0 short-word RAM (not aliasing the ISA code at 0x90000)
    let sc = |op: u8, rn: u8, rx: u8| -> u16 {
        let i = sharc_isa::Insn {
            form: FormId::T2c,
            cond: Cond::TRUE,
            op: Op::Short(ShortCompute { op, rn, rx }),
            mv: [None, None],
            kind: Kind::Plain,
            reserved: 0,
        };
        (i.encode().unwrap() >> 32) as u16
    };
    let parcels = [
        sc(0, 1, 2), // R1 = R1 + R2
        sc(0, 1, 2), // R1 = R1 + R2
        sc(5, 3, 1), // R3 = R1 + 1
        0x0001,      // NOP (21c)
        0x0001,
    ];
    let mut s = machine(&[jump(Cond::TRUE, JUMP, sw)]);
    for (k, p) in parcels.iter().enumerate() {
        s.side
            .mem
            .write(sw + k as u32, Width::W16, *p as u64)
            .unwrap();
    }
    s.core.pe[0].r[1] = 1 << 8;
    s.core.pe[0].r[2] = 2 << 8;
    run_to(&mut s, sw + 3, 20);
    assert_eq!((fx(&s, 1), fx(&s, 3)), (5, 6));
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn irq_pin_edge_interrupt() {
    // IRQ0 as edge-sensitive (MODE2.IRQ0E, PGR 4-121) with SYSCTL.IRQ0EN (HWR A-6)
    let vec = 0x8_C000 + 4 * ivt::IRQ0I as u32;
    let mut s = machine(&[]);
    s.load_pm48(vec, &[comp(alu(Inc, [7, 7, 0])), rti(false), nop(), nop()])
        .unwrap();
    let mut p = vec![
        li(Ureg::IMASK, 3 | 1 << 10),
        bit(BitOp::Set, Ureg::MODE2, M2::IRQ0E),
        bit(BitOp::Set, Ureg::MODE1, M1::IRPTEN),
    ];
    p.extend([nop(); 20]);
    s.load_pm48(CODE, &p).unwrap();
    s.core.sysctl |= sysctl::IRQ0EN;
    let mut bus = NullBus;
    for _ in 0..4 {
        s.step(&mut bus).unwrap();
    }
    s.side.irq_pin(0, false); // falling edge
    for _ in 0..10 {
        s.step(&mut bus).unwrap();
    }
    // held low: edge mode does not re-trigger
    assert_eq!(fx(&s, 7), 1);
    assert!(s.core.isr.is_empty());
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn indirect_call_and_rts_db() {
    // CALL (M8, I8) (type 9) and RTS (DB): slots execute before the return (PGR 4-20)
    // sub at CODE + 8 = I8 + M9
    let call = insn(
        FormId::T9a,
        (Cond::TRUE, Op::None),
        (
            [None, None],
            Kind::Branch {
                call: true,
                la: false,
                db: false,
                ci: false,
                els: false,
                target: Target::Indirect { i: 8, m: 9 },
            },
        ),
    );
    let prog = [
        li(Ureg::i(8), CODE + 6),
        li(Ureg::m(9), 2),
        nop(),
        nop(),
        call,
        li(Ureg::r(5), 5), // return here
        nop(),
        nop(),
        rts(Cond::TRUE, true), // sub
        li(Ureg::r(6), 6),
        li(Ureg::r(7), 7),
        li(Ureg::r(8), 8), // not executed
    ];
    let mut s = machine(&prog);
    run_to(&mut s, CODE + 6, 50);
    assert_eq!((fx(&s, 5), fx(&s, 6), fx(&s, 7), fx(&s, 8)), (5, 6, 7, 0));
}

/// x16 external memory with VISA fetch (HWR 4-47): parcels at short-word addresses.
#[derive(Clone, Default)]
struct VisaExt {
    u: std::collections::HashMap<u32, u16>,
}
impl sharc::ExtMem for VisaExt {
    fn read(&mut self, a: u32, _w: Width) -> Option<u64> {
        Some(
            *self.u.get(&(2 * a)).unwrap_or(&0) as u64
                | (*self.u.get(&(2 * a + 1)).unwrap_or(&0) as u64) << 16,
        )
    }
    fn write(&mut self, a: u32, _w: Width, v: u64) -> bool {
        self.u.insert(2 * a, (v & 0xFFFF) as u16);
        self.u.insert(2 * a + 1, ((v >> 16) & 0xFFFF) as u16);
        true
    }
    fn fetch(&mut self, a: u32, _visa: bool) -> Option<u64> {
        let g = |k: u32| *self.u.get(&k).unwrap_or(&0) as u64;
        Some(g(a) << 32 | g(a + 1) << 16 | g(a + 2))
    }
    fn box_clone(&self) -> Box<dyn sharc::ExtMem> {
        Box::new(self.clone())
    }
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn call_db_return_address_in_external_visa() {
    // CALL (DB) in external VISA space returns after the two (16-bit) slots (PGR 4-20)
    let sc = |op: u8, rn: u8, rx: u8| -> u16 {
        let i = sharc_isa::Insn {
            form: FormId::T2c,
            cond: Cond::TRUE,
            op: Op::Short(ShortCompute { op, rn, rx }),
            mv: [None, None],
            kind: Kind::Plain,
            reserved: 0,
        };
        (i.encode().unwrap() >> 32) as u16
    };
    let call = insn(
        FormId::T8a,
        (Cond::TRUE, Op::None),
        (
            [None, None],
            Kind::Branch {
                call: true,
                la: false,
                db: true,
                ci: false,
                els: false,
                target: Target::Abs(CODE),
            },
        ),
    );
    let mut ext = VisaExt::default();
    let base = 0x60_0010u32;
    let mut parcels = vec![
        ((call >> 32) & 0xFFFF) as u16,
        ((call >> 16) & 0xFFFF) as u16,
        (call & 0xFFFF) as u16,
    ];
    parcels.extend([sc(5, 1, 1), sc(5, 1, 1), sc(5, 2, 2), 0x0001]);
    for (k, p) in parcels.iter().enumerate() {
        ext.u.insert(base + k as u32, *p);
    }
    let mut s = machine(&[rts(Cond::TRUE, false), nop(), nop(), nop()]);
    s.side.ext = Some(Box::new(ext));
    s.core.pc = base;
    run_to(&mut s, base + 6, 20);
    // R1 incremented twice in the slots, R2 once after the return
    assert_eq!((fx(&s, 1), fx(&s, 2)), (2, 1));
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn long_word_access_to_external_memory_halts() {
    // HWR 4-170: "The LW mnemonic is not applicable to external memory."
    for x in [DM_READ, DM_WRITE] {
        let prog = [
            abs_move(Xfer { lw: true, ..x }, Ureg::r(0), 0x20_0000),
            nop(),
        ];
        let mut s = machine(&prog);
        match s.step(&mut NullBus) {
            Err(sharc::Stop::Halt(m)) => assert!(
                m.contains("ExternalLongWord") && m.contains("0x200000"),
                "{m}"
            ),
            other => panic!("{other:?}"),
        }
        // the same access of one word is legal
        let prog = [abs_move(x, Ureg::r(0), 0x20_0000), nop()];
        run_to(&mut machine(&prog), CODE + 1, 50);
    }
}
