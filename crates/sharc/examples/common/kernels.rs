// ENGMODEL-OWNER-UNIT: FU-SHARC
//! The benchmark kernels (`examples/bench.rs`, `tests/lockstep.rs`): "full" (a MAC loop with
//! dual data moves), "fir" (a one-instruction tap loop), "nop" and "alu".
#![allow(dead_code)]
use sharc::Ureg;
use sharc_isa::compute::{AluOp, Compute, MfAlu, MfMul};
use sharc_isa::insn::LoopCount;
use sharc_isa::{Addr, Cond, FormId, Insn, Kind, Move, MoveReg, Op};

// TRLC-LINKS: REQ-SIM-002
/// An unconditional instruction of `form`: compute, then moves and kind.
fn enc(form: FormId, op: Op, (mv, kind): ([Option<Move>; 2], Kind)) -> u64 {
    Insn {
        form,
        cond: Cond::TRUE,
        op,
        mv,
        kind,
        reserved: 0,
    }
    .encode()
    .unwrap()
}

// TRLC-LINKS: REQ-SIM-002
/// An instruction of `form` with neither compute nor moves.
fn ctl(form: FormId, kind: Kind) -> u64 {
    enc(form, Op::None, ([None, None], kind))
}

// TRLC-LINKS: REQ-SIM-002
/// `ureg = data32`.
fn li(u: Ureg, d: u32) -> u64 {
    ctl(FormId::T17a, Kind::LoadImm { dst: u, data: d })
}

// TRLC-LINKS: REQ-SIM-002
/// `R12 = R0 * R4 (float), R8 = R8 + R12 (float)`.
fn mac() -> Compute {
    Compute::MulAlu {
        mul: MfMul::FMul,
        alu: MfAlu::FAdd,
        rm: 12,
        ra: 8,
        xm: 0,
        ym: 4,
        xa: 8,
        ya: 12,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// `R1 = R1 + R2`.
fn add() -> Compute {
    Compute::Alu {
        op: AluOp::Add,
        rn: 1,
        rx: 1,
        ry: 2,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// `ureg = DM|PM(Ii, Mm)` (a load, no long word).
fn load(pm: bool, (i, m): (u8, u8), r: u8) -> Move {
    Move {
        pm,
        write: false,
        addr: Addr::Post { i, m },
        reg: MoveReg::Reg(Ureg::r(r)),
        lw: false,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// `op, R0 = DM(I0, M6), R4 = PM(I8, M14)`.
fn dual(op: Compute) -> u64 {
    let mv = [Some(load(false, (0, 6), 0)), Some(load(true, (8, 14), 4))];
    enc(FormId::T1a, Op::Compute(op), (mv, Kind::Plain))
}

// TRLC-LINKS: REQ-SIM-002
/// `op` alone (type 2).
fn comp(op: Compute) -> u64 {
    enc(FormId::T2a, Op::Compute(op), ([None, None], Kind::Plain))
}

// TRLC-LINKS: REQ-SIM-002
/// `BIT SET MODE1 CBUFEN | RND32` (the sharc-cc ABI mode).
fn abi_mode() -> u64 {
    let kind = Kind::Bit {
        op: sharc_isa::insn::BitOp::Set,
        sreg: Ureg::MODE1,
        data: 1 << 24 | 1 << 16,
    };
    ctl(FormId::T18a, kind)
}

// TRLC-LINKS: REQ-SIM-002
/// `DO (PC, rel) FOREVER`.
fn forever(rel: i32) -> u64 {
    let kind = Kind::Do {
        count: None,
        term: Cond::TRUE,
        rel,
    };
    ctl(FormId::T13a, kind)
}

// TRLC-LINKS: REQ-SIM-002
/// `LCNTR = n, DO (PC, rel) UNTIL LCE`.
fn do_lce(n: u16, rel: i32) -> u64 {
    let kind = Kind::Do {
        count: Some(LoopCount::Imm(n)),
        term: Cond::LCE,
        rel,
    };
    ctl(FormId::T12a, kind)
}

// TRLC-LINKS: REQ-SIM-002
/// The setup of the "full", "nop" and "alu" kernels: circular buffers in blocks 1 and 2, the
/// ABI mode, and a DO FOREVER of 8 instructions.
fn setup() -> Vec<u64> {
    vec![
        li(Ureg::b(0), 0xB_2000),
        li(Ureg::l(0), 256),
        li(Ureg::m(6), 1),
        li(Ureg::b(8), 0xC_0000),
        li(Ureg::l(8), 256),
        li(Ureg::m(14), 1),
        abi_mode(),
        forever(8),
    ]
}

// TRLC-LINKS: REQ-SIM-002
/// "full": a MAC loop with dual data moves.
fn full() -> Vec<u64> {
    let mut p = setup();
    p.extend([
        dual(mac()),
        dual(mac()),
        dual(add()),
        dual(mac()),
        dual(mac()),
        dual(add()),
        comp(add()),
        dual(mac()),
    ]);
    p
}

// TRLC-LINKS: REQ-SIM-002
/// FIR tap loop as in a typical hand-written amp FIR: one MAC + dual linear moves per tap, 256 taps
/// per output (LCNTR loop of one instruction), forever.
fn fir() -> Vec<u64> {
    let mv = [Some(load(false, (0, 7), 0)), Some(load(true, (9, 14), 4))];
    let tap = enc(FormId::T1a, Op::Compute(mac()), (mv, Kind::Plain));
    vec![
        li(Ureg::m(7), (-1i32).cast_unsigned()),
        li(Ureg::m(14), 1),
        abi_mode(),
        forever(5),
        li(Ureg::i(0), 0xB_2400),
        li(Ureg::i(9), 0xC_0000),
        do_lce(256, 1),
        tap,
        ctl(FormId::T21a, Kind::Nop),
    ]
}

// TRLC-LINKS: REQ-SIM-002
/// The kernel `name` ("full" for anything unknown): (load address, program).
pub fn build(name: &str) -> (u32, Vec<u64>) {
    let prog = match name {
        "fir" => fir(),
        "nop" => {
            let mut p = setup();
            p.extend([0u64; 8]);
            p
        }
        "alu" => {
            let mut p = setup();
            p.extend([comp(add()); 8]);
            p
        }
        _ => full(),
    };
    (0x9_0000, prog)
}
