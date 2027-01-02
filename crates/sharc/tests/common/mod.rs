// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Test helpers: build instructions as `sharc_isa::Insn` values (encoded through the ISA
//! tables) and run small programs.
#![allow(dead_code)]

use sharc::{NullBus, Sharc, Ureg};
use sharc_isa::compute::{AluOp, Compute, MulOp, ShiftImm, ShiftOp};
use sharc_isa::insn::{BitOp, LoopCount, StackOps};
use sharc_isa::{Addr, Cond, FormId, Insn, Kind, Move, MoveReg, Op, Target};

pub const T: Cond = Cond::TRUE;

/// Direction and width of a data move: PM or DM bus, store or load, long word.
#[derive(Clone, Copy, Debug)]
pub struct Xfer {
    pub pm: bool,
    pub write: bool,
    pub lw: bool,
}
/// `ureg = DM(...)`.
pub const DM_READ: Xfer = Xfer {
    pm: false,
    write: false,
    lw: false,
};
/// `DM(...) = ureg`.
pub const DM_WRITE: Xfer = Xfer {
    write: true,
    ..DM_READ
};
/// `ureg = PM(...)`.
pub const PM_READ: Xfer = Xfer {
    pm: true,
    ..DM_READ
};
/// `PM(...) = ureg`.
pub const PM_WRITE: Xfer = Xfer {
    pm: true,
    write: true,
    lw: false,
};

/// A branch: `JUMP` or `CALL`, delayed (`(DB)`) or not.
#[derive(Clone, Copy, Debug)]
pub struct Br {
    pub call: bool,
    pub db: bool,
}
pub const JUMP: Br = Br {
    call: false,
    db: false,
};
pub const JUMP_DB: Br = Br {
    call: false,
    db: true,
};
pub const CALL: Br = Br {
    call: true,
    db: false,
};
pub const CALL_DB: Br = Br {
    call: true,
    db: true,
};

/// Encode an instruction of `form`: condition and compute, moves and kind.
pub fn insn(form: FormId, (cond, op): (Cond, Op), (mv, kind): ([Option<Move>; 2], Kind)) -> u64 {
    let i = Insn {
        form,
        cond,
        op,
        mv,
        kind,
        reserved: 0,
    };
    i.encode().unwrap_or_else(|e| panic!("encode {i:?}: {e}"))
}

/// An instruction of `form` with neither compute nor data moves.
pub fn ctl(form: FormId, c: Cond, kind: Kind) -> u64 {
    insn(form, (c, Op::None), ([None, None], kind))
}

/// An instruction of `form` with one data move and no compute.
fn move1(form: FormId, c: Cond, mv: Move) -> u64 {
    insn(form, (c, Op::None), ([Some(mv), None], Kind::Plain))
}

/// A data move of register `u` at `addr`.
fn data_move(x: Xfer, u: Ureg, addr: Addr) -> Move {
    Move {
        pm: x.pm,
        write: x.write,
        addr,
        reg: MoveReg::Reg(u),
        lw: x.lw,
    }
}

pub fn nop() -> u64 {
    ctl(FormId::T21a, T, Kind::Nop)
}
pub fn rframe() -> u64 {
    ctl(FormId::T25aRframe, T, Kind::Rframe)
}
pub fn idle() -> u64 {
    ctl(FormId::T22aIdle, T, Kind::Idle)
}
/// `IF cond compute`
pub fn comp_if(c: Cond, op: Compute) -> u64 {
    insn(
        FormId::T2a,
        (c, Op::Compute(op)),
        ([None, None], Kind::Plain),
    )
}
pub fn comp(op: Compute) -> u64 {
    comp_if(T, op)
}
/// `Rn = Rx op Ry` (registers `[n, x, y]`).
pub fn alu(op: AluOp, [rn, rx, ry]: [u8; 3]) -> Compute {
    Compute::Alu { op, rn, rx, ry }
}
/// `Rn = Rx op Ry` multiplier operation (registers `[n, x, y]`).
pub fn mul(op: MulOp, [rn, rx, ry]: [u8; 3]) -> Compute {
    Compute::Mul { op, rn, rx, ry }
}
/// `Rn = op Rx BY Ry` (registers `[n, x, y]`).
pub fn shift(op: ShiftOp, [rn, rx, ry]: [u8; 3]) -> Compute {
    Compute::Shift { op, rn, rx, ry }
}
/// `Rn = op Rx BY imm` (type 6, registers `[n, x]`).
pub fn shimm(op: ShiftOp, [rn, rx]: [u8; 2], data12: u16) -> u64 {
    let op = Op::ShiftImm(ShiftImm::Op { op, rn, rx, data12 });
    insn(FormId::T6aNoMove, (T, op), ([None, None], Kind::Plain))
}
/// `ureg = data32` (type 17).
pub fn li(u: Ureg, data: u32) -> u64 {
    ctl(FormId::T17a, T, Kind::LoadImm { dst: u, data })
}
/// `IF cond dst = src` (type 5).
pub fn mov_if(c: Cond, dst: Ureg, src: Ureg) -> u64 {
    ctl(FormId::T5a, c, Kind::UregMove { dst, src })
}
pub fn mov(dst: Ureg, src: Ureg) -> u64 {
    mov_if(T, dst, src)
}
/// `ureg = DM|PM(addr32)` / store (type 14).
pub fn abs_move(x: Xfer, u: Ureg, addr: u32) -> u64 {
    move1(FormId::T14a, T, data_move(x, u, Addr::Abs(addr)))
}
/// The post-modify address `(Ii, Mm)`.
pub fn post(i: u8, m: u8) -> Addr {
    Addr::Post { i, m }
}
/// The pre-modify address `(Mm, Ii)`.
pub fn pre(i: u8, m: u8) -> Addr {
    Addr::Pre { i, m }
}
/// Type 3: `IF cond [compute,] DM|PM(Ii, Mm) <-> ureg` (post-modify) or pre-modify.
pub fn mem3((c, op): (Cond, Op), x: Xfer, (u, addr): (Ureg, Addr)) -> u64 {
    insn(
        FormId::T3a,
        (c, op),
        ([Some(data_move(x, u, addr)), None], Kind::Plain),
    )
}
/// The register move of one bus of a type 1 dual move: (write, i, m, r).
fn dual_move(pm: bool, (write, i, m, r): (bool, u8, u8, u8)) -> Move {
    let x = Xfer {
        pm,
        write,
        lw: false,
    };
    data_move(x, Ureg::r(r), post(i, m))
}
/// Type 1 dual move with compute.
pub fn dual(op: Op, dm: (bool, u8, u8, u8), pm: (bool, u8, u8, u8)) -> u64 {
    let mv = [Some(dual_move(false, dm)), Some(dual_move(true, pm))];
    insn(FormId::T1a, (T, op), (mv, Kind::Plain))
}
/// Type 16: `DM|PM(Ii, Mm) = data32`.
pub fn store_imm(pm: bool, (i, m): (u8, u8), data: u32) -> u64 {
    let mv = Move {
        pm,
        write: true,
        addr: post(i, m),
        reg: MoveReg::Imm(data),
        lw: false,
    };
    move1(FormId::T16a, T, mv)
}
/// A direct branch kind to `target`.
fn branch(b: Br, la: bool, target: u32) -> Kind {
    Kind::Branch {
        call: b.call,
        la,
        db: b.db,
        ci: false,
        els: false,
        target: Target::Abs(target),
    }
}
/// `IF cond JUMP|CALL addr [(DB)]`.
pub fn jump(c: Cond, b: Br, target: u32) -> u64 {
    ctl(FormId::T8a, c, branch(b, false, target))
}
/// `IF cond JUMP addr (LA)`.
pub fn jump_la(c: Cond, target: u32) -> u64 {
    ctl(FormId::T8a, c, branch(JUMP, true, target))
}
/// The return kind (`RTS` or `RTI`).
fn ret(rti: bool, db: bool) -> Kind {
    Kind::Return {
        rti,
        db,
        lr: false,
        els: false,
    }
}
pub fn rts(c: Cond, db: bool) -> u64 {
    ctl(FormId::T11aRts, c, ret(false, db))
}
pub fn rti(db: bool) -> u64 {
    ctl(FormId::T11aRti, T, ret(true, db))
}
/// `LCNTR = n, DO (PC, rel) UNTIL LCE`.
pub fn do_lce(n: u16, rel: i32) -> u64 {
    let kind = Kind::Do {
        count: Some(LoopCount::Imm(n)),
        term: Cond::LCE,
        rel,
    };
    ctl(FormId::T12a, T, kind)
}
/// `DO (PC, rel) UNTIL term`.
pub fn do_until(term: Cond, rel: i32) -> u64 {
    let kind = Kind::Do {
        count: None,
        term,
        rel,
    };
    ctl(FormId::T13a, T, kind)
}
pub fn bit(op: BitOp, sreg: Ureg, data: u32) -> u64 {
    ctl(FormId::T18a, T, Kind::Bit { op, sreg, data })
}
pub fn stack(s: StackOps) -> u64 {
    ctl(FormId::T20a, T, Kind::Stack(s))
}
/// `[Id =] MODIFY(Is, Mm)`.
pub fn modify(is: u8, id: u8, m: u8) -> u64 {
    let kind = Kind::Modify {
        is,
        id,
        m: Some(m),
        imm: 0,
        bitrev: false,
    };
    ctl(FormId::T7a, T, kind)
}

/// Code at the start of block 0 RAM.
pub const CODE: u32 = 0x9_0000;
/// Data in block 1 (normal word).
pub const DATA: u32 = 0xB_8000;

/// The PM address just after `prog` loaded at CODE.
pub fn code_end(prog: &[u64]) -> u32 {
    CODE + u32::try_from(prog.len()).expect("program fits in PM")
}

/// A core with `prog` at CODE, PC there, IVT in RAM.
pub fn machine(prog: &[u64]) -> Sharc {
    let mut s = Sharc::new(400_000_000);
    s.load_pm48(CODE, prog).unwrap();
    s.core.sysctl |= sharc::regs::sysctl::IIVT;
    s.core.pc = CODE;
    s
}

/// Run until PC reaches `end` (or a step limit).
pub fn run_to(s: &mut Sharc, end: u32, max_steps: usize) -> u64 {
    let mut bus = NullBus;
    let mut cycles = 0;
    for _ in 0..max_steps {
        if s.core.pc == end && s.core.delay.is_none() {
            return cycles;
        }
        match s.step(&mut bus) {
            Ok(c) => cycles += c as u64,
            Err(e) => panic!("stopped: {e:?} at {:#x}", s.core.pc),
        }
    }
    panic!("did not reach {end:#x}, pc {:#x}", s.core.pc);
}

/// The address after a program at `CODE`.
pub fn after(prog: &[u64]) -> u32 {
    CODE + u32::try_from(prog.len()).expect("a short program")
}

/// The fixed-point value of PEx's register `n`.
pub fn fx(s: &Sharc, n: usize) -> u32 {
    (s.core.pe[0].r[n] >> 8) as u32
}
/// The fixed-point value of PEy's register `n`.
pub fn sfx(s: &Sharc, n: usize) -> u32 {
    (s.core.pe[1].r[n] >> 8) as u32
}
