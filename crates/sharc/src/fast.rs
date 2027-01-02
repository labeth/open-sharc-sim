// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Fast tier: predecoded basic blocks of simple instructions.
//!
//! A block is a straight run of instructions in internal memory whose shapes (see [`Shape`]) need
//! none of the general machinery of `Sharc::exec`: unconditional, no control flow, no system
//! register writes, data-register moves through the DAGs. The block is decoded once and kept in a
//! direct-mapped cache by start PC. It is valid while the memory's code generation is unchanged
//! (writes to the pages it was read from start a new generation; the block then re-checks its
//! words).
//!
//! Executing a block gives exactly the state that executing its instructions with `step_one`
//! gives. The stall rules that depend on the previous instruction (DAG register loads, PGR 4-111;
//! compute hazards, PGR 4-118) are evaluated statically from the block's own instructions after
//! the first two; the DM/PM same-block conflict (PGR 4-110) is evaluated per execution because it
//! depends on the index registers. A block ends early, before changing any state for that
//! instruction, when a run-time precondition fails (an access that is not a RAM normal-word
//! 32-bit access); the general path then executes that instruction.
//!
//! The cache also backs the JIT tier (`jit`), which compiles the same micro-ops.

use super::{compute_info, ComputeInfo, Sharc};
use crate::core::{CircBuf, CondSnap, PrevInsn, RegW};
use crate::mem::BLOCK_SHORTS;
use crate::mem::{self, InternalMem, Space};
use crate::pe;
use crate::regs::{mode1 as M1, mode2 as M2, sysctl as SC};
use sharc_isa::{Addr, Insn, Kind, MoveReg, Op, Ureg};

/// Direct-mapped block cache size (entries).
pub(super) const BCACHE: usize = 1 << 14;
/// Longest block.
const MAX_OPS: usize = 64;

/// One data-register move: memory access through a DAG.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct FMove {
    pub write: bool,
    pub i: u8,
    /// M register, or 0xFF with `imm`.
    pub m: u8,
    pub imm: i32,
    pub reg: u8,
    pub post: bool,
    /// Over the DM bus (DAG1), not PM: conflicts with the instruction fetch's block.
    pub dm: bool,
}

/// Instruction shapes of the fast tier (SISD, unconditional).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Shape {
    General,
    Nop,
    /// Compute only.
    Comp,
    /// Optional compute with one or two data-register moves (types 1, 3, 4). DM (index 0) is
    /// performed before PM (index 1), as in `exec`.
    Moves([Option<FMove>; 2]),
    /// `ureg = data` for a data, I, M, L or B register (type 17).
    LoadImm(Ureg, u32),
    /// Optional compute with `Rd = Rs` (type 5, data registers; also conditional).
    Xfer {
        dst: u8,
        src: u8,
    },
    /// Optional compute with `Id = MODIFY(Is, Mm | imm)` (types 7 and 19, no bit reverse).
    Modify {
        is: u8,
        id: u8,
        m: Option<u8>,
        imm: i32,
    },
    /// `IF cond JUMP addr | (PC, rel)` without delay slots, CALL, (LA), (CI) or ELSE (type 8).
    /// Ends the block.
    Jump(sharc_isa::Target),
    /// Optional compute with `dst = src` between data, I and M registers (type 5; not both
    /// data registers: `Xfer`).
    Ureg {
        dst: Ureg,
        src: Ureg,
    },
    /// Optional compute with one DM move of an I, M or L register (any addressing), of a data
    /// register at an absolute address, or a store of the PC (a call's return address; SISD)
    /// (types 3, 14, 15; not LW).
    XMove {
        write: bool,
        addr: Addr,
        reg: Ureg,
    },
    /// `IF cond JUMP addr | (PC, rel) | (Mm, Ii) (DB)` (types 8 and 9 without a compute, CALL,
    /// (LA), (CI) or ELSE), or `CJUMP` (`cj`: also R2 = I6, I6 = I7; type 25). The block goes
    /// on with the two delay slots and ends after them.
    JumpDb {
        t: sharc_isa::Target,
        cj: bool,
    },
    /// `RFRAME`: I7 = I6, I6 = DM(0, I6) (type 25; internal memory).
    Rframe,
    /// Optional compute with `Rd = EMUCLK` (type 5; SISD).
    Clock {
        dst: u8,
    },
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-090
pub(crate) fn classify(i: &Insn) -> Shape {
    let s = classify_body(i);
    // conditional: computes, data moves, data register transfers and jumps (types 2, 3, 4, 5,
    // 8; PGR table 4-50)
    if !i.cond.is_true()
        && !matches!(
            s,
            Shape::Comp
                | Shape::Moves(_)
                | Shape::Xfer { .. }
                | Shape::Jump(_)
                | Shape::JumpDb { cj: false, .. }
        )
    {
        return Shape::General;
    }
    s
}

// TRLC-LINKS: REQ-SIM-002
fn classify_body(i: &Insn) -> Shape {
    if !compute_ok(i) {
        return Shape::General;
    }
    match i.kind {
        Kind::Plain => plain_shape(i),
        Kind::Nop | Kind::LoadImm { .. } => imm_shape(i),
        Kind::Branch { .. } | Kind::Cjump(_) => branch_shape(i),
        Kind::UregMove { .. } | Kind::Modify { .. } => register_shape(i),
        Kind::Rframe if i.op == Op::None => Shape::Rframe,
        _ => Shape::General,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// A compute the fast shapes run (not an invalid one, not a shift-immediate data op).
fn compute_ok(i: &Insn) -> bool {
    match i.op {
        Op::None | Op::Short(_) => true,
        Op::Compute(c) => !matches!(c, sharc_isa::compute::Compute::Invalid(_)),
        Op::ShiftImm(s) => matches!(s, sharc_isa::compute::ShiftImm::Op { .. }),
    }
}

// TRLC-LINKS: REQ-SIM-002
/// NOP, and the immediate load of a data, I, M, L or B register (no compute).
fn imm_shape(i: &Insn) -> Shape {
    match i.kind {
        Kind::Nop if i.op == Op::None => Shape::Nop,
        Kind::LoadImm { dst, data }
            if i.op == Op::None && (dst.is_dreg() || matches!(dst.group(), 1..=4)) =>
        {
            Shape::LoadImm(dst, data)
        }
        _ => Shape::General,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Jumps without CALL, (LA), (CI) or ELSE and no compute (direct, or delayed), and CJUMP.
fn branch_shape(i: &Insn) -> Shape {
    match i.kind {
        Kind::Branch {
            call: false,
            la: false,
            db: false,
            ci: false,
            els: false,
            target: t @ (sharc_isa::Target::Abs(_) | sharc_isa::Target::Rel(_)),
        } if i.op == Op::None => Shape::Jump(t),
        Kind::Branch {
            call: false,
            la: false,
            db: true,
            ci: false,
            els: false,
            target,
        } if i.op == Op::None => Shape::JumpDb {
            t: target,
            cj: false,
        },
        Kind::Cjump(t) if i.op == Op::None => Shape::JumpDb { t, cj: true },
        _ => Shape::General,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Register transfers (data registers, or data, I and M registers) and MODIFY without bit
/// reverse.
fn register_shape(i: &Insn) -> Shape {
    match i.kind {
        Kind::UregMove { dst, src } if dst.is_dreg() && src.is_dreg() => Shape::Xfer {
            dst: dst.index(),
            src: src.index(),
        },
        Kind::UregMove { dst, src } if dim(dst) && dim(src) => Shape::Ureg { dst, src },
        Kind::UregMove {
            dst,
            src: Ureg::EMUCLK,
        } if dst.is_dreg() => Shape::Clock { dst: dst.index() },
        Kind::Modify {
            is,
            id,
            m,
            imm,
            bitrev: false,
        } => Shape::Modify { is, id, m, imm },
        _ => Shape::General,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// A compute with data-register moves through the DAGs (or an `XMove`).
fn plain_shape(i: &Insn) -> Shape {
    let mv = match fast_moves(i) {
        Ok(mv) => mv,
        Err(s) => return s,
    };
    match (mv, i.op) {
        ([None, None], Op::None) => Shape::Nop,
        ([None, None], _) => Shape::Comp,
        _ => Shape::Moves(mv),
    }
}

// TRLC-LINKS: REQ-SIM-002
/// The fast forms of the instruction's moves (DM, PM); else the shape of the instruction.
fn fast_moves(i: &Insn) -> Result<[Option<FMove>; 2], Shape> {
    let mut mv = [None, None];
    for (k, slot) in mv.iter_mut().enumerate() {
        let Some(m) = i.mv[k] else {
            continue;
        };
        *slot = Some(fast_move(i, m)?);
    }
    Ok(mv)
}

// TRLC-LINKS: REQ-SIM-002
/// The fast form of a move of a 32-bit data register through a DAG; else the shape of the
/// instruction (`XMove` or `General`).
fn fast_move(i: &Insn, m: sharc_isa::Move) -> Result<FMove, Shape> {
    let MoveReg::Reg(u) = m.reg else {
        return Err(Shape::General);
    };
    if !u.is_dreg() || m.lw || matches!(m.addr, Addr::Abs(_)) {
        return Err(xmove(i));
    }
    let (ix, mm, imm, post) = fast_addr(m.addr);
    Ok(FMove {
        write: m.write,
        i: ix,
        m: mm,
        imm,
        reg: u.index(),
        post,
        dm: !m.pm,
    })
}

// TRLC-LINKS: REQ-SIM-002
/// Index register, M register (0xFF: immediate), immediate and post-modify of a DAG address.
fn fast_addr(a: Addr) -> (u8, u8, i32, bool) {
    match a {
        Addr::Post { i, m } => (i, m, 0, true),
        Addr::Pre { i, m } => (i, m, 0, false),
        Addr::PostImm { i, imm } => (i, 0xFF, imm, true),
        Addr::PreImm { i, imm } => (i, 0xFF, imm, false),
        Addr::Abs(_) => unreachable!("XMove"),
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Data, I or M register (the registers `Shape::Ureg` moves).
fn dim(u: Ureg) -> bool {
    u.is_dreg() || matches!(u.group(), 1 | 2)
}

// TRLC-LINKS: REQ-SIM-002
/// `Shape::XMove` for a single DM move the data-register shapes do not cover.
fn xmove(i: &Insn) -> Shape {
    let m = match (i.mv[0], i.mv[1]) {
        (Some(m), None) | (None, Some(m)) => m,
        _ => return Shape::General,
    };
    let MoveReg::Reg(u) = m.reg else {
        return Shape::General;
    };
    if !xmove_reg_ok(&m, u) || own_dag_move(&m, u) {
        return Shape::General;
    }
    Shape::XMove {
        write: m.write,
        addr: m.addr,
        reg: u,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// A DM move (not LW) of an I, M or L register, or of a data register at an absolute address, or
/// a store of the PC.
fn xmove_reg_ok(m: &sharc_isa::Move, u: Ureg) -> bool {
    if m.lw || m.pm {
        return false;
    }
    if u.is_dreg() {
        return matches!(m.addr, Addr::Abs(_));
    }
    matches!(u.group(), 1..=3) || (u == Ureg::PC && m.write)
}

// TRLC-LINKS: REQ-SIM-002
/// A DAG register moved through an index register of its own DAG (PGR 9-13), or loaded into
/// the index register the move post-modifies: the general path reports or handles it.
fn own_dag_move(m: &sharc_isa::Move, u: Ureg) -> bool {
    let same_dag =
        matches!(u.group(), 1..=4) && m.addr.ireg().is_some_and(|i| (i < 8) == (u.index() < 8));
    let self_post = !m.write
        && u.group() == 1
        && matches!(m.addr, Addr::Post { i, .. } | Addr::PostImm { i, .. } if i == u.index());
    same_dag || self_post
}

/// A predecoded instruction of a block.
#[derive(Clone, Debug)]
pub(crate) struct Uop {
    pub pc: u32,
    /// Instruction size in address units (1 for ISA; 1-3 parcels for VISA).
    pub size: u32,
    pub word: u64,
    pub insn: Insn,
    pub shape: Shape,
    pub info: ComputeInfo,
    /// Stall cycles from the two preceding instructions of the block (valid from index 2).
    pub scost: u32,
    /// `Core::prev` after this instruction.
    pub prev: PrevInsn,
    /// DAG registers written by this instruction (`Core::dag_written[0]` after it).
    pub dw: [u16; 4],
    /// Conditional (its effects, and the `prev` it leaves, depend on the condition).
    pub cond: bool,
    /// A PM-bus data access, and the address and word of instruction n+2 its access
    /// conflicts with (PGR 4-80).
    pub pm: bool,
    pub n2: u32,
    pub n2w: u64,
    /// Internal code with a DM-bus data access: the memory block of the fetch of n+2, which
    /// such an access conflicts with (PGR 4-83, 7-20 rule 1; `Sharc::fetch_block_conflict`).
    pub fb: Option<u32>,
}

/// A predecoded block.
#[derive(Clone, Debug)]
pub(crate) struct Block {
    pub pc: u32,
    pub gen: u64,
    /// Code in external memory: valid while the device's code generation equals this; every
    /// instruction fetch is timed through `SharcBus::ext_wait`.
    pub xgen: Option<u64>,
    pub ops: Vec<Uop>,
    /// Compiled code (JIT tier), if any.
    pub jit: Option<crate::jit::Compiled>,
    /// Qualifying entries at a loop top, for JIT promotion; `u32::MAX`: compilation failed or
    /// the body is not supported.
    pub hits: u32,
    /// Compilations so far (recompiles happen when the guards, mode or SIMD change).
    pub compiles: u32,
    /// Instructions this block ran in the block tier (JIT promotion: compiling costs about
    /// as much as interpreting this many).
    pub work: u64,
}

/// Run-time conditions the fast tier needs (checked at block entry; fast shapes cannot change
/// them).
pub(crate) const MODE1_SLOW: u32 = M1::BR0 | M1::BR8 | M1::BDCST1 | M1::BDCST9;

// TRLC-LINKS: REQ-SIM-002
fn prev_of(u: &Uop) -> PrevInsn {
    PrevInsn {
        alu_mul_dst: u.info.alu_mul_dst,
        fmul: u.info.fmul,
        compute: u.info.any,
        mul: u.info.mul,
        iop_write: false,
    }
}

// TRLC-LINKS: REQ-SIM-002
fn dw_of(s: Shape) -> [u16; 4] {
    let mut w = match s {
        Shape::LoadImm(d, _) => load_imm_dw(d),
        _ => [0u16; 4],
    };
    // `ureg_write` / `ureg_move` mark the DAG registers they write
    match s {
        Shape::Modify { id, .. } => w[0] |= 1 << id,
        Shape::JumpDb { cj: true, .. } => w[0] |= 1 << 6,
        Shape::Rframe => w[0] |= 1 << 6 | 1 << 7,
        Shape::Ureg { dst, .. } => mark_dag(&mut w, dst),
        Shape::XMove {
            write: false, reg, ..
        } => mark_dag(&mut w, reg),
        _ => {}
    }
    w
}

// TRLC-LINKS: REQ-SIM-002
/// The DAG registers an immediate load of `d` writes (a B register also sets its I register).
fn load_imm_dw(d: Ureg) -> [u16; 4] {
    let mut w = [0u16; 4];
    let n = d.index();
    match d.group() {
        1 => w[0] |= 1 << n,
        2 => w[1] |= 1 << n,
        3 => w[2] |= 1 << n,
        4 => {
            w[3] |= 1 << n;
            w[0] |= 1 << n;
        }
        _ => {}
    }
    w
}

// TRLC-LINKS: REQ-SIM-002
/// Mark DAG register `u` (I, M, L or B) written.
fn mark_dag(w: &mut [u16; 4], u: Ureg) {
    if matches!(u.group(), 1..=4) {
        w[(u.group() - 1) as usize] |= 1 << u.index();
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Conditional branch after a compute (PGR 4-115): +1, +1 more for the multiplier flags after
/// a multiplier operation (as `Sharc::hazards`; type 8/9 branches, not CJUMP).
fn jump_hazard(p: PrevInsn, u: &Uop) -> u32 {
    let cnd = u.insn.cond;
    let jump = matches!(u.shape, Shape::Jump(_) | Shape::JumpDb { cj: false, .. });
    let conditional = !cnd.is_true() && cnd.0 != 15;
    if !(jump && conditional && p.compute) {
        return 0;
    }
    1 + (matches!(cnd.0, 5 | 6 | 21 | 22) && p.mul) as u32
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-010
/// Stall cycles of `u` given the previous instruction and the DAG registers written by the two
/// previous instructions (`w`: the previous one's, the one before's) (`Sharc::dag_stall` and
/// the static part of `Sharc::hazards`).
pub(crate) fn stall(prev: PrevInsn, w: [[u16; 4]; 2], u: &Uop) -> u32 {
    let (regs, n) = shape_dag_regs(u.shape);
    let regs = &regs[..n];
    let dag = if super::dag_hit(regs, &w[0]) {
        2
    } else if super::dag_hit(regs, &w[1]) {
        1
    } else {
        0
    };
    dag + super::mul_operand_stall(&prev, &u.info) + u32::from(prev.fmul && u.info.fixed)
}

// TRLC-LINKS: REQ-SIM-002
/// The I and M registers (M: none for an immediate modifier) a shape generates addresses
/// with, and their count.
fn shape_dag_regs(s: Shape) -> ([(u8, Option<u8>); 2], usize) {
    let mut regs = [(16u8, None); 2];
    let mut n = 0;
    let mut push = |r: (u8, Option<u8>)| {
        regs[n] = r;
        n += 1;
    };
    match s {
        Shape::Moves(mv) => mv
            .iter()
            .flatten()
            .for_each(|m| push((m.i, (m.m != 0xFF).then_some(m.m)))),
        Shape::JumpDb {
            t: sharc_isa::Target::Indirect { i, m },
            ..
        } => push((i, Some(m))),
        Shape::XMove { addr, .. } => super::addr_dag_regs(addr).into_iter().for_each(push),
        Shape::Modify { is, m, .. } => push((is, m)),
        _ => {}
    }
    (regs, n)
}

// TRLC-LINKS: REQ-SIM-002
/// Internal block of a DAG address for the same-block conflict (as in `Sharc::hazards`).
#[inline]
pub(crate) fn mem_block(a: u32) -> Option<u32> {
    match mem::space(a) {
        Space::Lw => Some((a - 0x4_0000) >> 16),
        Space::Nw => Some((a - 0x8_0000) >> 17),
        Space::Sw => Some((a - 0x10_0000) >> 18),
        _ => None,
    }
}

/// A block being built: its micro-ops, the address of the next instruction, the block's
/// memory space, whether its code is VISA, and the delay slots still to come.
struct Building {
    ops: Vec<Uop>,
    p: u32,
    space: Space,
    visa0: bool,
    slots: u8,
}

impl Building {
    // TRLC-LINKS: REQ-SIM-002
    /// Count the delay slots down past an instruction of `shape` (a delayed jump starts two);
    /// whether it was in a delay slot.
    fn next_slots(&mut self, shape: Shape) -> bool {
        let was_slot = self.slots > 0;
        self.slots = if let Shape::JumpDb { .. } = shape {
            2
        } else {
            self.slots.saturating_sub(1)
        };
        was_slot
    }
}

/// A decoded instruction for a block: its word, the instruction, its shape and its size.
struct Predecoded {
    word: u64,
    insn: Insn,
    shape: Shape,
    size: u32,
}

// TRLC-LINKS: REQ-SIM-002
/// A jump or a delayed jump.
fn is_jump(s: Shape) -> bool {
    matches!(s, Shape::Jump(_) | Shape::JumpDb { .. })
}

// TRLC-LINKS: REQ-SIM-002
/// The block ends after this instruction: at a jump, and after the delay slots of a delayed
/// one.
fn block_ends(shape: Shape, was_slot: bool, slots: u8) -> bool {
    matches!(shape, Shape::Jump(_)) || (was_slot && slots == 0)
}

/// Qualifying loop entries before a body is compiled.
const JIT_PROMOTE: u32 = 4;

/// A compiled-tier run at a loop top: the loop end, a counter loop, the cycle budget.
#[derive(Clone, Copy, Debug)]
struct JitRun {
    end: u32,
    lce: bool,
    budget: u64,
}

/// What compiled code must match: the body's length, the static stall tag and the spec.
#[derive(Clone, Copy, Debug)]
struct JitKey {
    n: usize,
    tag: u64,
    spec: crate::jit::Spec,
}

impl JitKey {
    // TRLC-LINKS: REQ-SIM-002
    /// Compiled code `c` serves this entry: same body, loop kind, end, SIMD, memory layout,
    /// stalls and saturation and rounding mode, and no register guarded that is not guarded now.
    fn fits(&self, c: &crate::jit::Compiled) -> bool {
        let s = &self.spec;
        let same = (c.n, c.end, c.simd, c.chip, c.tag) == (self.n, s.end, s.simd, s.chip, self.tag);
        let mode = c.mode.alusat == s.mode.alusat && c.mode.rnd == s.mode.rnd;
        same && c.lce == s.lce && mode && c.guards & !s.guards == 0
    }
}

/// How compiled code ended: at body position `j`, in SIMD or not, with MODE2 `m2`.
#[derive(Clone, Copy, Debug)]
struct JitEnd {
    j: usize,
    simd: bool,
    m2: u32,
}

// TRLC-LINKS: REQ-SIM-002
/// Every move of a body goes through a guarded index register.
fn all_guarded(body: &[Uop], guards: u16) -> bool {
    body.iter().all(|u| match u.shape {
        Shape::Moves(mv) => mv.iter().flatten().all(|m| guards >> m.i & 1 != 0),
        _ => true,
    })
}

// TRLC-LINKS: REQ-SIM-002
/// The steady-state cycle cost of each instruction of a loop body (its stall after the two
/// instructions before it, wrapping round, and its static conflict stalls).
fn jit_costs(body: &[Uop], pm_extra: &[u32]) -> Vec<u32> {
    let n = body.len();
    (0..n)
        .map(|k| {
            let p = &body[(k + n - 1) % n];
            let pp = &body[(k + 2 * n - 2) % n];
            1 + stall(p.prev, [p.dw, pp.dw], &body[k]) + pm_extra[k]
        })
        .collect()
}

// TRLC-LINKS: REQ-SIM-002
/// The ASTAT/CURLCNTR ring entry (PEx, PEy) of instruction `q` of a run of a body of `n`.
fn ring_entry(ctx: &crate::jit::Ctx, n: usize, q: u64) -> (u64, u64) {
    if n >= 4 {
        let k = (q % n as u64) as usize;
        (ctx.ringp[k], ctx.ringpy[k])
    } else {
        let k = (q & 3) as usize;
        (ctx.ring[k], ctx.ringy[k])
    }
}

// TRLC-LINKS: REQ-SIM-002
/// The modifier of a fast move.
fn move_md(m: &FMove, d: &crate::core::Dag) -> u32 {
    if m.m == 0xFF {
        m.imm.cast_unsigned()
    } else {
        d.m[m.m as usize]
    }
}

/// The use of the index registers in a loop body: post-modify accesses (`cand`), other
/// accesses or MODIFY into another register (`bad`), stores (`written`) and the modifiers
/// summed per iteration (`step`).
#[derive(Default)]
struct GuardScan {
    cand: u16,
    bad: u16,
    written: u16,
    step: [u64; 16],
    /// MODIFY of the register itself: circular when L != 0, whatever CBUFEN says
    modified: u16,
}

impl GuardScan {
    // TRLC-LINKS: REQ-SIM-002
    fn add(&mut self, u: &Uop, d: &crate::core::Dag) {
        match u.shape {
            Shape::Moves(mv) => mv
                .iter()
                .flatten()
                .for_each(|m| self.add_move(m, move_md(m, d))),
            Shape::Modify { is, id, m, imm } => {
                self.add_modify((is, id), m.map_or(imm.cast_unsigned(), |m| d.m[m as usize]))
            }
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    fn add_move(&mut self, m: &FMove, md: u32) {
        if m.post {
            self.cand |= 1 << m.i;
            self.step[m.i as usize] += (md as i32).unsigned_abs() as u64;
        } else {
            self.bad |= 1 << m.i;
        }
        if m.write {
            self.written |= 1 << m.i;
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    fn add_modify(&mut self, (is, id): (u8, u8), md: u32) {
        if is != id {
            self.bad |= 1 << id;
        } else {
            self.step[is as usize] += (md as i32).unsigned_abs() as u64;
            self.modified |= 1 << is;
        }
    }
}

/// A candidate guarded register `r` of a loop body, with the body's register use, the
/// iterations left (counter loops), SIMD and circular buffering.
struct GuardReg<'a> {
    r: u8,
    scan: &'a GuardScan,
    body: &'a [Uop],
    iters: Option<u64>,
    simd: bool,
    cbuf: bool,
}

// TRLC-LINKS: REQ-SIM-002
/// Linear: within I +- (steps per iteration x remaining iterations); counter loops only (the
/// JIT runs at most count - 1 iterations).
fn linear_range(req: &GuardReg, i: u32) -> Option<(u32, u32)> {
    let n = req.iters?;
    let span = req.scan.step[req.r as usize].checked_mul(n)?;
    let lo = (i as u64).checked_sub(span)?;
    let hi = (i as u64).checked_add(span)?;
    u32::try_from(hi).is_ok().then_some((lo as u32, hi as u32))
}

// TRLC-LINKS: REQ-SIM-002
/// Every single step of register `req.r` in the body is below `l`.
fn steps_below(req: &GuardReg, d: &crate::core::Dag, l: u32) -> bool {
    let small = |md: u32| (md as i32).unsigned_abs() < l;
    req.body.iter().all(|u| match u.shape {
        Shape::Moves(mv) => mv
            .iter()
            .flatten()
            .filter(|m| m.i == req.r)
            .all(|m| small(move_md(m, d))),
        Shape::Modify { is, m, imm, .. } if is == req.r => {
            small(m.map_or(imm.cast_unsigned(), |m| d.m[m as usize]))
        }
        _ => true,
    })
}

/// The state of a block run (`Sharc::run_ops`): what it started with (compute mode, circular
/// buffering, SIMD, IMDW per block, latched interrupts, code generation, the block's start,
/// external code, the JIT given up), its budget, the innermost loop end, the condition
/// snapshot, the cycles used, the position in the block, instructions done, the hazard
/// source and DAG writes of the last two instructions, the next PC, a backward jump taken,
/// and the delay slots still to run with their target (`Core::delay`; none at entry).
struct BlockRun {
    mode: crate::alu::Mode,
    cbuf: bool,
    simd: bool,
    imdw: u8,
    /// Processor whose SRAM bounds govern `nw_ok`.
    chip: sharc_chip::Chip,
    irptl0: u32,
    lirptl0: u32,
    gen0: u64,
    /// The external memory's code generation when its code was decoded.
    xgen0: Option<u64>,
    /// The code of the innermost loop: a store to it takes the general path, which knows what
    /// the pipeline has fetched (`Sharc::loop_fetches`).
    lcode: Option<mem::CodeSpan>,
    pc0: u32,
    xcode: bool,
    no_jit: bool,
    budget: u64,
    lend: u32,
    snap: CondSnap,
    acc: u64,
    n: usize,
    done: u64,
    p_prev: PrevInsn,
    p_w0: [u16; 4],
    p_w1: [u16; 4],
    next: u32,
    back_jump: bool,
    /// An instruction accessed external memory.
    ext: bool,
    slots: u8,
    dtarget: u32,
}

impl BlockRun {
    // TRLC-LINKS: REQ-SIM-002
    /// RAM normal-word address not in an IMDW block.
    fn nw_ok(&self, a: u32) -> bool {
        match InternalMem::nw32_for(a, self.chip) {
            Some((b, _)) => self.imdw >> b & 1 == 0,
            None => false,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// External data (DDR2): 32-bit accesses in SISD (`Core::width_for`), timed through
    /// `SharcBus::ext_wait` as in `Core::mem_read`/`mem_write`.
    fn ext_ok(&self, a: u32) -> bool {
        !self.simd && mem::space(a) == Space::Ext
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A data-register access at `a` (and PEy's at `a + 1` in SIMD) the block tier serves.
    fn data_ok(&self, a: u32) -> bool {
        let y_ok = !self.simd || self.nw_ok(a.wrapping_add(1));
        (self.nw_ok(a) && y_ok) || self.ext_ok(a)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Whether an `XMove` of `reg` in SIMD also accesses `addr + 1` in PEy.
    #[inline]
    fn xmove_has_y(simd: bool, reg: Ureg, write: bool) -> bool {
        if !simd {
            return false;
        }
        reg.is_dreg() || (write && reg.is_dag())
    }

    // TRLC-LINKS: REQ-SIM-002
    /// An `XMove` access of `reg` at `a` the block tier serves.
    fn xmove_ok(&self, a: u32, reg: Ureg, write: bool) -> bool {
        if self.simd && reg == Ureg::PC {
            return false;
        }
        if self.ext_ok(a) {
            return true;
        }
        let has_y = Self::xmove_has_y(self.simd, reg, write);
        self.nw_ok(a) && (!has_y || self.nw_ok(a.wrapping_add(1)))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Count the delay slots down past an instruction; the delayed target after the second
    /// slot.
    fn tick_slots(&mut self) -> Option<u32> {
        match self.slots {
            3 => self.slots = 2,
            2 => self.slots = 1,
            1 => {
                self.slots = 0;
                return Some(self.dtarget);
            }
            _ => {}
        }
        None
    }
}

/// One instruction of a block run: the micro-op, its cycles so far, its condition in PEx and
/// PEy, the run's mode, SIMD, circular buffering, cycles into the block and hazard source,
/// and what it did: a jump taken, a delayed jump's target, an external data access, the
/// collected loads (register, PEx value, PEy value, set) and post-modifies (register, value,
/// set), and whether it leaves the block's straight run (by a jump).
struct UopRun<'a> {
    u: &'a Uop,
    c: u32,
    ex: bool,
    ey: bool,
    mode: crate::alu::Mode,
    simd: bool,
    cbuf: bool,
    acc: u64,
    p_prev: PrevInsn,
    taken: Option<u32>,
    delayed: Option<u32>,
    ext_data: bool,
    loads: [(u8, u64, u64, bool); 2],
    upd: [(u8, u32, bool); 2],
    leave: bool,
    by_jump: bool,
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-010
/// The stall of the instruction at `r.n`: the block's static one, unless the instruction
/// before was conditional (it depends on whether that executed) or is not in the block.
fn block_stall(r: &BlockRun, ops: &[Uop]) -> u32 {
    let u = &ops[r.n];
    if r.n >= 2 && !ops[r.n - 1].cond {
        u.scost
    } else {
        stall(r.p_prev, [r.p_w0, r.p_w1], u)
    }
}

/// How a block run goes on after an instruction.
enum After {
    Go,
    /// The loop returns to the block's start: run it again in place.
    Again,
    Stop,
}

/// A data move of the block tier at address `a` (modifier `md`), move `k` of its instruction.
#[derive(Clone, Copy)]
struct FAccess {
    k: usize,
    m: FMove,
    a: u32,
    md: u32,
}

/// An `XMove` access: a store or load of `reg` at `a`.
#[derive(Clone, Copy)]
struct XMoveAt {
    write: bool,
    a: u32,
    reg: Ureg,
}

/// An external data access of the block tier at `addr`, `acc` cycles into the block.
#[derive(Clone, Copy)]
struct ExtAt {
    addr: u32,
    acc: u64,
}

/// How a block run ended.
pub(crate) struct Ran {
    /// Cycles used.
    pub cycles: u64,
    /// Instructions executed (0: the first instruction needs the general path).
    pub insns: u64,
    /// The block ended with a taken backward jump (poll-loop detection at its target).
    pub back_jump: bool,
    /// The block accessed external memory (code or data).
    pub ext: bool,
}

impl Sharc {
    // TRLC-LINKS: REQ-SIM-002
    /// The valid block starting at `pc`, building it if needed. `None` when the instruction at
    /// `pc` is not a fast shape (or `pc` is not internal ISA code).
    pub(super) fn block(&mut self, pc: u32) -> Option<usize> {
        let k = (pc as usize) & (BCACHE - 1);
        if let Some(r) = self.cached_block(k, pc) {
            return r;
        }
        let b = self.build(pc);
        let ok = !b.ops.is_empty();
        self.blocks[k] = Some(Box::new(b));
        ok.then_some(k)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The block for `pc` in cache slot `k` if it is still valid (`Some(None)`: valid but
    /// empty); None when it must be built.
    fn cached_block(&mut self, k: usize, pc: u32) -> Option<Option<usize>> {
        let gen = self.side.mem.gen();
        let b = self.blocks[k].as_ref().filter(|b| b.pc == pc)?;
        // the external memory is asked for its generation only for its own code
        let xgen = b.xgen.and_then(|_| self.ext_code_gen());
        let current = if b.xgen.is_some() {
            b.xgen == xgen
        } else {
            b.gen == gen
        };
        if current {
            return Some((!b.ops.is_empty()).then_some(k));
        }
        if !self.block_unchanged(k) {
            return None;
        }
        let b = self.blocks[k].as_mut().expect("block");
        b.gen = gen;
        if b.xgen.is_some() {
            b.xgen = xgen;
        }
        Some(Some(k))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A code page of block `k` changed: it is still valid if every word is unchanged, and so
    /// is what the PM-bus conflicts depend on (the size of n+1 and the word at n+2, which may
    /// lie past the block).
    fn block_unchanged(&mut self, k: usize) -> bool {
        type Pm = Option<(u32, u32, u64)>;
        let Some(b) = &self.blocks[k] else {
            return false;
        };
        let ops: Vec<(u32, u64, Pm)> = b
            .ops
            .iter()
            .map(|u| {
                let n2 = (u.pm || u.fb.is_some()).then_some((u.size, u.n2, u.n2w));
                (u.pc, u.word, n2)
            })
            .collect();
        !ops.is_empty()
            && ops.iter().all(|&(p, w, pm)| {
                self.code_word(p).map(|x| x.0) == Some(w)
                    && pm.is_none_or(|(size, n2, n2w)| {
                        let mut nb = mem::NullBus;
                        self.n_plus_2(super::InsnAt { pc: p, size }, &mut nb) == (n2, n2w)
                    })
            })
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The instruction word at `pc` without timing or side effects: internal ISA or VISA, or
    /// external code when the device tracks code writes. (word, VISA).
    pub(super) fn code_word(&mut self, pc: u32) -> Option<(u64, bool)> {
        match mem::space(pc) {
            Space::Nw => self.side.mem.read48(pc).ok().map(|w| (w, false)),
            Space::Sw if self.chip().spec().isa.has_visa => {
                let m = &self.side.mem;
                let first = m.read(pc, mem::Width::W16).ok()?;
                let p1 = m.read(pc + 1, mem::Width::W16).unwrap_or(0);
                let p2 = m.read(pc + 2, mem::Width::W16).unwrap_or(0);
                Some((first << 32 | p1 << 16 | p2, true))
            }
            Space::Ext if pc < self.chip().spec().mem.ext_fetch_limit => {
                let visa = self.ext_is_visa(pc);
                let e = self.side.ext.as_mut()?;
                e.code_gen()?;
                e.fetch(pc, visa).map(|w| (w, visa))
            }
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Track writes to the code of `u` (its memory starts a new generation when written).
    fn mark(&mut self, u: &Uop, visa: bool) {
        match mem::space(u.pc) {
            Space::Nw => {
                if let Some((b, s, _)) = self.side.mem.locate_ram(u.pc, mem::Width::W48) {
                    self.side.mem.mark_code(b, s, 3);
                }
            }
            Space::Sw => {
                let o = u.pc - 0x10_0000;
                let s = (o & 0x3_FFFF) as usize;
                let n = (u.size as usize).min(BLOCK_SHORTS - s);
                self.side.mem.mark_code((o >> 18) as usize, s, n);
            }
            _ => {
                if let Some(e) = self.side.ext.as_mut() {
                    e.mark_code(u.pc, visa, u.size);
                }
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    fn build(&mut self, pc: u32) -> Block {
        let space = mem::space(pc);
        let mut bs = Building {
            ops: Vec::new(),
            p: pc,
            space,
            visa0: false,
            slots: 0,
        };
        while self.build_more(&bs) && self.build_one(&mut bs) {}
        let ext = space == Space::Ext;
        for u in &bs.ops {
            self.mark(u, bs.visa0);
        }
        Block {
            pc,
            gen: self.side.mem.gen(),
            xgen: if ext { self.ext_code_gen() } else { None },
            ops: bs.ops,
            jit: None,
            hits: 0,
            compiles: 0,
            work: 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Room for another instruction at `bs.p`: in the block's space and not at a breakpoint
    /// (except the first).
    fn build_more(&self, bs: &Building) -> bool {
        let room = bs.ops.len() < MAX_OPS && mem::space(bs.p) == bs.space;
        room && (bs.ops.is_empty() || !self.breakpoints.contains(&bs.p))
    }

    // TRLC-LINKS: REQ-SIM-009
    /// The shape of `insn`; the general one if `Sharc::same_word` has to see its accesses.
    fn shape_of(&self, insn: &Insn) -> Shape {
        let both = insn.mv.iter().all(Option::is_some);
        let stores = insn.mv.iter().flatten().any(|m| m.write);
        if self.same_word.is_some() && both && stores {
            return Shape::General;
        }
        classify(insn)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Add the instruction at `bs.p` to the block being built; false when the block ends
    /// (before it, or after it: a jump, the second delay slot, the PC wrap).
    fn build_one(&mut self, bs: &mut Building) -> bool {
        let Some((word, visa)) = self.code_word(bs.p) else {
            return false;
        };
        bs.visa0 = visa;
        let Some(insn) = self.decode(word, visa) else {
            return false;
        };
        let shape = self.shape_of(&insn);
        // a branch in a delay slot changes the pending target: general path
        if shape == Shape::General || (bs.slots > 0 && is_jump(shape)) {
            return false;
        }
        let size = if visa { insn.size() as u32 } else { 1 };
        let u = self.new_uop(
            bs,
            Predecoded {
                word,
                insn,
                shape,
                size,
            },
        );
        let was_slot = bs.next_slots(shape);
        bs.ops.push(u);
        bs.p += size;
        // the PC wraps at 24 bits: a block never spans the wrap
        bs.p <= 0xFF_FFFF && !block_ends(shape, was_slot, bs.slots)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The micro-op of instruction `d` at `bs.p`, with its PM/DM-bus fetch conflicts and its
    /// stall after the block's previous two instructions.
    fn new_uop(&mut self, bs: &Building, d: Predecoded) -> Uop {
        let Predecoded {
            word,
            insn,
            shape,
            size,
        } = d;
        let mut u = Uop {
            pc: bs.p,
            size,
            word,
            insn,
            shape,
            info: compute_info(&insn.op),
            scost: 0,
            prev: PrevInsn::default(),
            dw: dw_of(shape),
            cond: !insn.cond.is_true(),
            pm: false,
            n2: 0,
            n2w: 0,
            fb: None,
        };
        let pm = insn.mv.iter().flatten().any(|m| m.pm);
        let dm = insn.mv.iter().flatten().any(|m| !m.pm);
        if bs.space != Space::Ext && (pm || dm) {
            let mut nb = mem::NullBus;
            let (n2, w) = self.n_plus_2(super::InsnAt { pc: bs.p, size }, &mut nb);
            (u.pm, u.n2, u.n2w) = (pm, n2, w);
            u.fb = if dm { mem_block(n2) } else { None };
        }
        u.prev = prev_of(&u);
        let n = bs.ops.len();
        if n >= 2 {
            u.scost = stall(bs.ops[n - 1].prev, [bs.ops[n - 1].dw, bs.ops[n - 2].dw], &u);
        }
        u
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Run the compiled loop body of block `k` if the core is at the top of a qualifying loop in
    /// its steady state (compiling it once it has been seen often enough). `Ran::insns == 0`:
    /// nothing ran. Precondition as for `run_block`.
    pub(super) fn run_jit(&mut self, k: usize, budget: u64) -> Ran {
        let none = Ran {
            cycles: 0,
            insns: 0,
            back_jump: false,
            ext: false,
        };
        let Some(l) = self.core.loop_top() else {
            return none;
        };
        let lce = l.term() == sharc_isa::Cond::LCE.0;
        let counted_or_forever = lce || l.term() == sharc_isa::Cond::TRUE.0;
        let last_pass = lce && l.count <= 1;
        if !counted_or_forever || last_pass {
            return none;
        }
        let pc = self.core.pc;
        if self.core.pcstk_top() & 0xFF_FFFF != pc {
            return none;
        }
        if self.blocks[k].as_ref().is_some_and(|b| b.xgen.is_some()) {
            // external code: every fetch is timed by the bus (blocks only)
            return none;
        }
        let mut blk = self.blocks[k].take().expect("block");
        let req = JitRun {
            end: l.end(),
            lce,
            budget,
        };
        let r = self.jit_body(&mut blk, req);
        self.blocks[k] = Some(blk);
        r.unwrap_or(none)
    }

    // TRLC-LINKS: REQ-SIM-002
    fn jit_body(&mut self, blk: &mut Block, req: JitRun) -> Option<Ran> {
        let n = blk.ops.iter().position(|u| u.pc == req.end)? + 1;
        // steady state: the previous instructions are the body's own
        if !self.jit_steady(&blk.ops[..n]) {
            return None;
        }
        let mode = self.mode();
        let iters = req
            .lce
            .then(|| self.core.loop_top().map_or(0, |l| l.count as u64));
        let simd = self.core.eff_mode1() & M1::PEYEN != 0;
        let (guards, ibase) = self.buffer_guards(&blk.ops[..n], iters, simd);
        // after a recompile for different guards, compile without guards (valid for any
        // entry) instead of alternating between variants
        let guards = if blk.compiles >= 2 { 0 } else { guards };
        // PM-bus conflicts with the fetch of n+2 (PGR 4-80): static per instruction while the
        // cache does not change (disabled, frozen, or every fetch already cached)
        let m2 = self.core.eff_mode2();
        let mut pm_extra = self.pm_extras(&blk.ops[..n], m2)?;
        let fb_hits = self.fb_extras(&blk.ops[..n], guards, &mut pm_extra)?;
        let tag = pm_extra
            .iter()
            .fold(0u64, |h, &x| h.wrapping_mul(3).wrapping_add(x as u64));
        // SIMD bodies need every move through a guarded register (PEy's word at I+1)
        if simd && !all_guarded(&blk.ops[..n], guards) {
            return None;
        }
        let spec = crate::jit::Spec {
            lce: req.lce,
            end: req.end,
            mode,
            guards,
            simd,
            chip: self.side.mem.chip,
        };
        let key = JitKey { n, tag, spec };
        if blk.jit.as_ref().is_some_and(|c| !key.fits(c)) {
            blk.jit = None;
        }
        if blk.jit.is_none() {
            self.jit_compile(blk, &key, &pm_extra)?;
        }
        let code = blk.jit.as_ref()?;
        let mut ctx = self.jit_ctx(req.budget, ibase);
        // SAFETY: the pointers are to this core's live state, which nothing else touches during
        // the call; `code` belongs to `blk`, which outlives the call.
        let j = unsafe { code.call(&mut ctx) } as usize;
        let body = &blk.ops[..n];
        self.count_jit_fb(body, &fb_hits, ctx.ringn);
        debug_assert_eq!(ctx.ringn % n as u64, j as u64);
        Some(self.jit_after(body, &ctx, JitEnd { j, simd, m2 }))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The core is in the steady state of the loop body: the previous instructions are the
    /// body's own.
    fn jit_steady(&self, body: &[Uop]) -> bool {
        let n = body.len();
        let last = &body[n - 1];
        let before = if n >= 2 { body[n - 2].dw } else { last.dw };
        self.core.prev == last.prev && self.core.dag_written == [last.dw, before]
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The static PM-bus conflict stall of each instruction (None: a cache miss would fill the
    /// cache, so the block tier runs this entry).
    fn pm_extras(&self, body: &[Uop], m2: u32) -> Option<Vec<u32>> {
        let mut pm_extra = vec![0u32; body.len()];
        for (k, u) in body.iter().enumerate().filter(|(_, u)| u.pm) {
            pm_extra[k] = self.pm_static(u.n2, m2)?;
        }
        Some(pm_extra)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The PM-bus conflict stall with the fetch of `n2` while the cache does not change.
    fn pm_static(&self, n2: u32, m2: u32) -> Option<u32> {
        if m2 & M2::CADIS != 0 {
            Some(1)
        } else if self.core.icache.contains(n2) {
            Some(0)
        } else if m2 & M2::CAFRZ != 0 {
            Some(1)
        } else {
            None
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// DM accesses to the block code is fetched from (`Sharc::fetch_block_conflict`): static
    /// for a guarded register (its buffer stays in one block for the call), else the block
    /// tier runs this entry (None). Adds them to `pm_extra`; the instructions, once per
    /// conflicting access.
    fn fb_extras(&self, body: &[Uop], guards: u16, pm_extra: &mut [u32]) -> Option<Vec<usize>> {
        let mut fb_hits: Vec<usize> = Vec::new();
        for (k, u) in body.iter().enumerate() {
            let (Some(fb), Shape::Moves(mv)) = (u.fb, u.shape) else {
                continue;
            };
            let hits = self.fb_conflicts(&mv, fb, guards)?;
            pm_extra[k] += hits;
            fb_hits.extend(std::iter::repeat_n(k, hits as usize));
        }
        Some(fb_hits)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The DM moves of `mv` through an index register pointing into block `fb` (None: one
    /// through an unguarded register).
    fn fb_conflicts(&self, mv: &[Option<FMove>; 2], fb: u32, guards: u16) -> Option<u32> {
        let mut hits = 0;
        for m in mv.iter().flatten().filter(|m| m.dm) {
            if guards >> m.i & 1 == 0 {
                return None;
            }
            hits += u32::from(mem_block(self.core.dag.i[m.i as usize]) == Some(fb));
        }
        Some(hits)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Count a loop body for JIT promotion and compile it when due; None when it is not (yet)
    /// compiled.
    fn jit_compile(&mut self, b: &mut Block, key: &JitKey, pm_extra: &[u32]) -> Option<()> {
        if !self.jit_promote(b, key.n) {
            return None;
        }
        let body = &b.ops[..key.n];
        let cost = jit_costs(body, pm_extra);
        if self.jitc.is_none() {
            self.jitc = crate::jit::Jit::new().map(Box::new);
        }
        let c = self
            .jitc
            .as_mut()?
            .compile(body, &cost, key.spec)
            .map(|mut c| {
                c.tag = key.tag;
                c
            });
        if c.is_none() {
            b.hits = u32::MAX;
        }
        b.jit = c;
        Some(())
    }

    // TRLC-LINKS: REQ-SIM-002
    /// One more qualifying entry of the loop at block `b`: whether to compile its body of `n`
    /// instructions now (never again after a failure, an unsupported body or six compiles).
    fn jit_promote(&self, b: &mut Block, n: usize) -> bool {
        if b.hits == u32::MAX {
            return false;
        }
        b.hits += 1;
        if b.hits < JIT_PROMOTE || b.work < self.jit_promote_work {
            return false;
        }
        if !b.ops[..n].iter().all(crate::jit::supported) || b.compiles >= 6 {
            b.hits = u32::MAX;
            return false;
        }
        b.compiles += 1;
        true
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The context of a call of compiled code: the core's state, internal memory, the cycle
    /// budget and the guarded registers' host bases.
    fn jit_ctx(&mut self, budget: u64, ibase: [u64; 16]) -> crate::jit::Ctx {
        let lsp = self.core.lsp;
        let (mem, bitmap) = self.side.mem.raw();
        let imdw = (0..4u32).fold(0, |m, b| {
            m | u32::from(self.core.imdw(0x8_0000 + (b << 17))) << b
        });
        crate::jit::Ctx {
            pe: &raw mut self.core.pe[0],
            dag: &raw mut self.core.dag,
            count: &raw mut self.core.loops[lsp - 1].count,
            mem,
            code: bitmap,
            mode: self.mode(),
            imdw,
            cbuf: (self.core.eff_mode1() & M1::CBUFEN != 0) as u32,
            budget: budget.min(1 << 62),
            acc: 0,
            ring: [0; 4],
            ringn: 0,
            last: 0,
            ringp: [0; 64],
            ringy: [0; 4],
            ringpy: [0; 64],
            ibase,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Count the fetch-block stalls of the `total` instructions compiled code ran: the body
    /// runs from position 0, so position k ran total / n times, once more if k < total % n.
    fn count_jit_fb(&mut self, body: &[Uop], fb_hits: &[usize], total: u64) {
        let n = body.len() as u64;
        for &k in fb_hits {
            let runs = total / n + u64::from((k as u64) < total % n);
            self.count_fb_stall(body[k].pc, runs);
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Bookkeeping as after the `ctx.ringn` interpreted instructions compiled code ran.
    fn jit_after(&mut self, body: &[Uop], ctx: &crate::jit::Ctx, end: JitEnd) -> Ran {
        let total = ctx.ringn;
        if total == 0 {
            return Ran {
                cycles: 0,
                insns: 0,
                back_jump: false,
                ext: false,
            };
        }
        self.jit_state(body, total, end.j);
        self.jit_hist(body.len(), ctx, end.simd);
        // the cache hits of the PM conflicts update the LRU bits: replay the last pass
        if end.m2 & M2::CADIS == 0 {
            self.replay_pm_lookups(body, total);
        }
        self.stats.jit += total;
        self.side.last_step_cycles = self.side.cycles + ctx.last;
        Ran {
            cycles: ctx.acc,
            insns: total,
            back_jump: false,
            ext: false,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The hazard source, DAG writes, PC and instruction count after `total` instructions of
    /// the body that stopped at position `j`.
    fn jit_state(&mut self, body: &[Uop], total: u64, j: usize) {
        let n = body.len() as u64;
        let at = |q: u64| &body[(q % n) as usize];
        let lastx = at(total - 1);
        let prevx = if total >= 2 {
            at(total - 2).dw
        } else {
            self.core.dag_written[0]
        };
        self.core.prev = lastx.prev;
        self.core.dag_written = [lastx.dw, prevx];
        self.core.pc = body[j % body.len()].pc;
        self.core.insns += total;
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The condition history: the last min(total, 4) entries from the ring of a body of `n`
    /// instructions.
    fn jit_hist(&mut self, n: usize, ctx: &crate::jit::Ctx, simd: bool) {
        let total = ctx.ringn;
        let fixed = self.snap_fixed();
        let sf = self.core.pe[0].astat_read() & crate::regs::astat::SF;
        let ay = self.core.pe[1].astat_read();
        let sfy = ay & crate::regs::astat::SF;
        let m = total.min(4);
        for q in total - m..total {
            let (e, ey) = ring_entry(ctx, n, q);
            let ay = if simd {
                (ey as u32 & !crate::regs::astat::SF) | sfy
            } else {
                ay
            };
            let h = &mut self.core.hist;
            h[3] = h[2];
            h[2] = h[1];
            h[1] = h[0];
            h[0] = CondSnap {
                astat: [(e as u32 & !crate::regs::astat::SF) | sf, ay],
                flags: fixed.flags,
                curlcntr: (e >> 32) as u32,
            };
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Look up the n+2 fetch of the PM conflicts of the last pass in the cache.
    fn replay_pm_lookups(&mut self, body: &[Uop], total: u64) {
        let n = body.len() as u64;
        for q in total.saturating_sub(n)..total {
            let u = &body[(q % n) as usize];
            if u.pm {
                self.core.icache.lookup(u.n2);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Index registers whose accesses in `body` provably stay inside one RAM circular buffer
    /// for the whole call, and the host base address for each (location of I = base + 4*I).
    /// Such a register: circular buffering on, L != 0, I in [B, B+L); every access through it
    /// post-modifies by |M| < L (so the update wraps at most once and stays in the buffer);
    /// MODIFY only on itself with |M| < L; the buffer is normal-word RAM in one block without
    /// IMDW and, if written, without predecoded code. The compiled code then skips the address
    /// checks for those accesses.
    fn buffer_guards(&mut self, body: &[Uop], iters: Option<u64>, simd: bool) -> (u16, [u64; 16]) {
        let mut ibase = [0u64; 16];
        let cbuf = self.core.eff_mode1() & M1::CBUFEN != 0;
        // per index register: post-modify accesses only, |modifier| summed per iteration
        let mut scan = GuardScan::default();
        for u in body {
            scan.add(u, &self.core.dag);
        }
        let mut g = scan.cand & !scan.bad;
        let (mem, _) = self.side.mem.raw();
        let cand = g;
        for r in (0..16u8).filter(|r| cand >> r & 1 != 0) {
            let req = GuardReg {
                r,
                scan: &scan,
                body,
                iters,
                simd,
                cbuf,
            };
            match self.guard_range(&req) {
                Some((lo, _)) => {
                    let k = ((lo - 0x8_0000) >> 17) as u64;
                    ibase[r as usize] =
                        (mem[k as usize] as u64).wrapping_sub(4 * (0x8_0000 + (k << 17)));
                }
                None => g &= !(1 << r),
            }
        }
        (g, ibase)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The address range register `req.r` can reach during the call, if it is guarded: one
    /// block of normal-word RAM without IMDW and, if written, without predecoded code.
    fn guard_range(&self, req: &GuardReg) -> Option<(u32, u32)> {
        let ru = req.r as usize;
        let l = self.core.dag.l[ru];
        let range = if l != 0 && req.cbuf {
            self.circular_range(req)
        } else if l != 0 && req.scan.modified >> req.r & 1 != 0 {
            // linear accesses, but MODIFY wraps
            None
        } else {
            linear_range(req, self.core.dag.i[ru])
        };
        // SIMD: PEy accesses the next word too
        let (lo, hi) = range?;
        let hi = if req.simd { hi.checked_add(1)? } else { hi };
        let (Some((k0, s0)), Some((k1, s1))) =
            (self.side.mem.nw32_ram(lo), self.side.mem.nw32_ram(hi))
        else {
            return None;
        };
        let written = req.scan.written >> req.r & 1 != 0;
        let code_ok = !written || !self.side.mem.any_code(k0, s0, s1 + 2);
        (k0 == k1 && !self.core.imdw(lo) && code_ok).then_some((lo, hi))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A circular buffer register stays in [B, B+L) if it starts there and every step is < L.
    fn circular_range(&self, req: &GuardReg) -> Option<(u32, u32)> {
        let ru = req.r as usize;
        let d = &self.core.dag;
        let (i, b, l) = (d.i[ru], d.b[ru], d.l[ru]);
        // a sum >= L may still be single steps < L: check them one by one
        let each_small = req.scan.step[ru] < l as u64 || steps_below(req, d, l);
        let last = b.wrapping_add(l - 1);
        let inside = i >= b && i <= last && last >= b;
        (each_small && inside).then_some((b, last))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Execute the block in cache slot `k` from its start, for at most about `budget` cycles.
    /// Precondition: `quiet()`, no breakpoints, and `mode1 & MODE1_SLOW == 0`.
    pub(super) fn run_block(&mut self, k: usize, budget: u64, bus: &mut dyn mem::SharcBus) -> Ran {
        let mut blk = self.blocks[k].take().expect("block");
        let r = self.run_ops(&blk, budget, bus);
        blk.work += r.insns;
        self.blocks[k] = Some(blk);
        r
    }

    // TRLC-LINKS: REQ-SIM-002
    fn run_ops(&mut self, blk: &Block, budget: u64, bus: &mut dyn mem::SharcBus) -> Ran {
        let ops = &blk.ops;
        let mut r = self.block_run(blk, budget);
        while r.n < ops.len() {
            let u = &ops[r.n];
            // run-time preconditions, before any change for this instruction
            if !self.uop_ready(&r, u) {
                break;
            }
            let Some(mut x) = self.uop_start(&r, ops, bus) else {
                break;
            };
            self.uop_exec(&mut x, bus);
            match self.uop_finish(&mut r, x, bus) {
                After::Stop => break,
                // the loop returns to this block's start: run it again in place
                After::Again => r.n = 0,
                After::Go => {}
            }
        }
        self.block_exit(&r)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The state a block run starts with.
    fn block_run(&self, blk: &Block, budget: u64) -> BlockRun {
        let m1 = self.core.eff_mode1();
        // SYSCTL.IMDW per block: no effect latency in a quiet run, which cannot change it
        debug_assert!(self.core.latent.is_empty());
        let imdw = ((self.core.sysctl / SC::IMDW0) & 0xF).to_le_bytes()[0];
        BlockRun {
            mode: self.mode(),
            cbuf: m1 & M1::CBUFEN != 0,
            // SIMD (PGR 2-19..2-24): computes run on both PEs; a data-register move also
            // moves the complementary register (Sn) at the next normal-word address
            simd: m1 & M1::PEYEN != 0,
            imdw,
            chip: self.side.mem.chip,
            irptl0: self.core.irptl,
            lirptl0: self.core.lirptl,
            // an external block does not depend on the internal memory's code
            gen0: if blk.xgen.is_some() {
                self.side.mem.gen()
            } else {
                blk.gen
            },
            xgen0: blk.xgen,
            lcode: self.loop_code(),
            pc0: blk.pc,
            xcode: blk.xgen.is_some(),
            no_jit: blk.hits == u32::MAX,
            budget,
            lend: self.core.loop_top().map_or(u32::MAX, |l| l.end()),
            snap: self.snap_fixed(),
            acc: 0,
            n: 0,
            done: 0,
            p_prev: self.core.prev,
            p_w0: self.core.dag_written[0],
            p_w1: self.core.dag_written[1],
            next: blk.pc,
            back_jump: false,
            ext: false,
            slots: 0,
            dtarget: 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The run-time preconditions of `u`: its data accesses are RAM normal-word (not writing
    /// a tracked code page, which falls back to the general path for self-modifying code) or
    /// (SISD) external 32-bit accesses, and a jump does not leave the loop body.
    fn uop_ready(&self, r: &BlockRun, u: &Uop) -> bool {
        match u.shape {
            Shape::Moves(mv) => mv.iter().flatten().all(|m| self.fmove_ready(r, m)),
            Shape::Jump(t) | Shape::JumpDb { t, cj: false } => {
                r.lend == u32::MAX || !self.leaves_loop(u.pc, self.target(u.pc, t))
            }
            Shape::XMove { addr, reg, write } => self.xmove_ready(r, (addr, reg, write)),
            Shape::Rframe => r.nw_ok(self.core.dag.i[6]),
            Shape::Clock { .. } => !r.simd,
            _ => true,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    fn fmove_ready(&self, r: &BlockRun, m: &FMove) -> bool {
        let i = self.core.dag.i[m.i as usize];
        let a = if m.post {
            i
        } else {
            i.wrapping_add(self.md(m))
        };
        r.data_ok(a) && (!m.write || !self.write_hits_code(r, a, r.simd))
    }

    // TRLC-LINKS: REQ-SIM-002
    fn xmove_ready(&self, r: &BlockRun, (addr, reg, write): (Addr, Ureg, bool)) -> bool {
        let a = self.xaddr(addr).0;
        let has_y = BlockRun::xmove_has_y(r.simd, reg, write);
        r.xmove_ok(a, reg, write) && (!write || !self.write_hits_code(r, a, has_y))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Whether a normal-word store at `a` (and `a + 1` when `has_y`) hits a tracked code page
    /// of internal RAM, or the code of the loop it is in.
    #[inline]
    fn write_hits_code(&self, r: &BlockRun, a: u32, has_y: bool) -> bool {
        let in_loop = |c: &mem::CodeSpan| c.reached(a, mem::Width::W32, r.chip);
        if r.lcode.as_ref().is_some_and(in_loop) {
            return true;
        }
        self.side.mem.nw32_is_code(a) || (has_y && self.side.mem.nw32_is_code(a.wrapping_add(1)))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Start the instruction at `r.n`: its stall, its per-PE condition, and its fetch. None: a stale cached
    /// word, the general path runs it.
    fn uop_start<'a>(
        &mut self,
        r: &BlockRun,
        ops: &'a [Uop],
        bus: &mut dyn mem::SharcBus,
    ) -> Option<UopRun<'a>> {
        let u = &ops[r.n];
        let c = 1 + block_stall(r, ops);
        // per-PE condition (PGR 4-50): PEx alone in SISD
        let (ex, ey) = if u.cond {
            (
                self.cond(u.insn.cond, 0),
                r.simd && self.cond(u.insn.cond, 1),
            )
        } else {
            (true, r.simd)
        };
        if r.xcode && !self.block_fetch(u, r.acc, bus) {
            return None;
        }
        Some(UopRun {
            u,
            c,
            ex,
            ey,
            mode: r.mode,
            simd: r.simd,
            cbuf: r.cbuf,
            acc: r.acc,
            p_prev: r.p_prev,
            taken: None,
            delayed: None,
            ext_data: false,
            loads: [(0, 0, 0, false); 2],
            upd: [(0, 0, false); 2],
            leave: false,
            by_jump: false,
        })
    }

    // TRLC-LINKS: REQ-SIM-002
    /// External fetch of `u` through the instruction cache (as `fetch`): a hit must return the
    /// block's word (false: a stale cached word, the general path runs it); a miss is timed
    /// at the start of the instruction.
    fn block_fetch(&mut self, u: &Uop, acc: u64, bus: &mut dyn mem::SharcBus) -> bool {
        let caches = self.core.eff_mode2() & (M2::CADIS | M2::EXTCADIS) == 0;
        let fetches = !(caches && self.core.icache.contains(u.pc));
        // the controller refuses the fetch: the general path halts as the reference tier does,
        // without asking again
        let this = Some((u.pc, self.side.cycles + acc));
        if fetches && self.fetch_refused == this {
            return false;
        }
        if fetches && !self.at_cycle(acc, |s| bus.ext_enabled(u.pc, false, &mut s.side)) {
            self.fetch_refused = this;
            return false;
        }
        let Some(miss) = self.block_icache(u) else {
            return false;
        };
        if miss {
            self.time_ext_fetch(u.pc, acc, bus);
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The instruction cache for the external fetch of `u`: Some(true) for a fetch from
    /// external memory (cache off, or a miss, filled unless frozen), Some(false) for a hit,
    /// None for a hit on a word other than the block's.
    fn block_icache(&mut self, u: &Uop) -> Option<bool> {
        let m2 = self.core.eff_mode2();
        if m2 & (M2::CADIS | M2::EXTCADIS) != 0 {
            return Some(true);
        }
        // peek without touching the LRU state until the instruction runs
        let set = (u.pc & 15) as usize;
        let hit = self.core.icache.entry[set]
            .iter()
            .find(|e| e.0 && e.1 == u.pc)
            .map(|e| e.2);
        match hit {
            Some(w) if w == u.word => {
                self.core.icache.lookup(u.pc);
                Some(false)
            }
            Some(_) => None,
            None => {
                if m2 & M2::CAFRZ == 0 {
                    self.core.icache.fill(u.pc, u.word);
                }
                Some(true)
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// External instruction fetch at the start of the instruction, as in `fetch`.
    fn time_ext_fetch(&mut self, pc: u32, acc: u64, bus: &mut dyn mem::SharcBus) {
        let visa = self.ext_is_visa(pc);
        let wt = if visa {
            mem::Width::W16
        } else {
            mem::Width::W48
        };
        let at = self.side.time_of(self.side.cycles + acc);
        self.side.ext_accesses += 1;
        let t = mem::ExtTiming {
            addr: pc,
            k: mem::ExtAccess::Fetch,
            w: wt,
            at,
        };
        self.side.ext_ps = self.at_cycle(acc, |s| bus.ext_wait(t, &mut s.side));
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Run `f`, a call of the bus, with the core's time `acc` cycles into the block, where the
    /// reference tier makes it.
    fn at_cycle<R>(&mut self, acc: u64, f: impl FnOnce(&mut Self) -> R) -> R {
        self.side.cycles += acc;
        let r = f(self);
        self.side.cycles -= acc;
        r
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Execute the instruction. External data accesses follow the fetch's wait; the stalls of
    /// both are charged together at the end of the instruction (as on the general path).
    fn uop_exec(&mut self, x: &mut UopRun, bus: &mut dyn mem::SharcBus) {
        match x.u.shape {
            Shape::Moves(_) => self.fast_moves(x, bus),
            Shape::XMove { .. } => self.fast_xmove(x, bus),
            Shape::LoadImm(..) => self.fast_load_imm(x),
            Shape::Jump(_) | Shape::JumpDb { .. } => self.fast_jump(x),
            Shape::General => unreachable!(),
            _ => self.fast_register(x),
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A compute of the instruction in PEx and/or PEy (`pes`), if it has one.
    fn fast_compute(&mut self, x: &UopRun, pes: (bool, bool)) {
        let op = &x.u.insn.op;
        if *op == Op::None {
            return;
        }
        if pes.0 {
            pe::exec_commit(&mut self.core.pe[0], op, x.mode);
        }
        if pes.1 {
            pe::exec_commit(&mut self.core.pe[1], op, x.mode);
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// NOP, compute only, data register transfer, universal register transfer, MODIFY, RFRAME,
    /// clock read.
    fn fast_register(&mut self, x: &mut UopRun) {
        match x.u.shape {
            Shape::Comp => self.fast_compute(x, (x.ex, x.ey)),
            Shape::Xfer { dst, src } => self.fast_xfer(x, dst, src),
            Shape::Ureg { dst, src } => self.fast_ureg(x, dst, src),
            Shape::Modify { is, id, m, imm } => self.fast_modify(x, (is, id), (m, imm)),
            Shape::Rframe => self.fast_rframe(),
            Shape::Clock { dst } => self.fast_clock(x, dst),
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// `id = MODIFY(is, m or imm)` with an optional compute.
    fn fast_modify(&mut self, x: &UopRun, (is, id): (u8, u8), (m, imm): (Option<u8>, i32)) {
        self.fast_compute(x, (true, x.simd));
        let md = match m {
            Some(m) => self.core.dag.m[m as usize],
            None => imm.cast_unsigned(),
        };
        let v = self.core.dag_update(is as usize, md, true);
        self.core.dag.i[id as usize] = v;
    }

    // TRLC-LINKS: REQ-SIM-002
    /// RFRAME (`exec_rframe`): I7 = I6, I6 = DM(0, I6) (internal memory, checked).
    fn fast_rframe(&mut self) {
        let i6 = self.core.dag.i[6];
        let (b, s) = self.side.mem.nw32_ram(i6).expect("checked");
        self.core.dag.i[7] = i6;
        self.core.dag.i[6] = self.side.mem.rd32(b, s);
    }

    // TRLC-LINKS: REQ-SIM-002, REQ-SIM-010
    /// `Rd = EMUCLK` with an optional compute (SISD, checked): the clock at the start of the
    /// instruction. Counted for the poll detection, as `reads_clock` counts it elsewhere.
    // the register is the low half of the 64-bit clock
    #[allow(clippy::cast_possible_truncation)]
    fn fast_clock(&mut self, x: &UopRun, dst: u8) {
        self.clock_reads += 1;
        let v = self.core.emuclk.wrapping_add(x.acc) as u32;
        self.fast_compute(x, (true, false));
        self.core.pe[0].r[dst as usize] = u64::from(v) << 8;
    }

    // TRLC-LINKS: REQ-SIM-002
    /// `Rd = Rs` with an optional compute (the sources read before it), each PE where its
    /// condition holds.
    fn fast_xfer(&mut self, x: &UopRun, dst: u8, src: u8) {
        let v = self.core.pe[0].r[src as usize];
        let vy = self.core.pe[1].r[src as usize];
        self.fast_compute(x, (x.ex, x.ey));
        if x.ex {
            self.core.pe[0].r[dst as usize] = v;
        }
        if x.ey {
            self.core.pe[1].r[dst as usize] = vy;
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// `dst = src` between data, I and M registers: sources before any result (PGR 2-6); in
    /// SIMD a data-register destination also takes the complement (`Sharc::ureg_move`).
    fn fast_ureg(&mut self, x: &UopRun, dst: Ureg, src: Ureg) {
        let pc = x.u.pc;
        let v = self.core.ureg_read(src, &self.side, pc);
        let vy = dst.complement().filter(|_| x.simd).map(|d| {
            let s = src.complement().unwrap_or(src);
            (d, self.core.ureg_read(s, &self.side, pc))
        });
        self.fast_compute(x, (true, x.simd));
        let mut nb = mem::NullBus;
        self.core
            .ureg_write(RegW { reg: dst, val: v }, &mut self.side, &mut nb);
        if let Some((d, vv)) = vy {
            self.core
                .ureg_write(RegW { reg: d, val: vv }, &mut self.side, &mut nb);
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// An immediate load (and of the complement register in SIMD).
    fn fast_load_imm(&mut self, x: &UopRun) {
        let Shape::LoadImm(dst, data) = x.u.shape else {
            return;
        };
        let mut bus = mem::NullBus;
        let v = crate::core::Uv::W32(data);
        self.core
            .ureg_write(RegW { reg: dst, val: v }, &mut self.side, &mut bus);
        if let (true, Some(c)) = (x.simd, dst.complement()) {
            self.core
                .ureg_write(RegW { reg: c, val: v }, &mut self.side, &mut bus);
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A jump (taken when the condition holds in PEx, and in PEy in SIMD), or a delayed jump
    /// or CJUMP (`exec` / `branch`: the target from the registers before the instruction).
    fn fast_jump(&mut self, x: &mut UopRun) {
        let u = x.u;
        x.c += jump_hazard(x.p_prev, u);
        let go = x.ex && (!x.simd || x.ey);
        match u.shape {
            Shape::Jump(t) if go => {
                x.taken = Some(self.target(u.pc, t));
                x.c += 3;
            }
            Shape::JumpDb { t, cj } => self.fast_jump_db(x, (t, cj), go),
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A delayed jump (taken when `go`) or CJUMP.
    fn fast_jump_db(&mut self, x: &mut UopRun, (t, cj): (sharc_isa::Target, bool), go: bool) {
        let target = self.target(x.u.pc, t);
        if cj {
            self.cjump_regs(x.simd);
        }
        if cj || go {
            x.delayed = Some(target);
            x.c += 1;
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// CJUMP's register moves (PGR table 9-2): R2 = I6 (S2 = I6 in SIMD), I6 = I7.
    fn cjump_regs(&mut self, simd: bool) {
        let i6 = self.core.dag.i[6];
        self.core.pe[0].r[2] = (i6 as u64) << 8;
        if simd {
            self.core.pe[1].r[2] = (i6 as u64) << 8;
        }
        self.core.dag.i[6] = self.core.dag.i[7];
    }

    // TRLC-LINKS: REQ-SIM-002
    /// One or two data-register moves with an optional compute: memory writes read the
    /// registers before the compute (exec order), loads and post-modifies after it.
    fn fast_moves(&mut self, x: &mut UopRun, bus: &mut dyn mem::SharcBus) {
        let Shape::Moves(mv) = x.u.shape else {
            return;
        };
        x.c += self.pair_conflict(&mv);
        // the DM access is complete before the PM access to the same block (PGR 7-20)
        for (k, m) in mv.into_iter().enumerate() {
            if let Some(m) = m {
                self.fast_move(x, (k, m), bus);
            }
        }
        self.fast_compute(x, (x.ex, x.ey));
        self.commit_loads(x);
        self.commit_post_modifies(x);
        if x.u.pm && (x.ex || x.ey) {
            let m2 = self.core.eff_mode2();
            x.c += self.core.icache.pm_conflict(m2, x.u.n2, x.u.n2w);
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// DM and PM accesses of a type 1 instruction to the same internal block: one cycle.
    fn pair_conflict(&self, mv: &[Option<FMove>; 2]) -> u32 {
        let [Some(a), Some(b)] = mv else {
            return 0;
        };
        let ba = mem_block(self.core.dag.i[a.i as usize]);
        u32::from(ba.is_some() && ba == mem_block(self.core.dag.i[b.i as usize]))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The post-modifies of the moves (DM's, then PM's).
    fn commit_post_modifies(&mut self, x: &UopRun) {
        for (i, v, set) in x.upd {
            if set {
                self.core.dag.i[i as usize] = v;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The register loads of the moves (PM's, then DM's).
    fn commit_loads(&mut self, x: &UopRun) {
        for (reg, vx, vy, set) in [x.loads[1], x.loads[0]] {
            if !set {
                continue;
            }
            if x.ex {
                self.core.pe[0].r[reg as usize] = vx;
            }
            if x.ey {
                self.core.pe[1].r[reg as usize] = vy;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Move `k` of the instruction: its memory access now, its load and post-modify
    /// collected.
    fn fast_move(&mut self, x: &mut UopRun, (k, m): (usize, FMove), bus: &mut dyn mem::SharcBus) {
        let md = self.md(&m);
        let i = self.core.dag.i[m.i as usize];
        let a = if m.post { i } else { i.wrapping_add(md) };
        let f = FAccess { k, m, a, md };
        self.fetch_block_hit(x, &m, a);
        if mem::space(a) == Space::Ext {
            self.fast_ext_move(x, f, bus);
            return;
        }
        self.fast_int_move(x, f);
        // post-modify if the condition holds in either PE (PGR 4-103)
        if m.post && (x.ex || x.ey) {
            x.upd[k] = (m.i, self.dag_post(m.i as usize, md, x.cbuf), true);
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A DM access to the block code is fetched from (`fetch_block_conflict`) where the
    /// condition holds: one cycle.
    fn fetch_block_hit(&mut self, x: &mut UopRun, m: &FMove, a: u32) {
        let fb_hit = m.dm && x.u.fb.is_some() && mem_block(a) == x.u.fb;
        if fb_hit && (x.ex || x.ey) {
            x.c += 1;
            self.count_fb_stall(x.u.pc, 1);
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// An external data move (SISD, checked): PEx only.
    fn fast_ext_move(&mut self, x: &mut UopRun, f: FAccess, bus: &mut dyn mem::SharcBus) {
        x.ext_data |= x.ex;
        if !x.ex {
            return;
        }
        let at = ExtAt {
            addr: f.a,
            acc: x.acc,
        };
        if f.m.write {
            let v = crate::core::Uv::D40(self.core.pe[0].r[f.m.reg as usize]).to_w32();
            self.ext_write(at, v, bus);
        } else {
            let v = self.ext_read(at, bus);
            x.loads[f.k] = (f.m.reg, (v as u64) << 8, 0, true);
        }
        if f.m.post {
            x.upd[f.k] = (f.m.i, self.dag_post(f.m.i as usize, f.md, x.cbuf), true);
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// An internal normal-word data move (checked), PEy's at the next word.
    fn fast_int_move(&mut self, x: &mut UopRun, f: FAccess) {
        let bs = self.side.mem.nw32_ram(f.a).expect("checked");
        let by = x.ey.then(|| {
            self.side
                .mem
                .nw32_ram(f.a.wrapping_add(1))
                .expect("checked")
        });
        let reg = f.m.reg as usize;
        if f.m.write {
            if x.ex {
                self.store_nw32(bs, (self.core.pe[0].r[reg] >> 8) as u32);
            }
            if let Some(b1s1) = by {
                self.store_nw32(b1s1, (self.core.pe[1].r[reg] >> 8) as u32);
            }
            return;
        }
        let vx = if x.ex {
            (self.side.mem.rd32(bs.0, bs.1) as u64) << 8
        } else {
            0
        };
        let vy = by.map_or(0, |(b1, s1)| (self.side.mem.rd32(b1, s1) as u64) << 8);
        x.loads[f.k] = (f.m.reg, vx, vy, true);
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A 32-bit store to internal memory at (block, short); counted as a write when it
    /// changes memory.
    fn store_nw32(&mut self, (b, s): (usize, usize), v: u32) {
        self.side.mem_writes += (self.side.mem.rd32(b, s) != v) as u64;
        self.side.mem.wr32(b, s, v);
    }

    // TRLC-LINKS: REQ-SIM-002
    /// An I, M or L register move, or a data register at an absolute address (`do_move`):
    /// memory now (registers as before the instruction), the compute, then the register
    /// load, then the post-modify.
    fn fast_xmove(&mut self, x: &mut UopRun, bus: &mut dyn mem::SharcBus) {
        let Shape::XMove { write, addr, reg } = x.u.shape else {
            return;
        };
        let (a, upd) = self.xaddr(addr);
        if x.u.fb.is_some() && mem_block(a) == x.u.fb {
            x.c += 1;
            self.count_fb_stall(x.u.pc, 1);
        }
        let xm = XMoveAt { write, a, reg };
        let load = if mem::space(a) == Space::Ext {
            self.xmove_ext(x, xm, bus)
        } else {
            self.xmove_int(x, xm)
        };
        self.fast_compute(x, (true, x.simd));
        if let Some((v, vy)) = load {
            let mut nb = mem::NullBus;
            self.core.ureg_write(
                RegW {
                    reg,
                    val: crate::core::Uv::W32(v),
                },
                &mut self.side,
                &mut nb,
            );
            if let Some(vy) = vy {
                self.core.pe[1].r[reg.index() as usize] = (vy as u64) << 8;
            }
        }
        if let Some((ix, m)) = upd {
            let n = self.dag_post(ix as usize, m, x.cbuf);
            self.core.dag.i[ix as usize] = n;
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The external access of an `XMove` (SISD, checked); the value loaded.
    fn xmove_ext(
        &mut self,
        x: &mut UopRun,
        xm: XMoveAt,
        bus: &mut dyn mem::SharcBus,
    ) -> Option<(u32, Option<u32>)> {
        x.ext_data = true;
        let at = ExtAt {
            addr: xm.a,
            acc: x.acc,
        };
        if xm.write {
            let v = self.core.ureg_read(xm.reg, &self.side, x.u.pc).to_w32();
            self.ext_write(at, v, bus);
            None
        } else {
            Some((self.ext_read(at, bus), None))
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The internal access of an `XMove` (with PEy's at the next word for a data register or
    /// DAG store in SIMD); the values loaded.
    fn xmove_int(&mut self, x: &UopRun, xm: XMoveAt) -> Option<(u32, Option<u32>)> {
        let (b, s) = self.side.mem.nw32_ram(xm.a).expect("checked");
        let has_y = BlockRun::xmove_has_y(x.simd, xm.reg, xm.write);
        let y = has_y.then(|| {
            self.side
                .mem
                .nw32_ram(xm.a.wrapping_add(1))
                .expect("checked")
        });
        if !xm.write {
            let v = self.side.mem.rd32(b, s);
            return Some((v, y.map(|(b1, s1)| self.side.mem.rd32(b1, s1))));
        }
        let v = self.core.ureg_read(xm.reg, &self.side, x.u.pc).to_w32();
        self.store_nw32((b, s), v);
        if let Some(by) = y {
            let vy = if xm.reg.is_dreg() {
                let r = self.core.pe[1].r[xm.reg.index() as usize];
                crate::core::Uv::D40(r).to_w32()
            } else {
                v
            };
            self.store_nw32(by, vy);
        }
        None
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Account the instruction that ran: the PC, the DAG write history, delay slots, memory
    /// stalls, the hazard source, loop-end processing and the condition history; whether the
    /// block run goes on, starts again or stops.
    fn uop_finish(
        &mut self,
        r: &mut BlockRun,
        mut x: UopRun,
        bus: &mut dyn mem::SharcBus,
    ) -> After {
        let u = x.u;
        // the PC is 24 bits (`exec`: seq wraps)
        r.next = (u.pc + u.size) & 0xFF_FFFF;
        r.n += 1;
        r.done += 1;
        r.p_w1 = r.p_w0;
        r.p_w0 = u.dw;
        if let Some(t) = x.delayed {
            r.dtarget = t;
            r.slots = 3; // two slots after this instruction
        }
        if r.xcode || x.ext_data {
            r.ext = true;
            let w = self.side.take_mem_stalls();
            self.poll_epoch += (w != 0) as u64;
            x.c += w;
        }
        // delay slots (`exec` sequencing): the second slot goes to the target, with no
        // loop-end processing
        let slot_jump = r.tick_slots();
        // `finish_insn`: an instruction whose PEx condition failed leaves no hazard source
        r.p_prev = if x.ex { u.prev } else { PrevInsn::default() };
        self.uop_leave(r, &mut x, slot_jump);
        self.push_hist(r.snap);
        self.side.last_step_cycles = self.side.cycles + r.acc;
        r.acc += x.c as u64;
        self.block_next(r, &x, bus)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Where the instruction goes next: a taken jump or the end of the delay slots (no
    /// loop-end processing, `exec`: redirected), or the loop end.
    fn uop_leave(&mut self, r: &mut BlockRun, x: &mut UopRun, slot_jump: Option<u32>) {
        let pc = x.u.pc;
        if let Some(t) = x.taken.or(slot_jump) {
            r.back_jump = t <= pc;
            r.next = t;
            x.leave = true;
            x.by_jump = true;
        } else if pc == r.lend && self.counter_loop_again() {
            // counter loop that goes round again (`loop_end`: count down, back to the top)
            let l = &mut self.core.loops[self.core.lsp - 1];
            l.count -= 1;
            r.snap.curlcntr = l.count;
            r.next = self.core.pcstk_top() & 0xFF_FFFF;
            x.leave = true;
        } else if pc == r.lend {
            x.leave = self.block_loop_end(r, x);
            x.c += std::mem::take(&mut self.cost.loops);
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The innermost loop is a counter loop with more than one pass left.
    fn counter_loop_again(&self) -> bool {
        let lsp = self.core.lsp;
        lsp > 0 && {
            let l = &self.core.loops[lsp - 1];
            l.term() == sharc_isa::Cond::LCE.0 && l.count > 1
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Loop-end processing at the loop end: whether the loop goes back to its top (else it
    /// finished, and the block continues with the enclosing loop).
    fn block_loop_end(&mut self, r: &mut BlockRun, x: &mut UopRun) -> bool {
        let Some(e) = self.core.loop_top() else {
            return false;
        };
        let leave = match self.loop_end(e) {
            Some(lc) => {
                x.c += lc;
                r.next = self.core.pcstk_top() & 0xFF_FFFF;
                true
            }
            None => {
                r.lend = self.core.loop_top().map_or(u32::MAX, |l| l.end());
                r.lcode = self.loop_code();
                false
            }
        };
        // curlcntr changed (decrement or pop); the hist entry uses the new value
        r.snap = self.snap_fixed();
        leave
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Whether the block run goes on: it stops where it leaves the block (unless it runs the
    /// block again in place), at the budget, at an interrupt latched, or when code was written.
    fn block_next(&mut self, r: &mut BlockRun, x: &UopRun, bus: &mut dyn mem::SharcBus) -> After {
        self.event_budget(r, x, bus);
        let again = self.rerun_in_place(r, x);
        if x.leave && !again {
            return After::Stop;
        }
        if r.acc >= r.budget || self.block_disturbed(r, x) {
            return After::Stop;
        }
        if again {
            After::Again
        } else {
            After::Go
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// An external access may have scheduled a bus event before the end of the budget: the block
    /// then runs only to it, where `step` would process it. The event may be due after any later
    /// instruction, not only after one with an external access.
    fn event_budget(&mut self, r: &mut BlockRun, x: &UopRun, bus: &mut dyn mem::SharcBus) {
        if r.xcode || x.ext_data {
            let left = self.event_limit(bus).saturating_sub(self.side.cycles);
            r.budget = r.budget.min(left);
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The block's loop goes back to its start: run it again in place, unless the JIT may take
    /// the loop over, or a breakpoint is there.
    fn rerun_in_place(&self, r: &BlockRun, x: &UopRun) -> bool {
        if !x.leave || x.by_jump {
            return false;
        }
        let at_start = r.slots == 0 && r.next == r.pc0;
        at_start && self.may_rerun(r)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Neither the JIT nor a breakpoint wants the block's start.
    fn may_rerun(&self, r: &BlockRun) -> bool {
        let no_jit = !self.jit || r.no_jit;
        no_jit && (self.breakpoints.is_empty() || !self.breakpoints.contains(&r.pc0))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// An interrupt latched or code written since the block run started.
    fn block_disturbed(&self, r: &BlockRun, x: &UopRun) -> bool {
        let irq = self.core.irptl != r.irptl0 || self.core.lirptl != r.lirptl0;
        irq || self.side.mem.gen() != r.gen0 || self.ext_code_written(r, x)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The instruction `x` of a block in external memory wrote to external code.
    fn ext_code_written(&self, r: &BlockRun, x: &UopRun) -> bool {
        r.xcode && x.ext_data && self.ext_code_gen() != r.xgen0
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The code generation of the external memory.
    fn ext_code_gen(&self) -> Option<u64> {
        self.side.ext.as_ref().and_then(|e| e.code_gen())
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The core state after a block run.
    fn block_exit(&mut self, r: &BlockRun) -> Ran {
        if r.done > 0 {
            self.core.prev = r.p_prev;
            self.core.dag_written = [r.p_w0, r.p_w1];
            self.core.pc = r.next;
            // left inside the delay slots: the general path runs the rest
            self.core.delay = (r.slots > 0).then(|| crate::core::Delay {
                slots: r.slots.min(2),
                target: r.dtarget,
            });
            self.core.insns += r.done;
        }
        Ran {
            cycles: r.acc,
            insns: r.done,
            back_jump: r.back_jump,
            ext: r.ext,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A 32-bit external data read of the block tier, `at.acc` cycles into the block: timed
    /// and served exactly as `Core::mem_read` does (after the instruction's fetch wait).
    // the low 32 bits of a 32-bit access, as the general path's load takes them
    #[allow(clippy::cast_possible_truncation)]
    fn ext_read(&mut self, at: ExtAt, bus: &mut dyn mem::SharcBus) -> u32 {
        let (addr, w) = (at.addr, mem::Width::W32);
        self.side.ext_accesses += 1;
        let acc = at.acc;
        let at = self.side.time_of(self.side.cycles + acc) + self.side.ext_ps;
        let k = mem::ExtAccess::Read;
        let t = mem::ExtTiming { addr, k, w, at };
        self.at_cycle(acc, |s| s.side.ext_load(t, bus)) as u32
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A 32-bit external data write of the block tier, as `Core::mem_write`.
    fn ext_write(&mut self, at: ExtAt, v: u32, bus: &mut dyn mem::SharcBus) {
        let (addr, w) = (at.addr, mem::Width::W32);
        self.side.mem_writes += 1;
        let acc = at.acc;
        let at = self.side.time_of(self.side.cycles + acc) + self.side.ext_ps;
        let k = mem::ExtAccess::Write;
        let t = mem::ExtTiming { addr, k, w, at };
        self.at_cycle(acc, |s| s.side.ext_store(t, v as u64, bus));
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Address of a move and its post-modify (index register, modifier).
    #[inline]
    fn xaddr(&self, a: Addr) -> (u32, Option<(u8, u32)>) {
        let d = &self.core.dag;
        match a {
            Addr::Post { i, m } => (d.i[i as usize], Some((i, d.m[m as usize]))),
            Addr::PostImm { i, imm } => (d.i[i as usize], Some((i, imm.cast_unsigned()))),
            Addr::Pre { i, m } => (d.i[i as usize].wrapping_add(d.m[m as usize]), None),
            Addr::PreImm { i, imm } => (d.i[i as usize].wrapping_add(imm.cast_unsigned()), None),
            Addr::Abs(a) => (a, None),
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    #[inline]
    fn md(&self, m: &FMove) -> u32 {
        if m.m == 0xFF {
            m.imm.cast_unsigned()
        } else {
            self.core.dag.m[m.m as usize]
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Post-modify of I`ix` by `m` (`Core::dag_update` with circular buffering per CBUFEN).
    #[inline]
    fn dag_post(&mut self, ix: usize, m: u32, cbuf: bool) -> u32 {
        let d = &self.core.dag;
        if !cbuf || d.l[ix] == 0 {
            return d.i[ix].wrapping_add(m);
        }
        let (n, wrapped) = crate::core::Core::circ(
            d.i[ix],
            m,
            CircBuf {
                b: d.b[ix],
                l: d.l[ix],
            },
        );
        if wrapped && (ix == 7 || ix == 15) {
            // CB7S/CB15S and the interrupt: as Core::dag_update
            return self.core.dag_update(ix, m, false);
        }
        n
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The parts of the condition snapshot that fast shapes do not change.
    fn snap_fixed(&self) -> CondSnap {
        let flags = if self
            .core
            .loop_top()
            .is_some_and(|l| l.term() != 15 && l.term() != 31)
        {
            self.core.flags_read(&self.side)
        } else {
            self.core.flags
        };
        CondSnap {
            astat: [0; 2],
            flags,
            curlcntr: self.core.loop_top().map_or(0xFFFF_FFFF, |l| l.count),
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// `record_hist` with the fixed parts precomputed.
    #[inline]
    fn push_hist(&mut self, mut s: CondSnap) {
        let h = &mut self.core.hist;
        h[3] = h[2];
        h[2] = h[1];
        h[1] = h[0];
        s.astat = [self.core.pe[0].astat_read(), self.core.pe[1].astat_read()];
        h[0] = s;
    }
}
