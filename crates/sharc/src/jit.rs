// ENGMODEL-OWNER-UNIT: FU-SHARC
//! JIT tier: hardware-loop bodies compiled to native code with Cranelift.
//!
//! A loop body qualifies when it is one predecoded block (`exec::fast`) that starts at the loop
//! top and contains the loop end, the loop is a counter loop (LCE) or FOREVER, and every
//! instruction is one of the fast shapes (no immediate loads of DAG registers, no bit FIFO
//! operations). In the steady state of such a loop every stall is static (the previous
//! instructions are the body's own), so the compiled code adds constant cycle counts per
//! instruction, plus the DM/PM same-block conflict, which it evaluates from the index registers.
//!
//! The compiled function runs iterations until the next one would be the last (the interpreter
//! runs that one and pops the loop), until the cycle budget is reached (checked after every
//! instruction, so it stops at the same instruction boundary as the interpreter), or until an
//! instruction needs the general path: an access that is not a RAM normal-word 32-bit access, a
//! store into a page holding predecoded code, or a circular wrap of I7/I15 (which raises an
//! interrupt). Those checks happen before the instruction changes anything, so the interpreter
//! continues from that instruction. Computes call `pe::exec_commit`; data moves, DAG updates
//! (including circular buffers), loop counting and the condition history are inline.
//!
//! The compiled code is owned by its block and dropped with it (code writes, snapshot restore).
//!
//! Sources: the JIT adds no semantics of its own; it mirrors the interpreter (`exec.rs`, `pe.rs`,
//! `core.rs`) and is checked against it by differential tests. The behaviours it inlines are
//! those of the SHARC Processor Programming Reference rev 2.4 (PGR): counter and FOREVER loops
//! and the LCE condition (PGR 4-44..4-56), DAG post-modify and circular buffer wraparound with
//! the CB7I/CB15I overflow (PGR 6-11, 6-19..6-24, 6-30), normal-word data moves and SIMD implicit
//! transfers (PGR 6-26, ch. 7), the DM/PM same-block conflict stall (PGR 7-20, 4-110) and the
//! static stalls of the pipeline (PGR 4-109..4-119). Computations go through `pe::exec_commit`
//! (PGR ch. 3 and ch. 11).

use crate::alu::Mode;
use crate::core::Dag;
use crate::exec::fast::{Shape, Uop};
use crate::pe::Pe;
use sharc_isa::Op;

/// State shared between the compiled code and the interpreter for one call.
#[repr(C)]
// TRLC-LINKS: REQ-SIM-002, REQ-SIM-090
pub struct Ctx {
    pub pe: *mut Pe,
    pub dag: *mut Dag,
    /// CURLCNTR (the top loop entry's count).
    pub count: *mut u32,
    /// Internal memory blocks (shorts).
    pub mem: [*mut u16; 4],
    /// Code-page bitmap of the internal memory.
    pub code: *const u64,
    pub mode: Mode,
    /// Blocks with SYSCTL.IMDW set (accesses there are 48-bit: general path).
    pub imdw: u32,
    /// MODE1.CBUFEN.
    pub cbuf: u32,
    pub budget: u64,
    /// Out: cycles used.
    pub acc: u64,
    /// Out: (ASTAT | CURLCNTR << 32) after executed instruction q at `ring[q & 3]`.
    pub ring: [u64; 4],
    /// Out: number of instructions executed (entries pushed into `ring`).
    pub ringn: u64,
    /// Out: cycles of the call before the last executed instruction started.
    pub last: u64,
    /// Out, bodies of 4 or more instructions: the entry of body position k after its latest
    /// execution (instead of `ring`).
    pub ringp: [u64; 64],
    /// Out, SIMD: PEy's ASTAT for the same entries as `ring` / `ringp`.
    pub ringy: [u64; 4],
    pub ringpy: [u64; 64],
    /// Host address bases of the guarded index registers (location of I = base + 4*I).
    pub ibase: [u64; 16],
}

/// Native code for one loop body.
pub struct Compiled {
    #[cfg(feature = "jit")]
    f: extern "C" fn(*mut Ctx) -> u32,
    /// Instructions in the body.
    pub n: usize,
    /// Loop end address the body was compiled for.
    pub end: u32,
    /// Compiled for a counter loop (counts CURLCNTR down).
    pub lce: bool,
    /// The compute mode the code assumes (inline arithmetic is specialised on it).
    pub mode: Mode,
    /// Index registers compiled as guarded (`Sharc::buffer_guards`).
    pub guards: u16,
    /// Compiled for SIMD (MODE1.PEYEN).
    pub simd: bool,
    /// Processor whose SRAM bounds were compiled into inline normal-word checks.
    pub chip: sharc_chip::Chip,
    /// Caller's key for the static cycle costs (PM-conflict stalls).
    pub tag: u64,
}

impl Clone for Compiled {
    // TRLC-LINKS: REQ-SIM-002
    fn clone(&self) -> Self {
        Compiled {
            #[cfg(feature = "jit")]
            f: self.f,
            n: self.n,
            end: self.end,
            lce: self.lce,
            mode: self.mode,
            guards: self.guards,
            simd: self.simd,
            chip: self.chip,
            tag: self.tag,
        }
    }
}

impl std::fmt::Debug for Compiled {
    // TRLC-LINKS: REQ-SIM-002
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Compiled {{ n: {}, end: {:#x} }}", self.n, self.end)
    }
}

impl Compiled {
    // TRLC-LINKS: REQ-SIM-002
    /// Run the body. Returns the number of instructions of the current (partial) iteration that
    /// were executed; `ctx.iters` full iterations precede them.
    ///
    /// # Safety
    /// `ctx` must point at live state of the core the body was compiled for, as set up by
    /// `Sharc::run_jit`, and the block holding this code must be alive.
    #[cfg(feature = "jit")]
    pub unsafe fn call(&self, ctx: &mut Ctx) -> u32 {
        (self.f)(ctx)
    }
    // TRLC-LINKS: REQ-SIM-002
    #[cfg(not(feature = "jit"))]
    pub unsafe fn call(&self, _: &mut Ctx) -> u32 {
        0
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Whether `u` can be compiled.
pub fn supported(u: &Uop) -> bool {
    op_supported(&u.insn.op) && !u.cond && shape_supported(u.shape)
}

// TRLC-LINKS: REQ-SIM-002
/// A bit FIFO shifter operation (not compiled).
fn bit_fifo(op: sharc_isa::compute::ShiftOp) -> bool {
    use sharc_isa::compute::ShiftOp;
    matches!(
        op,
        ShiftOp::Bitdep
            | ShiftOp::Bitext
            | ShiftOp::BitextNu
            | ShiftOp::BffwrpSet
            | ShiftOp::BffwrpGet
            | ShiftOp::Funpack
    )
}

// TRLC-LINKS: REQ-SIM-002
/// A bit FIFO shift compute.
fn bit_fifo_shift(c: sharc_isa::compute::Compute) -> bool {
    matches!(c, sharc_isa::compute::Compute::Shift { op, .. } if bit_fifo(op))
}

// TRLC-LINKS: REQ-SIM-002
/// A compute the compiled code can run: not invalid, no bit FIFO operation.
fn op_supported(op: &Op) -> bool {
    use sharc_isa::compute::{Compute, ShiftImm};
    match *op {
        Op::None => true,
        Op::Compute(c) => !matches!(c, Compute::Invalid(_)) && !bit_fifo_shift(c),
        Op::Short(s) => !bit_fifo_shift(s.to_compute()),
        Op::ShiftImm(ShiftImm::Op { op, .. }) => !bit_fifo(op),
        Op::ShiftImm(_) => false,
    }
}

// TRLC-LINKS: REQ-SIM-002
/// A fast shape the compiled code runs (immediate loads of data registers only; no control
/// flow, no universal register transfers or `XMove`s).
fn shape_supported(s: Shape) -> bool {
    match s {
        Shape::Nop | Shape::Comp | Shape::Moves(_) | Shape::Xfer { .. } | Shape::Modify { .. } => {
            true
        }
        Shape::LoadImm(d, _) => d.is_dreg(),
        Shape::General
        | Shape::Jump(_)
        | Shape::JumpDb { .. }
        | Shape::Ureg { .. }
        | Shape::XMove { .. }
        | Shape::Rframe
        | Shape::Clock { .. } => false,
    }
}

#[cfg(feature = "jit")]
pub use imp::Jit;

/// What a loop body is compiled for: a counter loop (`lce`) or not, its end address, the
/// compute mode, the index registers compiled as guarded, SIMD, and the memory layout.
#[derive(Clone, Copy, Debug)]
pub struct Spec {
    #[cfg_attr(
        not(feature = "jit"),
        allow(dead_code, reason = "read by the code generator only")
    )]
    pub lce: bool,
    pub end: u32,
    pub mode: Mode,
    pub guards: u16,
    pub simd: bool,
    /// Processor whose SRAM bounds govern the inline normal-word checks.
    pub chip: sharc_chip::Chip,
}

/// JIT compiler (not built: feature `jit` off).
#[cfg(not(feature = "jit"))]
#[derive(Debug)]
pub struct Jit;
#[cfg(not(feature = "jit"))]
impl Jit {
    // TRLC-LINKS: REQ-SIM-002
    pub fn new() -> Option<Jit> {
        None
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn compile(&mut self, _: &[Uop], _: &[u32], _: Spec) -> Option<Compiled> {
        None
    }
}

// keep the imports used in both configurations
const _: fn(&Mode, &Dag) = |_, _| {};

#[cfg(feature = "jit")]
mod imp {
    use super::{Compiled, Ctx};
    use crate::alu::Mode;
    use crate::core::Dag;
    use crate::exec::fast::{FMove, Shape, Uop};
    use crate::pe::Pe;
    use crate::regs::{astat as A, stky as S};
    use cranelift_codegen::ir::condcodes::IntCC;
    use cranelift_codegen::ir::{
        types, AbiParam, Block, InstBuilder, MemFlagsData, Signature, Value,
    };
    use cranelift_codegen::settings::{self, Configurable};
    use cranelift_frontend::{FunctionBuilder, FunctionBuilderContext, Variable};
    use cranelift_jit::{JITBuilder, JITModule};
    use cranelift_module::{default_libcall_names, Linkage, Module};
    use sharc_isa::compute::Compute;
    use sharc_isa::Op;
    use std::mem::offset_of;

    // TRLC-LINKS: REQ-SIM-002
    fn op_of(c: Compute) -> Op {
        Op::Compute(c)
    }
    // TRLC-LINKS: REQ-SIM-002
    /// A stable address for a compute used by compiled code: interned for the process (few
    /// distinct computes occur).
    fn op_ptr(op: Op) -> *const Op {
        use std::sync::Mutex;
        static OPS: Mutex<Vec<&'static Op>> = Mutex::new(Vec::new());
        let mut v = OPS.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(p) = v.iter().find(|p| ***p == op) {
            return *p;
        }
        let p: &'static Op = Box::leak(Box::new(op));
        v.push(p);
        p
    }

    /// The JIT compiler and the code memory of one core.
    pub struct Jit {
        module: JITModule,
        ctx: cranelift_codegen::Context,
        fctx: FunctionBuilderContext,
        n: u32,
    }

    // SAFETY: the module owns its code memory and is only used through `&mut Jit`; nothing in it
    // is shared with another thread.
    unsafe impl Send for Jit {}

    impl std::fmt::Debug for Jit {
        // TRLC-LINKS: REQ-SIM-002
        fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            write!(f, "Jit {{ functions: {} }}", self.n)
        }
    }

    /// Per-compute counts of interpreter calls from compiled code (`SHARC_JIT_PROF=1`;
    /// printed when the compiler is dropped), to find computes worth compiling inline.
    static PROF: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    static PROF_COUNTS: std::sync::Mutex<Option<std::collections::HashMap<String, u64>>> =
        std::sync::Mutex::new(None);

    // TRLC-LINKS: REQ-SIM-002
    pub(crate) fn prof_on() -> bool {
        *PROF.get_or_init(|| std::env::var_os("SHARC_JIT_PROF").is_some())
    }

    impl Drop for Jit {
        // TRLC-LINKS: REQ-SIM-002
        fn drop(&mut self) {
            if !prof_on() {
                return;
            }
            let g = PROF_COUNTS.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(m) = g.as_ref() {
                let mut v: Vec<_> = m.iter().collect();
                v.sort_by_key(|x| std::cmp::Reverse(*x.1));
                eprintln!("JIT interpreter computes (top 20):");
                for (k, n) in v.iter().take(20) {
                    eprintln!("  {n:>12}  {k}");
                }
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    extern "C" fn h_compute(pe: *mut Pe, op: *const Op, mode: *const Mode) {
        if prof_on() {
            // SAFETY: as below
            let o = unsafe { &*op };
            let key = format!("{o:?}");
            let key: String = key.split(['{', ',']).take(2).collect();
            let mut g = PROF_COUNTS.lock().unwrap_or_else(|e| e.into_inner());
            *g.get_or_insert_with(Default::default)
                .entry(key)
                .or_insert(0) += 1;
        }
        // SAFETY: the compiled code passes the live PEx, an `Op` of its block (alive while the
        // code is) and the `Ctx` mode.
        unsafe { crate::pe::exec_commit(&mut *pe, &*op, *mode) }
    }

    const T32: types::Type = types::I32;
    const T64: types::Type = types::I64;

    impl Jit {
        // TRLC-LINKS: REQ-SIM-002
        pub fn new() -> Option<Jit> {
            let mut fb = settings::builder();
            fb.set("use_colocated_libcalls", "false").ok()?;
            fb.set("is_pic", "false").ok()?;
            fb.set("opt_level", "speed").ok()?;
            let isa = cranelift_native::builder()
                .ok()?
                .finish(settings::Flags::new(fb))
                .ok()?;
            let module = JITModule::new(JITBuilder::with_isa(isa, default_libcall_names()));
            let ctx = module.make_context();
            Some(Jit {
                module,
                ctx,
                fctx: FunctionBuilderContext::new(),
                n: 0,
            })
        }

        // TRLC-LINKS: REQ-SIM-002
        /// Compile the loop body `ops` (cycle cost of each instruction in the steady state in
        /// `cost`) for `spec`.
        pub fn compile(
            &mut self,
            ops: &[Uop],
            cost: &[u32],
            spec: super::Spec,
        ) -> Option<Compiled> {
            let ptr = self.module.target_config().pointer_type();
            if ptr != T64 {
                return None;
            }
            let id = self.declare(ptr)?;
            self.generate(ops, cost, spec);
            let r = self.module.define_function(id, &mut self.ctx);
            self.module.clear_context(&mut self.ctx);
            r.ok()?;
            self.module.finalize_definitions().ok()?;
            let p = self.module.get_finalized_function(id);
            // SAFETY: `p` is the entry of a function with signature `fn(*mut Ctx) -> u32`
            // (system call convention), finalized above.
            let f: extern "C" fn(*mut Ctx) -> u32 = unsafe { std::mem::transmute(p) };
            Some(Compiled {
                f,
                n: ops.len(),
                end: spec.end,
                lce: spec.lce,
                mode: spec.mode,
                guards: spec.guards,
                simd: spec.simd,
                chip: spec.chip,
                tag: 0,
            })
        }

        // TRLC-LINKS: REQ-SIM-002
        /// Declare the next body function, `fn(*mut Ctx) -> u32`.
        fn declare(&mut self, ptr: types::Type) -> Option<cranelift_module::FuncId> {
            let mut sig = self.module.make_signature();
            sig.params.push(AbiParam::new(ptr));
            sig.returns.push(AbiParam::new(T32));
            let name = format!("body{}", self.n);
            self.n += 1;
            let id = self
                .module
                .declare_function(&name, Linkage::Local, &sig)
                .ok()?;
            self.ctx.func.signature = sig;
            Some(id)
        }

        // TRLC-LINKS: REQ-SIM-002
        /// Generate the body's code into the function context.
        fn generate(&mut self, ops: &[Uop], cost: &[u32], spec: super::Spec) {
            let ptr = self.module.target_config().pointer_type();
            let mut hsig = Signature::new(self.module.isa().default_call_conv());
            for _ in 0..3 {
                hsig.params.push(AbiParam::new(ptr));
            }
            let mut b = FunctionBuilder::new(&mut self.ctx.func, &mut self.fctx);
            let hsig = b.import_signature(hsig);
            let (used_r, used_i) = usage(ops);
            let gs = GenSpec {
                mode: spec.mode,
                guards: spec.guards,
                used_r,
                used_i,
                simd: spec.simd,
                chip: spec.chip,
            };
            let mut g = Gen::new(&mut b, hsig, gs);
            g.body(ops, cost, spec.lce);
            b.seal_all_blocks();
            b.finalize(self.module.target_config());
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Code generator for one loop body. Guest state that the body uses lives in SSA variables
    /// for the whole call: data registers, ASTAT, STKY, the index registers, CURLCNTR, the cycle
    /// count and the condition history. It is loaded on entry and stored on every exit, and
    /// spilled around calls into the interpreter. M, L and B registers are constant in a loop
    /// of these shapes and are loaded once.
    /// Data registers and index registers the body refers to outside interpreter calls.
    fn usage(ops: &[Uop]) -> (u16, u16) {
        let (mut r, mut i) = (0u16, 0u16);
        for u in ops {
            let (sr, si) = shape_usage(u.shape);
            r |= sr | compute_usage(&u.insn.op);
            i |= si;
        }
        (r, i)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The data and index registers a shape's moves, transfers and loads use.
    fn shape_usage(s: Shape) -> (u16, u16) {
        match s {
            Shape::Moves(mv) => mv
                .iter()
                .flatten()
                .fold((0, 0), |(r, i), m| (r | 1 << m.reg, i | 1 << m.i)),
            Shape::Xfer { dst, src } => (1 << dst | 1 << src, 0),
            Shape::LoadImm(d, _) => (1 << d.index(), 0),
            Shape::Modify { is, id, .. } => (0, 1 << is | 1 << id),
            _ => (0, 0),
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The data registers an inline compute uses.
    fn compute_usage(op: &Op) -> u16 {
        match compute_of(op) {
            Some(Compute::Alu { rn, rx, ry, .. }) | Some(Compute::Mul { rn, rx, ry, .. }) => {
                1 << (rn & 15) | 1 << rx | 1 << ry
            }
            Some(Compute::MulAlu {
                rm,
                ra,
                xm,
                ym,
                xa,
                ya,
                ..
            }) => 1 << rm | 1 << ra | 1 << xm | 1 << ym | 1 << xa | 1 << ya,
            _ => 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The compute of an instruction (a short compute expanded); None for a shift immediate
    /// or no compute.
    fn compute_of(op: &Op) -> Option<Compute> {
        match *op {
            Op::Compute(c) => Some(c),
            Op::Short(s) => Some(s.to_compute()),
            _ => None,
        }
    }

    /// What a body's code is generated for: the compute mode, the guarded index registers,
    /// the data and index registers held in variables, SIMD.
    #[derive(Clone, Copy)]
    struct GenSpec {
        mode: Mode,
        guards: u16,
        used_r: u16,
        used_i: u16,
        simd: bool,
        chip: sharc_chip::Chip,
    }

    /// Where an instruction leaves compiled code when a check fails: the exit block, with the
    /// body position as the code.
    #[derive(Clone, Copy)]
    struct Bail {
        exit: Block,
        k: u32,
    }

    /// A DAG update: I`ix` (value `i`) by `md`, circular when L != 0 and (CBUFEN or `force`).
    #[derive(Clone, Copy)]
    struct DagUpd {
        ix: u8,
        i: Value,
        md: Value,
        force: bool,
    }

    /// One instruction of an iteration: body position `k`, its cycles, the exit, whether it
    /// counts the loop down (`dec`), is the last of the body, and is in the checked iteration.
    #[derive(Clone, Copy)]
    struct InsnGen {
        k: usize,
        cost: u32,
        exit: Block,
        dec: bool,
        last: bool,
        check: bool,
    }

    /// One iteration's code: the body, its costs, the exit and header blocks, counter loop,
    /// checked, and the dead flags of the unchecked iteration.
    struct IterGen<'a> {
        ops: &'a [Uop],
        cost: &'a [u32],
        exit: Block,
        header: Block,
        lce: bool,
        check: bool,
        dead: Option<&'a [(bool, bool, bool)]>,
    }

    /// The checks of an instruction: its moves, the DM/PM same-block stall and an index
    /// register MODIFY.
    struct Checked {
        mvs: Vec<Mv>,
        extra: Option<Value>,
        modify: Option<(u8, Value)>,
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Load a value of type `t` at `base + off`.
    fn ld(b: &mut FunctionBuilder, t: types::Type, (base, off): (Value, usize)) -> Value {
        b.ins().load(t, fl(), base, disp(off))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A new variable of type `t` holding `v`.
    fn var(b: &mut FunctionBuilder, t: types::Type, v: Value) -> Variable {
        let x = b.declare_var(t);
        b.def_var(x, v);
        x
    }

    struct Gen<'a, 'b> {
        b: &'a mut FunctionBuilder<'b>,
        hsig: cranelift_codegen::ir::SigRef,
        mode: Mode,
        ctx: Value,
        code: Value,
        mem: [Value; 4],
        /// Data and index registers held in variables (the others stay in memory).
        used_r: u16,
        used_i: u16,
        /// Data registers and ASTAT of PEx and PEy (PEy only in SIMD).
        r: [[Variable; 16]; 2],
        astat: [Variable; 2],
        /// The PE the compute helpers work on.
        cur: usize,
        simd: bool,
        i: [Variable; 16],
        cnt: Variable,
        /// Cycles left in the budget.
        rem: Variable,
        /// `rem` before the latest instruction (its start, for `Ctx::last`).
        start: Variable,
        pushed: Variable,
        guards: u16,
        /// Processor whose SRAM bounds govern `check_nw_ram`.
        chip: sharc_chip::Chip,
        /// Body length.
        n: usize,
        /// Flag groups the current instruction need not compute (dead: overwritten before
        /// any read), and whether its history entry is never read.
        skip_alu: bool,
        skip_mul: bool,
        skip_ring: bool,
    }

    // TRLC-LINKS: REQ-SIM-002
    fn fl() -> MemFlagsData {
        MemFlagsData::trusted()
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The displacement of a field: an instruction holds it in 32 bits.
    fn disp(off: usize) -> i32 {
        i32::try_from(off).expect("a structure of the core is smaller than 2 GiB")
    }

    // TRLC-LINKS: REQ-SIM-002
    fn dag_off(field: usize, n: u8) -> i32 {
        disp(field + 4 * usize::from(n))
    }
    // TRLC-LINKS: REQ-SIM-002
    fn r_off(n: u8) -> i32 {
        disp(r_at(usize::from(n & 15)))
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Where a PE holds its data register `n`.
    fn r_at(n: usize) -> usize {
        offset_of!(Pe, r) + 8 * n
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The flags a fast float compute (round to 32 bits, no truncation) writes inline: ALU
    /// for FADD/FSUB, multiplier for FMUL, both for the multifunction FMUL with FADD/FSUB.
    fn float_flag_writes(c: Compute) -> Option<(bool, bool)> {
        use sharc_isa::compute::{AluOp, MfAlu, MfMul, MulOp};
        match c {
            Compute::Alu {
                op: AluOp::FAdd | AluOp::FSub,
                ..
            } => Some((true, false)),
            Compute::Mul {
                op: MulOp::FMul, ..
            } => Some((false, true)),
            Compute::MulAlu {
                mul: MfMul::FMul,
                alu: MfAlu::FAdd | MfAlu::FSub,
                ..
            } => Some((true, true)),
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The data register variables of PEx and PEy (PEy only in SIMD), loaded for the used
    /// registers.
    fn load_data_regs(b: &mut FunctionBuilder, pe: Value, gs: GenSpec) -> [[Variable; 16]; 2] {
        let pes = if gs.simd { 2 } else { 1 };
        std::array::from_fn(|q| {
            std::array::from_fn(|k| {
                let x = b.declare_var(T64);
                if q < pes && gs.used_r >> k & 1 != 0 {
                    let off = q * size_of::<Pe>() + r_at(k);
                    let v = ld(b, T64, (pe, off));
                    b.def_var(x, v);
                }
                x
            })
        })
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The ASTAT variables of PEx and PEy (PEy loaded only in SIMD).
    fn load_astats(b: &mut FunctionBuilder, pe: Value, simd: bool) -> [Variable; 2] {
        let pes = if simd { 2 } else { 1 };
        std::array::from_fn(|q| {
            let x = b.declare_var(T32);
            if q < pes {
                let v = ld(b, T32, (pe, q * size_of::<Pe>() + offset_of!(Pe, astat)));
                b.def_var(x, v);
            }
            x
        })
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The cycle budget variables `Gen::rem` and `Gen::start` (both `budget`) and
    /// `Gen::pushed` (0).
    fn budget_vars(b: &mut FunctionBuilder, budget: Value) -> [Variable; 3] {
        let z = b.ins().iconst(T64, 0);
        [var(b, T64, budget), var(b, T64, budget), var(b, T64, z)]
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The index register variables, loaded for the used registers.
    fn load_index_regs(b: &mut FunctionBuilder, dag: Value, used_i: u16) -> [Variable; 16] {
        std::array::from_fn(|k| {
            let x = b.declare_var(T32);
            if used_i >> k & 1 != 0 {
                let v = ld(b, T32, (dag, offset_of!(Dag, i) + 4 * k));
                b.def_var(x, v);
            }
            x
        })
    }

    /// One move's values after its checks.
    struct Mv {
        m: FMove,
        /// Host address of the location.
        p: Value,
        /// New index register value (post-modify).
        ni: Option<Value>,
    }

    impl<'a, 'b> Gen<'a, 'b> {
        // TRLC-LINKS: REQ-SIM-002
        /// Set up the entry block: load the state into variables.
        fn new(
            b: &'a mut FunctionBuilder<'b>,
            hsig: cranelift_codegen::ir::SigRef,
            gs: GenSpec,
        ) -> Self {
            let entry = b.create_block();
            b.append_block_params_for_function_params(entry);
            b.switch_to_block(entry);
            let ctx = b.block_params(entry)[0];
            let pe = ld(b, T64, (ctx, offset_of!(Ctx, pe)));
            let dag = ld(b, T64, (ctx, offset_of!(Ctx, dag)));
            let countp = ld(b, T64, (ctx, offset_of!(Ctx, count)));
            let code = ld(b, T64, (ctx, offset_of!(Ctx, code)));
            let mem = std::array::from_fn(|k| ld(b, T64, (ctx, offset_of!(Ctx, mem) + 8 * k)));
            let budget = ld(b, T64, (ctx, offset_of!(Ctx, budget)));
            let r = load_data_regs(b, pe, gs);
            let astat = load_astats(b, pe, gs.simd);
            let i = load_index_regs(b, dag, gs.used_i);
            let v = ld(b, T32, (countp, 0));
            let cnt = var(b, T32, v);
            let [rem, start, pushed] = budget_vars(b, budget);
            Gen {
                b,
                hsig,
                mode: gs.mode,
                ctx,
                code,
                mem,
                used_r: gs.used_r,
                used_i: gs.used_i,
                r,
                astat,
                cur: 0,
                simd: gs.simd,
                i,
                cnt,
                rem,
                start,
                pushed,
                guards: gs.guards,
                chip: gs.chip,
                n: 0,
                skip_alu: false,
                skip_mul: false,
                skip_ring: false,
            }
        }

        // TRLC-LINKS: REQ-SIM-002
        /// Pointers into the core, read from the context where used (keeps them out of
        /// registers across the loop).
        fn pe_p(&mut self) -> Value {
            let p = self
                .b
                .ins()
                .load(T64, fl(), self.ctx, disp(offset_of!(Ctx, pe)));
            if self.cur == 0 {
                p
            } else {
                self.b
                    .ins()
                    .iadd_imm_s(p, (self.cur * size_of::<Pe>()) as i64)
            }
        }
        // TRLC-LINKS: REQ-SIM-002
        fn dag_p(&mut self) -> Value {
            self.b
                .ins()
                .load(T64, fl(), self.ctx, disp(offset_of!(Ctx, dag)))
        }
        // TRLC-LINKS: REQ-SIM-002
        /// A DAG register that is constant during the call (M, L, B), read where used.
        fn dag_ld(&mut self, field: usize, n: u8) -> Value {
            let d = self.dag_p();
            self.b.ins().load(T32, fl(), d, dag_off(field, n))
        }
        // TRLC-LINKS: REQ-SIM-002
        fn c32(&mut self, v: i64) -> Value {
            self.b.ins().iconst(T32, v)
        }
        // TRLC-LINKS: REQ-SIM-002
        fn c64(&mut self, v: i64) -> Value {
            self.b.ins().iconst(T64, v)
        }
        // TRLC-LINKS: REQ-SIM-002
        fn get(&mut self, v: Variable) -> Value {
            self.b.use_var(v)
        }
        // TRLC-LINKS: REQ-SIM-002
        fn set(&mut self, v: Variable, x: Value) {
            self.b.def_var(v, x);
        }
        // TRLC-LINKS: REQ-SIM-002
        /// Leave with `code` when `c` is true; continue in a new block otherwise.
        fn bail_if(&mut self, c: Value, exit: Block, code: u32) {
            let next = self.b.create_block();
            let k = self.c32(code as i64);
            self.b.ins().brif(c, exit, &[k.into()], next, &[]);
            self.b.switch_to_block(next);
        }

        // TRLC-LINKS: REQ-SIM-002
        /// Write the PE variables back to the core (before a call into the interpreter or an
        /// exit).
        fn spill_pe(&mut self) {
            let pe = self.pe_p();
            let ur = self.used_r;
            for k in (0..16u8).filter(|&k| ur >> k & 1 != 0) {
                let v = self.get(self.r[self.cur][k as usize]);
                self.b.ins().store(fl(), v, pe, r_off(k));
            }
            let a = self.get(self.astat[self.cur]);
            self.b.ins().store(fl(), a, pe, disp(offset_of!(Pe, astat)));
        }
        // TRLC-LINKS: REQ-SIM-002
        fn reload_pe(&mut self) {
            let pe = self.pe_p();
            let ur = self.used_r;
            for k in (0..16u8).filter(|&k| ur >> k & 1 != 0) {
                let v = self.b.ins().load(T64, fl(), pe, r_off(k));
                self.set(self.r[self.cur][k as usize], v);
            }
            let a = self
                .b
                .ins()
                .load(T32, fl(), pe, disp(offset_of!(Pe, astat)));
            self.set(self.astat[self.cur], a);
        }
        // TRLC-LINKS: REQ-SIM-002
        /// The interpreter's compute for `op` (a pointer valid while the code is).
        fn call_compute(&mut self, op: *const Op) {
            self.spill_pe();
            let opp = self.c64(op as i64);
            let modep = self
                .b
                .ins()
                .iadd_imm_s(self.ctx, offset_of!(Ctx, mode) as i64);
            let h = self.c64(h_compute as *const () as i64);
            let pe = self.pe_p();
            self.b.ins().call_indirect(self.hsig, h, &[pe, opp, modep]);
            self.reload_pe();
        }

        // TRLC-LINKS: REQ-SIM-002
        fn body(&mut self, ops: &[Uop], cost: &[u32], lce: bool) {
            self.n = ops.len();
            let exit = self.b.create_block();
            self.b.append_block_param(exit, T32);
            let header = self.b.create_block();
            self.b.ins().jump(header, &[]);

            // header: stop before the last iteration of a counter loop
            self.b.switch_to_block(header);
            if lce {
                let cnt = self.get(self.cnt);
                let last = self
                    .b
                    .ins()
                    .icmp_imm_u(IntCC::UnsignedLessThanOrEqual, cnt, 1);
                self.bail_if(last, exit, 0);
            }
            let (fast, checked) = self.budget_branch(ops, cost);
            let dead = self.dead_flags(ops);
            for (blk, check) in [(fast, false), (checked, true)] {
                self.b.switch_to_block(blk);
                let it = IterGen {
                    ops,
                    cost,
                    exit,
                    header,
                    lce,
                    check,
                    dead: dead.as_deref(),
                };
                self.iteration(&it);
            }
            self.exit_block(exit);
        }

        // TRLC-LINKS: REQ-SIM-002
        /// An iteration that cannot exhaust the budget needs no per-instruction check: branch
        /// to the unchecked iteration (first block) when the budget left exceeds its cycles,
        /// else to the checked one.
        fn budget_branch(&mut self, ops: &[Uop], cost: &[u32]) -> (Block, Block) {
            let dual = ops
                .iter()
                .filter(|u| matches!(u.shape, Shape::Moves([Some(_), Some(_)])))
                .count() as i64;
            let maxc = cost.iter().map(|&c| c as i64).sum::<i64>() + dual;
            let fast = self.b.create_block();
            let checked = self.b.create_block();
            let rem = self.get(self.rem);
            let room = self.b.ins().icmp_imm_s(IntCC::SignedGreaterThan, rem, maxc);
            self.b.ins().brif(room, fast, &[], checked, &[]);
            (fast, checked)
        }

        // TRLC-LINKS: REQ-SIM-002
        /// The code of one iteration, back to the header.
        fn iteration(&mut self, it: &IterGen) {
            let n = it.ops.len();
            for (k, u) in it.ops.iter().enumerate() {
                if let (false, Some(d)) = (it.check, it.dead) {
                    (self.skip_alu, self.skip_mul, self.skip_ring) = d[k];
                }
                let at = InsnGen {
                    k,
                    cost: it.cost[k],
                    exit: it.exit,
                    dec: it.lce && k == n - 1,
                    last: k == n - 1,
                    check: it.check,
                };
                self.insn(u, at);
                (self.skip_alu, self.skip_mul, self.skip_ring) = (false, false, false);
            }
            self.b.ins().jump(it.header, &[]);
        }

        // TRLC-LINKS: REQ-SIM-002
        /// The exit: store everything back and return the exit code.
        fn exit_block(&mut self, exit: Block) {
            self.b.switch_to_block(exit);
            let code = self.b.block_params(exit)[0];
            for q in 0..if self.simd { 2 } else { 1 } {
                self.cur = q;
                self.spill_pe();
            }
            self.cur = 0;
            let ui = self.used_i;
            let dag = self.dag_p();
            for k in (0..16u8).filter(|&k| ui >> k & 1 != 0) {
                let v = self.get(self.i[k as usize]);
                self.b
                    .ins()
                    .store(fl(), v, dag, dag_off(offset_of!(Dag, i), k));
            }
            let c = self.get(self.cnt);
            let cp = self
                .b
                .ins()
                .load(T64, fl(), self.ctx, disp(offset_of!(Ctx, count)));
            self.b.ins().store(fl(), c, cp, 0);
            self.store_outputs();
            self.b.ins().return_(&[code]);
        }

        // TRLC-LINKS: REQ-SIM-002
        /// The cycles used, the cycles before the last instruction and the instruction count
        /// into the context.
        fn store_outputs(&mut self) {
            let ctx = self.ctx;
            let budget = self
                .b
                .ins()
                .load(T64, fl(), ctx, disp(offset_of!(Ctx, budget)));
            let rem = self.get(self.rem);
            let acc = self.b.ins().isub(budget, rem);
            self.b
                .ins()
                .store(fl(), acc, ctx, disp(offset_of!(Ctx, acc)));
            let start = self.get(self.start);
            let last = self.b.ins().isub(budget, start);
            self.b.ins().store(
                fl(),
                last,
                ctx,
                i32::try_from(offset_of!(Ctx, last)).unwrap(),
            );
            let p = self.get(self.pushed);
            self.b
                .ins()
                .store(fl(), p, ctx, disp(offset_of!(Ctx, ringn)));
        }

        // TRLC-LINKS: REQ-SIM-002
        /// Whether the unchecked iteration can leave only at its end: every data move goes
        /// through a guarded index register (no address checks), no index register is I7/I15
        /// (no wrap interrupt).
        fn bail_free(&self, ops: &[Uop]) -> bool {
            ops.iter().all(|u| match u.shape {
                Shape::Moves(mv) => mv
                    .iter()
                    .flatten()
                    .all(|m| self.guards >> m.i & 1 != 0 && m.i != 7 && m.i != 15),
                Shape::Modify { is, .. } => is != 7 && is != 15,
                _ => true,
            })
        }

        // TRLC-LINKS: REQ-SIM-002
        /// ASTAT flag groups (ALU, multiplier) the inline code of `op` writes; `None` for a
        /// compute done by the interpreter (it may read any flag).
        fn flag_writes(&self, op: &Op) -> Option<(bool, bool)> {
            use sharc_isa::compute::AluOp;
            let c = match *op {
                Op::None => return Some((false, false)),
                Op::Compute(c) => c,
                Op::Short(s) => s.to_compute(),
                _ => return None,
            };
            let ff = self.mode.rnd.rnd32 && !self.mode.rnd.trunc;
            match c {
                Compute::Alu {
                    op: AluOp::Add | AluOp::Sub,
                    ..
                } => Some((true, false)),
                _ if ff => float_flag_writes(c),
                _ => None,
            }
        }

        // TRLC-LINKS: REQ-SIM-002
        /// Dead flag computations of the unchecked iteration, per instruction: (ALU dead,
        /// multiplier dead, history entry unread). Only for iterations that cannot leave early
        /// and bodies of at least five instructions (the condition history needs the flags of
        /// the last four; all flags are live at the end of an iteration).
        fn dead_flags(&self, ops: &[Uop]) -> Option<Vec<(bool, bool, bool)>> {
            let n = ops.len();
            if n < 5 || !self.bail_free(ops) {
                return None;
            }
            let mut out = vec![(false, false, false); n];
            let mut live = (true, true); // ALU, multiplier: live after the iteration
            for k in (0..n).rev() {
                let ring = k + 4 >= n;
                if ring {
                    live = (true, true);
                }
                out[k] = self.flag_liveness(&ops[k].insn.op, ring, &mut live);
            }
            Some(out)
        }

        // TRLC-LINKS: REQ-SIM-002
        /// The dead flag computations of `op` given the flags `live` after it (updated to
        /// those live before it); `ring`: its history entry is read.
        fn flag_liveness(
            &self,
            op: &Op,
            ring: bool,
            live: &mut (bool, bool),
        ) -> (bool, bool, bool) {
            match self.flag_writes(op) {
                Some((wa, wm)) => {
                    let d = (wa && !live.0, wm && !live.1, !ring);
                    if wa {
                        live.0 = false;
                    }
                    if wm {
                        live.1 = false;
                    }
                    d
                }
                None => {
                    // the interpreter may read any flag
                    *live = (true, true);
                    (false, false, !ring)
                }
            }
        }

        // TRLC-LINKS: REQ-SIM-002
        /// Checks for one move (no state changes); the values for its effects.
        fn check_move(&mut self, m: FMove, bail: Bail) -> Mv {
            let i = self.get(self.i[m.i as usize]);
            let md = if m.m == 0xFF {
                self.c32(m.imm as i64)
            } else {
                self.dag_ld(offset_of!(Dag, m), m.m)
            };
            let upd = DagUpd {
                ix: m.i,
                i,
                md,
                force: false,
            };
            if self.guards >> m.i & 1 != 0 {
                return self.guarded_move(m, upd, bail);
            }
            let a = if m.post { i } else { self.b.ins().iadd(i, md) };
            let (blk, s) = self.check_nw_ram(a, bail);
            if m.write {
                self.check_code_page(blk, s, bail);
            }
            let ni = if m.post {
                Some(self.dag_update(upd, bail))
            } else {
                None
            };
            let p = self.block_ptr(blk, s);
            Mv { m, p, ni }
        }

        // TRLC-LINKS: REQ-SIM-002
        /// A move through a guarded register: inside its RAM circular buffer for the whole call
        /// (`buffer_guards`), addressed from its host base without checks.
        fn guarded_move(&mut self, m: FMove, upd: DagUpd, bail: Bail) -> Mv {
            let ni = Some(self.dag_update(upd, bail));
            let off = self.b.ins().uextend(T64, upd.i);
            let off = self.b.ins().ishl_imm_u(off, 2);
            let base = self.b.ins().load(
                T64,
                fl(),
                self.ctx,
                disp(offset_of!(Ctx, ibase) + 8 * m.i as usize),
            );
            let p = self.b.ins().iadd(base, off);
            Mv { m, p, ni }
        }

        // TRLC-LINKS: REQ-SIM-002
        /// Normal-word space, RAM region (`InternalMem::nw32`, bounds `mem::ram_shorts` of the
        /// layout compiled for) and not an IMDW block, else
        /// bail; the block and short index of `a`.
        fn check_nw_ram(&mut self, a: Value, bail: Bail) -> (Value, Value) {
            let o = self.b.ins().iadd_imm_s(a, -0x8_0000);
            let out = self
                .b
                .ins()
                .icmp_imm_u(IntCC::UnsignedGreaterThanOrEqual, o, 0x8_0000);
            self.bail_if(out, bail.exit, bail.k);
            let blk = self.b.ins().ushr_imm_u(o, 17);
            let lo17 = self.b.ins().band_imm_u(o, 0x1_FFFF);
            let s = self.b.ins().ishl_imm_u(lo17, 1);
            let (lo, hi) = self.ram_bounds(blk);
            let below = self.b.ins().icmp(IntCC::UnsignedLessThan, s, lo);
            let above = self.b.ins().icmp(IntCC::UnsignedGreaterThanOrEqual, s, hi);
            let bad = self.b.ins().bor(below, above);
            self.bail_if(bad, bail.exit, bail.k);
            // SYSCTL.IMDW of the block
            let imdw = self
                .b
                .ins()
                .load(T32, fl(), self.ctx, disp(offset_of!(Ctx, imdw)));
            let sh = self.b.ins().ushr(imdw, blk);
            let bit = self.b.ins().band_imm_u(sh, 1);
            self.bail_if(bit, bail.exit, bail.k);
            (blk, s)
        }

        // TRLC-LINKS: REQ-SIM-002
        /// Inclusive `(lo, hi)` SRAM short bounds of internal block `blk` from `self.chip`.
        /// Emits a single select when blocks 0/1 and 2/3 share bounds (all current chips)
        /// and a 4-way select for asymmetric future chips.
        fn ram_bounds(&mut self, blk: Value) -> (Value, Value) {
            let b = self.chip.spec().mem.blocks;
            if b[0].ram == b[1].ram && b[2].ram == b[3].ram {
                let low = self.b.ins().icmp_imm_u(IntCC::UnsignedLessThan, blk, 2);
                let lo_a = self.c32(b[0].ram.0 as i64);
                let lo_b = self.c32(b[2].ram.0 as i64);
                let hi_a = self.c32(b[0].ram.1 as i64);
                let hi_b = self.c32(b[2].ram.1 as i64);
                return (
                    self.b.ins().select(low, lo_a, lo_b),
                    self.b.ins().select(low, hi_a, hi_b),
                );
            }
            let sel = |g: &mut Self, vals: [usize; 4]| {
                let b0 = g.b.ins().icmp_imm_u(IntCC::Equal, blk, 0);
                let b2 = g.b.ins().icmp_imm_u(IntCC::Equal, blk, 2);
                let low = g.b.ins().icmp_imm_u(IntCC::UnsignedLessThan, blk, 2);
                let v = vals.map(|x| g.c32(x as i64));
                let p01 = g.b.ins().select(b0, v[0], v[1]);
                let p23 = g.b.ins().select(b2, v[2], v[3]);
                g.b.ins().select(low, p01, p23)
            };
            (sel(self, b.map(|x| x.ram.0)), sel(self, b.map(|x| x.ram.1)))
        }

        // TRLC-LINKS: REQ-SIM-002
        /// A store to a page holding predecoded code: general path (new code generation).
        fn check_code_page(&mut self, blk: Value, s: Value, bail: Bail) {
            let page = self.b.ins().ishl_imm_u(blk, 10);
            let ps = self.b.ins().ushr_imm_u(s, 8);
            let p = self.b.ins().iadd(page, ps);
            let wi = self.b.ins().ushr_imm_u(p, 6);
            let wi = self.b.ins().uextend(T64, wi);
            let wo = self.b.ins().ishl_imm_u(wi, 3);
            let wa = self.b.ins().iadd(self.code, wo);
            let w = self.b.ins().load(T64, fl(), wa, 0);
            let pb = self.b.ins().band_imm_u(p, 63);
            let pb = self.b.ins().uextend(T64, pb);
            let sh = self.b.ins().ushr(w, pb);
            let bit = self.b.ins().band_imm_u(sh, 1);
            self.bail_if(bit, bail.exit, bail.k);
        }

        // TRLC-LINKS: REQ-SIM-002
        /// The host address of short `s` of block `blk`: the block base selected among the
        /// four (no load).
        fn block_ptr(&mut self, blk: Value, s: Value) -> Value {
            let b1 = self.b.ins().icmp_imm_u(IntCC::Equal, blk, 1);
            let b2 = self.b.ins().icmp_imm_u(IntCC::Equal, blk, 2);
            let b3 = self.b.ins().icmp_imm_u(IntCC::Equal, blk, 3);
            let base = self.b.ins().select(b1, self.mem[1], self.mem[0]);
            let base = self.b.ins().select(b2, self.mem[2], base);
            let base = self.b.ins().select(b3, self.mem[3], base);
            let so = self.b.ins().uextend(T64, s);
            let so = self.b.ins().ishl_imm_u(so, 1);
            self.b.ins().iadd(base, so)
        }

        // TRLC-LINKS: REQ-SIM-002
        /// `Core::dag_update`: circular when L != 0 and (CBUFEN or `force`). A wrap of I7/I15
        /// (an interrupt) takes the general path.
        fn dag_update(&mut self, d: DagUpd, bail: Bail) -> Value {
            let DagUpd { ix, i, md, force } = d;
            let l = self.dag_ld(offset_of!(Dag, l), ix);
            let bb = self.dag_ld(offset_of!(Dag, b), ix);
            let lin = self.b.ins().iadd(i, md);
            // signed 64-bit arithmetic as in Core::circ
            let i64v = self.b.ins().uextend(T64, i);
            let m64 = self.b.ins().sextend(T64, md);
            let n = self.b.ins().iadd(i64v, m64);
            let b64 = self.b.ins().uextend(T64, bb);
            let l64 = self.b.ins().uextend(T64, l);
            let end = self.b.ins().iadd(b64, l64);
            let mneg = self.b.ins().icmp_imm_s(IntCC::SignedLessThan, md, 0);
            let over = self.b.ins().icmp(IntCC::SignedGreaterThanOrEqual, n, end);
            let under = self.b.ins().icmp(IntCC::SignedLessThan, n, b64);
            let wrap = self.b.ins().select(mneg, under, over);
            let nl = self.b.ins().isub(n, l64);
            let nh = self.b.ins().iadd(n, l64);
            let adj = self.b.ins().select(mneg, nh, nl);
            let wv = self.b.ins().select(wrap, adj, n);
            let wv = self.b.ins().ireduce(T32, wv);
            let lnz = self.b.ins().icmp_imm_u(IntCC::NotEqual, l, 0);
            let on = if force { lnz } else { self.cbuf_on(lnz) };
            if ix == 7 || ix == 15 {
                let w = self.b.ins().band(on, wrap);
                self.bail_if(w, bail.exit, bail.k);
            }
            self.b.ins().select(on, wv, lin)
        }

        // TRLC-LINKS: REQ-SIM-002
        /// `lnz` (L != 0) and MODE1.CBUFEN.
        fn cbuf_on(&mut self, lnz: Value) -> Value {
            let cb = self
                .b
                .ins()
                .load(T32, fl(), self.ctx, disp(offset_of!(Ctx, cbuf)));
            let cbz = self.b.ins().icmp_imm_u(IntCC::NotEqual, cb, 0);
            self.b.ins().band(lnz, cbz)
        }

        // TRLC-LINKS: REQ-SIM-002
        /// The 32-bit field of data register `n` (bits 39-8) and the raw 40-bit value.
        fn reg(&mut self, n: u8) -> (Value, Value) {
            let v = self.get(self.r[self.cur][(n & 15) as usize]);
            let f = self.b.ins().ushr_imm_u(v, 8);
            let f = self.b.ins().ireduce(T32, f);
            (f, v)
        }
        // TRLC-LINKS: REQ-SIM-002
        fn set_reg32(&mut self, n: u8, v: Value) {
            let w = self.b.ins().uextend(T64, v);
            let w = self.b.ins().ishl_imm_u(w, 8);
            self.set(self.r[self.cur][(n & 15) as usize], w);
        }
        // TRLC-LINKS: REQ-SIM-002
        fn flag(&mut self, c: Value, bit: u32) -> Value {
            let w = self.b.ins().uextend(T32, c);
            self.b.ins().imul_imm_s(w, bit as i64)
        }
        // TRLC-LINKS: REQ-SIM-002
        /// ASTAT = (ASTAT & !clear) | f
        fn put_astat(&mut self, clear: u32, f: Value) {
            let mut clear = clear;
            if self.skip_alu {
                clear &= !A::ALU;
            }
            if self.skip_mul {
                clear &= !A::MUL;
            }
            if clear == 0 {
                return;
            }
            let f = self.b.ins().band_imm_u(f, clear as i64);
            let a = self.get(self.astat[self.cur]);
            let a = self.b.ins().band_imm_u(a, (!clear) as i64);
            let a = self.b.ins().bor(a, f);
            self.set(self.astat[self.cur], a);
        }

        // TRLC-LINKS: REQ-SIM-002
        /// Fixed-point add or subtract (alu::fixed Add/Sub, PGR 11-2/11-3): result, ALU flags,
        /// overflow.
        fn fixed_addsub(&mut self, x: Value, y: Value, sub: bool) -> (Value, Value, Value) {
            let (y, cin) = if sub {
                (self.b.ins().bnot(y), 1)
            } else {
                (y, 0)
            };
            let x64 = self.b.ins().uextend(T64, x);
            let y64 = self.b.ins().uextend(T64, y);
            let w = self.b.ins().iadd(x64, y64);
            let w = self.b.ins().iadd_imm_s(w, cin);
            let r = self.b.ins().ireduce(T32, w);
            let hi = self.b.ins().ushr_imm_u(w, 32);
            let c = self.b.ins().icmp_imm_u(IntCC::NotEqual, hi, 0);
            let xl = self.b.ins().band_imm_u(x, 0x7FFF_FFFF);
            let yl = self.b.ins().band_imm_u(y, 0x7FFF_FFFF);
            let s31 = self.b.ins().iadd(xl, yl);
            let s31 = self.b.ins().iadd_imm_s(s31, cin);
            let c31 = self.b.ins().ushr_imm_u(s31, 31);
            let cu = self.b.ins().uextend(T32, c);
            let v = self.b.ins().bxor(cu, c31);
            let v = self.b.ins().icmp_imm_u(IntCC::NotEqual, v, 0);
            let r = if self.mode.alusat {
                let neg = self.b.ins().icmp_imm_s(IntCC::SignedLessThan, x, 0);
                let mx = self.c32(0x7FFF_FFFF);
                let mn = self.c32(0x8000_0000u32 as i64);
                let satv = self.b.ins().select(neg, mn, mx);
                self.b.ins().select(v, satv, r)
            } else {
                r
            };
            let z = self.b.ins().icmp_imm_u(IntCC::Equal, r, 0);
            let n = self.b.ins().ushr_imm_u(r, 31);
            let fz = self.flag(z, A::AZ);
            let fv = self.flag(v, A::AV);
            let fc = self.flag(c, A::AC);
            let fnn = self.b.ins().imul_imm_s(n, A::AN as i64);
            let f = self.b.ins().bor(fz, fv);
            let f = self.b.ins().bor(f, fc);
            let f = self.b.ins().bor(f, fnn);
            (r, f, v)
        }

        // TRLC-LINKS: REQ-SIM-002
        /// RND32 round-to-nearest float add/subtract/multiply on host floats (float::fast32):
        /// (result bits, ok). `ok` is false for 40-bit operands, NaN or infinite operands,
        /// overflow, and results at the underflow boundary; the caller then uses the exact path.
        fn float_fast(&mut self, xv: Value, yv: Value, op: u8) -> (Value, Value) {
            let lo = self.b.ins().bor(xv, yv);
            let lo = self.b.ins().band_imm_u(lo, 0xFF);
            let ok = self.b.ins().icmp_imm_u(IntCC::Equal, lo, 0);
            // NaN or infinite operands give a NaN or infinite result, which the result check
            // below sends to the exact path; denormal operands are flushed to zero
            let mut ops = Vec::new();
            for v in [xv, yv] {
                let b = self.b.ins().ushr_imm_u(v, 8);
                let b = self.b.ins().ireduce(T32, b);
                let e = self.b.ins().band_imm_u(b, 0x7F80_0000);
                let den = self.b.ins().icmp_imm_u(IntCC::Equal, e, 0);
                let sz = self.b.ins().band_imm_u(b, 0x8000_0000u32 as i64);
                let b = self.b.ins().select(den, sz, b);
                ops.push(b);
            }
            let fa = self
                .b
                .ins()
                .bitcast(types::F32, MemFlagsData::new(), ops[0]);
            let fb = self
                .b
                .ins()
                .bitcast(types::F32, MemFlagsData::new(), ops[1]);
            let r = match op {
                0 => self.b.ins().fadd(fa, fb),
                1 => self.b.ins().fsub(fa, fb),
                _ => self.b.ins().fmul(fa, fb),
            };
            let rb = self.b.ins().bitcast(T32, MemFlagsData::new(), r);
            let m = self.b.ins().band_imm_u(rb, 0x7FFF_FFFF);
            let zero = self.b.ins().icmp_imm_u(IntCC::Equal, m, 0);
            // 0x00800000 < m < 0x7F800000 in one unsigned compare
            let mo = self.b.ins().iadd_imm_s(m, -0x0080_0001);
            let normal =
                self.b
                    .ins()
                    .icmp_imm_u(IntCC::UnsignedLessThan, mo, 0x7F80_0000 - 0x0080_0001);
            let zok = if op == 2 {
                // a product of nonzero operands that rounds to zero underflowed
                let az = self.b.ins().band_imm_u(ops[0], 0x7FFF_FFFF);
                let bz = self.b.ins().band_imm_u(ops[1], 0x7FFF_FFFF);
                let az = self.b.ins().icmp_imm_u(IntCC::Equal, az, 0);
                let bz = self.b.ins().icmp_imm_u(IntCC::Equal, bz, 0);
                let anyz = self.b.ins().bor(az, bz);
                self.b.ins().band(zero, anyz)
            } else {
                zero
            };
            let rok = self.b.ins().bor(normal, zok);
            let ok = self.b.ins().band(ok, rok);
            (rb, ok)
        }

        // TRLC-LINKS: REQ-SIM-002
        /// Float ALU flags of a fast result (float_flags without exceptions).
        fn falu_flags(&mut self, rb: Value) -> Value {
            let m = self.b.ins().band_imm_u(rb, 0x7FFF_FFFF);
            let z = self.b.ins().icmp_imm_u(IntCC::Equal, m, 0);
            let fz = self.flag(z, A::AZ);
            let n = self.b.ins().ushr_imm_u(rb, 31);
            let fnn = self.b.ins().imul_imm_s(n, A::AN as i64);
            let f = self.b.ins().bor(fz, fnn);
            self.b.ins().bor_imm_u(f, A::AF as i64)
        }

        // TRLC-LINKS: REQ-SIM-002
        /// Emit the compute inline when it is one of the common shapes; false otherwise. Inline
        /// float arithmetic uses the interpreter at run time for the cases `float_fast` rejects.
        fn inline_compute(&mut self, op: &Op) -> bool {
            use sharc_isa::compute::{AluOp, MfAlu, MfMul, MulOp};
            let Some(c) = compute_of(op) else {
                return false;
            };
            let fast_float = self.mode.rnd.rnd32 && !self.mode.rnd.trunc;
            match c {
                Compute::Alu {
                    op: AluOp::Add | AluOp::Sub,
                    ..
                } => self.inline_addsub(c),
                Compute::Alu {
                    op: AluOp::FAdd | AluOp::FSub,
                    ..
                } if fast_float => self.inline_faddsub(c),
                Compute::Mul {
                    op: MulOp::FMul, ..
                } if fast_float => self.inline_fmul(c),
                Compute::MulAlu {
                    mul: MfMul::FMul,
                    alu: MfAlu::FAdd | MfAlu::FSub,
                    ..
                } if fast_float => self.inline_fmul_faddsub(c),
                _ => false,
            }
        }

        // TRLC-LINKS: REQ-SIM-002
        /// Fixed-point `Rn = Rx +/- Ry`.
        fn inline_addsub(&mut self, c: Compute) -> bool {
            let Compute::Alu { op, rn, rx, ry } = c else {
                return false;
            };
            let (x, _) = self.reg(rx);
            let (y, _) = self.reg(ry);
            let sub = op == sharc_isa::compute::AluOp::Sub;
            let (r, f, v) = self.fixed_addsub(x, y, sub);
            self.put_astat(A::ALU, f);
            // STKY lives in memory (only overflow sets AOS)
            let pe = self.pe_p();
            let st = self.b.ins().load(T32, fl(), pe, disp(offset_of!(Pe, stky)));
            let aos = self.flag(v, S::AOS);
            let st = self.b.ins().bor(st, aos);
            self.b.ins().store(fl(), st, pe, disp(offset_of!(Pe, stky)));
            self.set_reg32(rn, r);
            true
        }

        // TRLC-LINKS: REQ-SIM-002
        /// Float `Fn = Fx +/- Fy` (the interpreter for the cases `float_fast` rejects).
        fn inline_faddsub(&mut self, c: Compute) -> bool {
            let Compute::Alu { op, rn, rx, ry } = c else {
                return false;
            };
            let (_, xv) = self.reg(rx);
            let (_, yv) = self.reg(ry);
            let sub = op == sharc_isa::compute::AluOp::FSub;
            let (rb, ok) = self.float_fast(xv, yv, sub as u8);
            self.split(op_ptr(op_of(c)), ok, |g| {
                let f = g.falu_flags(rb);
                g.put_astat(A::ALU, f);
                g.set_reg32(rn, rb);
            });
            true
        }

        // TRLC-LINKS: REQ-SIM-002
        /// Float `Fn = Fx * Fy`.
        fn inline_fmul(&mut self, c: Compute) -> bool {
            let Compute::Mul { rn, rx, ry, .. } = c else {
                return false;
            };
            let (_, xv) = self.reg(rx);
            let (_, yv) = self.reg(ry);
            let (rb, ok) = self.float_fast(xv, yv, 2);
            self.split(op_ptr(op_of(c)), ok, |g| {
                let n = g.b.ins().ushr_imm_u(rb, 31);
                let fm = g.b.ins().imul_imm_s(n, A::MN as i64);
                g.put_astat(A::MUL, fm);
                g.set_reg32(rn, rb);
            });
            true
        }

        // TRLC-LINKS: REQ-SIM-002
        /// Multifunction float `Fm = Fxm * Fym, Fa = Fxa +/- Fya`.
        fn inline_fmul_faddsub(&mut self, c: Compute) -> bool {
            let Compute::MulAlu {
                alu,
                rm,
                ra,
                xm,
                ym,
                xa,
                ya,
                ..
            } = c
            else {
                return false;
            };
            let (_, xmv) = self.reg(xm);
            let (_, ymv) = self.reg(ym);
            let (_, xav) = self.reg(xa);
            let (_, yav) = self.reg(ya);
            let (pm, okm) = self.float_fast(xmv, ymv, 2);
            let sub = alu == sharc_isa::compute::MfAlu::FSub;
            let (pa, oka) = self.float_fast(xav, yav, sub as u8);
            let ok = self.b.ins().band(okm, oka);
            self.split(op_ptr(op_of(c)), ok, |g| {
                let n = g.b.ins().ushr_imm_u(pm, 31);
                let fm = g.b.ins().imul_imm_s(n, A::MN as i64);
                let fa = g.falu_flags(pa);
                let f = g.b.ins().bor(fm, fa);
                g.put_astat(A::ALU | A::MUL, f);
                // the ALU result wins on a shared destination
                g.set_reg32(rm, pm);
                g.set_reg32(ra, pa);
            });
            true
        }

        // TRLC-LINKS: REQ-SIM-002
        /// `fast` when `ok`, else the interpreter's compute.
        fn split(&mut self, op: *const Op, ok: Value, fast: impl FnOnce(&mut Self)) {
            let fb = self.b.create_block();
            let sb = self.b.create_block();
            let join = self.b.create_block();
            self.b.ins().brif(ok, fb, &[], sb, &[]);
            self.b.switch_to_block(fb);
            fast(self);
            self.b.ins().jump(join, &[]);
            self.b.switch_to_block(sb);
            self.call_compute(op);
            self.b.ins().jump(join, &[]);
            self.b.switch_to_block(join);
        }

        // TRLC-LINKS: REQ-SIM-002
        /// The code of one instruction: checks (no state changes yet), effects, loop count,
        /// condition history, cycles and budget.
        fn insn(&mut self, u: &Uop, at: InsnGen) {
            let bail = Bail {
                exit: at.exit,
                k: at.k as u32,
            };
            let ck = self.insn_checks(u, bail);
            self.insn_effects(u, &ck);
            // ---- loop end: count down
            let mut cnt = self.get(self.cnt);
            if at.dec {
                cnt = self.b.ins().iadd_imm_s(cnt, -1);
                self.set(self.cnt, cnt);
            }
            self.push_history(at.k, cnt);
            self.charge(at, ck.extra);
        }

        // TRLC-LINKS: REQ-SIM-002
        /// The checks of the instruction's moves and MODIFY; the DM/PM same-block stall.
        fn insn_checks(&mut self, u: &Uop, bail: Bail) -> Checked {
            let mut ck = Checked {
                mvs: Vec::new(),
                extra: None,
                modify: None,
            };
            match u.shape {
                Shape::Moves(mv) => {
                    if let [Some(a), Some(c)] = mv {
                        ck.extra = Some(self.pair_conflict(a, c, bail));
                    }
                    // DM (DAG1) before PM, as in `exec`
                    for m in mv.into_iter().flatten() {
                        let x = self.check_move(m, bail);
                        ck.mvs.push(x);
                    }
                }
                Shape::Modify { is, id, m, imm } => {
                    let i = self.get(self.i[is as usize]);
                    let md = match m {
                        Some(m) => self.dag_ld(offset_of!(Dag, m), m),
                        None => self.c32(imm as i64),
                    };
                    let upd = DagUpd {
                        ix: is,
                        i,
                        md,
                        force: true,
                    };
                    let v = self.dag_update(upd, bail);
                    ck.modify = Some((id, v));
                }
                _ => {}
            }
            ck
        }

        // TRLC-LINKS: REQ-SIM-002
        /// DM/PM same-block conflict on the index registers (`Sharc::hazards`); both must be
        /// normal-word addresses here. One cycle when the blocks match.
        fn pair_conflict(&mut self, a: FMove, c: FMove, bail: Bail) -> Value {
            let ia = self.get(self.i[a.i as usize]);
            let ic = self.get(self.i[c.i as usize]);
            let oa = self.b.ins().iadd_imm_s(ia, -0x8_0000);
            let oc = self.b.ins().iadd_imm_s(ic, -0x8_0000);
            let ba = self
                .b
                .ins()
                .icmp_imm_u(IntCC::UnsignedGreaterThanOrEqual, oa, 0x8_0000);
            let bc = self
                .b
                .ins()
                .icmp_imm_u(IntCC::UnsignedGreaterThanOrEqual, oc, 0x8_0000);
            let bad = self.b.ins().bor(ba, bc);
            self.bail_if(bad, bail.exit, bail.k);
            let xa = self.b.ins().ushr_imm_u(oa, 17);
            let xc = self.b.ins().ushr_imm_u(oc, 17);
            let same = self.b.ins().icmp(IntCC::Equal, xa, xc);
            self.b.ins().uextend(T64, same)
        }

        // TRLC-LINKS: REQ-SIM-002
        /// The effects: memory (registers as before the instruction), compute, register loads
        /// (PM, then DM: DM wins), index updates. SIMD: PEy's register moves at the next
        /// normal-word address (4 bytes on).
        fn insn_effects(&mut self, u: &Uop, ck: &Checked) {
            let pes = if self.simd { 2 } else { 1 };
            let mut loads: Vec<(usize, u8, Value)> = Vec::new();
            for x in &ck.mvs {
                for q in 0..pes {
                    loads.extend(self.move_memory(x, q));
                }
            }
            let xfer: Vec<Value> = if let Shape::Xfer { src, .. } = u.shape {
                (0..pes)
                    .map(|q| self.get(self.r[q][src as usize]))
                    .collect()
            } else {
                Vec::new()
            };
            self.run_computes(&u.insn.op, pes);
            self.set_transfers(u, xfer, pes);
            for (q, reg, v) in loads.into_iter().rev() {
                self.cur = q;
                self.set_reg32(reg, v);
            }
            self.cur = 0;
            self.commit_index(ck);
        }

        // TRLC-LINKS: REQ-SIM-002
        /// The memory access of move `x` in PE `q`: a store now, or the load to commit.
        fn move_memory(&mut self, x: &Mv, q: usize) -> Option<(usize, u8, Value)> {
            self.cur = q;
            let off = 4 * q as i32;
            if x.m.write {
                let (v, _) = self.reg(x.m.reg);
                self.b.ins().store(fl(), v, x.p, off);
                None
            } else {
                let v = self.b.ins().load(T32, fl(), x.p, off);
                Some((q, x.m.reg, v))
            }
        }

        // TRLC-LINKS: REQ-SIM-002
        /// The compute in each PE: inline, or the interpreter's.
        fn run_computes(&mut self, op: &Op, pes: usize) {
            for q in 0..pes {
                self.cur = q;
                if *op != Op::None && !self.inline_compute(op) {
                    self.call_compute(op);
                }
            }
        }

        // TRLC-LINKS: REQ-SIM-002
        /// The destination of a data register transfer (`xfer`: the sources read before the
        /// compute) or of an immediate load, in each PE.
        fn set_transfers(&mut self, u: &Uop, xfer: Vec<Value>, pes: usize) {
            if let Shape::Xfer { dst, .. } = u.shape {
                self.set_xfer(dst, xfer);
            }
            if let Shape::LoadImm(d, data) = u.shape {
                self.set_load_imm(d, data, pes);
            }
        }

        // TRLC-LINKS: REQ-SIM-002
        /// Data register `dst` takes `xfer` in each PE.
        fn set_xfer(&mut self, dst: u8, xfer: Vec<Value>) {
            for (q, v) in xfer.into_iter().enumerate() {
                self.set(self.r[q][dst as usize], v);
            }
        }

        // TRLC-LINKS: REQ-SIM-002
        /// Data register `d` takes `data` in each PE.
        fn set_load_imm(&mut self, d: sharc_isa::Ureg, data: u32, pes: usize) {
            let v = self.c64((data as i64) << 8);
            for q in 0..pes {
                self.set(self.r[q][d.index() as usize], v);
            }
        }

        // TRLC-LINKS: REQ-SIM-002
        /// The index register updates: post-modifies, then MODIFY.
        fn commit_index(&mut self, ck: &Checked) {
            for x in &ck.mvs {
                if let Some(ni) = x.ni {
                    self.set(self.i[x.m.i as usize], ni);
                }
            }
            if let Some((id, v)) = ck.modify {
                self.set(self.i[id as usize], v);
            }
        }

        // TRLC-LINKS: REQ-SIM-002
        /// Condition history: ASTAT | CURLCNTR << 32, newest first, for body position `k`.
        fn push_history(&mut self, k: usize, cnt: Value) {
            let astat = self.get(self.astat[0]);
            let a64 = self.b.ins().uextend(T64, astat);
            let c64 = self.b.ins().uextend(T64, cnt);
            let c64 = self.b.ins().ishl_imm_u(c64, 32);
            let e = self.b.ins().bor(a64, c64);
            let p = self.get(self.pushed);
            let ey = if self.simd {
                let ay = self.get(self.astat[1]);
                Some(self.b.ins().uextend(T64, ay))
            } else {
                None
            };
            if self.skip_ring {
                // never read: the iteration ends after four more entries
            } else if self.n >= 4 {
                // the last four executed instructions are distinct body positions
                self.store_ring_at(k, (e, ey));
            } else {
                self.store_ring_next(p, (e, ey));
            }
            let p = self.b.ins().iadd_imm_s(p, 1);
            self.set(self.pushed, p);
        }

        // TRLC-LINKS: REQ-SIM-002
        /// The history entry of body position `k` (bodies of four or more instructions).
        fn store_ring_at(&mut self, k: usize, (e, ey): (Value, Option<Value>)) {
            self.b
                .ins()
                .store(fl(), e, self.ctx, disp(offset_of!(Ctx, ringp) + 8 * k));
            if let Some(ey) = ey {
                self.b
                    .ins()
                    .store(fl(), ey, self.ctx, disp(offset_of!(Ctx, ringpy) + 8 * k));
            }
        }

        // TRLC-LINKS: REQ-SIM-002
        /// The history entry at ring position `p & 3`.
        fn store_ring_next(&mut self, p: Value, (e, ey): (Value, Option<Value>)) {
            let ri = self.b.ins().band_imm_u(p, 3);
            let ri = self.b.ins().ishl_imm_u(ri, 3);
            let ra = self.b.ins().iadd(self.ctx, ri);
            self.b.ins().store(fl(), e, ra, disp(offset_of!(Ctx, ring)));
            if let Some(ey) = ey {
                self.b
                    .ins()
                    .store(fl(), ey, ra, disp(offset_of!(Ctx, ringy)));
            }
        }

        // TRLC-LINKS: REQ-SIM-002
        /// Cycles and budget: charge the instruction (and the same-block stall `extra`); in
        /// the checked iteration leave when the budget is used up.
        fn charge(&mut self, at: InsnGen, extra: Option<Value>) {
            let rem = self.get(self.rem);
            self.set(self.start, rem);
            let mut rem = self.b.ins().iadd_imm_s(rem, -(at.cost as i64));
            if let Some(x) = extra {
                rem = self.b.ins().isub(rem, x);
            }
            self.set(self.rem, rem);
            if !at.check {
                return;
            }
            let done = self
                .b
                .ins()
                .icmp_imm_s(IntCC::SignedLessThanOrEqual, rem, 0);
            if at.last {
                // iteration complete: count it before leaving
                let next = self.b.create_block();
                let out = self.b.create_block();
                self.b.ins().brif(done, out, &[], next, &[]);
                self.b.switch_to_block(out);
                let z = self.c32(0);
                self.b.ins().jump(at.exit, &[z.into()]);
                self.b.switch_to_block(next);
            } else {
                self.bail_if(done, at.exit, at.k as u32 + 1);
            }
        }
    }
}
