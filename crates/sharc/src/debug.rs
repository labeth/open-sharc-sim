// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Debugger back end shared by the DAP server, the CLI debugger and the GDB stub: breakpoints by
//! address, source line or function, instruction/line/over/out stepping, the call stack of the
//! open toolchain's ABI, registers in groups (PEx, PEy, MR, DAG, sequencer, status), memory by
//! address view and width (`memview`), and disassembly, for the ADSP-2146x and the ADSP-2156x:
//! [`Debugger::load_program`] sets up the core the executable was linked for.
//!
//! Call stack (sharc-cc ABI, `open-sharc-toolchain/docs/abi.md`): I6 is the frame pointer,
//! DM(I6) holds the caller's I6 and DM(I6 - 1) the return address - 1. Frames are walked while
//! the saved values point into memory and code.

use crate::elf::{self, DebugInfo};
use crate::exec::{Sharc, Stop};
use crate::mem::{self, SharcBus, Space, Width};
use crate::mul::sx80;
use sharc_isa::target::{self, Cpu};
use sharc_isa::{Kind, Ureg};

/// How to step.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum StepKind {
    /// One instruction.
    Instruction,
    /// Until the source line changes (entering calls).
    Line,
    /// Until the source line changes in this frame or a caller (calls run to completion).
    Over,
    /// Until the current function returns.
    Out,
}

/// Why execution stopped, for front ends.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Halt {
    Step,
    Breakpoint(u32),
    /// The core idles with nothing scheduled, or the program ended.
    Idle,
    /// The cycle budget ran out (a front end may continue).
    Budget,
    Error(String),
}

/// One call-stack frame.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Frame {
    pub pc: u32,
    pub function: Option<String>,
    pub file: Option<String>,
    pub line: Option<u32>,
    /// Frame pointer (I6) of this frame.
    pub fp: u32,
}

/// Where a line step started: its kind, the call depth and the source line.
struct StepFrom {
    kind: StepKind,
    depth: (u32, i64),
    line: Option<(String, u32)>,
}

// TRLC-LINKS: REQ-SIM-043
/// A data register: 40 bits, with its fixed and float readings.
fn d40_view(n: &str, v: u64) -> RegView {
    RegView {
        name: n.into(),
        value: v,
        bits: 40,
        text: format!(
            "{:#012x}  fix {}  flt {}",
            v,
            (v >> 8) as u32 as i32,
            crate::memview::float_text(v)
        ),
    }
}

// TRLC-LINKS: REQ-SIM-043
/// A 32-bit register.
fn w32_view(n: String, v: u32) -> RegView {
    RegView {
        name: n,
        value: v as u64,
        bits: 32,
        text: format!("{v:#010x}"),
    }
}

// TRLC-LINKS: REQ-SIM-043
/// An 80-bit MR register.
fn mr_view(n: &str, v: u128) -> RegView {
    RegView {
        name: n.into(),
        value: v as u64,
        bits: 80,
        text: format!("{:#022x} ({})", v, sx80(v)),
    }
}

/// A register shown to a user.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct RegView {
    pub name: String,
    pub value: u64,
    /// Bits of `value` (32, 40, 64, 80).
    pub bits: u32,
    /// Human-readable rendering (hex, and float for data registers).
    pub text: String,
}

/// How [`Debugger::load_program`] sets up the core.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Setup {
    /// The chip, whatever the executable says; `None`: the one it was linked for.
    pub chip: Option<sharc_chip::Chip>,
    /// Optional toolchain [`Cpu`] override (superseded by `chip` when set).
    pub cpu: Option<Cpu>,
    /// The core clock in Hz; `None`: [`default_cclk_for`].
    pub cclk: Option<u64>,
}

// TRLC-LINKS: REQ-SIM-043
/// The core clock of the fastest speed grade of `chip`, from [`sharc_chip::ClockSpec`].
pub fn default_cclk_for(chip: sharc_chip::Chip) -> u64 {
    chip.spec().clock.default_cclk_hz
}

// TRLC-LINKS: REQ-SIM-043
/// The core clock of the fastest speed grade of `cpu`.
pub fn default_cclk(cpu: Cpu) -> u64 {
    let chip =
        sharc_chip::Chip::from_elf_flags(cpu.elf_family()).unwrap_or(sharc_chip::Chip::Adsp21469);
    default_cclk_for(chip)
}

impl Setup {
    // TRLC-LINKS: REQ-SIM-043
    /// Resolved chip override from `self.chip` or `self.cpu`.
    pub fn selected_chip(self) -> Option<sharc_chip::Chip> {
        self.chip.or_else(|| {
            self.cpu
                .and_then(|c| sharc_chip::Chip::from_elf_flags(c.elf_family()))
        })
    }

    // TRLC-LINKS: REQ-SIM-043
    /// A core of processor `chip`.
    pub fn core_for(self, chip: sharc_chip::Chip) -> Sharc {
        let mut s = Sharc::new(self.cclk.unwrap_or(default_cclk_for(chip)));
        if chip != s.chip() {
            s.set_chip(chip);
        }
        s
    }

    // TRLC-LINKS: REQ-SIM-043
    /// A core of processor `cpu`.
    pub fn core(self, cpu: Cpu) -> Sharc {
        let chip = sharc_chip::Chip::from_elf_flags(cpu.elf_family())
            .unwrap_or(sharc_chip::Chip::Adsp21469);
        self.core_for(chip)
    }
}

/// A debugging session on one core.
// TRLC-LINKS: REQ-SIM-040
#[derive(Debug)]
pub struct Debugger {
    pub sim: Sharc,
    pub info: Option<DebugInfo>,
    /// Source breakpoints: (file as given, line, resolved addresses).
    pub line_bps: Vec<(String, u32, Vec<u32>)>,
    /// Function breakpoints.
    pub fn_bps: Vec<(String, Option<u32>)>,
    /// Address breakpoints set by address.
    pub addr_bps: Vec<u32>,
    /// The core `load_program` sets up.
    pub setup: Setup,
    /// The widest format of `double` and `long double` the program was built with (32, 40 or 64
    /// bits), when the executable says.
    pub double_bits: Option<u32>,
}

impl Debugger {
    // TRLC-LINKS: REQ-SIM-043
    pub fn new(sim: Sharc) -> Debugger {
        Debugger {
            sim,
            info: None,
            line_bps: vec![],
            fn_bps: vec![],
            addr_bps: vec![],
            setup: Setup::default(),
            double_bits: None,
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Load an executable (sections, entry point, debug info) into the core as it is.
    pub fn load_elf(&mut self, bytes: &[u8]) -> Result<(), String> {
        let o = elf::parse(bytes)?;
        if bytes.get(18..20) == Some(&[0x85, 0]) {
            elf::dxe::validate_load(&self.sim, &o)?;
        }
        self.load_object(&o)
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Load an executable, on a new core when this one is not the processor asked for
    /// (`setup`) or, without one, the processor the executable was linked for (if it says).
    pub fn load_program(&mut self, bytes: &[u8]) -> Result<(), String> {
        self.load_program_with_dxe_options(bytes, &elf::dxe::Options::default())
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Load with explicit DXE reservation/device declarations. Open ELF is unchanged.
    /// A DXE device declaration must agree with the debugger's chip selection.
    pub fn load_program_with_dxe_options(
        &mut self,
        bytes: &[u8],
        options: &elf::dxe::Options,
    ) -> Result<(), String> {
        let dxe = bytes.get(18..20) == Some(&[0x85, 0]);
        let setup_chip = self.setup.selected_chip();
        let o = if dxe {
            if setup_chip.zip(options.chip).is_some_and(|(a, b)| a != b) {
                return Err("conflicting DXE device selections".into());
            }
            elf::dxe::parse(
                bytes,
                &elf::dxe::Options {
                    chip: setup_chip.or(options.chip),
                    no_init: options.no_init.clone(),
                    zero_fill: options.zero_fill.clone(),
                    entry: options.entry,
                },
            )?
        } else {
            elf::parse(bytes)?
        };
        let now = self.sim.chip();
        let chip = setup_chip.or(elf::chip_of(&o)).unwrap_or(now);
        // Keep the old session intact until the replacement has validated and loaded.
        let mut replacement = (chip != now).then(|| {
            let mut sim = self.setup.core_for(chip);
            sim.strict = self.sim.strict;
            sim
        });
        let sim = replacement.as_mut().unwrap_or(&mut self.sim);
        let info = if dxe {
            elf::dxe::validate_load(sim, &o)?;
            // Debug information is fallible too; parse it before changing RAM/PC.
            let info = DebugInfo::from_object(&o)?;
            elf::load_object(sim, &o)?;
            elf::start(sim, &o);
            info
        } else {
            elf::load_parsed(sim, &o)?
        };
        if let Some(sim) = replacement {
            self.sim = sim;
        }
        self.info = Some(info);
        let (double, long_double) = sharc_obj::float_abi_of(o.flags);
        self.double_bits = Some(double.max(long_double)).filter(|&b| b != 0);
        self.sync_breakpoints();
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-043
    fn load_object(&mut self, o: &sharc_obj::Object) -> Result<(), String> {
        self.info = Some(elf::load_parsed(&mut self.sim, o)?);
        let (double, long_double) = sharc_obj::float_abi_of(o.flags);
        self.double_bits = Some(double.max(long_double)).filter(|&b| b != 0);
        self.sync_breakpoints();
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-043
    fn sync_breakpoints(&mut self) {
        let mut set = std::collections::BTreeSet::new();
        for (_, _, a) in &self.line_bps {
            set.extend(a.iter().copied());
        }
        for (_, a) in &self.fn_bps {
            set.extend(a.iter().copied());
        }
        set.extend(self.addr_bps.iter().copied());
        self.sim.breakpoints = set;
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Replace the breakpoints of one source file. Returns (line, resolved address) per request;
    /// the address is the first instruction of the line (None if the line has no code).
    pub fn set_line_breakpoints(&mut self, file: &str, lines: &[u32]) -> Vec<(u32, Option<u32>)> {
        self.line_bps.retain(|(f, _, _)| f != file);
        let mut out = vec![];
        for &l in lines {
            let addrs = self
                .info
                .as_ref()
                .map(|i| i.address_of(file, l))
                .unwrap_or_default();
            let first = addrs.iter().min().copied();
            out.push((l, first));
            self.line_bps
                .push((file.to_string(), l, first.into_iter().collect()));
        }
        self.sync_breakpoints();
        out
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Replace the function breakpoints.
    pub fn set_function_breakpoints(&mut self, names: &[String]) -> Vec<Option<u32>> {
        self.fn_bps = names.iter().map(|n| (n.clone(), self.lookup(n))).collect();
        self.sync_breakpoints();
        self.fn_bps.iter().map(|(_, a)| *a).collect()
    }

    // TRLC-LINKS: REQ-SIM-043
    pub fn set_address_breakpoints(&mut self, addrs: &[u32]) {
        self.addr_bps = addrs.to_vec();
        self.sync_breakpoints();
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Symbol address (also accepts the C name without the leading underscore, and of a
    /// `static` object, whose symbol sharc-cc numbers: `_name.12`, when there is one of the
    /// name).
    pub fn lookup(&self, name: &str) -> Option<u32> {
        let i = self.info.as_ref()?;
        i.lookup_symbol(name)
            .or_else(|| i.lookup_symbol(&format!("_{name}")))
            .or_else(|| self.lookup_static(name))
    }

    // TRLC-LINKS: REQ-SIM-043
    fn lookup_static(&self, name: &str) -> Option<u32> {
        let numbered = |s: &str| {
            let n = s.strip_prefix('_')?.strip_prefix(name)?.strip_prefix('.')?;
            (!n.is_empty() && n.bytes().all(|b| b.is_ascii_digit())).then_some(())
        };
        let mut found = self
            .info
            .as_ref()?
            .symbols()
            .filter(|s| numbered(s.0).is_some());
        let first = found.next()?.1;
        found.next().is_none().then_some(first)
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Function name and source position of an address.
    pub fn where_is(&self, pc: u32) -> (Option<String>, Option<String>, Option<u32>) {
        let Some(i) = &self.info else {
            return (None, None, None);
        };
        let f = i.symbol(pc).map(|(n, off)| {
            if off == 0 {
                n.to_string()
            } else {
                format!("{n}+{off:#x}")
            }
        });
        let fname = i.symbol(pc).map(|(n, _)| n.to_string());
        let _ = f;
        match i.line(pc) {
            Some(l) => (fname, Some(l.file.to_string()), Some(l.line)),
            None => (fname, None, None),
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    fn line_of(&self, pc: u32) -> Option<(String, u32)> {
        let l = self.info.as_ref()?.line(pc)?;
        Some((l.file.to_string(), l.line))
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Call depth measure: stack pointer (I7) and the PC-stack entries that are not loop tops.
    fn depth_key(&self) -> (u32, i64) {
        let c = &self.sim.core;
        (c.dag.i[7], c.pcstkp as i64 - c.lsp as i64)
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Run until a breakpoint (also an EMUIDLE in the program, PGR 8-6), idle, error, or `max_cycles`.
    pub fn cont(&mut self, bus: &mut dyn SharcBus, max_cycles: u64) -> Halt {
        self.sim.software_breakpoints = true;
        let x = self.sim.run(bus, max_cycles, None);
        match x.reason {
            Stop::Breakpoint(a) => Halt::Breakpoint(a),
            Stop::Idle => Halt::Idle,
            Stop::Budget => Halt::Budget,
            Stop::EmuIdle => Halt::Breakpoint(self.sim.core.pc),
            Stop::Halt(m) => Halt::Error(m),
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Step. Line-based steps fall back to instruction steps without line information.
    pub fn step(&mut self, bus: &mut dyn SharcBus, kind: StepKind, max_insns: u64) -> Halt {
        let start_line = self.line_of(self.sim.core.pc);
        if kind == StepKind::Instruction || (start_line.is_none() && kind != StepKind::Out) {
            return self.step_one(bus).unwrap_or(Halt::Step);
        }
        let from = StepFrom {
            kind,
            depth: self.depth_key(),
            line: start_line,
        };
        for n in 0..max_insns {
            if let Some(h) = self.step_one(bus) {
                return h;
            }
            if let Some(h) = self.step_done(&from, n) {
                return h;
            }
        }
        Halt::Budget
    }

    // TRLC-LINKS: REQ-SIM-043
    /// One instruction; the halt it causes, if any.
    fn step_one(&mut self, bus: &mut dyn SharcBus) -> Option<Halt> {
        self.sim.software_breakpoints = true;
        match self.sim.step(bus) {
            Ok(_) | Err(Stop::Budget) => None,
            Err(Stop::Idle) => Some(Halt::Idle),
            Err(Stop::Breakpoint(a)) => Some(Halt::Breakpoint(a)),
            Err(Stop::EmuIdle) => Some(Halt::Breakpoint(self.sim.core.pc)),
            Err(Stop::Halt(m)) => Some(Halt::Error(m)),
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Whether a line step ends after the `n`-th instruction: never inside delay slots; at a
    /// breakpoint (after the first); out of the frame, or on another line (of this frame or a
    /// caller for a step over).
    fn step_done(&self, from: &StepFrom, n: u64) -> Option<Halt> {
        let pc = self.sim.core.pc;
        if self.sim.core.delay.is_some() {
            return None;
        }
        if n > 0 && self.sim.breakpoints.contains(&pc) {
            return Some(Halt::Breakpoint(pc));
        }
        self.left_frame_or_line(from, pc).then_some(Halt::Step)
    }

    // TRLC-LINKS: REQ-SIM-043
    /// A step out left the frame; a line step reached another line (a step over not in a
    /// deeper call).
    fn left_frame_or_line(&self, from: &StepFrom, pc: u32) -> bool {
        let (sp, calls) = self.depth_key();
        let (sp0, calls0) = from.depth;
        if from.kind == StepKind::Out {
            return sp > sp0 || calls < calls0;
        }
        let deeper = sp < sp0 || calls > calls0;
        if from.kind == StepKind::Over && deeper {
            return false;
        }
        self.line_of(pc)
            .is_some_and(|l| Some(&l) != from.line.as_ref())
    }

    // TRLC-LINKS: REQ-SIM-043
    /// The call stack (innermost first).
    pub fn stack(&mut self) -> Vec<Frame> {
        let mut out = vec![];
        let mut pc = self.sim.core.pc;
        let mut fp = self.sim.core.dag.i[6];
        for _ in 0..64 {
            let (function, file, line) = self.where_is(pc);
            out.push(Frame {
                pc,
                function,
                file,
                line,
                fp,
            });
            // (the stack may be outside the internal memory)
            let ret = self.sim.side.dma_read(fp.wrapping_sub(1), Width::W32);
            let up = self.sim.side.dma_read(fp, Width::W32);
            let (Some(ret), Some(up)) = (ret, up) else {
                break;
            };
            let ret = (ret as u32).wrapping_add(1);
            let up = up as u32;
            // stop when the return address is not code with a symbol, or the frames do not
            // ascend (the stack grows downwards)
            let code = matches!(mem::space(ret), Space::Nw | Space::Sw | Space::Ext);
            let known = self.info.as_ref().is_some_and(|i| i.symbol(ret).is_some());
            if !code || !known {
                break;
            }
            if up <= fp {
                // the outermost frame (its I6 was never pushed below the callee's)
                let (function, file, line) = self.where_is(ret);
                out.push(Frame {
                    pc: ret,
                    function,
                    file,
                    line,
                    fp: up,
                });
                break;
            }
            pc = ret;
            fp = up;
        }
        out
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Registers in display groups.
    pub fn registers(&self) -> Vec<(&'static str, Vec<RegView>)> {
        let c = &self.sim.core;
        let pe = |p: usize, pre: &str| {
            (0..16)
                .map(|k| d40_view(&format!("{pre}{k}"), c.pe[p].r[k]))
                .collect::<Vec<_>>()
        };
        let mr = vec![
            mr_view("MRF", c.pe[0].mr[0]),
            mr_view("MRB", c.pe[0].mr[1]),
            mr_view("MSF", c.pe[1].mr[0]),
            mr_view("MSB", c.pe[1].mr[1]),
        ];
        vec![
            ("PEx", pe(0, "R")),
            ("PEy", pe(1, "S")),
            ("MR", mr),
            ("DAG", self.dag_views()),
            ("Sequencer", self.sequencer_views()),
            ("Status", self.status_views()),
        ]
    }

    // TRLC-LINKS: REQ-SIM-043
    /// The I, M, L and B registers.
    fn dag_views(&self) -> Vec<RegView> {
        let d = &self.sim.core.dag;
        let mut dag = vec![];
        for (p, arr) in [("I", &d.i), ("M", &d.m), ("L", &d.l), ("B", &d.b)] {
            for (k, v) in arr.iter().enumerate() {
                dag.push(w32_view(format!("{p}{k}"), *v));
            }
        }
        dag
    }

    // TRLC-LINKS: REQ-SIM-043
    /// PC, the stacks, the loop registers and the core timer.
    fn sequencer_views(&self) -> Vec<RegView> {
        let mut seq = vec![w32_view("PC".into(), self.sim.core.pc)];
        for u in [
            Ureg::PCSTK,
            Ureg::PCSTKP,
            Ureg::LADDR,
            Ureg::CURLCNTR,
            Ureg::LCNTR,
            Ureg::TPERIOD,
            Ureg::TCOUNT,
        ] {
            seq.push(w32_view(u.to_string(), self.sim.reg(u)));
        }
        seq
    }

    // TRLC-LINKS: REQ-SIM-043
    /// The mode, status, interrupt and user status registers, PX and SYSCTL.
    fn status_views(&self) -> Vec<RegView> {
        let c = &self.sim.core;
        let mut st: Vec<RegView> = [
            Ureg::MODE1,
            Ureg::MODE2,
            Ureg::MMASK,
            Ureg::ASTATX,
            Ureg::ASTATY,
            Ureg::STKYX,
            Ureg::STKYY,
            Ureg::IRPTL,
            Ureg::IMASK,
            Ureg::IMASKP,
            Ureg::LIRPTL,
            Ureg::FLAGS,
            Ureg::USTAT1,
            Ureg::USTAT2,
            Ureg::USTAT3,
            Ureg::USTAT4,
        ]
        .iter()
        // (the SHARC+ core has no LIRPTL, PRM 4-73)
        .filter(|&&u| u != Ureg::LIRPTL || self.sim.chip().spec().isa.has_lirptl)
        .map(|&u| w32_view(u.to_string(), self.sim.reg(u)))
        .collect();
        st.push(RegView {
            name: "PX".into(),
            value: c.px,
            bits: 64,
            text: format!("{:#018x}", c.px),
        });
        st.push(w32_view("SYSCTL".into(), c.sysctl));
        st
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Set a register by name (R0..R15, S0..S15, any universal register, PC). Value is the
    /// 32-bit fixed-point field for data registers unless `raw40`.
    pub fn set_register(&mut self, name: &str, v: u64, raw40: bool) -> bool {
        let up = name.to_ascii_uppercase();
        if up == "PC" {
            self.sim.core.pc = v as u32;
            return true;
        }
        match Ureg::parse(&up) {
            Some(u) if u.is_dreg() || u.is_cdreg() => {
                let pe = u.is_cdreg() as usize;
                self.sim.core.pe[pe].r[u.index() as usize] = if raw40 {
                    v & crate::float::MASK40
                } else {
                    (v & 0xFFFF_FFFF) << 8
                };
                true
            }
            Some(u) => {
                self.sim.set_reg(u, v as u32);
                true
            }
            None => false,
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Read `count` words of `w` starting at `addr` (internal or external memory; IOP core
    /// registers). Unbacked locations read as None.
    pub fn read_mem(&mut self, addr: u32, w: Width, count: u32) -> Vec<Option<u64>> {
        (0..count)
            .map(|k| {
                let a = addr.wrapping_add(k);
                match mem::space(a) {
                    Space::Iop if a >= 0x3_0000 => Some(self.sim.core.core_iop_read(a) as u64),
                    Space::Iop => None,
                    _ => self.sim.side.dma_read(a, w),
                }
            })
            .collect()
    }

    // TRLC-LINKS: REQ-SIM-043
    pub fn write_mem(&mut self, addr: u32, w: Width, vals: &[u64]) -> bool {
        vals.iter()
            .enumerate()
            .all(|(k, v)| self.sim.side.dma_write(addr + k as u32, w, *v))
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Natural width of an address (NW 32, SW 16, LW 64).
    pub fn natural_width(addr: u32) -> Width {
        match mem::space(addr) {
            Space::Lw => Width::W64,
            Space::Sw => Width::W16,
            _ => Width::W32,
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Disassemble `n` instructions of the core's processor from `addr` (ISA at normal-word,
    /// VISA at short-word addresses, and the instruction views of the external memory). Returns
    /// (address, raw word, text).
    pub fn disassemble(&mut self, mut addr: u32, n: u32) -> Vec<(u32, u64, String)> {
        let mut out = vec![];
        for _ in 0..n {
            let visa = mem::space(addr) == Space::Sw
                || (mem::space(addr) == Space::Ext && self.sim.ext_is_visa(addr));
            let Some(w) = self.code_word(addr, visa) else {
                out.push((addr, 0, "<no memory>".into()));
                addr += 1;
                continue;
            };
            let (text, size) = self.disasm_word(w, (addr, visa));
            out.push((addr, w, text));
            addr += size;
        }
        out
    }

    // TRLC-LINKS: REQ-SIM-043
    /// The instruction word at `addr`: three VISA parcels, or an ISA word (None outside
    /// memory).
    fn code_word(&mut self, addr: u32, visa: bool) -> Option<u64> {
        if !visa {
            return self.sim.side.dma_read(addr, Width::W48);
        }
        let p: Vec<u64> = (0..3)
            .map(|k| self.sim.side.dma_read(addr + k, Width::W16).unwrap_or(0))
            .collect();
        Some(p[0] << 32 | p[1] << 16 | p[2])
    }

    // TRLC-LINKS: REQ-SIM-043
    /// The text and size of instruction word `w` at `addr`.
    fn disasm_word(&self, w: u64, (addr, visa): (u32, bool)) -> (String, u32) {
        let sp = if visa {
            sharc_isa::Space::Visa
        } else {
            sharc_isa::Space::Isa
        };
        match target::decode(w, sp, self.sim.cpu()) {
            Ok(i) => {
                let t = i.to_string() + &self.target_note(&i.insn, addr);
                (t, if visa { i.size() as u32 } else { 1 })
            }
            Err(_) => (format!(".word {w:#014x}"), 1),
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// The target of a branch, DO or CJUMP at `addr` with its symbol.
    fn target_note(&self, i: &sharc_isa::Insn, addr: u32) -> String {
        let Some(tg) = i.branch_target(addr) else {
            return String::new();
        };
        if !matches!(
            i.kind,
            Kind::Branch { .. } | Kind::Do { .. } | Kind::Cjump(_)
        ) {
            return String::new();
        }
        let name = self
            .info
            .as_ref()
            .and_then(|inf| inf.symbol(tg))
            .map(|(s, o)| {
                if o == 0 {
                    s.to_string()
                } else {
                    format!("{s}+{o:#x}")
                }
            });
        format!(
            "  /* {tg:#x}{} */",
            name.map(|s| format!(" <{s}>")).unwrap_or_default()
        )
    }
}
