// ENGMODEL-OWNER-UNIT: FU-TOOLS
//! sharc-dbg: debugger, profiler and DAP server for SHARC programs on the simulator.
//!
//! ```text
//! sharc-dbg PROGRAM.elf                 interactive CLI
//! sharc-dbg --dap-stdio [PROGRAM.elf]   DAP server on stdin/stdout (VS Code "debugServer")
//! sharc-dbg --dap-port N [PROGRAM.elf]  DAP server on TCP port N (one session)
//! sharc-dbg --profile [--cycles N] [--block-ivt IDX] [--folded FILE] PROGRAM.elf
//! options: --cclk HZ (default 450000000), --exact (undefined behaviour stops the run: undefined
//! opcodes and the PGR's loop rules, see `sharc::exec::LoopRule`; otherwise they are warnings)
//! ```
//!
//! CLI commands: `b LOC` (file:line, function, 0xaddr), `del`, `c [cycles]`, `s` (line),
//! `n` (over), `si` (instruction), `finish`, `bt`, `regs [group]`, `p EXPR`, `set REG VALUE`,
//! `x ADDR [N] [w16|w32|w48|w64]`, `disas [ADDR] [N]`, `prof` (profile since start), `q`.
use sharc::dap::{DapServer, Standalone};
use sharc::debug::{Debugger, Halt, StepKind};
use sharc::profile::Profiler;
use sharc::{NullBus, Sharc, Width};
use std::io::{self, BufRead, Write};
use std::sync::{Arc, Mutex};

fn usage() -> ! {
    eprintln!("usage: sharc-dbg [--dap-stdio | --dap-port N | --profile] [--cycles N] [--block-ivt IDX] [--folded FILE] [--cclk HZ] [--exact] [PROGRAM.elf]");
    std::process::exit(2)
}

fn num(s: &str) -> Option<u64> {
    match s.strip_prefix("0x") {
        Some(h) => u64::from_str_radix(h, 16).ok(),
        None => s.parse().ok(),
    }
}

/// Command-line options.
struct Opts {
    mode: &'static str,
    port: u16,
    cycles: u64,
    block: Option<u8>,
    folded: Option<String>,
    cclk: u64,
    prog: Option<String>,
    exact: bool,
}

impl Opts {
    // ENGMODEL-LINKS: IF-TOOLS-CLI
    /// Parse the command line (usage and exit on an error).
    fn parse() -> Opts {
        let mut o = Opts {
            mode: "cli",
            port: 0,
            cycles: 100_000_000,
            block: None,
            folded: None,
            cclk: 450_000_000,
            prog: None,
            exact: false,
        };
        let mut args = std::env::args().skip(1);
        while let Some(a) = args.next() {
            let mut v = || args.next().unwrap_or_else(|| usage());
            if !o.flag(&a) {
                o.valued(&a, &mut v);
            }
        }
        o
    }

    /// Take an option without a value or the program; false for anything else.
    fn flag(&mut self, a: &str) -> bool {
        match a {
            "--dap-stdio" => self.mode = "dap",
            "--profile" => self.mode = "profile",
            "--exact" => self.exact = true,
            s if !s.starts_with('-') => self.prog = Some(s.to_string()),
            _ => return false,
        }
        true
    }

    /// Take an option with a value (usage for an unknown option).
    fn valued(&mut self, a: &str, v: &mut dyn FnMut() -> String) {
        match a {
            "--dap-port" => {
                self.mode = "tcp";
                self.port = v().parse().unwrap_or_else(|_| usage());
            }
            "--cycles" => self.cycles = num(&v()).unwrap_or_else(|| usage()),
            "--block-ivt" => self.block = Some(num(&v()).unwrap_or_else(|| usage()) as u8),
            "--folded" => self.folded = Some(v()),
            "--cclk" => self.cclk = num(&v()).unwrap_or_else(|| usage()),
            _ => usage(),
        }
    }
}

/// A debugger for the program of the options, loaded.
fn debugger(o: &Opts) -> Debugger {
    let mut core = Sharc::new(o.cclk);
    core.strict = o.exact;
    let mut dbg = Debugger::new(core);
    if let Some(p) = &o.prog {
        let b = std::fs::read(p).unwrap_or_else(|e| panic!("{p}: {e}"));
        if let Err(e) = dbg.load_elf(&b) {
            eprintln!("{p}: {e}");
            std::process::exit(1);
        }
    }
    dbg
}

/// Serve DAP on stdin/stdout.
fn dap_stdio(dbg: Debugger) {
    let mut t = Standalone { dbg, bus: NullBus };
    let mut srv = DapServer::new(io::stdout());
    srv.serve(&mut t, io::stdin()).unwrap();
}

/// Serve one DAP session on a TCP port.
fn dap_tcp(dbg: Debugger, port: u16) {
    let l = std::net::TcpListener::bind(("127.0.0.1", port)).unwrap();
    eprintln!("DAP server on 127.0.0.1:{port}");
    let (s, _) = l.accept().unwrap();
    let mut t = Standalone { dbg, bus: NullBus };
    let mut srv = DapServer::new(s.try_clone().unwrap());
    srv.serve(&mut t, s).unwrap();
}

/// Run the program under the profiler and print (and write the folded stacks of) the profile.
fn profile(mut dbg: Debugger, o: Opts) {
    let info = dbg.info.clone();
    let p = Profiler::attach(&mut dbg.sim, info.clone(), o.block);
    let x = dbg.sim.run(&mut NullBus, o.cycles, None);
    eprintln!(
        "stopped: {:?} after {} cycles at {:#x}",
        x.reason, x.cycles, dbg.sim.core.pc
    );
    let p = p.lock().unwrap();
    print!("{}", p.report(info.as_ref(), 25));
    if let Some(f) = o.folded {
        std::fs::write(&f, p.folded()).unwrap();
        eprintln!("folded stacks written to {f} (flamegraph.pl / inferno input)");
    }
}

// ENGMODEL-LINKS: IF-TOOLS-CLI
fn main() {
    let o = Opts::parse();
    let dbg = debugger(&o);
    match o.mode {
        "dap" => dap_stdio(dbg),
        "tcp" => dap_tcp(dbg, o.port),
        "profile" => profile(dbg, o),
        _ => cli(dbg),
    }
}

fn show_stop(d: &mut Debugger, h: &Halt) {
    let pc = d.sim.core.pc;
    let (f, file, line) = d.where_is(pc);
    let at = match (file, line) {
        (Some(fl), Some(l)) => format!(" {fl}:{l}"),
        _ => String::new(),
    };
    let dis = d
        .disassemble(pc, 1)
        .into_iter()
        .next()
        .map(|x| x.2)
        .unwrap_or_default();
    println!("{h:?} at {pc:#x} <{}>{at}\n  {dis}", f.unwrap_or_default());
}

/// An interactive CLI session.
struct Session {
    d: Debugger,
    bus: NullBus,
    prof: Option<Arc<Mutex<Profiler>>>,
}

/// A CLI command: the session and the words of the command line.
type Cmd = fn(&mut Session, &[&str]);

/// The CLI commands by name.
const CMDS: [(&str, Cmd); 16] = [
    ("b", cmd_break),
    ("break", cmd_break),
    ("del", cmd_del),
    ("c", cmd_cont),
    ("cont", cmd_cont),
    ("s", cmd_step),
    ("n", cmd_step),
    ("si", cmd_step),
    ("finish", cmd_step),
    ("bt", cmd_bt),
    ("regs", cmd_regs),
    ("p", cmd_print),
    ("set", cmd_set),
    ("x", cmd_examine),
    ("disas", cmd_disas),
    ("prof", cmd_prof),
];

/// The interactive CLI.
fn cli(d: Debugger) {
    let mut s = Session {
        d,
        bus: NullBus,
        prof: None,
    };
    let stdin = io::stdin();
    loop {
        print!("(sharc) ");
        io::stdout().flush().ok();
        let mut line = String::new();
        if stdin.lock().read_line(&mut line).unwrap_or(0) == 0 {
            break;
        }
        let w: Vec<&str> = line.split_whitespace().collect();
        let Some(&cmd) = w.first() else { continue };
        if matches!(cmd, "q" | "quit") {
            break;
        }
        match CMDS.iter().find(|c| c.0 == cmd) {
            Some(c) => (c.1)(&mut s, &w),
            None => println!("commands: b LOC, del, c [N], s, n, si, finish, bt, regs [group], p EXPR, set R V, x ADDR [N] [wNN], disas [ADDR] [N], prof, q"),
        }
    }
}

/// `b LOC`: a breakpoint at file:line, an address or a function.
fn cmd_break(s: &mut Session, w: &[&str]) {
    let Some(loc) = w.get(1) else { return };
    let d = &mut s.d;
    if let Some((file, l)) = loc.rsplit_once(':') {
        let mut lines: Vec<u32> = d
            .line_bps
            .iter()
            .filter(|b| b.0 == file)
            .map(|b| b.1)
            .collect();
        lines.push(l.parse().unwrap_or(0));
        let r = d.set_line_breakpoints(file, &lines);
        println!("{:?}", r.last());
    } else if let Some(a) = num(loc) {
        let mut v = d.addr_bps.clone();
        v.push(a as u32);
        d.set_address_breakpoints(&v);
    } else {
        let mut n: Vec<String> = d.fn_bps.iter().map(|x| x.0.clone()).collect();
        n.push(loc.to_string());
        println!("{:?}", d.set_function_breakpoints(&n).last());
    }
}

/// `del`: remove all breakpoints.
fn cmd_del(s: &mut Session, _w: &[&str]) {
    s.d.line_bps.clear();
    s.d.set_function_breakpoints(&[]);
    s.d.set_address_breakpoints(&[]);
}

/// `c [N]`: continue (for at most N cycles).
fn cmd_cont(s: &mut Session, w: &[&str]) {
    let n = w.get(1).and_then(|s| num(s)).unwrap_or(u64::MAX);
    let h = s.d.cont(&mut s.bus, n);
    show_stop(&mut s.d, &h);
}

/// `s`, `n`, `si`, `finish`: step a line, over a call, an instruction, or out.
fn cmd_step(s: &mut Session, w: &[&str]) {
    let k = match w[0] {
        "s" => StepKind::Line,
        "n" => StepKind::Over,
        "si" => StepKind::Instruction,
        _ => StepKind::Out,
    };
    let h = s.d.step(&mut s.bus, k, 10_000_000);
    show_stop(&mut s.d, &h);
}

/// `bt`: the call stack.
fn cmd_bt(s: &mut Session, _w: &[&str]) {
    for (k, f) in s.d.stack().iter().enumerate() {
        println!(
            "#{k} {:#x} {} {}:{}",
            f.pc,
            f.function.clone().unwrap_or_default(),
            f.file.clone().unwrap_or_default(),
            f.line.unwrap_or(0)
        );
    }
}

/// `regs [group]`: the registers (of one group).
fn cmd_regs(s: &mut Session, w: &[&str]) {
    let groups = s.d.registers();
    let shown = groups
        .iter()
        .filter(|(g, _)| w.get(1).is_none_or(|x| g.eq_ignore_ascii_case(x)));
    for (g, regs) in shown {
        println!("[{g}]");
        for r in regs {
            println!("  {:<9} {}", r.name, r.text);
        }
    }
}

/// `p EXPR`: a register or a symbol's value.
fn cmd_print(s: &mut Session, w: &[&str]) {
    let Some(e) = w.get(1) else { return };
    let d = &mut s.d;
    if let Some(u) = sharc::Ureg::parse(e) {
        println!("{:#x}", d.sim.reg(u));
    } else if let Some(a) = d.lookup(e) {
        let v = d.read_mem(a, Debugger::natural_width(a), 1)[0];
        println!("{e} @ {a:#x} = {v:x?}");
    } else {
        println!("?");
    }
}

/// `set REG VALUE`.
fn cmd_set(s: &mut Session, w: &[&str]) {
    if let (Some(r), Some(v)) = (w.get(1), w.get(2).and_then(|s| num(s))) {
        println!("{}", s.d.set_register(r, v, false));
    }
}

/// An address operand: a number or a symbol.
fn addr_arg(d: &Debugger, a: Option<&&str>) -> Option<u32> {
    a.and_then(|s| num(s).map(|v| v as u32).or_else(|| d.lookup(s)))
}

/// The access width named by `w` (`w16`, `w32`, `w48`, `w64`), else the natural one at `a`.
fn width_arg(w: Option<&str>, a: u32) -> Width {
    match w {
        Some("w16") => Width::W16,
        Some("w48") => Width::W48,
        Some("w64") => Width::W64,
        Some("w32") => Width::W32,
        _ => Debugger::natural_width(a),
    }
}

/// `x ADDR [N] [wNN]`: examine memory.
fn cmd_examine(s: &mut Session, w: &[&str]) {
    let Some(a) = addr_arg(&s.d, w.get(1)) else {
        return;
    };
    let n = w.get(2).and_then(|s| num(s)).unwrap_or(8) as u32;
    let wd = width_arg(w.get(3).copied(), a);
    for (k, v) in s.d.read_mem(a, wd, n).iter().enumerate() {
        println!(
            "{:#08x}: {}",
            a + k as u32,
            v.map_or("--".into(), |x| format!("{x:#x}"))
        );
    }
}

/// `disas [ADDR] [N]`: disassemble (at PC).
fn cmd_disas(s: &mut Session, w: &[&str]) {
    let d = &mut s.d;
    let a = addr_arg(d, w.get(1)).unwrap_or(d.sim.core.pc);
    let n = w.get(2).and_then(|s| num(s)).unwrap_or(10) as u32;
    for (addr, _, t) in d.disassemble(a, n) {
        let mark = if addr == d.sim.core.pc { "=>" } else { "  " };
        println!("{mark} {addr:#08x}  {t}");
    }
}

/// `prof`: start profiling, or print the profile since then.
fn cmd_prof(s: &mut Session, _w: &[&str]) {
    match &s.prof {
        None => {
            let info = s.d.info.clone();
            s.prof = Some(Profiler::attach(&mut s.d.sim, info, None));
            println!("profiling from now on; `prof` again prints the report");
        }
        Some(p) => print!("{}", p.lock().unwrap().report(s.d.info.as_ref(), 20)),
    }
}
