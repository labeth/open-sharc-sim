// ENGMODEL-OWNER-UNIT: FU-TOOLS
//! sharc-dbg: debugger, profiler and DAP server for SHARC programs on the simulator.
//!
//! ```text
//! sharc-dbg PROGRAM.elf                 interactive CLI
//! sharc-dbg --dap-stdio [PROGRAM.elf]   DAP server on stdin/stdout (VS Code "debugServer")
//! sharc-dbg --dap-port N [PROGRAM.elf]  DAP server on TCP port N (one session)
//! sharc-dbg --profile [--cycles N] [--block-ivt IDX] [--folded FILE] PROGRAM.elf
//! options: -mcpu=adsp-21371|adsp-21469|adsp-21489|adsp-21569 (default: the processor the ELF
//! file was linked for), --cclk HZ (default: chip speed grade), --board / --clkin HZ (attach
//! classic on-chip peripherals), --exact (undefined behaviour stops the run: undefined opcodes
//! and the PGR's loop rules, see `sharc::exec::LoopRule`; otherwise they are warnings)
//! ```
//!
//! `--block-ivt IDX`: the interrupt that starts an audio block, by its position in the
//! processor's vector table (vector offset / 4; the ADSP-2156x's SECI is 15).
//!
//! CLI commands: `b LOC` (file:line, function, 0xaddr), `del`, `c [cycles]`, `s` (line),
//! `n` (over), `si` (instruction), `finish`, `bt`, `regs [group]`, `p EXPR`, `set REG VALUE`,
//! `x ADDR [N] [VIEW]`, `disas [ADDR] [N]`, `io`, `prof` (profile since start), `q`.
//!
//! `x` shows N units from ADDR (a number or a symbol) as VIEW: `w8` (ADSP-2156x byte addresses),
//! `w16`, `w32`, `w40` (native 40-bit data), `w48`, `w64`, `f40` (a 40-bit `double` in two
//! words); without VIEW what the address names (`Debugger::natural_view`). `p` prints a register
//! or the first unit of a variable: the ELF file has no variable types, so the value comes with
//! its fixed- and floating-point readings.
use sharc::dap::{DapServer, DapTarget};
use sharc::debug::{Debugger, Halt, Setup, StepKind};
use sharc::memview::View;
use sharc::profile::Profiler;
use sharc::regs::ivt;
use sharc::{NullBus, SharcBus};
use sharc_chip::Chip;
use sharc_tools::board::{Board, Link, DEFAULT_CLKIN_HZ};
use sharc_tools::mchip;
use std::io::{self, BufRead, Write};
use std::sync::{Arc, Mutex};

// TRLC-LINKS: REQ-SIM-043
fn usage() -> ! {
    eprintln!(
        "usage: sharc-dbg [-mcpu=adsp-21371|adsp-21469|adsp-21489|adsp-21569] \
         [--dap-stdio | --dap-port N | --profile] [--cycles N] [--block-ivt IDX] \
         [--folded FILE] [--cclk HZ] [--board] [--clkin HZ] [--exact] [--entry PC] \
         [--no-init SECTION_INDEX] [--zero-fill SECTION_INDEX] \
         [--spi-boot STREAM.ldr] [--spi-hz HZ] [PROGRAM.elf|PROGRAM.dxe]"
    );
    std::process::exit(2)
}

// TRLC-LINKS: REQ-SIM-043
fn num(s: &str) -> Option<u64> {
    match s.strip_prefix("0x") {
        Some(h) => u64::from_str_radix(h, 16).ok(),
        None => s.parse().ok(),
    }
}

// TRLC-LINKS: REQ-SIM-043
fn nonzero_hz(v: &mut dyn FnMut() -> String) -> u64 {
    num(&v()).filter(|&n| n > 0).unwrap_or_else(|| usage())
}

/// Command-line options.
struct Opts {
    mode: &'static str,
    port: u16,
    cycles: u64,
    block: Option<u8>,
    folded: Option<String>,
    setup: Setup,
    prog: Option<String>,
    board: bool,
    clkin_hz: u64,
    boot: Option<String>,
    spi_hz: Option<u64>,
    dxe: sharc::elf::dxe::Options,
    exact: bool,
}

impl Opts {
    // ENGMODEL-LINKS: IF-TOOLS-CLI
    // TRLC-LINKS: REQ-SIM-043
    /// Parse the command line (usage and exit on an error).
    fn parse() -> Opts {
        let mut o = Opts {
            mode: "cli",
            port: 0,
            cycles: 100_000_000,
            block: None,
            folded: None,
            setup: Setup::default(),
            prog: None,
            board: false,
            clkin_hz: DEFAULT_CLKIN_HZ,
            boot: None,
            spi_hz: None,
            dxe: Default::default(),
            exact: false,
        };
        let mut args = std::env::args().skip(1);
        while let Some(a) = args.next() {
            let mut v = || args.next().unwrap_or_else(|| usage());
            if !o.flag(&a) {
                o.valued(&a, &mut v);
            }
        }
        o.validate();
        o
    }

    // TRLC-LINKS: REQ-SIM-043
    fn validate(&mut self) {
        if self.boot.is_none() && self.spi_hz.is_some() {
            usage();
        }
        if self.boot.is_some() {
            let plus = self.setup.selected_chip().is_some_and(Chip::is_plus);
            if self.prog.is_some() || plus {
                usage();
            }
            self.board = true;
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Take an option without a value or the program; false for anything else.
    fn flag(&mut self, a: &str) -> bool {
        match a {
            "--dap-stdio" => self.mode = "dap",
            "--profile" => self.mode = "profile",
            "--board" => self.board = true,
            "--exact" => self.exact = true,
            s if !s.starts_with('-') => self.prog = Some(s.to_string()),
            _ => return false,
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Take an option with a value (usage for an unknown option).
    fn valued(&mut self, a: &str, v: &mut dyn FnMut() -> String) {
        if self.valued_run(a, v) || self.valued_board_dxe(a, v) {
            return;
        }
        self.chip_opt(a);
    }

    // TRLC-LINKS: REQ-SIM-043
    fn valued_run(&mut self, a: &str, v: &mut dyn FnMut() -> String) -> bool {
        match a {
            "--dap-port" => {
                self.mode = "tcp";
                self.port = v().parse().unwrap_or_else(|_| usage());
            }
            "--cycles" => self.cycles = num(&v()).unwrap_or_else(|| usage()),
            "--block-ivt" => self.block = Some(num(&v()).unwrap_or_else(|| usage()) as u8),
            "--folded" => self.folded = Some(v()),
            "--cclk" => self.setup.cclk = Some(nonzero_hz(v)),
            _ => return false,
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-043
    fn valued_board_dxe(&mut self, a: &str, v: &mut dyn FnMut() -> String) -> bool {
        match a {
            "--clkin" => {
                self.board = true;
                self.clkin_hz = nonzero_hz(v);
            }
            "--spi-boot" => self.boot = Some(v()),
            "--spi-hz" => self.spi_hz = Some(nonzero_hz(v)),
            "--entry" => {
                let pc = num(&v())
                    .and_then(|n| u32::try_from(n).ok())
                    .unwrap_or_else(|| usage());
                self.dxe.entry = Some(pc);
            }
            "--zero-fill" => self
                .dxe
                .zero_fill
                .push(v().parse().unwrap_or_else(|_| usage())),
            "--no-init" => self
                .dxe
                .no_init
                .push(v().parse().unwrap_or_else(|_| usage())),
            _ => return false,
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Take `-mcpu=` (usage for an unknown option).
    fn chip_opt(&mut self, a: &str) {
        match mchip(a) {
            Some(Ok(c)) => self.setup.chip = Some(c),
            Some(Err(e)) => {
                eprintln!("sharc-dbg: {e}");
                std::process::exit(2)
            }
            None => usage(),
        }
    }
}

// TRLC-LINKS: REQ-SIM-043
/// A debugger for the program of the options, loaded: on the processor of `-mcpu=`, else the
/// one the program was linked for.
fn debugger(o: &Opts) -> Debugger {
    let mut core = o
        .setup
        .core_for(o.setup.selected_chip().unwrap_or_default());
    core.strict = o.exact;
    let mut dbg = Debugger::new(core);
    dbg.setup = o.setup;
    if let Some(p) = &o.prog {
        load_file(&mut dbg, p, o);
    }
    dbg
}

// TRLC-LINKS: REQ-SIM-043
fn load_file(dbg: &mut Debugger, p: &str, o: &Opts) {
    let b = std::fs::read(p).unwrap_or_else(|e| {
        eprintln!("{p}: {e}");
        std::process::exit(1)
    });
    let built = sharc::elf::parse(&b)
        .ok()
        .and_then(|x| sharc::elf::chip_of(&x));
    let wanted = o.setup.selected_chip();
    if let (Some(want), Some(found)) = (wanted, built.filter(|&found| Some(found) != wanted)) {
        eprintln!("warning: {p} was linked for {found}, running it on {want} (-mcpu=)");
    }
    if let Err(e) = dbg.load_program_with_dxe_options(&b, &o.dxe) {
        eprintln!("{p}: {e}");
        std::process::exit(1);
    }
}

// TRLC-LINKS: REQ-SIM-040
/// Serve DAP on stdin/stdout.
fn dap_stdio(mut t: Session) {
    let mut srv = DapServer::new(io::stdout());
    srv.serve(&mut t, io::stdin()).unwrap();
}

// TRLC-LINKS: REQ-SIM-040
/// Serve one DAP session on a TCP port.
fn dap_tcp(mut t: Session, port: u16) {
    let l = std::net::TcpListener::bind(("127.0.0.1", port)).unwrap();
    eprintln!("DAP server on 127.0.0.1:{port}");
    let (s, _) = l.accept().unwrap();
    let mut srv = DapServer::new(s.try_clone().unwrap());
    srv.serve(&mut t, s).unwrap();
}

// TRLC-LINKS: REQ-SIM-040
/// The simulator's index of the interrupt at position `n` of the processor's vector table.
fn ivt_index(chip: Chip, n: u8) -> u8 {
    if chip.is_plus() {
        *ivt::PLUS_TABLE
            .get(usize::from(n))
            .unwrap_or_else(|| usage())
    } else {
        n
    }
}

// TRLC-LINKS: REQ-SIM-040
/// Run the program under the profiler and print (and write the folded stacks of) the profile.
fn profile(mut session: Session, o: Opts) {
    let dbg = &mut session.d;
    let info = dbg.info.clone();
    let block = o.block.map(|n| ivt_index(dbg.sim.chip(), n));
    let p = Profiler::attach(&mut dbg.sim, info.clone(), block);
    let x = dbg
        .sim
        .run(bus(&mut session.board, &mut NullBus), o.cycles, None);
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
// TRLC-LINKS: REQ-SIM-043
fn main() {
    let mut o = Opts::parse();
    let mut d = debugger(&o);
    let mut board = attach(&mut d, o.board, o.clkin_hz);
    if let Some(path) = &o.boot {
        run_spi_boot(&mut d, board.as_mut().unwrap(), (path, o.spi_hz));
    }
    let dbg = Session {
        d,
        board,
        use_board: o.board,
        clkin_hz: o.clkin_hz,
        prof: None,
        dxe: std::mem::take(&mut o.dxe),
    };
    match o.mode {
        "dap" => dap_stdio(dbg),
        "tcp" => dap_tcp(dbg, o.port),
        "profile" => profile(dbg, o),
        _ => cli(dbg),
    }
}

// TRLC-LINKS: REQ-SIM-015
fn run_spi_boot(d: &mut Debugger, board: &mut Board, (path, spi_hz): (&str, Option<u64>)) {
    let result = std::fs::read(path)
        .map_err(|e| e.to_string())
        .and_then(|bytes| board.boot_spi(&mut d.sim, &bytes, spi_hz.unwrap_or(20_000_000)));
    if let Err(e) = result {
        eprintln!("{path}: {e}");
        std::process::exit(1);
    }
}

// TRLC-LINKS: REQ-SIM-043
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
    board: Option<Box<Board>>,
    use_board: bool,
    clkin_hz: u64,
    dxe: sharc::elf::dxe::Options,
    prof: Option<Arc<Mutex<Profiler>>>,
}

// TRLC-LINKS: REQ-SIM-043
fn attach(d: &mut Debugger, enabled: bool, clkin_hz: u64) -> Option<Box<Board>> {
    (enabled && !d.sim.chip().is_plus()).then(|| Box::new(Board::new(&mut d.sim, clkin_hz)))
}

// TRLC-LINKS: REQ-SIM-043
fn bus<'a>(board: &'a mut Option<Box<Board>>, empty: &'a mut NullBus) -> &'a mut dyn SharcBus {
    match board {
        Some(b) => b.as_mut(),
        None => empty,
    }
}

impl DapTarget for Session {
    fn debugger(&mut self) -> &mut Debugger {
        &mut self.d
    }
    fn resume(&mut self, max_cycles: u64) -> Halt {
        self.d.cont(bus(&mut self.board, &mut NullBus), max_cycles)
    }
    fn step(&mut self, kind: StepKind) -> Halt {
        self.d
            .step(bus(&mut self.board, &mut NullBus), kind, 10_000_000)
    }
    fn launch(&mut self, program: &str) -> Result<(), String> {
        let bytes = std::fs::read(program).map_err(|e| format!("{program}: {e}"))?;
        self.d.load_program_with_dxe_options(&bytes, &self.dxe)?;
        self.board = attach(&mut self.d, self.use_board, self.clkin_hz);
        Ok(())
    }
}

/// A CLI command: the session and the words of the command line.
type Cmd = fn(&mut Session, &[&str]);

/// The CLI commands by name.
const CMDS: &[(&str, Cmd)] = &[
    ("io", cmd_io),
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

// TRLC-LINKS: REQ-SIM-043
/// The interactive CLI.
fn cli(mut s: Session) {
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
            None => println!(
                "commands: b LOC, del, c [N], s, n, si, finish, bt, regs [group], p EXPR, \
                 set R V, x ADDR [N] [w8|w16|w32|w40|w48|w64|f40], disas [ADDR] [N], io, prof, q"
            ),
        }
    }
}

// TRLC-LINKS: REQ-SIM-043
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

// TRLC-LINKS: REQ-SIM-043
/// `del`: remove all breakpoints.
fn cmd_del(s: &mut Session, _w: &[&str]) {
    s.d.line_bps.clear();
    s.d.set_function_breakpoints(&[]);
    s.d.set_address_breakpoints(&[]);
}

// TRLC-LINKS: REQ-SIM-043
/// Drive external signals while the core is stopped. Clock and pin changes
/// use the current virtual time; `c` advances both the CPU and peripherals.
fn cmd_io(s: &mut Session, w: &[&str]) {
    let Some(b) = s.board.as_mut() else {
        println!("io requires a board (pass --board, --clkin HZ, or --spi-boot)");
        return;
    };
    let args = w
        .iter()
        .skip(2)
        .map(|v| u32::try_from(num(v)?).ok())
        .collect::<Option<Vec<_>>>();
    let Some(args) = args else {
        print_io_help();
        return;
    };
    if !dispatch_io(b, &mut s.d.sim.side, (w.get(1).copied(), &args)) {
        print_io_help();
    }
}

// TRLC-LINKS: REQ-SIM-043
fn print_io_help() {
    println!("io status | log | dai PIN LEVEL | clock FS CLK HZ BITS | ds LEVEL | spi WORD");
}

// TRLC-LINKS: REQ-SIM-043
fn dispatch_io(
    b: &mut Board,
    side: &mut sharc::mem::CoreSide,
    (sub, args): (Option<&str>, &[u32]),
) -> bool {
    let now = side.now();
    let mut link = Link(side, &mut b.peers);
    match (sub, args) {
        (Some("status"), []) => println!(
            "{now} ps, CCLK {} Hz, {} unimplemented; {}",
            link.0.clock.hz,
            b.chip.unimpl_count(),
            b.chip.clock_report()
        ),
        (Some("log"), []) => {
            for e in b.chip.take_log() {
                println!("{} ps: {}", e.at, e.msg);
            }
        }
        (Some("ds"), &[level @ 0..=1]) => b.chip.spi_set_ds(0, level != 0, &mut link),
        (Some("spi"), &[word]) => {
            println!("{:#010x}", b.chip.spi_slave_xfer(0, (word, 32), &mut link))
        }
        _ => return dispatch_io_pins(&mut b.chip, &mut link, (sub, args)),
    }
    true
}

// TRLC-LINKS: REQ-SIM-043
fn dispatch_io_pins(
    chip: &mut adsp2146x::Adsp2146x,
    link: &mut Link<'_>,
    (sub, args): (Option<&str>, &[u32]),
) -> bool {
    use adsp2146x::{AudioClockPins, ExtAudioClock, Port};
    let now = link.0.now();
    match (sub, args) {
        (Some("dai"), &[pin @ 1..=20, level @ 0..=1]) => {
            chip.set_pin((Port::Dai, pin as u8), level != 0, link);
            true
        }
        (Some("clock"), &[fs @ 1..=20, clk @ 1..=20, hz, bits @ 1..=65536])
            if fs != clk && hz <= 1_000_000 =>
        {
            let clock = (hz != 0).then(|| ExtAudioClock::from_rate(now, hz.into(), bits));
            let pins = AudioClockPins {
                fs: fs as u8,
                clk: Some(clk as u8),
            };
            chip.set_audio_clock(pins, clock, link);
            true
        }
        _ => false,
    }
}

// TRLC-LINKS: REQ-SIM-043
/// `c [N]`: continue (for at most N cycles).
fn cmd_cont(s: &mut Session, w: &[&str]) {
    let n = w.get(1).and_then(|s| num(s)).unwrap_or(u64::MAX);
    let h = s.resume(n);
    show_stop(&mut s.d, &h);
}

// TRLC-LINKS: REQ-SIM-043
/// `s`, `n`, `si`, `finish`: step a line, over a call, an instruction, or out.
fn cmd_step(s: &mut Session, w: &[&str]) {
    let k = match w[0] {
        "s" => StepKind::Line,
        "n" => StepKind::Over,
        "si" => StepKind::Instruction,
        _ => StepKind::Out,
    };
    let h = s.step(k);
    show_stop(&mut s.d, &h);
}

// TRLC-LINKS: REQ-SIM-043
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

// TRLC-LINKS: REQ-SIM-043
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

// TRLC-LINKS: REQ-SIM-043
/// `p EXPR`: a register, or a variable's value with its readings.
fn cmd_print(s: &mut Session, w: &[&str]) {
    let Some(e) = w.get(1) else { return };
    let d = &mut s.d;
    match sharc::Ureg::parse(e) {
        // (a data register's 40 bits, as `regs` shows them)
        Some(u) if u.is_dreg() || u.is_cdreg() => {
            let v = d.sim.core.pe[usize::from(u.is_cdreg())].r[usize::from(u.index())];
            println!("{}", View::Ext40.show(v));
        }
        Some(u) => println!("{:#x}", d.sim.reg(u)),
        None => println!("{}", d.print_symbol(e).unwrap_or("?".into())),
    }
}

// TRLC-LINKS: REQ-SIM-043
/// `set REG VALUE`.
fn cmd_set(s: &mut Session, w: &[&str]) {
    if let (Some(r), Some(v)) = (w.get(1), w.get(2).and_then(|s| num(s))) {
        println!("{}", s.d.set_register(r, v, false));
    }
}

// TRLC-LINKS: REQ-SIM-043
/// An address operand: a number or a symbol.
fn addr_arg(d: &Debugger, a: Option<&&str>) -> Option<u32> {
    a.and_then(|s| num(s).map(|v| v as u32).or_else(|| d.lookup(s)))
}

// TRLC-LINKS: REQ-SIM-043
/// `x ADDR [N] [VIEW]`: examine memory, as the view named or the natural one at ADDR.
fn cmd_examine(s: &mut Session, w: &[&str]) {
    let Some(a) = addr_arg(&s.d, w.get(1)) else {
        return;
    };
    let n = w.iter().skip(2).find_map(|s| num(s)).unwrap_or(8) as u32;
    let named = w.iter().skip(2).find_map(|v| View::parse(v));
    let v = named.unwrap_or_else(|| s.d.natural_view(a));
    let step = s.d.stride(a, v);
    for k in 0..n {
        let at = a.wrapping_add(k.wrapping_mul(step));
        let x = if at < 0x30000 && s.board.is_some() {
            s.board
                .as_ref()
                .and_then(|b| b.chip.peek(at))
                .map(u64::from)
        } else {
            s.d.peek(at, v)
        };
        println!("{at:#08x}: {}", x.map_or("--".into(), |x| v.show(x)));
    }
}

// TRLC-LINKS: REQ-SIM-043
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

// TRLC-LINKS: REQ-SIM-043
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
