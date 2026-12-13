// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Debug Adapter Protocol (DAP) server for SHARC cores, so VS Code and other DAP clients can
//! debug programs on the simulator: breakpoints by file:line, function and instruction address;
//! continue, pause, step (line, over, out, instruction); call stack (sharc-cc ABI); registers in
//! scopes PEx, PEy, MR, DAG, Sequencer, Status (each a DAP scope); memory (`readMemory`,
//! `writeMemory`); disassembly; `evaluate` of register names, symbols and `*addr`.
//!
//! Transport: DAP base protocol (`Content-Length` framed JSON) on any byte stream (stdio or
//! TCP). One DAP thread (id 1) per core. Memory references are SHARC addresses in the natural
//! width of their region (normal word 4 bytes, short word 2, long word 8, little-endian).
//!
//! The server drives a [`DapTarget`]: [`Standalone`] runs one core with its bus; the board
//! implements the trait for each core of the whole system (its `resume` advances all chips).
//!
//! `launch` arguments: `program` (ELF path), `stopOnEntry` (bool), `sourceRoot` (directory
//! joined to relative file names of the line table).

use crate::debug::{Debugger, Halt, StepKind};
use crate::json::Json;
use crate::mem::{SharcBus, Width};
use sharc_isa::Ureg;
use std::io::{self, BufRead, BufReader, Read, Write};
use std::sync::mpsc;

/// A debuggable core as seen by the DAP server.
pub trait DapTarget {
    fn debugger(&mut self) -> &mut Debugger;
    /// Run up to `max_cycles` (or until a breakpoint or idle).
    fn resume(&mut self, max_cycles: u64) -> Halt;
    fn step(&mut self, kind: StepKind) -> Halt;
    /// Load a program for `launch`.
    fn launch(&mut self, program: &str) -> Result<(), String> {
        let b = std::fs::read(program).map_err(|e| format!("{program}: {e}"))?;
        self.debugger().load_elf(&b)
    }
}

/// One core with its own bus.
// TRLC-LINKS: REQ-SIM-040
pub struct Standalone<B: SharcBus> {
    pub dbg: Debugger,
    pub bus: B,
}

impl<B: SharcBus> DapTarget for Standalone<B> {
    fn debugger(&mut self) -> &mut Debugger {
        &mut self.dbg
    }
    fn resume(&mut self, max_cycles: u64) -> Halt {
        self.dbg.cont(&mut self.bus, max_cycles)
    }
    fn step(&mut self, kind: StepKind) -> Halt {
        self.dbg.step(&mut self.bus, kind, 10_000_000)
    }
}

const B64: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

pub fn base64(b: &[u8]) -> String {
    let mut s = String::new();
    for c in b.chunks(3) {
        let n = (c[0] as u32) << 16
            | (*c.get(1).unwrap_or(&0) as u32) << 8
            | *c.get(2).unwrap_or(&0) as u32;
        for k in 0..4 {
            s.push(b64_digit(n, k, c.len()));
        }
    }
    s
}

/// Base64 digit `k` of the 24-bit group `n` of `len` bytes (`=` past them).
fn b64_digit(n: u32, k: usize, len: usize) -> char {
    if k <= len {
        B64[(n >> (18 - 6 * k)) as usize & 63] as char
    } else {
        '='
    }
}

pub fn unbase64(s: &str) -> Vec<u8> {
    let mut out = vec![];
    let mut acc = 0u32;
    let mut bits = 0;
    for c in s.bytes() {
        let v = match B64.iter().position(|&x| x == c) {
            Some(v) => v as u32,
            None => continue,
        };
        acc = acc << 6 | v;
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            out.push((acc >> bits) as u8);
        }
    }
    out
}

/// Read one framed message.
pub fn read_message(r: &mut impl BufRead) -> io::Result<Option<Json>> {
    let mut len = None;
    loop {
        let mut line = String::new();
        if r.read_line(&mut line)? == 0 {
            return Ok(None);
        }
        let l = line.trim();
        if l.is_empty() {
            break;
        }
        if let Some(v) = l.strip_prefix("Content-Length:") {
            len = v.trim().parse::<usize>().ok();
        }
    }
    let n = len.ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "no Content-Length"))?;
    let mut buf = vec![0u8; n];
    r.read_exact(&mut buf)?;
    Json::parse(&String::from_utf8_lossy(&buf))
        .map(Some)
        .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))
}

pub fn write_message(w: &mut impl Write, j: &Json) -> io::Result<()> {
    let s = j.dump();
    write!(w, "Content-Length: {}\r\n\r\n{s}", s.len())?;
    w.flush()
}

fn parse_addr(s: &str) -> Option<u32> {
    let s = s.trim();
    match s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        Some(h) => u32::from_str_radix(h, 16).ok(),
        None => s.parse().ok(),
    }
}

/// DAP session state.
pub struct DapServer<W: Write> {
    out: W,
    seq: i64,
    /// Cycles per `resume` slice while running (between checks for pause).
    pub slice: u64,
    source_root: Option<String>,
    stop_on_entry: bool,
}

impl<W: Write> DapServer<W> {
    pub fn new(out: W) -> Self {
        DapServer {
            out,
            seq: 1,
            slice: 2_000_000,
            source_root: None,
            stop_on_entry: true,
        }
    }

    fn send(&mut self, mut j: Json) -> io::Result<()> {
        if let Json::Obj(m) = &mut j {
            m.insert("seq".into(), Json::Num(self.seq as f64));
        }
        self.seq += 1;
        write_message(&mut self.out, &j)
    }

    fn respond(&mut self, req: &Json, r: Reply) -> io::Result<()> {
        let mut v = vec![
            ("type", Json::from("response")),
            ("request_seq", req.get("seq").clone()),
            ("command", req.get("command").clone()),
            ("success", Json::Bool(r.success)),
            ("body", r.body),
        ];
        if let Some(m) = r.message {
            v.push(("message", m.into()));
        }
        self.send(Json::obj(v))
    }

    fn event(&mut self, name: &str, body: Json) -> io::Result<()> {
        self.send(Json::obj(vec![
            ("type", "event".into()),
            ("event", name.into()),
            ("body", body),
        ]))
    }

    fn stopped(&mut self, h: &Halt) -> io::Result<()> {
        let (reason, desc) = match h {
            Halt::Step => ("step", String::new()),
            Halt::Breakpoint(a) => ("breakpoint", format!("breakpoint at {a:#x}")),
            Halt::Idle => ("pause", "core idle".into()),
            Halt::Budget => ("pause", String::new()),
            Halt::Error(m) => ("exception", m.clone()),
        };
        self.event(
            "stopped",
            Json::obj(vec![
                ("reason", reason.into()),
                ("description", desc.clone().into()),
                ("text", desc.into()),
                ("threadId", Json::Num(1.0)),
                ("allThreadsStopped", true.into()),
            ]),
        )
    }

    fn source_path(&self, file: &str) -> String {
        match &self.source_root {
            Some(r) if !file.starts_with('/') => format!("{}/{file}", r.trim_end_matches('/')),
            _ => file.to_string(),
        }
    }

    /// Serve requests from `input` until disconnect.
    pub fn serve<T: DapTarget, R: Read + Send + 'static>(
        &mut self,
        t: &mut T,
        input: R,
    ) -> io::Result<()> {
        let (tx, rx) = mpsc::channel::<Json>();
        std::thread::spawn(move || forward_messages(input, tx));
        while let Ok(req) = rx.recv() {
            if !self.handle(t, &req, &rx)? {
                break;
            }
        }
        Ok(())
    }

    /// Handle one request; returns false at disconnect.
    pub fn handle<T: DapTarget>(
        &mut self,
        t: &mut T,
        req: &Json,
        rx: &mpsc::Receiver<Json>,
    ) -> io::Result<bool> {
        let cmd = req.get("command").str().unwrap_or("").to_string();
        match cmd.as_str() {
            "configurationDone" => self.configuration_done(t, req, rx),
            "continue" => {
                let body = Json::obj(vec![("allThreadsContinued", true.into())]);
                self.respond(req, Reply::ok(body))?;
                self.run(t, rx)
            }
            "disconnect" | "terminate" => {
                self.respond(req, Reply::ok(Json::obj(vec![])))?;
                if cmd == "terminate" {
                    self.event("terminated", Json::obj(vec![]))?;
                }
                Ok(false)
            }
            _ => {
                self.request(t, req, &cmd)?;
                Ok(true)
            }
        }
    }

    /// A request that is answered and leaves the session as it is.
    fn request<T: DapTarget>(&mut self, t: &mut T, req: &Json, cmd: &str) -> io::Result<()> {
        match cmd {
            "initialize" => self.initialize(req),
            "launch" | "attach" => self.launch(t, req),
            "setBreakpoints"
            | "setFunctionBreakpoints"
            | "setInstructionBreakpoints"
            | "setExceptionBreakpoints" => self.breakpoints(t, req, cmd),
            "threads" | "stackTrace" | "scopes" | "variables" | "setVariable" | "evaluate" => {
                self.inspect(t, req, cmd)
            }
            "readMemory" | "writeMemory" | "disassemble" => self.memory(t, req, cmd),
            "next" | "stepIn" | "stepOut" | "pause" => self.stepping(t, req, cmd),
            _ => self.respond(req, Reply::fail(format!("unsupported request {cmd}"))),
        }
    }

    fn initialize(&mut self, req: &Json) -> io::Result<()> {
        let caps = Json::obj(vec![
            ("supportsConfigurationDoneRequest", true.into()),
            ("supportsFunctionBreakpoints", true.into()),
            ("supportsInstructionBreakpoints", true.into()),
            ("supportsReadMemoryRequest", true.into()),
            ("supportsWriteMemoryRequest", true.into()),
            ("supportsDisassembleRequest", true.into()),
            ("supportsSteppingGranularity", true.into()),
            ("supportsEvaluateForHovers", true.into()),
            ("supportsSetVariable", true.into()),
            ("supportsTerminateRequest", true.into()),
        ]);
        self.respond(req, Reply::ok(caps))?;
        self.event("initialized", Json::obj(vec![]))
    }

    fn launch<T: DapTarget>(&mut self, t: &mut T, req: &Json) -> io::Result<()> {
        let a = req.get("arguments");
        self.source_root = a.get("sourceRoot").str().map(str::to_string);
        self.stop_on_entry = a.get("stopOnEntry").bool().unwrap_or(true);
        let r = match a.get("program").str() {
            Some(p) => t.launch(p),
            None => Ok(()),
        };
        match r {
            Ok(()) => self.respond(req, Reply::ok(Json::obj(vec![]))),
            Err(e) => self.respond(req, Reply::fail(e)),
        }
    }

    fn configuration_done<T: DapTarget>(
        &mut self,
        t: &mut T,
        req: &Json,
        rx: &mpsc::Receiver<Json>,
    ) -> io::Result<bool> {
        self.respond(req, Reply::ok(Json::obj(vec![])))?;
        if !self.stop_on_entry {
            return self.run(t, rx);
        }
        self.event(
            "stopped",
            Json::obj(vec![
                ("reason", "entry".into()),
                ("threadId", Json::Num(1.0)),
                ("allThreadsStopped", true.into()),
            ]),
        )?;
        Ok(true)
    }

    /// The breakpoint requests: by source line, function name and instruction address
    /// (exception breakpoints: none).
    fn breakpoints<T: DapTarget>(&mut self, t: &mut T, req: &Json, cmd: &str) -> io::Result<()> {
        let a = req.get("arguments");
        let bps = match cmd {
            "setBreakpoints" => line_breakpoints(t.debugger(), a),
            "setFunctionBreakpoints" => function_breakpoints(t.debugger(), a),
            "setInstructionBreakpoints" => instruction_breakpoints(t.debugger(), a),
            _ => vec![],
        };
        let body = Json::obj(vec![("breakpoints", Json::Arr(bps))]);
        self.respond(req, Reply::ok(body))
    }

    /// Threads, the call stack, register scopes and variables, setting a register,
    /// evaluating an expression.
    fn inspect<T: DapTarget>(&mut self, t: &mut T, req: &Json, cmd: &str) -> io::Result<()> {
        let a = req.get("arguments");
        let r = match cmd {
            "threads" => {
                let th = Json::obj(vec![("id", Json::Num(1.0)), ("name", "SHARC core".into())]);
                Reply::ok(Json::obj(vec![("threads", Json::Arr(vec![th]))]))
            }
            "stackTrace" => Reply::ok(self.stack_trace(t.debugger())),
            "scopes" => Reply::ok(scopes(t.debugger())),
            "variables" => Reply::ok(variables(t.debugger(), a)),
            "setVariable" => set_variable(t.debugger(), a),
            _ => self.evaluate_request(t.debugger(), a),
        };
        self.respond(req, r)
    }

    /// The call stack as DAP frames.
    fn stack_trace(&self, d: &mut Debugger) -> Json {
        let frames = d.stack();
        let v: Vec<Json> = frames
            .iter()
            .enumerate()
            .map(|(k, f)| self.frame_json(k, f))
            .collect();
        let n = v.len();
        Json::obj(vec![
            ("stackFrames", Json::Arr(v)),
            ("totalFrames", Json::Num(n as f64)),
        ])
    }

    /// Frame `k` of the call stack.
    fn frame_json(&self, k: usize, f: &crate::debug::Frame) -> Json {
        let name = f.function.clone().unwrap_or_else(|| format!("{:#x}", f.pc));
        let mut o = vec![
            ("id", Json::Num(k as f64)),
            ("name", name.into()),
            ("line", f.line.unwrap_or(0).into()),
            ("column", Json::Num(1.0)),
            ("instructionPointerReference", format!("{:#x}", f.pc).into()),
        ];
        if let Some(file) = &f.file {
            let name = file.rsplit('/').next().unwrap_or(file).to_string();
            o.push((
                "source",
                Json::obj(vec![
                    ("name", name.into()),
                    ("path", self.source_path(file).into()),
                ]),
            ));
        }
        Json::obj(o)
    }

    /// `evaluate`.
    fn evaluate_request(&self, d: &mut Debugger, a: &Json) -> Reply {
        let e = a.get("expression").str().unwrap_or("").trim().to_string();
        match self.evaluate(d, &e) {
            Some(r) => Reply::ok(Json::obj(vec![
                ("result", r.into()),
                ("variablesReference", Json::Num(0.0)),
            ])),
            None => Reply::fail(format!("cannot evaluate '{e}'")),
        }
    }

    /// Reading and writing memory, disassembling.
    fn memory<T: DapTarget>(&mut self, t: &mut T, req: &Json, cmd: &str) -> io::Result<()> {
        let a = req.get("arguments");
        let r = match cmd {
            "readMemory" => Reply::ok(read_memory(t.debugger(), a)),
            "writeMemory" => write_memory(t.debugger(), a),
            _ => Reply::ok(disassemble(t.debugger(), a)),
        };
        self.respond(req, r)
    }

    /// Steps (line, over, out, instruction) and pause.
    fn stepping<T: DapTarget>(&mut self, t: &mut T, req: &Json, cmd: &str) -> io::Result<()> {
        self.respond(req, Reply::ok(Json::obj(vec![])))?;
        if cmd == "pause" {
            return self.stopped(&Halt::Budget);
        }
        let instr = req.get("arguments").get("granularity").str() == Some("instruction");
        let kind = match (cmd, instr) {
            ("stepOut", _) => StepKind::Out,
            (_, true) => StepKind::Instruction,
            ("next", _) => StepKind::Over,
            _ => StepKind::Line,
        };
        let h = t.step(kind);
        self.stopped(&h)
    }

    /// Run until a stop, handling requests that arrive meanwhile (pause, breakpoints).
    fn run<T: DapTarget>(&mut self, t: &mut T, rx: &mpsc::Receiver<Json>) -> io::Result<bool> {
        loop {
            let h = t.resume(self.slice);
            if h != Halt::Budget {
                self.stopped(&h)?;
                return Ok(true);
            }
            if let Some(go) = self.drain_requests(t, rx)? {
                return Ok(go);
            }
        }
    }

    /// The requests that arrived while running; `Some` when one ended the run.
    fn drain_requests<T: DapTarget>(
        &mut self,
        t: &mut T,
        rx: &mpsc::Receiver<Json>,
    ) -> io::Result<Option<bool>> {
        while let Ok(req) = rx.try_recv() {
            if let Some(go) = self.while_running(t, &req, rx)? {
                return Ok(Some(go));
            }
        }
        Ok(None)
    }

    /// A request while running: pause and disconnect end the run (whether the session goes
    /// on); any other is handled.
    fn while_running<T: DapTarget>(
        &mut self,
        t: &mut T,
        req: &Json,
        rx: &mpsc::Receiver<Json>,
    ) -> io::Result<Option<bool>> {
        match req.get("command").str() {
            Some("pause") => {
                self.respond(req, Reply::ok(Json::obj(vec![])))?;
                self.stopped(&Halt::Budget)?;
                Ok(Some(true))
            }
            Some("disconnect") | Some("terminate") => {
                self.respond(req, Reply::ok(Json::obj(vec![])))?;
                Ok(Some(false))
            }
            _ => Ok((!self.handle(t, req, rx)?).then_some(false)),
        }
    }

    /// `evaluate`: a register name, a symbol (its address), `*addr` / `*symbol` (one word in the
    /// natural width), or a number.
    fn evaluate(&self, d: &mut Debugger, e: &str) -> Option<String> {
        if let Some(rest) = e.strip_prefix('*') {
            let a = parse_addr(rest).or_else(|| d.lookup(rest.trim()))?;
            let w = Debugger::natural_width(a);
            let v = d.read_mem(a, w, 1)[0]?;
            return Some(format!("{v:#x} ({})", v as u32 as i32));
        }
        if e.eq_ignore_ascii_case("pc") {
            return Some(format!("{:#x}", d.sim.core.pc));
        }
        if let Some(u) = Ureg::parse(e) {
            if u.is_dreg() || u.is_cdreg() {
                let v = d.sim.core.pe[u.is_cdreg() as usize].r[u.index() as usize];
                return Some(format!(
                    "{:#x} (fix {}, flt {})",
                    v,
                    (v >> 8) as u32 as i32,
                    crate::float::to_f32(v)
                ));
            }
            return Some(format!("{:#x}", d.sim.reg(u)));
        }
        if let Some(a) = d.lookup(e) {
            return Some(format!("{a:#x}"));
        }
        parse_addr(e).map(|v| format!("{v:#x}"))
    }
}

/// A response: success, body, and an error message.
struct Reply {
    success: bool,
    body: Json,
    message: Option<String>,
}

impl Reply {
    fn ok(body: Json) -> Reply {
        Reply {
            success: true,
            body,
            message: None,
        }
    }
    fn fail(message: String) -> Reply {
        Reply {
            success: false,
            body: Json::obj(vec![]),
            message: Some(message),
        }
    }
    fn status(success: bool, body: Json) -> Reply {
        Reply {
            success,
            body,
            message: None,
        }
    }
}

/// Read framed messages from `input` and forward them until the stream or the receiver ends.
fn forward_messages<R: Read>(input: R, tx: mpsc::Sender<Json>) {
    let mut r = BufReader::new(input);
    while let Ok(Some(m)) = read_message(&mut r) {
        if tx.send(m).is_err() {
            break;
        }
    }
}

/// `setBreakpoints`: match the line table by the longest path suffix that has code.
fn line_breakpoints(d: &mut Debugger, a: &Json) -> Vec<Json> {
    let path = a.get("source").get("path").str().unwrap_or("").to_string();
    let lines: Vec<u32> = a
        .get("breakpoints")
        .arr()
        .iter()
        .filter_map(|b| b.get("line").num().map(|n| n as u32))
        .collect();
    let res = set_by_suffix(d, &path, &lines);
    res.iter()
        .map(|(l, addr)| {
            Json::obj(vec![
                ("verified", addr.is_some().into()),
                ("line", (*l).into()),
                (
                    "instructionReference",
                    addr.map(|x| Json::from(format!("{x:#x}")))
                        .unwrap_or(Json::Null),
                ),
            ])
        })
        .collect()
}

/// Set line breakpoints for `path`, else for its shorter suffixes until one has code.
fn set_by_suffix(d: &mut Debugger, path: &str, lines: &[u32]) -> Vec<(u32, Option<u32>)> {
    let mut cand: Vec<String> = vec![];
    let mut p = path;
    while let Some(k) = p.find('/') {
        p = &p[k + 1..];
        cand.push(p.to_string());
    }
    let mut res = d.set_line_breakpoints(path, lines);
    for c in &cand {
        if res.iter().any(|r| r.1.is_some()) {
            break;
        }
        d.set_line_breakpoints(path, &[]);
        res = d.set_line_breakpoints(c, lines);
    }
    res
}

/// `setFunctionBreakpoints`.
fn function_breakpoints(d: &mut Debugger, a: &Json) -> Vec<Json> {
    let names: Vec<String> = a
        .get("breakpoints")
        .arr()
        .iter()
        .filter_map(|b| b.get("name").str().map(str::to_string))
        .collect();
    d.set_function_breakpoints(&names)
        .iter()
        .map(|x| Json::obj(vec![("verified", x.is_some().into())]))
        .collect()
}

/// `setInstructionBreakpoints`.
fn instruction_breakpoints(d: &mut Debugger, a: &Json) -> Vec<Json> {
    let addrs: Vec<u32> = a
        .get("breakpoints")
        .arr()
        .iter()
        .filter_map(|b| b.get("instructionReference").str().and_then(parse_addr))
        .collect();
    d.set_address_breakpoints(&addrs);
    addrs
        .iter()
        .map(|_| Json::obj(vec![("verified", true.into())]))
        .collect()
}

/// `scopes`: one per register group.
fn scopes(d: &mut Debugger) -> Json {
    let v: Vec<Json> = d
        .registers()
        .iter()
        .enumerate()
        .map(|(k, (g, _))| {
            Json::obj(vec![
                ("name", (*g).into()),
                ("presentationHint", "registers".into()),
                ("variablesReference", Json::Num((1000 + k) as f64)),
                ("expensive", false.into()),
            ])
        })
        .collect();
    Json::obj(vec![("scopes", Json::Arr(v))])
}

/// `variables`: the registers of a group.
fn variables(d: &mut Debugger, a: &Json) -> Json {
    let r = a.get("variablesReference").num().unwrap_or(0.0) as usize;
    let groups = d.registers();
    let v: Vec<Json> = groups
        .get(r.wrapping_sub(1000))
        .map(|(_, regs)| {
            regs.iter()
                .map(|x| {
                    Json::obj(vec![
                        ("name", x.name.clone().into()),
                        ("value", x.text.clone().into()),
                        ("variablesReference", Json::Num(0.0)),
                    ])
                })
                .collect()
        })
        .unwrap_or_default();
    Json::obj(vec![("variables", Json::Arr(v))])
}

/// `setVariable`: a register.
fn set_variable(d: &mut Debugger, a: &Json) -> Reply {
    let name = a.get("name").str().unwrap_or("");
    let val = a.get("value").str().and_then(parse_addr).map(|v| v as u64);
    let ok = val.is_some_and(|v| d.set_register(name, v, false));
    Reply::status(ok, Json::obj(vec![("value", a.get("value").clone())]))
}

/// `readMemory` in the natural width of the address.
fn read_memory(d: &mut Debugger, a: &Json) -> Json {
    let mref = a.get("memoryReference").str().unwrap_or("0").to_string();
    let base = parse_addr(&mref).or_else(|| d.lookup(&mref)).unwrap_or(0);
    let off = a.get("offset").num().unwrap_or(0.0) as i64;
    let count = a.get("count").num().unwrap_or(0.0) as usize;
    let w = Debugger::natural_width(base);
    let wb = width_bytes(w);
    let first = (base as i64 + off / wb as i64) as u32;
    let words = count.div_ceil(wb) as u32;
    let vals = d.read_mem(first, w, words);
    let (mut bytes, unreadable) = word_bytes(&vals, wb, count);
    bytes.truncate(count);
    Json::obj(vec![
        ("address", format!("{first:#x}").into()),
        ("data", base64(&bytes).into()),
        ("unreadableBytes", Json::Num(unreadable as f64)),
    ])
}

/// The little-endian bytes of `wb`-byte words up to the first unreadable one, and the bytes
/// of `count` not read.
fn word_bytes(vals: &[Option<u64>], wb: usize, count: usize) -> (Vec<u8>, usize) {
    let mut bytes = vec![];
    for v in vals {
        let Some(x) = v else {
            let unreadable = count.saturating_sub(bytes.len());
            return (bytes, unreadable);
        };
        bytes.extend((0..wb).map(|i| (x >> (8 * i)) as u8));
    }
    (bytes, 0)
}

/// `writeMemory` in the natural width of the address.
fn write_memory(d: &mut Debugger, a: &Json) -> Reply {
    let base = a
        .get("memoryReference")
        .str()
        .and_then(parse_addr)
        .unwrap_or(0);
    let w = Debugger::natural_width(base);
    let wb = width_bytes(w);
    let first = (base as i64 + a.get("offset").num().unwrap_or(0.0) as i64 / wb as i64) as u32;
    let data = unbase64(a.get("data").str().unwrap_or(""));
    let vals: Vec<u64> = data
        .chunks(wb)
        .map(|c| {
            c.iter()
                .enumerate()
                .fold(0u64, |v, (i, &b)| v | (b as u64) << (8 * i))
        })
        .collect();
    let ok = d.write_mem(first, w, &vals);
    let body = Json::obj(vec![("bytesWritten", Json::Num(data.len() as f64))]);
    Reply::status(ok, body)
}

/// `disassemble`, with the source location of each instruction.
fn disassemble(d: &mut Debugger, a: &Json) -> Json {
    let base = a
        .get("memoryReference")
        .str()
        .and_then(parse_addr)
        .unwrap_or(0);
    let off = a.get("instructionOffset").num().unwrap_or(0.0) as i64;
    let n = a.get("instructionCount").num().unwrap_or(0.0) as u32;
    let start = (base as i64 + off).max(0) as u32;
    let ins = d.disassemble(start, n);
    let v: Vec<Json> = ins
        .iter()
        .map(|(addr, w, text)| {
            let (_, file, line) = d.where_is(*addr);
            let mut o = vec![
                ("address", format!("{addr:#x}").into()),
                ("instructionBytes", format!("{w:012x}").into()),
                ("instruction", text.clone().into()),
            ];
            if let (Some(f), Some(l)) = (file, line) {
                o.push(("location", Json::obj(vec![("path", f.into())])));
                o.push(("line", l.into()));
            }
            Json::obj(o)
        })
        .collect();
    Json::obj(vec![("instructions", Json::Arr(v))])
}

fn width_bytes(w: Width) -> usize {
    match w {
        Width::W16 => 2,
        Width::W32 => 4,
        Width::W48 => 6,
        Width::W64 => 8,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn b64() {
        assert_eq!(base64(b"Man"), "TWFu");
        assert_eq!(base64(b"Ma"), "TWE=");
        assert_eq!(unbase64("TWE="), b"Ma");
    }
}
