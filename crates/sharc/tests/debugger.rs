// ENGMODEL-OWNER-UNIT: FU-SHARC
//! ELF loading, debugger and profiler tests on programs built by the open toolchain
//! (sharc-as -g, sharc-ld with the default ADSP-21469 memory map).

#[path = "common/elf.rs"]
mod elf;

use elf::build;
use sharc::debug::{Debugger, Halt, StepKind};
use sharc::profile::Profiler;
use sharc::{NullBus, Sharc};

pub const PROG: &str = "    .section .text;
    .global _start;
_start:
    M5 = 0;
    M6 = 1;
    M7 = -1;
    M13 = 0;
    M14 = 1;
    M15 = -1;
    I7 = __stack_end;
    MODIFY(I7, -1);
    I6 = I7;
    R4 = 5;
    CJUMP _square (DB);
    DM(I7, M7) = R2;
    DM(I7, M7) = PC;
    DM(_result) = R0;
    LCNTR = 10, DO _loopend UNTIL LCE;
    R5 = R5 + R0;
_loopend:
    R6 = R6 + 1;
_halt:
    IDLE;
    JUMP _halt;
    .global _square;
_square:
    R0 = R4 * R4 (SSI);
    R0 = R0 + 1;
    I12 = DM(M7, I6);
    JUMP (M14, I12) (DB);
    NOP;
    RFRAME;
    .section .data;
    .global _result;
_result:
    .space 1;
";

fn line_of(src: &str, text: &str) -> u32 {
    src.lines().position(|l| l.trim() == text).expect("line") as u32 + 1
}

// TRLC-LINKS: REQ-SIM-040
#[test]
fn elf_runs_to_completion() {
    let elf = build(PROG);
    let mut d = Debugger::new(Sharc::new(450_000_000));
    d.load_elf(&elf).unwrap();
    let mut bus = NullBus;
    assert_eq!(d.cont(&mut bus, 10_000), Halt::Idle);
    let r = d.lookup("_result").unwrap();
    assert_eq!(d.sim.read_dm32(r), Some(26));
    assert_eq!((d.sim.core.pe[0].r[5] >> 8) as u32, 260);
}

// TRLC-LINKS: REQ-SIM-043
#[test]
fn emuidle_is_a_breakpoint_for_a_debugger() {
    // a software breakpoint stops under an emulator and is a NOP without one (PGR 8-6)
    let src = PROG.replace("    R4 = 5;", "    EMUIDLE;\n    R4 = 5;");
    let elf = build(&src);
    let mut d = Debugger::new(Sharc::new(450_000_000));
    d.load_elf(&elf).unwrap();
    let mut alone = d.sim.clone();
    let mut bus = NullBus;
    let Halt::Breakpoint(at) = d.cont(&mut bus, 10_000) else {
        panic!("did not stop");
    };
    assert_eq!(d.where_is(at).2, Some(line_of(&src, "R4 = 5;")));
    assert_eq!(d.cont(&mut bus, 10_000), Halt::Idle);
    // and in a step over lines, from the start
    d.sim = alone.clone();
    let h = (0..20).find_map(|_| match d.step(&mut bus, StepKind::Over, 1000) {
        Halt::Step => None,
        h => Some(h),
    });
    assert_eq!(h, Some(Halt::Breakpoint(at)));
    assert_eq!(alone.run(&mut bus, 10_000, None).reason, sharc::Stop::Idle);
}

#[test]
fn line_breakpoint_stack_and_stepping() {
    let elf = build(PROG);
    let mut d = Debugger::new(Sharc::new(450_000_000));
    d.load_elf(&elf).unwrap();
    let l = line_of(PROG, "R0 = R0 + 1;");
    let r = d.set_line_breakpoints("prog.s", &[l]);
    assert!(r[0].1.is_some(), "line {l} has code");
    let mut bus = NullBus;
    let h = d.cont(&mut bus, 10_000);
    assert!(matches!(h, Halt::Breakpoint(_)), "{h:?}");
    let st = d.stack();
    assert_eq!(st[0].function.as_deref(), Some("_square"));
    assert_eq!(st[0].line, Some(l));
    assert_eq!(
        st.get(1).and_then(|f| f.function.as_deref()),
        Some("_start"),
        "{st:?}"
    );
    // step out returns to _start after the call
    assert_eq!(d.step(&mut bus, StepKind::Out, 1000), Halt::Step);
    let (f, _, line) = d.where_is(d.sim.core.pc);
    assert_eq!(f.as_deref(), Some("_start"));
    assert_eq!(line, Some(line_of(PROG, "DM(_result) = R0;")));
    // step over a line
    assert_eq!(d.step(&mut bus, StepKind::Over, 1000), Halt::Step);
    assert_eq!(
        d.where_is(d.sim.core.pc).2,
        Some(line_of(PROG, "LCNTR = 10, DO _loopend UNTIL LCE;"))
    );
    // registers: PEy group present
    let regs = d.registers();
    assert!(regs.iter().any(|(g, v)| *g == "PEy" && v.len() == 16));
    // disassembly with symbol names
    let dis = d.disassemble(d.lookup("_start").unwrap(), 12);
    assert!(
        dis.iter().any(|(_, _, t)| t.contains("<_square>")),
        "{dis:?}"
    );
}

#[test]
fn profile_functions_lines_loops_and_folded_stacks() {
    let elf = build(PROG);
    let mut sim = Sharc::new(450_000_000);
    let info = sharc::elf::load_elf(&mut sim, &elf).unwrap();
    let p = Profiler::attach(&mut sim, Some(info.clone()), None);
    let mut bus = NullBus;
    let x = sim.run(&mut bus, 10_000, None);
    assert_eq!(x.reason, sharc::Stop::Idle);
    let p = p.lock().unwrap();
    let f = p.per_function(Some(&info));
    let sq = f
        .iter()
        .find(|(n, _)| n == "_square")
        .expect("square profiled");
    assert_eq!(sq.1.insns, 6);
    assert!(sq.1.branch >= 1);
    // the 10-iteration loop body: two instructions per pass
    let lp = info.lookup_symbol("_loopend").unwrap();
    assert_eq!(p.per_loop[&lp].insns, 20);
    let folded = p.folded();
    assert!(folded.contains("[start];_square "), "{folded}");
    let rep = p.report(Some(&info), 10);
    assert!(rep.contains("_square"), "{rep}");
}

/// The ABI's indirect call (`docs/abi.md` of the toolchain): `JUMP (M13, I13) (DB)` with the
/// return-address push `DM(I7, M7) = PC` in the second delay slot.
const INDIRECT: &str = "    .section .text;
    .global _start;
_start:
    M7 = -1;
    M13 = 0;
    M14 = 1;
    I7 = __stack_end;
    MODIFY(I7, -1);
    I6 = I7;
    R4 = 5;
    I13 = _square;
    R2 = I6;
    I6 = I7;
    JUMP (M13, I13) (DB);
    DM(I7, M7) = R2;
    DM(I7, M7) = PC;
    JUMP _after (DB);
    R1 = 1;
    R1 = 2;
    NOP;
_after:
    NOP;
_halt:
    IDLE;
    JUMP _halt;
    .global _square;
_square:
    R0 = R4 * R4 (SSI);
    R0 = R0 + 1;
    I12 = DM(M7, I6);
    JUMP (M14, I12) (DB);
    NOP;
    RFRAME;
";

#[test]
fn profile_indirect_abi_call_is_a_call() {
    let elf = build(INDIRECT);
    let mut sim = Sharc::new(450_000_000);
    let info = sharc::elf::load_elf(&mut sim, &elf).unwrap();
    let p = Profiler::attach(&mut sim, Some(info.clone()), None);
    let x = sim.run(&mut NullBus, 10_000, None);
    assert_eq!(x.reason, sharc::Stop::Idle);
    assert_eq!(sim.core.pe[0].r[0], 26 << 8);
    let p = p.lock().unwrap();
    let f = p.per_function(Some(&info));
    let sq = f.iter().find(|(n, _)| n == "_square").expect("square");
    assert_eq!(sq.1.insns, 6, "{f:?}");
    let folded = p.folded();
    // the callee has its own frame, and the return pops it again
    assert!(folded.contains("[start];_square "), "{folded}");
    assert!(!folded.contains("_square;"), "{folded}");
    // a delayed jump without a PC push stays a jump
    assert!(!folded.contains(";_after"), "{folded}");
}

/// The requests of a DAP session: launch `prog`, a breakpoint at line `l`, then the inspection
/// requests, a step out and the disconnect.
fn dap_requests(prog: &std::path::Path, l: u32) -> Vec<String> {
    vec![
        r#"{"seq":1,"type":"request","command":"initialize","arguments":{"adapterID":"sharc"}}"#.to_string(),
        format!(r#"{{"seq":2,"type":"request","command":"launch","arguments":{{"program":"{}","stopOnEntry":false}}}}"#, prog.display()),
        format!(r#"{{"seq":3,"type":"request","command":"setBreakpoints","arguments":{{"source":{{"path":"/proj/prog.s"}},"breakpoints":[{{"line":{l}}}]}}}}"#),
        r#"{"seq":4,"type":"request","command":"configurationDone"}"#.to_string(),
        r#"{"seq":5,"type":"request","command":"stackTrace","arguments":{"threadId":1}}"#.to_string(),
        r#"{"seq":6,"type":"request","command":"scopes","arguments":{"frameId":0}}"#.to_string(),
        r#"{"seq":7,"type":"request","command":"variables","arguments":{"variablesReference":1000}}"#.to_string(),
        r#"{"seq":8,"type":"request","command":"evaluate","arguments":{"expression":"R4"}}"#.to_string(),
        r#"{"seq":9,"type":"request","command":"readMemory","arguments":{"memoryReference":"_result","count":4}}"#.to_string(),
        r#"{"seq":10,"type":"request","command":"stepOut","arguments":{"threadId":1}}"#.to_string(),
        r#"{"seq":11,"type":"request","command":"disconnect"}"#.to_string(),
    ]
}

/// Run `reqs` through a DAP server on a standalone core; every message it sent.
fn dap_run(reqs: &[String]) -> Vec<sharc::json::Json> {
    use sharc::dap::{read_message, DapServer, Standalone};
    use sharc::json::Json;
    let (tx, rx) = std::sync::mpsc::channel();
    for r in reqs {
        tx.send(Json::parse(r).unwrap()).unwrap();
    }
    let mut target = Standalone {
        dbg: Debugger::new(Sharc::new(450_000_000)),
        bus: NullBus,
    };
    let mut out = Vec::new();
    {
        let mut srv = DapServer::new(&mut out);
        while let Ok(req) = rx.try_recv() {
            if !srv.handle(&mut target, &req, &rx).unwrap() {
                break;
            }
        }
    }
    let mut r = std::io::BufReader::new(&out[..]);
    let mut msgs = vec![];
    while let Ok(Some(m)) = read_message(&mut r) {
        msgs.push(m);
    }
    msgs
}

/// The response to command `cmd`.
fn resp(msgs: &[sharc::json::Json], cmd: &str) -> sharc::json::Json {
    msgs.iter()
        .find(|m| m.get("command").str() == Some(cmd))
        .unwrap_or_else(|| panic!("no {cmd}"))
        .clone()
}

/// The stopped events.
fn stops(msgs: &[sharc::json::Json]) -> Vec<&sharc::json::Json> {
    msgs.iter()
        .filter(|m| m.get("event").str() == Some("stopped"))
        .collect()
}

/// Launched, the breakpoint at line `l` verified and hit: the run after configurationDone
/// stopped there, in `_square` called from `_start`.
fn assert_dap_breakpoint(msgs: &[sharc::json::Json], l: u32) {
    assert_eq!(resp(msgs, "launch").get("success").bool(), Some(true));
    let bp = resp(msgs, "setBreakpoints");
    assert_eq!(
        bp.get("body").get("breakpoints").arr()[0]
            .get("verified")
            .bool(),
        Some(true),
        "{}",
        bp.dump()
    );
    assert_eq!(
        stops(msgs)[0].get("body").get("reason").str(),
        Some("breakpoint")
    );
    let st = resp(msgs, "stackTrace");
    let frames = st.get("body").get("stackFrames").arr();
    assert_eq!(
        (frames[0].get("name").str(), frames[0].get("line").num()),
        (Some("_square"), Some(l as f64))
    );
    assert_eq!(frames[1].get("name").str(), Some("_start"));
}

/// The PEy scope, 16 variables, R4 evaluated as fixed point, memory read, and the step out
/// stopped with reason "step".
fn assert_dap_inspection(msgs: &[sharc::json::Json]) {
    assert!(resp(msgs, "scopes")
        .get("body")
        .get("scopes")
        .arr()
        .iter()
        .any(|s| s.get("name").str() == Some("PEy")));
    assert_eq!(
        resp(msgs, "variables")
            .get("body")
            .get("variables")
            .arr()
            .len(),
        16
    );
    assert!(resp(msgs, "evaluate")
        .get("body")
        .get("result")
        .str()
        .unwrap()
        .contains("fix 5"));
    assert_eq!(
        stops(msgs).last().unwrap().get("body").get("reason").str(),
        Some("step")
    );
    let _ = resp(msgs, "readMemory");
}

#[test]
fn dap_session() {
    let elf = build(PROG);
    let dir = std::env::temp_dir().join(format!("sharc-dap-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let prog = dir.join("prog.elf");
    std::fs::write(&prog, &elf).unwrap();
    let l = line_of(PROG, "R0 = R0 + 1;");
    let msgs = dap_run(&dap_requests(&prog, l));
    assert_dap_breakpoint(&msgs, l);
    assert_dap_inspection(&msgs);
}
