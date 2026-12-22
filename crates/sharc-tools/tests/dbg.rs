// ENGMODEL-OWNER-UNIT: FU-TOOLS
//! The `sharc-dbg` and `sharc-dis` programs on both processors: a C program with native 40-bit
//! data and a two-word 40-bit `double`, built by the toolchain's sharc-cc when the test runs,
//! is run, inspected, profiled and debugged over DAP; the processor comes from the ELF file.
use sharc::dap::{read_message, unbase64, write_message};
use sharc::json::Json;
use sharc_isa::target::Cpu;
use std::io::{BufReader, Write};
use std::path::PathBuf;
use std::process::{Command, Output, Stdio};
use std::sync::OnceLock;

/// `tenth` is 0.1 rounded to 40 bits (0x3DCCCCCCCD), which no 32-bit float holds.
const PROG: &str = "#include <sharc40.h>
double DOUBLE_DM x[3] = { 1.0, 0.1, -2.5 };
static double DOUBLE_PM h[3] = { 3.0, 0.1, 0.0 };
double tenth;
float eighteen = 18.0f;
double dot;
volatile int five = 5;
int result;
__attribute__((noinline)) int square(int a)
{
    int b = a * a;
    return b + 1;
}
int main(void)
{
    double s = 0;
    for (int i = 0; i < 3; i++)
        s += x[i] * h[i];
    dot = s;
    tenth = x[1];
    h[2] = tenth;
    result = square(five);
    return 0;
}
";

/// The line of `PROG` that is `text`.
fn line(text: &str) -> usize {
    PROG.lines().position(|l| l.trim() == text).expect("line") + 1
}

/// `PROG` built for `cpu` with `-fdouble=40`, as an ELF file (built once for all tests).
fn elf(cpu: Cpu) -> &'static str {
    static BUILT: [OnceLock<String>; 2] = [const { OnceLock::new() }; 2];
    let k = Cpu::ALL
        .iter()
        .position(|&c| c == cpu)
        .expect("a processor");
    BUILT[k].get_or_init(|| build(cpu))
}

fn build(cpu: Cpu) -> String {
    let args = [
        format!("-mcpu={cpu}"),
        "-fdouble=40".into(),
        "-O2".into(),
        "-g".into(),
        "prog.c".into(),
    ];
    let o = sharc_cc::driver::parse_args(&args).expect("options");
    let asm = sharc_cc::driver::to_asm(PROG, "prog.c", &o).expect("compile");
    let obj = sharc_cc::driver::assemble(&asm, "prog.c", &o).expect("assemble");
    let out = sharc_cc::driver::link(vec![("prog.c".into(), obj)], &o).expect("link");
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR"));
    let path = dir.join(format!("dbg-{cpu}.elf"));
    std::fs::write(&path, out.exe.to_bytes()).expect("write the ELF file");
    path.to_str().expect("path").into()
}

/// Run a tool with `args` and `input` on its standard input.
fn run(exe: &str, args: &[&str], input: &[u8]) -> Output {
    let mut c = Command::new(exe)
        .args(args)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("start");
    // (a tool that refuses its options does not read the input)
    let _ = c.stdin.take().expect("stdin").write_all(input);
    c.wait_with_output().expect("finish")
}

/// The output of a `sharc-dbg` command-line session.
fn session(args: &[&str], commands: &str) -> String {
    let out = run(env!("CARGO_BIN_EXE_sharc-dbg"), args, commands.as_bytes());
    let err = String::from_utf8_lossy(&out.stderr);
    assert!(out.status.success(), "{err}");
    String::from_utf8(out.stdout).expect("text")
}

/// Every text of `want` is in `out`, in this order.
fn assert_in_order(out: &str, want: &[&str]) {
    let mut rest = out;
    for w in want {
        let at = rest.find(w);
        rest = &rest[at.unwrap_or_else(|| panic!("'{w}' is not next in:\n{out}"))..];
    }
}

// TRLC-LINKS: REQ-SIM-040, REQ-SIM-043
/// The command line: a breakpoint in a function, the call stack, a step out, and the variables
/// after the run: native 40-bit data before and after the start-up code has set IMDW, a two-word
/// `double`, a `float`, an `int`.
#[test]
fn command_line_session() {
    for cpu in Cpu::ALL {
        let p = elf(cpu);
        let out = session(
            &[p],
            "p x\nb square\nc\nbt\nfinish\nc\np x\nx x 3\nx h 3 w40\np tenth\nx tenth 1 f40\n\
             p eighteen\np result\nq\n",
        );
        let (one, tenth) = ("0x3f80000000 (fix 1065353216, flt 1)", "0x3dcccccccd");
        assert_in_order(
            &out,
            &[
                one,
                "Breakpoint(",
                "<_square>",
                "#0",
                "_square prog.c:",
                "_main prog.c:",
                "Step at",
                "<_main>",
                "Idle at",
                one,
                one,
                tenth,
                "flt 0.1)",
                "flt -2.5)",
                "flt 3)",
                "flt 0.1)",
                "flt 0.1)",
                "as double 0.1",
                "flt 0.1)",
                "flt 18)",
                "(fix 26,",
            ],
        );
    }
}

// TRLC-LINKS: REQ-SIM-043
/// Byte addresses name the same memory as the normal words on the ADSP-2156x.
#[test]
fn byte_addresses() {
    let p = elf(Cpu::Adsp2156x);
    let commands = "set R0 5\np R0\nx 0x2c0000 2\nx 0xb0000 2\nx 0x2c0000 4 w8\n";
    let out = session(&[p], commands);
    let rows: Vec<&str> = out
        .lines()
        .filter_map(|l| l.split_once(": "))
        .map(|r| r.1)
        .collect();
    assert_eq!(rows.len(), 8, "{out}");
    assert_eq!(rows[..2], rows[2..4], "{out}");
    assert!(
        out.contains("(fix 5,") && out.contains("0x2c0004: "),
        "{out}"
    );
}

/// A program in VISA code (short-word addresses) with a SHARC+ instruction.
const VISA: &str = "    .section .vtext, \"ax\", visa;
    .global _start;
_start:
    R1 = 1;
    R4 = 5;
    I1 = 0xB0000;
    I2 = W2B(I1);
    R0 = R1 + R4;
    NOP;
_halt:
    IDLE;
    JUMP _halt;
";

// TRLC-LINKS: REQ-SIM-043
/// VISA code of the ADSP-2156x: the variable-length listing and instruction steps.
#[test]
fn visa_code() {
    let args = ["-mcpu=adsp-2156x", "-nostdlib", "-g", "v.s"].map(String::from);
    let o = sharc_cc::driver::parse_args(&args).expect("options");
    let obj = sharc_cc::driver::assemble(VISA, "v.s", &o).expect("assemble");
    let out = sharc_cc::driver::link(vec![("v.s".into(), obj)], &o).expect("link");
    let p = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("dbg-visa.elf");
    std::fs::write(&p, out.exe.to_bytes()).expect("write the ELF file");
    let commands = "disas _start 5\nsi\nsi\nc\np I2\np R0\n";
    let out = session(&[p.to_str().expect("path")], commands);
    let want = [
        "I2 = W2B(I1)",
        "R0 = R1 + R4",
        "Step at",
        "Step at",
        "Idle at",
        "0x2c0000",
        "(fix 6,",
    ];
    assert_in_order(&out, &want);
}

// TRLC-LINKS: REQ-SIM-043
/// `-mcpu=` overrides the ELF file's processor; what does not fit that processor is an error
/// that names both, and an unknown processor is refused.
#[test]
fn processor_option() {
    let exe = env!("CARGO_BIN_EXE_sharc-dbg");
    let p = elf(Cpu::Adsp2156x);
    let fits = run(exe, &["-mcpu=adsp-21569", p], b"q\n");
    assert!(fits.status.success() && fits.stderr.is_empty(), "{fits:?}");
    let other = run(exe, &["-mcpu=adsp-2146x", p], b"q\n");
    let err = String::from_utf8_lossy(&other.stderr);
    assert!(!other.status.success(), "{err}");
    assert!(err.contains("linked for adsp-2156x"), "{err}");
    let unknown = run(exe, &["-mcpu=z80", p], b"");
    assert_eq!(unknown.status.code(), Some(2));
}

// TRLC-LINKS: REQ-SIM-040
/// `--profile` counts every cycle of the run.
#[test]
fn profile_accounts_for_every_cycle() {
    for cpu in Cpu::ALL {
        let p = elf(cpu);
        let args = ["--profile", p];
        let out = run(env!("CARGO_BIN_EXE_sharc-dbg"), &args, b"");
        let (text, err) = (
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr),
        );
        assert!(err.contains("stopped: Idle"), "{err}");
        let number = |s: &str, before: &str| -> u64 {
            let s = &s[..s
                .find(before)
                .unwrap_or_else(|| panic!("no '{before}': {s}"))];
            let digits = s.rsplit(' ').next().expect("a word");
            digits.parse().unwrap_or_else(|_| panic!("'{digits}'"))
        };
        assert_eq!(
            number(&text, " executing"),
            number(&err, " cycles"),
            "{cpu}"
        );
        assert!(
            text.contains("  _square") && text.contains("prog.c:"),
            "{text}"
        );
    }
}

/// A DAP session on the standard streams: `requests` as (command, arguments).
fn dap(args: &[&str], requests: &[(&str, String)]) -> Vec<Json> {
    let mut input = Vec::new();
    for (k, (command, arguments)) in requests.iter().enumerate() {
        let seq = k + 1;
        let r = format!(
            r#"{{"seq":{seq},"type":"request","command":"{command}","arguments":{arguments}}}"#
        );
        write_message(&mut input, &Json::parse(&r).expect("request")).expect("write");
    }
    let out = run(env!("CARGO_BIN_EXE_sharc-dbg"), args, &input);
    assert!(out.status.success(), "{:?}", out.stderr);
    let mut r = BufReader::new(&out.stdout[..]);
    std::iter::from_fn(|| read_message(&mut r).ok().flatten()).collect()
}

/// The bodies of the answers to `command`, all successful.
fn answers<'a>(msgs: &'a [Json], command: &str) -> Vec<&'a Json> {
    let of = msgs
        .iter()
        .filter(|m| m.get("command").str() == Some(command));
    of.map(|m| {
        assert_eq!(m.get("success").bool(), Some(true), "{}", m.dump());
        m.get("body")
    })
    .collect()
}

// TRLC-LINKS: REQ-SIM-040
/// A DAP client launches a program (the core follows the ELF file, not the server's command
/// line), stops at a line, and reads the stack, 40-bit memory and the disassembly.
#[test]
fn dap_launch() {
    for cpu in Cpu::ALL {
        let p = elf(cpu);
        let l = line("int b = a * a;");
        let msgs = dap(
            &["--dap-stdio"],
            &[
                ("initialize", "{}".into()),
                (
                    "launch",
                    format!(r#"{{"program":"{p}","stopOnEntry":false}}"#),
                ),
                (
                    "setBreakpoints",
                    format!(
                        r#"{{"source":{{"path":"/src/prog.c"}},"breakpoints":[{{"line":{l}}}]}}"#
                    ),
                ),
                ("configurationDone", "{}".into()),
                ("stackTrace", r#"{"threadId":1}"#.into()),
                ("evaluate", r#"{"expression":"*tenth"}"#.into()),
                ("evaluate", r#"{"expression":"*x"}"#.into()),
                (
                    "readMemory",
                    r#"{"memoryReference":"x","offset":6,"count":6}"#.into(),
                ),
                (
                    "disassemble",
                    r#"{"memoryReference":"0x90080","instructionCount":1}"#.into(),
                ),
                ("disconnect", "{}".into()),
            ],
        );
        let frames = answers(&msgs, "stackTrace")[0].get("stackFrames").arr();
        let name = |k: usize| frames[k].get("name").str();
        assert_eq!(
            (name(0), name(1)),
            (Some("_square"), Some("_main")),
            "{cpu}"
        );
        let values = answers(&msgs, "evaluate");
        assert!(values[1]
            .get("result")
            .str()
            .is_some_and(|s| s.ends_with("flt 1)")));
        let mem = answers(&msgs, "readMemory")[0];
        let data = unbase64(mem.get("data").str().expect("data"));
        assert_eq!(data, [0, 0xCD, 0xCC, 0xCC, 0xCC, 0x3D], "{cpu}");
    }
}

// TRLC-LINKS: REQ-SIM-090
/// sharc-dis reads SHARC+ encodings with `-mcpu=adsp-2156x` only: SYNC, B2W, a byte load and a
/// 64-bit float compute, in ISA and VISA form.
#[test]
fn disassembler_processor() {
    let source = "SYNC;\nI1 = B2W(I2);\nR2 = DM(0x2C0001) (BW);\nF1:0 = F3:2 + F5:4;\n";
    let words = |cpu: Cpu, section: &str| -> Vec<u64> {
        let opts = sharc_as::Options {
            cpu,
            ..Default::default()
        };
        let text = format!(
            ".section {section}{}\n{source}",
            if section == ".vtext" {
                ", \"ax\", visa"
            } else {
                ""
            }
        );
        let (o, d) = sharc_as::assemble_str("t.s", &text, &opts);
        let o = o.unwrap_or_else(|| panic!("{:?}", d.errors));
        o.sections[o.section_index(section).expect("code")]
            .data
            .clone()
    };
    let dis = |args: &[&str], w: &[u64]| {
        let hex: String = w.iter().map(|w| format!("{w:X}\n")).collect();
        let out = run(env!("CARGO_BIN_EXE_sharc-dis"), args, hex.as_bytes());
        assert!(out.status.success());
        String::from_utf8(out.stdout).expect("text")
    };
    let isa = words(Cpu::Adsp2156x, ".text");
    let want = ["SYNC", "I1 = B2W(I2)", "(BW)", "F1:0 = F3:2 + F5:4"];
    assert_in_order(&dis(&["-mcpu=adsp-2156x"], &isa), &want);
    let old = dis(&[], &isa);
    assert!(want.iter().all(|w| !old.contains(w)), "{old}");
    let visa = words(Cpu::Adsp2156x, ".vtext");
    assert_in_order(&dis(&["-mcpu=adsp-2156x", "-v"], &visa), &want);
}
