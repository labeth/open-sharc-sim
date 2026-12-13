// ENGMODEL-OWNER-UNIT: FU-SHARC
//! sharc-dis against the Programming Reference examples: every PGR ch. 9 example (the assembler's
//! verbatim set) is assembled, disassembled by the `sharc-dis` binary, and the printed text is
//! assembled again; the two encodings must be identical.
use std::io::Write;
use std::process::{Command, Stdio};

const PGR: &str =
    include_str!("../../../../open-sharc-toolchain/crates/sharc-as/tests/data/pgr_examples.s");

fn asm1(line: &str) -> u64 {
    let src = format!(".section .text\n{line}\n");
    // one instruction on its own: a DO's end is not in the text, so no loop checks
    let opts = sharc_as::Options {
        no_loop_check: true, // PGR 4-54..4-74 loop-check exception (reviewed by the coordinator 2026-11-27): single-instruction encodings, no DO end in the text
        ..Default::default()
    };
    let (o, d) = sharc_as::assemble_str("t.s", &src, &opts);
    assert!(d.errors.is_empty(), "'{line}': {:?}", d.errors);
    let o = o.unwrap();
    let t = &o.sections[o.section_index(".text").unwrap()];
    assert_eq!(t.data.len(), 1, "'{line}'");
    t.data[0]
}

fn sharc_dis(words: &[u64]) -> Vec<String> {
    let mut c = Command::new(env!("CARGO_BIN_EXE_sharc-dis"))
        .args(["-f", "hex", "-a", "90000"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let text: String = words.iter().map(|w| format!("{w:012X}\n")).collect();
    c.stdin.take().unwrap().write_all(text.as_bytes()).unwrap();
    let out = c.wait_with_output().unwrap();
    assert!(out.status.success());
    String::from_utf8(out.stdout)
        .unwrap()
        .lines()
        .map(|l| l.to_string())
        .collect()
}

// TRLC-LINKS: REQ-SIM-090
#[test]
fn pgr_examples_disassemble_and_reassemble() {
    let lines: Vec<&str> = PGR
        .lines()
        .take_while(|l| !l.starts_with("// B"))
        .filter(|l| !l.starts_with("//") && !l.trim().is_empty())
        .collect();
    assert!(lines.len() >= 40, "{}", lines.len());
    let words: Vec<u64> = lines.iter().map(|l| asm1(l)).collect();
    let out = sharc_dis(&words);
    assert_eq!(out.len(), words.len());
    for ((line, w), d) in lines.iter().zip(&words).zip(&out) {
        // "ADDR  text;  /* comment */": the text up to the terminating ';'
        let text = d.split_once("  ").unwrap().1;
        let text = text.split(";").next().unwrap();
        assert_eq!(asm1(&format!("{text};")), *w, "'{line}' -> '{d}'");
    }
}
