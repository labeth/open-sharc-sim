// ENGMODEL-OWNER-UNIT: FU-SHARC
//! SHARC+ memory system and system interrupts with programs built by the toolchain's sharc-cc
//! (`-mcpu=adsp-2156x -O2`, crt0 and libsharc-rt for SHARC+; sources in tests/plus_progs,
//! compiled when the test runs): code in L2 and L3 through the I-cache, data in L3 behind
//! DMC0, and an interrupt-driven program on the SEC.
use sharc::debug::{Debugger, Halt};
use sharc::mem::NullBus;
use sharc::Sharc;
use sharc_isa::target::Cpu;

/// The ELF of C program `file` (in tests/plus_progs) built by sharc-cc for SHARC+, linked with
/// the memory file `mem` there when given.
fn build(file: &str, mem: Option<&str>) -> Vec<u8> {
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/plus_progs/");
    let mut args = vec!["-mcpu=adsp-2156x".to_string(), "-O2".into()];
    if let Some(m) = mem {
        args.extend(["-T".into(), format!("{dir}{m}")]);
    }
    args.push(file.into());
    let o = sharc_cc::driver::parse_args(&args).expect("options");
    let src = std::fs::read_to_string(format!("{dir}{file}")).expect("source");
    let asm = sharc_cc::driver::to_asm(&src, file, &o).expect("compile");
    let obj = sharc_cc::driver::assemble(&asm, file, &o).expect("assemble");
    let out = sharc_cc::driver::link(vec![(file.into(), obj)], &o).expect("link");
    out.exe.to_bytes()
}

/// A SHARC+ core at 1 GHz running `elf` to its end (crt0's IDLE after main).
fn run(elf: &[u8], budget: u64) -> Debugger {
    let mut s = Sharc::new(1_000_000_000);
    s.set_cpu(Cpu::Adsp2156x);
    let mut d = Debugger::new(s);
    d.load_elf(elf).expect("load");
    assert_eq!(d.cont(&mut NullBus, budget), Halt::Idle);
    d
}

/// The 32-bit word at symbol `name`.
fn word(d: &Debugger, name: &str) -> u32 {
    let a = d.lookup(name).unwrap_or_else(|| panic!("symbol {name}"));
    d.sim.read_dm32(a).expect("internal data")
}

/// Reports other than the core MMRs the run-time library touches that the model leaves out.
fn unexpected_reports(d: &Debugger) -> Vec<String> {
    let known = ["core MMR 0x30024"];
    let unimpl = &d.sim.side.unimpl;
    unimpl
        .iter()
        .filter(|m| !known.iter().any(|k| m.contains(k)))
        .cloned()
        .collect()
}

/// far_code.c's `l2_poly`.
fn l2_poly(x: i32) -> u32 {
    (0..16).map(|i| (x * i) ^ i).sum::<i32>() as u32
}

// TRLC-LINKS: REQ-SIM-102, REQ-SIM-104
/// far_code.c: functions at ISA 0x5C0000 (L2) and 0x400000 (L3) and a table at normal word
/// 0x10180000 (L3), with crt0's I-cache: results equal the C semantics, the code runs through
/// the I-cache (a second call of the L2 function hits), and DMC0 was initialised first.
#[test]
fn code_in_l2_and_l3_through_the_icache() {
    let d = run(&build("far_code.c", Some("far.mem")), 2_000_000);
    let got = [
        word(&d, "l2_first"),
        word(&d, "l2_second"),
        word(&d, "l3_sum"),
    ];
    assert_eq!(got, [l2_poly(3), l2_poly(5), 840]);
    assert!(unexpected_reports(&d).is_empty(), "{:?}", d.sim.side.unimpl);
    let ic = d
        .sim
        .plus_state()
        .and_then(|p| p.icache.as_ref())
        .expect("I-cache on");
    assert!(
        ic.misses > 0 && ic.hits > 20 * ic.misses,
        "{} / {}",
        ic.hits,
        ic.misses
    );
}

// TRLC-LINKS: REQ-SIM-105
/// sec_irq.c: two software-raised SEC sources (SEC_RAISE) reach the core as SECI, the
/// run-time library's dispatcher reads SHDBG_SECI_ID, acknowledges, runs the handler and
/// writes SEC_END; main sees both in order.
#[test]
fn interrupt_driven_program_on_the_sec() {
    let d = run(&build("sec_irq.c", None), 2_000_000);
    assert_eq!(word(&d, "sec_count"), 2);
    assert_eq!(word(&d, "__sharc_exit_code"), 3029);
    assert!(unexpected_reports(&d).is_empty(), "{:?}", d.sim.side.unimpl);
}
