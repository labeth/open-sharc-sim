// ENGMODEL-OWNER-UNIT: FU-SHARC
//! The programs of `tests/readings`: each asks the chip one question that the manual leaves open, or
//! whose answer in print we want to see confirmed. They compute only, so they can run on a chip whose
//! pins nobody drives. Here each runs twice: as it is, with our reading, and with the instruction
//! in question replaced by others that have the effect of the other reading. Both results are known
//! and differ, so a run on a chip tells the readings apart.

#[path = "common/elf.rs"]
mod elf;

use sharc::debug::{Debugger, Halt};
use sharc::{NullBus, Sharc};

/// The result words of `src`.
// TRLC-LINKS: REQ-SIM-002
fn run(src: &str, words: usize) -> Vec<u32> {
    let mut d = Debugger::new(Sharc::new(450_000_000));
    d.load_elf(&elf::build(src)).unwrap();
    assert_eq!(d.cont(&mut NullBus, 10_000), Halt::Idle);
    let r = d.lookup("_result").unwrap();
    (r..)
        .take(words)
        .map(|a| d.sim.read_dm32(a).unwrap())
        .collect()
}

/// `src` with the lines between its two marks replaced.
// TRLC-LINKS: REQ-SIM-002
fn with(src: &str, other: &str) -> String {
    let (before, rest) = src.split_once("// in question\n").unwrap();
    let (_, after) = rest.split_once("// up to here\n").unwrap();
    format!("{before}{other}\n{after}")
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn each_program_tells_two_readings_apart() {
    // (program, what stands for the other reading, our result, the other result)
    let cases: [(&str, &str, &[u32], &[u32]); 6] = [
        (
            include_str!("readings/wrap.s"),
            "    L0 = 5;\n    NOP;\n    MODIFY(I0, M0);\n    L0 = 4;",
            &[0, 3],
            &[4, 3],
        ),
        (
            include_str!("readings/move40.s"),
            "    DM(_result) = R0;\n    R1 = DM(_result);",
            &[0x3F80_0000],
            &[0],
        ),
        (
            include_str!("readings/rnd.s"),
            "    F1 = PASS F0;",
            &[0x4B80_0002],
            &[0x4B80_0001],
        ),
        (
            include_str!("readings/clip.s"),
            "    R2 = R0;",
            &[0xFFFF_FFFB],
            &[0x8000_0000],
        ),
        (
            include_str!("readings/ties.s"),
            "    MRF = R0 * R1 (SSF);\n    R2 = MR1F;\n    R3 = MR0F;\n    R3 = LSHIFT R3 BY -31;\n    R2 = R2 + R3;",
            &[0, 2],
            &[1, 2],
        ),
        (
            include_str!("readings/dual.s"),
            "    PM(I12, M12) = R0;\n    R2 = DM(I4, M4);\n    R4 = PM(I12, M12);\n    DM(I4, M4) = R3;",
            &[1099, 1100],
            &[100, 100],
        ),
    ];
    for (src, other, ours, theirs) in cases {
        assert_eq!(run(src, ours.len()), ours, "{src}");
        assert_eq!(run(&with(src, other), theirs.len()), theirs, "{src}");
    }
}

/// The manual gives the seeds' accuracy, not the seeds: a table of fewer bits shows as well.
// TRLC-LINKS: REQ-SIM-002
#[test]
fn the_seeds_of_recips_are_seen_one_by_one() {
    let src = include_str!("readings/recips.s");
    let seeds = run(src, 128);
    for (k, s) in seeds.iter().enumerate() {
        let x = 1.0 + k as f32 / 128.0;
        assert!((f32::from_bits(*s) * x - 1.0).abs() <= 1.0 / 128.0);
    }
    let short = "    F2 = RECIPS F0;\n    R3 = 0xFFFF8000;\n    R2 = R2 AND R3;";
    assert_ne!(run(&with(src, short), 128), seeds);
}

/// The order of the two accesses is the same in the interpreter, in the blocks and in the compiled
/// code.
// TRLC-LINKS: REQ-SIM-002
#[test]
fn dm_is_first_in_every_tier() {
    let image = elf::build(include_str!("readings/dual.s"));
    for (slow_only, jit) in [(true, false), (false, false), (false, true)] {
        let mut s = Sharc::new(450_000_000);
        (s.slow_only, s.jit, s.jit_promote_work) = (slow_only, jit, 0);
        sharc::elf::load_elf(&mut s, &image).unwrap();
        s.run(&mut NullBus, 10_000, None);
        let results = [2, 4].map(|r| s.core.pe[0].r[r] >> 8);
        assert_eq!(results, [1099, 1100], "slow {slow_only}, jit {jit}");
        let fast = s.stats.block + s.stats.jit > 0;
        assert_eq!(fast, !slow_only);
        assert_eq!(s.stats.jit > 0, jit && cfg!(feature = "jit"));
    }
}

/// The watch finds the two instructions of `dual.s`, and nothing in a program without such a pair.
// TRLC-LINKS: REQ-SIM-009
#[test]
fn the_watch_reports_dual() {
    let found = |src: &str| {
        let mut s = Sharc::new(450_000_000);
        s.watch_same_word();
        sharc::elf::load_elf(&mut s, &elf::build(src)).unwrap();
        s.run(&mut NullBus, 10_000, None);
        let watch = s.same_word.clone().unwrap();
        watch.places.values().map(|m| m.stores).collect::<Vec<_>>()
    };
    let dual = found(include_str!("readings/dual.s"));
    assert_eq!(dual, [[false, true], [true, false]]);
    assert!(found(include_str!("readings/wrap.s")).is_empty());
}
