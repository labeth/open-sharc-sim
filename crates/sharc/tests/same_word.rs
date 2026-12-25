// ENGMODEL-OWNER-UNIT: FU-SHARC
//! One instruction loads and stores the same word: DM is first (PGR 7-20), also where the word
//! pairs of SIMD overlap by one word only (PGR 7-42), and the watch (`SHARC_SAME_WORD`) reports it.

mod common;

use common::*;
use sharc::regs::mode1::PEYEN;
use sharc::{NullBus, Sharc, Ureg, Width};
use sharc_isa::compute::AluOp;
use sharc_isa::insn::BitOp;
use sharc_isa::Op;

const PASSES: u16 = 100;
/// What PEx and PEy store in the first pass; each pass stores one more.
const STORED: [u32; 2] = [1_000, 2_000];
/// What the word `n` words from `DATA` holds before.
const BEFORE: u32 = 5_000;
/// The dual move in the program of `core`.
const PLACE: u32 = CODE + 10;

/// How the test runs: PEYEN, whether DM stores (else it loads), PM's distance from DM in words.
#[derive(Clone, Copy, Debug)]
struct Case {
    simd: bool,
    dm_stores: bool,
    apart: i32,
}

impl Case {
    // TRLC-LINKS: REQ-SIM-002
    /// All cases with the words up to three apart.
    fn all() -> impl Iterator<Item = Case> {
        (0..28).map(|n| Case {
            simd: n & 1 != 0,
            dm_stores: n & 2 != 0,
            apart: n / 4 - 3,
        })
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The elements that work.
    fn elements(self) -> usize {
        1 + usize::from(self.simd)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// What element `pe` has loaded in the last pass.
    fn loaded(self, pe: i32) -> u32 {
        // the loaded word, counted from the first stored one
        let from_store = pe
            + if self.dm_stores {
                self.apart
            } else {
                -self.apart
            };
        if from_store == 0 || (self.simd && from_store == 1) {
            // DM's store is there already, PM's is still that of the pass before
            let passes = u32::from(PASSES) - 1 - u32::from(!self.dm_stores);
            return STORED[usize::from(from_store == 1)] + passes;
        }
        let from_data = pe + if self.dm_stores { self.apart } else { 0 };
        BEFORE.wrapping_add_signed(from_data)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A core that has the loop of `PASSES` dual moves before it: R2 is loaded, R4 stored.
    fn core(self) -> Sharc {
        let (dm, pm) = if self.dm_stores { (4, 2) } else { (2, 4) };
        let next = Op::Compute(alu(AluOp::Add, [4, 4, 1]));
        let prog = [
            li(Ureg::i(0), DATA),
            li(Ureg::i(8), DATA.wrapping_add_signed(self.apart)),
            li(Ureg::m(0), 0),
            li(Ureg::m(8), 0),
            li(Ureg::l(0), 0),
            li(Ureg::l(8), 0),
            bit(BitOp::Set, Ureg::MODE1, u32::from(self.simd) * PEYEN),
            nop(),
            nop(),
            do_lce(PASSES, 3),
            dual(
                next,
                (self.dm_stores, 0, 0, dm),
                (!self.dm_stores, 8, 8, pm),
            ),
            nop(),
            nop(),
            idle(),
        ];
        let mut s = machine(&prog);
        for n in -4..8 {
            let (at, v) = (DATA.wrapping_add_signed(n), BEFORE.wrapping_add_signed(n));
            s.side.mem.write(at, Width::W32, u64::from(v)).unwrap();
        }
        for (pe, first) in s.core.pe.iter_mut().zip(STORED) {
            pe.r[1] = 1 << 8;
            pe.r[4] = u64::from(first) << 8;
        }
        s
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Runs `s` in a tier, to its IDLE; what the elements have loaded.
fn run(mut s: Sharc, (slow, jit): (bool, bool), elements: usize) -> (Sharc, Vec<u32>) {
    (s.slow_only, s.jit, s.jit_promote_work) = (slow, jit, 0);
    s.run(&mut NullBus, 10_000, None);
    let mut loaded = vec![fx(&s, 2), sfx(&s, 2)];
    loaded.truncate(elements);
    (s, loaded)
}

const TIERS: [(bool, bool); 3] = [(true, false), (false, false), (false, true)];

// TRLC-LINKS: REQ-SIM-002
#[test]
fn dm_is_complete_before_pm() {
    for case in Case::all() {
        let expected: Vec<u32> = [0, 1].map(|pe| case.loaded(pe))[..case.elements()].to_vec();
        for tier in TIERS {
            let (s, loaded) = run(case.core(), tier, case.elements());
            assert_eq!(loaded, expected, "{case:?} {tier:?}");
            assert_eq!(s.stats.jit > 0, tier.1 && cfg!(feature = "jit"), "{case:?}");
        }
    }
}

// TRLC-LINKS: REQ-SIM-009
#[test]
fn the_watch_names_each_place_once_and_changes_nothing() {
    for case in Case::all() {
        for tier in TIERS {
            let mut s = case.core();
            s.watch_same_word();
            let (s, loaded) = run(s, tier, case.elements());
            assert_eq!(loaded[0], case.loaded(0), "{case:?}");
            let watch = s.same_word.as_ref().unwrap();
            assert_eq!(watch.pairs, u64::from(PASSES), "{case:?} {tier:?}");
            let met = case.apart == 0 || (case.simd && case.apart.abs() == 1);
            let places: Vec<u32> = watch.places.keys().copied().collect();
            assert_eq!(places, if met { vec![PLACE] } else { vec![] }, "{case:?}");
        }
    }
}

// TRLC-LINKS: REQ-SIM-009
#[test]
fn the_report_says_which_words_met() {
    let case = Case {
        simd: true,
        dm_stores: false,
        apart: -1,
    };
    let mut s = case.core();
    s.watch_same_word();
    let (s, _) = run(s, TIERS[0], 2);
    let watch = s.same_word.as_ref().unwrap();
    let words = format!("DM loads {DATA:#x}, PM stores {DATA:#x}");
    assert_eq!(
        watch.places[&PLACE].to_string(),
        format!("same word: {words}")
    );
    assert!(watch.summary().starts_with("same word: 1 places, in 100 "));
}

// TRLC-LINKS: REQ-SIM-002
/// `dual.s`, assembled and linked, in a core that watches.
fn dual_s() -> Sharc {
    let options = sharc_as::Options::default();
    let (obj, d) = sharc_as::assemble_str("dual.s", include_str!("dual.s"), &options);
    let obj = obj.unwrap_or_else(|| panic!("{:?}", d.errors));
    let map = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../../open-sharc-toolchain/crates/sharc-ld/mem/adsp21469.mem"
    );
    let map = std::fs::read_to_string(map).unwrap();
    let map = sharc_ld::memory::MemoryMap::parse(&map).unwrap();
    let input = sharc_ld::Input {
        name: "dual.s".into(),
        obj,
    };
    let out = sharc_ld::link(&[input], &map, &sharc_ld::Options::default());
    let out = out.unwrap_or_else(|e| panic!("{}", e.0));
    let mut s = Sharc::new(450_000_000);
    s.watch_same_word();
    sharc::elf::load_elf(&mut s, &out.exe.to_bytes()).unwrap();
    s
}

/// The program for a chip: 1099 and 1100 with DM first; the watch names both of its instructions.
// TRLC-LINKS: REQ-SIM-002, REQ-SIM-009
#[test]
fn dual_s_tells_the_order() {
    for tier in TIERS {
        let (s, loaded) = run(dual_s(), tier, 1);
        assert_eq!((loaded[0], fx(&s, 4)), (1099, 1100), "{tier:?}");
        let watch = s.same_word.as_ref().unwrap();
        let stores: Vec<_> = watch.places.values().map(|m| m.stores).collect();
        assert_eq!(stores, [[false, true], [true, false]], "{tier:?}");
    }
}
