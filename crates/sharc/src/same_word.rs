// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Which instructions load and store the same word over DM and PM (`SHARC_SAME_WORD=1`): their
//! result depends on the order of the two accesses. DM is complete before PM (PGR 7-20), and in SIMD
//! both words of a bus move together (PGR 7-42), so two overlapping pairs meet in one or two words.

use crate::mem::{self, Loc, Space, Width};
use std::collections::BTreeMap;

/// The words of one access: PEx's and PEy's, each with its address.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Access {
    pub pm: bool,
    pub write: bool,
    pub words: [Option<(u32, Loc)>; 2],
}

/// A place in the program where the accesses of one instruction met, as it was the first time.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Meeting {
    /// The word that DM accessed.
    pub dm: u32,
    /// The word that PM accessed: the same address, or one that overlaps it in another width.
    pub pm: u32,
    /// Whether DM and PM store.
    pub stores: [bool; 2],
}

/// The watch of one core.
#[derive(Clone, Debug, Default)]
pub struct SameWord {
    /// The places by program counter.
    pub places: BTreeMap<u32, Meeting>,
    /// The instructions that accessed memory over both buses and stored over one or both.
    pub pairs: u64,
    now: [Option<Access>; 2],
}

// TRLC-LINKS: REQ-SIM-009
/// Where the word at `addr` lies, in 16-bit steps; external memory stands as a block of its own.
pub(crate) fn place(addr: u32, w: Width, plus: bool) -> Option<Loc> {
    const EXTERNAL: usize = usize::MAX;
    match mem::space(addr) {
        Space::Iop => None,
        Space::Ext => Some((EXTERNAL, 2 * addr as usize, shorts(w))),
        _ => mem::locate(addr, w, plus),
    }
}

// TRLC-LINKS: REQ-SIM-009
/// Device-aware alias location. Unlike coordinate-only `place`, rejects reserved and ROM
/// internal words, including partial words crossing the ADSP-21371 SRAM boundary.
pub(crate) fn place_in(addr: u32, w: Width, mem: &mem::InternalMem) -> Option<Loc> {
    match mem::space(addr) {
        Space::Iop | Space::Ext => place(addr, w, mem.chip.is_plus()),
        _ => mem.locate_ram(addr, w),
    }
}

// TRLC-LINKS: REQ-SIM-009
const fn shorts(w: Width) -> usize {
    match w {
        Width::W16 => 1,
        Width::W32 => 2,
        Width::W48 => 3,
        Width::W64 => 4,
    }
}

// TRLC-LINKS: REQ-SIM-009
fn overlap((b, s, n): Loc, (c, t, m): Loc) -> bool {
    b == c && s < t + m && t < s + n
}

impl SameWord {
    // TRLC-LINKS: REQ-SIM-009
    /// Notes an access of the current instruction.
    pub(crate) fn note(&mut self, a: Access) {
        self.now[usize::from(a.pm)] = Some(a);
    }

    // TRLC-LINKS: REQ-SIM-009
    /// The end of the instruction at `pc`: what to report if its accesses met here for the first
    /// time.
    pub(crate) fn judge(&mut self, pc: u32) -> Option<Meeting> {
        let [Some(dm), Some(pm)] = std::mem::take(&mut self.now) else {
            return None;
        };
        let moved = [dm, pm].iter().all(|a| a.words != [None; 2]);
        let stored = dm.write || pm.write;
        if !(moved && stored) {
            return None;
        }
        self.pairs += 1;
        let words = |a: Access| a.words.into_iter().flatten();
        let (d, p) = words(dm)
            .flat_map(|d| words(pm).map(move |p| (d, p)))
            .find(|(d, p)| overlap(d.1, p.1))?;
        let met = Meeting {
            dm: d.0,
            pm: p.0,
            stores: [dm.write, pm.write],
        };
        self.places.insert(pc, met).is_none().then_some(met)
    }

    // TRLC-LINKS: REQ-SIM-009
    /// The last line of a run, also when nothing met.
    pub fn summary(&self) -> String {
        format!(
            "same word: {} places, in {} instructions run that used both buses and stored",
            self.places.len(),
            self.pairs
        )
    }
}

impl std::fmt::Display for Meeting {
    // TRLC-LINKS: REQ-SIM-009
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let [dm, pm] = self.stores.map(|s| if s { "stores" } else { "loads" });
        write!(
            f,
            "same word: DM {dm} {:#x}, PM {pm} {:#x}",
            self.dm, self.pm
        )
    }
}

// TRLC-LINKS: REQ-SIM-009
#[test]
fn device_bounds_preserve_only_real_sram_aliases() {
    let mut m = mem::InternalMem::default();
    m.chip = sharc_chip::Chip::Adsp21371;
    assert!(overlap(
        place_in(0x9_0000, Width::W48, &m).unwrap(),
        place_in(0x9_8000, Width::W32, &m).unwrap()
    ));
    assert_eq!(
        [
            place_in(0x9_0000, Width::W32, &m),
            place_in(0x9_1555, Width::W48, &m),
            place_in(0x8_0000, Width::W48, &m),
        ],
        [None; 3]
    );
    assert_eq!(
        place_in(0x40_0000, Width::W32, &m),
        place(0x40_0000, Width::W32, false)
    );
}
