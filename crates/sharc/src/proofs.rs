// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Kani proof harnesses (`cargo kani --no-default-features` in this crate, scripts/kani.sh):
//! properties of the DAG address arithmetic and the internal memory map for every input within
//! the stated bounds, not only the examples the unit tests use. The instruction decoder itself is
//! the toolchain's sharc-isa crate, whose own harnesses prove it.
#![cfg(kani)]

use crate::core::{CircBuf, Core};
use crate::mem::{
    locate, locate_for, ram_shorts_for, space, InternalMem, Space, Width, BLOCK_SHORTS,
};
use sharc_chip::Chip;

/// Circular-buffer post-modify (PGR 6-23): with the index inside the buffer and a modifier no
/// longer than the buffer (the PGR's condition for the equations), the new index stays inside
/// [B, B + L), differs from I + M by 0 or exactly one L, and "wrapped" says which.
// TRLC-LINKS: REQ-SIM-002
#[kani::proof]
fn circular_modify_stays_in_buffer() {
    let (i, m, b, l): (u32, u32, u32, u32) = kani::any();
    let (bi, li) = (b as i64, l as i64);
    kani::assume(l > 0 && bi + li <= 1i64 << 32);
    kani::assume(i >= b && (i as i64) < bi + li);
    let mi = m as i32 as i64;
    kani::assume(mi.abs() <= li);
    let (n, wrapped) = Core::circ(i, m, CircBuf { b, l });
    let sum = i as i64 + mi;
    assert!(n >= b && (n as i64) < bi + li);
    assert_eq!(wrapped, sum < bi || sum >= bi + li);
    let d = n as i64 - sum;
    assert!(d == 0 || d == li || d == -li);
    assert_eq!(wrapped, d != 0);
    kani::cover!(wrapped && mi > 0);
    kani::cover!(wrapped && mi < 0);
    kani::cover!(!wrapped);
}

/// The width a harness input selects.
fn any_width() -> Width {
    match kani::any::<u8>() % 4 {
        0 => Width::W16,
        1 => Width::W32,
        2 => Width::W48,
        _ => Width::W64,
    }
}

/// Shorts (16-bit columns) one access of the width occupies.
fn shorts(w: Width) -> usize {
    match w {
        Width::W16 => 1,
        Width::W32 => 2,
        Width::W48 => 3,
        Width::W64 => 4,
    }
}

/// Whether the address space admits an access of the width (PGR fig. 7-1: short words in
/// short-word space, normal and 48-bit words in normal-word space, long words in long- and
/// normal-word space).
fn admits(sp: Space, w: Width) -> bool {
    matches!(
        (sp, w),
        (Space::Sw, Width::W16)
            | (Space::Nw, Width::W32 | Width::W48 | Width::W64)
            | (Space::Lw, Width::W64)
    )
}

/// Internal memory map (PGR fig. 7-1, DS table 3): every address that resolves for a width
/// lands inside one of the four blocks with the shorts that width occupies, only a space that
/// admits the width resolves, and short words and long words always resolve in their own space.
// TRLC-LINKS: REQ-SIM-002
#[kani::proof]
#[kani::unwind(2)] // locate and space have no loop; the bound is stated for the record
fn internal_address_resolves_inside_a_block() {
    let addr: u32 = kani::any();
    let w = any_width();
    let plus: bool = kani::any();
    let sp = space(addr);
    let r = locate(addr, w, plus);
    if let Some((block, short, n)) = r {
        assert!(block < 4);
        assert!(short + n <= BLOCK_SHORTS);
        assert_eq!(n, shorts(w));
        assert!(admits(sp, w));
    }
    let own = matches!((sp, w), (Space::Sw, Width::W16) | (Space::Lw, Width::W64));
    assert!(!own || r.is_some());
    kani::cover!(matches!(r, Some((3, _, 3))));
    kani::cover!(r.is_none() && sp == Space::Nw);
    kani::cover!(plus && matches!(r, Some((0, 0x2_0000, 3))));
}

/// The direct normal-word path accepts exactly complete SRAM words in each chip's map.
// TRLC-LINKS: REQ-SIM-002
#[kani::proof]
#[kani::unwind(5)]
fn normal_word_bounds_match_physical_sram() {
    let addr: u32 = kani::any();
    let idx: usize = kani::any();
    kani::assume(idx < Chip::ALL.len());
    let chip = Chip::ALL[idx];
    let expected = locate_for(addr, Width::W32, chip).filter(|&(b, s, n)| {
        let (lo, hi) = ram_shorts_for(b, chip);
        s >= lo && s + n - 1 <= hi
    });
    let actual = InternalMem::nw32_for(addr, chip);
    assert_eq!(actual, expected.map(|(b, s, _)| (b, s)));
    kani::cover!(chip == Chip::Adsp21371 && actual.is_some());
    kani::cover!(chip == Chip::Adsp21371 && addr == 0x9_0000 && actual.is_none());
}
