// ENGMODEL-OWNER-UNIT: FU-SHARC
//! DS-2148x rev I table 5: the 21489's 5-Mbit memory map equals the 21469 map.
mod common;
use common::*;
use sharc::mem::Width;
use sharc::regs::sysctl::IIVT;
use sharc::{Chip, ResetKind, Ureg};

// TRLC-LINKS: REQ-SIM-002
#[test]
fn identity_execution_reset_snapshot_and_target_switch() {
    let mut s = machine(&[li(Ureg::r(1), 7), nop(), nop()]);
    s.set_chip(Chip::Adsp21489);
    s.core.sysctl |= IIVT;
    assert_eq!(s.chip(), Chip::Adsp21489);
    assert_eq!(s.core.ivt_base(), 0x8C000);
    assert_eq!(sharc::debug::default_cclk_for(s.chip()), 450_000_000);
    run_to(&mut s, CODE + 2, 100);
    assert_eq!(fx(&s, 1), 7);
    s.reset(ResetKind::Hard);
    assert_eq!(s.chip(), Chip::Adsp21489);
    let mut other = machine(&[nop()]);
    other.restore(&s.snapshot());
    assert_eq!(other.chip(), Chip::Adsp21469);
    s.restore(&other.snapshot());
    assert_eq!(s.chip(), Chip::Adsp21489);
    for chip in Chip::ALL {
        s.set_chip(chip);
        assert_eq!(s.chip(), chip);
    }
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn ram_boundaries_and_aliases_match_the_5mbit_data_sheet() {
    let mut s = machine(&[nop()]);
    s.set_chip(Chip::Adsp21489);
    for (lo, hi) in [
        (0x92000, 0x9DFFF),
        (0xB2000, 0xBDFFF),
        (0xC0000, 0xC7FFF),
        (0xE0000, 0xE7FFF),
    ] {
        assert!(s.side.mem.write(lo, Width::W32, 0x12345678).is_ok());
        assert!(s.side.mem.write(hi, Width::W32, 0xAABBCCDD).is_ok());
        assert!(s.side.mem.write(hi + 1, Width::W32, 1).is_err());
    }
    assert_eq!(s.side.mem.read(0x124000, Width::W16).unwrap(), 0x5678);
    assert_eq!(
        s.side.mem.read(0x49000, Width::W64).unwrap() & 0xFFFF_FFFF,
        0x12345678
    );
    let checks = [
        (s.side.mem.write(0x91FFF, Width::W32, 0).is_ok(), false),
        (s.side.mem.write(0x8C000, Width::W48, nop()).is_ok(), true),
        (s.side.mem.write(0x93FFF, Width::W48, nop()).is_ok(), true),
        (s.side.mem.write(0x94000, Width::W48, nop()).is_ok(), false),
    ];
    for (got, want) in checks {
        assert_eq!(got, want);
    }
}
