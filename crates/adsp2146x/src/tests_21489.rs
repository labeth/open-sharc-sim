// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! Synthetic ADSP-21489 boot/controller checks, HWR 4-158, A-33..A-38 and DS table 10.
use crate::mock::MockCore;
use crate::tests::T;
use crate::{Adsp2146x, Chip, Config, ExtBank, ResetKind};

const IVT_NW_21489: u32 = Chip::Adsp21489.spec().mem.ivt_ram_nw;

// TRLC-LINKS: REQ-SIM-008
fn chip(boot_cfg: u8) -> T {
    let mut t = T {
        p: Adsp2146x::for_chip(
            Chip::Adsp21489,
            Config {
                boot_cfg,
                ..Default::default()
            },
        ),
        c: MockCore::new(),
    };
    t.reset(ResetKind::PowerOn);
    t
}

// TRLC-LINKS: REQ-SIM-008
fn arm(t: &mut T) {
    // HWR refresh example, 4-37..4-38; same public sequence as sharc-ldr's boot kernel.
    t.wr(0x1801, 0xF1);
    t.wr(0x1802, 0x30406);
    t.wr(0x1800, 0x2A05_6362);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn variant_reset_and_register_ownership() {
    let mut t = chip(3);
    assert_eq!(
        (t.p.cclk_hz(), t.p.spec().mem.ivt_ram_nw),
        (200_000_000, IVT_NW_21489)
    );
    assert_eq!(
        (t.rd(0x1800), t.rd(0x1802), t.rd(0x1803)),
        (0x0102_000A, 0x3081A, 8)
    );
    assert_eq!(
        (
            t.p.ddr2_ready(),
            t.p.sdram_ready(),
            t.p.reg_addr("DDR2CTL0"),
            t.p.reg_addr("LCTL0"),
        ),
        (false, false, None, None)
    );
    t.wr(0x1812, 0x18018);
    assert_eq!((t.rd(0x1812), T::noboot().p.reg_addr("SDCTL")), (0, None));
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn initialization_requires_a_dummy_access_and_progresses_with_time_not_polls() {
    let mut t = chip(3);
    arm(&mut t);
    assert_eq!(t.p.ext_bank(0x200000), Some(ExtBank::Sdram(0)));
    assert_eq!(t.p.ext_bank(0x4000000), Some(ExtBank::Ami(1)));
    assert_eq!(t.p.ext_bank(0x10000000), None);
    t.run(1_000_000);
    assert_eq!(t.rd(0x1803) & 12, 12); // merely writing SDPSS cannot finish initialization
    assert!(t.p.ext_access(0x200000, false, &mut t.c));
    let end = t.p.next_event().unwrap();
    assert!(end > t.c.now);
    assert!(t.p.read_is_pure(0x1803));
    assert_eq!(t.p.iop_stable_until(0x1803), Some(end));
    for _ in 0..10 {
        assert_eq!(t.rd(0x1803) & 12, 4);
    }
    assert!(!t.p.sdram_ready());
    assert!(!t.p.ext_access(0x200001, true, &mut t.c));
    // Status is RO; clearing SDPSS in software does not cancel an RW1S command.
    t.wr(0x1803, 0);
    t.wr(0x1800, 0x2A05_2362);
    assert_ne!(t.rd(0x1800) & (1 << 14), 0);
    t.run(end - t.c.now - 1);
    assert_eq!(t.rd(0x1803) & 4, 4);
    t.run(1);
    assert_eq!(t.rd(0x1803), 0);
    assert_eq!(t.rd(0x1800) & (1 << 14), 0);
    assert!(t.p.sdram_ready());
    assert!(t.p.ext_access(0x200000, true, &mut t.c));
    t.wr(0x1800, 0x2A05_2366); // DSDCTL disables external access, not just reporting
    assert!(!t.p.sdram_ready());
    assert!(!t.p.ext_access(0x200000, false, &mut t.c));
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn running_reset_keeps_pending_and_completed_initialization_soft_reset_cancels() {
    let mut t = chip(3);
    arm(&mut t);
    assert!(t.p.ext_access(0x200000, false, &mut t.c));
    let end = t.p.next_event().unwrap();
    t.reset(ResetKind::Running);
    assert_eq!(t.p.next_event(), Some(end));
    assert_eq!(t.p.ext_bank(0x200000), Some(ExtBank::Sdram(0)));
    t.run(end - t.c.now);
    assert!(t.p.sdram_ready());
    t.reset(ResetKind::Running);
    assert!(t.p.sdram_ready());
    assert!(t.p.ext_access(0x200000, true, &mut t.c));
    t.reset(ResetKind::Soft);
    assert!(!t.p.sdram_ready());
    assert_eq!(t.rd(0x1803), 8);
    arm(&mut t);
    assert!(t.p.ext_access(0x200000, false, &mut t.c));
    t.reset(ResetKind::PowerOn);
    t.run(10_000_000);
    assert_eq!(t.rd(0x1803), 8);
    assert!(!t.p.sdram_ready());
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn all_documented_sdram_clock_ratios() {
    let mut t = chip(3);
    for (code, num, den) in [(0, 1, 2), (1, 2, 5), (2, 1, 3), (3, 2, 7), (4, 1, 4)] {
        t.wr(0x2000, 8 | (1 << 9) | (code << 18));
        assert_eq!(t.p.ep_clk_hz(), 200_000_000 * num / den);
    }
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn wrong_bank_disabled_port_and_invalid_width_do_not_start_initialization() {
    let mut t = chip(3);
    arm(&mut t);
    assert!(!t.p.ext_access(0x4000000, false, &mut t.c));
    assert!(t.p.next_event().is_none());
    t.wr(0x2001, 1 << 5); // PMCTL1.EPOFF
    assert!(!t.p.ext_access(0x200000, false, &mut t.c));
    assert!(t.p.next_event().is_none());
    t.wr(0x2001, 0);
    t.wr(0x1800, 0x2A04_6362); // reserved X16DE=0
    assert!(!t.p.ext_access(0x200000, false, &mut t.c));
    assert!(t.p.next_event().is_none());
    assert!(!t.p.sdram_ready());
}

// TRLC-LINKS: REQ-SIM-015
#[test]
fn spi_slave_boot_presets_and_transfer_use_21489_ivt() {
    let mut t = chip(0);
    assert_eq!(t.rd(0x1080), IVT_NW_21489 & 0x7FFFF);
    assert_eq!(t.rd(0x1082), 0x180);
    t.p.spi_set_ds(0, false, &mut t.c);
    for i in 0..384u16 {
        t.p.spi_slave_xfer(0, (u32::from(i.reverse_bits()), 16), &mut t.c);
        t.p.spi_slave_xfer(0, (0, 16), &mut t.c);
    }
    for i in 0..384 {
        assert_eq!(t.c.rd(IVT_NW_21489 + i), i);
    }
    assert_eq!(t.rd(0x1082), 0);
    assert_eq!(t.c.latched[1], 1);
    assert!(!t.p.sdram_ready()); // boot itself must not synthesize an initialized controller
    let t = chip(4); // no link-port boot on 21489 (DS table 10)
    assert!(t.p.reg_addr("LCTL0").is_none());
}

// TRLC-LINKS: REQ-SIM-008
/// What the chip reports when register `addr` is read.
fn report_of_read(t: &mut T, addr: u32) -> String {
    t.p.take_log();
    t.rd(addr);
    let log = t.p.take_log();
    log.iter().map(|e| format!("{e:?}")).collect()
}

// TRLC-LINKS: REQ-SIM-008
/// A register the manual gives to the ADSP-2147x/2148x (the watchdog) is "unmodelled" here and
/// "not present" on the ADSP-21469; an accelerator's is not present on the ADSP-21371.
#[test]
fn registers_of_the_own_family_are_not_called_absent() {
    let at = |c| T::for_chip(c, Config::default());
    assert!(report_of_read(&mut at(Chip::Adsp21489), 0x5400).contains("unmodelled"));
    assert!(report_of_read(&mut at(Chip::Adsp21469), 0x5400).contains("not present"));
    assert!(report_of_read(&mut at(Chip::Adsp21371), 0x5000).contains("not present"));
    assert!(at(Chip::Adsp21489).p.reg_addr("FIRCTL1").is_some());
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
/// No link ports, no link port clock ratio: LCKR reads 0. The external bus is 8 or 16 bits wide.
#[test]
fn no_link_clock_and_a_16_bit_external_bus() {
    let mut t = chip(3);
    t.wr(0x2000, t.p.peek(0x2000).unwrap() | 3 << 21);
    assert_eq!(t.rd(0x2000) >> 21 & 3, 0);
    assert!(!t.p.clock_report().contains("LCKR"));
    let amictl0 = t.p.reg_addr("AMICTL0").unwrap();
    t.wr(amictl0, 1 << 1);
    assert_eq!(t.rd(amictl0) >> 1 & 3, 1);
    let mut old = T::new(Config::default());
    old.wr(amictl0, 1 << 1);
    assert_eq!(old.rd(amictl0) >> 1 & 3, 0);
}
