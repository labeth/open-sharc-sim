// ENGMODEL-OWNER-UNIT: FU-SHARC
//! ADSP-21371 classic core, vector selection and data-sheet table 3 SRAM aliases.
mod common;
use common::*;
use sharc::mem::{InternalMem, Region, Width};
use sharc::regs::sysctl::IIVT;
use sharc::{Chip, Ureg};

// TRLC-LINKS: REQ-SIM-002
#[test]
fn simd_pointer_table_replicates_dag_sources_but_pairs_data_registers() {
    use sharc_isa::{Cond, Op};
    let store = |reg| mem3((Cond::TRUE, Op::None), DM_WRITE, (reg, post(4, 4)));
    let prog = [
        li(Ureg::i(4), DATA),
        li(Ureg::m(4), 2),
        li(Ureg::i(12), 0xc0123),
        li(Ureg::m(14), 17),
        li(Ureg::r(0), 0x123),
        li(Ureg::s(0), 0x456),
        li(Ureg::MODE1, sharc::regs::mode1::PEYEN),
        nop(),
        store(Ureg::i(12)),
        store(Ureg::m(14)),
        store(Ureg::r(0)),
        idle(),
    ];
    for slow in [true, false] {
        let mut s = machine(&prog);
        s.set_chip(Chip::Adsp21371);
        s.slow_only = slow;
        let _ = s.run(&mut sharc::NullBus, 1000, None);
        for (i, value) in [0xc0123, 0xc0123, 17, 17, 0x123, 0x456]
            .into_iter()
            .enumerate()
        {
            assert_eq!(
                s.read_dm32(DATA + u32::try_from(i).unwrap()),
                Some(value),
                "word {i}, slow={slow}"
            );
        }
    }
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn self_rewriting_loop_executes_only_after_the_pipeline_drains() {
    // Same four iterations, with and without the leading NOP (EE-345, listing 7).
    for (length, expected) in [(1, 0), (2, 71)] {
        let mut program = vec![do_lce(4, length)];
        if length == 2 {
            program.push(nop());
        }
        let end = CODE + u32::try_from(length).unwrap();
        program.push(abs_move(PM_WRITE, Ureg::PX, end));
        let mut s = machine(&program);
        s.set_chip(Chip::Adsp21371);
        let replacement = li(Ureg::r(7), 71);
        s.core.px = replacement << 16;
        run_to(&mut s, end + 1, 32);
        assert_eq!(s.side.mem.read48(end), Ok(replacement));
        assert_eq!(fx(&s, 7), expected);
    }
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-008
#[test]
fn runs_as_the_2146x_core_with_its_own_vector_table() {
    let mut s = machine(&[li(Ureg::r(1), 7), nop(), nop()]);
    s.core.sysctl |= IIVT;
    assert_eq!((s.chip(), s.core.ivt_base()), (Chip::Adsp21469, 0x8_C000));
    s.set_chip(Chip::Adsp21371);
    assert_eq!((s.chip(), s.core.ivt_base()), (Chip::Adsp21371, 0x9_0000));
    run_to(&mut s, CODE + 2, 100);
    assert_eq!(fx(&s, 1), 7);
    s.reset(sharc::ResetKind::Hard);
    assert_eq!(s.chip(), Chip::Adsp21371);
    // The processor is not part of a saved state.
    let mut plain = machine(&[nop()]);
    plain.restore(&s.snapshot());
    assert_eq!(plain.chip(), Chip::Adsp21469);
    s.restore(&plain.snapshot());
    assert_eq!(s.chip(), Chip::Adsp21371);
    s.set_chip(Chip::Adsp21469);
    s.core.sysctl |= IIVT;
    assert_eq!(s.core.ivt_base(), 0x8_C000);
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn table3_sram_bounds_and_physical_aliases() {
    let mut m = InternalMem::default();
    m.chip = Chip::Adsp21371;
    for (b, lw, pm, nw, sw) in [
        (0, 0x4_C000, 0x9_0000, 0x9_8000, 0x13_0000),
        (1, 0x5_C000, 0xB_0000, 0xB_8000, 0x17_0000),
        (2, 0x6_0000, 0xC_0000, 0xC_0000, 0x18_0000),
        (3, 0x7_0000, 0xE_0000, 0xE_0000, 0x1C_0000),
    ] {
        let views = [
            (lw, Width::W64, 0xFFF),
            (pm, Width::W48, 0x1554),
            (nw, Width::W32, 0x1FFF),
            (sw, Width::W16, 0x3FFF),
        ];
        for (base, width, last) in views {
            let value = match width {
                Width::W16 => 0x5678,
                Width::W32 => 0x1234_5678,
                Width::W48 => 0xABCD_1234_5678,
                Width::W64 => 0xFEDC_ABCD_1234_5678,
            };
            m.write(base, width, value).unwrap();
            assert_eq!(m.read(base, width), Ok(value));
            assert_eq!(m.read(sw, Width::W16), Ok(0x5678));
            assert_eq!(m.read(lw, Width::W64).unwrap() & 0xFFFF, 0x5678);
            assert_eq!(m.read(pm, Width::W48).unwrap() & 0xFFFF, 0x5678);
            assert_eq!(m.read(nw, Width::W32).unwrap() & 0xFFFF, 0x5678);
            m.write(base + last, width, value).unwrap();
            assert_eq!(m.read(base + last, width), Ok(value));
            assert!(m.write(base + last + 1, width, value).is_err());
            assert!(m.read(base + last + 1, width).is_err());
            assert_eq!(m.locate_ram(base + last + 1, width), None);
            assert!(m.read(base - 1, width).is_err());
        }
        assert_eq!(m.read48(pm), m.read(pm, Width::W48));
        assert!(m.read48(pm + 0x1555).is_err());
        assert_eq!(m.nw32_ram(nw), Some((b, if b < 2 { 0x3_0000 } else { 0 })));
        assert!(m.nw32_ram(nw + 0x1FFF).is_some());
        assert_eq!(m.nw32_ram(nw - 1), None);
        assert_eq!(m.nw32_ram(nw + 0x2000), None);
        // Forced LW aligns the NW address to a pair; the last pair is complete.
        m.write(nw + 0x1FFF, Width::W64, 0x1122_3344_5566_7788)
            .unwrap();
        assert_eq!(m.read(lw + 0xFFF, Width::W64), Ok(0x1122_3344_5566_7788));
        assert!(m.write(nw + 0x2000, Width::W64, 0).is_err());
        // The first rejected PM48 spans one valid final short; failure must be atomic.
        m.write(sw + 0x3FFF, Width::W16, 0xBEEF).unwrap();
        assert!(m.write(pm + 0x1555, Width::W48, 0).is_err());
        assert_eq!(m.read(sw + 0x3FFF, Width::W16), Ok(0xBEEF));
        // Writes through each data alias invalidate the tracked instruction page.
        let (block, short, n) = m.locate_ram(pm, Width::W48).unwrap();
        m.mark_code(block, short, n);
        for (base, width, _) in views {
            let old = m.gen();
            m.write(base, width, 0).unwrap();
            assert_ne!(m.gen(), old);
        }
    }
    assert!(m.read(0x9_0000, Width::W48).is_ok());
    assert!(m.read(0x9_0000, Width::W32).is_err());
    assert_eq!(
        m.read(0x8_0000, Width::W48).unwrap_err().region,
        Region::Rom
    );
    assert_eq!(
        m.read(0x8_C000, Width::W48).unwrap_err().region,
        Region::Reserved
    );
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn normal_word_fast_lookup_matches_all_device_maps() {
    let mut m = InternalMem::default();
    for chip in Chip::ALL {
        m.chip = chip;
        for addr in 0x8_0000..0x10_0000 {
            assert_eq!(
                m.nw32_ram(addr).is_some(),
                m.read(addr, Width::W32).is_ok(),
                "{addr:#x}: chip={chip}"
            );
        }
    }
}

// TRLC-LINKS: REQ-SIM-002
#[test]
fn tiers_agree_when_a_loop_reaches_the_sram_boundary() {
    use sharc::{NullBus, Stop};
    use sharc_isa::Op;

    for crosses in [false, true] {
        let mut reference = None;
        for (slow, jit) in [(true, false), (false, false), (false, true)] {
            let prog = [
                do_lce(512, 3),
                mem3((T, Op::None), PM_READ, (Ureg::r(0), post(8, 8))),
                nop(),
                nop(),
                idle(),
            ];
            let mut s = machine(&prog);
            s.set_chip(Chip::Adsp21371);
            s.slow_only = slow;
            s.jit = jit;
            s.jit_promote_work = 0;
            s.strict = true;
            s.core.dag.i[8] = if crosses { 0xC_1F00 } else { 0xC_1D00 };
            s.core.dag.m[8] = 1;
            for a in 0xC_1D00..=0xC_1FFF {
                s.side.mem.write(a, Width::W32, u64::from(a)).unwrap();
            }
            let exit = s.run(&mut NullBus, 100_000, None);
            assert_eq!(matches!(exit.reason, Stop::Halt(_)), crosses, "{exit:?}");
            if !slow {
                assert!(s.stats.block + s.stats.jit > 0, "{:?}", s.stats);
            }
            if jit && cfg!(feature = "jit") {
                assert!(s.stats.jit > 0, "{:?}", s.stats);
            }
            let actual = (exit, s.core.pc, s.core.dag.i[8], fx(&s, 0));
            if let Some(expected) = &reference {
                assert_eq!(&actual, expected, "slow={slow}, jit={jit}");
            } else {
                reference = Some(actual);
            }
        }
    }
}
