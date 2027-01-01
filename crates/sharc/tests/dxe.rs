// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Synthetic ELF32 DXE tests (CCES fixtures are local inputs, never checked in).
use sharc::{debug::Debugger, elf, Chip, NullBus, Sharc};

#[test]
#[ignore = "requires local default-link CCES fixture DXE_DEFAULT"]
fn default_link_probe() {
    let path = std::env::var_os("DXE_DEFAULT").unwrap();
    let b = std::fs::read(path).unwrap();
    let original = elf::parse(&b).unwrap();
    assert_eq!(original.entry, 0);
    let mut s = Sharc::new(96_000_000);
    s.set_chip(Chip::Adsp21371);
    assert!(elf::load_elf(&mut s, &b)
        .unwrap_err()
        .contains("no entry point"));
    let options = elf::dxe::Options {
        entry: Some(0x90004),
        ..Default::default()
    };
    let mut d = Debugger::new(Sharc::new(96_000_000));
    d.setup.cclk = Some(96_000_000);
    d.sim.strict = true;
    d.load_program_with_dxe_options(&b, &options).unwrap();
    let info = d.info.as_ref().unwrap();
    let main = info.lookup_symbol("_main").unwrap();
    let done = info.lookup_symbol("_probe_done").unwrap();
    let result = info.lookup_symbol("_result").unwrap();
    let mut saw_main = false;
    let mut steps = 0;
    while d.sim.core.pc != done && steps < 10000 {
        saw_main |= d.sim.core.pc == main;
        d.sim.step(&mut NullBus).unwrap();
        steps += 1;
    }
    assert!(saw_main);
    assert_eq!(d.sim.core.pc, done);
    let values: Vec<_> = (0..6)
        .map(|i| {
            d.sim
                .side
                .mem
                .read(result + i, sharc::mem::Width::W32)
                .unwrap()
        })
        .collect();
    assert_eq!(values, [320, 0xffff_fda0, 0xffff_fef0, 1016, 165393, 0]);
}

fn put(b: &mut [u8], p: usize, v: u32) {
    b[p..p + 4].copy_from_slice(&v.to_le_bytes());
}

// Independently constructed ELF32 fixture for `chip`. Names intentionally carry no width hints.
fn fixture_for(chip: Chip, pm: bool, stride: usize) -> Vec<u8> {
    let mut b = vec![0; 52 + 64 + 7 * 40];
    let code_addr = chip.spec().mem.ivt_ram_pm;
    let data_addr: u32 = if pm {
        0xC_02D0
    } else {
        match chip {
            Chip::Adsp21371 => 0xB_8000,
            Chip::Adsp21469 | Chip::Adsp21489 | Chip::Adsp21569 => 0xB_2000,
        }
    };
    let dxe_name = chip.spec().dxe_cpu_name.unwrap();
    b[..7].copy_from_slice(b"\x7fELF\x01\x01\x01");
    b[16..20].copy_from_slice(&[2, 0, 0x85, 0]);
    put(&mut b, 20, 1);
    put(&mut b, 24, code_addr);
    put(&mut b, 28, 52);
    put(&mut b, 32, 116);
    b[40..52].copy_from_slice(&[52, 0, 32, 0, 2, 0, 40, 0, 7, 0, 1, 0]);
    let names = b"\0x\0y\0z\0a\0b\0c\0_main\0value\0";
    let mut seg = vec![];
    for row in [
        [code_addr, code_addr, 1, 1, 0, 48],
        [data_addr, data_addr + 3, if pm { 1 } else { 2 }, 1, 0, 32],
    ] {
        for v in row {
            seg.extend(v.to_le_bytes());
        }
    }
    let mut file_rec = vec![0x04];
    file_rec.extend_from_slice(dxe_name.as_bytes());
    file_rec.extend_from_slice(b"\0\x05\x04\x06\x0e\x08\x01");
    let mut attrs = b"A\0\0\0\0AnonADI\0".to_vec();
    attrs.push(1);
    attrs.extend(((file_rec.len() + 5) as u32).to_le_bytes());
    attrs.extend(file_rec);
    for (index, bus, width) in [(2, 2, 48), (3, if pm { 2 } else { 1 }, 32)] {
        attrs.extend([2, 13, 0, 0, 0, index, 0, 0x12, bus, 0x13, width, 0x19, 2]);
    }
    let size = u32::try_from(attrs.len()).unwrap() - 1;
    put(&mut attrs, 1, size);
    let mut symbols = vec![0; 48];
    put(&mut symbols, 16, 13);
    put(&mut symbols, 20, code_addr);
    put(&mut symbols, 24, 1);
    symbols[28] = 0x12;
    symbols[30] = 2;
    put(&mut symbols, 32, 19);
    put(&mut symbols, 36, data_addr);
    put(&mut symbols, 40, 4);
    symbols[44] = 0x11;
    symbols[46] = 3;
    let mut data = vec![];
    for v in [0x12345678u32, 0xabcdef01, 0x80000000, 0x7fffffff] {
        data.extend(v.to_be_bytes());
        data.extend(std::iter::repeat_n(0, stride - 4));
    }
    for (i, ty, flags, address, payload, entsize, link) in [
        (1, 3, 0, 0, names.to_vec(), 0, 0),
        (2, 1, 6, code_addr, vec![0; 6], 1, 0),
        (3, 1, 3, data_addr, data, 1, 0),
        (4, 0x70000003, 0, 0, seg, 24, 1),
        (5, 0x70000002, 0, 0, attrs, 0, 0),
        (6, 2, 0, 0, symbols, 16, 1),
    ] {
        let offset = u32::try_from(b.len()).unwrap();
        let len = u32::try_from(payload.len()).unwrap();
        b.extend(payload);
        for (k, v) in [
            i * 2 - 1,
            ty,
            flags,
            address,
            offset,
            len,
            link,
            0,
            1,
            entsize,
        ]
        .into_iter()
        .enumerate()
        {
            put(&mut b, 116 + i as usize * 40 + k * 4, v);
        }
        if i == 2 || i == 3 {
            for (k, v) in [
                1,
                offset,
                address,
                address,
                len,
                len,
                4 | ((flags & 1) << 1) | ((flags & 4) >> 2),
                1,
            ]
            .into_iter()
            .enumerate()
            {
                put(&mut b, 52 + (i as usize - 2) * 32 + k * 4, v);
            }
        }
    }
    b
}

fn fixture(pm: bool, stride: usize) -> Vec<u8> {
    fixture_for(Chip::Adsp21371, pm, stride)
}

#[test]
fn dxe_loader_supports_multiple_chips_generically() {
    for chip in [Chip::Adsp21371, Chip::Adsp21469, Chip::Adsp21489] {
        let b = fixture_for(chip, false, 5);
        let mut d = Debugger::new(Sharc::new(chip.spec().clock.default_cclk_hz));
        d.load_program(&b).unwrap();
        assert_eq!(d.sim.chip(), chip);
        let data_addr = d.lookup("value").unwrap();
        assert_eq!(
            d.sim
                .side
                .mem
                .read(data_addr, sharc::mem::Width::W32)
                .unwrap(),
            0x12345678
        );
    }
}

#[test]
fn fuzz_malformed_and_mutated_dxe_inputs_never_panic() {
    let mut seed = 0x9E37_79B9_7F4A_7C15u64;
    let mut next = || -> u64 {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        seed
    };
    let opts = elf::dxe::Options::default();
    // 1. Pure random inputs across sizes 0..=512 (including forced ELF+SHARC magic prefix).
    for case in 0..800usize {
        let len = (next() as usize) % 513;
        let mut buf: Vec<u8> = (0..len).map(|_| next() as u8).collect();
        if case % 2 == 0 && buf.len() >= 20 {
            buf[..7].copy_from_slice(b"\x7fELF\x01\x01\x01");
            buf[16..20].copy_from_slice(&[2, 0, 0x85, 0]);
        }
        let res = elf::dxe::parse(&buf, &opts);
        assert!(res.is_err(), "random case {case} unexpectedly parsed");
    }
    // 2. Single- and multi-byte mutations + integer-overflow header fields on valid fixtures.
    let bases = [
        fixture_for(Chip::Adsp21371, false, 5),
        fixture_for(Chip::Adsp21469, true, 6),
        fixture_for(Chip::Adsp21489, false, 4),
    ];
    for base in &bases {
        for _ in 0..600 {
            let mut m = base.clone();
            let flips = 1 + (next() as usize % 4);
            for _ in 0..flips {
                let pos = next() as usize % m.len();
                m[pos] = match next() & 3 {
                    0 => 0,
                    1 => 0xFF,
                    2 => m[pos].wrapping_add(1),
                    _ => next() as u8,
                };
            }
            if let Ok(obj) = elf::dxe::parse(&m, &opts) {
                let mut s = Sharc::new(450_000_000);
                if let Some(c) = elf::chip_of(&obj) {
                    s.set_chip(c);
                }
                let _ = elf::dxe::load(&mut s, &m, &opts);
            }
        }
    }
}

#[test]
fn data_widths_symbols_and_debugger() {
    for (pm, stride) in [(true, 6), (false, 5), (false, 4)] {
        let b = fixture(pm, stride);
        let o = elf::parse(&b).unwrap();
        assert_eq!(o.sections[3].size, 4);
        assert_eq!(
            o.sections[3].data,
            [0x12345678, 0xabcdef01, 0x80000000, 0x7fffffff]
        );
        assert_eq!(o.symbols[1].value, 0x90000);
        let mut d = Debugger::new(Sharc::new(96_000_000));
        d.load_program(&b).unwrap();
        assert_eq!(d.sim.chip(), Chip::Adsp21371);
        assert_eq!(
            d.sim
                .side
                .mem
                .read(o.sections[3].addr, sharc::mem::Width::W32)
                .unwrap(),
            0x12345678
        );
    }
}

#[test]
fn rejects_ambiguous_and_malformed_images() {
    let b = fixture(false, 5);
    for end in 0..b.len() {
        assert!(elf::parse(&b[..end]).is_err(), "truncation {end}");
    }
    // Removing the extent witness leaves 4- and 5-byte data strides possible.
    let mut bad = b.clone();
    let symoff =
        u32::from_le_bytes(b[116 + 6 * 40 + 16..116 + 6 * 40 + 20].try_into().unwrap()) as usize;
    put(&mut bad, symoff + 40, 0);
    // Widen the segment too, so neither candidate can be excluded by its boundary.
    let segoff =
        u32::from_le_bytes(b[116 + 4 * 40 + 16..116 + 4 * 40 + 20].try_into().unwrap()) as usize;
    put(&mut bad, segoff + 28, 0xb8010);
    assert!(elf::parse(&bad).unwrap_err().contains("ambiguous"));
    for p in [4, 5, 16, 18, 20, 36, 40, 42, 46] {
        let mut bad = b.clone();
        bad[p] = 0xff;
        assert!(elf::parse(&bad).is_err(), "header offset {p}");
    }
    let mut d = Debugger::new(Sharc::new(96_000_000));
    d.setup.chip = Some(Chip::Adsp21469);
    assert!(d.load_program(&b).is_err());
    assert_eq!(d.sim.chip(), Chip::Adsp21469);
}

#[test]
fn nobits_requires_explicit_initialization_policy() {
    use sharc::mem::Width;
    let mut b = fixture(false, 5);
    put(&mut b, 116 + 3 * 40 + 4, 8);
    put(&mut b, 52 + 32 + 16, 0);
    assert!(elf::parse(&b).is_err());
    for clear in [false, true] {
        let mut options = elf::dxe::Options::default();
        if clear {
            options.zero_fill.push(3);
        } else {
            options.no_init.push(3);
        }
        let mut s = Sharc::new(96_000_000);
        s.set_chip(Chip::Adsp21371);
        s.side.mem.write(0xb8000, Width::W32, 0x12345678).unwrap();
        elf::dxe::load(&mut s, &b, &options).unwrap();
        assert_eq!(
            s.side.mem.read(0xb8000, Width::W32).unwrap(),
            if clear { 0 } else { 0x12345678 }
        );
        options.no_init = vec![3];
        options.zero_fill = vec![3];
        assert!(elf::dxe::parse(&b, &options).is_err());
    }
}

#[test]
fn invalid_destination_does_not_partially_load() {
    let mut b = fixture(false, 5);
    // Move the data and its segment/symbol outside the part's RAM, keeping ELF coherent.
    put(&mut b, 116 + 3 * 40 + 12, 0xb4000);
    put(&mut b, 52 + 32 + 8, 0xb4000);
    put(&mut b, 52 + 32 + 12, 0xb4000);
    let seg =
        u32::from_le_bytes(b[116 + 4 * 40 + 16..116 + 4 * 40 + 20].try_into().unwrap()) as usize;
    put(&mut b, seg + 24, 0xb4000);
    put(&mut b, seg + 28, 0xb4003);
    let sym =
        u32::from_le_bytes(b[116 + 6 * 40 + 16..116 + 6 * 40 + 20].try_into().unwrap()) as usize;
    put(&mut b, sym + 36, 0xb4000);
    let mut s = Sharc::new(96_000_000);
    s.set_chip(Chip::Adsp21371);
    s.side
        .mem
        .write(0x90000, sharc::mem::Width::W48, 0x123456789abc)
        .unwrap();
    assert!(elf::load_elf(&mut s, &b).is_err());
    assert_eq!(
        s.side.mem.read(0x90000, sharc::mem::Width::W48).unwrap(),
        0x123456789abc
    );
}

#[test]
fn rejected_dxe_preserves_debugger_session_across_device_switch() {
    use sharc::mem::Width;
    for chip in [
        Chip::Adsp21371,
        Chip::Adsp21469,
        Chip::Adsp21489,
        Chip::Adsp21569,
    ] {
        let good = fixture(false, 5);
        let mut d = Debugger::new(Sharc::new(96_000_000));
        d.load_program(&good).unwrap();
        d.sim.set_chip(chip);
        d.sim.strict = true;
        d.sim.core.pc = 0x90022;
        d.sim.side.cycles = 1234;
        d.sim
            .side
            .mem
            .write(0x90000, Width::W48, 0x123456789abc)
            .unwrap();
        d.set_address_breakpoints(&[0x90022]);
        d.double_bits = Some(40);
        let before_time = d.sim.side.now();
        // Parsing succeeds, but load validation must reject the missing entry.
        let mut bad = good.clone();
        put(&mut bad, 24, 0);
        assert!(elf::parse(&bad).is_ok());
        let error = d.load_program(&bad).unwrap_err();
        assert!(error.contains("no entry point"), "{error}");
        assert_eq!(d.sim.chip(), chip);
        assert_eq!(d.sim.core.pc, 0x90022);
        assert!(d.sim.strict);
        assert_eq!(d.sim.side.now(), before_time);
        assert_eq!(
            d.sim.side.mem.read(0x90000, Width::W48).unwrap(),
            0x123456789abc
        );
        assert_eq!(d.lookup("_main"), Some(0x90000));
        assert_eq!(d.double_bits, Some(40));
        assert_eq!(d.addr_bps, [0x90022]);
        assert!(d.sim.breakpoints.contains(&0x90022));
        // A subsequent valid load still switches to the image's device and keeps breakpoints.
        d.load_program(&good).unwrap();
        assert_eq!(d.sim.chip(), Chip::Adsp21371);
        assert!(d.sim.breakpoints.contains(&0x90022));
    }
}

#[test]
#[ignore = "requires DXE_DSP1, its DXE_DSP1_NO_INIT section index, and DXE_DSP2"]
fn resident_images_reach_main() {
    let reservation = std::env::var("DXE_DSP1_NO_INIT").unwrap().parse().unwrap();
    for (key, reservations) in [("DXE_DSP1", vec![reservation]), ("DXE_DSP2", vec![])] {
        let bytes = std::fs::read(std::env::var(key).expect(key)).unwrap();
        let options = elf::dxe::Options {
            chip: None,
            no_init: reservations,
            ..Default::default()
        };
        let o = elf::dxe::parse(&bytes, &options).unwrap();
        let main = o
            .symbols
            .iter()
            .find(|s| s.name == "_main" || s.name == "main")
            .expect("main")
            .value;
        // Test reset-vector execution separately from the default ELF entry start.
        for reset in [false, true] {
            let mut d = Debugger::new(Sharc::new(96_000_000));
            d.setup.cclk = Some(96_000_000);
            d.sim.strict = true;
            d.load_program_with_dxe_options(&bytes, &options).unwrap();
            assert_eq!(d.sim.chip(), Chip::Adsp21371);
            assert_eq!(d.sim.core.pc, o.entry);
            assert_eq!(d.info.as_ref().unwrap().lookup_symbol("_main"), Some(main));
            if reset {
                d.sim.core.pc = 0x90004;
            }
            let mut steps = 0;
            while d.sim.core.pc != main && steps < 2000 {
                d.sim.step(&mut NullBus).unwrap();
                steps += 1;
            }
            assert_eq!(d.sim.core.pc, main, "{key}, reset={reset}");
            eprintln!("{key} reset={reset}: reached {main:#x} in {steps} steps");
        }
        // Truncations must produce errors, not panic or a partially parsed image.
        for end in [0, 19, 51, bytes.len() / 2, bytes.len() - 1] {
            assert!(elf::dxe::parse(&bytes[..end], &options).is_err());
        }
        let mut bad = bytes.clone();
        bad[36] = 1;
        assert!(elf::dxe::parse(&bad, &options).is_err());
        assert!(elf::dxe::parse(
            &bytes,
            &elf::dxe::Options {
                chip: Some(Chip::Adsp21469),
                no_init: options.no_init.clone(),
                ..Default::default()
            }
        )
        .is_err());
        if !options.no_init.is_empty() {
            assert!(elf::parse(&bytes).is_err());
        }
    }
}
