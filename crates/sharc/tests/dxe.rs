// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Synthetic ELF32 DXE tests (CCES fixtures are local inputs, never checked in).
use sharc::{debug::Debugger, elf, Chip, NullBus, Sharc};

// TRLC-LINKS: REQ-SIM-030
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
    assert!(saw_main && d.sim.core.pc == done);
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

struct FixSec {
    idx: u32,
    ty: u32,
    flags: u32,
    addr: u32,
    payload: Vec<u8>,
    entsize: u32,
    link: u32,
}

fn fixture_addrs(chip: Chip, pm: bool) -> (u32, u32) {
    let code = chip.spec().mem.ivt_ram_pm;
    let data = if pm {
        0xC_02D0
    } else if chip == Chip::Adsp21371 {
        0xB_8000
    } else {
        0xB_2000
    };
    (code, data)
}

fn fixture_attrs(chip: Chip, pm: bool) -> Vec<u8> {
    let dxe_name = chip.spec().dxe_cpu_name.unwrap();
    let mut file_rec = vec![0x04];
    file_rec.extend_from_slice(dxe_name.as_bytes());
    file_rec.extend_from_slice(b"\0\x05\x04\x06\x0e\x08\x01");
    let mut attrs = b"A\0\0\0\0AnonADI\0".to_vec();
    attrs.push(1);
    attrs.extend(u32::try_from(file_rec.len() + 5).unwrap().to_le_bytes());
    attrs.extend(file_rec);
    for (index, bus, width) in [(2, 2, 48), (3, if pm { 2 } else { 1 }, 32)] {
        attrs.extend([2, 13, 0, 0, 0, index, 0, 0x12, bus, 0x13, width, 0x19, 2]);
    }
    let size = u32::try_from(attrs.len()).unwrap() - 1;
    put(&mut attrs, 1, size);
    attrs
}

fn fixture_metadata(code: u32, data: u32, pm: bool) -> (Vec<u8>, Vec<u8>) {
    let mut seg = Vec::new();
    let bus = if pm { 1 } else { 2 };
    for row in [[code, code, 1, 1, 0, 48], [data, data + 3, bus, 1, 0, 32]] {
        for v in row {
            seg.extend(v.to_le_bytes());
        }
    }
    let mut syms = vec![0; 48];
    put(&mut syms, 16, 13);
    put(&mut syms, 20, code);
    put(&mut syms, 24, 1);
    syms[28] = 0x12;
    syms[30] = 2;
    put(&mut syms, 32, 19);
    put(&mut syms, 36, data);
    put(&mut syms, 40, 4);
    syms[44] = 0x11;
    syms[46] = 3;
    (seg, syms)
}

fn append_section(b: &mut Vec<u8>, sec: FixSec) {
    let off = u32::try_from(b.len()).unwrap();
    let len = u32::try_from(sec.payload.len()).unwrap();
    b.extend(sec.payload);
    let words = [
        sec.idx * 2 - 1,
        sec.ty,
        sec.flags,
        sec.addr,
        off,
        len,
        sec.link,
        0,
        1,
        sec.entsize,
    ];
    for (k, v) in words.into_iter().enumerate() {
        put(b, 116 + sec.idx as usize * 40 + k * 4, v);
    }
    if sec.idx == 2 || sec.idx == 3 {
        let pflags = 4 | ((sec.flags & 1) << 1) | ((sec.flags & 4) >> 2);
        let ph = [1, off, sec.addr, sec.addr, len, len, pflags, 1];
        for (k, v) in ph.into_iter().enumerate() {
            put(b, 52 + (sec.idx as usize - 2) * 32 + k * 4, v);
        }
    }
}

fn fixture_data(stride: usize) -> Vec<u8> {
    let mut data = Vec::new();
    for v in [0x12345678u32, 0xabcdef01, 0x80000000, 0x7fffffff] {
        data.extend(v.to_be_bytes());
        data.extend(std::iter::repeat_n(0, stride - 4));
    }
    data
}

fn fixture_section(
    (idx, ty, flags): (u32, u32, u32),
    (addr, entsize, link): (u32, u32, u32),
    payload: Vec<u8>,
) -> FixSec {
    FixSec {
        idx,
        ty,
        flags,
        addr,
        payload,
        entsize,
        link,
    }
}

// Independently constructed ELF32 fixture for `chip`. Names intentionally carry no width hints.
fn fixture_for(chip: Chip, pm: bool, stride: usize) -> Vec<u8> {
    let mut b = vec![0; 52 + 64 + 7 * 40];
    let (code_addr, data_addr) = fixture_addrs(chip, pm);
    b[..7].copy_from_slice(b"\x7fELF\x01\x01\x01");
    b[16..20].copy_from_slice(&[2, 0, 0x85, 0]);
    for (p, v) in [(20, 1), (24, code_addr), (28, 52), (32, 116)] {
        put(&mut b, p, v);
    }
    b[40..52].copy_from_slice(&[52, 0, 32, 0, 2, 0, 40, 0, 7, 0, 1, 0]);
    let (seg, symbols) = fixture_metadata(code_addr, data_addr, pm);
    let attrs = fixture_attrs(chip, pm);
    let names = b"\0x\0y\0z\0a\0b\0c\0_main\0value\0".to_vec();
    let sections = [
        fixture_section((1, 3, 0), (0, 0, 0), names),
        fixture_section((2, 1, 6), (code_addr, 1, 0), vec![0; 6]),
        fixture_section((3, 1, 3), (data_addr, 1, 0), fixture_data(stride)),
        fixture_section((4, 0x70000003, 0), (0, 24, 1), seg),
        fixture_section((5, 0x70000002, 0), (0, 0, 0), attrs),
        fixture_section((6, 2, 0), (0, 16, 1), symbols),
    ];
    for sec in sections {
        append_section(&mut b, sec);
    }
    b
}

fn fixture(pm: bool, stride: usize) -> Vec<u8> {
    fixture_for(Chip::Adsp21371, pm, stride)
}

// TRLC-LINKS: REQ-SIM-030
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

fn xorshift(seed: &mut u64) -> u64 {
    *seed ^= *seed << 13;
    *seed ^= *seed >> 7;
    *seed ^= *seed << 17;
    *seed
}

fn try_load_parsed(m: &[u8], opts: &elf::dxe::Options) {
    if let Ok(obj) = elf::dxe::parse(m, opts) {
        let mut s = Sharc::new(450_000_000);
        if let Some(c) = elf::chip_of(&obj) {
            s.set_chip(c);
        }
        let _ = elf::dxe::load(&mut s, m, opts);
    }
}

fn mutate_and_try_load(base: &[u8], seed: &mut u64, opts: &elf::dxe::Options) {
    let mut m = base.to_vec();
    let flips = 1 + usize::try_from(xorshift(seed) % 4).unwrap();
    for _ in 0..flips {
        let pos = usize::try_from(xorshift(seed) % (m.len() as u64)).unwrap();
        m[pos] = match xorshift(seed) & 3 {
            0 => 0,
            1 => 0xFF,
            2 => m[pos].wrapping_add(1),
            _ => xorshift(seed).to_le_bytes()[0],
        };
    }
    try_load_parsed(&m, opts);
}

fn fuzz_random_inputs(seed: &mut u64, opts: &elf::dxe::Options) {
    for case in 0..800usize {
        let len = usize::try_from(xorshift(seed) % 513).unwrap();
        let mut buf: Vec<u8> = (0..len).map(|_| xorshift(seed).to_le_bytes()[0]).collect();
        if case % 2 == 0 && buf.len() >= 20 {
            buf[..7].copy_from_slice(b"\x7fELF\x01\x01\x01");
            buf[16..20].copy_from_slice(&[2, 0, 0x85, 0]);
        }
        assert!(elf::dxe::parse(&buf, opts).is_err(), "random case {case}");
    }
}

// TRLC-LINKS: REQ-SIM-030
#[test]
fn fuzz_malformed_and_mutated_dxe_inputs_never_panic() {
    let mut seed = 0x9E37_79B9_7F4A_7C15u64;
    let opts = elf::dxe::Options::default();
    fuzz_random_inputs(&mut seed, &opts);
    for base in [
        fixture_for(Chip::Adsp21371, false, 5),
        fixture_for(Chip::Adsp21469, true, 6),
        fixture_for(Chip::Adsp21489, false, 4),
    ] {
        for _ in 0..600 {
            mutate_and_try_load(&base, &mut seed, &opts);
        }
    }
}

// TRLC-LINKS: REQ-SIM-030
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

// TRLC-LINKS: REQ-SIM-030
#[test]
fn rejects_ambiguous_and_malformed_images() {
    let b = fixture(false, 5);
    for end in 0..b.len() {
        assert!(elf::parse(&b[..end]).is_err(), "truncation {end}");
    }
    let mut bad = b.clone();
    let symoff =
        u32::from_le_bytes(b[116 + 6 * 40 + 16..116 + 6 * 40 + 20].try_into().unwrap()) as usize;
    put(&mut bad, symoff + 40, 0);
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

// TRLC-LINKS: REQ-SIM-030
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

// TRLC-LINKS: REQ-SIM-030
#[test]
fn invalid_destination_does_not_partially_load() {
    let mut b = fixture(false, 5);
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

fn check_session_preserved(chip: Chip) {
    use sharc::mem::Width;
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
    let mut bad = good.clone();
    put(&mut bad, 24, 0);
    assert!(elf::parse(&bad).is_ok());
    assert!(d.load_program(&bad).unwrap_err().contains("no entry point"));
    assert_eq!(
        (d.sim.chip(), d.sim.core.pc, d.sim.strict, d.sim.side.now()),
        (chip, 0x90022, true, before_time)
    );
    assert_eq!(
        (
            d.sim.side.mem.read(0x90000, Width::W48).unwrap(),
            d.lookup("_main"),
            d.double_bits,
            d.addr_bps.clone(),
            d.sim.breakpoints.contains(&0x90022),
        ),
        (0x123456789abc, Some(0x90000), Some(40), vec![0x90022], true)
    );
    d.load_program(&good).unwrap();
    assert_eq!(
        (d.sim.chip(), d.sim.breakpoints.contains(&0x90022)),
        (Chip::Adsp21371, true)
    );
}

// TRLC-LINKS: REQ-SIM-030
#[test]
fn rejected_dxe_preserves_debugger_session_across_device_switch() {
    for chip in Chip::ALL {
        check_session_preserved(chip);
    }
}

fn check_resident_image(key: &str, reservations: Vec<usize>) {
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
    for reset in [false, true] {
        let mut d = Debugger::new(Sharc::new(96_000_000));
        d.setup.cclk = Some(96_000_000);
        d.sim.strict = true;
        d.load_program_with_dxe_options(&bytes, &options).unwrap();
        assert_eq!((d.sim.chip(), d.sim.core.pc), (Chip::Adsp21371, o.entry));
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
    }
    check_resident_rejections(&bytes, &options);
}

fn check_resident_rejections(bytes: &[u8], options: &elf::dxe::Options) {
    for end in [0, 19, 51, bytes.len() / 2, bytes.len() - 1] {
        assert!(elf::dxe::parse(&bytes[..end], options).is_err());
    }
    let mut bad = bytes.to_vec();
    bad[36] = 1;
    let wrong_chip = elf::dxe::Options {
        chip: Some(Chip::Adsp21469),
        no_init: options.no_init.clone(),
        ..Default::default()
    };
    assert!(elf::dxe::parse(&bad, options).is_err());
    assert!(elf::dxe::parse(bytes, &wrong_chip).is_err());
    assert!(options.no_init.is_empty() || elf::parse(bytes).is_err());
}

// TRLC-LINKS: REQ-SIM-030
#[test]
#[ignore = "requires DXE_DSP1, its DXE_DSP1_NO_INIT section index, and DXE_DSP2"]
fn resident_images_reach_main() {
    let reservation = std::env::var("DXE_DSP1_NO_INIT").unwrap().parse().unwrap();
    for (key, reservations) in [("DXE_DSP1", vec![reservation]), ("DXE_DSP2", vec![])] {
        check_resident_image(key, reservations);
    }
}
