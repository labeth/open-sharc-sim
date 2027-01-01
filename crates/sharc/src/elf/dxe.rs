//! Read-only importer for the observed CCES ELF32 ADSP-21371 linked-image format.
//! ADI EE-110, “ELF Object File Format”, and CCES 2.9 Linker and Utilities Manual
//! rev 2.3 ch. 8, “Linker Output Files”, describe the DXE container. System V gABI
//! ch. 4 (ELF header, sections, symbols) and ch. 5 (program header) define its tables.
//!
//! ELF headers and metadata are little-endian; payload words are big-endian. In this
//! profile each bus has one storage stride (PM: four/five/six bytes, DM: four/five).
//! A unique stride must satisfy widths, segment bounds, section separation and symbol
//! extents across the image; divisibility alone is insufficient.
//! Logical width and bus come from per-section attributes, checked against segmentInfo;
//! neither section names nor divisibility choose the encoding. Other profiles fail closed.
//! CCES DWARF is deliberately not passed to the open toolchain's DWARF reader.
use sharc_chip::Chip;
use sharc_obj::{Bind, ObjKind, Object, SecFlags, Section, SymKind, SymSection, Symbol, Width};

#[derive(Default, Debug)]
pub struct Options {
    /// Explicit chip selection when file attributes are absent. Conflicts are errors.
    pub chip: Option<Chip>,
    /// ELF section indices explicitly known by the caller to be NO_INIT reservations.
    /// These must be NOBITS. Other NOBITS are rejected: the observed metadata does not
    /// distinguish zero-fill from NO_INIT, so silently clearing either is unsafe.
    pub no_init: Vec<usize>,
    /// NOBITS indices explicitly confirmed to require zero initialization.
    pub zero_fill: Vec<usize>,
    /// Explicit instruction start address. Default-link CCES files can have e_entry=0;
    /// parsing preserves that value, but loading requires an explicit executable start.
    /// Use 0x90004 to execute the ADSP-21371 RAM reset vector, not a guessed symbol.
    pub entry: Option<u32>,
}

fn err() -> String {
    "unsupported, ambiguous or malformed CCES DXE".into()
}
fn range(b: &[u8], off: u32, len: u32) -> Result<&[u8], String> {
    let end = off.checked_add(len).ok_or_else(err)?;
    b.get(off as usize..end as usize).ok_or_else(err)
}
fn u32_at(b: &[u8], p: usize) -> Result<u32, String> {
    Ok(u32::from_le_bytes(
        b.get(p..p + 4).ok_or_else(err)?.try_into().unwrap(),
    ))
}
fn u16_at(b: &[u8], p: usize) -> Result<u16, String> {
    Ok(u16::from_le_bytes(
        b.get(p..p + 2).ok_or_else(err)?.try_into().unwrap(),
    ))
}
fn string(b: &[u8], off: u32) -> Result<&str, String> {
    let tail = b.get(off as usize..).ok_or_else(err)?;
    let end = tail.iter().position(|&v| v == 0).ok_or_else(err)?;
    std::str::from_utf8(&tail[..end]).map_err(|_| err())
}
fn table(b: &[u8], off: u32, count: u16, stride: u16) -> Result<Vec<Vec<u32>>, String> {
    range(b, off, u32::from(count) * u32::from(stride))?
        .chunks_exact(stride as usize)
        .map(|s| (0..s.len()).step_by(4).map(|p| u32_at(s, p)).collect())
        .collect()
}

/// Import on an already selected ADSP-21371 core, validating every destination before
/// any writes. Initialized external memory is not supported by this importer yet.
pub fn load(
    sim: &mut crate::Sharc,
    bytes: &[u8],
    options: &Options,
) -> Result<super::DebugInfo, String> {
    let o = parse(bytes, options)?;
    validate_load(sim, &o)?;
    super::load_parsed(sim, &o)
}

pub(crate) fn validate_load(sim: &crate::Sharc, o: &Object) -> Result<(), String> {
    if o.entry == 0 {
        return Err("DXE has no entry point (e_entry=0); select an explicit entry, e.g. Options.entry=Some(0x90004) for RAM reset".into());
    }
    if let Some(target) = super::chip_of(o) {
        if sim.chip() != target {
            return Err(format!(
                "DXE targets {}, cannot load on {}",
                target.spec().part_name,
                sim.chip().spec().part_name
            ));
        }
    }
    let mut occupied = std::collections::BTreeSet::new();
    for sec in o.sections.iter().filter(|s| s.flags.alloc) {
        let w = super::section_width(sec.width).ok_or_else(err)?;
        for k in 0..sec.size {
            let addr = sec.addr.checked_add(k).ok_or_else(err)?;
            let (bank, short, count) = sim.side.mem.locate_ram(addr, w).ok_or_else(|| {
                format!(
                    "DXE section {}: destination {addr:#x} is not internal SRAM",
                    sec.name
                )
            })?;
            for n in short..short + count {
                if !occupied.insert((bank, n)) {
                    return Err("DXE sections overlap through physical memory aliases".into());
                }
            }
        }
    }
    Ok(())
}

/// Parse and validate the entire image before the simulator is touched.
pub fn parse(b: &[u8], options: &Options) -> Result<Object, String> {
    if b.get(..7) != Some(b"\x7fELF\x01\x01\x01")
        || u16_at(b, 16)? != 2
        || u16_at(b, 18)? != 0x85
        || u32_at(b, 20)? != 1
        || u32_at(b, 36)? != 0
        || u16_at(b, 40)? != 52
        || u16_at(b, 46)? != 40
        || u16_at(b, 42)? != 32
    {
        return Err(err());
    }
    let sh = table(b, u32_at(b, 32)?, u16_at(b, 48)?, 40)?;
    let ph = table(b, u32_at(b, 28)?, u16_at(b, 44)?, 32)?;
    if ph.len() != sh.iter().filter(|s| s[2] & 2 != 0).count()
        || ph.iter().any(|p| p[0] != 1)
        || sh.iter().any(|s| matches!(s[1], 4 | 9))
    {
        return Err("DXE must be fully linked with one LOAD per allocated section".into());
    }
    let names = sh.get(u16_at(b, 50)? as usize).ok_or_else(err)?;
    if names[1] != 3 {
        return Err(err());
    }
    let names = range(b, names[4], names[5])?;
    let mut attrs = None;
    let mut segments = None;
    for s in &sh {
        string(names, s[0])?;
        if s[1] != 8 {
            range(b, s[4], s[5])?;
        }
        // gABI ch. 4, “Sections”: SHT_LOPROC..SHT_HIPROC is processor-specific.
        // These records and packing constraints describe our own CCES 2.12.1
        // builds only, not a published ABI. See docs/open-questions.md #dxe.
        let slot = match s[1] {
            0x70000002 => &mut attrs,
            0x70000003 => &mut segments,
            _ => continue,
        };
        if slot.replace(range(b, s[4], s[5])?).is_some() {
            return Err(err());
        }
    }
    let mut section_attrs = std::collections::BTreeMap::new();
    let mut device = None;
    if let Some(a) = attrs {
        if a.first() != Some(&b'A')
            || u32_at(a, 1)? as usize != a.len() - 1
            || a.get(5..13) != Some(b"AnonADI\0")
        {
            return Err(err());
        }
        let mut p = 13;
        while p < a.len() {
            let tag = a[p];
            let len = u32_at(a, p + 1)? as usize;
            if len < 5 {
                return Err(err());
            }
            let end = p.checked_add(len).ok_or_else(err)?;
            let body = a.get(p + 5..end).ok_or_else(err)?;
            match tag {
                1 => {
                    // Observed file attributes (CCES 2.12.1): tag 0x04 NUL-terminated part name,
                    // followed by ABI/version bytes.
                    let rest = body.strip_prefix(&[0x04]).ok_or_else(err)?;
                    let nul = rest.iter().position(|&x| x == 0).ok_or_else(err)?;
                    let name = std::str::from_utf8(&rest[..nul]).map_err(|_| err())?;
                    let chip = Chip::from_dxe_name(name)
                        .ok_or_else(|| format!("unsupported DXE target processor `{name}`"))?;
                    if device.replace(chip).is_some() {
                        return Err("duplicate DXE file attribute record".into());
                    }
                }
                2 => {
                    if !matches!(body.len(), 8 | 10)
                        || body[1] != 0
                        || body[2] != 0x12
                        || !matches!(body[3], 1 | 2)
                        || body[4] != 0x13
                        || !matches!(body[5], 32 | 48)
                        || !(body[6..] == [0x19, 2] || body[6..] == [0x15, 1, 0x19, 2])
                        || section_attrs
                            .insert(body[0] as usize, (body[3] == 2, body[5]))
                            .is_some()
                    {
                        return Err(err());
                    }
                }
                _ => return Err(err()),
            }
            p = end;
        }
    }
    if device.zip(options.chip).is_some_and(|(a, b)| a != b) {
        return Err("conflicting DXE device selections".into());
    }
    let chip = device
        .or(options.chip)
        .ok_or_else(|| "DXE requires unambiguous target chip selection".to_string())?;
    let segments = segments.ok_or_else(err)?;
    if segments.len() % 24 != 0 {
        return Err(err());
    }
    let segments: Vec<Vec<u32>> = segments
        .chunks_exact(24)
        .map(|s| (0..24).step_by(4).map(|p| u32_at(s, p)).collect())
        .collect::<Result<_, _>>()?;
    for s in &segments {
        if s[0] > s[1] || !matches!(s[2], 1 | 2) || s[3] != 1 {
            return Err(err());
        }
    }
    for &i in options.no_init.iter().chain(&options.zero_fill) {
        if !sh.get(i).is_some_and(|s| s[1] == 8 && s[2] & 2 != 0) {
            return Err(err());
        }
        if options.no_init.contains(&i) && options.zero_fill.contains(&i) {
            return Err("conflicting NOBITS initialization declarations".into());
        }
    }
    // Symbol values and sizes in these linked images are word addresses/counts.
    // Use them as independent lower bounds, never to round a byte count heuristically.
    let mut extents = vec![0u32; sh.len()];
    for s in sh.iter().filter(|s| s[1] == 2) {
        if s[9] != 16 || s[5] % 16 != 0 {
            return Err(err());
        }
        for sym in range(b, s[4], s[5])?.chunks_exact(16) {
            let index = u16_at(sym, 14)? as usize;
            if index != 0 && index < sh.len() && sh[index][2] & 2 != 0 {
                let value = u32_at(sym, 4)?;
                if value < sh[index][3] {
                    return Err(err());
                }
                extents[index] =
                    extents[index].max(value.checked_add(u32_at(sym, 8)?).ok_or_else(err)?);
            }
        }
    }
    let mut strides = [0, 0];
    for pm in [false, true] {
        let sections: Vec<_> = sh
            .iter()
            .enumerate()
            .filter(|(i, s)| s[2] & 2 != 0 && section_attrs.get(i).is_some_and(|a| a.0 == pm))
            .collect();
        if sections.is_empty() {
            continue;
        }
        let valid: Vec<_> = [4u32, 5, 6]
            .into_iter()
            .filter(|&stride| {
                if !pm && stride == 6 {
                    return false;
                }
                sections.iter().all(|&(i, s)| {
                    let bits = u32::from(section_attrs[&i].1);
                    if stride * 8 < bits || s[5] % stride != 0 {
                        return false;
                    }
                    let Some(end) = s[3].checked_add(s[5] / stride) else {
                        return false;
                    };
                    if end <= s[3] || end < extents[i] {
                        return false;
                    }
                    let matches = segments
                        .iter()
                        .filter(|g| {
                            g[0] <= s[3]
                                && end - 1 <= g[1]
                                && g[2] == if pm { 1 } else { 2 }
                                && g[5] == bits
                        })
                        .count();
                    matches == 1
                        && sections
                            .iter()
                            .all(|&(j, t)| i == j || t[3] < s[3] || end <= t[3])
                })
            })
            .collect();
        if valid.len() != 1 {
            return Err(format!(
                "ambiguous DXE {} storage stride",
                if pm { "PM" } else { "DM" }
            ));
        }
        strides[usize::from(pm)] = valid[0];
    }
    let mut o = Object {
        kind: ObjKind::Executable,
        flags: chip.spec().elf_family,
        entry: options.entry.unwrap_or(u32_at(b, 24)?),
        ..Object::default()
    };
    for (i, s) in sh.iter().enumerate() {
        let mut sec = Section::new(string(names, s[0])?, Width::W8, SecFlags::default());
        sec.addr = s[3];
        if s[2] & 2 != 0 {
            if !matches!(s[1], 1 | 8) || s[2] & !7 != 0 || s[9] != 1 {
                return Err(err());
            }
            let &(pm, bits) = section_attrs.get(&i).ok_or_else(err)?;
            let stride = strides[usize::from(pm)];
            if s[5] % stride != 0 || (!pm && bits != 32) || (s[2] & 4 != 0 && (!pm || bits != 48)) {
                return Err(err());
            }
            let words = s[5] / stride;
            let end = s[3].checked_add(words).ok_or_else(err)?;
            let candidates: Vec<_> = segments
                .iter()
                .filter(|g| {
                    g[0] <= s[3]
                        && end.checked_sub(1).is_some_and(|last| last <= g[1])
                        && g[2] == if pm { 1 } else { 2 }
                        && g[5] == u32::from(bits)
                })
                .collect();
            if words == 0 || candidates.len() != 1 {
                return Err(err());
            }
            let loads: Vec<_> = ph
                .iter()
                .filter(|p| {
                    p[0] == 1
                        && p[1] == s[4]
                        && p[2] == s[3]
                        && p[3] == s[3]
                        && p[5] == s[5]
                        && p[4] == if s[1] == 8 { 0 } else { s[5] }
                        && p[6] == 4 | ((s[2] & 1) << 1) | ((s[2] & 4) >> 2)
                        && p[7] == s[8]
                })
                .collect();
            if loads.len() != 1 {
                return Err(err());
            }
            if s[1] == 8 && !options.no_init.contains(&i) && !options.zero_fill.contains(&i) {
                return Err(format!("DXE NOBITS section {i}: zero-fill versus NO_INIT is ambiguous; declare a known reservation explicitly"));
            }
            sec.width = if bits == 48 { Width::W48 } else { Width::W32 };
            sec.size = words;
            sec.flags = SecFlags {
                alloc: !options.no_init.contains(&i),
                pm,
                exec: s[2] & 4 != 0,
                write: s[2] & 1 != 0,
                nobits: s[1] == 8,
            };
            if s[1] == 1 {
                sec.data = range(b, s[4], s[5])?
                    .chunks_exact(stride as usize)
                    .map(|word| {
                        let value = word.iter().fold(0u64, |v, &x| (v << 8) | u64::from(x));
                        value >> (stride * 8 - u32::from(bits))
                    })
                    .collect();
            }
        }
        o.sections.push(sec);
    }
    for s in &sh {
        if s[1] != 2 {
            continue;
        }
        if s[9] != 16 || s[5] % 16 != 0 {
            return Err(err());
        }
        let strings = sh
            .get(s[6] as usize)
            .filter(|s| s[1] == 3)
            .ok_or_else(err)?;
        let strings = range(b, strings[4], strings[5])?;
        for sym in range(b, s[4], s[5])?.chunks_exact(16) {
            let index = u16_at(sym, 14)?;
            let section = match index {
                0 => SymSection::Undef,
                0xfff1 => SymSection::Abs,
                n if (n as usize) < sh.len() => SymSection::Sec(n as usize),
                _ => return Err(err()),
            };
            let kind = match sym[12] & 15 {
                0 => SymKind::NoType,
                1 => SymKind::Object,
                2 => SymKind::Func,
                3 => SymKind::Section,
                4 => SymKind::File,
                _ => return Err(err()),
            };
            let bind = match sym[12] >> 4 {
                0 => Bind::Local,
                1 => Bind::Global,
                2 => Bind::Weak,
                _ => return Err(err()),
            };
            o.symbols.push(Symbol {
                name: string(strings, u32_at(sym, 0)?)?.into(),
                value: u32_at(sym, 4)?,
                size: u32_at(sym, 8)?,
                section,
                bind,
                kind,
            });
        }
    }
    if o.entry != 0
        && !o.sections.iter().any(|s| {
            s.flags.alloc && s.flags.exec && s.addr <= o.entry && o.entry < s.addr + s.size
        })
    {
        return Err("DXE entry is not in executable memory".into());
    }
    Ok(o)
}
