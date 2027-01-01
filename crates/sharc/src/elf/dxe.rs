// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Read-only importer for the CCES ELF32 SHARC linked-image (`.dxe`) container.
//!
//! Public container references: System V gABI ch. 4-5 (ELF32 headers, section/program
//! tables, symbol tables), ADI EE-110 ("ELF Object File Format") and CCES Linker and
//! Utilities Manual rev 2.3 ch. 8 ("Linker Output Files").
//!
//! Observed behaviour (NOT in a public manual, NOT confirmed on hardware):
//! The processor-specific section types `0x70000002` (`AnonADI` file/section attributes)
//! and `0x70000003` (`segmentInfo` 24-byte memory-segment rows), together with big-endian
//! payload word packing (4/5/6-byte PM strides, 4/5-byte DM strides), were observed from
//! executables produced by Analog Devices CCES 2.12.1. See `docs/open-questions.md` `#dxe`.
//!
//! No chip is hardcoded here: target processor identity and internal SRAM bounds come from
//! `sharc-chip`. Unknown tags, widths, strides, or ambiguous NOBITS sections fail closed
//! with a clear message before the simulator is modified. CCES DWARF is deliberately not
//! passed to the open toolchain's DWARF reader.

use sharc_chip::Chip;
use sharc_obj::{Bind, ObjKind, Object, SecFlags, Section, SymKind, SymSection, Symbol, Width};
use std::collections::{BTreeMap, BTreeSet};

/// Explicit caller choices for a DXE import.
#[derive(Default, Debug)]
pub struct Options {
    /// Explicit chip selection when file attributes are absent. Conflicts are errors.
    pub chip: Option<Chip>,
    /// ELF section indices explicitly known by the caller to be NO_INIT reservations.
    /// These must be NOBITS. Other NOBITS are rejected because the observed metadata does
    /// not distinguish zero-fill from NO_INIT.
    pub no_init: Vec<usize>,
    /// NOBITS indices explicitly confirmed to require zero initialization.
    pub zero_fill: Vec<usize>,
    /// Explicit instruction start address. Default-link CCES files can have `e_entry = 0`;
    /// parsing preserves that value, while loading requires an explicit executable start
    /// (for example `chip.spec().mem.ivt_ram_pm + 4` for the RAM reset vector).
    pub entry: Option<u32>,
}

/// Byte span inside an ELF image.
#[derive(Clone, Copy)]
struct Span {
    off: u32,
    len: u32,
}

/// Parsed raw ELF32 tables and processor-specific metadata slices.
struct RawElf<'a> {
    bytes: &'a [u8],
    entry: u32,
    sh: Vec<[u32; 10]>,
    ph: Vec<[u32; 8]>,
    names: &'a [u8],
    attrs: Option<&'a [u8]>,
    segments: &'a [u8],
}

/// Parsed `AnonADI` file/section attributes (observed in CCES 2.12.1).
struct DxeAttrs {
    device: Option<Chip>,
    /// Section index -> `(is_pm, logical_bits)`.
    sections: BTreeMap<usize, (bool, u8)>,
}

/// One validated `segmentInfo` row (`0x70000003`, observed in CCES 2.12.1).
#[derive(Clone, Copy)]
struct SegmentRow {
    start: u32,
    end: u32,
    bus: u32,
    bits: u32,
}

/// Validated metadata needed to infer strides and emit sections.
struct StrideCtx<'a> {
    sh: &'a [[u32; 10]],
    attrs: &'a BTreeMap<usize, (bool, u8)>,
    segments: &'a [SegmentRow],
    extents: &'a [u32],
}

/// Validated metadata needed to emit sections and symbols.
struct Plan<'a> {
    raw: &'a RawElf<'a>,
    attrs: &'a BTreeMap<usize, (bool, u8)>,
    segments: &'a [SegmentRow],
    strides: [u32; 2],
    options: &'a Options,
}

/// Allocated section geometry checked against `segmentInfo` and `PT_LOAD`.
#[derive(Clone, Copy)]
struct SecGeom {
    pm: bool,
    bits: u8,
    words: u32,
}

// TRLC-LINKS: REQ-SIM-002
fn range<'a>(b: &'a [u8], span: Span, what: &str) -> Result<&'a [u8], String> {
    let end = span
        .off
        .checked_add(span.len)
        .ok_or_else(|| format!("DXE {what} range overflows u32"))?;
    b.get(span.off as usize..end as usize)
        .ok_or_else(|| format!("DXE {what} extends past end of file"))
}

// TRLC-LINKS: REQ-SIM-002
fn u32_at(b: &[u8], p: usize, what: &str) -> Result<u32, String> {
    let slice = b
        .get(p..p + 4)
        .ok_or_else(|| format!("DXE truncated while reading {what}"))?;
    Ok(u32::from_le_bytes(slice.try_into().unwrap()))
}

// TRLC-LINKS: REQ-SIM-002
fn u16_at(b: &[u8], p: usize, what: &str) -> Result<u16, String> {
    let slice = b
        .get(p..p + 2)
        .ok_or_else(|| format!("DXE truncated while reading {what}"))?;
    Ok(u16::from_le_bytes(slice.try_into().unwrap()))
}

// TRLC-LINKS: REQ-SIM-002
fn cstr<'a>(b: &'a [u8], off: u32, what: &str) -> Result<&'a str, String> {
    let tail = b
        .get(off as usize..)
        .ok_or_else(|| format!("DXE {what} string offset out of bounds"))?;
    let end = tail
        .iter()
        .position(|&v| v == 0)
        .ok_or_else(|| format!("DXE unterminated {what} string"))?;
    std::str::from_utf8(&tail[..end]).map_err(|_| format!("DXE non-UTF-8 {what} string"))
}

// TRLC-LINKS: REQ-SIM-002
fn read_words<const N: usize>(
    b: &[u8],
    (off, count): (u32, u16),
    what: &str,
) -> Result<Vec<[u32; N]>, String> {
    let stride = u32::try_from(N * 4).map_err(|_| format!("DXE {what} stride overflow"))?;
    let len = u32::from(count)
        .checked_mul(stride)
        .ok_or_else(|| format!("DXE {what} size overflow"))?;
    let bytes = range(b, Span { off, len }, what)?;
    let mut rows = Vec::with_capacity(usize::from(count));
    for chunk in bytes.chunks_exact(N * 4) {
        let mut row = [0u32; N];
        for (k, slot) in row.iter_mut().enumerate() {
            *slot = u32::from_le_bytes(chunk[k * 4..k * 4 + 4].try_into().unwrap());
        }
        rows.push(row);
    }
    Ok(rows)
}

// TRLC-LINKS: REQ-SIM-002
/// Import a DXE onto an already selected core, validating every destination before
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

// TRLC-LINKS: REQ-SIM-002
pub(crate) fn validate_load(sim: &crate::Sharc, o: &Object) -> Result<(), String> {
    let spec = sim.chip().spec();
    if o.entry == 0 {
        let reset = spec.mem.ivt_ram_pm + 4;
        return Err(format!(
            "DXE has no entry point (e_entry=0); select an explicit entry, e.g. Options.entry=Some({reset:#x}) for {} RAM reset",
            spec.part_name
        ));
    }
    if let Some(target) = super::chip_of(o) {
        if sim.chip() != target {
            return Err(format!(
                "DXE targets {}, cannot load on {}",
                target.spec().part_name,
                spec.part_name
            ));
        }
    }
    validate_sections_in_ram(sim, &o.sections)
}

// TRLC-LINKS: REQ-SIM-002
fn validate_sections_in_ram(sim: &crate::Sharc, sections: &[Section]) -> Result<(), String> {
    let mut occupied = BTreeSet::new();
    for sec in sections.iter().filter(|s| s.flags.alloc) {
        let w = super::section_width(sec.width)
            .ok_or_else(|| format!("DXE section {} has unsupported width", sec.name))?;
        reserve_section(sim, (sec, w), &mut occupied)?;
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-002
fn reserve_section(
    sim: &crate::Sharc,
    (sec, w): (&Section, crate::mem::Width),
    occupied: &mut BTreeSet<(usize, usize)>,
) -> Result<(), String> {
    for k in 0..sec.size {
        let addr = sec
            .addr
            .checked_add(k)
            .ok_or_else(|| format!("DXE section {} address overflow", sec.name))?;
        let loc = sim.side.mem.locate_ram(addr, w).ok_or_else(|| {
            format!(
                "DXE section {}: destination {addr:#x} is not internal SRAM",
                sec.name
            )
        })?;
        mark_shorts(loc, occupied)?;
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-002
fn mark_shorts(
    (bank, short, count): (usize, usize, usize),
    occupied: &mut BTreeSet<(usize, usize)>,
) -> Result<(), String> {
    for n in short..short + count {
        if !occupied.insert((bank, n)) {
            return Err("DXE sections overlap through physical memory aliases".into());
        }
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-002
/// Parse and validate the entire DXE image before the simulator is touched.
pub fn parse(b: &[u8], options: &Options) -> Result<Object, String> {
    let raw = parse_raw_elf(b)?;
    let attrs = parse_attrs(raw.attrs, raw.sh.len())?;
    let chip = resolve_chip(attrs.device, options.chip)?;
    let segments = parse_segments(raw.segments)?;
    validate_nobits_policy(&raw.sh, options)?;
    let extents = symbol_extents(&raw)?;
    let sctx = StrideCtx {
        sh: &raw.sh,
        attrs: &attrs.sections,
        segments: &segments,
        extents: &extents,
    };
    let strides = [infer_stride(&sctx, false)?, infer_stride(&sctx, true)?];
    let plan = Plan {
        raw: &raw,
        attrs: &attrs.sections,
        segments: &segments,
        strides,
        options,
    };
    let mut obj = Object {
        kind: ObjKind::Executable,
        flags: chip.spec().elf_family,
        entry: options.entry.unwrap_or(raw.entry),
        ..Object::default()
    };
    build_sections(&plan, &mut obj.sections)?;
    build_symbols(&raw, &mut obj.symbols)?;
    check_entry_executable(&obj)?;
    Ok(obj)
}

// TRLC-LINKS: REQ-SIM-002
fn parse_raw_elf(b: &[u8]) -> Result<RawElf<'_>, String> {
    check_elf_header(b)?;
    let entry = u32_at(b, 24, "e_entry")?;
    let sh = read_words::<10>(
        b,
        (u32_at(b, 32, "e_shoff")?, u16_at(b, 48, "e_shnum")?),
        "section header table",
    )?;
    let ph = read_words::<8>(
        b,
        (u32_at(b, 28, "e_phoff")?, u16_at(b, 44, "e_phnum")?),
        "program header table",
    )?;
    check_linked_layout(&sh, &ph)?;
    let shstr = sh
        .get(usize::from(u16_at(b, 50, "e_shstrndx")?))
        .filter(|s| s[1] == 3)
        .ok_or_else(|| "DXE missing valid section-name string table".to_string())?;
    let names = range(
        b,
        Span {
            off: shstr[4],
            len: shstr[5],
        },
        "section-name string table",
    )?;
    let (attrs, segments) = scan_sections(b, &sh, names)?;
    Ok(RawElf {
        bytes: b,
        entry,
        sh,
        ph,
        names,
        attrs,
        segments,
    })
}

// TRLC-LINKS: REQ-SIM-002
fn check_elf_header(b: &[u8]) -> Result<(), String> {
    if b.get(..7) != Some(b"\x7fELF\x01\x01\x01") {
        return Err("DXE ELF32 little-endian identification mismatch".into());
    }
    let header_u16 = [
        u16_at(b, 16, "e_type")?,
        u16_at(b, 18, "e_machine")?,
        u16_at(b, 40, "e_ehsize")?,
        u16_at(b, 42, "e_phentsize")?,
        u16_at(b, 46, "e_shentsize")?,
    ];
    let header_u32 = [u32_at(b, 20, "e_version")?, u32_at(b, 36, "e_flags")?];
    if header_u16 != [2, 0x85, 52, 32, 40] || header_u32 != [1, 0] {
        return Err("unsupported ELF32 header fields for CCES SHARC DXE".into());
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-002
fn check_linked_layout(sh: &[[u32; 10]], ph: &[[u32; 8]]) -> Result<(), String> {
    let alloc_count = sh.iter().filter(|s| s[2] & 2 != 0).count();
    let non_load = ph.iter().any(|p| p[0] != 1);
    let has_reloc = sh.iter().any(|s| matches!(s[1], 4 | 9));
    if ph.len() != alloc_count || non_load || has_reloc {
        return Err("DXE must be fully linked with one LOAD per allocated section".into());
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-002
fn scan_sections<'a>(
    b: &'a [u8],
    sh: &[[u32; 10]],
    names: &'a [u8],
) -> Result<(Option<&'a [u8]>, &'a [u8]), String> {
    let mut attrs = None;
    let mut segments = None;
    for s in sh {
        cstr(names, s[0], "section name")?;
        let span = Span {
            off: s[4],
            len: s[5],
        };
        if s[1] != 8 {
            range(b, span, "section payload")?;
        }
        // SHT_LOPROC..SHT_HIPROC (gABI ch. 4); observed in CCES 2.12.1 builds only (#dxe).
        let slot = match s[1] {
            0x7000_0002 => &mut attrs,
            0x7000_0003 => &mut segments,
            _ => continue,
        };
        if slot.replace(range(b, span, "processor section")?).is_some() {
            return Err(format!("duplicate DXE processor section {:#x}", s[1]));
        }
    }
    let segments =
        segments.ok_or_else(|| "DXE missing segmentInfo section (0x70000003)".to_string())?;
    Ok((attrs, segments))
}

// TRLC-LINKS: REQ-SIM-002
fn parse_attrs(raw: Option<&[u8]>, sh_len: usize) -> Result<DxeAttrs, String> {
    let mut out = DxeAttrs {
        device: None,
        sections: BTreeMap::new(),
    };
    let Some(a) = raw else {
        return Ok(out);
    };
    if a.first() != Some(&b'A')
        || u32_at(a, 1, "attribute length")? as usize != a.len() - 1
        || a.get(5..13) != Some(b"AnonADI\0")
    {
        return Err("unsupported DXE build-attribute vendor header".into());
    }
    let mut p = 13;
    while p < a.len() {
        let len = u32_at(a, p + 1, "attribute record length")? as usize;
        let end = p
            .checked_add(len)
            .filter(|_| len >= 5)
            .ok_or_else(|| "malformed DXE attribute record length".to_string())?;
        let body = a
            .get(p + 5..end)
            .ok_or_else(|| "DXE attribute record extends past section".to_string())?;
        parse_attr_record((a[p], body), sh_len, &mut out)?;
        p = end;
    }
    Ok(out)
}

// TRLC-LINKS: REQ-SIM-002
fn parse_attr_record(
    (tag, body): (u8, &[u8]),
    sh_len: usize,
    out: &mut DxeAttrs,
) -> Result<(), String> {
    match tag {
        1 => parse_file_attr(body, &mut out.device),
        2 => parse_section_attr(body, sh_len, &mut out.sections),
        _ => Err(format!("unsupported DXE attribute record tag {tag}")),
    }
}

// TRLC-LINKS: REQ-SIM-002
fn parse_file_attr(body: &[u8], device: &mut Option<Chip>) -> Result<(), String> {
    // Observed file attributes (CCES 2.12.1): tag 0x04 NUL-terminated part name, followed by ABI bytes.
    let rest = body
        .strip_prefix(&[0x04])
        .ok_or_else(|| "unsupported DXE file-attribute layout".to_string())?;
    let nul = rest
        .iter()
        .position(|&x| x == 0)
        .ok_or_else(|| "unterminated DXE target processor name".to_string())?;
    let name = std::str::from_utf8(&rest[..nul])
        .map_err(|_| "non-UTF-8 DXE target processor name".to_string())?;
    let chip = Chip::from_dxe_name(name)
        .ok_or_else(|| format!("unsupported DXE target processor `{name}`"))?;
    if device.replace(chip).is_some() {
        return Err("duplicate DXE file attribute record".into());
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-002
fn section_attr_valid(body: &[u8]) -> bool {
    if !matches!(body.len(), 8 | 10) {
        return false;
    }
    let header_ok = [body[1], body[2], body[4]] == [0, 0x12, 0x13];
    let values_ok = matches!(body[3], 1 | 2) && matches!(body[5], 32 | 48);
    let tail_ok = body[6..] == [0x19, 2] || body[6..] == [0x15, 1, 0x19, 2];
    header_ok && values_ok && tail_ok
}

// TRLC-LINKS: REQ-SIM-002
fn parse_section_attr(
    body: &[u8],
    sh_len: usize,
    sections: &mut BTreeMap<usize, (bool, u8)>,
) -> Result<(), String> {
    if !section_attr_valid(body) {
        return Err("unsupported DXE section-attribute record".into());
    }
    let idx = usize::from(body[0]);
    if idx >= sh_len {
        return Err(format!(
            "DXE section attribute references out-of-range section {idx}"
        ));
    }
    if sections.insert(idx, (body[3] == 2, body[5])).is_some() {
        return Err(format!("duplicate DXE attribute for section {idx}"));
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-002
fn resolve_chip(device: Option<Chip>, explicit: Option<Chip>) -> Result<Chip, String> {
    if device.zip(explicit).is_some_and(|(a, b)| a != b) {
        return Err("conflicting DXE device selections".into());
    }
    device
        .or(explicit)
        .ok_or_else(|| "DXE requires unambiguous target chip selection".to_string())
}

// TRLC-LINKS: REQ-SIM-002
fn parse_segments(bytes: &[u8]) -> Result<Vec<SegmentRow>, String> {
    if !bytes.len().is_multiple_of(24) {
        return Err("DXE segmentInfo section size is not a multiple of 24 bytes".into());
    }
    let mut rows = Vec::with_capacity(bytes.len() / 24);
    for c in bytes.chunks_exact(24) {
        let w = |k: usize| u32::from_le_bytes(c[k * 4..k * 4 + 4].try_into().unwrap());
        let (start, end, bus, count, bits) = (w(0), w(1), w(2), w(3), w(5));
        if start > end || !matches!(bus, 1 | 2) || count != 1 {
            return Err("unsupported DXE segmentInfo row".into());
        }
        rows.push(SegmentRow {
            start,
            end,
            bus,
            bits,
        });
    }
    Ok(rows)
}

// TRLC-LINKS: REQ-SIM-002
fn validate_nobits_policy(sh: &[[u32; 10]], options: &Options) -> Result<(), String> {
    for &i in options.no_init.iter().chain(&options.zero_fill) {
        if !sh.get(i).is_some_and(|s| s[1] == 8 && s[2] & 2 != 0) {
            return Err(format!(
                "DXE NOBITS declaration targets non-NOBITS section {i}"
            ));
        }
        if options.no_init.contains(&i) && options.zero_fill.contains(&i) {
            return Err("conflicting NOBITS initialization declarations".into());
        }
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-002
/// Symbol values and sizes in observed DXE files are word addresses/counts; use them as
/// independent lower bounds when inferring storage stride.
fn symbol_extents(raw: &RawElf<'_>) -> Result<Vec<u32>, String> {
    let mut extents = vec![0u32; raw.sh.len()];
    for s in raw.sh.iter().filter(|s| s[1] == 2) {
        if s[9] != 16 || s[5] % 16 != 0 {
            return Err("malformed DXE symbol table entry size".into());
        }
        let span = Span {
            off: s[4],
            len: s[5],
        };
        for sym in range(raw.bytes, span, "symbol table")?.chunks_exact(16) {
            update_extent(sym, &raw.sh, &mut extents)?;
        }
    }
    Ok(extents)
}

// TRLC-LINKS: REQ-SIM-002
fn update_extent(sym: &[u8], sh: &[[u32; 10]], extents: &mut [u32]) -> Result<(), String> {
    let idx = usize::from(u16::from_le_bytes(sym[14..16].try_into().unwrap()));
    if idx == 0 || idx >= sh.len() || sh[idx][2] & 2 == 0 {
        return Ok(());
    }
    let value = u32::from_le_bytes(sym[4..8].try_into().unwrap());
    let size = u32::from_le_bytes(sym[8..12].try_into().unwrap());
    if value < sh[idx][3] {
        return Err(format!(
            "DXE symbol value {value:#x} precedes section {idx}"
        ));
    }
    let end = value
        .checked_add(size)
        .ok_or_else(|| "DXE symbol extent overflows u32".to_string())?;
    extents[idx] = extents[idx].max(end);
    Ok(())
}

// TRLC-LINKS: REQ-SIM-002
fn infer_stride(ctx: &StrideCtx<'_>, pm: bool) -> Result<u32, String> {
    let secs: Vec<(usize, &[u32; 10])> = ctx
        .sh
        .iter()
        .enumerate()
        .filter(|(i, s)| s[2] & 2 != 0 && ctx.attrs.get(i).is_some_and(|a| a.0 == pm))
        .collect();
    if secs.is_empty() {
        return Ok(0);
    }
    let candidates: &[u32] = if pm { &[4, 5, 6] } else { &[4, 5] };
    let valid: Vec<u32> = candidates
        .iter()
        .copied()
        .filter(|&stride| stride_fits_all(ctx, &secs, (pm, stride)))
        .collect();
    if valid.len() != 1 {
        return Err(format!(
            "ambiguous DXE {} storage stride",
            if pm { "PM" } else { "DM" }
        ));
    }
    Ok(valid[0])
}

// TRLC-LINKS: REQ-SIM-002
fn stride_fits_all(
    ctx: &StrideCtx<'_>,
    secs: &[(usize, &[u32; 10])],
    (pm, stride): (bool, u32),
) -> bool {
    let bus = if pm { 1 } else { 2 };
    secs.iter().all(|&(i, s)| {
        let bits = u32::from(ctx.attrs[&i].1);
        let Some(end) = section_end(s, (bits, stride), ctx.extents[i]) else {
            return false;
        };
        let seg_ok = count_matching_segments(ctx.segments, (s[3], end), (bus, bits)) == 1;
        seg_ok && sections_disjoint(secs, i, (s[3], end))
    })
}

// TRLC-LINKS: REQ-SIM-002
fn count_matching_segments(
    segments: &[SegmentRow],
    (start, end): (u32, u32),
    (bus, bits): (u32, u32),
) -> usize {
    let Some(last) = end.checked_sub(1) else {
        return 0;
    };
    segments
        .iter()
        .filter(|g| g.bus == bus && g.bits == bits)
        .filter(|g| g.start <= start && last <= g.end)
        .count()
}

// TRLC-LINKS: REQ-SIM-002
fn sections_disjoint(secs: &[(usize, &[u32; 10])], idx: usize, (start, end): (u32, u32)) -> bool {
    secs.iter()
        .filter(|&&(j, _)| j != idx)
        .all(|&(_, t)| t[3] < start || end <= t[3])
}

// TRLC-LINKS: REQ-SIM-002
fn section_end(s: &[u32; 10], (bits, stride): (u32, u32), extent: u32) -> Option<u32> {
    if stride * 8 < bits || !s[5].is_multiple_of(stride) {
        return None;
    }
    let end = s[3].checked_add(s[5] / stride)?;
    (end > s[3] && end >= extent).then_some(end)
}

// TRLC-LINKS: REQ-SIM-002
fn build_sections(plan: &Plan<'_>, out: &mut Vec<Section>) -> Result<(), String> {
    for (i, s) in plan.raw.sh.iter().enumerate() {
        let name = cstr(plan.raw.names, s[0], "section name")?;
        let mut sec = Section::new(name, Width::W8, SecFlags::default());
        sec.addr = s[3];
        if s[2] & 2 != 0 {
            populate_alloc_section(plan, (i, s), &mut sec)?;
        }
        out.push(sec);
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-002
fn alloc_bus_width_ok(s: &[u32; 10], (pm, bits, stride): (bool, u8, u32)) -> bool {
    let stride_ok = stride != 0 && s[5].is_multiple_of(stride);
    let dm_ok = pm || bits == 32;
    let exec_ok = s[2] & 4 == 0 || (pm && bits == 48);
    stride_ok && dm_ok && exec_ok
}

// TRLC-LINKS: REQ-SIM-002
fn resolve_alloc_geom(
    plan: &Plan<'_>,
    idx: usize,
    s: &[u32; 10],
) -> Result<(SecGeom, u32), String> {
    if !matches!(s[1], 1 | 8) || s[2] & !7 != 0 || s[9] != 1 {
        return Err(format!("unsupported allocated DXE section {idx} header"));
    }
    let &(pm, bits) = plan
        .attrs
        .get(&idx)
        .ok_or_else(|| format!("DXE allocated section {idx} lacks build attributes"))?;
    let stride = plan.strides[usize::from(pm)];
    if !alloc_bus_width_ok(s, (pm, bits, stride)) {
        return Err(format!(
            "unsupported bus/width combination in DXE section {idx}"
        ));
    }
    let geom = SecGeom {
        pm,
        bits,
        words: s[5] / stride,
    };
    Ok((geom, stride))
}

// TRLC-LINKS: REQ-SIM-002
fn populate_alloc_section(
    plan: &Plan<'_>,
    (idx, s): (usize, &[u32; 10]),
    sec: &mut Section,
) -> Result<(), String> {
    let (geom, stride) = resolve_alloc_geom(plan, idx, s)?;
    check_section_placement(plan, s, geom)?;
    let no_init = plan.options.no_init.contains(&idx);
    if s[1] == 8 && !no_init && !plan.options.zero_fill.contains(&idx) {
        return Err(format!(
            "DXE NOBITS section {idx}: zero-fill versus NO_INIT is ambiguous; declare a known reservation explicitly"
        ));
    }
    sec.width = if geom.bits == 48 {
        Width::W48
    } else {
        Width::W32
    };
    sec.size = geom.words;
    sec.flags = SecFlags {
        alloc: !no_init,
        pm: geom.pm,
        exec: s[2] & 4 != 0,
        write: s[2] & 1 != 0,
        nobits: s[1] == 8,
    };
    if s[1] == 1 {
        let span = Span {
            off: s[4],
            len: s[5],
        };
        let payload = range(plan.raw.bytes, span, "section payload")?;
        sec.data = unpack_be_words(payload, stride, geom.bits);
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-002
fn check_section_placement(plan: &Plan<'_>, s: &[u32; 10], geom: SecGeom) -> Result<(), String> {
    let end = s[3]
        .checked_add(geom.words)
        .ok_or_else(|| "DXE section end address overflow".to_string())?;
    let bus = if geom.pm { 1 } else { 2 };
    let segs = count_matching_segments(plan.segments, (s[3], end), (bus, u32::from(geom.bits)));
    if geom.words == 0 || segs != 1 {
        return Err("DXE section does not match a unique segmentInfo entry".into());
    }
    if count_matching_loads(&plan.raw.ph, s) != 1 {
        return Err("DXE allocated section lacks a matching PT_LOAD header".into());
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-002
fn count_matching_loads(ph: &[[u32; 8]], s: &[u32; 10]) -> usize {
    let filesz = if s[1] == 8 { 0 } else { s[5] };
    let pflags = 4 | ((s[2] & 1) << 1) | ((s[2] & 4) >> 2);
    let want = [1, s[4], s[3], s[3], filesz, s[5], pflags, s[8]];
    ph.iter().filter(|&&p| p == want).count()
}

// TRLC-LINKS: REQ-SIM-002
fn unpack_be_words(bytes: &[u8], stride: u32, bits: u8) -> Vec<u64> {
    let shift = stride * 8 - u32::from(bits);
    bytes
        .chunks_exact(stride as usize)
        .map(|word| {
            let value = word.iter().fold(0u64, |v, &x| (v << 8) | u64::from(x));
            value >> shift
        })
        .collect()
}

// TRLC-LINKS: REQ-SIM-002
fn build_symbols(raw: &RawElf<'_>, out: &mut Vec<Symbol>) -> Result<(), String> {
    for s in raw.sh.iter().filter(|s| s[1] == 2) {
        if s[9] != 16 || s[5] % 16 != 0 {
            return Err("malformed DXE symbol table".into());
        }
        let str_sh = raw
            .sh
            .get(s[6] as usize)
            .filter(|t| t[1] == 3)
            .ok_or_else(|| "DXE symbol table lacks a valid string table".to_string())?;
        let str_span = Span {
            off: str_sh[4],
            len: str_sh[5],
        };
        let strings = range(raw.bytes, str_span, "symbol string table")?;
        let sym_span = Span {
            off: s[4],
            len: s[5],
        };
        for sym in range(raw.bytes, sym_span, "symbol table")?.chunks_exact(16) {
            out.push(decode_symbol(sym, strings, raw.sh.len())?);
        }
    }
    Ok(())
}

// TRLC-LINKS: REQ-SIM-002
fn sym_section(index: u16, sh_len: usize) -> Result<SymSection, String> {
    match index {
        0 => Ok(SymSection::Undef),
        0xfff1 => Ok(SymSection::Abs),
        n if usize::from(n) < sh_len => Ok(SymSection::Sec(usize::from(n))),
        _ => Err(format!("DXE symbol references unknown section {index}")),
    }
}

// TRLC-LINKS: REQ-SIM-002
fn sym_kind(low: u8) -> Result<SymKind, String> {
    match low {
        0 => Ok(SymKind::NoType),
        1 => Ok(SymKind::Object),
        2 => Ok(SymKind::Func),
        3 => Ok(SymKind::Section),
        4 => Ok(SymKind::File),
        t => Err(format!("unsupported DXE symbol type {t}")),
    }
}

// TRLC-LINKS: REQ-SIM-002
fn sym_bind(high: u8) -> Result<Bind, String> {
    match high {
        0 => Ok(Bind::Local),
        1 => Ok(Bind::Global),
        2 => Ok(Bind::Weak),
        b => Err(format!("unsupported DXE symbol binding {b}")),
    }
}

// TRLC-LINKS: REQ-SIM-002
fn decode_symbol(sym: &[u8], strings: &[u8], sh_len: usize) -> Result<Symbol, String> {
    let index = u16::from_le_bytes(sym[14..16].try_into().unwrap());
    let section = sym_section(index, sh_len)?;
    let kind = sym_kind(sym[12] & 15)?;
    let bind = sym_bind(sym[12] >> 4)?;
    let w = |p: usize| u32::from_le_bytes(sym[p..p + 4].try_into().unwrap());
    Ok(Symbol {
        name: cstr(strings, w(0), "symbol name")?.into(),
        value: w(4),
        size: w(8),
        section,
        bind,
        kind,
    })
}

// TRLC-LINKS: REQ-SIM-002
fn section_contains_entry(s: &Section, entry: u32) -> bool {
    if !(s.flags.alloc && s.flags.exec) {
        return false;
    }
    let Some(end) = s.addr.checked_add(s.size) else {
        return false;
    };
    s.addr <= entry && entry < end
}

// TRLC-LINKS: REQ-SIM-002
fn check_entry_executable(o: &Object) -> Result<(), String> {
    if o.entry == 0 {
        return Ok(());
    }
    if !o
        .sections
        .iter()
        .any(|s| section_contains_entry(s, o.entry))
    {
        return Err("DXE entry is not in executable memory".into());
    }
    Ok(())
}
