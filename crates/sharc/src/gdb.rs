// ENGMODEL-OWNER-UNIT: FU-SHARC
//! GDB remote serial protocol (RSP) stub for the SHARC core.
//!
//! Standard RSP packet framing (`$data#cs`, `+` acknowledgements) over any byte stream, so any
//! RSP client can drive it. Stock GDB has no SHARC architecture; the stub publishes a target
//! description (`qXfer:features:read:target.xml`, architecture "sharc") for clients that do.
//!
//! Register numbering (also in the target description):
//! - 0-15  R0-R15, 64 bits each, value = the 40-bit register (bits 39-0)
//! - 16-31 S0-S15 (PEy), same format
//! - 32    PC (32 bits; address of the next instruction)
//! - 33-48 I0-I15, 49-64 M0-M15, 65-80 L0-L15, 81-96 B0-B15 (32 bits)
//! - 97..  the system registers listed in [`SREGS`] (32 bits), then PX (64 bits)
//!
//! Memory addresses: the SHARC address space with the natural width of its region
//! (normal-word 4 bytes, short-word 2, long-word 8, IOP 4, little-endian). Setting bit 31 of the
//! address reads/writes 48-bit instruction words (6 bytes each) at the normal-word address.
//!
//! Supported packets: `?`, `g`, `G`, `p`, `P`, `m`, `M`, `c`, `s`, `Z0`/`z0` (and `Z1`/`z1`),
//! `qSupported`, `qXfer:features:read`, `qAttached`, `qC`, `k`, `D`. Others answer empty.

use crate::core::{RegW, Uv};
use crate::exec::{Sharc, Stop};
use crate::mem::{self, SharcBus, Space, Width};
use sharc_isa::Ureg;
use std::io::{self, Read, Write};

/// System registers after the DAG registers, in register-number order.
pub const SREGS: [Ureg; 24] = [
    Ureg::MODE1,
    Ureg::MODE2,
    Ureg::MMASK,
    Ureg::ASTATX,
    Ureg::ASTATY,
    Ureg::STKYX,
    Ureg::STKYY,
    Ureg::IRPTL,
    Ureg::IMASK,
    Ureg::IMASKP,
    Ureg::LIRPTL,
    Ureg::USTAT1,
    Ureg::USTAT2,
    Ureg::USTAT3,
    Ureg::USTAT4,
    Ureg::FLAGS,
    Ureg::PCSTK,
    Ureg::PCSTKP,
    Ureg::LADDR,
    Ureg::CURLCNTR,
    Ureg::LCNTR,
    Ureg::TPERIOD,
    Ureg::TCOUNT,
    Ureg::EMUCLK,
];
const PX_REG: usize = 97 + SREGS.len();
pub const NREGS: usize = PX_REG + 1;

// TRLC-LINKS: REQ-SIM-043
fn reg_bytes(n: usize) -> usize {
    if n < 32 || n == PX_REG {
        8
    } else {
        4
    }
}

// TRLC-LINKS: REQ-SIM-043
/// The target description XML.
pub fn target_xml() -> String {
    let mut x = String::from(
        "<?xml version=\"1.0\"?>\n<!DOCTYPE target SYSTEM \"gdb-target.dtd\">\n<target version=\"1.0\">\n<architecture>sharc</architecture>\n<feature name=\"org.open-sharc.sharc.core\">\n",
    );
    let mut add = |name: String, bits: usize, n: usize| {
        x.push_str(&format!(
            "<reg name=\"{name}\" bitsize=\"{bits}\" regnum=\"{n}\"/>\n"
        ));
    };
    for k in 0..16 {
        add(format!("r{k}"), 64, k);
    }
    for k in 0..16 {
        add(format!("s{k}"), 64, 16 + k);
    }
    add("pc".into(), 32, 32);
    for (g, p) in ["i", "m", "l", "b"].iter().enumerate() {
        for k in 0..16 {
            add(format!("{p}{k}"), 32, 33 + 16 * g + k);
        }
    }
    for (k, r) in SREGS.iter().enumerate() {
        add(r.to_string().to_lowercase(), 32, 97 + k);
    }
    add("px".into(), 64, PX_REG);
    x.push_str("</feature>\n</target>\n");
    x
}

// TRLC-LINKS: REQ-SIM-043
fn hex_le(v: u64, bytes: usize) -> String {
    (0..bytes)
        .map(|i| format!("{:02x}", (v >> (8 * i)) as u8))
        .collect()
}
// TRLC-LINKS: REQ-SIM-043
fn parse_le(h: &str) -> Option<u64> {
    let b = h.as_bytes();
    let mut v = 0u64;
    for i in (0..b.len() / 2).rev() {
        v = v << 8
            | u8::from_str_radix(std::str::from_utf8(&b[2 * i..2 * i + 2]).ok()?, 16).ok()? as u64;
    }
    Some(v)
}

// TRLC-LINKS: REQ-SIM-043
/// Bytes of a hex string; None when malformed (odd length, a non-hex digit, or a character
/// that is not ASCII, as in packet bytes that were not UTF-8).
fn unhex(s: &str) -> Option<Vec<u8>> {
    if !s.len().is_multiple_of(2) || !s.bytes().all(|b| b.is_ascii_hexdigit()) {
        return None;
    }
    (0..s.len() / 2)
        .map(|i| u8::from_str_radix(s.get(2 * i..2 * i + 2)?, 16).ok())
        .collect()
}

// TRLC-LINKS: REQ-SIM-043
fn read_reg(s: &Sharc, n: usize) -> u64 {
    match n {
        0..=15 => s.core.pe[0].r[n],
        16..=31 => s.core.pe[1].r[n - 16],
        32 => s.core.pc as u64,
        33..=96 => {
            let k = n - 33;
            let d = &s.core.dag;
            [d.i, d.m, d.l, d.b][k / 16][k % 16] as u64
        }
        n if n == PX_REG => s.core.px,
        n if n < PX_REG => s.reg(SREGS[n - 97]) as u64,
        _ => 0,
    }
}

// TRLC-LINKS: REQ-SIM-043
fn write_reg(s: &mut Sharc, n: usize, v: u64) {
    match n {
        0..=15 => s.core.pe[0].r[n] = v & crate::float::MASK40,
        16..=31 => s.core.pe[1].r[n - 16] = v & crate::float::MASK40,
        32 => s.core.pc = v as u32,
        33..=96 => {
            let k = n - 33;
            let d = &mut s.core.dag;
            [&mut d.i, &mut d.m, &mut d.l, &mut d.b][k / 16][k % 16] = v as u32;
        }
        n if n == PX_REG => s.core.px = v,
        n if n < PX_REG => {
            let mut bus = mem::NullBus;
            s.core.ureg_write(
                RegW {
                    reg: SREGS[n - 97],
                    val: Uv::W32(v as u32),
                },
                &mut s.side,
                &mut bus,
            );
        }
        _ => {}
    }
}

// TRLC-LINKS: REQ-SIM-043
/// Width and byte size of one location at `addr` (bit 31: 48-bit instruction view).
fn unit(addr: u32) -> (u32, Width, usize) {
    let a = addr & 0x7FFF_FFFF;
    if addr & 0x8000_0000 != 0 {
        return (a, Width::W48, 6);
    }
    match mem::space(a) {
        Space::Lw => (a, Width::W64, 8),
        Space::Sw => (a, Width::W16, 2),
        _ => (a, Width::W32, 4),
    }
}

// TRLC-LINKS: REQ-SIM-043
/// Debugger memory read: internal and external memory only (no IOP side effects).
fn mem_read(s: &mut Sharc, addr: u32, len: usize) -> Option<Vec<u8>> {
    let (mut a, w, sz) = unit(addr);
    let mut out = Vec::with_capacity(len);
    while out.len() < len {
        let v = match mem::space(a) {
            Space::Iop if a >= 0x3_0000 => s.core.core_iop_read(a) as u64,
            Space::Iop => return None,
            _ => s.side.dma_read(a, w)?,
        };
        for i in 0..sz {
            out.push((v >> (8 * i)) as u8);
        }
        a += 1;
    }
    out.truncate(len);
    Some(out)
}

// TRLC-LINKS: REQ-SIM-043
fn mem_write(s: &mut Sharc, addr: u32, data: &[u8]) -> bool {
    let (mut a, w, sz) = unit(addr);
    for chunk in data.chunks(sz) {
        let v = chunk
            .iter()
            .enumerate()
            .fold(0u64, |v, (i, &b)| v | (b as u64) << (8 * i));
        if !s.side.dma_write(a, w, v) {
            return false;
        }
        a += 1;
    }
    true
}

/// An RSP session on one stream.
// TRLC-LINKS: REQ-SIM-040
// ENGMODEL-LINKS: FU-GDB, IF-GDB-RSP
#[derive(Debug)]
pub struct GdbStub<S: Read + Write> {
    io: S,
    /// Cycle budget per `c` slice (the stub checks for a break byte between slices only when the
    /// stream supports it; with blocking streams `c` runs until a stop).
    pub slice: u64,
}

impl<S: Read + Write> GdbStub<S> {
    // TRLC-LINKS: REQ-SIM-043
    pub fn new(io: S) -> Self {
        GdbStub {
            io,
            slice: 1_000_000,
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    fn read_packet(&mut self) -> io::Result<Option<String>> {
        if let Some(r) = self.packet_start()? {
            return Ok(r);
        }
        let Some(data) = self.packet_body()? else {
            return Ok(None);
        };
        let mut cs = [0u8; 2];
        self.io.read_exact(&mut cs)?;
        let want = u8::from_str_radix(std::str::from_utf8(&cs).unwrap_or("00"), 16).unwrap_or(0);
        let got = data.iter().fold(0u8, |a, &x| a.wrapping_add(x));
        if want != got {
            self.io.write_all(b"-")?;
            return Ok(Some(String::new()));
        }
        self.io.write_all(b"+")?;
        Ok(Some(String::from_utf8_lossy(&data).into_owned()))
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Skip to the `$` of a packet: None when found, else the result (the end of the stream,
    /// or a break byte).
    fn packet_start(&mut self) -> io::Result<Option<Option<String>>> {
        let mut b = [0u8; 1];
        loop {
            if self.io.read(&mut b)? == 0 {
                return Ok(Some(None));
            }
            match b[0] {
                b'$' => return Ok(None),
                0x03 => return Ok(Some(Some("\x03".into()))),
                _ => {}
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// The packet data up to `#` (None at the end of the stream).
    fn packet_body(&mut self) -> io::Result<Option<Vec<u8>>> {
        let mut b = [0u8; 1];
        let mut data = Vec::new();
        loop {
            if self.io.read(&mut b)? == 0 {
                return Ok(None);
            }
            if b[0] == b'#' {
                return Ok(Some(data));
            }
            data.push(b[0]);
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    fn send(&mut self, data: &str) -> io::Result<()> {
        let cs = data.bytes().fold(0u8, |a, x| a.wrapping_add(x));
        write!(self.io, "${data}#{cs:02x}")?;
        self.io.flush()
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Serve until the client kills or detaches, or the stream closes.
    pub fn serve(&mut self, sim: &mut Sharc, bus: &mut dyn SharcBus) -> io::Result<()> {
        while let Some(p) = self.read_packet()? {
            if p.is_empty() {
                continue;
            }
            let reply = match self.handle(&p, sim, bus) {
                Some(r) => r,
                None => return Ok(()),
            };
            self.send(&reply)?;
        }
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Handle one packet; `None` ends the session.
    pub fn handle(&mut self, p: &str, sim: &mut Sharc, bus: &mut dyn SharcBus) -> Option<String> {
        sim.software_breakpoints = true;
        match p.as_bytes().first().copied().unwrap_or(0) {
            b'k' => None,
            b'D' => {
                let _ = self.send("OK");
                None
            }
            b'c' => Some(self.cont(p, sim, bus)),
            b's' => Some(match sim.step(bus) {
                Ok(_) | Err(Stop::Idle) | Err(Stop::Budget) => "S05".into(),
                Err(r) => stop_reply(&r),
            }),
            _ => Some(state_packet(p, sim)),
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// `c [addr]`: run (from `addr`) in slices until a stop.
    fn cont(&mut self, p: &str, sim: &mut Sharc, bus: &mut dyn SharcBus) -> String {
        if let Some(a) = p.get(1..).and_then(|a| u32::from_str_radix(a, 16).ok()) {
            sim.core.pc = a;
        }
        loop {
            let x = sim.run(bus, self.slice, None);
            if x.reason != Stop::Budget {
                return stop_reply(&x.reason);
            }
        }
    }
}

// TRLC-LINKS: REQ-SIM-043
/// The reply to a stop: SIGTRAP, or the halt message as console output.
fn stop_reply(r: &Stop) -> String {
    match r {
        Stop::Halt(m) => format!(
            "O{}",
            m.bytes().map(|b| format!("{b:02x}")).collect::<String>()
        ),
        _ => "S05".to_string(),
    }
}

// TRLC-LINKS: REQ-SIM-043
/// The packets that read or change state without running: status, registers, memory,
/// breakpoints and queries.
fn state_packet(p: &str, sim: &mut Sharc) -> String {
    match p.as_bytes().first().copied().unwrap_or(0) {
        b'?' | 0x03 => "S05".into(),
        b'g' | b'G' | b'p' | b'P' => reg_packet(p, sim),
        b'm' | b'M' => mem_packet(p, sim),
        b'Z' | b'z' => break_packet(p, sim),
        b'q' => query_packet(p),
        _ => String::new(),
    }
}

// TRLC-LINKS: REQ-SIM-043
/// `g`, `G`, `p n`, `P n=v`: all registers, or one.
fn reg_packet(p: &str, sim: &mut Sharc) -> String {
    match p.as_bytes()[0] {
        b'g' => (0..NREGS)
            .map(|n| hex_le(read_reg(sim, n), reg_bytes(n)))
            .collect(),
        b'G' => {
            write_regs(p, sim);
            "OK".into()
        }
        b'p' => {
            let n = usize::from_str_radix(&p[1..], 16).unwrap_or(usize::MAX);
            if n < NREGS {
                hex_le(read_reg(sim, n), reg_bytes(n))
            } else {
                "E01".into()
            }
        }
        _ => write_one_reg(p, sim),
    }
}

// TRLC-LINKS: REQ-SIM-043
/// `G`: every register whose field parses.
fn write_regs(p: &str, sim: &mut Sharc) {
    let mut off = 1;
    for n in 0..NREGS {
        let w = 2 * reg_bytes(n);
        if let Some(v) = p.get(off..off + w).and_then(parse_le) {
            write_reg(sim, n, v);
        }
        off += w;
    }
}

// TRLC-LINKS: REQ-SIM-043
/// `P n=v`.
fn write_one_reg(p: &str, sim: &mut Sharc) -> String {
    let (n, v) = p[1..].split_once('=').unwrap_or(("", ""));
    match (usize::from_str_radix(n, 16), parse_le(v)) {
        (Ok(n), Some(v)) if n < NREGS => {
            write_reg(sim, n, v);
            "OK".into()
        }
        _ => "E01".into(),
    }
}

// TRLC-LINKS: REQ-SIM-043
/// Parse `M addr,len:data` and write it; None when malformed.
fn write_mem_parsed(p: &str, sim: &mut Sharc) -> Option<bool> {
    let (hdr, data) = p.get(1..)?.split_once(':')?;
    let a = u32::from_str_radix(hdr.split(',').next()?, 16).ok()?;
    let bytes = unhex(data)?;
    Some(mem_write(sim, a, &bytes))
}

// TRLC-LINKS: REQ-SIM-043
/// `m addr,len` and `M addr,len:data`.
fn mem_packet(p: &str, sim: &mut Sharc) -> String {
    if let Some(rest) = p.strip_prefix('m') {
        let (a, l) = rest.split_once(',').unwrap_or(("0", "0"));
        let a = u32::from_str_radix(a, 16).unwrap_or(0);
        let l = usize::from_str_radix(l, 16).unwrap_or(0).min(0x4000);
        return match mem_read(sim, a, l) {
            Some(b) => b.iter().map(|x| format!("{x:02x}")).collect(),
            None => "E01".into(),
        };
    }
    if write_mem_parsed(p, sim) == Some(true) {
        "OK".into()
    } else {
        "E01".into()
    }
}

// TRLC-LINKS: REQ-SIM-043
/// `Z0`/`Z1` and `z0`/`z1`: set or clear a breakpoint.
fn break_packet(p: &str, sim: &mut Sharc) -> String {
    let Some(tail) = p
        .get(1..)
        .and_then(|r| r.strip_prefix("0,").or_else(|| r.strip_prefix("1,")))
    else {
        return String::new();
    };
    let a = tail
        .split(',')
        .next()
        .and_then(|a| u32::from_str_radix(a, 16).ok());
    let Some(a) = a else {
        return "E01".into();
    };
    if p.starts_with('Z') {
        sim.breakpoints.insert(a);
    } else {
        sim.breakpoints.remove(&a);
    }
    "OK".into()
}

// TRLC-LINKS: REQ-SIM-043
/// The queries: features, the target description, attached, current thread.
fn query_packet(p: &str) -> String {
    if p.starts_with("qSupported") {
        "PacketSize=4000;qXfer:features:read+".into()
    } else if let Some(rest) = p.strip_prefix("qXfer:features:read:target.xml:") {
        target_xml_part(rest)
    } else if p.starts_with("qAttached") {
        "1".into()
    } else if p == "qC" {
        "QC1".into()
    } else {
        String::new()
    }
}

// TRLC-LINKS: REQ-SIM-043
/// A part `offset,length` of the target description.
fn target_xml_part(rest: &str) -> String {
    let (o, l) = rest.split_once(',').unwrap_or(("0", "0"));
    let o = usize::from_str_radix(o, 16).unwrap_or(0);
    let l = usize::from_str_radix(l, 16).unwrap_or(0);
    let x = target_xml();
    if o >= x.len() {
        return "l".into();
    }
    let end = o.saturating_add(l).min(x.len());
    format!("{}{}", if end == x.len() { 'l' } else { 'm' }, &x[o..end])
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    struct Duplex {
        input: Cursor<Vec<u8>>,
        output: Vec<u8>,
    }
    impl Read for Duplex {
        fn read(&mut self, b: &mut [u8]) -> io::Result<usize> {
            self.input.read(b)
        }
    }
    impl Write for Duplex {
        fn write(&mut self, b: &[u8]) -> io::Result<usize> {
            self.output.extend_from_slice(b);
            Ok(b.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    fn pkt(s: &str) -> String {
        let cs = s.bytes().fold(0u8, |a, x| a.wrapping_add(x));
        format!("${s}#{cs:02x}")
    }

    fn raw_pkt(body: &[u8]) -> Vec<u8> {
        let cs = body.iter().fold(0u8, |a, &x| a.wrapping_add(x));
        let mut out = vec![b'$'];
        out.extend_from_slice(body);
        out.extend_from_slice(format!("#{cs:02x}").as_bytes());
        out
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Malformed packets (non-UTF-8 bytes in M/Z, signed hex, qXfer length overflow, empty
    /// packet) return protocol errors or empty replies without panicking or mutating state.
    #[test]
    fn malformed_packets_do_not_panic() {
        let mut sim = Sharc::new(400_000_000);
        sim.write_dm32(0x9_8010, &[0xDEAD_BEEF]).unwrap();
        let mut input = Vec::new();
        for body in [
            &b"M98010,2:\xff\xfe\x41\x42"[..],
            b"M98010,1:+1",
            b"Z\xff",
            b"Z0\xff",
            b"qXfer:features:read:target.xml:1,ffffffffffffffff",
            b"k",
        ] {
            input.extend_from_slice(&raw_pkt(body));
        }
        let mut d = Duplex {
            input: Cursor::new(input),
            output: vec![],
        };
        let mut bus = mem::NullBus;
        {
            let mut g = GdbStub::new(&mut d);
            assert_eq!(g.handle("", &mut sim, &mut bus), Some(String::new()));
            g.serve(&mut sim, &mut bus).unwrap();
        }
        let out = String::from_utf8(d.output).unwrap();
        let expected_prefix = format!("+{}+{}+{}+{}+", pkt("E01"), pkt("E01"), pkt(""), pkt(""));
        assert!(out.starts_with(&expected_prefix), "out: {out}");
        assert!(out.contains("+$l?xml"), "qXfer overflow reply: {out}");
        assert_eq!(sim.read_dm32(0x9_8010), Some(0xDEAD_BEEF));
        assert!(sim.breakpoints.is_empty());
    }

    // TRLC-LINKS: REQ-SIM-043
    #[test]
    fn session() {
        let mut sim = Sharc::new(400_000_000);
        sim.core.pc = 0x9_0000;
        // NOP; NOP; R0 = 0x1234 (type 17); NOP
        sim.load_pm48(0x9_0000, &[0, 0, 0x0F00_0000_1234, 0])
            .unwrap();
        sim.core.pe[0].r[3] = 0x12_3456_7890;
        let input = [
            pkt("qSupported:xmlRegisters=i386"),
            pkt("p3"),
            pkt("Z0,90002,4"),
            pkt("c"),
            pkt("s"),
            pkt("p0"),
            pkt("m90000,8"),
            pkt("M98010,4:78563412"),
            pkt("p20"),
            pkt("k"),
        ]
        .concat();
        let mut d = Duplex {
            input: Cursor::new(input.into_bytes()),
            output: vec![],
        };
        let mut bus = mem::NullBus;
        {
            let mut g = GdbStub::new(&mut d);
            g.serve(&mut sim, &mut bus).unwrap();
        }
        let out = String::from_utf8(d.output).unwrap();
        // R3, the stop, R0 = 0x1234 << 8, pc 0x90003
        for reply in ["9078563412000000", "S05", "0034120000000000", "03000900"] {
            assert!(out.contains(&pkt(reply)), "{reply} in {out}");
        }
        assert!(out.contains("qXfer:features:read+"));
        assert_eq!(sim.read_dm32(0x9_8010), Some(0x1234_5678));
        assert!(target_xml().contains("<reg name=\"astatx\""));
    }
}
