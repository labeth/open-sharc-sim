// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Memory as a debugger user sees it, on both processors: which unit an address names, how far
//! apart consecutive units are, and the readings of a value.
//!
//! What an address names follows the processor of the core (`Sharc::cpu`):
//! - both: long, normal and short words of the internal memory (`mem::space`), and the core
//!   registers of IOP space;
//! - ADSP-2156x: byte addresses of L1, L2 and DMC0 (`plus::bytes`; a word every four
//!   addresses), the L2 and L3 instruction views (`plus::sysmem`), and the SEC0 and DMC0
//!   registers, read without side effects;
//! - native 40-bit data (`__dm40`, `__pm40` of the toolchain): a normal-word address in a
//!   40-bit section of the program, or in a block whose IMDW bit is set in SYSCTL, names the
//!   48-bit location the core's data registers access there, the value in bits 47-8 (PGR 7-20,
//!   PRM 7-3).

use crate::debug::Debugger;
use crate::float;
use crate::mem::{self, Space, Width};
use crate::plus::bytes::{self, Lane, Size};
use crate::plus::{dmc, ext, sec, sysmem};
use crate::regs::sysctl;

/// A unit of memory shown to a user.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum View {
    /// A byte (byte addresses of the ADSP-2156x only).
    Byte,
    Short,
    Word,
    /// Native 40-bit data: bits 47-8 of a 48-bit location.
    Ext40,
    /// A 48-bit location (an instruction).
    Word48,
    Long,
    /// A 40-bit `double` in two normal words, as compiled code keeps it in ordinary memory: bits
    /// 7-0 in the top byte of the first word, bits 39-8 in the second.
    Double40,
}

impl View {
    // TRLC-LINKS: REQ-SIM-043
    /// The view a command names (`w8` .. `w64`, `f40`).
    pub fn parse(s: &str) -> Option<View> {
        let named = [
            ("w8", View::Byte),
            ("w16", View::Short),
            ("w32", View::Word),
            ("w40", View::Ext40),
            ("w48", View::Word48),
            ("w64", View::Long),
            ("f40", View::Double40),
        ];
        named.into_iter().find(|n| n.0 == s).map(|n| n.1)
    }

    // TRLC-LINKS: REQ-SIM-043
    /// The view of an access width.
    fn of(w: Width) -> View {
        match w {
            Width::W16 => View::Short,
            Width::W32 => View::Word,
            Width::W48 => View::Word48,
            Width::W64 => View::Long,
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// The access that reaches the unit outside byte space, and the place of its low bit there;
    /// `None` for those no single access reaches.
    fn access(self) -> Option<(Width, u32)> {
        Some(match self {
            View::Byte | View::Double40 => return None,
            View::Short => (Width::W16, 0),
            View::Word => (Width::W32, 0),
            View::Ext40 => (Width::W48, 8),
            View::Word48 => (Width::W48, 0),
            View::Long => (Width::W64, 0),
        })
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Bytes of memory a unit takes.
    pub fn bytes(self) -> u32 {
        match self {
            View::Byte => 1,
            View::Short => 2,
            View::Word => 4,
            View::Ext40 | View::Word48 => 6,
            View::Long | View::Double40 => 8,
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// `v` as text: hexadecimal, and the fixed- and floating-point readings of a data value.
    pub fn show(self, v: u64) -> String {
        match self {
            View::Word => readings(v, v << 8),
            View::Ext40 | View::Double40 => readings(v, v),
            _ => format!("{v:#x}"),
        }
    }
}

// TRLC-LINKS: REQ-SIM-043
/// Bits 31-0.
// the mask leaves 32 bits: nothing is lost
#[allow(clippy::cast_possible_truncation)]
fn low32(v: u64) -> u32 {
    (v & 0xFFFF_FFFF) as u32
}

// TRLC-LINKS: REQ-SIM-043
/// `v` with the readings of the data register contents `reg`.
fn readings(v: u64, reg: u64) -> String {
    let fix = low32(reg >> 8).cast_signed();
    format!("{v:#x} (fix {fix}, flt {})", float_text(reg))
}

// TRLC-LINKS: REQ-SIM-043
/// The value of a 40-bit float (sign, 8-bit exponent, 31-bit fraction, PGR 3-37), exactly.
pub fn f64_of_40(v: u64) -> f64 {
    let (neg, e, frac) = (v >> 39 & 1 != 0, (v >> 31 & 0xFF) as i32, v & 0x7FFF_FFFF);
    let mag = match (e, frac) {
        (0, _) => 0.0,
        (255, 0) => f64::INFINITY,
        (255, _) => f64::NAN,
        _ => (1.0 + frac as f64 / 2f64.powi(31)) * 2f64.powi(e - 127),
    };
    if neg {
        -mag
    } else {
        mag
    }
}

// TRLC-LINKS: REQ-SIM-043
/// A data register's float reading: as a 32-bit float when the low 8 bits are clear, else with
/// the fewest digits that name the 40-bit value; very small and large ones with an exponent.
pub fn float_text(v: u64) -> String {
    // whether a value reads well without an exponent
    let plain = |x: f64| x == 0.0 || !x.is_finite() || (1e-4..1e16).contains(&x.abs());
    let x = f64_of_40(v);
    if v & 0xFF == 0 || x == 0.0 || !x.is_finite() {
        let f = float::to_f32(v);
        return if plain(f.into()) {
            f.to_string()
        } else {
            format!("{f:e}")
        };
    }
    // half the distance to the next 40-bit value
    let half = 2f64.powi((v >> 31 & 0xFF) as i32 - 127 - 32);
    let y = (0..12)
        .filter_map(|digits| format!("{x:.digits$e}").parse::<f64>().ok())
        .find(|y| (y - x).abs() < half)
        .unwrap_or(x);
    if plain(y) {
        y.to_string()
    } else {
        format!("{y:e}")
    }
}

// TRLC-LINKS: REQ-SIM-043
/// The 40-bit value of a `double` in two normal words (`first` at the lower address).
fn double40(first: u64, second: u64) -> u64 {
    second << 8 | first >> 24
}

/// Consecutive bytes of memory: from address `addr`, the bytes before the first unreadable
/// one, and how many of those asked for are missing.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Bytes {
    pub addr: u32,
    pub data: Vec<u8>,
    pub missing: usize,
}

impl Debugger {
    // TRLC-LINKS: REQ-SIM-043
    /// Whether `addr` is a byte address of the core (ADSP-2156x).
    fn is_byte(&self, addr: u32) -> bool {
        self.sim.plus_state().is_some() && bytes::is_byte(addr)
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Whether normal-word address `addr` names native 40-bit data: a 40-bit section of the
    /// program (before the start-up code has set IMDW), or a block with IMDW.
    fn is_native40(&self, addr: u32) -> bool {
        if mem::space(addr) != Space::Nw {
            return false;
        }
        let block = (addr - 0x8_0000) >> 17;
        let secs = self.info.as_ref().map_or(&[][..], |i| i.sections());
        self.sim.core.sysctl & (sysctl::IMDW0 << block) != 0
            || secs.iter().any(|s| {
                s.width == sharc_obj::Width::W40 && (s.addr..s.addr + s.size).contains(&addr)
            })
    }

    // TRLC-LINKS: REQ-SIM-043
    /// The unit an address names on this core.
    pub fn natural_view(&self, addr: u32) -> View {
        if self.is_native40(addr) {
            return View::Ext40;
        }
        if self.sim.plus_state().is_some() && mem::space(addr) == Space::Ext {
            return match sysmem::fetch_place(addr) {
                Some((true, _)) => View::Short,
                Some((false, _)) => View::Word48,
                None => View::Word,
            };
        }
        View::of(Debugger::natural_width(addr))
    }

    // TRLC-LINKS: REQ-SIM-043
    /// The distance in addresses between consecutive `v` units at `addr`: byte addresses count
    /// bytes (a 40-bit location has the address of its normal word there, PRM table 6-3); two
    /// normal words make a long word or a two-word 40-bit value.
    pub fn stride(&self, addr: u32, v: View) -> u32 {
        if self.is_byte(addr) {
            return match v {
                View::Ext40 | View::Word48 => 4,
                _ => v.bytes(),
            };
        }
        let word = matches!(mem::space(addr), Space::Nw | Space::Ext);
        match v {
            View::Double40 => 2,
            View::Long if word => 2,
            _ => 1,
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// The unit `v` at `addr`, without side effects; `None` where the core has no such memory.
    pub fn peek(&mut self, addr: u32, v: View) -> Option<u64> {
        if v == View::Double40 {
            let (first, second) = self.peek_words(addr, self.stride(addr, v) / 2)?;
            return Some(double40(first, second));
        }
        if self.is_byte(addr) {
            return self.peek_byte_space(addr, v);
        }
        if v == View::Long && self.stride(addr, v) == 2 {
            // (the core would ignore an odd address's low bit, PGR 6-8; a user means the pair)
            let (first, second) = self.peek_words(addr, 1)?;
            return Some(second << 32 | first);
        }
        let (w, sh) = v.access()?;
        if let Some(x) = self.peek_core_register(addr) {
            return Some(x.into());
        }
        self.read_mem(addr, w, 1)[0].map(|x| x >> sh)
    }

    // TRLC-LINKS: REQ-SIM-043
    /// The normal words at `addr` and `step` addresses on.
    fn peek_words(&mut self, addr: u32, step: u32) -> Option<(u64, u64)> {
        let next = addr.checked_add(step)?;
        Some((self.peek(addr, View::Word)?, self.peek(next, View::Word)?))
    }

    // TRLC-LINKS: REQ-SIM-043
    /// The register of the SHARC+ core at `addr` of IOP space, if it is one of those kept
    /// outside the memory.
    fn peek_core_register(&self, addr: u32) -> Option<u32> {
        let p = self.sim.plus_state()?;
        match addr {
            ext::SHL1C_CFG => Some(p.shl1c_cfg),
            ext::SHBTB_CFG => Some(p.shbtb_cfg),
            ext::SHDBG_SECI_ID => Some(p.sec.csid()),
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// [`Self::peek`] at a byte address: a system register, a 48-bit location, or the bytes.
    fn peek_byte_space(&mut self, addr: u32, v: View) -> Option<u64> {
        if bytes::is_smmr(addr) {
            let p = self.sim.plus_state()?;
            let offs = (
                addr.wrapping_sub(sec::SEC0_REGS),
                addr.wrapping_sub(dmc::DMC0_REGS),
            );
            return match (v, offs) {
                (View::Word, (o, _)) if o < 0x1000 => p.sec.read(o).map(u64::from),
                (View::Word, (_, o)) if o < 0x1000 => p.dmc.read(o).map(u64::from),
                _ => None,
            };
        }
        let Some(lane) = lane(addr, v) else {
            let (w, at) = bytes::word_of(addr)?;
            let sh = if v == View::Ext40 { 8 } else { 0 };
            let x = self.sim.side.dma_read(w, Width::W48).filter(|_| at == 0);
            return x.map(|x| x >> sh);
        };
        let words = self.lane_words(lane)?;
        Some(lane.extract(&words, false))
    }

    // TRLC-LINKS: REQ-SIM-043
    /// The normal words `lane` spans.
    fn lane_words(&mut self, lane: Lane) -> Option<Vec<u32>> {
        lane.words()
            .map(|k| {
                let (w, _) = bytes::word_of(k << 2)?;
                self.sim.side.dma_read(w, Width::W32).map(low32)
            })
            .collect()
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Write `x` to the unit `v` at `addr` (memory only); whether there is such memory. A
    /// 40-bit location keeps its low byte.
    pub fn poke(&mut self, addr: u32, v: View, x: u64) -> bool {
        if self.is_byte(addr) {
            return self.poke_byte_space(addr, v, x);
        }
        if v == View::Long && self.stride(addr, v) == 2 {
            return self.poke(addr, View::Word, x & 0xFFFF_FFFF)
                && self.poke(addr + 1, View::Word, x >> 32);
        }
        let Some((w, sh)) = v.access() else {
            return false;
        };
        if sh == 0 {
            return self.sim.side.dma_write(addr, w, x);
        }
        let old = self.peek(addr, View::Word48);
        old.is_some_and(|old| self.sim.side.dma_write(addr, w, x << sh | old & 0xFF))
    }

    // TRLC-LINKS: REQ-SIM-043
    /// [`Self::poke`] at a byte address.
    fn poke_byte_space(&mut self, addr: u32, v: View, x: u64) -> bool {
        let Some(lane) = lane(addr, v) else {
            return bytes::word_of(addr).is_some_and(|(w, at)| at == 0 && self.poke(w, v, x));
        };
        let Some(mut words) = self.lane_words(lane) else {
            return false;
        };
        lane.insert(&mut words, x);
        lane.words().zip(words).all(|(k, x)| {
            bytes::word_of(k << 2)
                .is_some_and(|(w, _)| self.sim.side.dma_write(w, Width::W32, x.into()))
        })
    }

    // TRLC-LINKS: REQ-SIM-043
    /// How memory at `base` is split into bytes: the unit (little endian; a 40-bit location as
    /// its six bytes), and its distance in addresses.
    fn byte_unit(&self, base: u32) -> (View, u32) {
        let v = match self.natural_view(base) {
            View::Ext40 => View::Word48,
            _ if self.is_byte(base) && !bytes::is_smmr(base) => View::Byte,
            v => v,
        };
        (v, self.stride(base, v))
    }

    // TRLC-LINKS: REQ-SIM-043
    /// `count` bytes from byte `off` of the memory at `base`, whose natural unit they are
    /// counted in.
    pub fn read_bytes(&mut self, base: u32, off: i64, count: usize) -> Bytes {
        let unit = self.byte_unit(base);
        let addr = byte_at(base, unit, off).map_or(base, |b| b.0);
        let mut data = Vec::new();
        let mut pos = off;
        while data.len() < count {
            let Some((at, from)) = byte_at(base, unit, pos) else {
                break;
            };
            let Some(x) = self.peek(at, unit.0) else {
                break;
            };
            let part = &x.to_le_bytes()[from..unit.0.bytes() as usize];
            data.extend_from_slice(part);
            pos += part.len() as i64;
        }
        data.truncate(count);
        Bytes {
            addr,
            missing: count - data.len(),
            data,
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Write `data` from byte `off` of the memory at `base` (as [`Self::read_bytes`]); the
    /// other bytes of the units it touches keep their values. Whether all of it was written.
    pub fn write_bytes(&mut self, base: u32, off: i64, data: &[u8]) -> bool {
        let unit = self.byte_unit(base);
        let mut pos = off;
        let mut rest = data;
        while !rest.is_empty() {
            let Some((at, from)) = byte_at(base, unit, pos) else {
                return false;
            };
            let n = rest.len().min(unit.0.bytes() as usize - from);
            let Some(old) = self.peek(at, unit.0) else {
                return false;
            };
            let mut b = old.to_le_bytes();
            b[from..from + n].copy_from_slice(&rest[..n]);
            if !self.poke(at, unit.0, u64::from_le_bytes(b)) {
                return false;
            }
            rest = &rest[n..];
            pos += n as i64;
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-043
    /// A data symbol's value: `name @ address = value` with the readings of its natural unit.
    /// The executable has no types, so an object of 2n words is also read as a
    /// `double` when the program was built with a two-word one (`-fdouble=40`, `-fdouble=64`)
    /// and the first words are such a value.
    pub fn print_symbol(&mut self, name: &str) -> Option<String> {
        let a = self.lookup(name)?;
        let v = self.natural_view(a);
        let value = self.peek(a, v);
        let mut text = value.map_or("no memory".into(), |x| v.show(x));
        let words = self.size_at(a);
        if words > 1 {
            text += &format!(", first of {words} words");
        }
        if v == View::Word && words.is_multiple_of(2) {
            if let Some(d) = self.double_reading(a).filter(|_| words > 1) {
                text += &format!(", as double {d}");
            }
        }
        Some(format!("{name} @ {a:#x} = {text}"))
    }

    // TRLC-LINKS: REQ-SIM-043
    /// The size in words of the object at `a` (0: no sized symbol there).
    fn size_at(&self, a: u32) -> u32 {
        let info = self.info.iter();
        let sizes = info.flat_map(|i| i.symbols()).filter(|s| s.1 == a);
        sizes.map(|s| s.2).max().unwrap_or(0)
    }

    // TRLC-LINKS: REQ-SIM-043
    /// The two-word `double` at `a`, when the program has such and the words can be one.
    fn double_reading(&mut self, a: u32) -> Option<String> {
        let bits = self.double_bits.filter(|&b| b > 32)?;
        let first = self.peek(a, View::Word)?;
        let second = self.peek(a + 1, View::Word)?;
        if bits == 64 {
            return Some(f64::from_bits(second << 32 | first).to_string());
        }
        // the 24 low bits of the first word are written as zero (abi.md of the toolchain)
        (first & 0xFF_FFFF == 0).then(|| float_text(double40(first, second)))
    }
}

// TRLC-LINKS: REQ-SIM-043
/// Where byte `pos` of the memory at `base` is, split into units of a view and stride: the
/// address of its unit and its place there; `None` outside the address space.
fn byte_at(base: u32, (v, stride): (View, u32), pos: i64) -> Option<(u32, usize)> {
    let size = i64::from(v.bytes());
    let step = pos.div_euclid(size).checked_mul(i64::from(stride))?;
    let addr = i64::from(base).checked_add(step)?;
    let from = pos.rem_euclid(size);
    Some((u32::try_from(addr).ok()?, usize::try_from(from).ok()?))
}

// TRLC-LINKS: REQ-SIM-043
/// The byte-space access of a unit; `None` for the 48-bit ones.
fn lane(addr: u32, v: View) -> Option<Lane> {
    let size = match v {
        View::Byte => Size::Byte,
        View::Short => Size::Short,
        View::Word => Size::Word,
        View::Long => Size::Long,
        View::Ext40 | View::Word48 | View::Double40 => return None,
    };
    Some(Lane { addr, size })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::exec::Sharc;
    use sharc_isa::target::Cpu;

    fn debugger(cpu: Cpu) -> Debugger {
        let mut s = Sharc::new(450_000_000);
        s.set_cpu(cpu);
        Debugger::new(s)
    }

    // TRLC-LINKS: REQ-SIM-043
    #[test]
    fn float_readings() {
        // 1.0; 0.1 rounded to 40 bits (0x3DCCCCCC_CD); -2; zero; infinity
        for (v, want) in [
            (0x3F_8000_0000, "1"),
            (0x3D_CCCC_CCCD, "0.1"),
            (0xC0_0000_0000, "-2"),
            (0, "0"),
            (0x7F_8000_0000, "inf"),
            (0x3F_8000_0001, "1.0000000005"),
            // 2^-40, a small fixed-point value, and 1e-7 rounded to 40 bits
            (0x2B_8000_0000, "9.094947e-13"),
            (0x00_0000_1A00, "3.6e-44"),
            (0x33_D6BF_94D6, "1e-7"),
        ] {
            assert_eq!(float_text(v), want, "{v:#x}");
        }
        assert_eq!(
            View::Word.show(0x4190_0000),
            "0x41900000 (fix 1099956224, flt 18)"
        );
    }

    // TRLC-LINKS: REQ-SIM-043
    /// A block with IMDW shows 40-bit values at 48-bit locations; the bytes are the location's.
    #[test]
    fn native40_blocks() {
        for cpu in [Cpu::Adsp2146x, Cpu::Adsp2156x] {
            let mut d = debugger(cpu);
            assert_eq!(d.natural_view(0xE_0001), View::Word);
            d.sim.core.sysctl |= sysctl::IMDW0 << 3;
            assert_eq!(d.natural_view(0xE_0001), View::Ext40);
            assert!(d.poke(0xE_0001, View::Ext40, 0x3D_CCCC_CCCD));
            assert_eq!(d.peek(0xE_0001, View::Word48), Some(0x3DCC_CCCC_CD00));
            assert_eq!(d.peek(0xE_0001, View::Ext40), Some(0x3D_CCCC_CCCD));
            let b = d.read_bytes(0xE_0000, 6, 6);
            assert_eq!((b.addr, b.missing), (0xE_0001, 0));
            assert_eq!(b.data, [0, 0xCD, 0xCC, 0xCC, 0xCC, 0x3D]);
        }
    }

    /// An ADSP-2156x with two words written, the first at its normal-word address and the
    /// second at its byte address.
    fn two_words() -> Debugger {
        let mut d = debugger(Cpu::Adsp2156x);
        assert!(d.poke(0xB_0000, View::Word, 0x8877_6655));
        assert!(d.poke(0x2C_0004, View::Word, 0x1234_5678));
        d
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Byte addresses (ADSP-2156x): words four apart, and single bytes.
    #[test]
    fn byte_space() {
        let mut d = two_words();
        assert_eq!(d.stride(0x2C_0000, View::Word), 4);
        assert_eq!(d.peek(0xB_0001, View::Word), Some(0x1234_5678));
        assert_eq!(d.peek(0x2C_0001, View::Byte), Some(0x66));
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Bytes across two words of byte space: read, and written with their neighbours kept.
    #[test]
    fn bytes_across_words() {
        let mut d = two_words();
        assert_eq!(d.read_bytes(0x2C_0000, 3, 3).data, [0x88, 0x78, 0x56]);
        assert!(d.write_bytes(0x2C_0000, 3, &[1, 2]));
        assert_eq!(d.peek(0xB_0000, View::Long), Some(0x1234_5602_0177_6655));
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Two words as one value: a long word at an odd address, and a two-word 40-bit value in
    /// external and in L2 memory.
    #[test]
    fn byte_space_pairs() {
        let mut d = debugger(Cpu::Adsp2156x);
        assert!(d.poke(0xB_0001, View::Long, 0xA_0000_000B));
        let pair = [0xB_0001, 0xB_0002].map(|a| d.peek(a, View::Word));
        assert_eq!(pair, [Some(0xB), Some(0xA)]);
        assert!(d.poke(0x800_0000, View::Word, 0xCD00_0000));
        assert!(d.poke(0x2000_0004, View::Word, 0x3DCC_CCCC));
        for a in [0x800_0000, 0x2000_0000] {
            assert_eq!(d.peek(a, View::Double40), Some(0x3D_CCCC_CCCD), "{a:#x}");
        }
    }

    // TRLC-LINKS: REQ-SIM-043
    /// A hole of the map, and no byte space on the ADSP-2146x.
    #[test]
    fn no_memory_there() {
        let mut d = debugger(Cpu::Adsp2156x);
        assert_eq!(d.peek(0x27_0000, View::Word), None);
        assert_eq!(debugger(Cpu::Adsp2146x).peek(0x2C_0000, View::Word), None);
    }

    // TRLC-LINKS: REQ-SIM-043
    /// Byte offsets inside a word: reads start there, writes keep the word's other bytes, and
    /// memory that ends early is counted as missing.
    #[test]
    fn unaligned_bytes() {
        let mut d = debugger(Cpu::Adsp2146x);
        assert!(d.poke(0xC_7FFE, View::Word, 0x4433_2211));
        assert!(d.poke(0xC_7FFF, View::Word, 0x8877_6655));
        assert!(d.write_bytes(0xC_7FFF, -2, &[0xAA]));
        let b = d.read_bytes(0xC_7FFE, 1, 12);
        assert_eq!(b.data, [0x22, 0xAA, 0x44, 0x55, 0x66, 0x77, 0x88]);
        assert_eq!((b.addr, b.missing), (0xC_7FFE, 5));
    }
}
