// ENGMODEL-OWNER-UNIT: FU-TOOLS
//! Command-line tools of the simulator. `sharc-dis` disassembles SHARC and SHARC+ code (ISA and
//! VISA) from raw images in the formats the ADI tools and boot streams use.

use sharc_chip::Chip;
use sharc_isa::target::Cpu;

pub mod board;

// TRLC-LINKS: REQ-SIM-090
/// The processor of a `-mcpu=NAME` option (the toolchain's names: the family or a part number of
/// it); `None` for another option, an error for an unknown processor.
pub fn mcpu(arg: &str) -> Option<Result<Cpu, String>> {
    let name = arg.strip_prefix("-mcpu=")?;
    Some(Cpu::parse(name).ok_or_else(|| {
        let known = Cpu::ALL.map(Cpu::name).join(", ");
        format!("unknown processor '{name}' (-mcpu= takes {known})")
    }))
}

// TRLC-LINKS: REQ-SIM-090
/// The simulated chip of a `-mcpu=NAME` option (any part or family in `sharc-chip`);
/// `None` for another option, an error for an unknown processor.
pub fn mchip(arg: &str) -> Option<Result<Chip, String>> {
    let name = arg.strip_prefix("-mcpu=")?;
    Some(Chip::parse(name).ok_or_else(|| {
        let known = Chip::ALL.map(|c| c.spec().mcpu_name).join(", ");
        format!("unknown processor '{name}' (-mcpu= takes {known})")
    }))
}

// TRLC-LINKS: REQ-SIM-090
/// Map a simulated [`Chip`] to the closest [`sharc_isa::target::Cpu`] known to `sharc-isa`.
pub fn isa_cpu(chip: Chip) -> Cpu {
    Cpu::parse(chip.spec().mcpu_name).unwrap_or(if chip.is_plus() {
        Cpu::Adsp2156x
    } else {
        Cpu::Adsp2146x
    })
}

// ENGMODEL-LINKS: FLOW-SHARC-TOOLS
// TRLC-LINKS: REQ-SIM-090
/// Unpack 32-bit little-endian words carrying 48-bit instructions in the 3x32 -> 2x48 packing:
/// instruction n occupies 16-bit words 3n..3n+2, lowest word = bits 15-0 (HWR 24-17, fig. 24-4).
pub fn unpack_le32p(bytes: &[u8]) -> Vec<u64> {
    let shorts: Vec<u16> = bytes
        .chunks_exact(2)
        .map(|c| u16::from_le_bytes([c[0], c[1]]))
        .collect();
    shorts
        .chunks_exact(3)
        .map(|s| (s[2] as u64) << 32 | (s[1] as u64) << 16 | s[0] as u64)
        .collect()
}

// TRLC-LINKS: REQ-SIM-090
/// 16-bit little-endian parcels (VISA short-word stream).
pub fn unpack_le16(bytes: &[u8]) -> Vec<u16> {
    bytes
        .chunks_exact(2)
        .map(|c| u16::from_le_bytes([c[0], c[1]]))
        .collect()
}

// TRLC-LINKS: REQ-SIM-090
/// 6 bytes per instruction, most significant byte first.
pub fn unpack_be48(bytes: &[u8]) -> Vec<u64> {
    bytes
        .chunks_exact(6)
        .map(|c| c.iter().fold(0u64, |a, &b| a << 8 | b as u64))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-090
    #[test]
    fn mcpu_names() {
        assert_eq!(mcpu("-mcpu=adsp-2156x"), Some(Ok(Cpu::Adsp2156x)));
        assert_eq!(mcpu("-mcpu=ADSP-21469"), Some(Ok(Cpu::Adsp2146x)));
        assert!(mcpu("-mcpu=z80").is_some_and(|r| r.is_err()));
        assert_eq!(mcpu("-m"), None);
    }

    // TRLC-LINKS: REQ-SIM-090
    #[test]
    fn mchip_names() {
        for (arg, want) in [
            ("-mcpu=adsp-21371", Some(Ok(Chip::Adsp21371))),
            ("-mcpu=adsp-21469", Some(Ok(Chip::Adsp21469))),
            ("-mcpu=adsp-21489", Some(Ok(Chip::Adsp21489))),
            ("-mcpu=adsp-21569", Some(Ok(Chip::Adsp21569))),
            ("-m", None),
        ] {
            assert_eq!(mchip(arg), want);
        }
        assert!(mchip("-mcpu=z80").is_some_and(|r| r.is_err()));
    }

    // TRLC-LINKS: REQ-SIM-090
    #[test]
    fn le32p_order() {
        // words 0x22221111, 0x44443333, 0x66665555 -> shorts 1111 2222 3333 4444 5555 6666
        let b: Vec<u8> = [0x2222_1111u32, 0x4444_3333, 0x6666_5555]
            .iter()
            .flat_map(|w| w.to_le_bytes())
            .collect();
        assert_eq!(unpack_le32p(&b), vec![0x3333_2222_1111, 0x6666_5555_4444]);
    }
}
