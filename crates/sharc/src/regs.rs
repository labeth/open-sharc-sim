// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Register bit definitions (PGR appendix A, appendix B).

/// MODE1 bits (PGR table A-1, A-4..A-6).
pub mod mode1 {
    pub const BR8: u32 = 1 << 0;
    pub const BR0: u32 = 1 << 1;
    pub const SRCU: u32 = 1 << 2;
    pub const SRD1H: u32 = 1 << 3;
    pub const SRD1L: u32 = 1 << 4;
    pub const SRD2H: u32 = 1 << 5;
    pub const SRD2L: u32 = 1 << 6;
    pub const SRRFH: u32 = 1 << 7;
    pub const SRRFL: u32 = 1 << 10;
    pub const NESTM: u32 = 1 << 11;
    pub const IRPTEN: u32 = 1 << 12;
    pub const ALUSAT: u32 = 1 << 13;
    pub const SSE: u32 = 1 << 14;
    pub const TRUNC: u32 = 1 << 15;
    pub const RND32: u32 = 1 << 16;
    pub const CSEL: u32 = 3 << 17;
    pub const PEYEN: u32 = 1 << 21;
    pub const BDCST9: u32 = 1 << 22;
    pub const BDCST1: u32 = 1 << 23;
    pub const CBUFEN: u32 = 1 << 24;
    /// Writable bits (31-25, 20-19, 9-8 reserved).
    pub const MASK: u32 = 0x01E7_FCFF;
}

/// MODE2 bits (PGR table A-2, A-7..A-8).
pub mod mode2 {
    pub const IRQ0E: u32 = 1 << 0;
    pub const IRQ1E: u32 = 1 << 1;
    pub const IRQ2E: u32 = 1 << 2;
    pub const CADIS: u32 = 1 << 4;
    pub const TIMEN: u32 = 1 << 5;
    pub const EXTCADIS: u32 = 1 << 6;
    pub const CAFRZ: u32 = 1 << 19;
    pub const IIRAE: u32 = 1 << 20;
    pub const U64MAE: u32 = 1 << 21;
    /// SHARC+ only: every counter loop runs E2-active (PRM table 29-21, 4-37).
    pub const SLOWLOOP: u32 = 1 << 7;
    /// Reset value (PGR table A-18). Bits 31-25 are read-only identification bits.
    pub const RESET: u32 = 0x4200_0000;
    pub const WRITABLE: u32 = 0x0038_0077;
}

/// ASTATx/y bits (PGR table A-6).
pub mod astat {
    pub const AZ: u32 = 1 << 0;
    pub const AV: u32 = 1 << 1;
    pub const AN: u32 = 1 << 2;
    pub const AC: u32 = 1 << 3;
    pub const AS: u32 = 1 << 4;
    pub const AI: u32 = 1 << 5;
    pub const MN: u32 = 1 << 6;
    pub const MV: u32 = 1 << 7;
    pub const MU: u32 = 1 << 8;
    pub const MI: u32 = 1 << 9;
    pub const AF: u32 = 1 << 10;
    pub const SV: u32 = 1 << 11;
    pub const SZ: u32 = 1 << 12;
    pub const SS: u32 = 1 << 13;
    /// Read-only: reflects the bit FIFO write pointer (PGR 3-30, A-20).
    pub const SF: u32 = 1 << 14;
    pub const BTF: u32 = 1 << 18;
    pub const CACC: u32 = 0xFF << 24;
    pub const ALU: u32 = AZ | AV | AN | AC | AS | AI | AF;
    pub const MUL: u32 = MN | MV | MU | MI;
    pub const SHIFT: u32 = SV | SZ | SS;
    /// Writable bits (17-15 and 23-19 reserved).
    pub const MASK: u32 = 0xFF04_7FFF;
}

/// STKYx/y bits (PGR table A-7).
pub mod stky {
    pub const AUS: u32 = 1 << 0;
    pub const AVS: u32 = 1 << 1;
    pub const AOS: u32 = 1 << 2;
    pub const AIS: u32 = 1 << 5;
    pub const MOS: u32 = 1 << 6;
    pub const MVS: u32 = 1 << 7;
    pub const MUS: u32 = 1 << 8;
    pub const MIS: u32 = 1 << 9;
    pub const CB7S: u32 = 1 << 17;
    pub const CB15S: u32 = 1 << 18;
    pub const IIRA: u32 = 1 << 19;
    pub const U64MA: u32 = 1 << 20;
    pub const PCFL: u32 = 1 << 21;
    pub const PCEM: u32 = 1 << 22;
    pub const SSOV: u32 = 1 << 23;
    pub const SSEM: u32 = 1 << 24;
    pub const LSOV: u32 = 1 << 25;
    pub const LSEM: u32 = 1 << 26;
    /// Reset value (PGR table A-18).
    pub const RESET: u32 = 0x0540_0000;
    /// Bits a program can write (the stack status bits 21-26 are read-only, PGR table A-7).
    pub const WRITABLE: u32 = 0x001E_03E7;
}

/// SYSCTL core bits (PGR table A-14).
pub mod sysctl {
    pub const SRST: u32 = 1 << 0;
    pub const IIVT: u32 = 1 << 2;
    pub const DCPR: u32 = 1 << 7;
    pub const IMDW0: u32 = 1 << 9;
    /// IRQ0EN..IRQ2EN (HWR table A-2): FLAG0-2 pins act as IRQ0-2.
    pub const IRQ0EN: u32 = 1 << 16;
}

/// CMMR_SYSCTL of the SHARC+ core (PRM table 30-8 pp. 30-10..30-12). SRST, IIVT and
/// IMDWBLK0-3 (bits 9-12) are where the ADSP-2146x has them (`sysctl`).
pub mod sysctl_plus {
    use super::sysctl;
    /// The vector table in L3 (without IIVT, table 4-47).
    pub const EIVT: u32 = 1 << 3;
    /// IMDWBLK0-IMDWBLK3.
    pub const IMDW: u32 = 0xF * sysctl::IMDW0;
    /// The bits whose function the model leaves out: position, name, function.
    pub const UNMODELLED: [(u32, &str, &str); 9] = [
        (0, "SRST", "software reset"),
        (13, "IPORT_PFB_EN", "instruction prefetch buffer"),
        (14, "DPORT_PFB_EN", "data prefetch buffer"),
        (15, "UNINT_RET_0", "prefetch buffer zero ranges"),
        (16, "PFB_INVAL", "prefetch buffer invalidation"),
        (17, "ACC_INT_EN", "accelerator interrupt"),
        (25, "DIS_CCLKG", "core clock gating"),
        (26, "L1_SD_EN", "L1 shutdown"),
        (30, "SMCFIFO", "SMC FIFO disable"),
    ];
    /// Every bit the register has; the others are reserved.
    pub const DEFINED: u32 = {
        let mut m = sysctl::IIVT | EIVT | IMDW;
        let mut k = 0;
        while k < UNMODELLED.len() {
            m |= 1 << UNMODELLED[k].0;
            k += 1;
        }
        m
    };
}

/// Interrupt vector table positions = priority order (PGR table B-2). The vector address is
/// IVT base + 4 * index (48-bit instruction words).
pub mod ivt {
    pub const EMUI: u8 = 0;
    pub const RSTI: u8 = 1;
    pub const IICDI: u8 = 2;
    pub const SOVFI: u8 = 3;
    pub const TMZHI: u8 = 4;
    pub const SPERRI: u8 = 5;
    pub const BKPI: u8 = 6;
    pub const IRQ2I: u8 = 8;
    pub const IRQ1I: u8 = 9;
    pub const IRQ0I: u8 = 10;
    pub const CB7I: u8 = 30;
    pub const CB15I: u8 = 31;
    pub const TMZLI: u8 = 32;
    pub const FIXI: u8 = 33;
    pub const FLTOI: u8 = 34;
    pub const FLTUI: u8 = 35;
    pub const FLTII: u8 = 36;
    pub const EMULI: u8 = 37;
    pub const SFT0I: u8 = 38;
    pub const COUNT: u8 = 42;

    // SHARC+ only (PRM table 4-46 pp. 4-71..4-73, "Interrupt numbers 3, 4, 8, 15, 20 have been
    // added for the SHARC+ core"; FIR and IIR on the ADSP-2156x): indices after the 2146x ones.
    pub const PARI: u8 = 42;
    pub const ILOPI: u8 = 43;
    pub const ILADI: u8 = 44;
    pub const FIRI: u8 = 45;
    pub const IIRI: u8 = 46;
    pub const SECI: u8 = 47;
    pub const RINSEQI: u8 = 48;
    /// A SHARC+ vector without an interrupt (reserved).
    pub const NONE: u8 = u8::MAX;

    /// The ADSP-2156x vector table (PRM table 4-46): the index of each interrupt number 0-31,
    /// in priority order; its IRPTL/IMASK/IMASKP bit and vector offset / 4 are the number.
    pub const PLUS_TABLE: [u8; 32] = [
        EMUI,
        RSTI,
        NONE,
        PARI,
        ILOPI,
        CB7I,
        IICDI,
        SOVFI,
        ILADI,
        NONE,
        NONE,
        TMZHI,
        BKPI,
        FIRI,
        IIRI,
        SECI,
        NONE,
        NONE,
        NONE,
        NONE,
        RINSEQI,
        CB15I,
        TMZLI,
        FIXI,
        FLTOI,
        FLTUI,
        FLTII,
        EMULI,
        SFT0I,
        SFT0I + 1,
        SFT0I + 2,
        SFT0I + 3,
    ];

    // TRLC-LINKS: REQ-SIM-002
    /// The ADSP-2156x interrupt number of an index, if that core has the interrupt.
    pub fn plus_number(idx: u8) -> Option<u8> {
        PLUS_TABLE.iter().position(|&e| e == idx).map(|n| n as u8)
    }

    const PLUS_NAMES: [&str; 7] = ["PARI", "ILOPI", "ILADI", "FIRI", "IIRI", "SECI", "RINSEQI"];

    // TRLC-LINKS: REQ-SIM-002
    /// The name of an index (2146x or SHARC+).
    pub fn name(idx: u8) -> &'static str {
        match idx.checked_sub(COUNT) {
            None => NAMES[idx as usize],
            Some(k) => PLUS_NAMES.get(k as usize).copied().unwrap_or("?"),
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// IVT index of programmable interrupt Pn (n = 0..18).
    pub const fn p(n: u8) -> u8 {
        match n {
            0..=5 => 11 + n,
            6..=13 => 17 + (n - 6),
            14..=16 => 25 + (n - 14),
            _ => 28 + (n - 17),
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Where an IVT entry's latch bit lives: (`false` = IRPTL, `true` = LIRPTL), bit number.
    pub const fn latch_bit(idx: u8) -> (bool, u8) {
        match idx {
            0..=16 => (false, idx),
            17..=24 => (true, idx - 17),
            25..=27 => (false, idx - 8),
            28..=29 => (true, idx - 20),
            _ => (false, idx - 10),
        }
    }

    /// The 2146x IVT indices whose bits are set, as a mask over the index (bit `idx`), from
    /// a value laid out like IRPTL and one laid out like LIRPTL's latch bits ([`latch_bit`]).
    // TRLC-LINKS: REQ-SIM-002
    pub const fn index_mask(irptl: u32, lirptl: u32) -> u64 {
        (irptl & 0x1_FFFF) as u64
            | (((irptl >> 17) & 0x7) as u64) << 25
            | (((irptl >> 20) & 0xFFF) as u64) << 30
            | ((lirptl & 0xFF) as u64) << 17
            | (((lirptl >> 8) & 0x3) as u64) << 28
    }

    pub const NAMES: [&str; COUNT as usize] = [
        "EMUI", "RSTI", "IICDI", "SOVFI", "TMZHI", "SPERRI", "BKPI", "RSV7", "IRQ2I", "IRQ1I",
        "IRQ0I", "P0I", "P1I", "P2I", "P3I", "P4I", "P5I", "P6I", "P7I", "P8I", "P9I", "P10I",
        "P11I", "P12I", "P13I", "P14I", "P15I", "P16I", "P17I", "P18I", "CB7I", "CB15I", "TMZLI",
        "FIXI", "FLTOI", "FLTUI", "FLTII", "EMULI", "SFT0I", "SFT1I", "SFT2I", "SFT3I",
    ];
}

#[cfg(test)]
mod tests {
    use super::ivt::*;
    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn latch_bits_cover_registers() {
        // IRPTL bits 0..31 and LIRPTL bits 0..9 each map to exactly one IVT index (PGR B-2, A-12, A-13).
        let mut irptl = [false; 32];
        let mut lirptl = [false; 10];
        for i in 0..COUNT {
            let (l, b) = latch_bit(i);
            if l {
                assert!(!lirptl[b as usize]);
                lirptl[b as usize] = true;
            } else {
                assert!(!irptl[b as usize]);
                irptl[b as usize] = true;
            }
        }
        assert!(irptl.iter().all(|x| *x) && lirptl.iter().all(|x| *x));
        let bits = [p(14), p(17), TMZLI, SFT0I + 3].map(latch_bit);
        assert_eq!(bits, [(false, 17), (true, 8), (false, 22), (false, 31)]);
    }
}
