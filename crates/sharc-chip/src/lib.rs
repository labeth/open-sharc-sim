// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Single data-driven description of each simulated SHARC processor.
//!
//! Every part-dependent hardware property lives here as static data with its public-manual
//! source: internal SRAM/ROM map, 48-bit column view, interrupt vector table base, ISA and
//! condition-code differences, clock/PLL reset ratios and dividers, external memory controller,
//! on-chip peripheral capabilities, and boot modes. Adding a further ADSP-213xx or ADSP-214xx
//! part requires one new [`Chip`] variant, one [`ChipSpec`] table entry in `specs.rs`, and tests.
//!
//! Sources:
//! - SHARC Processor Programming Reference rev 2.4 (`PGR`)
//! - ADSP-2137x SHARC Processor Hardware Reference rev 2.2 (`2137x HWR`)
//! - ADSP-21371/21375 data sheet (`DS-21371`)
//! - ADSP-214xx SHARC Processor Hardware Reference rev 1.1 (`214xx HWR`)
//! - ADSP-21467/21469 data sheet rev B (`DS-21469`)
//! - ADSP-2148x data sheet rev I (`DS-21489`)
//! - SHARC+ Core Programming Reference rev 1.5 (`PRM`)
//! - ADSP-2156x data sheet rev D (`DS-2156x`)

mod specs;

use core::fmt;

/// A simulated SHARC processor.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Chip {
    /// ADSP-21371 (classic 5-stage core, 1 Mbit SRAM, SDR SDRAM; DS-21371).
    Adsp21371,
    /// ADSP-21469 (classic 5-stage core, 5 Mbit SRAM, DDR2, link ports; DS-21469).
    #[default]
    Adsp21469,
    /// ADSP-21489 (classic 5-stage core, 5 Mbit SRAM, SDR SDRAM, no link ports; DS-21489).
    Adsp21489,
    /// ADSP-21569 (11-stage SHARC+ core, 5 Mbit L1 SRAM, L2/DMC0; DS-2156x).
    Adsp21569,
}

/// Core pipeline and architecture generation.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum CoreGen {
    /// Five-stage classic SHARC core (ADSP-213xx / ADSP-214xx, PGR).
    Classic,
    /// Eleven-stage SHARC+ core (ADSP-2156x, PRM).
    SharcPlus,
}

/// Mapping of 48-bit (instruction / 40-bit data) normal-word addresses in blocks 0 and 1.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Pm48Base {
    /// Classic 213xx/214xx: starts at the block start (`short = 3 * offset`, PGR 7-13).
    BlockStart,
    /// SHARC+ 2156x: starts at the RAM base in blocks 0 and 1 (DS-2156x table 2, PRM 7-11).
    RamOffset { isa_base: usize, ram_short: usize },
}

/// Physical 16-bit short-word layout of one internal memory block (64K rows x 4 columns = 0x40000).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct BlockMem {
    /// Inclusive `(first, last)` 16-bit short index backed by SRAM.
    pub ram: (usize, usize),
    /// Inclusive `(first, last)` 16-bit short index backed by internal ROM, if present.
    pub rom: Option<(usize, usize)>,
}

/// Internal and external address-map properties of a chip.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct MemMap {
    /// Physical layout of internal blocks 0..=3.
    pub blocks: [BlockMem; 4],
    /// How 48-bit normal-word addresses map to shorts in blocks 0 and 1.
    pub pm48_base: Pm48Base,
    /// Instruction-address IVT base in internal RAM when `SYSCTL.IIVT = 1`.
    pub ivt_ram_pm: u32,
    /// Instruction-address IVT base when `SYSCTL.IIVT = 0` (internal ROM or L1 fallback).
    pub ivt_rom_pm: u32,
    /// Normal-word address of block 0 RAM start (boot DMA target).
    pub ivt_ram_nw: u32,
    /// Whether 64-bit long-word accesses to external memory are allowed (HWR 4-170 vs PRM).
    pub ext_lw_allowed: bool,
    /// Upper exclusive bound on external instruction fetch addresses (`u32::MAX` if unrestricted).
    pub ext_fetch_limit: u32,
    /// Base address of external VISA instruction space, if VISA is supported on external memory.
    pub ext_visa_base: Option<u32>,
}

/// Semantics of condition code 14 (and its negation 30; PGR table 10-4).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Cond14 {
    /// `ASTAT.SF`: bit FIFO status flag (ADSP-214xx, SHARC+; PGR table 10-4, open question #cond14).
    BitFifoSf,
    /// Neither bit FIFO nor multiprocessor bus mastership is present (ADSP-2137x; PGR 10-4 note 1).
    Unavailable,
    /// Multiprocessor bus mastership `BM` (ADSP-21368; PGR table 10-4).
    BusMaster,
}

/// Instruction-set and core-register differences between chips.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct IsaSpec {
    /// Supports VISA variable-length instruction encoding in short-word space (PGR table 1-1).
    pub has_visa: bool,
    /// Supports `Ib = MODIFY(Ia, ..)` / `BITREV` with distinct destination (PGR table 1-2, 6-12).
    pub has_modify_to: bool,
    /// Supports shifter bit FIFO instructions (`BITDEP`, `BITEXT`, `BFFWRP`; PGR 3-27).
    pub has_bit_fifo: bool,
    /// Supports 64-bit IEEE double-precision compute (PRM 3-23).
    pub has_dp: bool,
    /// Has the `LIRPTL` secondary interrupt register (classic SHARC; absent on SHARC+, PRM 4-73).
    pub has_lirptl: bool,
    /// Meaning of condition code 14 / 30 (PGR table 10-4).
    pub cond14: Cond14,
    /// Interrupt entry latency in core cycles (4 classic PGR 4-36, 11 SHARC+ PRM 4-70).
    pub irq_entry_cycles: u32,
}

/// Clock, PLL and power-management parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct ClockSpec {
    /// Default core clock (Hz) of the fastest speed grade (debugger default).
    pub default_cclk_hz: u64,
    /// Data-sheet maximum core clock (Hz).
    pub max_cclk_hz: u64,
    /// Reset `PLLM` multiplier indexed by `CLK_CFG[1:0]`.
    pub clk_cfg_pllm: [u32; 4],
    /// External-port divider in half-clocks (`ep_clk = 2 * cclk / epckr_halves[code]`).
    pub epckr_halves: [u64; 8],
    /// Writable bits of `PMCTL` (excluding W1S `DIVEN` bit 9 and RO `CRAT` bits 17-16).
    pub pmctl_write_mask: u32,
    /// Extra reset bits ORed into `PMCTL` (e.g. `LCKR = 10` on ADSP-214xx, HWR A-10).
    pub pmctl_reset_extra: u32,
    /// Separate `PMCTL1` register at 0x2001 (ADSP-214xx); otherwise shutdowns live in `PMCTL`.
    pub has_pmctl1: bool,
    /// `(from_pmctl_bit, to_pmctl1_bit)` mapping when `!has_pmctl1` (2137x HWR A-8..A-10).
    pub pmctl_shutdown_map: &'static [(u8, u8)],
    /// `PMCTL.LCKR` link-port clock ratio field present.
    pub has_lckr: bool,
}

/// Parameters of an SDR SDRAM external-memory controller.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct SdramSpec {
    /// `SDCTL` (0x1800) reset value.
    pub ctl_reset: u32,
    /// `SDCTL` writable bit mask.
    pub ctl_mask: u32,
    /// `SDRRC` (0x1802) reset value.
    pub rrc_reset: u32,
    /// `SDRRC` writable bit mask.
    pub rrc_mask: u32,
    /// `SDSTAT` / `SDSTAT0` (0x1803) reset value.
    pub stat_reset: u32,
    /// Register name at 0x1803 (`"SDSTAT"` on 2137x, `"SDSTAT0"` on 2148x).
    pub stat_name: &'static str,
    /// Whether `SDSTAT1` (0x1843) exists (ADSP-2148x HWR app. B).
    pub has_stat1: bool,
    /// Whether power-up schedules a timed completion event (`Ev::SdramInit`) vs completing on first access.
    pub timed_init: bool,
    /// Polarity of `SDSTAT.SDRS` (bit 3): true if 1 means power-up done (2137x), false if 1 means not started (2148x).
    pub sdrs_means_ready: bool,
    /// Whether `SDPSS`/`SDSRF`/forced command bits are write-only (cleared on store, 2137x HWR A-27).
    pub sdpss_write_only: bool,
    /// Whether self-refresh entry/exit (`SDSRF` / `SDSTAT` bit 1) is modelled functionally.
    pub supports_self_refresh: bool,
    /// Whether the conservative per-word clock count includes `tRP` (21489 HWR 4-41..4-42).
    pub word_clocks_include_trp: bool,
}

/// External memory controller family on the chip.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ExtMemKind {
    /// DDR2 SDRAM controller (ADSP-2146x HWR ch. 4).
    Ddr2,
    /// SDR SDRAM controller (ADSP-2137x HWR ch. 3, ADSP-2148x HWR ch. 4).
    Sdram(SdramSpec),
    /// SHARC+ DMC0 DDR3 controller (ADSP-2156x HWR ch. 9).
    Dmc3,
}

/// External-port and memory-controller parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct ExtMemSpec {
    /// Dynamic memory controller behind `EPCTL.BnSD = 1`.
    pub kind: ExtMemKind,
    /// Address span of each of the four external banks (MS0..MS3) in normal words.
    pub bank_window: u32,
    /// Extra writable `AMICTLx` width bits (`BW16`/`BW32` = `0b110` on 2137x, `BW16` = `0b010` on
    /// 2148x, 0 on 2146x: 8 bits only).
    pub ami_width_mask: u32,
    /// Whether `SYSCTL.MSEN` (bit 20) gates external banks MS2 and MS3 (2137x HWR A-5).
    pub msen_gates_ms23: bool,
    /// Whether `EPCTL` retains its value across a running reset (HWR 24-4).
    pub keep_epctl_on_run_reset: bool,
    /// Whether EP DMA drops transfers whose `ext_access` check fails.
    pub abort_dma_on_disabled_ext: bool,
}

/// On-chip peripheral presence and register-level differences (IOP space 0x00000..0x2FFFF).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct PeriphSpec {
    /// Link ports LP0/LP1 present (DS-21469 table 7).
    pub has_link_ports: bool,
    /// FIR/IIR/FFT accelerators present (DS-21469 table 7, DS-21489 table 7).
    pub has_accelerators: bool,
    /// `DAI_PIN_PULLUP` register at 0x247D present (2137x HWR app. A).
    pub has_dai_pin_pullup: bool,
    /// SPORT DMA indices support 28-bit external addresses (214xx) vs 19-bit internal offsets (2137x).
    pub sport_ext_dma: bool,
    /// `SPCTLN0..7` control extension registers present (214xx).
    pub sport_has_spctln: bool,
    /// `SPICTL` bits absent on this part (excluded from write mask).
    pub spi_ctl_exclude: u32,
    /// `SPIDMAC` bits absent on this part (excluded from write mask).
    pub spi_dmac_exclude: u32,
    /// `SPIBAUD` writable bit mask.
    pub spi_baud_mask: u32,
    /// Bitmask of valid 5-bit PICR interrupt source codes (`0..=31`).
    pub picr_sources: u32,
}

/// Boot configuration parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct BootSpec {
    /// Bitmask of supported `BOOT_CFG` pin values (`0..=7`).
    pub modes_mask: u8,
    /// Boot kernel DMA length in 32-bit normal words (0x180 = 256 48-bit instructions, HWR 24-15).
    pub kernel_words: u32,
}

/// Complete static hardware specification of one SHARC processor.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct ChipSpec {
    /// Variant identifier.
    pub chip: Chip,
    /// Canonical part name (e.g. `"ADSP-21469"`).
    pub part_name: &'static str,
    /// Family as the manuals name it in register lists (e.g. `"ADSP-2146x"`).
    pub family: &'static str,
    /// Toolchain `-mcpu=` family/part name (e.g. `"adsp-2146x"`).
    pub mcpu_name: &'static str,
    /// ELF `e_flags` low-byte processor family code (`sharc-obj`).
    pub elf_family: u32,
    /// CPU attribute string observed in linked CCES DXE files, if applicable.
    pub dxe_cpu_name: Option<&'static str>,
    /// Pipeline/core generation.
    pub core_gen: CoreGen,
    /// Internal/external memory map.
    pub mem: MemMap,
    /// ISA and condition-code capabilities.
    pub isa: IsaSpec,
    /// Clock and PLL rules.
    pub clock: ClockSpec,
    /// External memory controller.
    pub ext_mem: ExtMemSpec,
    /// Peripheral presence and register masks.
    pub periph: PeriphSpec,
    /// Boot strapping and kernel presets.
    pub boot: BootSpec,
}

impl Chip {
    /// Every supported chip variant.
    pub const ALL: [Chip; 4] = [
        Chip::Adsp21371,
        Chip::Adsp21469,
        Chip::Adsp21489,
        Chip::Adsp21569,
    ];

    // TRLC-LINKS: REQ-SIM-002, REQ-SIM-008
    /// Static hardware description of this chip.
    #[inline]
    pub const fn spec(self) -> &'static ChipSpec {
        match self {
            Chip::Adsp21371 => &specs::ADSP_21371,
            Chip::Adsp21469 => &specs::ADSP_21469,
            Chip::Adsp21489 => &specs::ADSP_21489,
            Chip::Adsp21569 => &specs::ADSP_21569,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Parse a `-mcpu=` family or part name (case-insensitive). Parts of a family with less
    /// memory than the described one are not accepted, as a program too large for them would
    /// seem to run: ADSP-21375 (0.5 Mbit), ADSP-21483 and ADSP-21488 (3 Mbit, DS-2148x table 3),
    /// and ADSP-21486 (no SDRAM, table 2).
    pub fn parse(s: &str) -> Option<Chip> {
        match s.to_ascii_lowercase().as_str() {
            "adsp-2137x" | "adsp-21371" => Some(Chip::Adsp21371),
            "adsp-2146x" | "adsp-21467" | "adsp-21469" => Some(Chip::Adsp21469),
            "adsp-2148x" | "adsp-21487" | "adsp-21489" => Some(Chip::Adsp21489),
            "adsp-2156x" | "adsp-21562" | "adsp-21563" | "adsp-21565" | "adsp-21566"
            | "adsp-21567" | "adsp-21569" => Some(Chip::Adsp21569),
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Identify a chip from the low byte of ELF `e_flags`.
    pub fn from_elf_flags(flags: u32) -> Option<Chip> {
        let fam = flags & 0xFF;
        Self::ALL.into_iter().find(|c| c.spec().elf_family == fam)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Identify a chip from the observed DXE CPU attribute string (e.g. `"ADSP-21371"`).
    pub fn from_dxe_name(name: &str) -> Option<Chip> {
        Self::ALL
            .into_iter()
            .find(|c| c.spec().dxe_cpu_name == Some(name))
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Whether this chip uses the SHARC+ core generation.
    #[inline]
    pub const fn is_plus(self) -> bool {
        matches!(self.spec().core_gen, CoreGen::SharcPlus)
    }
}

impl MemMap {
    // TRLC-LINKS: REQ-SIM-002
    /// Inclusive `(first, last)` SRAM short indices in block `b` (`0..4`).
    #[inline]
    pub const fn ram_shorts(&self, b: usize) -> (usize, usize) {
        self.blocks[b].ram
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Whether `short` in block `b` lies in internal RAM.
    #[inline]
    pub const fn is_ram(&self, b: usize, short: usize) -> bool {
        if b >= 4 {
            return false;
        }
        let (lo, hi) = self.blocks[b].ram;
        short >= lo && short <= hi
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Whether `short` in block `b` lies in internal ROM.
    #[inline]
    pub const fn is_rom(&self, b: usize, short: usize) -> bool {
        if b >= 4 {
            return false;
        }
        match self.blocks[b].rom {
            Some((lo, hi)) => short >= lo && short <= hi,
            None => false,
        }
    }
}

impl PeriphSpec {
    // TRLC-LINKS: REQ-SIM-008
    /// Whether 5-bit PICR interrupt source code `s` exists on this chip.
    #[inline]
    pub const fn has_picr_source(&self, s: u8) -> bool {
        s < 32 && (self.picr_sources >> s) & 1 != 0
    }
}

impl BootSpec {
    // TRLC-LINKS: REQ-SIM-015
    /// Whether `BOOT_CFG` value `cfg` is a supported boot mode on this chip.
    #[inline]
    pub const fn supports(&self, cfg: u8) -> bool {
        cfg < 8 && (self.modes_mask >> cfg) & 1 != 0
    }
}

impl fmt::Display for Chip {
    // TRLC-LINKS: REQ-SIM-002
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.spec().mcpu_name)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn every_chip_round_trips_name_elf_and_dxe() {
        for chip in Chip::ALL {
            let s = chip.spec();
            assert_eq!(s.chip, chip);
            assert_eq!(Chip::parse(s.mcpu_name), Some(chip));
            assert_eq!(Chip::parse(s.part_name), Some(chip));
            assert_eq!(Chip::from_elf_flags(s.elf_family), Some(chip));
            if let Some(dxe) = s.dxe_cpu_name {
                assert_eq!(Chip::from_dxe_name(dxe), Some(chip));
            }
        }
        assert_eq!(Chip::from_elf_flags(0), None);
        for other in [
            "adsp-99999",
            "adsp-21375",
            "adsp-21483",
            "adsp-21486",
            "adsp-21488",
        ] {
            assert_eq!(Chip::parse(other), None, "{other}");
        }
    }

    fn check_block(m: &MemMap, b: usize, blk: BlockMem) {
        assert!(blk.ram.0 <= blk.ram.1 && blk.ram.1 < 0x4_0000);
        assert!(m.is_ram(b, blk.ram.0) && m.is_ram(b, blk.ram.1));
        if let Some((rlo, rhi)) = blk.rom {
            assert!(rlo <= rhi && rhi < blk.ram.0);
            assert!(m.is_rom(b, rlo) && !m.is_ram(b, rlo));
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn sram_and_rom_bounds_are_disjoint_and_inside_block() {
        for chip in Chip::ALL {
            let m = &chip.spec().mem;
            for (b, &blk) in m.blocks.iter().enumerate() {
                check_block(m, b, blk);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-015
    #[test]
    fn peripheral_clock_and_boot_tables_match_manuals() {
        let s371 = Chip::Adsp21371.spec();
        assert_eq!(s371.mem.ivt_ram_pm, 0x9_0000);
        assert_eq!(s371.mem.ivt_ram_nw, 0x9_8000);
        assert!(!s371.isa.has_visa && !s371.boot.supports(4));
        assert!(!s371.periph.has_picr_source(0x19) && s371.periph.has_picr_source(0x1F));

        let s469 = Chip::Adsp21469.spec();
        assert_eq!(s469.mem.ivt_ram_pm, 0x8_C000);
        assert!(s469.isa.has_visa && s469.boot.supports(4) && s469.periph.has_link_ports);

        let s489 = Chip::Adsp21489.spec();
        assert_eq!(s489.clock.clk_cfg_pllm[0], 8);
        assert!(!s489.boot.supports(4) && !s489.periph.has_link_ports);
        assert!(!s489.clock.has_lckr && s489.clock.pmctl_write_mask & (3 << 21) == 0);
        let has = |s: &ChipSpec, c: u8| s.periph.has_picr_source(c);
        assert!(has(s469, 0x19) && has(s469, 0x1A) && !has(s489, 0x19) && !has(s489, 0x1A));
        for code in [0x11, 0x14, 0x16, 0x1E] {
            assert!(
                !has(s469, code) && !has(s489, code),
                "{code:#x} is reserved"
            );
        }
        for s in [s469, s489] {
            assert_eq!(s.mem.ext_fetch_limit, 0x0100_0000); // DS tables 5 and 7: bank 0 only
        }
        assert!(matches!(s489.ext_mem.kind, ExtMemKind::Sdram(sd) if sd.timed_init));

        let s569 = Chip::Adsp21569.spec();
        assert!(s569.isa.has_dp && !s569.isa.has_lirptl && s569.mem.ext_lw_allowed);
    }
}
