// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Static [`ChipSpec`] tables for each supported SHARC processor.
//!
//! Every constant cites its public Analog Devices manual or data sheet.

use crate::{
    BlockMem, BootSpec, Chip, ChipSpec, ClockSpec, Cond14, CoreGen, ExtMemKind, ExtMemSpec,
    IsaSpec, MemMap, PeriphSpec, Pm48Base, SdramSpec,
};

/// ADSP-2137x `PMCTL` shutdown bits mapped to the common `PMCTL1` bit layout
/// (2137x HWR rev 2.2, A-8..A-10).
const PMCTL_SHUTDOWN_21371: &[(u8, u8)] = &[
    (13, 0),
    (21, 1),
    (23, 2),
    (24, 3),
    (25, 4),
    (26, 5),
    (27, 6),
    (28, 7),
    (29, 8),
    (11, 9),
    (30, 10),
    (31, 11),
];

/// ADSP-21371 SDR SDRAM controller parameters (2137x HWR rev 2.2, 3-41..3-44, A-27..A-29, A-188).
const SDRAM_21371: SdramSpec = SdramSpec {
    ctl_reset: 0,
    ctl_mask: 0xFFFF_FFFF,
    rrc_reset: 0,
    rrc_mask: 0x001F_0FFF,
    stat_reset: 0,
    stat_name: "SDSTAT",
    has_stat1: false,
    timed_init: false,
    sdrs_means_ready: true,
    sdpss_write_only: true,
    supports_self_refresh: true,
    word_clocks_include_trp: false,
};

/// ADSP-21489 SDR SDRAM controller parameters (214xx HWR rev 1.1, 4-31..4-43, 4-157..4-158,
/// tables A-13..A-15, app. B; open question 59).
const SDRAM_21489: SdramSpec = SdramSpec {
    ctl_reset: 0x0102_000A,
    ctl_mask: 0xFFFF_FFF7, // bit 3 is reserved and resets high (HWR app. B)
    rrc_reset: 0x0003_081A,
    rrc_mask: 0x001F_0FFF,
    stat_reset: 1 << 3, // SDRS = 1 before init starts (HWR 4-158, app. B)
    stat_name: "SDSTAT0",
    has_stat1: true,
    timed_init: true,
    sdrs_means_ready: false,
    sdpss_write_only: false,
    supports_self_refresh: false,
    word_clocks_include_trp: true,
};

/// PICR codes that HWR table A-6 (214xx) leaves reserved: 0x11, 0x14, 0x16 and 0x1E.
const PICR_RESERVED_214XX: u32 = 1 << 0x11 | 1 << 0x14 | 1 << 0x16 | 1 << 0x1E;
/// PICR codes of the link ports, LP0 and LP1.
const PICR_LINK_PORTS: u32 = 1 << 0x19 | 1 << 0x1A;
/// `PMCTL.LCKR`, the link port clock ratio (214xx HWR A-10).
const PMCTL_LCKR: u32 = 3 << 21;

/// ADSP-21371 (DS-21371/21375 tables 3, 5, 6, 7; 2137x HWR rev 2.2; PGR rev 2.4).
pub const ADSP_21371: ChipSpec = ChipSpec {
    chip: Chip::Adsp21371,
    part_name: "ADSP-21371",
    family: "ADSP-2137x",
    mcpu_name: "adsp-2137x",
    elf_family: 3,
    dxe_cpu_name: Some("ADSP-21371"),
    core_gen: CoreGen::Classic,
    mem: MemMap {
        // DS-21371 table 3: four 256-Kbit SRAM blocks (0x4000 shorts each);
        // ROM in blocks 0 and 1 at shorts 0x00000..0x1FFFF.
        blocks: [
            BlockMem {
                ram: (0x3_0000, 0x3_3FFF),
                rom: Some((0, 0x1_FFFF)),
            },
            BlockMem {
                ram: (0x3_0000, 0x3_3FFF),
                rom: Some((0, 0x1_FFFF)),
            },
            BlockMem {
                ram: (0x0_0000, 0x0_3FFF),
                rom: None,
            },
            BlockMem {
                ram: (0x0_0000, 0x0_3FFF),
                rom: None,
            },
        ],
        pm48_base: Pm48Base::BlockStart,
        ivt_ram_pm: 0x9_0000, // 2137x HWR 17-27
        ivt_rom_pm: 0x8_0000, // 2137x HWR 17-27
        ivt_ram_nw: 0x9_8000, // DS-21371 table 3, 2137x HWR 17-27
        ext_lw_allowed: false,
        ext_fetch_limit: 0x0400_0000, // DS-21371 table 5: instruction fetch in bank 0 (MS0) only
        ext_visa_base: None,          // DS-21371: no VISA mode
    },
    isa: IsaSpec {
        has_visa: false,             // PGR table 1-1
        has_modify_to: false,        // PGR table 1-2, 6-12, 6-14
        has_bit_fifo: false,         // PGR 3-27, table 3-9
        has_dp: false,               // PGR ch. 3
        has_lirptl: true,            // 2137x HWR ch. 2
        cond14: Cond14::Unavailable, // PGR table 10-4 note 1
        irq_entry_cycles: 4,         // PGR 4-36
    },
    clock: ClockSpec {
        default_cclk_hz: 266_000_000,           // DS-21371 p. 1
        max_cclk_hz: 266_000_000,               // DS-21371 p. 1
        clk_cfg_pllm: [6, 32, 16, 6],           // 2137x DS table 6, HWR A-8 (11 reserved)
        epckr_halves: [4, 5, 6, 7, 8, 4, 4, 4], // 2137x HWR A-9 (2.0..4.0 in 0.5 steps)
        pmctl_write_mask: 0xFFBF_F9FF,          // 2137x HWR A-8..A-10
        pmctl_reset_extra: 0,                   // no LCKR field
        has_pmctl1: false,                      // shutdowns live in PMCTL (2137x HWR A-8..A-10)
        pmctl_shutdown_map: PMCTL_SHUTDOWN_21371,
        has_lckr: false,
    },
    ext_mem: ExtMemSpec {
        kind: ExtMemKind::Sdram(SDRAM_21371),
        bank_window: 0x0100_0000, // DS-21371 table 5: 16M words per bank
        ami_width_mask: 6,        // 2137x HWR A-22: BW16 and BW32 supported
        msen_gates_ms23: true,    // 2137x HWR A-5: SYSCTL.MSEN multiplexes MS2/MS3
        keep_epctl_on_run_reset: false,
        abort_dma_on_disabled_ext: true,
    },
    periph: PeriphSpec {
        has_link_ports: false,
        has_accelerators: false,
        has_dai_pin_pullup: true,               // 2137x HWR app. A (0x247D)
        sport_ext_dma: false, // 2137x HWR tables 2-2, 2-10: 19-bit internal indices
        sport_has_spctln: false, // SPCTLN is a 214xx extension
        spi_ctl_exclude: (1 << 21) | (1 << 22), // 2137x HWR A-150: no AUTOSDS/WTWDEN
        spi_dmac_exclude: 1 << 3, // 2137x HWR A-153: no INTETC
        spi_baud_mask: 0xFFFE, // 2137x HWR A-152
        picr_sources: 0x81FF_FFFF, // 2137x HWR table B-2: 0x00..=0x18 and 0x1F (SOFT)
    },
    boot: BootSpec {
        modes_mask: 0b0000_1111, // 2137x DS table 7: SPI slave/master, AMI, no boot
        kernel_words: 0x180,     // 2137x HWR 17-16
    },
};

/// ADSP-21469 (DS-21467/21469 rev B tables 3..8; 214xx HWR rev 1.1; PGR rev 2.4).
pub const ADSP_21469: ChipSpec = ChipSpec {
    chip: Chip::Adsp21469,
    part_name: "ADSP-21469",
    family: "ADSP-2146x",
    mcpu_name: "adsp-2146x",
    elf_family: 1,
    dxe_cpu_name: Some("ADSP-21469"),
    core_gen: CoreGen::Classic,
    mem: MemMap {
        // DS-21469 table 3: 5 Mbit SRAM (1.5 + 1.5 + 1 + 1 Mbit); ROM in blocks 0 and 1.
        blocks: [
            BlockMem {
                ram: (0x2_4000, 0x3_BFFF),
                rom: Some((0, 0x1_FFFF)),
            },
            BlockMem {
                ram: (0x2_4000, 0x3_BFFF),
                rom: Some((0, 0x1_FFFF)),
            },
            BlockMem {
                ram: (0x0_0000, 0x0_FFFF),
                rom: None,
            },
            BlockMem {
                ram: (0x0_0000, 0x0_FFFF),
                rom: None,
            },
        ],
        pm48_base: Pm48Base::BlockStart,
        ivt_ram_pm: 0x8_C000,           // PGR 7-27, DS-21469 table 3
        ivt_rom_pm: 0x8_0000,           // PGR 7-27
        ivt_ram_nw: 0x9_2000,           // 214xx HWR 24-25, DS-21469 table 3
        ext_lw_allowed: false,          // 214xx HWR 4-170
        ext_fetch_limit: 0x0100_0000,   // DS-21469 table 5: code runs from bank 0 only, to 0xFFFFFF
        ext_visa_base: Some(0x60_0000), // DS-21469 table 5
    },
    isa: IsaSpec {
        has_visa: true,            // PGR table 1-1
        has_modify_to: true,       // PGR table 1-2
        has_bit_fifo: true,        // PGR 3-27
        has_dp: false,             // PGR ch. 3
        has_lirptl: true,          // PGR A-37
        cond14: Cond14::BitFifoSf, // PGR table 10-4, open question #cond14
        irq_entry_cycles: 4,       // PGR 4-36
    },
    clock: ClockSpec {
        default_cclk_hz: 450_000_000,           // DS-21469 p. 1
        max_cclk_hz: 450_000_000,               // DS-21469 p. 1
        clk_cfg_pllm: [6, 32, 16, 6],           // 214xx HWR table A-3
        epckr_halves: [4, 4, 6, 4, 8, 4, 4, 4], // 214xx HWR A-9, 4-8 (2.0, 3.0, 4.0)
        pmctl_write_mask: 0x007C_91FF,          // 214xx HWR A-8..A-10
        pmctl_reset_extra: 2 << 21,             // LCKR = 10 (3.0, HWR A-10)
        has_pmctl1: true,                       // 214xx HWR table 24-1
        pmctl_shutdown_map: &[],
        has_lckr: true, // 214xx HWR A-10
    },
    ext_mem: ExtMemSpec {
        kind: ExtMemKind::Ddr2,   // 214xx HWR ch. 4
        bank_window: 0x0400_0000, // DS-21469 table 6: 64M words per bank
        ami_width_mask: 0,        // 214xx HWR A-28: 8-bit AMI only
        msen_gates_ms23: false,
        keep_epctl_on_run_reset: false,
        abort_dma_on_disabled_ext: false,
    },
    periph: PeriphSpec {
        has_link_ports: true,   // DS-21469 table 7
        has_accelerators: true, // DS-21469 table 7
        has_dai_pin_pullup: false,
        sport_ext_dma: true,    // 214xx HWR tables 3-10, 3-12
        sport_has_spctln: true, // 214xx HWR app. B
        spi_ctl_exclude: 0,
        spi_dmac_exclude: 0,
        spi_baud_mask: 0x03F0_FFFE,         // 214xx HWR A-221..A-233
        picr_sources: !PICR_RESERVED_214XX, // 214xx HWR table A-6
    },
    boot: BootSpec {
        modes_mask: 0b0001_1111, // DS-21469 table 8: SPI slave/master, AMI, no boot, LP0
        kernel_words: 0x180,     // 214xx HWR 24-15
    },
};

/// ADSP-21489 (DS-2148x rev I tables 5, 7, 10, CLK_CFG; 214xx HWR rev 1.1; PGR rev 2.4).
pub const ADSP_21489: ChipSpec = ChipSpec {
    chip: Chip::Adsp21489,
    part_name: "ADSP-21489",
    family: "ADSP-2148x",
    mcpu_name: "adsp-21489",
    elf_family: 4,
    dxe_cpu_name: Some("ADSP-21489"),
    core_gen: CoreGen::Classic,
    // DS-2148x tables 4 and 7: the 5-Mbit SRAM, IVT and instruction fetch ranges of the 21469
    mem: ADSP_21469.mem,
    isa: ADSP_21469.isa,
    clock: ClockSpec {
        clk_cfg_pllm: [8, 32, 16, 6], // DS-2148x CLK_CFG pin table: 00 = 8:1
        epckr_halves: [4, 5, 6, 7, 8, 4, 4, 4], // 214xx HWR table A-3 (SDRAM supports 2.5/3.5)
        // no link ports (DS-2148x table 2), so no link port clock ratio; that LCKR reads 0 is
        // inferred from this, the manual's page does not say it (open question #lckr-2148x)
        has_lckr: false,
        pmctl_reset_extra: 0,
        pmctl_write_mask: ADSP_21469.clock.pmctl_write_mask & !PMCTL_LCKR,
        ..ADSP_21469.clock
    },
    ext_mem: ExtMemSpec {
        kind: ExtMemKind::Sdram(SDRAM_21489),
        // DS-2148x tables 2 and 11: a 16-bit external port (DATA15-0); 01 = 16 bits as on the
        // 2137x (HWR A-22), the code is not confirmed for the 2148x (open question #ami-2148x)
        ami_width_mask: 2,
        keep_epctl_on_run_reset: true, // 214xx HWR 24-4: running reset retains SDRAM banks
        ..ADSP_21469.ext_mem
    },
    periph: PeriphSpec {
        has_link_ports: false, // DS-2148x table 2: no link ports
        picr_sources: ADSP_21469.periph.picr_sources & !PICR_LINK_PORTS,
        ..ADSP_21469.periph
    },
    boot: BootSpec {
        modes_mask: 0b0000_1111, // DS-2148x table 10: BOOT_CFG 4 is reserved (no LP boot)
        kernel_words: 0x180,     // 214xx HWR 24-15
    },
};

/// ADSP-21569 (SHARC+ core; DS-2156x rev D tables 2, 3, 6; PRM rev 1.5).
pub const ADSP_21569: ChipSpec = ChipSpec {
    chip: Chip::Adsp21569,
    part_name: "ADSP-21569",
    family: "ADSP-2156x",
    mcpu_name: "adsp-2156x",
    elf_family: 2,
    dxe_cpu_name: None,
    core_gen: CoreGen::SharcPlus,
    mem: MemMap {
        // DS-2156x table 2: blocks 0/1 hold 1.5 Mbit at shorts 0x20000..0x37FFF;
        // blocks 2/3 hold 1 Mbit at shorts 0x00000..0x0FFFF; no L1 ROM.
        blocks: [
            BlockMem {
                ram: (0x2_0000, 0x3_7FFF),
                rom: None,
            },
            BlockMem {
                ram: (0x2_0000, 0x3_7FFF),
                rom: None,
            },
            BlockMem {
                ram: (0x0_0000, 0x0_FFFF),
                rom: None,
            },
            BlockMem {
                ram: (0x0_0000, 0x0_FFFF),
                rom: None,
            },
        ],
        pm48_base: Pm48Base::RamOffset {
            isa_base: 0x1_0000,  // NW 0x90000 - 0x80000 (DS-2156x table 2)
            ram_short: 0x2_0000, // first RAM short in blocks 0 and 1
        },
        ivt_ram_pm: 0x9_0000,      // PRM table 30-8 (open question #sp-ivt)
        ivt_rom_pm: 0x9_0000,      // L2 boot ROM not modelled; L1 fallback (#sp-ivt)
        ivt_ram_nw: 0x9_0000,      // DS-2156x table 2
        ext_lw_allowed: true,      // PRM states no external LW restriction
        ext_fetch_limit: u32::MAX, // L2/L3 checked by plus::sysmem::fetch_place
        ext_visa_base: None,       // handled by plus::sysmem::is_visa
    },
    isa: IsaSpec {
        has_visa: true,            // PRM table 1-5
        has_modify_to: true,       // PRM ch. 14
        has_bit_fifo: true,        // PRM ch. 13
        has_dp: true,              // PRM 3-23, DS-2156x p. 1
        has_lirptl: false,         // PRM 4-73 (slot 0x7D is MODE1STK)
        cond14: Cond14::BitFifoSf, // PRM table 4-37
        irq_entry_cycles: 11,      // PRM 4-70
    },
    clock: ClockSpec {
        default_cclk_hz: 1_000_000_000, // DS-2156x p. 1
        max_cclk_hz: 1_000_000_000,     // DS-2156x p. 1
        clk_cfg_pllm: [1, 1, 1, 1],
        epckr_halves: [4; 8],
        pmctl_write_mask: 0,
        pmctl_reset_extra: 0,
        has_pmctl1: false,
        pmctl_shutdown_map: &[],
        has_lckr: false,
    },
    ext_mem: ExtMemSpec {
        kind: ExtMemKind::Dmc3, // ADSP-2156x HWR ch. 9
        bank_window: 0x0400_0000,
        ami_width_mask: 0,
        msen_gates_ms23: false,
        keep_epctl_on_run_reset: false,
        abort_dma_on_disabled_ext: false,
    },
    periph: PeriphSpec {
        has_link_ports: false,
        has_accelerators: false,
        has_dai_pin_pullup: false,
        sport_ext_dma: false,
        sport_has_spctln: false,
        spi_ctl_exclude: 0,
        spi_dmac_exclude: 0,
        spi_baud_mask: 0,
        picr_sources: 0,
    },
    boot: BootSpec {
        modes_mask: 0,
        kernel_words: 0,
    },
};
