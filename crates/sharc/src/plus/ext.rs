// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Access times outside L1 and the core MMRs (CMMRs) the model honours on an ADSP-2156x core.
//!
//! Access times: the L2 access time is not published. The ADSP-2156x Hardware Reference (L2
//! chapter "Read/Write Latency and Throughput" p. 8-5) gives only the two extra SYSCLK cycles of
//! a sub-word ECC access and the DMA rate under conflict; EE-447 and the data sheet's timing
//! tables give none. The DDR3 side has the JEDEC timings the DMC registers hold (HWR chapter 9,
//! `plus::dmc`), but not the path through the system crossbar. [`MemTiming`] holds every value
//! that needs silicon, in one place, each marked as an estimate (docs/open-questions.md
//! #sp-l2-latency, #sp-dmc-latency); the manual's figures are named as such.
//!
//! CMMRs (register lists of PRM chapters 31-35, reset values 0): SHBTB_CFG at 0x31400 (table
//! 31-2: bit 0 DIS disables the BTB, bit 7 INVAL invalidates it), SHL1C_CFG at 0x3E000 (table
//! 33-2: cache enables, sizes, locks, invalidate and write-back) and SHDBG_SECI_ID at 0x300EB
//! (table 32-34: the SID of the current SEC interrupt; a write acknowledges it). CMMR_SYSCTL at
//! 0x30024 (table 30-8) is `Core::sysctl`, written in `plus_sys`. Other CMMRs read 0 and ignore
//! writes (reported).

/// CMMR_SYSCTL (PRM table 35-1; bits in `regs::sysctl` and `regs::sysctl_plus`).
pub const SYSCTL: u32 = 0x3_0024;

/// SHBTB_CFG (PRM table 31-2).
pub const SHBTB_CFG: u32 = 0x3_1400;
/// SHBTB_CFG.DIS.
pub const BTB_DIS: u32 = 1 << 0;
/// SHBTB_CFG.INVAL.
pub const BTB_INVAL: u32 = 1 << 7;
/// SHL1C_CFG (PRM table 33-2).
pub const SHL1C_CFG: u32 = 0x3_E000;
/// SHDBG_SECI_ID (PRM table 35-4 p. 35-7, table 32-34).
pub const SHDBG_SECI_ID: u32 = 0x3_00EB;
/// SHL1C_CFG.ICAEN; the DM cache's fields are 8 bits higher, the PM cache's 16.
pub const ICAEN: u32 = 1 << 0;
/// SHL1C_CFG.DMCAEN and the DMCASIZ field position.
pub const DMCAEN: u32 = 1 << 8;
pub const DMCASIZ_SHIFT: u32 = 9;
/// SHL1C_CFG.DMCAINV.
pub const DMCAINV: u32 = 1 << 14;
/// Field positions within one cache's byte of SHL1C_CFG (table 33-2: ICASIZ 2:1, ICALCK0 4,
/// ICALCK1 5, ICAINV 6; DMCAWB 15 is bit 7 of the DM byte).
pub const SIZ_SHIFT: u32 = 1;
pub const LCK0: u32 = 1 << 4;
pub const INV: u32 = 1 << 6;
pub const WB: u32 = 1 << 7;

// TRLC-LINKS: REQ-SIM-002
/// Whether `a` is a core MMR address (the CMMRs listed in PRM chapters 30-35 lie in
/// 0x30000-0x3FFFF).
pub fn is_cmmr(a: u32) -> bool {
    (0x3_0000..=0x3_FFFF).contains(&a)
}

/// Cycles of accesses outside L1. Every field but `cache_inval` is an estimate to calibrate on
/// silicon (#sp-l2-latency, #sp-dmc-latency).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MemTiming {
    /// ESTIMATE: an uncached L2 read (data or instruction): core cycles the instruction waits.
    pub l2_read: u32,
    /// ESTIMATE: an uncached L2 or DMC write (posted).
    pub l2_write: u32,
    /// ESTIMATE: a cache line fill (64 bytes) from L2, and a line write-back to L2.
    pub line_fill: u32,
    /// ESTIMATE: the core-to-DMC round trip through the system crossbar, core cycles, on top
    /// of the DDR3 timing of `plus::dmc`.
    pub dmc_fabric: u32,
    /// ESTIMATE: DCLK frequency in Hz (DS-2156x operating conditions: 300-667 MHz; the
    /// 2:1 CCLK:DCLK of a 1 GHz core).
    pub dclk_hz: u64,
    /// ESTIMATE: a system MMR read (SEC, DMC registers) and write (posted).
    pub mmr_read: u32,
    pub mmr_write: u32,
    /// MANUAL: a full I-cache or D-cache invalidation, "about 32 cycles" (PRM 8-12).
    pub cache_inval: u32,
    /// ESTIMATE: the DDR3 timing used while the DMC timing registers are unprogrammed (a
    /// DDR3-1066 part at the DCLK above).
    pub ddr_default: DdrTimes,
}

/// DDR3 timing parameters in DCLK cycles (the fields of DMC_TR0, DMC_TR1, DMC_MR and DMC_MR1,
/// HWR tables 9-40, 9-41, 9-14, 9-15).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DdrTimes {
    /// CAS latency (DMC_MR.CL with CL0).
    pub cl: u32,
    /// Additive latency (DMC_MR1.AL).
    pub al: u32,
    /// RAS to CAS delay (DMC_TR0.TRCD).
    pub trcd: u32,
    /// Precharge (DMC_TR0.TRP).
    pub trp: u32,
    /// Refresh interval (DMC_TR1.TREF) and refresh-to-command time (DMC_TR1.TRFC).
    pub tref: u32,
    pub trfc: u32,
}

impl Default for MemTiming {
    // TRLC-LINKS: REQ-SIM-107
    fn default() -> Self {
        MemTiming {
            l2_read: 20,
            l2_write: 4,
            line_fill: 40,
            dmc_fabric: 30,
            dclk_hz: 500_000_000,
            mmr_read: 20,
            mmr_write: 4,
            cache_inval: 32,
            ddr_default: DdrTimes {
                cl: 7,
                al: 0,
                trcd: 7,
                trp: 7,
                tref: 3900,
                trfc: 130,
            },
        }
    }
}
