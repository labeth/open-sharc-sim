// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! External port: EPCTL, AMI (AMICTL0-3, AMISTAT), DDR2 controller (DDR2CTL0-5, DDR2RRC,
//! DDR2STAT0/1, DLL, pads) and the two external port DMA channels. HWR chapter 4, A-20..A-60.
//!
//! External memory itself is plain storage owned by the board (behind the core's external
//! memory interface). This block models the controller registers, the DDR2 power-up sequence
//! (table 4-14) with its timing (HWR 4-86: 680 DDR2 cycles + 660 per assigned external bank for
//! calibration), and checks accesses ([`Adsp2146x::ext_access`]): DDR2 before power-up, with
//! the interface disabled (DDR2MSE), AMI banks without AMIEN (void access, HWR A-28).
//!
//! External port DMA: standard, circular (EBEP/ELEP), chained (6- or 8-word TCB, tables
//! 3-23/3-24) with direction on the fly (OFCEN, CPDR) and EIEP write back (WRBEN). One 32-bit
//! word moves per PCLK on DDR2 and internal-to-internal transfers (HWR 3-49 IOD1 bandwidth);
//! an AMI word takes 4 byte accesses of (WS + 1 + HC) external port clocks (8-bit bus with
//! 8-to-32 packing on the ADSP-2146x, A-28). Scatter/gather (TLEN: TCEP taps of ICEP words,
//! external address EIEP + TL[tap] + EMEP x word, 8- or 10-word TCB) and delay line (DLEN:
//! ICEP writes post-modified from EIEP, EIEP written back, then RCEP reads per tap from
//! EIEP + TL[tap] + RMEP x word into RIEP; 13-word TCB loaded in two halves), HWR 4-133..4-142,
//! open question 52.

use crate::dma::{self, DmaCh};
use crate::irq::src;
use crate::regs::{Blk, KEEP_RUN, RO};
use crate::{Adsp2146x, CoreLink, DmaWidth, Ev};
use sim_core::sched::EventId;
use sim_core::Ps;

// register ids
const EPCTL: u16 = 0;
const AMICTL0: u16 = 1; // ..4
const AMISTAT: u16 = 5;
const DDR2CTL0: u16 = 6; // ..11
const DDR2RRC: u16 = 12;
const DDR2STAT0: u16 = 13;
const DDR2STAT1: u16 = 14;
const DLL0STAT0: u16 = 15;
const DLL1STAT0: u16 = 16;
const DLL0CTL1: u16 = 17;
const DLL1CTL1: u16 = 18;
const NGLOB: usize = 19;
// per DMA channel (unit = channel)
const DMAC: u16 = 32;
const EIEP: u16 = 33;
const EMEP: u16 = 34;
const ECEP: u16 = 35;
const IIEP: u16 = 36;
const IMEP: u16 = 37;
const ICEP: u16 = 38;
const CPEP: u16 = 39;
const EBEP: u16 = 40;
const TPEP: u16 = 41;
const ELEP: u16 = 42;
const TCEP: u16 = 43;

// DMACx (table A-10)
const DEN: u32 = 1 << 0;
const TRAN: u32 = 1 << 1;
const CHEN: u32 = 1 << 2;
const DLEN: u32 = 1 << 3;
const CBEN: u32 = 1 << 4;
const DFLSH: u32 = 1 << 5;
const WRBEN: u32 = 1 << 7;
const OFCEN: u32 = 1 << 8;
const TLEN: u32 = 1 << 9;
const DMAS: u32 = 1 << 20;
const CHS: u32 = 1 << 21;
const DIRS: u32 = 1 << 25;

// DDR2CTL0 (table A-17)
const DIS_DDR2CTL: u32 = 1 << 0;
const DIS_DDR2CKE: u32 = 1 << 4;
const SH_DLL_DIS: u32 = 1 << 8;
const FEMR2: u32 = 1 << 12;
const FDLLCAL: u32 = 1 << 13;
const DDR2PSS: u32 = 1 << 15;
const DDR2WDTHX16: u32 = 1 << 16;
const FEMR3: u32 = 1 << 17;
const DDR2SRF: u32 = 1 << 18;
const FARF: u32 = 1 << 20;
const FPC: u32 = 1 << 21;
const FLMR: u32 = 1 << 22;
const FEMR: u32 = 1 << 23;
const SREF_EXIT: u32 = 1 << 25;
/// read optimisation; DDR2MODIFY is bits 31-28 (HWR 4-99, A-40)
const DDR2OPT: u32 = 1 << 27;
const RW1S: u32 =
    FEMR2 | FDLLCAL | DDR2PSS | FEMR3 | DDR2SRF | FARF | FPC | FLMR | FEMR | SREF_EXIT;
// DDR2STAT0 (table A-24)
const ST_CI: u32 = 1 << 0;
const ST_SRA: u32 = 1 << 1;
const ST_PUA: u32 = 1 << 2;
const ST_RS: u32 = 1 << 3;
const ST_MSE: u32 = 1 << 4;
const ST_PD: u32 = 1 << 6;
const ST_DLLCAL: u32 = 1 << 7;
const ST_DLLCALDONE: u32 = 1 << 8;
/// DLLxSTAT0.DLL_LOCKED (table A-28)
const DLL_LOCKED: u32 = 1 << 30;

/// Kind of memory behind an external bank.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum ExtBank {
    /// SDR SDRAM on ADSP-2137x, with 32-bit logical word addresses.
    /// SDR SDRAM bank n on the ADSP-21489 (DS-2148x table 7).
    Sdram(u8),
    /// DDR2 bank n (EPCTL.BnSD = 1), DS table 6 address map
    Ddr2(u8),
    /// AMI bank n (8-bit bus), DS table 4 address map
    Ami(u8),
}

/// AMI bank configuration as the board's memory model needs it (HWR A-27..A-29).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct AmiConfig {
    pub enabled: bool,
    /// 8-to-32 packing (PKDIS = 0)
    pub packing: bool,
    /// first byte is the most significant (MSWF)
    pub msb_first: bool,
    pub wait_states: u32,
}

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct EpDma {
    ch: usize,
    reg: [usize; 12],
    active: bool,
    /// direction of the running block: true = internal reads, external writes
    tran: bool,
    ev: Option<EventId>,
    mode: EpMode,
    /// scatter/gather and delay-line read: words per tap (ICEP / RCEP at block start) and the
    /// word index within the current tap
    blk: u32,
    j: u32,
    /// delay line: the address of the TCB's top word (IIEP), for the write back and the
    /// read-half load
    dl_top: u32,
}

#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum EpMode {
    #[default]
    Std,
    /// tap list (TLEN, HWR 4-133)
    Sg,
    /// delay line writes, then reads (DLEN, HWR 4-138..4-142)
    DlWrite,
    DlRead,
}

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct EpState {
    reg: [usize; NGLOB],
    dma: [EpDma; 2],
    ddr_ev: Option<EventId>,
    /// DLL reset in progress until (DLLxCTL1.RESETDLL), per DLL
    dll_reset_until: [Ps; 2],
    ddr: Ddr2Rows,
    /// Read optimisation changes reported so far (not in snapshots).
    #[cfg_attr(feature = "snapshot", serde(skip))]
    opt_reports: u8,
    /// End of the core hold of the last core DDR2 access (not in snapshots): an access
    /// starting exactly there is the next access of the same instruction.
    #[cfg_attr(feature = "snapshot", serde(skip))]
    core_hold_end: Ps,
}

/// DDR2 device state for access timing: the open row of each internal bank per external
/// bank, the refresh interval count last seen, the previous read and fetch addresses.
#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Ddr2Rows {
    open: [[Option<u32>; 8]; 4],
    refresh_k: u64,
    t0: Ps,
    last_read: Option<u32>,
    last_fetch: Option<u32>,
    /// End of the previous core read (data returned), for the back-to-back rule of read
    /// optimisation (HWR 4-101). Not in snapshots (keeps their format): after a restore the
    /// next read counts as interrupted.
    #[cfg_attr(feature = "snapshot", serde(skip))]
    last_read_end: Ps,
}

/// Kind of an external memory access, for its DDR2 cost.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum ExtKind {
    /// core data read
    Read,
    /// core data write (posted)
    Write,
    /// core instruction fetch (48-bit ISA word or VISA parcels)
    Fetch,
    /// DMA word (EP DMA or SPORT DMA over the external port)
    Dma,
}

/// First address of each external bank (DS table 6).
pub(crate) const BANK_BASE: [u32; 4] = [0x0020_0000, 0x0400_0000, 0x0800_0000, 0x0C00_0000];

/// DDR2 geometry and timing from the controller registers, in DDR2 clocks ([`Adsp2146x::ddr2_cost`]).
struct Ddr2Timing {
    /// DDR2 clock period
    ck: Ps,
    c0: u32,
    /// internal banks, columns and rows (16-bit units)
    nb: u32,
    cols: u32,
    rows: u32,
    trp: u64,
    trcd: u64,
    cl: u64,
    al: u64,
    rdiv: u64,
    trfc: u64,
    /// the access found its row open (set by [`Adsp2146x::ddr2_cost`] after the activation)
    row_open: bool,
}

// TRLC-LINKS: REQ-SIM-010
/// Whether a back-to-back read of `addr` after one of `prev` gets its data without a new burst:
/// DDR2OPT predicted it (`prev` + DDR2MODIFY, HWR 4-99) or it is the second 32-bit word of the
/// burst of four 16-bit units `prev` fetched (HWR 4-68, 4-152).
fn ddr2_read_continues(t: &Ddr2Timing, prev: u32, addr: u32) -> bool {
    let m = ((t.c0 >> 28) & 0xF).max(1);
    let predicted = t.c0 & DDR2OPT != 0 && prev.wrapping_add(m) == addr;
    let base = bank_of(addr).map_or(0, |b| BANK_BASE[b as usize]);
    let in_burst = prev.wrapping_add(1) == addr && addr.wrapping_sub(base) & 1 == 1;
    predicted || in_burst
}

// TRLC-LINKS: REQ-SIM-008
/// DS table 6 (DDR2) and table 4 (AMI) external address windows.
fn bank_of(addr: u32) -> Option<u8> {
    match addr {
        0x0020_0000..=0x03FF_FFFF => Some(0),
        0x0400_0000..=0x07FF_FFFF => Some(1),
        0x0800_0000..=0x0BFF_FFFF => Some(2),
        0x0C00_0000..=0x0FFF_FFFF => Some(3),
        _ => None,
    }
}

/// Global registers: id, address, name, reset value, write mask, flags (HWR app. B; masks
/// from tables A-9..A-30). The DDR2 controller keeps running through a running reset (HWR
/// table 24-1, 24-4).
const EP_GLOBAL: [(u16, u32, &str, u32, u32, u8); 19] = [
    (EPCTL, 0x1801, "EPCTL", 0xF0, 0x003F_F7FF, 0),
    (AMICTL0, 0x1804, "AMICTL0", 0, 0x003F_FFF9, 0),
    (AMICTL0 + 1, 0x1805, "AMICTL1", 0, 0x003F_FFF9, 0),
    (AMICTL0 + 2, 0x1806, "AMICTL2", 0, 0x003F_FFF9, 0),
    (AMICTL0 + 3, 0x1807, "AMICTL3", 0, 0x003F_FFF9, 0),
    (AMISTAT, 0x180A, "AMISTAT", 0x1, 0, RO),
    (
        DDR2CTL0,
        0x1812,
        "DDR2CTL0",
        0x1800_0018,
        0xFFFF_FFFF,
        KEEP_RUN,
    ),
    (
        DDR2CTL0 + 1,
        0x1813,
        "DDR2CTL1",
        0x9452_3466,
        0xFFFF_FFFF,
        KEEP_RUN,
    ),
    (
        DDR2CTL0 + 2,
        0x1814,
        "DDR2CTL2",
        0x422,
        0xFFFF_FFFF,
        KEEP_RUN,
    ),
    (
        DDR2CTL0 + 3,
        0x1815,
        "DDR2CTL3",
        0x4780,
        0xFFFF_FFFF,
        KEEP_RUN,
    ),
    (
        DDR2CTL0 + 4,
        0x1816,
        "DDR2CTL4",
        0x8000,
        0xFFFF_FFFF,
        KEEP_RUN,
    ),
    (
        DDR2CTL0 + 5,
        0x1817,
        "DDR2CTL5",
        0xC000,
        0xFFFF_FFFF,
        KEEP_RUN,
    ),
    (
        DDR2RRC,
        0x181D,
        "DDR2RRC",
        0x0280_0614,
        0xFFFF_FFFF,
        KEEP_RUN,
    ),
    (DDR2STAT0, 0x181E, "DDR2STAT0", 0x9, 0, KEEP_RUN),
    (DDR2STAT1, 0x1840, "DDR2STAT1", 0, 0, RO),
    (DLL0STAT0, 0x1853, "DLL0STAT0", 0, 0, RO),
    (DLL1STAT0, 0x1858, "DLL1STAT0", 0, 0, RO),
    (DLL0CTL1, 0x1851, "DLL0CTL1", 0, 0xE00, 0),
    (DLL1CTL1, 0x1856, "DLL1CTL1", 0, 0xE00, 0),
];

/// EP DMA parameter registers from EIEP, with their write masks.
const EP_DMA_NAMES: [&str; 10] = [
    "EIEP", "EMEP", "ECEP", "IIEP", "IMEP", "ICEP", "CPEP", "EBEP", "TPEP", "ELEP",
];
const EP_DMA_MASKS: [u32; 10] = [
    0x0FFF_FFFF,
    0x0FFF_FFFF,
    0,
    0x7FFFF,
    0xFFFF,
    0xFFFF,
    0x1F_FFFF,
    0x0FFF_FFFF,
    0x7FFFF,
    0x0FFF_FFFF,
];

// TRLC-LINKS: REQ-SIM-008
/// TCB layout per DMAC mode (ascending addresses from CP-(n-1) to CP, tables 3-23..3-27) and
/// its load time in cycles. Delay line: the write half (the TCB's top seven words) first; the
/// read half is loaded when the writes end (table 3-25, HWR 3-21).
fn epdma_tcb_ids(dm: u32) -> (&'static [u16], u64) {
    const DL: [u16; 7] = [ELEP, EBEP, EMEP, EIEP, ICEP, IMEP, IIEP];
    const TL_CB: [u16; 10] = [CPEP, ELEP, EBEP, TPEP, TCEP, EMEP, EIEP, ICEP, IMEP, IIEP];
    const TL: [u16; 8] = [CPEP, TPEP, TCEP, EMEP, EIEP, ICEP, IMEP, IIEP];
    const CB: [u16; 8] = [CPEP, ELEP, EBEP, EMEP, EIEP, ICEP, IMEP, IIEP];
    const STD: [u16; 6] = [CPEP, EMEP, EIEP, ICEP, IMEP, IIEP];
    let (tl, cb) = (dm & TLEN != 0, dm & CBEN != 0);
    if dm & DLEN != 0 {
        return (&DL, 40);
    }
    match (tl, cb) {
        (true, true) => (&TL_CB, 50),
        (true, false) => (&TL, 42),
        (false, true) => (&CB, 40),
        (false, false) => (&STD, 34),
    }
}

// TRLC-LINKS: REQ-SIM-008
/// The interrupt of EP DMA channel `c`.
fn ep_src(c: usize) -> u8 {
    if c == 0 {
        src::EPDM0
    } else {
        src::EPDM1
    }
}

// TRLC-LINKS: REQ-SIM-008
/// Standard or tap list mode of a block per DMAC.TLEN.
fn ep_block_mode(dm: u32) -> EpMode {
    if dm & TLEN != 0 {
        EpMode::Sg
    } else {
        EpMode::Std
    }
}

impl Adsp2146x {
    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn ep_init(&mut self) {
        self.ep.reg = self.ep_global_regs();
        for c in 0..2u32 {
            let r = self.ep_dma_regs(c);
            let ch = self.dma_new(DmaCh {
                ii: r[(IIEP - DMAC) as usize],
                im: r[(IMEP - DMAC) as usize],
                c: r[(ICEP - DMAC) as usize],
                cp: Some(r[(CPEP - DMAC) as usize]),
                tcb_cyc: 34,
                req: crate::arb::Req::new(crate::arb::grp::EP0 + c as u8, 0),
                ..Default::default()
            });
            self.ep.dma[c as usize] = EpDma {
                ch,
                reg: r,
                ..Default::default()
            };
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn ep_global_regs(&mut self) -> [usize; NGLOB] {
        let ext = self.spec().ext_mem;
        let has_ddr2 = matches!(ext.kind, sharc_chip::ExtMemKind::Ddr2);
        let mut g = [0usize; NGLOB];
        for (id, addr, name, rst, mut wm, mut fl) in EP_GLOBAL {
            if !has_ddr2 && id >= DDR2CTL0 {
                continue;
            }
            if (AMICTL0..=AMICTL0 + 3).contains(&id) {
                wm |= ext.ami_width_mask;
            }
            if ext.keep_epctl_on_run_reset && id == EPCTL {
                fl |= KEEP_RUN;
            }
            g[id as usize] = self.r.add((addr, name), (rst, wm, 0, fl), (Blk::Ep, id, 0));
        }
        g
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The registers of EP DMA channel `c`, indexed by id - DMAC.
    fn ep_dma_regs(&mut self, c: u32) -> [usize; 12] {
        let b = 0x1820 + 0x10 * c;
        let u = c as u8;
        let mut r = [0usize; 12];
        for (k, (n, &m)) in EP_DMA_NAMES.iter().zip(EP_DMA_MASKS.iter()).enumerate() {
            let id = EIEP + k as u16;
            let fl = if id == ECEP { RO } else { 0 };
            r[1 + k] = self.r.add(
                (b + k as u32, format!("{n}{c}")),
                (0, m, 0, fl),
                (Blk::Ep, id, u),
            );
        }
        r[11] = self.r.add(
            (b + 0xB, format!("TCEP{c}")),
            (0, 0xFFFF, 0, 0),
            (Blk::Ep, TCEP, u),
        );
        r[0] = self.r.add(
            (0x180B + c, format!("DMAC{c}")),
            (0, 0x13BF, 0, 0),
            (Blk::Ep, DMAC, u),
        );
        r
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn ep_epctl(&self) -> u32 {
        self.eg(EPCTL)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn eg(&self, id: u16) -> u32 {
        self.r.v(self.ep.reg[id as usize])
    }
    // TRLC-LINKS: REQ-SIM-008
    fn eg_set(&mut self, id: u16, v: u32) {
        self.r.set(self.ep.reg[id as usize], v)
    }
    // TRLC-LINKS: REQ-SIM-008
    fn ed(&self, c: usize, id: u16) -> u32 {
        self.r.v(self.ep.dma[c].reg[(id - DMAC) as usize])
    }
    // TRLC-LINKS: REQ-SIM-008
    fn ed_set(&mut self, c: usize, id: u16, v: u32) {
        let i = self.ep.dma[c].reg[(id - DMAC) as usize];
        self.r.set(i, v)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The memory type and bank of an external address, per EPCTL.BxSD and [`sharc_chip::ExtMemSpec`].
    pub fn ext_bank(&self, addr: u32) -> Option<ExtBank> {
        let b = bank_of(addr)?;
        let ext = self.spec().ext_mem;
        if addr & 0x03FF_FFFF >= ext.bank_window {
            return None;
        }
        if self.eg(EPCTL) >> b & 1 == 0 {
            return Some(ExtBank::Ami(b));
        }
        match ext.kind {
            sharc_chip::ExtMemKind::Ddr2 => Some(ExtBank::Ddr2(b)),
            sharc_chip::ExtMemKind::Sdram(_) => Some(ExtBank::Sdram(b)),
            sharc_chip::ExtMemKind::Dmc3 => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// AMI configuration of bank n.
    pub fn ami_config(&self, bank: u8) -> AmiConfig {
        let v = self.eg(AMICTL0 + (bank as u16 & 3));
        let ws = (v >> 6) & 0x1F;
        AmiConfig {
            enabled: v & 1 != 0,
            packing: v & (1 << 3) == 0,
            msb_first: v & (1 << 4) != 0,
            wait_states: if ws == 0 { 32 } else { ws },
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DDR2 controller ready for accesses (power-up sequence done, interface enabled).
    pub fn ddr2_ready(&self) -> bool {
        if !matches!(self.spec().ext_mem.kind, sharc_chip::ExtMemKind::Ddr2) {
            return false;
        }
        let st = self.eg(DDR2STAT0);
        st & (ST_RS | ST_PUA) == 0 && self.eg(DDR2CTL0) & DIS_DDR2CTL == 0
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The board calls this for each core or DMA access to external memory; returns false
    /// when the access would not reach a memory device (logged).
    pub fn ext_access(&mut self, addr: u32, write: bool, link: &mut dyn CoreLink) -> bool {
        self.now = link.now();
        let rw = if write { "write" } else { "read" };
        if self.pmctl1() & crate::sys::off::EP != 0 {
            self.unimpl("external memory access with PMCTL1.EPOFF set (no external port clock)");
            return false;
        }
        let bank = self.ext_bank(addr);
        if self.msen_blocks(bank, link.sysctl()) {
            return false;
        }
        match bank {
            None => {
                self.unimpl(format!(
                    "external {rw} at {addr:#010x}: outside the external banks (DS tables 4, 6)"
                ));
                false
            }
            Some(ExtBank::Ddr2(b)) => self.ddr2_access_ok(addr, b, rw),
            Some(ExtBank::Sdram(_)) => self.sdram_access(),
            Some(ExtBank::Ami(b)) => self.ami_access_ok(addr, b, rw),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// On parts where `SYSCTL.MSEN` (bit 20) multiplexes MS2/MS3, block banks 2 and 3 while clear.
    fn msen_blocks(&self, bank: Option<ExtBank>, sysctl: u32) -> bool {
        if !self.spec().ext_mem.msen_gates_ms23 || sysctl & (1 << 20) != 0 {
            return false;
        }
        matches!(bank, Some(ExtBank::Ami(2..=3) | ExtBank::Sdram(2..=3)))
    }

    // TRLC-LINKS: REQ-SIM-008
    fn ami_access_ok(&mut self, addr: u32, b: u8, rw: &str) -> bool {
        if !self.ami_config(b).enabled {
            // void access without bank select (HWR A-28)
            self.unimpl(format!(
                "AMI bank {b} {rw} at {addr:#010x} with AMIEN = 0: void access"
            ));
            return false;
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A DDR2 access reaches the memory unless the controller is disabled (sticky DDR2MSE,
    /// table A-24) or not powered up.
    fn ddr2_access_ok(&mut self, addr: u32, b: u8, rw: &str) -> bool {
        let ctl = self.eg(DDR2CTL0);
        let st = self.eg(DDR2STAT0);
        if ctl & DIS_DDR2CTL != 0 {
            self.eg_set(DDR2STAT0, st | ST_MSE);
            self.info(format!(
                "DDR2 {rw} at {addr:#010x} with DIS_DDR2CTL set: DDR2MSE"
            ));
            return false;
        }
        if st & (ST_RS | ST_PUA) != 0 {
            self.unimpl(format!(
                "DDR2 bank {b} {rw} at {addr:#010x} before the power-up sequence completed (data not valid on hardware)"
            ));
            return false;
        }
        if st & (ST_SRA | ST_PD) != 0 {
            self.unimpl(format!(
                "DDR2 {rw} at {addr:#010x} in self-refresh/power-down"
            ));
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DDR2 clock cycles to ps.
    fn ddr_ps(&self, n: u64) -> Ps {
        (n as u128 * sim_core::PS_PER_S as u128 / self.ep_clk_hz().max(1) as u128) as Ps
    }

    // TRLC-LINKS: REQ-SIM-008
    fn ddr2_banks(&self) -> u64 {
        (self.eg(EPCTL) & 0xF).count_ones() as u64
    }

    // TRLC-LINKS: REQ-SIM-008
    fn ddr2_ctl0_write(&mut self, i: usize, v: u32) {
        let old = self.r.v(i);
        // the RW1S bits, DDR2PSS included, clear on the next clock (HWR A-40); progress shows
        // in DDR2STAT0 (PUA/RS)
        self.r.set(i, v & !RW1S);
        self.ddr2_report_opt(old, v);
        if v & DDR2PSS != 0 {
            self.ddr2_power_up(v);
        }
        if v & FDLLCAL != 0 {
            self.ddr2_calibrate();
        }
        if v & DDR2SRF != 0 {
            let st = self.eg(DDR2STAT0);
            self.eg_set(DDR2STAT0, st | ST_SRA);
            self.info("DDR2 enters self-refresh");
        }
        if v & SREF_EXIT != 0 {
            let st = self.eg(DDR2STAT0);
            self.eg_set(DDR2STAT0, st & !ST_SRA);
            self.info("DDR2 self-refresh exit");
        }
        self.ddr2_report_forced(v);
        let st = self.eg(DDR2STAT0);
        let pd = self.r.v(i) & DIS_DDR2CKE != 0;
        self.eg_set(DDR2STAT0, if pd { st | ST_PD } else { st & !ST_PD });
    }

    // TRLC-LINKS: REQ-SIM-009
    /// Reports a change of the read optimisation settings (DDR2OPT, DDR2MODIFY: HWR 4-99,
    /// A-40), the first changes only.
    fn ddr2_report_opt(&mut self, old: u32, v: u32) {
        if (old ^ v) & (DDR2OPT | 0xF000_0000) == 0 || self.ep.opt_reports >= 8 {
            return;
        }
        self.ep.opt_reports += 1;
        let on = if v & DDR2OPT != 0 { "on" } else { "off" };
        self.info(format!(
            "DDR2 read optimisation {on} (DDR2MODIFY {})",
            v >> 28
        ));
    }

    // TRLC-LINKS: REQ-SIM-009
    /// Reports the forced commands of a DDR2CTL0 write (HWR A-43).
    fn ddr2_report_forced(&mut self, v: u32) {
        for (b, n) in [
            (FEMR2, "EMR2"),
            (FEMR3, "EMR3"),
            (FLMR, "MR"),
            (FEMR, "EMR1"),
            (FPC, "precharge all"),
            (FARF, "auto-refresh"),
        ] {
            if v & b != 0 {
                self.info(format!("DDR2 forced command: {n}"));
            }
        }
        if v & FARF != 0 && v & FPC == 0 {
            self.info("DDR2 FARF without FPC (HWR A-43: the DDR2 may crash)");
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Power-up sequence, HWR table 4-14 and 4-86.
    fn ddr2_power_up(&mut self, ctl: u32) {
        if ctl & DDR2WDTHX16 == 0 {
            self.info("DDR2PSS with DDR2WDTHx16 = 0 (reserved; HWR A-42: always set)");
        }
        if self.eg(DDR2RRC) & 0x3FFF == 0 {
            self.info("DDR2PSS with DDR2RRC.RDIV = 0 (HWR 4-83: not supported)");
        }
        if ctl & SH_DLL_DIS != 0 || self.eg(DDR2CTL0 + 3) & 1 != 0 {
            self.info(
                "DDR2PSS with controller or memory DLL disabled (not JEDEC compliant, HWR 4-72)",
            );
        }
        if self.ddr2_banks() == 0 {
            self.info("DDR2PSS with no external bank assigned to DDR2 in EPCTL");
        }
        let st = self.eg(DDR2STAT0);
        self.eg_set(DDR2STAT0, (st | ST_PUA) & !ST_CI);
        if let Some(e) = self.ep.ddr_ev.take() {
            self.sched.cancel(e);
        }
        let at = self.now + self.ddr_ps(680);
        self.ep.ddr_ev = Some(self.sched.at(at, Ev::Ddr2Init));
        let regs: Vec<String> = (0..6)
            .map(|k| format!("DDR2CTL{k} {:#010x}", self.eg(DDR2CTL0 + k)))
            .collect();
        let m = format!(
            "DDR2 power-up sequence started ({}; {}, DDR2RRC {:#010x})",
            self.clock_report(),
            regs.join(", "),
            self.eg(DDR2RRC)
        );
        self.info(m);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    fn ddr2_calibrate(&mut self) {
        let st = self.eg(DDR2STAT0);
        self.eg_set(DDR2STAT0, (st | ST_DLLCAL) & !ST_CI);
        if let Some(e) = self.ep.ddr_ev.take() {
            self.sched.cancel(e);
        }
        let at = self.now + self.ddr_ps(660 * self.ddr2_banks().max(1));
        self.ep.ddr_ev = Some(self.sched.at(at, Ev::Ddr2CalDone));
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn ddr2_init_done(&mut self) {
        // step 15: external bank calibration follows the initialization
        let st = self.eg(DDR2STAT0);
        self.eg_set(DDR2STAT0, st & !ST_PUA & !ST_RS);
        self.ep.ddr_ev = None;
        self.ddr2_calibrate();
    }

    /// Time an access to DDR2 holds the device, from `at`: the wait for a refresh in progress,
    /// the row activation (tRCD, plus tRP when another row is open in that internal bank), and
    /// the transfer. Data costs are calibrated to HWR tables 4-32, 4-34, 4-35 and 4-37 and
    /// the read-optimisation examples (Listings 4-8..4-13, HWR 4-149..4-152). Core reads, in
    /// DDR2 clocks from the read's issue to its data:
    /// - back to back (issued in the instruction right after the previous read's data
    ///   returned, nothing else on DDR2 in between, same row; "any cycle between consecutive
    ///   reads to a DDR2 address results in non-sequential reads", HWR 4-101): 1 when
    ///   DDR2OPT predicts it (previous address + DDR2MODIFY, Listing 4-8: 1070 clocks per 1024
    ///   reads) or when it is the second word of the BL = 4 burst the previous read fetched
    ///   (16-bit part: one burst holds two words, HWR 4-68, 4-152; Listing 4-11: 5655), else
    ///   CL + AL + 6 (Listing 4-13: 10249), + 1 with DDR2OPT on (the wrong prediction, Listing
    ///   4-10: 11269, HWR 4-152 "better by 1 DDR2CLK cycle");
    /// - interrupted (any cycle in between): CL + AL + 6.5, + 0.5 with DDR2OPT on (with the
    ///   one-cycle NOP of Listings 4-12 and 4-9: 11272 and 11794 clocks per 1024).
    ///
    /// A posted write or a DMA word takes 1, a non-sequential instruction fetch CL + AL + 8 (11
    /// at CL = 3), a sequential one 1.5; any of them breaks a read sequence. Rows are mapped
    /// per DDR2ADDRMODE (4-92, 4-93) on 16-bit units. Refresh: every RDIV DDR2 clocks from the
    /// end of power-up, tRFC long, closing all rows (4-81, A-52). Open question 57.
    // TRLC-LINKS: REQ-SIM-010, REQ-SIM-011
    pub(crate) fn ddr2_cost(&mut self, addr: u32, kind: ExtKind, at: Ps) -> Ps {
        let Some(b) = bank_of(addr) else {
            return 0;
        };
        let mut t = self.ddr2_timing();
        let wait = self.ddr2_refresh_wait(at, &t);
        let act = self.ddr2_activate(b, addr, &t);
        t.row_open = act == 0;
        let half = match kind {
            ExtKind::Write | ExtKind::Dma => {
                self.ep.ddr.last_read = None;
                2
            }
            ExtKind::Read => {
                let half = self.ddr2_read_halves(addr, at, &t);
                self.ep.ddr.last_read_end = at + wait + act * t.ck + half * t.ck / 2;
                half
            }
            ExtKind::Fetch => self.ddr2_fetch_halves(addr, &t),
        };
        wait + act * t.ck + half * t.ck / 2
    }

    // TRLC-LINKS: REQ-SIM-010
    /// The DDR2 geometry and timing fields of DDR2CTL0-3 and DDR2RRC (tables A-17..A-23).
    fn ddr2_timing(&self) -> Ddr2Timing {
        let c0 = self.eg(DDR2CTL0);
        let c1 = self.eg(DDR2CTL0 + 1);
        let rrc = self.eg(DDR2RRC);
        let nb: u32 = if (c0 >> 2) & 3 == 1 { 4 } else { 8 };
        Ddr2Timing {
            ck: (sim_core::PS_PER_S / self.ep_clk_hz().max(1)).max(1),
            c0,
            nb,
            cols: 256 << ((c0 >> 5) & 7).min(4),
            rows: 1 << (8 + ((c0 >> 9) & 7)),
            // tRP + 1 clock for 8-bank parts (A-44)
            trp: ((c1 >> 5) & 0xF) as u64 + u64::from(nb == 8),
            trcd: ((c1 >> 12) & 0xF) as u64,
            cl: ((self.eg(DDR2CTL0 + 2) >> 4) & 7) as u64,
            al: ((self.eg(DDR2CTL0 + 3) >> 3) & 7) as u64,
            rdiv: (rrc & 0x3FFF) as u64,
            trfc: ((rrc >> 21) & 0xFF) as u64,
            row_open: false,
        }
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Wait for a refresh in progress at `at`: every RDIV clocks from the end of power-up, tRFC
    /// long; a new refresh interval closes all rows (4-81, A-52).
    fn ddr2_refresh_wait(&mut self, at: Ps, t: &Ddr2Timing) -> Ps {
        // DDR2CTL0 bit 19: refresh off
        if t.rdiv == 0 || t.c0 & (1 << 19) != 0 || at < self.ep.ddr.t0 {
            return 0;
        }
        let per = t.rdiv * t.ck;
        let k = (at - self.ep.ddr.t0) / per;
        if k != self.ep.ddr.refresh_k {
            self.ep.ddr.refresh_k = k;
            self.ep.ddr.open = [[None; 8]; 4];
        }
        let busy_end = self.ep.ddr.t0 + k * per + t.trfc * t.ck;
        if k > 0 && at < busy_end {
            busy_end - at
        } else {
            0
        }
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Opens the row of `addr` in its internal bank (rows mapped per DDR2ADDRMODE on 16-bit
    /// units, 4-92, 4-93); returns the activation clocks: 0 on the open row, tRCD on a closed
    /// bank, tRP + tRCD on another open row.
    fn ddr2_activate(&mut self, b: u8, addr: u32, t: &Ddr2Timing) -> u64 {
        let u = addr.wrapping_sub(BANK_BASE[b as usize]).wrapping_mul(2);
        let (ib, row) = if t.c0 & (1 << 14) == 0 {
            ((u / t.cols) % t.nb, u / (t.cols * t.nb))
        } else {
            ((u / (t.cols * t.rows)) % t.nb, (u / t.cols) % t.rows)
        };
        let slot = &mut self.ep.ddr.open[b as usize][ib as usize];
        let act = match *slot {
            Some(r) if r == row => 0,
            Some(_) => t.trp + t.trcd,
            None => t.trcd,
        };
        *slot = Some(row);
        act
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Half DDR2 clocks of a core read (see [`Self::ddr2_cost`]).
    fn ddr2_read_halves(&mut self, addr: u32, at: Ps, t: &Ddr2Timing) -> u64 {
        let opt = t.c0 & DDR2OPT != 0;
        let prev = self.ep.ddr.last_read.replace(addr);
        // the core issues the next read one CCLK after the stalled instruction ends; an
        // instruction in between (a NOP) puts it a cycle later (HWR 4-101)
        let b2b = prev.is_some() && at < self.ep.ddr.last_read_end + self.cclk_ps(1);
        let nonseq = 2 * (t.cl + t.al + 6);
        if !b2b {
            return nonseq + 1 + u64::from(opt);
        }
        if t.row_open && prev.is_some_and(|l| ddr2_read_continues(t, l, addr)) {
            return 2;
        }
        nonseq + 2 * u64::from(opt)
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Half DDR2 clocks of an instruction fetch. ISA fetches step by one 48-bit word (3 units,
    /// 1.5 clocks: table 4-37 "2 instructions per 3 cycles"); VISA fetches (0x600000 and up, DS
    /// table 5) step by the previous instruction's 1-3 parcels, half a clock each; otherwise
    /// CL + AL + 8. A fetch breaks a read sequence.
    fn ddr2_fetch_halves(&mut self, addr: u32, t: &Ddr2Timing) -> u64 {
        let visa = addr >= 0x60_0000;
        let step = self.ep.ddr.last_fetch.map(|l| addr.wrapping_sub(l));
        self.ep.ddr.last_fetch = Some(addr);
        self.ep.ddr.last_read = None;
        match step {
            Some(1) if t.row_open && !visa => 3,
            Some(d @ 1..=3) if t.row_open && visa => d as u64,
            _ => 2 * (t.cl + t.al + 8),
        }
    }

    // TRLC-LINKS: REQ-SIM-010
    /// How much of a core DDR2 access at `at` (core hold `hold`, access time `c`)
    /// overlaps the issuing instruction's own cycle, which the core charges besides the hold:
    /// one CCLK, rounded up so that the core's rounding of the rest to whole cycles does not
    /// add one (`CoreSide::take_mem_stalls`), once per instruction. With it one instruction per
    /// access takes what the HWR measures: 1 DDR2 clock (2 CCLK at 2:1) per sequential read
    /// (Listing 4-8: 1070 clocks per 1024; Listing 4-4: 2088 core cycles) and per write (table
    /// 4-35: 793 MB/s at 400 MHz), 1.5 clocks per sequential ISA fetch and CL + 8 per
    /// non-sequential one (table 4-37: "2 instructions per 3 cycles", "1 instruction per 11
    /// cycles" at CL 3; available at 11, 12, 14, 15, ...). The core issues the further
    /// accesses of an instruction (a data access after a DDR2 fetch, the second move of a dual
    /// move) where the previous one's hold ended: they get no second overlap.
    pub(crate) fn ddr2_core_overlap(&mut self, at: Ps, hold: Ps, c: Ps) -> Ps {
        let ov = if at == self.ep.core_hold_end {
            0
        } else {
            sim_core::PS_PER_S.div_ceil(self.cclk_hz().max(1)).min(c)
        };
        self.ep.core_hold_end = at + hold - ov;
        ov
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// Worst-case DDR2 clocks from the current DDR2CTL1-3/DDR2RRC settings, as
    /// [`Self::ddr2_cost`] counts them: (row activation on a conflict, longest access = a
    /// non-sequential fetch, one DMA word, refresh tRFC).
    pub(crate) fn ddr2_worst_clocks(&self) -> (u64, u64, u64, u64) {
        let t = self.ddr2_timing();
        (t.trp + t.trcd, t.cl + t.al + 8, 1, t.trfc)
    }

    /// Start of the DDR2 refresh intervals (end of power-up).
    #[cfg(test)]
    pub(crate) fn ddr2_refresh_origin(&self) -> Ps {
        self.ep.ddr.t0
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn ddr2_cal_done(&mut self) {
        self.ep.ddr = Ddr2Rows {
            t0: self.now,
            ..Default::default()
        };
        let st = self.eg(DDR2STAT0);
        self.eg_set(DDR2STAT0, (st & !ST_DLLCAL) | ST_DLLCALDONE | ST_CI);
        self.ep.ddr_ev = None;
        self.info("DDR2 ready (power-up and external bank calibration done)");
    }

    // ---- external port DMA ----

    // TRLC-LINKS: REQ-SIM-008
    fn epdma_tcb_layout(&mut self, c: usize) {
        let (ids, cyc) = epdma_tcb_ids(self.ed(c, DMAC));
        let tcb = ids
            .iter()
            .map(|&id| self.ep.dma[c].reg[(id - DMAC) as usize])
            .collect();
        let ch = self.ep.dma[c].ch;
        self.dma[ch].tcb = tcb;
        self.dma[ch].tcb_cyc = cyc;
    }

    // TRLC-LINKS: REQ-SIM-008
    fn epdma_dir_from(&self, c: usize, cp: u32) -> bool {
        let dm = self.ed(c, DMAC);
        if dm & CHEN != 0 && dm & OFCEN != 0 {
            cp >> 20 & 1 != 0 // CPDR (table 3-13)
        } else {
            dm & TRAN != 0
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn epdma_start(&mut self, c: usize, link: &mut dyn CoreLink) {
        let dm = self.ed(c, DMAC);
        if dm & DEN == 0 || self.ep.dma[c].active {
            return;
        }
        if dm & DLEN != 0 && dm & CHEN == 0 {
            self.info(format!(
                "external port DMA {c}: delay-line DMA runs only chained (HWR 4-138); waiting"
            ));
            return;
        }
        if !self.epdma_first_block(c, dm, link) {
            return;
        }
        let ch = self.ep.dma[c].ch;
        let ic = self.ed(c, ICEP);
        self.ed_set(c, ECEP, ic);
        self.ep.dma[c].active = true;
        self.epdma_skip_empty_taps(c);
        self.dma[ch].active = true;
        let at = self.dma[ch].busy_until.max(self.now);
        self.epdma_sched(c, at);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Sets up the first block: chained, from the TCB at CPEP (false: waits for a chain
    /// pointer write, HWR 3-34); otherwise from the registers.
    fn epdma_first_block(&mut self, c: usize, dm: u32, link: &mut dyn CoreLink) -> bool {
        let ch = self.ep.dma[c].ch;
        if dm & CHEN != 0 {
            let cp = self.ed(c, CPEP);
            if cp & 0x7FFFF == 0 {
                return false;
            }
            self.epdma_load(c, cp, link);
            self.dma[ch].chen = true;
            return true;
        }
        self.ep.dma[c].mode = ep_block_mode(dm);
        self.ep.dma[c].blk = self.ed(c, ICEP);
        self.ep.dma[c].j = 0;
        self.ep.dma[c].tran = dm & TRAN != 0;
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Loads the TCB at chain pointer `cp` and sets the mode of the new block.
    fn epdma_load(&mut self, c: usize, cp: u32, link: &mut dyn CoreLink) {
        let ch = self.ep.dma[c].ch;
        let dm = self.ed(c, DMAC);
        self.epdma_tcb_layout(c);
        self.dma_load_tcb(ch, link);
        let dir = self.epdma_dir_from(c, cp);
        let d = &mut self.ep.dma[c];
        d.j = 0;
        if dm & DLEN != 0 {
            d.mode = EpMode::DlWrite;
            d.tran = true; // writes to the delay line come first
            d.dl_top = 0x80000 | (cp & 0x7FFFF);
        } else {
            d.mode = ep_block_mode(dm);
            d.tran = dir;
        }
        self.ep.dma[c].blk = self.ed(c, ICEP);
        let ic = self.ed(c, ICEP);
        self.ed_set(c, ECEP, ic);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Tap list modes: the external address of the next word, pre-modified from the tap's
    /// offset (27-bit signed, HWR 4-133/4-141) and circular buffered with CBEN.
    fn epdma_tap_addr(&mut self, c: usize, link: &mut dyn CoreLink) -> u32 {
        let tl = self.mem_rd32(0x80000 | (self.ed(c, TPEP) & 0x7FFFF), link);
        let off = ((tl << 5) as i32) >> 5;
        let m = ((self.ed(c, EMEP) << 4) as i32) >> 4;
        let j = self.ep.dma[c].j as i64;
        let a = self.ed(c, EIEP) as i64 + off as i64 + m as i64 * j;
        let a = if self.ed(c, DMAC) & CBEN != 0 {
            let base = self.ed(c, EBEP) as i64;
            let len = self.ed(c, ELEP).max(1) as i64;
            base + (a - base).rem_euclid(len)
        } else {
            a
        };
        a as u32 & 0x0FFF_FFFF
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Tap list modes: a tap whose block is done moves on to the next tap.
    fn epdma_skip_empty_taps(&mut self, c: usize) {
        let m = self.ep.dma[c].mode;
        if m != EpMode::Sg && m != EpMode::DlRead {
            return;
        }
        while self.ed(c, ICEP) == 0 && self.ed(c, TCEP) > 1 {
            let t = self.ed(c, TCEP) - 1;
            self.ed_set(c, TCEP, t);
            let tp = self.ed(c, TPEP);
            self.ed_set(c, TPEP, (tp + 1) & 0x7FFFF);
            let b = self.ep.dma[c].blk;
            self.ed_set(c, ICEP, b);
            self.ed_set(c, ECEP, b);
            self.ep.dma[c].j = 0;
            if b == 0 {
                break;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Delay line: the writes are done. EIEP goes back to its TCB slot (WRBEN hardwired, HWR
    /// 4-139), then the read half of the TCB is loaded: CPEP, TPEP, TCEP, RMEP, RCEP, RIEP,
    /// with RMEP/RCEP/RIEP aliased onto EMEP/ICEP/IIEP (table 4-26, table 3-25).
    fn epdma_dl_reads(&mut self, c: usize, link: &mut dyn CoreLink) {
        let top = self.ep.dma[c].dl_top;
        let e = self.ed(c, EIEP);
        self.mem_wr32(top - 3, e, link);
        let ids = [CPEP, TPEP, TCEP, EMEP, ICEP, IIEP];
        for (k, &id) in ids.iter().enumerate() {
            let v = self.mem_rd32(top - 12 + k as u32, link);
            self.ed_set(c, id, v);
        }
        let ch = self.ep.dma[c].ch;
        let cost = self.cclk_ps(34);
        let req = self.dma[ch].req;
        let busy = self.arb_xfer((req, top - 12, false), (self.now, Some(cost)), link);
        self.dma[ch].busy_until = busy;
        let d = &mut self.ep.dma[c];
        d.mode = EpMode::DlRead;
        d.tran = false;
        d.j = 0;
        self.ep.dma[c].blk = self.ed(c, ICEP);
        let ic = self.ed(c, ICEP);
        self.ed_set(c, ECEP, ic);
        self.epdma_skip_empty_taps(c);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn epdma_sched(&mut self, c: usize, at: Ps) {
        if let Some(e) = self.ep.dma[c].ev.take() {
            self.sched.cancel(e);
        }
        self.ep.dma[c].ev = Some(self.sched.at(at, Ev::EpDma(c as u8)));
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Time an access of `kind` to external `addr` takes: DDR2 per [`Self::ddr2_cost`], AMI
    /// per the bank's wait states.
    pub(crate) fn ext_access_ps(&mut self, addr: u32, kind: ExtKind, at: Ps) -> Ps {
        match self.ext_bank(addr) {
            Some(ExtBank::Ddr2(_)) => self.ddr2_cost(addr, kind, at),
            _ => self.ext_word_ps(addr),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Time of one 32-bit word to/from an address.
    pub(crate) fn ext_word_ps(&self, ext: u32) -> Ps {
        match self.ext_bank(ext) {
            Some(ExtBank::Sdram(_)) => self.sdram_word_ps(),
            Some(ExtBank::Ami(b)) => {
                let cfg = self.ami_config(b);
                let ctl = self.eg(AMICTL0 + b as u16);
                let hc = (ctl >> 11) & 7;
                let bw = if self.spec().ext_mem.ami_width_mask != 0 {
                    (ctl >> 1) & 3
                } else {
                    0
                };
                let n = if cfg.packing { 4 >> bw.min(2) } else { 1 };
                (n as u128 * (cfg.wait_states + 1 + hc) as u128 * sim_core::PS_PER_S as u128
                    / self.ep_clk_hz().max(1) as u128) as Ps
            }
            _ => self.pclk_ps(1),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Moves up to 16 words, then reschedules itself.
    pub(crate) fn epdma_step(&mut self, c: usize, link: &mut dyn CoreLink) {
        self.ep.dma[c].ev = None;
        let ch = self.ep.dma[c].ch;
        let mut t = self.now;
        for _ in 0..16 {
            if !self.ep.dma[c].active {
                return;
            }
            if self.ed(c, ICEP) != 0 {
                t = self.epdma_word(c, t, link);
                continue;
            }
            if t > self.now {
                break; // the block ends when its last word has been moved
            }
            if !self.epdma_count_done(c, link) {
                return;
            }
            t = t.max(self.dma[ch].busy_until);
            break;
        }
        self.epdma_sched(c, t);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The block's count is done: the delay line goes on with its reads, other blocks end;
    /// false when the DMA finished.
    fn epdma_count_done(&mut self, c: usize, link: &mut dyn CoreLink) -> bool {
        if self.ep.dma[c].mode == EpMode::DlWrite {
            self.epdma_dl_reads(c, link);
            return true;
        }
        self.epdma_block_end(c, link)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// One word, its bus time from `t`; returns when it completes.
    fn epdma_word(&mut self, c: usize, t: Ps, link: &mut dyn CoreLink) -> Ps {
        let ch = self.ep.dma[c].ch;
        let mode = self.ep.dma[c].mode;
        let tap = matches!(mode, EpMode::Sg | EpMode::DlRead);
        let ia = 0x80000 | (self.ed(c, IIEP) & 0x7FFFF);
        let ea = if tap {
            self.epdma_tap_addr(c, link)
        } else {
            self.ed(c, EIEP)
        };
        self.epdma_move(c, (ia, ea), link);
        // internal side on IOD1, external side on the external port bus (HWR 3-41..3-43)
        let req = self.dma[ch].req;
        let tran = self.ep.dma[c].tran;
        let ti = self.arb_xfer((req, ia, !tran), (t, None), link);
        let t = if ea >= 0x20_0000 {
            ti.max(self.arb_xfer((req, ea, tran), (t, None), link))
        } else {
            ti
        };
        self.epdma_advance(c, ea, tap);
        t
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Moves the word between internal `ia` and external `ea` in the block's direction.
    fn epdma_move(&mut self, c: usize, (ia, ea): (u32, u32), link: &mut dyn CoreLink) {
        let ch = self.ep.dma[c].ch;
        let tran = self.ep.dma[c].tran;
        let (from, to) = if tran { (ia, ea) } else { (ea, ia) };
        if ea >= 0x20_0000
            && !self.ext_access(ea, tran, link)
            && self.spec().ext_mem.abort_dma_on_disabled_ext
        {
            return;
        }
        let v = link.dma_read(from, DmaWidth::W32).unwrap_or_else(|| {
            self.info(format!("EP DMA {c} read of unmapped {from:#010x}"));
            0
        });
        self.trace_mem(ch, from, (v, false));
        if !link.dma_write(to, DmaWidth::W32, v) {
            self.info(format!("EP DMA {c} write of unmapped {to:#010x}"));
        }
        self.trace_mem(ch, to, (v, true));
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Post-modify; circular on the external side (HWR 4-129). Tap list modes use
    /// pre-modify addressing: EIEP stays (HWR 4-134, 4-142).
    fn epdma_advance(&mut self, c: usize, ea: u32, tap: bool) {
        let dm = self.ed(c, DMAC);
        let im = (self.ed(c, IMEP) & 0xFFFF) as i16 as i32;
        let ii = self.ed(c, IIEP);
        self.ed_set(c, IIEP, (ii as i32).wrapping_add(im) as u32 & 0x7FFFF);
        if tap {
            self.ep.dma[c].j += 1;
            self.epdma_count_down(c);
            self.epdma_skip_empty_taps(c);
            return;
        }
        let em = self.ed(c, EMEP) as i32;
        let mut ne = (ea as i32).wrapping_add((em << 4) >> 4) as u32 & 0x0FFF_FFFF;
        if dm & CBEN != 0 {
            let base = self.ed(c, EBEP);
            let len = self.ed(c, ELEP).max(1);
            let off = (ne as i64 - base as i64).rem_euclid(len as i64) as u32;
            ne = base + off;
        }
        self.ed_set(c, EIEP, ne);
        self.epdma_count_down(c);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn epdma_count_down(&mut self, c: usize) {
        let ic = self.ed(c, ICEP).wrapping_sub(1) & 0xFFFF;
        self.ed_set(c, ICEP, ic);
        self.ed_set(c, ECEP, ic);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// End of a block: chain or finish. Returns true if a new block was loaded.
    fn epdma_block_end(&mut self, c: usize, link: &mut dyn CoreLink) -> bool {
        let ch = self.ep.dma[c].ch;
        let dm = self.ed(c, DMAC);
        if dm & CHEN != 0 && self.epdma_chain_next(c, dm, link) {
            return true;
        }
        self.ep.dma[c].active = false;
        self.dma[ch].active = false;
        self.irq_pulse(ep_src(c), link);
        let _ = dma::ALL_DONE;
        false
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Chained: the next TCB, if any, is loaded (interrupting first with PCI); with WRBEN the
    /// external index is written back into the next TCB's EIEP slot (HWR 4-132; open
    /// question 25).
    fn epdma_chain_next(&mut self, c: usize, dm: u32, link: &mut dyn CoreLink) -> bool {
        let cp = self.ed(c, CPEP);
        let next = cp & 0x7FFFF;
        let write_back = dm & WRBEN != 0 && dm & (TLEN | DLEN) == 0;
        if next != 0 && write_back {
            let slot = 0x80000 | (next - 3);
            let e = self.ed(c, EIEP);
            self.mem_wr32(slot, e, link);
        }
        if next == 0 {
            return false;
        }
        if cp >> 19 & 1 != 0 {
            self.irq_pulse(ep_src(c), link);
        }
        self.epdma_load(c, cp, link);
        self.epdma_skip_empty_taps(c);
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn ep_read(&mut self, i: usize) -> Option<u32> {
        let id = self.r.regs[i].id;
        let c = self.r.regs[i].unit as usize;
        match id {
            DMAC => Some(self.epdma_ctl_read(i, c)),
            ECEP => Some(self.ed(c, ICEP)),
            DLL0STAT0 | DLL1STAT0 => {
                // the DLL locks by itself after reset (table A-28)
                let k = (id - DLL0STAT0) as usize;
                Some(if self.now >= self.ep.dll_reset_until[k] {
                    DLL_LOCKED
                } else {
                    0
                })
            }
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DMACx with its status: DMA active, direction, chain loading.
    fn epdma_ctl_read(&self, i: usize, c: usize) -> u32 {
        let mut v = self.r.v(i) & 0x13BF;
        let ch = self.ep.dma[c].ch;
        let dir = if self.ep.dma[c].active {
            v |= DMAS;
            self.ep.dma[c].tran
        } else {
            v & TRAN != 0
        };
        if dir {
            v |= DIRS;
        }
        if self.now < self.dma[ch].busy_until {
            v |= CHS;
        }
        v
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn ep_write(&mut self, i: usize, v: u32, link: &mut dyn CoreLink) -> bool {
        let id = self.r.regs[i].id;
        let c = self.r.regs[i].unit as usize;
        match id {
            DDR2CTL0 | DDR2STAT0 | DLL0CTL1 | DLL1CTL1 => self.ddr2_reg_write((i, id), v),
            AMICTL0..=4 => self.amictl_write(i, v),
            DMAC => self.epdma_ctl_write((i, c), v, link),
            CPEP => {
                self.r.store(i, v);
                self.epdma_cp_written(c, link);
            }
            ICEP => {
                self.r.store(i, v);
                let ic = self.r.v(i);
                self.ed_set(c, ECEP, ic);
            }
            _ => return false,
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    /// AMICTLx: FLSH self-clearing; the widths outside `ami_width_mask` are reserved.
    fn amictl_write(&mut self, i: usize, v: u32) {
        self.r.store(i, v & !(1 << 17));
        let widths = self.spec().ext_mem.ami_width_mask;
        if v & 6 & !widths != 0 {
            let most = if widths == 0 { 8 } else { 16 };
            self.info(format!(
                "AMICTL.BW = {}: reserved on {} (bus of at most {most} bits)",
                (v >> 1) & 3,
                self.spec().part_name
            ));
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A chain pointer write starts an enabled, chained, idle channel.
    fn epdma_cp_written(&mut self, c: usize, link: &mut dyn CoreLink) {
        let chained = self.ed(c, DMAC) & (DEN | CHEN) == DEN | CHEN;
        if chained && !self.ep.dma[c].active {
            self.epdma_start(c, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DDR2CTL0, DDR2STAT0 (DDR2MSE: write 0 to clear, table A-24; all other bits RO) and the
    /// DLL control registers (a DLL reset takes at least 9 core cycles, HWR A-55).
    fn ddr2_reg_write(&mut self, (i, id): (usize, u16), v: u32) {
        match id {
            DDR2CTL0 => self.ddr2_ctl0_write(i, v),
            DDR2STAT0 => {
                if v & ST_MSE == 0 {
                    self.r.clr(i, ST_MSE);
                }
            }
            _ => {
                self.r.store(i, v);
                if v & (1 << 9) != 0 {
                    let k = (id - DLL0CTL1) as usize;
                    self.ep.dll_reset_until[k] = self.now + self.cclk_ps(9);
                }
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DMACx: DFLSH self-clearing; clearing DEN stops the channel, DEN starts it.
    fn epdma_ctl_write(&mut self, (i, c): (usize, usize), v: u32, link: &mut dyn CoreLink) {
        let old = self.r.v(i);
        self.r.store(i, v & !DFLSH);
        if v & DEN == 0 && old & DEN != 0 {
            if self.ep.dma[c].active {
                self.info(format!("external port DMA {c} disabled while active"));
            }
            self.ep.dma[c].active = false;
            let ch = self.ep.dma[c].ch;
            self.dma[ch].active = false;
            if let Some(e) = self.ep.dma[c].ev.take() {
                self.sched.cancel(e);
            }
        }
        if v & DEN != 0 {
            self.epdma_start(c, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn ep_reset(&mut self) {
        for c in 0..2 {
            self.ep.dma[c].active = false;
            self.ep.dma[c].ev = None;
        }
        self.ep.ddr_ev = None;
        self.ep.dll_reset_until = [0; 2];
    }
}

#[cfg(test)]
mod tests_2137x {
    use super::ExtBank;
    use crate::tests::T;
    use crate::{Chip, Config, ResetKind};

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn sdram_21371_startup_and_ami_width() {
        let mut t = T::for_chip(
            Chip::Adsp21371,
            Config {
                boot_cfg: 3,
                ..Default::default()
            },
        );
        assert_eq!((t.rn("SDCTL"), t.rn("SDRRC"), t.rn("SDSTAT")), (0, 0, 0));
        t.wn("SDRRC", 0x307f7);
        assert_eq!(t.rn("SDRRC"), 0x307f7);
        // Synthetic x16 SDRAM geometry (2137x HWR A-27): CL3, x16, 9 col / 12 row, timings 7/3/2/3.
        let ctl = 3
            | (1 << 16)
            | (1 << 30)
            | (1 << 12)
            | (4 << 27)
            | (7 << 4)
            | (3 << 8)
            | (2 << 17)
            | (3 << 24)
            | (1 << 3);
        t.wn("SDCTL", ctl | (1 << 14));
        assert_eq!(t.rn("SDCTL"), ctl);
        t.wn("EPCTL", 0xf3);
        assert_eq!(
            (
                t.p.ext_bank(0x0400_0000),
                t.p.ext_bank(0x0500_0000),
                t.p.ddr2_ready(),
            ),
            (Some(ExtBank::Sdram(1)), None, false)
        );
        assert!(t.p.ext_access(0x0400_0000, true, &mut t.c));
        assert_eq!((t.rn("SDSTAT"), t.p.sdram_ready()), (8, true));
        t.wn("SDCTL", ctl | (1 << 15));
        assert_eq!(t.rn("SDSTAT"), 10);
        assert!(t.p.ext_access(0x0400_0001, false, &mut t.c));
        assert_eq!(t.rn("SDSTAT"), 8);
        t.wn("SDCTL", ctl | 4);
        assert!(!t.p.ext_access(0x0400_0000, false, &mut t.c));
        t.wn("SDCTL", ctl);
        t.reset(ResetKind::Running);
        assert_eq!((t.rn("SDCTL"), t.rn("SDSTAT")), (ctl, 8));
        t.reset(ResetKind::Soft);
        assert_eq!(t.rn("SDSTAT"), 0);
        check_ami_width_21371(&mut t);
    }

    fn check_ami_width_21371(t: &mut T) {
        t.wn("EPCTL", 0xf0);
        t.wn("AMICTL1", 1 | 2 | (23 << 6));
        assert_eq!(t.rn("AMICTL1"), 1 | 2 | (23 << 6));
        assert_eq!(t.p.ext_word_ps(0x0400_0000), t.p.pclk_ps(48));
        t.wn("AMICTL1", 1 | 4 | (23 << 6));
        assert_eq!(t.p.ext_word_ps(0x0400_0000), t.p.pclk_ps(24));
    }
}
