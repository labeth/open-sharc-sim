// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! On-chip peripherals of the ADSP-21469 and ADSP-21489 SHARC, everything in the
//! peripheral IOP space 0x00000-0x2FFFF.
//!
//! Sources: ADSP-214xx SHARC Processor Hardware Reference rev 1.1 (cited `HWR p-n`, 2146x
//! and 2148x variants), ADSP-21467/21469 data sheet rev B (`DS`), ADSP-2148x data sheet
//! rev I (21489), SHARC Processor Programming
//! Reference rev 2.4 (`PGR`), loader manual. Ambiguities: `docs/open-questions.md`, section
//! `adsp2146x`.
//!
//! # Structure
//!
//! [`Adsp2146x`] owns all peripheral state. The SHARC core calls [`Adsp2146x::iop_read`] /
//! [`Adsp2146x::iop_write`] for IOP addresses below 0x30000 and [`Adsp2146x::run_until`]
//! whenever its time reaches [`Adsp2146x::next_event`]. Everything the peripherals need from the
//! core (DMA access to memory, interrupt requests, SYSCTL, the boot handover) goes through the
//! [`CoreLink`] trait, which the board implements on top of the core.
//!
//! Signals leaving the chip are queued as [`Output`]s (drained by the board with
//! [`Adsp2146x::take_outputs`]); synchronous peers (SPI devices, I2C targets) are attached as
//! `sim-core` trait objects. Time is `sim-core` picoseconds; clocks and frame syncs are events.

pub mod mock;

mod acc;
mod appb;
mod arb;
mod asrc;
mod converter;
mod dma;
mod ep;
mod fft;
mod g711;
mod idp;
mod irq;
mod lp;
mod mtm;
mod pcg;
mod pwm;
mod regs;
mod sdram;
mod sf;
mod spdif;
mod spi;
mod sport;
mod sru;
mod sys;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_21489;
#[cfg(test)]
mod tests_acc;
#[cfg(test)]
mod tests_converter;
#[cfg(test)]
mod tests_lp;
#[cfg(test)]
mod tests_sport;
#[cfg(test)]
mod tests_twi;
#[cfg(test)]
mod tests_uart;
mod timer;
mod twi;
mod uart;

pub use arb::{grp as dma_grp, mem_block, BusStats, DmaStats, Req as DmaReq, CORE_EXT_ACCESSES};
pub use converter::{ClockForm, Edge, FrameSync, Meeting};
pub use ep::{AmiConfig, ExtBank, ExtKind};
pub use idp::PdapPeer;
pub use irq::{src as irq_src, VEC_P0};
pub use lp::LinkPeer;
pub use regs::IOP_SIZE;
pub use sharc_chip::{Chip, ChipSpec, ExtMemKind};
pub use sport::{word_at, AudioClockPins, AudioPeer, ExtAudioClock, FrameReq};
pub use sru::{dest, sig};

use sim_core::sched::Scheduler;
use sim_core::signal::{I2cTarget, SpiPeer};
use sim_core::Ps;
use std::collections::HashSet;

/// Width of a DMA access (agreed with the core; addresses are the processor memory map as the
/// DMA index registers produce them).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum DmaWidth {
    W16,
    W32,
    W48,
    W64,
}

/// What the peripherals need from the core. Implemented by the board on top of the core.
pub trait CoreLink {
    /// Current core time.
    fn now(&self) -> Ps;
    /// DMA read of the processor memory map, without core side effects. `None` = unmapped.
    fn dma_read(&mut self, addr: u32, w: DmaWidth) -> Option<u64>;
    /// DMA write; false = unmapped.
    fn dma_write(&mut self, addr: u32, w: DmaWidth, v: u64) -> bool;
    /// Level-held request on programmable interrupt `p` (P0I..P18I): while high the core
    /// relatches the IRPTL/LIRPTL bit (PGR 4-34).
    fn irq_line(&mut self, p: u8, level: bool);
    /// One-shot latch of programmable interrupt `p` (DMA complete, RTI-acknowledged).
    fn irq_latch(&mut self, p: u8);
    /// IRQ0-2 pin level (active low); the core applies MODE2 IRQxE.
    fn irq_pin(&mut self, irq: u8, level: bool);
    /// SYSCTL (core IOP register 0x30024).
    fn sysctl(&self) -> u32;
    /// CCLK changed (PMCTL).
    fn clock_changed(&mut self, cclk_hz: u64);
    /// Boot: the core idles at the reset vector waiting for the boot DMA interrupt (HWR 24-8).
    fn boot_idle(&mut self);
    // TRLC-LINKS: REQ-SIM-008
    /// The SPI device on SPI (`unit` 0) or SPIB (1) selected by SPI_FLGn (`flg` = n), or the
    /// device that sees every word while the SHARC is master (`flg` = None).
    fn spi_peer(&mut self, _unit: usize, _flg: Option<u8>) -> Option<&mut dyn SpiPeer> {
        None
    }
    // TRLC-LINKS: REQ-SIM-008
    /// The audio device on DAI pin `pin` (1..=20), for frame-level SPORT/IDP/ASRC data.
    fn audio_peer(&mut self, _pin: u8) -> Option<&mut dyn AudioPeer> {
        None
    }
    // TRLC-LINKS: REQ-SIM-008
    /// The device on the PDAP inputs (IDP channel 0 in parallel mode).
    fn pdap_peer(&mut self) -> Option<&mut dyn PdapPeer> {
        None
    }
    // TRLC-LINKS: REQ-SIM-008
    /// The other end of link port `lp` (0 or 1).
    fn link_peer(&mut self, _lp: usize) -> Option<&mut dyn LinkPeer> {
        None
    }
    // TRLC-LINKS: REQ-SIM-008
    /// The I2C device at 7-bit address `addr7` on the TWI bus.
    fn twi_target(&mut self, _addr7: u8) -> Option<&mut dyn I2cTarget> {
        None
    }
    // TRLC-LINKS: REQ-SIM-008
    /// SPORT error interrupt SPERRI (IVT 5, fixed): level-held while any SPERRSTAT bit is set.
    fn sperri(&mut self, _level: bool) {}
    // TRLC-LINKS: REQ-SIM-008
    /// FLAG0-15 levels as the core's FLAGS register and FLAGx_IN conditions see them (bit n =
    /// FLAGn): for an input (FLGnO = 0) the resolved pin level, the external drive or else the
    /// internal pull-up of FLAG3-0 (DS pin table: ipu, "FLAG[n] INPUT" in reset), and for
    /// FLAG15-4 the SRU2 FLAGn_I destination. Sent after every SRU/pin update.
    fn flag_pins(&mut self, _levels: u16) {}
}

/// Reset kinds (HWR table 24-1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum ResetKind {
    /// RESET pin / power-on.
    PowerOn,
    /// SYSCTL.SRST software reset.
    Soft,
    /// RUNRSTIN running reset (no boot).
    Running,
}

/// Board-level strapping and clock input (chip identity is passed via [`Chip`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Config {
    /// CLKIN frequency.
    pub clkin_hz: u64,
    /// CLK_CFG1-0 (reset PLL ratio from `ChipSpec::clock.clk_cfg_pllm`).
    pub clk_cfg: u8,
    /// BOOT_CFG2-0 (000 SPI slave, 001 SPI master, 010 AMI, 011 no boot, 100 link port 0).
    pub boot_cfg: u8,
}

impl Default for Config {
    // TRLC-LINKS: REQ-SIM-008
    fn default() -> Self {
        Config {
            clkin_hz: 25_000_000,
            clk_cfg: 0,
            boot_cfg: 0,
        }
    }
}

/// DAI or DPI pin group.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Port {
    Dai,
    Dpi,
}

/// A signal leaving the chip.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Output {
    /// A FLAG output changed its driven level (FLAG0-3 pins; FLAG4-15 as seen at SRU2).
    Flag { at: Ps, n: u8, level: bool },
    /// A DAI/DPI pin driven by the chip changed (`None`: released, pull-up).
    Pin {
        at: Ps,
        port: Port,
        pin: u8,
        level: Option<bool>,
    },
    /// UART0 sent a character, on DPI pin `pin` if SRU2 routes UART0_TX_O to a pin; `ch.at`
    /// is its start bit, it is queued when the stop bit ends.
    Uart {
        pin: Option<u8>,
        ch: sim_core::signal::UartChar,
    },
}

/// Diagnostic message.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct LogEntry {
    pub at: Ps,
    /// Firmware used something the model does not implement.
    pub unimpl: bool,
    pub msg: String,
}

/// Who made a traced access.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Initiator {
    /// the core (IOP register access)
    Core,
    /// a DMA engine: TCB loads into registers and memory transfers; the value is the DMA
    /// channel number in this crate's channel table
    Dma(u16),
}

/// One traced access (REQ-SIM-041).
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct TraceRec {
    pub at: Ps,
    pub initiator: Initiator,
    /// IOP register address, or the memory address for DMA memory transfers
    pub addr: u32,
    /// register name, `"mem"` for DMA memory transfers, `"?"` for unmapped addresses
    pub name: String,
    pub value: u64,
    pub write: bool,
}

/// Internal events.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) enum Ev {
    SpiWordDone(u8),
    SpiGapDone(u8),
    SpiSlaveFrame(u8),
    TmrStart(u8),
    TmrSeg(u8),
    Ddr2Init,
    Ddr2CalDone,
    SdramInit,
    EpDma(u8),
    Mtm,
    Sport(u8),
    UartTx,
    Twi,
    Lp(u8),
    Acc,
    Idp(u8),
    Dit,
    Fft,
    Pwm(u8),
    Pdap,
    Dir,
    SrcMute(u8),
}

// TRLC-LINKS: REQ-SIM-008
/// Whether an appendix B owner note such as `"ADSP-2147x/2148x watchdog"` names `family`.
fn names_family(note: &str, family: &str) -> bool {
    family
        .strip_prefix("ADSP-")
        .is_some_and(|digits| note.contains(digits))
}

/// The peripheral side of one ADSP-2146x.
#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
// ENGMODEL-LINKS: IF-ADSP2146X-PERIPH, IF-CPU-PORT
pub struct Adsp2146x {
    /// Processor hardware variant fixed at construction.
    #[cfg_attr(feature = "snapshot", serde(default))]
    chip: Chip,
    sdram: sdram::SdramState,
    pub(crate) r: regs::RegFile,
    pub(crate) sched: Scheduler<Ev>,
    pub(crate) cfg: Config,
    pub(crate) now: Ps,
    log: Vec<LogEntry>,
    #[cfg_attr(
        feature = "snapshot",
        serde(serialize_with = "sim_core::snap::sorted_set")
    )]
    unimpl_seen: HashSet<String>,
    /// registers of other ADSP-214xx variants: address -> (name, variant)
    #[cfg_attr(feature = "snapshot", serde(with = "foreign_ser"))]
    foreign: std::collections::HashMap<u32, (&'static str, &'static str)>,
    /// Echo log lines to stderr.
    pub echo_log: bool,
    /// [`Adsp2146x::read_is_pure`] results per register (a static property of each register)
    #[cfg_attr(feature = "snapshot", serde(skip))]
    pure_cache: std::collections::HashMap<usize, bool>,
    /// Record register and DMA accesses (see [`Adsp2146x::take_trace`]).
    pub trace_enabled: bool,
    trace: Vec<TraceRec>,
    pub(crate) out: Vec<Output>,
    pub(crate) irq: irq::IrqState,
    pub(crate) sys: sys::SysState,
    pub(crate) sru: sru::SruState,
    pub(crate) spi: [spi::SpiState; 2],
    pub(crate) dma: Vec<dma::DmaCh>,
    pub(crate) tmr: timer::TmrState,
    pub(crate) ep: ep::EpState,
    pub(crate) mtm: mtm::MtmState,
    pub(crate) sport: [sport::SportState; 8],
    pub(crate) sperrstat: usize,
    pub(crate) audio: sport::AudioPins,
    /// DAI clock pin -> the frame sync pin it was declared with
    #[cfg_attr(
        feature = "snapshot",
        serde(serialize_with = "sim_core::snap::sorted_map")
    )]
    pub(crate) audio_clk_pin: std::collections::HashMap<u8, u8>,
    /// DAI pin -> declared free-running clock period (num/den ps)
    #[cfg_attr(
        feature = "snapshot",
        serde(serialize_with = "sim_core::snap::sorted_map")
    )]
    pub(crate) audio_pin_period: std::collections::HashMap<u8, (u128, u128)>,
    pub(crate) pcg: pcg::PcgState,
    pub(crate) uart: uart::UartState,
    pub(crate) twi: twi::TwiState,
    pub(crate) lp: lp::LpState,
    pub(crate) acc: acc::AccState,
    pub(crate) asrc: asrc::AsrcState,
    pub(crate) idp: idp::IdpState,
    pub(crate) spdif: spdif::SpdifState,
    pub(crate) fft: fft::FftState,
    pub(crate) arb: arb::Arb,
    pub(crate) pwm: pwm::PwmState,
}

type ReadFn = fn(&mut Adsp2146x, usize, &mut dyn CoreLink) -> Option<u32>;
type WriteFn = fn(&mut Adsp2146x, usize, u32, &mut dyn CoreLink) -> bool;

/// Blocks with their own read handling (other registers read as stored).
const BLOCK_READS: [(regs::Blk, ReadFn); 16] = [
    (regs::Blk::Irq, Adsp2146x::irq_read),
    (regs::Blk::Sru, |p, i, _| p.sru_read(i)),
    (regs::Blk::Spi, Adsp2146x::spi_read),
    (regs::Blk::Tmr, |p, i, _| p.tmr_read(i)),
    (regs::Blk::Ep, |p, i, _| p.ep_read(i)),
    (regs::Blk::Mtm, |p, i, _| p.mtm_read(i)),
    (regs::Blk::Sport, Adsp2146x::sport_read),
    (regs::Blk::Uart, Adsp2146x::uart_read),
    (regs::Blk::Twi, Adsp2146x::twi_read),
    (regs::Blk::Lp, Adsp2146x::lp_read),
    (regs::Blk::Acc, Adsp2146x::acc_read),
    (regs::Blk::Asrc, Adsp2146x::asrc_read),
    (regs::Blk::Idp, Adsp2146x::idp_read),
    (regs::Blk::Spdif, |p, i, _| p.spdif_read(i)),
    (regs::Blk::Fft, Adsp2146x::fft_read),
    (regs::Blk::Pwm, |p, i, _| p.pwm_read(i)),
];

/// Blocks with their own write handling; a handler returns false for a write to be stored
/// as plain.
const BLOCK_WRITES: [(regs::Blk, WriteFn); 19] = [
    (regs::Blk::Sdram, Adsp2146x::sdram_write),
    (regs::Blk::Irq, Adsp2146x::irq_write),
    (regs::Blk::Sys, Adsp2146x::sys_write),
    (regs::Blk::Sru, Adsp2146x::sru_write),
    (regs::Blk::Spi, Adsp2146x::spi_write),
    (regs::Blk::Tmr, Adsp2146x::tmr_write),
    (regs::Blk::Ep, Adsp2146x::ep_write),
    (regs::Blk::Mtm, Adsp2146x::mtm_write),
    (regs::Blk::Sport, Adsp2146x::sport_write),
    (regs::Blk::Pcg, Adsp2146x::pcg_write),
    (regs::Blk::Uart, Adsp2146x::uart_write),
    (regs::Blk::Twi, Adsp2146x::twi_write),
    (regs::Blk::Lp, Adsp2146x::lp_write),
    (regs::Blk::Acc, Adsp2146x::acc_write),
    (regs::Blk::Asrc, Adsp2146x::asrc_write),
    (regs::Blk::Idp, Adsp2146x::idp_write),
    (regs::Blk::Spdif, Adsp2146x::spdif_write),
    (regs::Blk::Fft, Adsp2146x::fft_write),
    (regs::Blk::Pwm, Adsp2146x::pwm_write),
];

// TRLC-LINKS: REQ-SIM-008
fn is_ddr2_reg_name(name: &str) -> bool {
    name.starts_with("DDR2")
        || name.starts_with("DLL")
        || matches!(name, "BMAX" | "BCOUNT" | "SYSTAT")
}

impl Adsp2146x {
    // TRLC-LINKS: REQ-SIM-008
    /// Builds an ADSP-21469 peripheral set; call [`Adsp2146x::reset`] with `ResetKind::PowerOn`
    /// before use.
    pub fn new(cfg: Config) -> Self {
        Self::for_chip(Chip::Adsp21469, cfg)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Builds the peripheral set for `chip` from its [`ChipSpec`] description.
    /// Call [`Adsp2146x::reset`] with `ResetKind::PowerOn` before use.
    pub fn for_chip(chip: Chip, cfg: Config) -> Self {
        let mut p = Adsp2146x {
            chip,
            sdram: Default::default(),
            r: regs::RegFile::new(),
            sched: Scheduler::new(),
            cfg,
            now: 0,
            log: Vec::new(),
            unimpl_seen: HashSet::new(),
            foreign: Default::default(),
            echo_log: false,
            pure_cache: Default::default(),
            trace_enabled: false,
            trace: Vec::new(),
            out: Vec::new(),
            irq: Default::default(),
            sys: Default::default(),
            sru: Default::default(),
            spi: Default::default(),
            dma: Vec::new(),
            tmr: Default::default(),
            ep: Default::default(),
            mtm: Default::default(),
            sport: Default::default(),
            sperrstat: 0,
            audio: Default::default(),
            audio_clk_pin: Default::default(),
            audio_pin_period: Default::default(),
            pcg: Default::default(),
            uart: Default::default(),
            twi: Default::default(),
            lp: Default::default(),
            acc: Default::default(),
            asrc: Default::default(),
            idp: Default::default(),
            spdif: Default::default(),
            fft: Default::default(),
            arb: Default::default(),
            pwm: Default::default(),
        };
        p.init_blocks();
        p
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The selected processor variant.
    #[inline]
    pub fn chip(&self) -> Chip {
        self.chip
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Static hardware description of the selected processor.
    #[inline]
    pub fn spec(&self) -> &'static ChipSpec {
        self.chip.spec()
    }

    // TRLC-LINKS: REQ-SIM-008
    fn init_blocks(&mut self) {
        let p = self;
        let spec = p.spec();
        p.irq_init();
        p.sys_init();
        p.sru_init();
        p.spi_init();
        p.timer_init();
        p.ep_init();
        if matches!(spec.ext_mem.kind, ExtMemKind::Sdram(_)) {
            p.sdram_init();
        }
        p.mtm_init();
        p.sport_init();
        p.pcg_init();
        p.uart_init();
        p.twi_init();
        if spec.periph.has_link_ports {
            p.lp_init();
        }
        if spec.periph.has_accelerators {
            p.acc_init();
            p.fft_init();
        }
        p.asrc_init();
        p.idp_init();
        p.spdif_init();
        p.pwm_init();
        p.appb_fill();
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Whether appendix B entry `(name, addr)` belongs to a block absent on this chip.
    fn reg_absent(&self, name: &str, addr: u32) -> Option<&'static str> {
        let spec = self.spec();
        if !matches!(spec.ext_mem.kind, ExtMemKind::Ddr2) && is_ddr2_reg_name(name) {
            return Some("ADSP-2146x");
        }
        let pmctl1 = name == "PMCTL1";
        // (the block is on this chip, the register is the block's, the block's owners)
        let blocks = [
            (
                spec.periph.has_link_ports,
                (0x4C00..=0x4C3F).contains(&addr),
                "ADSP-2146x",
            ),
            (
                spec.periph.has_accelerators,
                (0x5000..=0x53FF).contains(&addr),
                "ADSP-214xx",
            ),
            (spec.clock.has_pmctl1, pmctl1, "ADSP-214xx"),
        ];
        let absent = blocks.iter().find(|b| !b.0 && b.1)?;
        Some(absent.2)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Every appendix B register no block models becomes a storage stub with its printed
    /// reset value; registers of other variants are remembered for precise reporting.
    fn appb_fill(&mut self) {
        for &(name, addr, rst, other, _undef) in appb::APPB {
            if self.r.lookup(addr).is_some() {
                continue;
            }
            if let Some(owner) = self.reg_absent(name, addr) {
                self.foreign.insert(addr, (name, owner));
                continue;
            }
            if !other.is_empty() && !names_family(other, self.spec().family) {
                self.foreign.insert(addr, (name, other));
            } else {
                self.r.stub((addr, name), rst, 0xFFFF_FFFF);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn unmapped(&mut self, addr: u32, what: String) {
        match self.foreign.get(&addr) {
            Some(&(name, other)) => self.unimpl(format!(
                "{what} of {name} ({addr:#07x}): {other} register, not present on {}",
                self.spec().part_name
            )),
            None => self.unimpl(format!("{what} of unmapped IOP address {addr:#07x}")),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn config(&self) -> Config {
        self.cfg
    }
    // TRLC-LINKS: REQ-SIM-008
    /// Change strapping/CLKIN; takes effect at the next power-on reset.
    pub fn set_config(&mut self, cfg: Config) {
        self.cfg = cfg;
    }
    // TRLC-LINKS: REQ-SIM-015
    pub fn boot_cfg(&self) -> u8 {
        self.cfg.boot_cfg
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Reset. Hard and soft resets boot (HWR table 24-1); a running reset does not.
    pub fn reset(&mut self, kind: ResetKind, link: &mut dyn CoreLink) {
        self.now = link.now();
        self.sched = Scheduler::new();
        self.r
            .reset(kind == ResetKind::PowerOn, kind == ResetKind::Running);
        self.dma_reset();
        self.irq_reset(link);
        self.sys_reset(kind, link);
        self.sru_reset(link);
        for u in 0..2 {
            self.spi_reset(u, link);
        }
        self.tmr_reset(link);
        self.ep_reset();
        self.sdram_reset(kind);
        self.mtm_reset();
        self.sport_reset();
        self.pcg_reset();
        self.uart_reset(link);
        self.twi_reset();
        self.lp_reset();
        self.acc_reset();
        self.asrc_reset();
        self.idp_reset();
        self.spdif_reset();
        self.fft_reset();
        self.arb_reset();
        self.pwm_reset();
        if kind != ResetKind::Running {
            self.boot_setup(link);
        }
    }

    // ---- IOP access ----

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009, REQ-SIM-041
    pub fn iop_read(&mut self, addr: u32, link: &mut dyn CoreLink) -> u32 {
        self.now = link.now();
        let v = self.iop_read_inner(addr, link);
        self.trace_reg(Initiator::Core, addr, (v, false));
        v
    }

    // TRLC-LINKS: REQ-SIM-008
    fn iop_read_inner(&mut self, addr: u32, link: &mut dyn CoreLink) -> u32 {
        let Some(i) = self.r.lookup(addr) else {
            self.unmapped(addr, "read (returns 0)".into());
            return 0;
        };
        let reg = &self.r.regs[i];
        if reg.flags & regs::WO != 0 {
            return 0;
        }
        if reg.flags & regs::STUB != 0 && !reg.warned {
            let m = format!("read of unmodelled {} ({addr:#07x})", reg.name);
            self.r.regs[i].warned = true;
            self.unimpl(m);
        }
        let v = self.block_read(i, link);
        v.unwrap_or(self.r.v(i))
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A block's own read handling; None for registers read as stored.
    fn block_read(&mut self, i: usize, link: &mut dyn CoreLink) -> Option<u32> {
        let blk = self.r.regs[i].blk;
        let read = BLOCK_READS.iter().find(|e| e.0 == blk)?.1;
        read(self, i, link)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// True if a core read of the IOP register at `addr` has no side effect and returns the
    /// stored value, so that repeated reads give the same value until the next peripheral
    /// event ([`Adsp2146x::next_event`]), a register write, or a board input call (SPI/UART
    /// /link/pin input). For poll fast-forwarding by the board. Registers with read side
    /// effects (FIFOs, read-to-clear status) or values computed at the read (counters, busy
    /// bits) are not pure. Unmapped and write-only addresses are not pure.
    pub fn read_is_pure(&mut self, addr: u32) -> bool {
        let Some(i) = self.r.lookup(addr) else {
            return false;
        };
        if let Some(&p) = self.pure_cache.get(&i) {
            return p;
        }
        let p = self.r.regs[i].flags & regs::WO == 0 && {
            // whether the block intercepts the read is a property of the register: probe it on
            // a copy so this chip's state is untouched
            let mut c = self.clone();
            let mut m = mock::MockCore::new();
            m.now = self.now;
            c.block_read(i, &mut m).is_none()
        };
        self.pure_cache.insert(i, p);
        p
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Time up to which a core read of the IOP register at `addr` has no side effect and
    /// returns the same value, provided the core writes no IOP register and the board calls
    /// no input (SPI/UART/link/pin) before it. `None` for registers that are not
    /// [`Adsp2146x::read_is_pure`], which includes every register that advances with time on
    /// its own (a running timer count is computed at the read). SPI registers (the DMA index, count and chain pointer
    /// among them) change only in their port's SPI events: stable until the next scheduled
    /// master word or gap end of the port, or slave frame of either port (`Ps::MAX`: none
    /// scheduled), even while other events come first. Other registers: until the next event.
    /// For poll fast-forwarding by the core (`SharcBus::iop_stable_until`); the core still
    /// stops at the next event, since an event may raise an interrupt or move data.
    pub fn iop_stable_until(&mut self, addr: u32) -> Option<Ps> {
        if !self.read_is_pure(addr) {
            return None;
        }
        let i = self.r.lookup(addr)?;
        Some(match self.r.regs[i].blk {
            regs::Blk::Spi => self.spi_stable_until(self.r.regs[i].unit as usize),
            _ => self.sched.next_time().unwrap_or(Ps::MAX),
        })
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009, REQ-SIM-041
    pub fn iop_write(&mut self, addr: u32, v: u32, link: &mut dyn CoreLink) {
        self.now = link.now();
        self.trace_reg(Initiator::Core, addr, (v, true));
        let Some(i) = self.r.lookup(addr) else {
            self.unmapped(addr, format!("write {v:#010x} (ignored)"));
            return;
        };
        let reg = &self.r.regs[i];
        if reg.flags & regs::STUB != 0 && !reg.warned {
            let m = format!(
                "{} ({addr:#07x}) written {v:#010x}: stored, no effect",
                reg.name
            );
            self.r.regs[i].warned = true;
            self.unimpl(m);
        }
        let blk = self.r.regs[i].blk;
        let done = match BLOCK_WRITES.iter().find(|e| e.0 == blk) {
            Some(&(_, write)) => write(self, i, v, link),
            None => false,
        };
        if !done {
            self.plain_write(i, v);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A write no block handles: stored, unless the register is read-only (reported once).
    fn plain_write(&mut self, i: usize, v: u32) {
        if self.r.regs[i].flags & regs::RO == 0 {
            self.r.store(i, v);
            return;
        }
        if !self.r.regs[i].warned {
            self.r.regs[i].warned = true;
            let m = format!("write to read-only {} ignored", self.r.regs[i].name);
            self.info(m);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Address of a register by its HWR name (e.g. `"SPICTL"`).
    pub fn reg_addr(&self, name: &str) -> Option<u32> {
        self.r.by_name(name).map(|i| self.r.regs[i].addr)
    }
    // TRLC-LINKS: REQ-SIM-008
    /// HWR name of the register at `addr`.
    pub fn reg_name(&self, addr: u32) -> Option<&str> {
        self.r.lookup(addr).map(|i| self.r.regs[i].name.as_str())
    }
    // TRLC-LINKS: REQ-SIM-008
    /// Register value without read side effects (debugger view).
    pub fn peek(&self, addr: u32) -> Option<u32> {
        self.r.lookup(addr).map(|i| self.r.v(i))
    }

    // ---- time ----

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    pub fn next_event(&mut self) -> Option<Ps> {
        self.sched.next_time()
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Processes all events due at or before `t`.
    pub fn run_until(&mut self, t: Ps, link: &mut dyn CoreLink) {
        while let Some((at, ev)) = self.sched.pop_due(t) {
            self.now = at;
            self.event(ev, link);
        }
        self.now = self.now.max(t);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn event(&mut self, ev: Ev, link: &mut dyn CoreLink) {
        match ev {
            Ev::SpiWordDone(_)
            | Ev::SpiGapDone(_)
            | Ev::SpiSlaveFrame(_)
            | Ev::UartTx
            | Ev::Twi => self.serial_event(ev, link),
            Ev::TmrStart(_)
            | Ev::TmrSeg(_)
            | Ev::Pwm(_)
            | Ev::Ddr2Init
            | Ev::Ddr2CalDone
            | Ev::SdramInit => self.timing_event(ev, link),
            Ev::EpDma(_) | Ev::Mtm | Ev::Lp(_) | Ev::Acc | Ev::Fft => self.dma_event(ev, link),
            Ev::Sport(_) | Ev::Idp(_) | Ev::Dit | Ev::Pdap | Ev::Dir | Ev::SrcMute(_) => {
                self.audio_event(ev, link)
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// SPI, UART and TWI events.
    fn serial_event(&mut self, ev: Ev, link: &mut dyn CoreLink) {
        match ev {
            Ev::SpiWordDone(u) => self.spi_master_word_done(u as usize, link),
            Ev::SpiGapDone(u) => self.spi_master_gap_done(u as usize, link),
            Ev::SpiSlaveFrame(u) => self.spi_slave_frame_event(u as usize, link),
            Ev::UartTx => self.uart_tx_done(link),
            Ev::Twi => self.twi_event(link),
            _ => unreachable!("not a serial event: {ev:?}"),
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Timer, PWM and DDR2 controller events.
    fn timing_event(&mut self, ev: Ev, link: &mut dyn CoreLink) {
        match ev {
            Ev::TmrStart(n) => self.tmr_start(n as usize, link),
            Ev::TmrSeg(n) => self.tmr_seg(n as usize, link),
            Ev::Pwm(g) => self.pwm_event(g as usize, link),
            Ev::Ddr2Init => self.ddr2_init_done(),
            Ev::Ddr2CalDone => self.ddr2_cal_done(),
            Ev::SdramInit => self.sdram_init_done(),
            _ => unreachable!("not a timing event: {ev:?}"),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// External port DMA, memory-to-memory, link port and accelerator events.
    fn dma_event(&mut self, ev: Ev, link: &mut dyn CoreLink) {
        match ev {
            Ev::EpDma(c) => self.epdma_step(c as usize, link),
            Ev::Mtm => self.mtm_step(link),
            Ev::Lp(n) => self.lp_word_done(n as usize, link),
            Ev::Acc => self.acc_event(link),
            Ev::Fft => self.fft_event(link),
            _ => unreachable!("not a DMA event: {ev:?}"),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// SPORT, IDP/PDAP, S/PDIF and ASRC events.
    fn audio_event(&mut self, ev: Ev, link: &mut dyn CoreLink) {
        match ev {
            Ev::Sport(n) => self.sport_event(n as usize, link),
            Ev::Idp(x) => self.idp_frame(x as usize, link),
            Ev::Dit => self.dit_frame(link),
            Ev::Pdap => self.pdap_edge(link),
            Ev::Dir => self.dir_event(link),
            Ev::SrcMute(k) => self.src_mute_event(k as usize, link),
            _ => unreachable!("not an audio event: {ev:?}"),
        }
    }

    // ---- outputs and diagnostics ----

    // TRLC-LINKS: REQ-SIM-008
    /// Signals emitted since the last call.
    pub fn take_outputs(&mut self) -> Vec<Output> {
        std::mem::take(&mut self.out)
    }

    // TRLC-LINKS: REQ-SIM-041
    /// Trace records since the last call (only while `trace_enabled`).
    pub fn take_trace(&mut self) -> Vec<TraceRec> {
        std::mem::take(&mut self.trace)
    }

    // TRLC-LINKS: REQ-SIM-041
    pub(crate) fn trace_reg(&mut self, initiator: Initiator, addr: u32, (v, write): (u32, bool)) {
        if !self.trace_enabled {
            return;
        }
        let name = self.reg_name(addr).unwrap_or("?").to_string();
        let at = self.now;
        self.trace.push(TraceRec {
            at,
            initiator,
            addr,
            name,
            value: v as u64,
            write,
        });
    }

    // TRLC-LINKS: REQ-SIM-041
    pub(crate) fn trace_mem(&mut self, ch: usize, addr: u32, (v, write): (u64, bool)) {
        if !self.trace_enabled {
            return;
        }
        let at = self.now;
        let initiator = Initiator::Dma(ch as u16);
        self.trace.push(TraceRec {
            at,
            initiator,
            addr,
            name: "mem".into(),
            value: v,
            write,
        });
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Log messages since the last call.
    pub fn take_log(&mut self) -> Vec<LogEntry> {
        std::mem::take(&mut self.log)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// Number of distinct unimplemented features firmware has used.
    pub fn unimpl_count(&self) -> usize {
        self.unimpl_seen.len()
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn info(&mut self, msg: impl Into<String>) {
        let msg = msg.into();
        if self.echo_log {
            eprintln!("adsp2146x @{}ps: {msg}", self.now);
        }
        self.log.push(LogEntry {
            at: self.now,
            unimpl: false,
            msg,
        });
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// Reports an unmodelled feature, once per distinct message.
    pub(crate) fn unimpl(&mut self, msg: impl Into<String>) {
        let msg = msg.into();
        if !self.unimpl_seen.insert(msg.clone()) {
            return;
        }
        if self.echo_log {
            eprintln!("adsp2146x @{}ps: UNIMPLEMENTED {msg}", self.now);
        }
        self.log.push(LogEntry {
            at: self.now,
            unimpl: true,
            msg,
        });
    }
}

/// serde for the foreign-register name table (feature `snapshot`): names are loaded as leaked
/// strings, entries are written in address order.
#[cfg(feature = "snapshot")]
mod foreign_ser {
    use serde::{Deserialize, Deserializer, Serializer};
    use std::collections::HashMap;
    type M = HashMap<u32, (&'static str, &'static str)>;
    // TRLC-LINKS: REQ-SIM-008
    pub fn serialize<S: Serializer>(m: &M, s: S) -> Result<S::Ok, S::Error> {
        sim_core::snap::sorted_map(m, s)
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<M, D::Error> {
        let v: HashMap<u32, (String, String)> = HashMap::deserialize(d)?;
        let leak = |s: String| -> &'static str { Box::leak(s.into_boxed_str()) };
        Ok(v.into_iter()
            .map(|(k, (a, b))| (k, (leak(a), leak(b))))
            .collect())
    }
}
