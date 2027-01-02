// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! SPI and SPIB ports with DMA, master and slave; boot presets. HWR chapter 16 (SPI),
//! A-221..A-233 (registers), 24-12..24-21 (booting), 3-15 (SPI TCB).
//!
//! Word-level model: an external master clocks bits with [`Adsp2146x::spi_slave_xfer`] at the
//! current time; word boundaries follow SPICTL.WL. In master mode the SHARC times each word with
//! events (SPICLK = PCLK / (4 x BAUDR), HWR 16-5) and exchanges it with the attached
//! [`SpiPeer`]s whose slave-select line (SPI_FLGn_O) is active.
//! DMA: one channel per port, 4-deep FIFO (HWR 16-4). Receive words go to memory while the
//! count runs; afterwards they fill the FIFO, then RXSPI, then overflow (HWR 16-27).
//! Core-buffer interrupts are level requests; DMA complete is an RTI-acknowledged pulse.
//!
//! Bit order convention on the board side: a value of `nbits` bits whose bit `nbits-1` is the
//! first bit on the wire (what an MSB-first shifter holds).

use crate::dma::{self, DmaCh};
use crate::irq::src;
use crate::regs::{Blk, RO};
use crate::sru::{dest, sig};
use crate::{Adsp2146x, CoreLink, Ev};
use sim_core::sched::EventId;
use sim_core::signal::SpiMode;
use sim_core::Ps;
use std::collections::VecDeque;

const CTL: usize = 0;
const FLG: usize = 1;
const STAT: usize = 2;
const TX: usize = 3;
const RX: usize = 4;
const BAUD: usize = 5;
const RXSH: usize = 6;
const II: usize = 7;
const IM: usize = 8;
const C: usize = 9;
const CP: usize = 10;
const DMAC: usize = 11;
const NREG: usize = 12;

// SPICTL (HWR table A-115)
const SENDZ: u32 = 1 << 2;
const GM: u32 = 1 << 3;
const ISSEN: u32 = 1 << 4;
const DMISO: u32 = 1 << 5;
const MSBF: u32 = 1 << 9;
const CPHASE: u32 = 1 << 10;
const CLKPL: u32 = 1 << 11;
const SPIMS: u32 = 1 << 12;
const OPD: u32 = 1 << 13;
const SPIEN: u32 = 1 << 14;
const PACKEN: u32 = 1 << 15;
const SGN: u32 = 1 << 16;
const SMLS: u32 = 1 << 17;
const TXFLSH: u32 = 1 << 18;
const RXFLSH: u32 = 1 << 19;
const ILPBK: u32 = 1 << 20;
const AUTOSDS: u32 = 1 << 21;
const WTWDEN: u32 = 1 << 22;
// TRLC-LINKS: REQ-SIM-008
fn timod(c: u32) -> u32 {
    c & 3
}
// TRLC-LINKS: REQ-SIM-008
fn wlf(c: u32) -> u32 {
    (c >> 7) & 3
}
// SPISTAT (table A-118)
const ST_SPIF: u32 = 1 << 0;
const ST_MME: u32 = 1 << 1;
const ST_TUNF: u32 = 1 << 2;
const ST_TXS: u32 = 1 << 3;
const ST_ROVF: u32 = 1 << 4;
const ST_RXS: u32 = 1 << 5;
const ST_TXCOL: u32 = 1 << 6;
const ST_SPIFE: u32 = 1 << 7;
// SPIDMAC (table A-116)
const D_SPIDEN: u32 = 1 << 0;
const D_SPIRCV: u32 = 1 << 1;
const D_INTEN: u32 = 1 << 2;
const D_INTETC: u32 = 1 << 3;
const D_SPICHEN: u32 = 1 << 4;
const D_FIFOFLSH: u32 = 1 << 7;
const D_INTERR: u32 = 1 << 8;
const D_SPIOVF: u32 = 1 << 9;
const D_SPIUNF: u32 = 1 << 10;
const D_SPIMME: u32 = 1 << 11;
const D_SPIERRS: u32 = 1 << 14;
const D_SPIDMAS: u32 = 1 << 15;
const D_SPICHS: u32 = 1 << 16;

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct SpiState {
    reg: [usize; NREG],
    dma: usize,
    txsr: u32,
    rxsr: u32,
    bits: u32,
    word_active: bool,
    last_tx: u32,
    fifo: VecDeque<u32>,
    /// SPI_DS_I level
    ds: bool,
    pack_half: bool,
    pack_lo: u32,
    mev: Option<EventId>,
    /// time of `mev`
    #[cfg_attr(feature = "snapshot", serde(default))]
    mev_at: Ps,
    /// INTETC: interrupt when the last word has left
    done_irq_pending: bool,
    /// queued external-master frames (time, MOSI, bits) and their MISO results
    slave_q: VecDeque<(Ps, u32, u32)>,
    slave_miso: Vec<u32>,
    slave_ev: Option<EventId>,
    /// time of `slave_ev`
    #[cfg_attr(feature = "snapshot", serde(default))]
    slave_at: Ps,
    irq_src: u8,
    /// select state reported to the peers on SPI_FLG0..3 and the bus-wide peer (index 4)
    selected: [bool; 5],
    /// MISO/MOSI level when nothing drives it (bit pattern, default all ones)
    float: u32,
}

// TRLC-LINKS: REQ-SIM-008
fn wl_bits(ctl: u32) -> u32 {
    match wlf(ctl) {
        0 => 8,
        1 => 16,
        _ => 32,
    }
}
// TRLC-LINKS: REQ-SIM-008
fn word_len(ctl: u32) -> u32 {
    if ctl & PACKEN != 0 {
        8
    } else {
        wl_bits(ctl)
    }
}
// TRLC-LINKS: REQ-SIM-008
fn mask(n: u32) -> u32 {
    if n >= 32 {
        u32::MAX
    } else {
        (1 << n) - 1
    }
}
// TRLC-LINKS: REQ-SIM-008
fn revbits(v: u32, n: u32) -> u32 {
    v.reverse_bits() >> (32 - n)
}
// TRLC-LINKS: REQ-SIM-008
fn sign_ext(v: u32, bits: u32) -> u32 {
    if bits >= 32 {
        v
    } else {
        ((v << (32 - bits)) as i32 >> (32 - bits)) as u32
    }
}
// TRLC-LINKS: REQ-SIM-008
fn uname(u: usize) -> &'static str {
    if u == 1 {
        "SPIB"
    } else {
        "SPI"
    }
}

const SPI_NAMES: [&str; NREG] = [
    "SPICTL",
    "SPIFLG",
    "SPISTAT",
    "TXSPI",
    "RXSPI",
    "SPIBAUD",
    "RXSPI_SHADOW",
    "IISPI",
    "IMSPI",
    "CSPI",
    "CPSPI",
    "SPIDMAC",
];

/// (offset, reset, wmask, flags), HWR app. B and A-221..A-233.
const SPI_REGS: [(u32, u32, u32, u8); NREG] = [
    (0, 0x0400, 0x007F_FFBF, 0),
    (1, 0x0F80, 0x0F0F, 0),
    (2, 0x01, 0, 0),
    (3, 0, 0xFFFF_FFFF, 0),
    (4, 0, 0, RO),
    (5, 0, 0x03F0_FFFE, 0),
    (6, 0, 0, RO),
    (0x80, 0, 0x7FFFF, 0),
    (0x81, 0, 0xFFFF, 0),
    (0x82, 0, 0xFFFF, 0),
    (0x83, 0, 0xFFFFF, 0),
    (0x84, 0, 0x0000_019F, 0),
];

// TRLC-LINKS: REQ-SIM-008
/// Register name `k` of SPI (`u` 0) or SPIB (1).
fn spi_reg_name(k: usize, u: usize) -> String {
    let n = SPI_NAMES[k];
    if u == 0 {
        n.to_string()
    } else if let Some(p) = n.strip_suffix("_SHADOW") {
        format!("{p}B_SHADOW")
    } else {
        format!("{n}B")
    }
}

// TRLC-LINKS: REQ-SIM-008
/// The MISO, MISO pin enable, FLG and FLG pin enable signals of a port (MOSI and CLK follow
/// MISO and its enable).
fn spi_sigs(u: usize) -> (u16, u16, u16, u16) {
    if u == 1 {
        (
            sig::SPIB_MISO,
            sig::SPIB_MISO_PBEN,
            sig::SPIB_FLG,
            sig::SPIB_FLG_PBEN,
        )
    } else {
        (
            sig::SPI_MISO,
            sig::SPI_MISO_PBEN,
            sig::SPI_FLG,
            sig::SPI_FLG_PBEN,
        )
    }
}

// TRLC-LINKS: REQ-SIM-008
fn spi_write_mask(k: usize, wm: u32, periph: &sharc_chip::PeriphSpec) -> u32 {
    match k {
        CTL => wm & !periph.spi_ctl_exclude,
        DMAC => wm & !periph.spi_dmac_exclude,
        BAUD => periph.spi_baud_mask,
        _ => wm,
    }
}

impl Adsp2146x {
    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn spi_init(&mut self) {
        for u in 0..2usize {
            let reg = self.spi_add_regs(u);
            // table 3-16: CP, C, IM, II from CP-3 .. CP
            let grp = if u == 0 {
                crate::arb::grp::E
            } else {
                crate::arb::grp::G
            };
            let ch = self.dma_new(DmaCh {
                ii: reg[II],
                im: reg[IM],
                c: reg[C],
                cp: Some(reg[CP]),
                tcb: vec![reg[CP], reg[C], reg[IM], reg[II]],
                tcb_cyc: 26,
                req: crate::arb::Req::new(grp, 0),
                ..Default::default()
            });
            let s = &mut self.spi[u];
            s.reg = reg;
            s.dma = ch;
            s.irq_src = if u == 1 { src::SPILI } else { src::SPIHI };
            s.float = u32::MAX;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The registers of SPI (`u` 0) or SPIB (1), in id order.
    fn spi_add_regs(&mut self, u: usize) -> [usize; NREG] {
        let b: u32 = if u == 1 { 0x2800 } else { 0x1000 };
        let periph = self.spec().periph;
        let mut reg = [0usize; NREG];
        for (k, &(off, rst, wm, fl)) in SPI_REGS.iter().enumerate() {
            // SPIFLG resets differently on SPIB
            let rst = if k == FLG && u == 1 { 0x0F00 } else { rst };
            let wm = spi_write_mask(k, wm, &periph);
            reg[k] = self.r.add(
                (b + off, spi_reg_name(k, u)),
                (rst, wm, 0, fl),
                (Blk::Spi, k as u16, u as u8),
            );
        }
        reg
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sr(&self, u: usize, k: usize) -> u32 {
        self.r.v(self.spi[u].reg[k])
    }
    // TRLC-LINKS: REQ-SIM-008
    fn sr_set(&mut self, u: usize, k: usize, v: u32) {
        self.r.set(self.spi[u].reg[k], v)
    }
    // TRLC-LINKS: REQ-SIM-008
    fn sr_or(&mut self, u: usize, k: usize, b: u32) {
        self.r.or(self.spi[u].reg[k], b)
    }
    // TRLC-LINKS: REQ-SIM-008
    fn sr_clr(&mut self, u: usize, k: usize, b: u32) {
        self.r.clr(self.spi[u].reg[k], b)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    fn spi_clock_off(&mut self, u: usize) -> bool {
        // PMCTL1.SPIOFF (HWR A-12)
        if self.pmctl1() & crate::sys::off::SPI != 0 {
            self.unimpl(format!(
                "{} used with PMCTL1.SPIOFF set: the port has no clock",
                uname(u)
            ));
            return true;
        }
        false
    }

    // TRLC-LINKS: REQ-SIM-008
    fn spi_irq(&mut self, u: usize, link: &mut dyn CoreLink) {
        let (ctl, st, dm) = (self.sr(u, CTL), self.sr(u, STAT), self.sr(u, DMAC));
        // table 16-6
        let service = match timod(ctl) {
            0 => st & ST_RXS != 0,
            1 => st & ST_TXS == 0,
            _ => false,
        };
        let core = ctl & SPIEN != 0 && service;
        // DMA errors (HWR 16-30), multimaster error (HWR 16-31)
        let dma_err = dm & D_INTERR != 0 && dm & (D_SPIOVF | D_SPIUNF) != 0;
        let l = core || dma_err || st & ST_MME != 0;
        let s = self.spi[u].irq_src;
        self.irq_level(s, l, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn dmac_status(&self, u: usize) -> u32 {
        let mut v = self.sr(u, DMAC) & !(D_SPIERRS | D_SPIDMAS | D_SPICHS | (3 << 12));
        if v & (D_SPIOVF | D_SPIUNF | D_SPIMME) != 0 {
            v |= D_SPIERRS;
        }
        let d = &self.dma[self.spi[u].dma];
        if d.active {
            v |= D_SPIDMAS;
        }
        if self.now < d.busy_until {
            v |= D_SPICHS;
        }
        let n = self.spi[u].fifo.len();
        if n == 4 {
            v |= 3 << 12;
        } else if n > 0 {
            v |= 2 << 12;
        }
        v
    }

    // TRLC-LINKS: REQ-SIM-008
    fn dma_rx_mode(&self, u: usize) -> bool {
        let (ctl, dm) = (self.sr(u, CTL), self.sr(u, DMAC));
        timod(ctl) == 2 && dm & D_SPIDEN != 0 && dm & D_SPIRCV != 0
    }
    // TRLC-LINKS: REQ-SIM-008
    fn dma_tx_mode(&self, u: usize) -> bool {
        let (ctl, dm) = (self.sr(u, CTL), self.sr(u, DMAC));
        timod(ctl) == 2 && dm & D_SPIDEN != 0 && dm & D_SPIRCV == 0
    }
    // TRLC-LINKS: REQ-SIM-008
    fn dma_active(&self, u: usize) -> bool {
        self.dma[self.spi[u].dma].active
    }

    // TRLC-LINKS: REQ-SIM-008
    fn spi_dma_result(&mut self, u: usize, f: u32, link: &mut dyn CoreLink) {
        if f & dma::IRQ == 0 {
            return;
        }
        let dm = self.sr(u, DMAC);
        if dm & (D_INTEN | D_INTETC) == 0 {
            return;
        }
        // INTETC: the interrupt comes when the last bit has been shifted out (transmit,
        // HWR A-228); a receive DMA completes when the count reaches zero
        if dm & D_INTETC != 0 && dm & D_SPIRCV == 0 && f & dma::ALL_DONE != 0 {
            self.spi[u].done_irq_pending = true;
            return;
        }
        let s = self.spi[u].irq_src;
        self.irq_pulse(s, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// receive FIFO -> memory while the DMA count runs
    fn rx_drain(&mut self, u: usize, link: &mut dyn CoreLink) {
        while !self.spi[u].fifo.is_empty() && self.dma_active(u) && self.dma_rx_mode(u) {
            let w = self.spi[u].fifo.pop_front().unwrap();
            let ch = self.spi[u].dma;
            let f = self.dma_put(ch, w, link);
            self.spi_dma_result(u, f, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// transmit: keep the FIFO and TXSPI filled from memory
    fn tx_fill(&mut self, u: usize, link: &mut dyn CoreLink) {
        if !self.dma_tx_mode(u) || self.sr(u, DMAC) & D_FIFOFLSH != 0 {
            return;
        }
        loop {
            while self.spi[u].fifo.len() < 4 && self.dma_active(u) {
                let ch = self.spi[u].dma;
                let (w, f) = self.dma_get(ch, link);
                self.spi[u].fifo.push_back(w);
                self.spi_dma_result(u, f, link);
            }
            if !self.tx_load_buffer(u) {
                break;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The next FIFO word into an empty TXSPI; true when it was loaded and the DMA goes on.
    fn tx_load_buffer(&mut self, u: usize) -> bool {
        let room = self.sr(u, STAT) & ST_TXS == 0 && self.sr(u, CTL) & TXFLSH == 0;
        if !room || self.spi[u].fifo.is_empty() {
            return false;
        }
        let w = self.spi[u].fifo.pop_front().unwrap();
        self.sr_set(u, TX, w);
        self.sr_or(u, STAT, ST_TXS);
        self.dma_active(u)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn spi_dma_try_start(&mut self, u: usize, link: &mut dyn CoreLink) {
        let dm = self.sr(u, DMAC);
        if dm & D_SPIDEN == 0 || self.dma_active(u) {
            return;
        }
        // chaining starts only with a non-zero chain pointer (HWR 16-29)
        if dm & D_SPICHEN != 0 && self.sr(u, CP) & 0x7FFFF == 0 {
            return;
        }
        let ch = self.spi[u].dma;
        self.dma[ch].chen = dm & D_SPICHEN != 0;
        self.dma[ch].active = true;
        self.spi[u].done_irq_pending = false;
        if dm & D_SPIRCV != 0 {
            self.rx_drain(u, link)
        } else {
            self.tx_fill(u, link)
        }
    }

    // ---- slave selects (HWR 16-16) ----

    // TRLC-LINKS: REQ-SIM-008
    fn flg_levels(&self, u: usize, in_transfer: bool) -> u32 {
        let (ctl, f) = (self.sr(u, CTL), self.sr(u, FLG));
        let mut lv = 0xF;
        if ctl & SPIEN == 0 || ctl & SPIMS == 0 {
            return lv;
        }
        let autos = ctl & CPHASE == 0 || ctl & AUTOSDS != 0;
        // automatic selects follow the transfer, manual ones FLGx (active low)
        let active = |n: u32| {
            if autos {
                in_transfer
            } else {
                f >> (8 + n) & 1 == 0
            }
        };
        for n in (0..4).filter(|&n| f >> n & 1 != 0) {
            if active(n) {
                lv &= !(1 << n);
            }
        }
        lv
    }

    // TRLC-LINKS: REQ-SIM-008
    fn drive_outputs(&mut self, u: usize, in_transfer: bool, link: &mut dyn CoreLink) {
        let ctl = self.sr(u, CTL);
        let master = ctl & SPIEN != 0 && ctl & SPIMS != 0;
        let lv = self.flg_levels(u, in_transfer);
        self.spi_drive_flags(u, (lv, master), link);
        self.spi_drive_bus(u, ctl, link);
        // master-side device selection
        let lv = if master { lv } else { 0xF };
        self.spi_select_peers(u, (lv, master), link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// SPI_FLGx levels `lv`, driven by a master on the enabled FLGx.
    fn spi_drive_flags(&mut self, u: usize, (lv, master): (u32, bool), link: &mut dyn CoreLink) {
        let f = self.sr(u, FLG);
        let (_, _, fl, flpb) = spi_sigs(u);
        let flg_en = if master { f & 0xF } else { 0 };
        for n in 0..4u16 {
            self.sru_set(fl + n, lv >> n & 1 != 0, link);
            self.sru_set(flpb + n, flg_en >> n & 1 != 0, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Pin enables: MOSI/CLK driven by a master, MISO by a selected slave (HWR 16-2); the
    /// idle clock level (CLKPL) on the clock output.
    fn spi_drive_bus(&mut self, u: usize, ctl: u32, link: &mut dyn CoreLink) {
        let (b, pb, _, _) = spi_sigs(u);
        let master = ctl & SPIEN != 0 && ctl & SPIMS != 0;
        let slave = ctl & SPIEN != 0 && ctl & SPIMS == 0;
        let ds = self.spi[u].ds;
        self.sru_set(pb, slave && ctl & DMISO == 0 && !ds, link);
        self.sru_set(pb + 1, master, link);
        self.sru_set(pb + 2, master, link);
        self.sru_set(b + 2, ctl & CLKPL != 0, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Tells the peers on SPI_FLG0..3 (selected by a low level in `lv`) and the bus-wide peer
    /// (selected while `master`) when their select changes.
    fn spi_select_peers(&mut self, u: usize, (lv, master): (u32, bool), link: &mut dyn CoreLink) {
        let now = self.now;
        for k in 0..5usize {
            let sel = if k < 4 { lv >> k & 1 == 0 } else { master };
            if sel == self.spi[u].selected[k] {
                continue;
            }
            self.spi[u].selected[k] = sel;
            let flg = if k < 4 { Some(k as u8) } else { None };
            if let Some(p) = link.spi_peer(u, flg) {
                p.select(now, sel);
            }
        }
    }

    // ---- word start / end shared by master and slave ----

    // TRLC-LINKS: REQ-SIM-008
    fn word_start(&mut self, u: usize, link: &mut dyn CoreLink) {
        let ctl = self.sr(u, CTL);
        let s = &mut self.spi[u];
        s.word_active = true;
        s.bits = 0;
        s.rxsr = 0;
        self.sr_clr(u, STAT, ST_SPIF | ST_SPIFE);
        // 8- to 16-bit packing: the low byte goes first, the next word uses bits 15-8
        // (HWR 16-22: 0xXXLMXXJK sends 0xJK then 0xLM); open question
        if ctl & PACKEN != 0 && self.spi[u].pack_half {
            self.spi[u].txsr = (self.spi[u].last_tx >> 16) & 0xFF;
            return;
        }
        if self.sr(u, STAT) & ST_TXS != 0 && ctl & TXFLSH == 0 {
            let t = self.sr(u, TX);
            self.spi[u].txsr = t;
            self.spi[u].last_tx = t;
            self.sr_clr(u, STAT, ST_TXS);
            if self.dma_tx_mode(u) {
                self.tx_fill(u, link);
            }
        } else {
            self.tx_underrun(u, ctl);
        }
        if ctl & PACKEN != 0 {
            self.spi[u].txsr &= 0xFF;
        }
        // TXSPI moved into the shift register: the TIMOD = 01 request rises now, a word time
        // before the next load (HWR 16-21: TXS clears when the buffer is loaded into the
        // shift register)
        self.spi_irq(u, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// No new data: TUNF, send zeros or the last word (HWR 16-23).
    fn tx_underrun(&mut self, u: usize, ctl: u32) {
        self.sr_or(u, STAT, ST_TUNF);
        if self.dma_tx_mode(u) {
            self.sr_or(u, DMAC, D_SPIUNF);
        }
        self.spi[u].txsr = if ctl & SENDZ != 0 {
            0
        } else {
            self.spi[u].last_tx
        };
    }

    // TRLC-LINKS: REQ-SIM-008
    fn rx_word(&mut self, u: usize, w: u32, link: &mut dyn CoreLink) {
        let ctl = self.sr(u, CTL);
        if ctl & RXFLSH != 0 {
            return;
        }
        let dma = self.dma_rx_mode(u) && self.sr(u, DMAC) & D_FIFOFLSH == 0;
        if dma && self.rx_word_dma(u, w, link) {
            return;
        }
        if self.sr(u, STAT) & ST_RXS == 0 {
            self.sr_set(u, RX, w);
            self.sr_or(u, STAT, ST_RXS);
        } else {
            self.rx_overrun(u, w, ctl);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// RXSPI still full: ROVF; GM overwrites it (HWR A-222).
    fn rx_overrun(&mut self, u: usize, w: u32, ctl: u32) {
        self.sr_or(u, STAT, ST_ROVF);
        if self.dma_rx_mode(u) {
            self.sr_or(u, DMAC, D_SPIOVF);
        }
        if ctl & GM != 0 {
            self.sr_set(u, RX, w);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Receive DMA: the word goes to memory directly or through the FIFO; false when the
    /// FIFO is full (the word then meets RXSPI).
    fn rx_word_dma(&mut self, u: usize, w: u32, link: &mut dyn CoreLink) -> bool {
        if self.dma_active(u) && self.spi[u].fifo.is_empty() {
            let ch = self.spi[u].dma;
            let f = self.dma_put(ch, w, link);
            self.spi_dma_result(u, f, link);
            return true;
        }
        if self.spi[u].fifo.len() < 4 {
            self.spi[u].fifo.push_back(w);
            self.rx_drain(u, link);
            return true;
        }
        false
    }

    // TRLC-LINKS: REQ-SIM-008
    fn word_end(&mut self, u: usize, link: &mut dyn CoreLink) {
        let ctl = self.sr(u, CTL);
        let wl = word_len(ctl);
        let w = self.spi[u].rxsr & mask(wl);
        self.spi[u].word_active = false;
        self.spi[u].bits = 0;
        if let Some(w) = self.rx_unpack(u, ctl, w) {
            self.rx_word(u, w, link);
        }
        self.sr_or(u, STAT, ST_SPIF);
        // external transfer complete (HWR 16-33)
        if timod(ctl) != 2 || (self.dma_rx_mode(u) && !self.dma_active(u)) {
            self.sr_or(u, STAT, ST_SPIFE);
        } else if self.tx_dma_drained(u) {
            self.sr_or(u, STAT, ST_SPIFE);
            if self.spi[u].done_irq_pending {
                self.spi[u].done_irq_pending = false;
                let s = self.spi[u].irq_src;
                self.irq_pulse(s, link);
            }
        }
        self.spi_irq(u, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The received word `w` with packing (two bytes into one word; None after the first)
    /// and sign extension (SGN without packing: open question 9).
    fn rx_unpack(&mut self, u: usize, ctl: u32, w: u32) -> Option<u32> {
        let wl = word_len(ctl);
        if ctl & PACKEN == 0 {
            let sgn = ctl & SGN != 0 && wl < 32;
            return Some(if sgn { sign_ext(w, wl) } else { w });
        }
        let x = if ctl & SGN != 0 {
            sign_ext(w, 8) & 0xFFFF
        } else {
            w
        };
        if !self.spi[u].pack_half {
            self.spi[u].pack_lo = x;
            self.spi[u].pack_half = true;
            return None;
        }
        self.spi[u].pack_half = false;
        Some((x << 16) | self.spi[u].pack_lo)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// With packing, the second byte of the current word is still to be transferred.
    fn pack_second(&self, u: usize) -> bool {
        self.sr(u, CTL) & PACKEN != 0 && self.spi[u].pack_half
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Transmit DMA done and every word sent.
    fn tx_dma_drained(&self, u: usize) -> bool {
        let idle = self.dma_tx_mode(u) && !self.dma_active(u) && !self.pack_second(u);
        idle && self.spi[u].fifo.is_empty() && self.sr(u, STAT) & ST_TXS == 0
    }

    // ---- slave side: the board clocks bits ----

    // TRLC-LINKS: REQ-SIM-008
    /// An external master clocks `nbits` (1..=32) bits into SPI (`unit` 0) or SPIB (1). `mosi`
    /// and the return value are in wire order (bit `nbits-1` first). Undriven MISO returns the
    /// float level (default all ones).
    pub fn spi_slave_xfer(
        &mut self,
        unit: usize,
        (mosi, nbits): (u32, u32),
        link: &mut dyn CoreLink,
    ) -> u32 {
        self.now = link.now();
        self.spi_slave_xfer_now(unit, (mosi, nbits), link)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// [`Adsp2146x::spi_slave_xfer`] for a frame that ended at `at`, which may lie behind the
    /// core's time (the core is inside one long instruction, e.g. a DDR2 access, when the
    /// board delivers the frame): the slave shifts during the stall, so the frame is
    /// processed with peripheral time `at` (MISO from the shift register then, requests
    /// raised then, seen by the core when the instruction ends). The peripheral clock does
    /// not move backwards past this call.
    pub fn spi_slave_xfer_at(
        &mut self,
        unit: usize,
        (at, mosi, nbits): (Ps, u32, u32),
        link: &mut dyn CoreLink,
    ) -> u32 {
        let after = self.now.max(link.now());
        self.now = at.min(link.now());
        let m = self.spi_slave_xfer_now(unit, (mosi, nbits), link);
        self.now = self.now.max(after);
        m
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Queues external-master frames on `unit`'s slave pins, each processed at its time
    /// (the time of its last clock edge) as a peripheral event, exactly as if
    /// [`Adsp2146x::spi_slave_xfer`] were called then. The board can then run the core once
    /// to the end of the burst; [`Adsp2146x::spi_slave_take_miso`] returns the MISO words of
    /// the frames processed so far, in order.
    pub fn spi_slave_xfer_block(&mut self, unit: usize, words: &[(Ps, u32)], nbits: u32) {
        let u = unit & 1;
        for &(at, w) in words {
            self.spi[u].slave_q.push_back((at.max(self.now), w, nbits));
        }
        self.spi_slave_sched(u);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// MISO words of the queued frames processed so far.
    pub fn spi_slave_take_miso(&mut self, unit: usize) -> Vec<u32> {
        std::mem::take(&mut self.spi[unit & 1].slave_miso)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn spi_slave_sched(&mut self, u: usize) {
        if self.spi[u].slave_ev.is_some() {
            return;
        }
        if let Some(&(at, _, _)) = self.spi[u].slave_q.front() {
            self.spi[u].slave_ev = Some(self.sched.at(at, Ev::SpiSlaveFrame(u as u8)));
            self.spi[u].slave_at = at;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn spi_slave_frame_event(&mut self, u: usize, link: &mut dyn CoreLink) {
        self.spi[u].slave_ev = None;
        if let Some((_, w, nb)) = self.spi[u].slave_q.pop_front() {
            let m = self.spi_slave_xfer_now(u, (w, nb), link);
            self.spi[u].slave_miso.push(m);
        }
        self.spi_slave_sched(u);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn spi_slave_xfer_now(
        &mut self,
        unit: usize,
        (mosi, nbits): (u32, u32),
        link: &mut dyn CoreLink,
    ) -> u32 {
        let u = unit & 1;
        // Both ports see the transfer when SRU2 routes their clock and MOSI inputs from the
        // same pins (HWR 10-28: SPI and SPIB inputs are routable): a slave pair may receive on
        // one port and transmit on the other. MISO comes from the port whose MISO output
        // drives a DPI pin buffer (open question 56).
        let route = |p: &Self, v: usize| {
            let (c, m) = if v == 1 {
                (dest::SPIB_CLK, dest::SPIB_MOSI)
            } else {
                (dest::SPI_CLK, dest::SPI_MOSI)
            };
            (p.sru_trace(c), p.sru_trace(m))
        };
        let mine = route(self, u);
        let other = 1 - u;
        let shared = route(self, other) == mine;
        let miso_u = self.spi_slave_unit(u, (mosi, nbits), link);
        if !shared {
            return miso_u;
        }
        let miso_o = self.spi_slave_unit(other, (mosi, nbits), link);
        let drives = |p: &Self, v: usize| {
            let s = if v == 1 {
                sig::SPIB_MISO
            } else {
                sig::SPI_MISO
            };
            (1..=14u16).any(|pin| p.sru_pin_source(crate::Port::Dpi, pin) == Some(s))
        };
        if !drives(self, u) && drives(self, other) {
            miso_o
        } else {
            miso_u
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn spi_slave_unit(
        &mut self,
        u: usize,
        (mosi, nbits): (u32, u32),
        link: &mut dyn CoreLink,
    ) -> u32 {
        if !(1..=32).contains(&nbits) {
            return 0;
        }
        let Some(active) = self.spi_slave_state(u) else {
            return self.spi[u].float & mask(nbits);
        };
        let mut miso = 0u32;
        for i in (0..nbits).rev() {
            let fl = self.spi[u].float >> i & 1;
            let ob = if active {
                self.spi_slave_bit(u, (mosi >> i & 1, fl), link)
            } else {
                fl
            };
            miso |= ob << i;
        }
        miso
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Whether the slave shifts (enabled, selected, clocked); None (reported) when the port
    /// is a master.
    fn spi_slave_state(&mut self, u: usize) -> Option<bool> {
        let ctl = self.sr(u, CTL);
        if ctl & SPIEN != 0 && ctl & SPIMS != 0 {
            self.info(format!(
                "{}: external master clocked a port configured as master",
                uname(u)
            ));
            return None;
        }
        Some(ctl & SPIEN != 0 && !self.spi[u].ds && !self.spi_clock_off(u))
    }

    // TRLC-LINKS: REQ-SIM-008
    /// One bit clocked by the external master: MOSI bit `mb` in, the MISO bit out (`fl`
    /// when MISO is disabled).
    fn spi_slave_bit(&mut self, u: usize, (mb, fl): (u32, u32), link: &mut dyn CoreLink) -> u32 {
        let ctl = self.sr(u, CTL);
        let wl = word_len(ctl);
        if !self.spi[u].word_active {
            self.word_start(u, link);
        }
        let s = &mut self.spi[u];
        let idx = if ctl & MSBF != 0 {
            wl - 1 - s.bits
        } else {
            s.bits
        };
        let ob = if ctl & DMISO != 0 {
            fl
        } else {
            s.txsr >> idx & 1
        };
        s.rxsr |= mb << idx;
        s.bits += 1;
        if s.bits == wl {
            self.word_end(u, link);
        }
        ob
    }

    // TRLC-LINKS: REQ-SIM-008
    /// MISO/MOSI level when undriven (bit pattern indexed like the transfer).
    pub fn spi_set_float(&mut self, unit: usize, level_bits: u32) {
        self.spi[unit & 1].float = level_bits;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The board drives the pin that SRU2 routes to SPI_DS_I / SPIB_DS_I (default DPI_P04 for
    /// SPI, HWR A-210). Active low.
    pub fn spi_set_ds(&mut self, unit: usize, level: bool, link: &mut dyn CoreLink) {
        let de = if unit & 1 == 1 {
            dest::SPIB_DS
        } else {
            dest::SPI_DS
        };
        let s = self.sru_dest_source(de);
        if (sig::DPI_PB1..sig::DPI_PB1 + 14).contains(&s) {
            self.set_pin(
                (crate::Port::Dpi, (s - sig::DPI_PB1 + 1) as u8),
                level,
                link,
            );
        } else {
            self.now = link.now();
            self.info(format!(
                "{}_DS_I is routed from signal {s}, not a DPI pin: board drive ignored",
                uname(unit)
            ));
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn spi_ds_change(&mut self, u: usize, level: bool, link: &mut dyn CoreLink) {
        let ctl = self.sr(u, CTL);
        self.spi[u].ds = level;
        if ctl & SPIEN != 0 && ctl & SPIMS != 0 {
            // master: SPI_DS_I low with ISSEN = multimaster error (HWR 16-31)
            if !level && ctl & ISSEN != 0 {
                self.spi_mme(u, link);
            }
        } else if level {
            self.spi_slave_deselected(u, ctl);
        }
        self.drive_outputs(u, false, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The slave select released: it resets the slave logic (HWR A-224).
    fn spi_slave_deselected(&mut self, u: usize, ctl: u32) {
        if self.spi[u].word_active {
            let m = format!(
                "{}: slave select released after {} of {} bits: word dropped",
                uname(u),
                self.spi[u].bits,
                word_len(ctl)
            );
            self.info(m);
            self.spi[u].word_active = false;
            self.spi[u].bits = 0;
        } else if ctl & CPHASE == 0 {
            self.spi[u].bits = 0;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Multimaster error: SPIMS and SPIEN clear, which disables the port (HWR 16-33), so the
    /// word in progress is given up with the buffers (A-224).
    fn spi_mme(&mut self, u: usize, link: &mut dyn CoreLink) {
        self.sr_clr(u, CTL, SPIMS | SPIEN);
        self.spi_disable(u);
        self.sr_or(u, STAT, ST_MME);
        self.sr_or(u, DMAC, D_SPIMME);
        self.info(format!(
            "{} multimaster error (SPI_DS_I asserted while master)",
            uname(u)
        ));
        self.spi_irq(u, link);
    }

    // ---- master side ----

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// SPICLK period in PCLK cycles: 4 x BAUDR (HWR 16-5, A-230).
    fn spiclk_pclks(&mut self, u: usize) -> u64 {
        let mut b = (self.sr(u, BAUD) >> 1) & 0x7FFF;
        if b < 2 {
            self.unimpl(format!(
                "{} BAUDR={b} (minimum 2, HWR A-230); using 2",
                uname(u)
            ));
            b = 2;
        }
        4 * b as u64
    }

    // TRLC-LINKS: REQ-SIM-011
    fn master_kick(&mut self, u: usize, link: &mut dyn CoreLink) {
        let ctl = self.sr(u, CTL);
        let master = ctl & SPIEN != 0 && ctl & SPIMS != 0;
        if self.spi[u].mev.is_some() || !master || self.spi_clock_off(u) {
            return;
        }
        self.word_start(u, link);
        self.drive_outputs(u, true, link);
        let per = self.spiclk_pclks(u);
        let t = self.pclk_ps(per * word_len(ctl) as u64);
        let at = self.now + t;
        self.spi[u].mev = Some(self.sched.at(at, Ev::SpiWordDone(u as u8)));
        self.spi[u].mev_at = at;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Whether an idle master starts its next word by itself: the second byte of a packed
    /// word (HWR 16-22), a TXSPI word written during the transfer with TIMOD = 01 (a transfer
    /// starts "upon write to TXSPI and previous transfer completed", HWR 16-14 table 16-6),
    /// or a DMA that goes on.
    fn master_continue(&self, u: usize) -> bool {
        let ctl = self.sr(u, CTL);
        if self.pack_second(u) {
            return true;
        }
        if timod(ctl) != 2 {
            return timod(ctl) == 1 && self.sr(u, STAT) & ST_TXS != 0;
        }
        if self.dma_tx_mode(u) {
            return self.sr(u, STAT) & ST_TXS != 0;
        }
        if self.dma_rx_mode(u) {
            // SPICLK runs until RXSPI and the DMA FIFO are full (HWR 16-27)
            if self.dma_active(u) {
                return true;
            }
            return !(self.spi[u].fifo.len() == 4 && self.sr(u, STAT) & ST_RXS != 0);
        }
        false
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn spi_master_gap_done(&mut self, u: usize, link: &mut dyn CoreLink) {
        self.spi[u].mev = None;
        if self.master_continue(u) {
            self.master_kick(u, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn spi_master_word_done(&mut self, u: usize, link: &mut dyn CoreLink) {
        self.spi[u].mev = None;
        let ctl = self.sr(u, CTL);
        let wl = word_len(ctl);
        let m = mask(wl);
        let txsr = self.spi[u].txsr & m;
        let wire = if ctl & MSBF != 0 {
            txsr
        } else {
            revbits(txsr, wl)
        };
        let input = if ctl & ILPBK != 0 {
            wire // internal loopback MOSI -> MISO (HWR A-226)
        } else {
            self.spi_master_exchange(u, (wire, wl), link)
        };
        self.spi[u].rxsr = if ctl & MSBF != 0 {
            input & m
        } else {
            revbits(input & m, wl)
        };
        self.word_end(u, link);
        self.drive_outputs(u, false, link);
        if self.master_continue(u) {
            self.spi_master_next(u, ctl, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The word `wire` (`wl` bits) to every selected peer; MISO is the wired-AND of their
    /// outputs (contention reported).
    fn spi_master_exchange(
        &mut self,
        u: usize,
        (wire, wl): (u32, u32),
        link: &mut dyn CoreLink,
    ) -> u32 {
        let m = mask(wl);
        let lv = self.flg_levels(u, true);
        let mode = self.spi_mode(u);
        let now = self.now;
        let mut acc = self.spi[u].float & m;
        let mut n = 0;
        for k in 0..5usize {
            if k < 4 && lv >> k & 1 != 0 {
                continue;
            }
            let flg = if k < 4 { Some(k as u8) } else { None };
            let Some(p) = link.spi_peer(u, flg) else {
                continue;
            };
            let w = sim_core::signal::SpiWord {
                at: now,
                mosi: wire,
                bits: wl as u8,
                mode,
            };
            acc &= p.exchange(w) & m;
            n += 1;
        }
        if n > 1 {
            self.info(format!(
                "{}: {n} devices selected at once (MISO contention)",
                uname(u)
            ));
        }
        acc
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The master's clock mode and rate.
    fn spi_mode(&mut self, u: usize) -> SpiMode {
        let ctl = self.sr(u, CTL);
        let pclks = self.spiclk_pclks(u);
        SpiMode {
            cpol: ctl & CLKPL != 0,
            cpha: ctl & CPHASE != 0,
            lsb_first: ctl & MSBF == 0,
            hz: self.pclk_hz() / pclks,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The next word after the word-to-word delay (HWR 16-18): T4 = 1.5 SPICLK + T3, T3 =
    /// 0.5 SPICLK, or STDC x SPICLK with WTWDEN; none in seamless mode (open question 11).
    fn spi_master_next(&mut self, u: usize, ctl: u32, link: &mut dyn CoreLink) {
        let per = self.spiclk_pclks(u);
        let stdc = (self.sr(u, BAUD) >> 20) & 0x3F;
        let gap2 = if ctl & SMLS != 0 {
            0
        } else if ctl & WTWDEN != 0 && stdc != 0 {
            3 * per + 2 * per * stdc as u64
        } else {
            4 * per
        };
        if gap2 == 0 {
            self.master_kick(u, link);
            return;
        }
        let at = self.now + self.pclk_ps(gap2) / 2;
        self.spi[u].mev = Some(self.sched.at(at, Ev::SpiGapDone(u as u8)));
        self.spi[u].mev_at = at;
    }

    // ---- registers ----

    // TRLC-LINKS: REQ-SIM-008
    /// [`Adsp2146x::iop_stable_until`] for a stored SPI register of `unit`: its value changes
    /// only in this port's master word and gap events, in the slave frame events of either
    /// port (both see a frame when SRU2 routes them from the same pins), at a core register
    /// write, or at a board input call. `Ps::MAX`: no such event scheduled.
    pub(crate) fn spi_stable_until(&self, unit: usize) -> Ps {
        let s = &self.spi[unit & 1];
        let mut t = s.mev.map_or(Ps::MAX, |_| s.mev_at);
        for p in &self.spi {
            if p.slave_ev.is_some() {
                t = t.min(p.slave_at);
            }
        }
        t
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn spi_read(&mut self, i: usize, link: &mut dyn CoreLink) -> Option<u32> {
        let u = self.r.regs[i].unit as usize;
        match self.r.regs[i].id as usize {
            RX => {
                let v = self.r.v(i);
                self.spi_rx_read(u, link);
                Some(v)
            }
            RXSH => Some(self.sr(u, RX)),
            DMAC => Some(self.dmac_status(u)),
            // SPIFLG.ISSS (bit 7) RO, keeps its reset value (open question 10)
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// RXSPI read: clears RXS (HWR 16-22) and lets a master go on; an initial dummy read
    /// starts a transfer.
    fn spi_rx_read(&mut self, u: usize, link: &mut dyn CoreLink) {
        let ctl = self.sr(u, CTL);
        let master = ctl & SPIMS != 0;
        if self.sr(u, STAT) & ST_RXS == 0 {
            self.spi_dummy_read(u, link);
            return;
        }
        self.spi_rx_taken(u, link);
        let more = timod(ctl) == 0 || (self.spi[u].mev.is_none() && self.master_continue(u));
        if master && more {
            self.master_kick(u, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A read of an empty RXSPI: in TIMOD 00 an idle master starts a transfer.
    fn spi_dummy_read(&mut self, u: usize, link: &mut dyn CoreLink) {
        let ctl = self.sr(u, CTL);
        let idle = timod(ctl) == 0 && !self.spi[u].word_active;
        if ctl & SPIMS != 0 && idle {
            self.master_kick(u, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// RXSPI emptied: the receive DMA drains its FIFO into it.
    fn spi_rx_taken(&mut self, u: usize, link: &mut dyn CoreLink) {
        self.sr_clr(u, STAT, ST_RXS);
        if self.dma_rx_mode(u) {
            self.rx_drain(u, link);
        }
        self.spi_irq(u, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn spi_write(&mut self, i: usize, v: u32, link: &mut dyn CoreLink) -> bool {
        let u = self.r.regs[i].unit as usize;
        let old = self.r.v(i);
        match self.r.regs[i].id as usize {
            CTL => self.spi_ctl_write((i, u), (old, v), link),
            STAT => self.spi_stat_write((i, u), v, link),
            TX => self.spi_tx_write((i, u), v, link),
            DMAC => self.spi_dmac_write((i, u), v, link),
            CP => {
                self.r.store(i, v);
                self.spi_dma_try_start(u, link);
                // the first DMA of the chain starts here (HWR 16-28)
                self.spi_master_dma_kick(u, link);
            }
            C => self.spi_count_write((i, u), v, link),
            _ => return false,
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    /// CSPI: re-arming the count restarts a DMA without toggling SPIDEN (HWR 16-35).
    fn spi_count_write(&mut self, (i, u): (usize, usize), v: u32, link: &mut dyn CoreLink) {
        self.r.store(i, v);
        if self.r.v(i) != 0 && self.sr(u, DMAC) & D_SPIDEN != 0 && !self.dma_active(u) {
            self.spi_dma_try_start(u, link);
            self.spi_master_dma_kick(u, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// SPICTL; enabling is refused after a multimaster error (HWR 16-31).
    fn spi_ctl_write(
        &mut self,
        (i, u): (usize, usize),
        (old, v): (u32, u32),
        link: &mut dyn CoreLink,
    ) {
        let v = if self.sr(u, STAT) & ST_MME != 0 {
            v & !(SPIEN | SPIMS)
        } else {
            v
        };
        self.r.store(i, v);
        let c = self.r.v(i);
        if old & SPIEN != 0 && c & SPIEN == 0 {
            self.spi_disable(u);
        }
        if c & TXFLSH != 0 {
            self.sr_clr(u, STAT, ST_TXS);
        }
        if c & RXFLSH != 0 {
            self.sr_clr(u, STAT, ST_RXS);
        }
        self.spi_ctl_checks(u, c);
        self.drive_outputs(u, false, link);
        self.spi_master_enable_check(u, (old, c), link);
        self.spi_master_dma_kick(u, link);
        self.spi_irq(u, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Becoming a master while selected (ISSEN, SPI_DS_I low) is a multimaster error.
    fn spi_master_enable_check(&mut self, u: usize, (old, c): (u32, u32), link: &mut dyn CoreLink) {
        let was_master = old & SPIEN != 0 && old & SPIMS != 0;
        let master = c & SPIEN != 0 && c & SPIMS != 0;
        let selected = c & ISSEN != 0 && !self.spi[u].ds;
        if master && !was_master && selected {
            self.spi_mme(u, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Disabling flushes the buffers and the internal logic (HWR A-224); no transfer in
    /// progress any more: SPIF reads as at reset (A-226, reset value 0x01; open question 51).
    fn spi_disable(&mut self, u: usize) {
        self.sr_clr(u, STAT, ST_TXS | ST_RXS);
        self.sr_or(u, STAT, ST_SPIF);
        let s = &mut self.spi[u];
        s.word_active = false;
        s.bits = 0;
        s.pack_half = false;
        if let Some(e) = s.mev.take() {
            self.sched.cancel(e);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Settings the model reports: PACKEN with WL != 8, ILPBK without SPIMS, OPD.
    fn spi_ctl_checks(&mut self, u: usize, c: u32) {
        if c & PACKEN != 0 && wlf(c) != 0 {
            self.unimpl(format!(
                "{} PACKEN with WL != 8 bits (HWR A-225 forbids)",
                uname(u)
            ));
        }
        if c & ILPBK != 0 && c & SPIMS == 0 {
            self.info("SPI ILPBK requires SPIMS (HWR A-226)");
        }
        if c & OPD != 0 {
            self.unimpl(format!("{} OPD (open drain): modelled as driven", uname(u)));
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// SPISTAT W1C: MME, TUNF, ROVF, TXCOL; they also clear SPIMME/SPIUNF/SPIOVF.
    fn spi_stat_write(&mut self, (i, u): (usize, usize), v: u32, link: &mut dyn CoreLink) {
        for (st, dm) in [(ST_TUNF, D_SPIUNF), (ST_ROVF, D_SPIOVF), (ST_MME, D_SPIMME)] {
            if v & st != 0 {
                self.sr_clr(u, DMAC, dm);
            }
        }
        self.r.clr(i, v & (ST_MME | ST_TUNF | ST_ROVF | ST_TXCOL));
        self.spi_irq(u, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// TXSPI: a write during transmit DMA is reported (HWR 16-27); TIMOD = 01 masters start.
    fn spi_tx_write(&mut self, (i, u): (usize, usize), v: u32, link: &mut dyn CoreLink) {
        let ctl = self.sr(u, CTL);
        if self.dma_tx_mode(u) && self.dma_active(u) {
            self.info(format!(
                "{}: core write to TXSPI during transmit DMA (HWR 16-27)",
                uname(u)
            ));
        }
        self.r.set(i, v);
        self.sr_or(u, STAT, ST_TXS);
        self.spi_irq(u, link);
        if timod(ctl) == 1 && ctl & SPIMS != 0 {
            self.master_kick(u, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// SPIDMAC: FIFOFLSH empties the FIFO; SPIDEN starts or stops the DMA.
    fn spi_dmac_write(&mut self, (i, u): (usize, usize), v: u32, link: &mut dyn CoreLink) {
        self.r.store(i, v);
        let dm = self.r.v(i);
        if dm & D_FIFOFLSH != 0 {
            self.spi[u].fifo.clear();
        }
        if dm & D_SPIDEN == 0 {
            if self.dma_active(u) {
                self.info(format!("{} DMA disabled while active", uname(u)));
            }
            let ch = self.spi[u].dma;
            self.dma[ch].active = false;
        } else {
            self.spi_dma_try_start(u, link);
            self.spi_master_dma_kick(u, link);
        }
        self.spi_irq(u, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn spi_master_dma_kick(&mut self, u: usize, link: &mut dyn CoreLink) {
        let ctl = self.sr(u, CTL);
        let master = ctl & SPIMS != 0 && ctl & SPIEN != 0;
        if master && timod(ctl) == 2 && self.master_continue(u) {
            self.master_kick(u, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn spi_reset(&mut self, u: usize, link: &mut dyn CoreLink) {
        let s = &mut self.spi[u];
        s.mev = None; // the scheduler was cleared by reset
        s.slave_ev = None;
        s.slave_q.clear();
        s.slave_miso.clear();
        s.word_active = false;
        s.bits = 0;
        s.fifo.clear();
        s.pack_half = false;
        s.last_tx = 0;
        s.done_irq_pending = false;
        let ch = s.dma;
        self.dma[ch].active = false;
        self.dma[ch].busy_until = 0;
        self.spi[u].ds = self.sru_dest_level(if u == 1 { dest::SPIB_DS } else { dest::SPI_DS });
        self.drive_outputs(u, false, link);
        self.spi_irq(u, link);
    }

    /// Boot presets (HWR 24-12..24-16, DS table 8), after every booting reset.
    // TRLC-LINKS: REQ-SIM-015
    pub(crate) fn boot_setup(&mut self, link: &mut dyn CoreLink) {
        if !self.spec().boot.supports(self.cfg.boot_cfg) {
            self.info(format!(
                "BOOT_CFG={} is reserved on {}",
                self.cfg.boot_cfg,
                self.spec().part_name
            ));
            return;
        }
        match self.cfg.boot_cfg {
            0 => self.boot_spi_slave(link),
            1 => self.boot_spi_master(link),
            2 => self.boot_ami(link),
            3 => return, // no boot: the core starts from internal ROM
            4 => self.boot_link_port(link),
            _ => return,
        }
        link.boot_idle();
    }

    // ENGMODEL-LINKS: TR-DSP-KERNEL-LOADED, EVT-DSP-SPI-BOOT
    // TRLC-LINKS: REQ-SIM-015
    /// SPI slave boot: tables 24-9, 24-10.
    fn boot_spi_slave(&mut self, link: &mut dyn CoreLink) {
        let ivt_nw = self.spec().mem.ivt_ram_nw;
        let words = self.spec().boot.kernel_words;
        self.iop_write(0x1000, 0x0000_4D22, link); // SPICTL
        self.sr_set(0, II, ivt_nw & 0x7FFFF);
        self.sr_set(0, IM, 1);
        self.sr_set(0, C, words);
        self.iop_write(0x1084, 0x0000_0007, link); // SPIDMAC: start
        self.info(format!(
            "boot: SPI slave, DMA of {words:#x} words to {ivt_nw:#x} armed"
        ));
    }

    // TRLC-LINKS: REQ-SIM-015
    /// SPI master boot: tables 24-6..24-8.
    fn boot_spi_master(&mut self, link: &mut dyn CoreLink) {
        let ivt_nw = self.spec().mem.ivt_ram_nw;
        let words = self.spec().boot.kernel_words;
        self.sr_set(0, BAUD, 0x64);
        self.sr_set(0, FLG, 0xFE01);
        self.sr_set(0, II, ivt_nw & 0x7FFFF);
        self.sr_set(0, IM, 1);
        self.sr_set(0, C, words);
        self.iop_write(0x1000, 0x0000_5D06, link); // SPI_FLG0_O selects the device
        match self.boot_spi_header(link) {
            Some(0xA5) => {
                self.iop_write(0x1084, 0x0000_0007, link);
                self.info(format!(
                    "boot: SPI master, header 0xA5 read, DMA of {words:#x} words to {ivt_nw:#x} armed"
                ));
            }
            Some(v) => self.info(format!(
                "boot: SPI master header read {v:#04x}, not 0xA5: boot aborted (HWR 24-14)"
            )),
            None => self.info("boot: SPI master, no device on SPI_FLG0: boot aborted"),
        }
    }

    // TRLC-LINKS: REQ-SIM-015
    /// Header (HWR 24-14): read opcode 0x03 and the 24-bit address 0 on the wire (0xC0
    /// shifted LSB first), then 8 bits that must read 0xA5 (a palindrome, so the bit order
    /// does not matter); open question 19. None without a device on SPI_FLG0.
    fn boot_spi_header(&mut self, link: &mut dyn CoreLink) -> Option<u32> {
        let hz = self.pclk_hz() / 100;
        let mode = SpiMode {
            cpol: true,
            cpha: true,
            lsb_first: true,
            hz,
        };
        let bit = sim_core::PS_PER_S / hz.max(1);
        let now = self.now;
        let p = link.spi_peer(0, Some(0))?;
        p.exchange(sim_core::signal::SpiWord {
            at: now + 32 * bit,
            mosi: 0x0300_0000,
            bits: 32,
            mode,
        });
        Some(p.exchange(sim_core::signal::SpiWord {
            at: now + 40 * bit,
            mosi: 0,
            bits: 8,
            mode,
        }))
    }

    // TRLC-LINKS: REQ-SIM-015
    /// AMI boot (8-bit, MS1): tables 24-2..24-5.
    fn boot_ami(&mut self, link: &mut dyn CoreLink) {
        let ivt_nw = self.spec().mem.ivt_ram_nw;
        let words = self.spec().boot.kernel_words;
        for (name, v) in [
            ("AMICTL1", 0x5C1),
            ("EPCTL", 0xF0),
            ("IIEP0", ivt_nw),
            ("IMEP0", 1),
            ("ICEP0", words),
            ("EIEP0", 0x0400_0000),
            ("EMEP0", 1),
        ] {
            let a = self.reg_addr(name).unwrap();
            self.iop_write(a, v, link);
        }
        // the EP DMA 0 completion wakes the boot kernel through P1I (open question 49)
        let i = self.r.lookup(0x2200).unwrap();
        let v = (self.r.v(i) & !(0x1F << 5)) | ((src::EPDM0 as u32) << 5);
        self.r.set(i, v);
        let a = self.reg_addr("DMAC0").unwrap();
        self.iop_write(a, 0x0100_0001, link);
        self.info(format!(
            "boot: AMI 8-bit from bank 1 (0x4000000), EP DMA of {words:#x} words to {ivt_nw:#x} armed"
        ));
    }

    // TRLC-LINKS: REQ-SIM-015
    /// Link port 0 boot: tables 24-11, 24-12; P1I is the LP0 interrupt (HWR 24-21).
    fn boot_link_port(&mut self, link: &mut dyn CoreLink) {
        let ivt_nw = self.spec().mem.ivt_ram_nw;
        let words = self.spec().boot.kernel_words;
        for (name, v) in [
            ("IILB0", ivt_nw),
            ("IMLB0", 1),
            ("CLB0", words),
            ("LCTL0", 0x403),
        ] {
            let a = self.reg_addr(name).unwrap();
            self.iop_write(a, v, link);
        }
        self.info(format!(
            "boot: link port 0, DMA of {words:#x} words to {ivt_nw:#x} armed"
        ));
    }
}
