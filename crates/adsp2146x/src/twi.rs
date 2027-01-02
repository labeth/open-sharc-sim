// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! Two-wire interface (I2C). HWR chapter 22, A-245..A-262.
//!
//! Byte-level model. Master mode: the address byte and each data byte take 9 SCL periods,
//! SCL = (CLKLOW + CLKHI) internal time-reference periods of PRESCALE PCLK (HWR 22-2,
//! A-245); a start or stop adds one SCL period. The addressed device is the board's
//! [`I2cTarget`] for that address (`CoreLink::twi_target`). Transmit/receive FIFOs of two
//! bytes, TWITXINT/TWIRXINT per TWIFIFOCTL, DCNT (0xFF = until TWISTOP), repeated start,
//! ANAK/DNAK/RERR/WERR errors, buffer hang (`iop_stall`). Slave mode: an external master on the
//! board drives the chip with [`Adsp2146x::twi_slave_event`] (address match, general call,
//! NAK, TWIDVAL transmit data, SINIT/SCOMP/SERR/SOVF). The TWII source (not routed by
//! default) and the DPI SIC input (DPI_INT_TWI) follow (TWIIRPTL & TWIIMASK).

use crate::irq::{src, DPI_INT_TWI};
use crate::regs::{Blk, RO, WO};
use crate::sru::sig;
use crate::{Adsp2146x, CoreLink, Ev};
use sim_core::sched::EventId;
use sim_core::signal::I2cEvent;
use sim_core::Ps;
use std::collections::VecDeque;

const DIV: u16 = 0;
const MITR: u16 = 1;
const SCTL: u16 = 2;
const SSTAT: u16 = 3;
const SADDR: u16 = 4;
const MCTL: u16 = 5;
const MSTAT: u16 = 6;
const MADDR: u16 = 7;
const IRPTL: u16 = 8;
const IMASK: u16 = 9;
const FIFOCTL: u16 = 10;
const FIFOSTAT: u16 = 11;
const TX8: u16 = 12;
const TX16: u16 = 13;
const RX8: u16 = 14;
const RX16: u16 = 15;
const NREG: usize = 16;

// TWIMCTL (table A-131)
const MEN: u32 = 1 << 0;
const MDIR: u32 = 1 << 2;
const STOP: u32 = 1 << 4;
const RSTART: u32 = 1 << 5;
const SDAOVR: u32 = 1 << 14;
const SCLOVR: u32 = 1 << 15;
// TWIMSTAT (table A-132)
const MPROG: u32 = 1 << 0;
const ANAK: u32 = 1 << 2;
const DNAK: u32 = 1 << 3;
const RERR: u32 = 1 << 4;
const WERR: u32 = 1 << 5;
const BUSY: u32 = 1 << 8;
// TWIIRPTL (table A-137)
const SINIT: u32 = 1 << 0;
const SCOMP: u32 = 1 << 1;
const SERR: u32 = 1 << 2;
const SOVF: u32 = 1 << 3;
const MCOM: u32 = 1 << 4;
const MERR: u32 = 1 << 5;
const TXINT: u32 = 1 << 6;
const RXINT: u32 = 1 << 7;
// TWISCTL (table A-133)
const SEN: u32 = 1 << 0;
const DVAL: u32 = 1 << 2;
const NAK: u32 = 1 << 3;
const GCE: u32 = 1 << 4;
// TWIFIFOCTL (table A-135)
const TXFLUSH: u32 = 1 << 0;
const RXFLUSH: u32 = 1 << 1;
const TXINT2: u32 = 1 << 2;
const RXINT2: u32 = 1 << 3;
const BHD: u32 = 1 << 4;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum Phase {
    #[default]
    Idle,
    /// address byte on the wire
    Addr,
    /// data bytes
    Data,
}

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct TwiState {
    reg: [usize; NREG],
    tx: VecDeque<u8>,
    rx: VecDeque<u8>,
    phase: Phase,
    ev: Option<EventId>,
    /// slave: addressed, direction (true = slave transmits)
    s_active: bool,
    s_tx: bool,
    /// a repeated start follows the current transfer
    rs_pending: bool,
    /// slave transmit: the master acknowledged the last byte (wants more)
    s_more: bool,
}

impl Adsp2146x {
    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn twi_init(&mut self) {
        let t: [(u16, &str, u32, u8); NREG] = [
            (DIV, "TWIDIV", 0xFFFF, 0),
            (MITR, "TWIMITR", 0xFF, 0),
            (SCTL, "TWISCTL", 0x1F, 0),
            (SSTAT, "TWISSTAT", 0, RO),
            (SADDR, "TWISADDR", 0x7F, 0),
            (MCTL, "TWIMCTL", 0xFFFF, 0),
            (MSTAT, "TWIMSTAT", 0, 0),
            (MADDR, "TWIMADDR", 0x7F, 0),
            (IRPTL, "TWIIRPTL", 0, 0),
            (IMASK, "TWIIMASK", 0xFF, 0),
            (FIFOCTL, "TWIFIFOCTL", 0x1F, 0),
            (FIFOSTAT, "TWIFIFOSTAT", 0, RO),
            (TX8, "TXTWI8", 0xFF, WO),
            (TX16, "TXTWI16", 0xFFFF, WO),
            (RX8, "RXTWI8", 0, RO),
            (RX16, "RXTWI16", 0, RO),
        ];
        for (id, name, wm, fl) in t {
            // app. B prints the transmit FIFOs as "TXTWI 8"/"TXTWI 16" at 0x4480/0x4484
            let addr = match name {
                "TXTWI8" => 0x4480,
                "TXTWI16" => 0x4484,
                _ => crate::appb::APPB.iter().find(|e| e.0 == name).unwrap().1,
            };
            self.twi.reg[id as usize] = self.r.add((addr, name), (0, wm, 0, fl), (Blk::Twi, id, 0));
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn twv(&self, id: u16) -> u32 {
        self.r.v(self.twi.reg[id as usize])
    }
    // TRLC-LINKS: REQ-SIM-008
    fn twset(&mut self, id: u16, v: u32) {
        let i = self.twi.reg[id as usize];
        self.r.set(i, v)
    }
    // TRLC-LINKS: REQ-SIM-008
    fn twi_or(&mut self, id: u16, b: u32) {
        let v = self.twv(id) | b;
        self.twset(id, v);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// One SCL period.
    fn twi_scl_ps(&self) -> Ps {
        let pre = (self.twv(MITR) & 0x7F).max(1) as u64;
        let d = self.twv(DIV);
        let n = ((d & 0xFF) + ((d >> 8) & 0xFF)).max(1) as u64;
        self.pclk_ps(pre * n)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn twi_irq(&mut self, link: &mut dyn CoreLink) {
        let l = self.twv(IRPTL) & self.twv(IMASK) & 0xFF != 0;
        self.irq_level(src::TWI, l, link);
        self.dpi_irq_event(DPI_INT_TWI, l, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// TX/RX FIFO service latches (TWITXINT/TWIRXINT, table A-137).
    fn twi_fifo_irqs(&mut self) {
        let fc = self.twv(FIFOCTL);
        let tx = self.twi.tx.len();
        let rx = self.twi.rx.len();
        let master_or_slave_tx = self.twi.phase != Phase::Idle || self.twi.s_active;
        let tx_room = if fc & TXINT2 != 0 { tx == 0 } else { tx < 2 };
        let rx_data = if fc & RXINT2 != 0 { rx == 2 } else { rx >= 1 };
        if master_or_slave_tx && tx_room {
            self.twi_or(IRPTL, TXINT);
        }
        if rx_data {
            self.twi_or(IRPTL, RXINT);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn twi_sched(&mut self, dt: Ps) {
        if let Some(e) = self.twi.ev.take() {
            self.sched.cancel(e);
        }
        let at = self.now + dt;
        self.twi.ev = Some(self.sched.at(at, Ev::Twi));
    }

    // TRLC-LINKS: REQ-SIM-008
    fn twi_start_master(&mut self, link: &mut dyn CoreLink) {
        if self.twv(MITR) & (1 << 7) == 0 {
            self.info("TWIMEN set with TWIMITR.TWIEN = 0: no transfer");
            return;
        }
        if self.pmctl1() & crate::sys::off::TWI != 0 {
            self.unimpl("TWI used with PMCTL1.TWIOFF set: no clock");
            return;
        }
        self.twi.phase = Phase::Addr;
        self.twi_or(MSTAT, MPROG | BUSY);
        // start + 9 bits of address/R-W/ACK
        let dt = self.twi_scl_ps() * 10;
        self.twi_sched(dt);
        self.twi_fifo_irqs();
        self.twi_irq(link);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn twi_end(&mut self, err: u32, link: &mut dyn CoreLink) {
        let now = self.now;
        let a = (self.twv(MADDR) & 0x7F) as u8;
        let mut dummy = 0u8;
        let ctl = self.twv(MCTL);
        let rs = ctl & RSTART != 0 && err == 0;
        if !rs {
            if let Some(t) = link.twi_target(a) {
                t.event(now, I2cEvent::Stop, &mut dummy);
            }
        }
        let st = self.twv(MSTAT) & !(MPROG | if rs { 0 } else { BUSY });
        self.twset(MSTAT, st | err);
        self.twi_or(IRPTL, if err != 0 { MERR } else { MCOM });
        self.twi.phase = Phase::Idle;
        // TWIMEN clears itself at the completion of a transfer (table A-131)
        if !rs {
            let c = self.twv(MCTL) & !MEN;
            self.twset(MCTL, c);
        } else {
            // repeated start: the next transfer begins with the then current MADDR, MDIR
            // and DCNT, one SCL period later
            let dt = self.twi_scl_ps();
            self.twi_sched(dt);
            self.twi.rs_pending = true;
        }
        self.twi_irq(link);
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn twi_event(&mut self, link: &mut dyn CoreLink) {
        self.twi.ev = None;
        if self.twi.rs_pending {
            self.twi.rs_pending = false;
            if self.twv(MCTL) & MEN != 0 {
                self.twi_start_master(link);
            }
            return;
        }
        match self.twi.phase {
            Phase::Addr => self.twi_addr_phase(link),
            Phase::Data => self.twi_data_phase(link),
            Phase::Idle => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The address byte went out: ACKed, the data bytes follow (or the transfer ends with
    /// a count of zero); NAKed, the transfer ends with ANAK.
    fn twi_addr_phase(&mut self, link: &mut dyn CoreLink) {
        let now = self.now;
        let ctl = self.twv(MCTL);
        let a = (self.twv(MADDR) & 0x7F) as u8;
        let read = ctl & MDIR != 0;
        let mut out = 0u8;
        let ack = match link.twi_target(a) {
            Some(t) => t.event(now, I2cEvent::Start { addr7: a, read }, &mut out),
            None => false,
        };
        if !ack {
            self.twi_end(ANAK, link);
            return;
        }
        self.twi.phase = Phase::Data;
        if (ctl >> 6) & 0xFF == 0 {
            self.twi_end(0, link);
            return;
        }
        let dt = self.twi_scl_ps() * 9;
        self.twi_sched(dt);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// One data byte transferred; the count goes down (0xFF: unlimited).
    fn twi_data_phase(&mut self, link: &mut dyn CoreLink) {
        let ctl = self.twv(MCTL);
        let a = (self.twv(MADDR) & 0x7F) as u8;
        let dcnt = (ctl >> 6) & 0xFF;
        let last = dcnt == 1 || ctl & STOP != 0;
        if !self.twi_master_byte((a, ctl & MDIR != 0), last, link) {
            return;
        }
        let counted = dcnt != 0xFF;
        if counted {
            let c = (ctl & !(0xFF << 6)) | ((dcnt - 1) << 6);
            self.twset(MCTL, c);
        }
        self.twi_fifo_irqs();
        if last || (counted && dcnt - 1 == 0) {
            self.twi_end(0, link);
            return;
        }
        let dt = self.twi_scl_ps() * 9;
        self.twi_sched(dt);
        self.twi_irq(link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// One byte to (`read`: from) the target at `a`; false when the transfer ended in error.
    fn twi_master_byte(
        &mut self,
        (a, read): (u8, bool),
        last: bool,
        link: &mut dyn CoreLink,
    ) -> bool {
        if read {
            self.twi_master_rx(a, last, link)
        } else {
            self.twi_master_tx(a, link)
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Master receive of one byte (the controller NAKs the last); false (WERR) when the
    /// receive FIFO is full.
    fn twi_master_rx(&mut self, a: u8, last: bool, link: &mut dyn CoreLink) -> bool {
        if self.twi.rx.len() >= 2 {
            self.twi_end(WERR, link);
            return false;
        }
        let now = self.now;
        let mut out = 0u8;
        if let Some(t) = link.twi_target(a) {
            t.event(now, I2cEvent::Read { ack: !last }, &mut out);
        } else {
            out = 0xFF;
        }
        self.twi.rx.push_back(out);
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Master transmit of one byte; false on an empty FIFO (RERR) or a NAK (DNAK).
    fn twi_master_tx(&mut self, a: u8, link: &mut dyn CoreLink) -> bool {
        let Some(b) = self.twi.tx.pop_front() else {
            self.twi_end(RERR, link);
            return false;
        };
        let now = self.now;
        let mut out = 0u8;
        let ack = match link.twi_target(a) {
            Some(t) => t.event(now, I2cEvent::Write(b), &mut out),
            None => false,
        };
        if !ack {
            self.twi_end(DNAK, link);
        }
        ack
    }

    // TRLC-LINKS: REQ-SIM-008
    /// An external I2C master on the board addresses the TWI as a slave. Returns the ACK for
    /// Start/Write and the byte for Read (through `out`).
    pub fn twi_slave_event(&mut self, ev: I2cEvent, out: &mut u8, link: &mut dyn CoreLink) -> bool {
        self.now = link.now();
        let sctl = self.twv(SCTL);
        if self.twv(MITR) & (1 << 7) == 0 || sctl & SEN == 0 {
            return false;
        }
        // None: not for this slave (no status update)
        let ack = match ev {
            I2cEvent::Start { addr7, read } => self.twi_slave_start((addr7, read), sctl),
            I2cEvent::Write(b) => self.twi_slave_rx(b, sctl),
            I2cEvent::Read { ack } => self.twi_slave_tx(ack, sctl, out),
            I2cEvent::Stop => {
                self.twi_slave_stop();
                Some(false)
            }
        };
        let Some(ack) = ack else {
            return false;
        };
        self.twi_fifo_irqs();
        self.twi_irq(link);
        ack
    }

    // TRLC-LINKS: REQ-SIM-008
    fn twi_slave_start(&mut self, (addr7, read): (u8, bool), sctl: u32) -> Option<bool> {
        let gc = addr7 == 0 && sctl & GCE != 0;
        if addr7 != (self.twv(SADDR) & 0x7F) as u8 && !gc {
            self.twi.s_active = false;
            return None;
        }
        if self.twv(IRPTL) & SCOMP != 0 {
            self.twi_or(IRPTL, SOVF);
        }
        self.twi.s_active = true;
        self.twi.s_tx = read;
        self.twset(SSTAT, u32::from(read) | (u32::from(gc) << 1));
        self.twi_or(IRPTL, SINIT);
        Some(true)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn twi_slave_rx(&mut self, b: u8, sctl: u32) -> Option<bool> {
        if !self.twi.s_active {
            return None;
        }
        if self.twi.rx.len() >= 2 {
            self.info("TWI slave receive FIFO full (the clock would be stretched)");
        }
        self.twi.rx.push_back(b);
        Some(sctl & NAK == 0)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn twi_slave_tx(&mut self, ack: bool, sctl: u32, out: &mut u8) -> Option<bool> {
        if !self.twi.s_active {
            return None;
        }
        self.twi.s_more = ack;
        *out = if sctl & DVAL != 0 {
            self.twi.tx.pop_front().unwrap_or_else(|| {
                self.info("TWI slave transmit with an empty FIFO (the clock would be stretched)");
                0xFF
            })
        } else {
            0xFF
        };
        Some(true)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn twi_slave_stop(&mut self) {
        if self.twi.s_active {
            self.twi_or(IRPTL, SCOMP);
            // stop while the slave transmitter still had to send (HWR 22-8)
            if self.twi.s_tx && self.twi.s_more {
                self.twi_or(IRPTL, SERR);
            }
        }
        self.twi.s_active = false;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    pub(crate) fn twi_stall(&self, id: u16) -> bool {
        if self.twv(FIFOCTL) & BHD != 0 {
            return false;
        }
        match id {
            TX8 => self.twi.tx.len() >= 2,
            TX16 => !self.twi.tx.is_empty(),
            RX8 => self.twi.rx.is_empty(),
            RX16 => self.twi.rx.len() < 2,
            _ => false,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn twi_read(&mut self, i: usize, link: &mut dyn CoreLink) -> Option<u32> {
        let id = self.r.regs[i].id;
        let v = match id {
            FIFOSTAT => {
                let s = |n: usize| [0u32, 1, 3][n.min(2)];
                s(self.twi.tx.len()) | s(self.twi.rx.len()) << 2
            }
            MSTAT => {
                let mut v = self.twv(MSTAT);
                // line sense: the pins as seen through SRU2 (0 = inactive one)
                v |= u32::from(!self.sru_dest_level(crate::sru::dest::TWI_DATA)) << 6;
                v |= u32::from(!self.sru_dest_level(crate::sru::dest::TWI_CLK)) << 7;
                v
            }
            RX8 => {
                let b = self.twi.rx.pop_front().unwrap_or(0) as u32;
                self.twi_fifo_irqs();
                self.twi_irq(link);
                b
            }
            RX16 => {
                let lo = self.twi.rx.pop_front().unwrap_or(0) as u32;
                let hi = self.twi.rx.pop_front().unwrap_or(0) as u32;
                self.twi_irq(link);
                lo | hi << 8
            }
            _ => return None,
        };
        Some(v)
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn twi_write(&mut self, i: usize, v: u32, link: &mut dyn CoreLink) -> bool {
        let id = self.r.regs[i].id;
        let old = self.r.v(i);
        match id {
            IRPTL => {
                self.r.clr(i, v & 0xFF); // RW1C
            }
            MSTAT => {
                self.r.clr(i, v & (0x3E)); // LOST, ANAK, DNAK, RERR, WERR: RW1C
            }
            TX8 | TX16 => self.twi_tx_write(id, v),
            FIFOCTL => self.twi_fifoctl_write(i, v),
            MCTL => self.twi_mctl_write(i, (old, v), link),
            MITR => self.twi_mitr_write(i, v),
            _ => return false,
        }
        self.twi_irq(link);
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    /// TWIFIFOCTL: the flush bits empty the FIFOs and read back 0.
    fn twi_fifoctl_write(&mut self, i: usize, v: u32) {
        self.r.store(i, v & !(TXFLUSH | RXFLUSH));
        if v & TXFLUSH != 0 {
            self.twi.tx.clear();
        }
        if v & RXFLUSH != 0 {
            self.twi.rx.clear();
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// TXTWI8 (one byte if there is room) or TXTWI16 (replaces the FIFO with two bytes).
    fn twi_tx_write(&mut self, id: u16, v: u32) {
        if id == TX16 {
            self.twi.tx.clear();
            self.twi.tx.push_back(v as u8);
            self.twi.tx.push_back((v >> 8) as u8);
        } else if self.twi.tx.len() < 2 {
            self.twi.tx.push_back(v as u8);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// TWIMCTL: the SDA/SCL overrides; TWIMEN starts a transfer, clearing it aborts one.
    fn twi_mctl_write(&mut self, i: usize, (old, v): (u32, u32), link: &mut dyn CoreLink) {
        self.r.store(i, v);
        self.sru_set(sig::TWI_DATA_PBEN, v & SDAOVR != 0, link);
        self.sru_set(sig::TWI_CLK_PBEN, v & SCLOVR != 0, link);
        if v & MEN != 0 && old & MEN == 0 && self.twi.phase == Phase::Idle {
            self.twi_start_master(link);
        } else if v & MEN == 0 && (self.twi.phase != Phase::Idle || self.twi.rs_pending) {
            self.twi_abort();
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// TWIMEN cleared during a transfer: it is aborted, the master logic is reset and the
    /// lines are released (HWR A-248), so no transfer is in progress (A-251) and the bus is
    /// free (A-252). The write-1-to-clear status bits stay.
    fn twi_abort(&mut self) {
        self.info("TWIMEN cleared during a transfer: aborted");
        self.twi.phase = Phase::Idle;
        self.twi.rs_pending = false;
        if let Some(e) = self.twi.ev.take() {
            self.sched.cancel(e);
        }
        let st = self.twv(MSTAT) & !(MPROG | BUSY);
        self.twset(MSTAT, st);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// TWIMITR: the prescaled time reference should be 10 MHz (HWR 22-14).
    fn twi_mitr_write(&mut self, i: usize, v: u32) {
        self.r.store(i, v);
        let pre = v & 0x7F;
        if v & (1 << 7) == 0 || pre == 0 {
            return;
        }
        let tref = self.pclk_hz() / pre as u64;
        if !(9_000_000..=11_000_000).contains(&tref) {
            self.info(format!(
                "TWI time reference PCLK/{pre} = {tref} Hz (should be 10 MHz, HWR 22-14)"
            ));
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn twi_reset(&mut self) {
        let reg = self.twi.reg;
        self.twi = TwiState {
            reg,
            ..Default::default()
        };
    }
}
