// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! Link ports LP0/LP1. HWR chapter 5, A-61..A-64.
//!
//! Word-level model of the LCLK/LACK handshake between two chips: a transmitter sends one
//! 32-bit word in 4 LCLK cycles (one byte per cycle, least significant byte first, HWR 5-15),
//! LCLK = CCLK / LCKR ratio (2, 2.5, 3, 4; HWR 5-2). The word is offered to the board's
//! [`LinkPeer`] (`CoreLink::link_peer`), which delivers it to the other chip with
//! [`Adsp2146x::lp_receive`]; a full or disabled receiver refuses it (LACK low) and the
//! transmitter holds the word until the receiver calls [`Adsp2146x::lp_ready`] through its own
//! peer. Each side buffers two words plus the shift register (HWR 5-16). Core and DMA
//! (standard, chained) transfers, LSTATx status with read-to-clear interrupt bits, link service
//! requests (LTRQ/LRRQ) on a disabled port, buffer hang. LP0I/LP1I are not routed by default.

use crate::dma::{self, DmaCh};
use crate::irq::src;
use crate::regs::{Blk, RO};
use crate::{Adsp2146x, CoreLink, Ev};
use sim_core::sched::EventId;
use sim_core::Ps;
use std::collections::VecDeque;

/// The other end of a link port, provided by the board.
pub trait LinkPeer {
    /// This chip's transmitter completed word `w` at `at`. Return false when the receiver
    /// does not accept it (LACK low); the word is offered again after `lp_ready` is called.
    fn send(&mut self, at: Ps, w: u32) -> bool;
    /// This chip's receiver has room again (LACK asserted).
    fn ready(&mut self, at: Ps);
}

const LCTL: u16 = 0;
const LSTAT: u16 = 1;
const TXLB: u16 = 2;
const RXLB: u16 = 3;
const RXOUT: u16 = 4;
const RXIN: u16 = 5;
const TXOUT: u16 = 6;
const TXIN: u16 = 7;
const LSTATSH: u16 = 8;
const II: u16 = 9;
const IM: u16 = 10;
const C: u16 = 11;
const CP: u16 = 12;
const NREG: usize = 13;

// LCTLx (table A-31)
const LEN: u32 = 1 << 0;
const LDEN: u32 = 1 << 1;
const LCHEN: u32 = 1 << 2;
const LTRAN: u32 = 1 << 3;
const LP_BHD: u32 = 1 << 7;
const LTRQ_MSK: u32 = 1 << 8;
const LRRQ_MSK: u32 = 1 << 9;
const DMACH_MSK: u32 = 1 << 10;
const LPIT_MSK: u32 = 1 << 11;
const EXTTX_MSK: u32 = 1 << 12;
// LSTATx (table A-32)
const LTRQ: u32 = 1 << 0;
const LRRQ: u32 = 1 << 1;
const DMACH_IRPT: u32 = 1 << 2;
const LPIT: u32 = 1 << 3;
const EXTTXFR_DONE: u32 = 1 << 4;

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Lp {
    reg: [usize; NREG],
    dma: usize,
    q: VecDeque<u32>,
    /// transmitter: word in the shift register, being sent or waiting for LACK
    shift: Option<u32>,
    /// the receiver refused the last offer
    stalled: bool,
    ev: Option<EventId>,
    /// latched ROC status bits
    stat: u32,
    last_rx: u32,
    /// the receiver told its peer it was full
    rx_refused: bool,
}

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct LpState {
    lp: [Lp; 2],
}

/// Register names (around the port number) in id order.
const LP_REG_NAMES: [(&str, &str); NREG] = [
    ("LCTL", ""),
    ("LSTAT", ""),
    ("TXLB", ""),
    ("RXLB", ""),
    ("RXLB", "_OUT_SHADOW"),
    ("RXLB", "_IN_SHADOW"),
    ("TXLB", "_OUT_SHADOW"),
    ("TXLB", "_IN_SHADOW"),
    ("LSTAT", "_SHADOW"),
    ("IILB", ""),
    ("IMLB", ""),
    ("CLB", ""),
    ("CPLB", ""),
];

// TRLC-LINKS: REQ-SIM-008
/// Write mask and flags of register `id`.
fn lp_reg_spec(id: u16) -> (u32, u8) {
    match id {
        LCTL => (0x1FCF, 0),
        TXLB => (0xFFFF_FFFF, 0),
        II => (0x7FFFF, 0),
        IM | C => (0xFFFF, 0),
        CP => (0xFFFFF, 0),
        _ => (0, RO),
    }
}

impl Adsp2146x {
    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn lp_init(&mut self) {
        for n in 0..2usize {
            let reg = self.lp_add_regs(n);
            let ch = self.dma_new(DmaCh {
                ii: reg[II as usize],
                im: reg[IM as usize],
                c: reg[C as usize],
                cp: Some(reg[CP as usize]),
                tcb: vec![
                    reg[CP as usize],
                    reg[C as usize],
                    reg[IM as usize],
                    reg[II as usize],
                ],
                tcb_cyc: 26,
                req: crate::arb::Req::new(crate::arb::grp::K, n as u8),
                ..Default::default()
            });
            self.lp.lp[n].reg = reg;
            self.lp.lp[n].dma = ch;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The registers of link port `n`, in id order.
    fn lp_add_regs(&mut self, n: usize) -> [usize; NREG] {
        let mut reg = [0usize; NREG];
        for (k, (pre, post)) in LP_REG_NAMES.iter().enumerate() {
            // app. B misprints LP1's TX input shadow as "TXLB1_IN_"
            let name = format!("{pre}{n}{post}");
            let addr = crate::appb::APPB
                .iter()
                .find(|e| e.0 == name.as_str())
                .unwrap()
                .1;
            let id = k as u16;
            let (wm, fl) = lp_reg_spec(id);
            reg[k] = self
                .r
                .add((addr, name), (0, wm, 0, fl), (Blk::Lp, id, n as u8));
        }
        reg
    }

    // TRLC-LINKS: REQ-SIM-008
    fn lv(&self, n: usize, id: u16) -> u32 {
        self.r.v(self.lp.lp[n].reg[id as usize])
    }

    // TRLC-LINKS: REQ-SIM-008
    fn lp_word_ps(&self) -> Ps {
        let (num, den) = self.lp_clk();
        // 4 LCLK cycles per word
        (4u128 * den as u128 * sim_core::PS_PER_S as u128 / num.max(1) as u128) as Ps
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Link traffic in flight, for the board's co-simulation lead: `Some(one word time)` (4
    /// LCLK periods at the current LCKR, HWR 5-2) while an enabled port has a transfer
    /// pending or in progress: a word in the transmit buffer or shift register, an active
    /// transmit or receive DMA, an unread receive buffer, or a word the receiver refused
    /// (LACK low). `None` when every port is idle or disabled.
    pub fn lp_activity(&self) -> Option<Ps> {
        let busy = (0..2).any(|n| self.lp_busy(n));
        busy.then(|| self.lp_word_ps())
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Port `n` enabled with a transfer pending or in progress (see `lp_activity`).
    fn lp_busy(&self, n: usize) -> bool {
        let ctl = self.lv(n, LCTL);
        if ctl & LEN == 0 {
            return false;
        }
        let x = &self.lp.lp[n];
        let dma = ctl & LDEN != 0 && self.dma[x.dma].active;
        let held = x.shift.is_some() || !x.q.is_empty();
        held || x.rx_refused || dma
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A word that can actually cross a link: `Some(one word time)` while an enabled
    /// transmitter holds a word in its buffer or shift register (being sent, or held by LACK
    /// low). An active transmit DMA keeps its buffer filled, so it counts while it has words
    /// left; an armed receive DMA, an empty chain or unread receive data do not.
    pub fn lp_tx_pending(&self) -> Option<Ps> {
        let busy = (0..2).any(|n| {
            let ctl = self.lv(n, LCTL);
            let x = &self.lp.lp[n];
            ctl & (LEN | LTRAN) == LEN | LTRAN && (x.shift.is_some() || !x.q.is_empty())
        });
        busy.then(|| self.lp_word_ps())
    }

    // TRLC-LINKS: REQ-SIM-008
    fn lp_irq(&mut self, n: usize, link: &mut dyn CoreLink) {
        let ctl = self.lv(n, LCTL);
        let st = self.lp.lp[n].stat;
        let status = [
            (LTRQ, LTRQ_MSK),
            (LRRQ, LRRQ_MSK),
            (DMACH_IRPT, DMACH_MSK),
            (LPIT, LPIT_MSK),
            (EXTTXFR_DONE, EXTTX_MSK),
        ]
        .iter()
        .any(|&(b, m)| st & b != 0 && ctl & m != 0);
        let l = status || self.lp_core_request(n, ctl);
        self.irq_level(if n == 0 { src::LP0 } else { src::LP1 }, l, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Core buffer service request (HWR 5-19): receive not empty / transmit not full.
    fn lp_core_request(&self, n: usize, ctl: u32) -> bool {
        if ctl & LEN == 0 || ctl & LDEN != 0 {
            return false;
        }
        let x = &self.lp.lp[n];
        if ctl & LTRAN != 0 {
            x.q.len() + (x.shift.is_some() as usize) < 3
        } else {
            !x.q.is_empty()
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn lp_tx_kick(&mut self, n: usize, link: &mut dyn CoreLink) {
        let ctl = self.lv(n, LCTL);
        if ctl & (LEN | LTRAN) != LEN | LTRAN {
            return;
        }
        self.lp_dma_fill(n, link);
        let x = &mut self.lp.lp[n];
        if x.shift.is_none() {
            x.shift = x.q.pop_front();
        }
        let ready = x.shift.is_some() && x.ev.is_none() && !x.stalled;
        if ready && !self.lp_tx_start(n) {
            return;
        }
        self.lp_dma_fill(n, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The word in the shift register goes out (one word time); false when the port's clock
    /// is shut down.
    fn lp_tx_start(&mut self, n: usize) -> bool {
        let off = if n == 0 {
            crate::sys::off::LP0
        } else {
            crate::sys::off::LP1
        };
        if self.pmctl1() & off != 0 {
            self.unimpl(format!(
                "link port {n} used with its PMCTL1 clock shutdown set"
            ));
            return false;
        }
        let at = self.now + self.lp_word_ps();
        self.lp.lp[n].ev = Some(self.sched.at(at, Ev::Lp(n as u8)));
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    fn lp_dma_fill(&mut self, n: usize, link: &mut dyn CoreLink) {
        let ch = self.lp.lp[n].dma;
        while self.lv(n, LCTL) & LDEN != 0 && self.dma[ch].active && self.lp.lp[n].q.len() < 2 {
            let (w, f) = self.dma_get(ch, link);
            self.lp.lp[n].q.push_back(w);
            self.lp_dma_flags(n, f, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn lp_dma_flags(&mut self, n: usize, f: u32, link: &mut dyn CoreLink) {
        if f & dma::IRQ != 0 {
            self.lp.lp[n].stat |= DMACH_IRPT;
            self.lp_irq(n, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn lp_word_done(&mut self, n: usize, link: &mut dyn CoreLink) {
        self.lp.lp[n].ev = None;
        let Some(w) = self.lp.lp[n].shift else { return };
        let at = self.now;
        let accepted = match link.link_peer(n) {
            Some(p) => p.send(at, w),
            None => false,
        };
        if !accepted {
            // LACK low: LCLK stays high, the word is held (HWR 5-4)
            self.lp.lp[n].stalled = true;
            return;
        }
        self.lp.lp[n].shift = None;
        self.lp.lp[n].stalled = false;
        let ch = self.lp.lp[n].dma;
        let dma_busy = self.lv(n, LCTL) & LDEN != 0 && self.dma[ch].active;
        if self.lp.lp[n].q.is_empty() && !dma_busy {
            self.lp.lp[n].stat |= EXTTXFR_DONE;
        }
        self.lp_tx_kick(n, link);
        self.lp_irq(n, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The other chip's transmitter sends word `w` to link port `lp`. Returns false (LACK
    /// low) when the receiver is full or not enabled as receiver; a disabled port then
    /// latches a link service receive request (LRRQ, HWR 5-10).
    pub fn lp_receive(&mut self, lp: usize, w: u32, link: &mut dyn CoreLink) -> bool {
        self.now = link.now();
        self.lp_receive_now(lp, w, link)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// [`Adsp2146x::lp_receive`] for a word that arrived at `at`, which may lie behind the
    /// core's time (the core is inside one long instruction when the board delivers it): the
    /// receiver works on during the stall, so the word is taken with peripheral time `at`
    /// (receive DMA from then, interrupts seen when the instruction ends). The peripheral
    /// clock does not move backwards past this call.
    pub fn lp_receive_at(
        &mut self,
        lp: usize,
        (at, w): (Ps, u32),
        link: &mut dyn CoreLink,
    ) -> bool {
        let after = self.now.max(link.now());
        self.now = at.min(link.now());
        let r = self.lp_receive_now(lp, w, link);
        self.now = self.now.max(after);
        r
    }

    // TRLC-LINKS: REQ-SIM-008
    fn lp_receive_now(&mut self, lp: usize, w: u32, link: &mut dyn CoreLink) -> bool {
        let n = lp & 1;
        let ctl = self.lv(n, LCTL);
        if ctl & LEN == 0 {
            self.lp.lp[n].stat |= LRRQ;
            self.lp.lp[n].rx_refused = true;
            self.lp_irq(n, link);
            return false;
        }
        if ctl & LTRAN != 0 {
            self.info(format!(
                "link port {n}: word offered while configured as transmitter"
            ));
            return false;
        }
        if self.lp.lp[n].q.len() >= 2 {
            self.lp.lp[n].rx_refused = true;
            return false;
        }
        self.lp.lp[n].q.push_back(w);
        self.lp_rx_drain(n, link);
        self.lp_irq(n, link);
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The other chip's receiver has room again (its LACK rose): retry a held word; on a
    /// disabled port this is a link service transmit request (LTRQ).
    pub fn lp_ready(&mut self, lp: usize, link: &mut dyn CoreLink) {
        self.now = link.now();
        let n = lp & 1;
        if self.lv(n, LCTL) & LEN == 0 {
            self.lp.lp[n].stat |= LTRQ;
            self.lp_irq(n, link);
            return;
        }
        if self.lp.lp[n].stalled {
            self.lp.lp[n].stalled = false;
            // the word follows after the transmitter samples LACK: 4 LCLK cycles
            let at = self.now + self.lp_word_ps();
            self.lp.lp[n].ev = Some(self.sched.at(at, Ev::Lp(n as u8)));
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn lp_rx_drain(&mut self, n: usize, link: &mut dyn CoreLink) {
        let ch = self.lp.lp[n].dma;
        if self.lv(n, LCTL) & LTRAN != 0 {
            return;
        }
        while self.lv(n, LCTL) & LDEN != 0 && self.dma[ch].active && !self.lp.lp[n].q.is_empty() {
            let w = self.lp.lp[n].q.pop_front().unwrap();
            let f = self.dma_put(ch, w, link);
            self.lp_dma_flags(n, f, link);
        }
        self.lp_rx_space(n, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn lp_rx_space(&mut self, n: usize, link: &mut dyn CoreLink) {
        if self.lp.lp[n].rx_refused && self.lp.lp[n].q.len() < 2 && self.lv(n, LCTL) & LEN != 0 {
            self.lp.lp[n].rx_refused = false;
            let at = self.now;
            if let Some(p) = link.link_peer(n) {
                p.ready(at);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    pub(crate) fn lp_stall(&self, n: usize, id: u16) -> bool {
        let ctl = self.lv(n, LCTL);
        if ctl & LP_BHD != 0 || ctl & LEN == 0 {
            return false;
        }
        let x = &self.lp.lp[n];
        match id {
            TXLB => x.q.len() >= 2,
            RXLB => x.q.is_empty(),
            _ => false,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn lp_read(&mut self, i: usize, link: &mut dyn CoreLink) -> Option<u32> {
        let n = self.r.regs[i].unit as usize;
        let id = self.r.regs[i].id;
        let stat = self.lp_stat(n);
        let v = match id {
            LSTAT => {
                // the interrupt bits are read-to-clear (table A-32)
                self.lp.lp[n].stat = 0;
                self.lp_irq(n, link);
                stat
            }
            LSTATSH => stat,
            RXLB => self.lp_rx_read(n, link),
            _ => return self.lp_shadow(n, id),
        };
        Some(v)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The buffer shadow registers (no side effects).
    fn lp_shadow(&self, n: usize, id: u16) -> Option<u32> {
        let x = &self.lp.lp[n];
        Some(match id {
            RXIN => x.q.front().copied().unwrap_or(0),
            RXOUT => x.last_rx,
            TXIN => x.q.back().copied().unwrap_or(0),
            TXOUT => x.shift.unwrap_or(0),
            _ => return None,
        })
    }

    // TRLC-LINKS: REQ-SIM-008
    /// LSTAT: the latched bits, the buffer status and the shift register.
    fn lp_stat(&self, n: usize) -> u32 {
        let x = &self.lp.lp[n];
        let ffst = match x.q.len() {
            0 => 0,
            1 => 2,
            _ => 3,
        };
        x.stat | ffst << 5 | u32::from(x.shift.is_some()) << 8
    }

    // TRLC-LINKS: REQ-SIM-008
    /// RXLB read: the next word; empty with BHD, the previous data (HWR 5-23).
    fn lp_rx_read(&mut self, n: usize, link: &mut dyn CoreLink) -> u32 {
        let w = match self.lp.lp[n].q.pop_front() {
            Some(w) => {
                self.lp.lp[n].last_rx = w;
                w
            }
            None => self.lp.lp[n].last_rx,
        };
        self.lp_rx_space(n, link);
        self.lp_irq(n, link);
        w
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn lp_write(&mut self, i: usize, v: u32, link: &mut dyn CoreLink) -> bool {
        let n = self.r.regs[i].unit as usize;
        let id = self.r.regs[i].id;
        match id {
            LCTL => self.lp_ctl_write((i, n), v, link),
            CP => self.lp_cp_write((i, n), v, link),
            TXLB => {
                let x = &mut self.lp.lp[n];
                if x.q.len() < 2 {
                    x.q.push_back(v);
                } else if let Some(b) = x.q.back_mut() {
                    *b = v; // full with BHD: overwrites (HWR 5-23)
                }
                self.r.set(i, v);
                self.lp_tx_kick(n, link);
                self.lp_irq(n, link);
            }
            _ => return false,
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    /// LCTLx of port `n` (register `i`) written.
    fn lp_ctl_write(&mut self, (i, n): (usize, usize), v: u32, link: &mut dyn CoreLink) {
        let old = self.r.v(i);
        self.r.store(i, v);
        if old & LEN != 0 && v & LEN == 0 {
            self.lp_flush(n);
        }
        let ch = self.lp.lp[n].dma;
        self.dma_enable_write((ch, LDEN, LCHEN), (old, v), link);
        if v & LEN != 0 && old & LEN == 0 && v & LTRAN == 0 {
            // an enabled receiver asserts LACK
            let at = self.now;
            if let Some(p) = link.link_peer(n) {
                p.ready(at);
            }
        }
        self.lp_tx_kick(n, link);
        self.lp_rx_drain(n, link);
        self.lp_irq(n, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Disabling flushes the buffers (HWR 5-16); "The corresponding LSTAT and LRERR bits are
    /// also cleared" (table A-31).
    fn lp_flush(&mut self, n: usize) {
        if self.lp.lp[n].shift.is_some() && self.lp.lp[n].stalled {
            self.info(format!(
                "link port {n} disabled while a word waits for LACK"
            ));
        }
        let x = &mut self.lp.lp[n];
        x.q.clear();
        x.shift = None;
        x.stalled = false;
        x.stat = 0;
        if let Some(e) = x.ev.take() {
            self.sched.cancel(e);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// With chaining enabled, writing a chain pointer starts the chain (HWR 3-35 "Starting
    /// Chain Loading"); while a chain runs it is the next TCB.
    fn lp_cp_write(&mut self, (i, n): (usize, usize), v: u32, link: &mut dyn CoreLink) {
        self.r.store(i, v);
        let ch = self.lp.lp[n].dma;
        let ctl = self.lv(n, LCTL);
        let chained = ctl & (LDEN | LCHEN) == LDEN | LCHEN;
        if chained && !self.dma[ch].active && v & 0x7FFFF != 0 {
            self.dma[ch].chen = true;
            self.dma_load_tcb(ch, link);
            self.lp_tx_kick(n, link);
            self.lp_rx_drain(n, link);
            self.lp_irq(n, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn lp_reset(&mut self) {
        for n in 0..2 {
            let (reg, dma) = (self.lp.lp[n].reg, self.lp.lp[n].dma);
            self.lp.lp[n] = Lp {
                reg,
                dma,
                ..Default::default()
            };
        }
    }
}
