// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! UART0. HWR chapter 21, A-234..A-240.
//!
//! Character-level model: a character takes (1 start + 5..8 data [+ parity] + 1/2 stop) bit
//! times of 16 x divisor PCLK (HWR 21-4). Transmitted characters leave as
//! [`Output::Uart`] when their last stop bit ends; the board delivers received characters with
//! [`Adsp2146x::uart_rx`] at the time their stop bit was sampled. THR + TSR transmit buffering,
//! RBR with overrun, parity/framing errors, break, 9-bit mode with address detection,
//! 8/16 packing, IIR priority and clearing rules, shadow registers, DMA (standard and chained)
//! in both directions, the UART0RXI/UART0TXI sources and their DPI SIC inputs.

use crate::dma::{self, DmaCh};
use crate::irq::{src, DPI_INT_UART0_RX, DPI_INT_UART0_TX};
use crate::regs::{Blk, RO};
use crate::sru::{dest, sig};
use crate::{Adsp2146x, CoreLink, Ev, Output, Port};
use sim_core::sched::EventId;
use sim_core::signal::UartChar;
use sim_core::Ps;

const THR: u16 = 0; // THR / RBR / DLL
const IER: u16 = 1; // IER / DLH
const IIR: u16 = 2;
const LCR: u16 = 3;
const MODE: u16 = 4;
const LSR: u16 = 5;
const SCR: u16 = 6;
const IIRSH: u16 = 7;
const LSRSH: u16 = 8;
const RXI: u16 = 9;
const RXM: u16 = 10;
const RXC: u16 = 11;
const RXCP: u16 = 12;
const TXI: u16 = 13;
const TXM: u16 = 14;
const TXC: u16 = 15;
const TXCP: u16 = 16;
const TXCTL: u16 = 17;
const RXCTL: u16 = 18;
const TXSTAT: u16 = 19;
const RXSTAT: u16 = 20;
const RBRSH: u16 = 21;
const NREG: usize = 22;

// LSR (table A-124)
const DR: u32 = 1 << 0;
const OE: u32 = 1 << 1;
const PE: u32 = 1 << 2;
const FE: u32 = 1 << 3;
const BI: u32 = 1 << 4;
const THRE: u32 = 1 << 5;
const TEMT: u32 = 1 << 6;
const RX9D: u32 = 1 << 7;
// IER (table A-125)
const RBFIE: u32 = 1 << 0;
const TBEIE: u32 = 1 << 1;
const LSIE: u32 = 1 << 2;
const TXFIE: u32 = 1 << 3;
const ADIE: u32 = 1 << 4;
// MODE (table A-122)
const PACK: u32 = 1 << 0;
const PKSYN: u32 = 1 << 1;
const TX9: u32 = 1 << 2;
const RX9: u32 = 1 << 3;
const AEN: u32 = 1 << 4;
// LCR (table A-123)
const PEN: u32 = 1 << 3;
const EPS: u32 = 1 << 4;
const STP: u32 = 1 << 5;
const SB: u32 = 1 << 6;
const DLAB: u32 = 1 << 7;
// TXCTL/RXCTL (tables A-120, A-121)
const EN: u32 = 1 << 0;
const DEN: u32 = 1 << 1;
const CHEN: u32 = 1 << 2;

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct UartState {
    reg: [usize; NREG],
    dll: u32,
    dlh: u32,
    thr: Option<u32>,
    /// character being shifted out: (data incl. 9th bit, ends at)
    tsr: Option<u32>,
    tsr_start: Ps,
    /// second byte of a packed THR word
    tx_hi: Option<u32>,
    ev: Option<EventId>,
    rbr: u32,
    rx_lo: Option<u32>,
    lsr: u32,
    /// THRE interrupt latched (cleared by THR write or IIR read, HWR 21-19)
    thre_irq: bool,
    temt_irq: bool,
    /// a character was shifted since TEMT last rose
    tx_was_busy: bool,
    addr_irq: bool,
    rx_dma: usize,
    tx_dma: usize,
}

/// The registers: id, name, reset value, write mask, flags.
const UART_REGS: [(u16, &str, u32, u32, u8); NREG] = [
    (THR, "UART0THR", 0, 0x3_FFFF, 0),
    (IER, "UART0IER", 0, 0x1F, 0),
    (IIR, "UART0IIR", 1, 0, RO),
    (LCR, "UART0LCR", 0, 0xFF, 0),
    // reset per the field descriptions (UARTPST = 01, no packing), not app. B (open question)
    (MODE, "UART0MODE", 0x20, 0x7D, 0),
    (LSR, "UART0LSR", 0x60, 0, RO),
    (SCR, "UART0SCR", 0, 0xFF, 0),
    (IIRSH, "UART0IIRSH", 1, 0, RO),
    (LSRSH, "UART0LSRSH", 0x60, 0, RO),
    (RXI, "RXI_UAC0", 0, 0x7FFFF, 0),
    (RXM, "RXM_UAC0", 0, 0xFFFF, 0),
    (RXC, "RXC_UAC0", 0, 0xFFFF, 0),
    (RXCP, "RXCP_UAC0", 0, 0xFFFFF, 0),
    (TXI, "TXI_UAC0", 0, 0x7FFFF, 0),
    (TXM, "TXM_UAC0", 0, 0xFFFF, 0),
    (TXC, "TXC_UAC0", 0, 0xFFFF, 0),
    (TXCP, "TXCP_UAC0", 0, 0xFFFFF, 0),
    (TXCTL, "UART0TXCTL", 0, 0x7, 0),
    (RXCTL, "UART0RXCTL", 0, 0x7, 0),
    (TXSTAT, "UART0TXSTAT", 0, 0, RO),
    (RXSTAT, "UART0RXSTAT", 0, 0, RO),
    (RBRSH, "UART0RBRSH", 0, 0, RO),
];

// TRLC-LINKS: REQ-SIM-008
/// Parity bit of `data`: stick parity (STP) is 1 when EPS = 0, 0 when EPS = 1 (table A-123);
/// otherwise even (EPS) or odd.
fn uart_parity(lcr: u32, data: u32) -> bool {
    if lcr & STP != 0 {
        lcr & EPS == 0
    } else {
        (data.count_ones() % 2 == 1) != (lcr & EPS != 0)
    }
}

impl Adsp2146x {
    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn uart_init(&mut self) {
        for (id, name, rst, wm, fl) in UART_REGS {
            let addr = match name {
                // the receive buffer shadow follows the other shadows (app. B lists none; open question)
                "UART0RBRSH" => 0x3C08,
                _ => crate::appb::APPB.iter().find(|e| e.0 == name).unwrap().1,
            };
            self.uart.reg[id as usize] =
                self.r
                    .add((addr, name), (rst, wm, 0, fl), (Blk::Uart, id, 0));
        }
        self.uart.rx_dma = self.uart_dma_ch([RXI, RXM, RXC, RXCP], 0);
        self.uart.tx_dma = self.uart_dma_ch([TXI, TXM, TXC, TXCP], 1);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The receive (`sub` 0) or transmit (1) DMA channel on the I, M, C, CP registers.
    fn uart_dma_ch(&mut self, [i, m, c, cp]: [u16; 4], sub: u8) -> usize {
        let r = self.uart.reg;
        let reg = |id: u16| r[id as usize];
        self.dma_new(DmaCh {
            ii: reg(i),
            im: reg(m),
            c: reg(c),
            cp: Some(reg(cp)),
            tcb: vec![reg(cp), reg(c), reg(m), reg(i)],
            tcb_cyc: 26,
            req: crate::arb::Req::new(crate::arb::grp::J, sub),
            ..Default::default()
        })
    }

    // TRLC-LINKS: REQ-SIM-008
    fn ur(&self, id: u16) -> u32 {
        self.r.v(self.uart.reg[id as usize])
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    fn uart_divisor(&self) -> u32 {
        let d = (self.uart.dlh << 8) | self.uart.dll;
        if d == 0 {
            65536 // 0 behaves as the largest divisor (HWR 21-4 range 1..65536)
        } else {
            d
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Bits per character on the wire.
    fn uart_frame_bits(&self) -> u32 {
        let lcr = self.ur(LCR);
        let mode = self.ur(MODE);
        let data = if mode & (TX9 | RX9) != 0 {
            9
        } else {
            5 + (lcr & 3)
        };
        let parity = u32::from(lcr & PEN != 0 && mode & (TX9 | RX9) == 0);
        let stop = if lcr & 4 != 0 { 2 } else { 1 };
        1 + data + parity + stop
    }

    // TRLC-LINKS: REQ-SIM-008
    fn uart_char_ps(&self) -> Ps {
        self.pclk_ps(16 * self.uart_divisor() as u64 * self.uart_frame_bits() as u64)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn uart_irqs(&mut self, link: &mut dyn CoreLink) {
        let iir = self.uart_iir();
        let rxdma = self.ur(RXCTL) & DEN != 0;
        // core mode: every IIR source drives UART0RXI (HWR 21-16)
        // with receive DMA only the line status errors do
        let rx_level = if rxdma {
            self.uart.lsr & (OE | PE | FE | BI) != 0
        } else {
            iir & 1 == 0
        };
        self.irq_level(src::UART0RX, rx_level, link);
        self.dpi_irq_event(DPI_INT_UART0_RX, rx_level, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// UART0IIR value: highest priority pending source (table A-126).
    fn uart_iir(&self) -> u32 {
        let ier = self.ur(IER);
        let lsr = self.uart.lsr;
        let sources = [
            (LSIE, lsr & (OE | PE | FE | BI) != 0, 0x6),
            (ADIE, self.uart.addr_irq, 0x8),
            (RBFIE, lsr & DR != 0, 0x4),
            (TBEIE, self.uart.thre_irq, 0x2),
            (TXFIE, self.uart.temt_irq, 0x0),
        ];
        sources
            .iter()
            .find(|&&(en, pending, _)| ier & en != 0 && pending)
            .map_or(0x1, |s| s.2)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn uart_lsr(&self) -> u32 {
        let mut v = self.uart.lsr & (DR | OE | PE | FE | BI | RX9D);
        if self.uart.thr.is_none() {
            v |= THRE;
            if self.uart.tsr.is_none() {
                v |= TEMT;
            }
        }
        v
    }

    // TRLC-LINKS: REQ-SIM-008
    fn uart_tx_kick(&mut self, link: &mut dyn CoreLink) {
        if self.ur(TXCTL) & EN == 0 || self.uart.tsr.is_some() {
            return;
        }
        if self.pmctl1() & crate::sys::off::UART0 != 0 {
            self.unimpl("UART0 used with PMCTL1.UART0OFF set: no clock");
            return;
        }
        let Some(c) = self.uart_tx_next() else {
            // TEMT rises when the last character has left the shift register (HWR 21-11);
            // an idle transmitter (e.g. a UART0TXCTL rewrite) raises no new request
            if self.uart.tx_was_busy {
                self.uart.tx_was_busy = false;
                self.uart.temt_irq = true;
            }
            self.uart_irqs(link);
            return;
        };
        self.uart.tx_was_busy = true;
        self.uart.tsr = Some(c);
        self.uart.tsr_start = self.now;
        self.uart.temt_irq = false;
        let at = self.now + self.uart_char_ps();
        self.uart.ev = Some(self.sched.at(at, Ev::UartTx));
        self.uart_tx_dma(link);
        self.uart_irqs(link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The next character to shift out: the high half of a packed word, or the THR (which
    /// sets THRE, HWR 21-11).
    fn uart_tx_next(&mut self) -> Option<u32> {
        if let Some(hi) = self.uart.tx_hi.take() {
            return Some(hi);
        }
        let w = self.uart.thr.take()?;
        if self.ur(MODE) & PACK != 0 {
            self.uart.tx_hi = Some((w >> 16) & 0x1FF);
        }
        self.uart.thre_irq = true;
        Some(w & 0x1FF)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn uart_tx_dma(&mut self, link: &mut dyn CoreLink) {
        let ch = self.uart.tx_dma;
        if self.ur(TXCTL) & (EN | DEN) != EN | DEN || !self.dma[ch].active {
            return;
        }
        if self.uart.thr.is_none() {
            let (w, f) = self.dma_get(ch, link);
            self.uart.thr = Some(w & self.uart_thr_mask());
            if f & dma::IRQ != 0 {
                // transmit DMA complete: UART0TXI (HWR 21-17)
                self.irq_pulse(src::UART0TX, link);
                self.dpi_irq_event(DPI_INT_UART0_TX, true, link);
                self.dpi_irq_event(DPI_INT_UART0_TX, false, link);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn uart_tx_done(&mut self, link: &mut dyn CoreLink) {
        self.uart.ev = None;
        let Some(c) = self.uart.tsr.take() else {
            return;
        };
        let lcr = self.ur(LCR);
        let mode = self.ur(MODE);
        let bits = if mode & TX9 != 0 {
            9
        } else {
            5 + (lcr & 3) as u8
        };
        let data = (c & ((1 << bits) - 1)) as u16;
        let parity = (lcr & PEN != 0 && mode & TX9 == 0).then(|| uart_parity(lcr, data as u32));
        let stop_bits = if lcr & 4 != 0 { 2 } else { 1 };
        let bit_ps = self.pclk_ps(16 * self.uart_divisor() as u64);
        let at = self.uart.tsr_start;
        let pin =
            (1..=14u8).find(|&p| self.sru_pin_source(Port::Dpi, p as u16) == Some(sig::UART0_TX));
        self.out.push(Output::Uart {
            pin,
            ch: UartChar {
                at,
                data,
                bits,
                framing_error: false,
                bit_ps,
                parity,
                stop_bits,
            },
        });
        self.uart_tx_kick(link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A character arrived on the DPI pin `pin` (at the time of its stop bit). It is received
    /// if SRU2 routes that pin to UART0_RX_I and the receiver is enabled. The character's bit
    /// count and the receiver's frame format are compared (a mismatch is a framing error).
    pub fn uart_rx(&mut self, pin: u8, ch: UartChar, link: &mut dyn CoreLink) {
        self.now = link.now();
        if !self.uart_rx_accepts(pin) {
            return;
        }
        let (data, err) = self.uart_rx_check(&ch);
        if self.ur(MODE) & RX9 != 0 && !self.uart_rx_address(data) {
            return;
        }
        if self.ur(MODE) & PACK != 0 && self.uart.rx_lo.is_none() {
            self.uart.rx_lo = Some(data);
            self.uart.lsr |= err;
            self.uart_irqs(link);
            return;
        }
        let w = match self.uart.rx_lo.take() {
            Some(lo) => (data << 16) | lo,
            None => data,
        };
        self.uart_rx_word(w, err, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A character on DPI pin `pin` is received when SRU2 routes the pin to UART0_RX_I
    /// (reported otherwise) and the receiver is enabled.
    fn uart_rx_accepts(&mut self, pin: u8) -> bool {
        let s = self.sru_dest_source(dest::UART0_RX);
        if s != sig::DPI_PB1 + pin as u16 - 1 {
            self.info(format!(
                "UART0: character on DPI pin {pin}, which is not routed to UART0_RX_I"
            ));
            return false;
        }
        self.ur(RXCTL) & EN != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A framing error: the sender's format differs, or its bit period is off by more than
    /// 1/(2 x frame bits), which puts the stop-bit sample outside the stop bit (16x
    /// oversampling, HWR 21-11).
    fn uart_rx_framing(&self, ch: &UartChar, bits: u8) -> bool {
        let bit_ps = self.pclk_ps(16 * self.uart_divisor() as u64);
        let nb = self.uart_frame_bits() as u64;
        let off = (ch.bit_ps as i128 - bit_ps as i128).unsigned_abs() as u64 * nb;
        ch.framing_error || ch.bits != bits || off * 2 > bit_ps
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Data bits per received character.
    fn uart_rx_bits(&self) -> u8 {
        if self.ur(MODE) & RX9 != 0 {
            9
        } else {
            5 + (self.ur(LCR) & 3) as u8
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The received data bits of `ch` and its line status errors.
    fn uart_rx_check(&self, ch: &UartChar) -> (u32, u32) {
        let lcr = self.ur(LCR);
        let mode = self.ur(MODE);
        let bits = self.uart_rx_bits();
        let mut err = 0;
        if self.uart_rx_framing(ch, bits) {
            err |= FE;
        }
        let data = ch.data as u32 & ((1 << bits) - 1);
        let parity = lcr & PEN != 0 && mode & RX9 == 0;
        if parity && ch.parity != Some(uart_parity(lcr, data)) {
            err |= PE;
        }
        if ch.data == 0 && ch.framing_error {
            err |= BI;
        }
        (data, err)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// 9-bit mode: an address character raises the address interrupt; with address
    /// detection, data is ignored until addressed (HWR 21-12). False: ignored.
    fn uart_rx_address(&mut self, data: u32) -> bool {
        let is_addr = data & 0x100 != 0;
        if self.ur(MODE) & AEN != 0 && !is_addr {
            return false;
        }
        if is_addr {
            self.uart.addr_irq = true;
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    fn uart_rx_word(&mut self, w: u32, err: u32, link: &mut dyn CoreLink) {
        self.uart.lsr |= err;
        let ch = self.uart.rx_dma;
        if self.ur(RXCTL) & (EN | DEN) == EN | DEN && self.dma[ch].active {
            let f = self.dma_put(ch, w, link);
            if f & dma::IRQ != 0 {
                self.irq_pulse(src::UART0RX, link);
                self.dpi_irq_latch(DPI_INT_UART0_RX, link);
            }
        } else {
            if self.uart.lsr & DR != 0 {
                self.uart.lsr |= OE;
            }
            self.uart.rbr = w;
            self.uart.lsr |= DR;
            if w & 0x100 != 0 {
                self.uart.lsr |= RX9D;
            }
        }
        self.uart_irqs(link);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn uart_tx_pin(&mut self, link: &mut dyn CoreLink) {
        // UART0_TX_O idles high when enabled; SB forces low; disabled: UARTPST (table A-122)
        let en = self.ur(TXCTL) & EN != 0;
        let (drive, level) = if en {
            (true, self.ur(LCR) & SB == 0)
        } else {
            match (self.ur(MODE) >> 5) & 3 {
                0 => (true, false),
                3 => (true, true),
                _ => (false, true),
            }
        };
        self.sru_set(sig::UART0_TX, level, link);
        self.sru_set(sig::UART0_TX_PBEN, drive, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn uart_read(&mut self, i: usize, link: &mut dyn CoreLink) -> Option<u32> {
        let id = self.r.regs[i].id;
        let dlab = self.ur(LCR) & DLAB != 0;
        Some(match id {
            THR if dlab => self.uart.dll,
            THR => {
                let v = self.uart.rbr;
                self.uart.lsr &= !(DR | RX9D);
                self.uart.addr_irq = false;
                self.uart_irqs(link);
                v
            }
            IER if dlab => self.uart.dlh,
            IIR => self.uart_iir_read(link),
            LSR => {
                let v = self.uart_lsr();
                // OE/PE/FE/BI are cleared by a read (ROC); also clears UARTERRIRQ
                self.uart.lsr &= !(OE | PE | FE | BI);
                self.uart_irqs(link);
                v
            }
            _ => return self.uart_peek(id),
        })
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Reading IIR clears a pending THRE/TEMT request when it is the one shown.
    fn uart_iir_read(&mut self, link: &mut dyn CoreLink) -> u32 {
        let v = self.uart_iir();
        if v == 0x2 {
            self.uart.thre_irq = false;
        } else if v == 0x0 {
            self.uart.temt_irq = false;
        }
        self.uart_irqs(link);
        v
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Registers read without side effects: the shadows and the DMA status.
    fn uart_peek(&self, id: u16) -> Option<u32> {
        let busy = |ch: usize| ((self.now < self.dma[ch].busy_until) as u32) << 2;
        Some(match id {
            RBRSH => self.uart.rbr,
            IIRSH => self.uart_iir(),
            LSRSH => self.uart_lsr(),
            TXSTAT => {
                let ch = self.uart.tx_dma;
                (self.dma[ch].active as u32) << 1 | busy(ch)
            }
            RXSTAT => {
                let ch = self.uart.rx_dma;
                (self.uart.lsr & (OE | PE | FE) != 0) as u32
                    | (self.dma[ch].active as u32) << 1
                    | busy(ch)
            }
            _ => return None,
        })
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn uart_write(&mut self, i: usize, v: u32, link: &mut dyn CoreLink) -> bool {
        let id = self.r.regs[i].id;
        let dlab = self.ur(LCR) & DLAB != 0;
        match id {
            THR | IER if dlab => self.uart_divisor_write(id, v),
            THR => self.uart_thr_write(v, link),
            IER => self.uart_ier_write(i, v, link),
            MODE | LCR => self.uart_format_write((i, id), v, link),
            TXCP | RXCP => self.uart_cp_write((i, id), v, link),
            TXCTL | RXCTL => self.uart_ctl_write((i, id), v, link),
            _ => return false,
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The bits of a transmit word: one character with its 9th bit, or two with packing, in
    /// bits 8-0 and 24-16 (HWR 21-11 figure 21-3), from the core and by DMA (21-8).
    fn uart_thr_mask(&self) -> u32 {
        if self.ur(MODE) & PACK != 0 {
            0x01FF_01FF
        } else {
            0x1FF
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// THR: overwrites an unsent character (HWR 21-13).
    fn uart_thr_write(&mut self, v: u32, link: &mut dyn CoreLink) {
        self.uart.thr = Some(v & self.uart_thr_mask());
        self.uart.thre_irq = false;
        self.uart.temt_irq = false;
        self.uart_tx_kick(link);
        self.uart_irqs(link);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// The divisor latch (DLAB): DLL at THR, DLH at IER.
    fn uart_divisor_write(&mut self, id: u16, v: u32) {
        if id == THR {
            self.uart.dll = v & 0xFF;
        } else {
            self.uart.dlh = v & 0xFF;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Enabling the THR-empty interrupt with an empty THR requests at once (HWR 21-18).
    fn uart_ier_write(&mut self, i: usize, v: u32, link: &mut dyn CoreLink) {
        self.r.store(i, v);
        let empty = self.uart.thr.is_none();
        if v & TBEIE != 0 && empty {
            self.uart.thre_irq = true;
        }
        if v & TXFIE != 0 && empty && self.uart.tsr.is_none() {
            self.uart.temt_irq = true;
        }
        self.uart_irqs(link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// UART0MODE (PKSYN resynchronizes packing, HWR 21-23) or UART0LCR.
    fn uart_format_write(&mut self, (i, id): (usize, u16), v: u32, link: &mut dyn CoreLink) {
        if id == LCR {
            self.r.store(i, v);
        } else {
            self.r.store(i, v & !PKSYN);
            if v & PKSYN != 0 {
                self.uart.rx_lo = None;
            }
        }
        self.uart_tx_pin(link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// With chaining enabled, writing a chain pointer starts the chain (HWR 3-35).
    fn uart_cp_write(&mut self, (i, id): (usize, u16), v: u32, link: &mut dyn CoreLink) {
        self.r.store(i, v);
        let tx = id == TXCP;
        let (ctl, ch) = if tx {
            (self.ur(TXCTL), self.uart.tx_dma)
        } else {
            (self.ur(RXCTL), self.uart.rx_dma)
        };
        let chained = ctl & (DEN | CHEN) == DEN | CHEN;
        if !chained || self.dma[ch].active || v & 0x7FFFF == 0 {
            return;
        }
        self.dma[ch].chen = true;
        self.dma_load_tcb(ch, link);
        if tx {
            self.uart_tx_dma(link);
            self.uart_tx_kick(link);
        }
        self.uart_irqs(link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// UART0TXCTL/UART0RXCTL: disabling flushes the buffers (HWR 21-13); DMA can be
    /// interrupted and resumed by toggling UARTDEN (HWR 21-23).
    fn uart_ctl_write(&mut self, (i, id): (usize, u16), v: u32, link: &mut dyn CoreLink) {
        let old = self.r.v(i);
        self.r.store(i, v);
        let tx = id == TXCTL;
        let ch = if tx {
            self.uart.tx_dma
        } else {
            self.uart.rx_dma
        };
        if old & EN != 0 && v & EN == 0 {
            self.uart_flush(tx);
        }
        self.dma_enable_write((ch, DEN, CHEN), (old, v), link);
        if tx {
            self.uart_tx_pin(link);
            self.uart_tx_dma(link);
            self.uart_tx_kick(link);
        }
        self.uart_irqs(link);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn uart_flush(&mut self, tx: bool) {
        if !tx {
            self.uart.lsr &= !(DR | RX9D);
            self.uart.rx_lo = None;
            return;
        }
        self.uart.thr = None;
        self.uart.tx_hi = None;
        self.uart.tsr = None;
        // the character given up was not sent: no TEMT request for it
        self.uart.tx_was_busy = false;
        if let Some(e) = self.uart.ev.take() {
            self.sched.cancel(e);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn uart_reset(&mut self, link: &mut dyn CoreLink) {
        let (reg, rx, tx) = (self.uart.reg, self.uart.rx_dma, self.uart.tx_dma);
        // the divisor resets to 0x0001 (HWR 21-4)
        self.uart = UartState {
            reg,
            rx_dma: rx,
            tx_dma: tx,
            dll: 1,
            ..Default::default()
        };
        self.uart_tx_pin(link);
        self.uart_irqs(link);
    }
}
