// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! Programmable interrupt priority control (PICR0-3) and the DAI/DPI system interrupt
//! controllers. HWR chapter 2, A-14..A-19.
//!
//! Every peripheral interrupt source (HWR table A-6 selection code) is a signal:
//! - level sources (core-buffer service, error status, SIC outputs) are held with
//!   [`Adsp2146x::irq_level`]; the routed line follows the level and the core relatches the
//!   IRPTL/LIRPTL bit while it is high (PGR 4-34, HWR 2-12 "interrupt is generated again");
//! - one-shot sources (DMA complete, acknowledged by RTI) use [`Adsp2146x::irq_pulse`], which
//!   latches every Pn the source is routed to once.
//!
//! PICR destination Pn is IVT index 11+n (PGR table B-2); the core maps it to IRPTL/LIRPTL.

use crate::regs::{Blk, RO};
use crate::{Adsp2146x, CoreLink};

/// PICR selection codes (HWR table A-6).
pub mod src {
    pub const DAIHI: u8 = 0x00;
    pub const SPIHI: u8 = 0x01;
    /// Printed "GPTMR1I, GP Timer 0" (open question): timer 0.
    pub const GPTMR0: u8 = 0x02;
    pub const SP1: u8 = 0x03;
    pub const SP3: u8 = 0x04;
    pub const SP5: u8 = 0x05;
    pub const SP0: u8 = 0x06;
    pub const SP2: u8 = 0x07;
    pub const SP4: u8 = 0x08;
    pub const EPDM0: u8 = 0x09;
    pub const GPTMR1: u8 = 0x0A;
    pub const SP7: u8 = 0x0B;
    pub const DAILI: u8 = 0x0C;
    pub const EPDM1: u8 = 0x0D;
    pub const DPII: u8 = 0x0E;
    pub const MTM: u8 = 0x0F;
    pub const SP6: u8 = 0x10;
    pub const SPILI: u8 = 0x12;
    /// ADSP-2137x table B-2: these codes name SPI and SPIB (not priority groups).
    pub const SPI: u8 = SPIHI;
    pub const SPIB: u8 = SPILI;
    pub const UART0RX: u8 = 0x13;
    pub const UART0TX: u8 = 0x15;
    pub const TWI: u8 = 0x17;
    pub const PWM: u8 = 0x18;
    pub const LP0: u8 = 0x19;
    pub const LP1: u8 = 0x1A;
    pub const ACC0: u8 = 0x1B;
    pub const ACC1: u8 = 0x1C;
    pub const MLB: u8 = 0x1D;
    /// "Select logic level high" (HWR A-16, 2-5): software interrupt.
    pub const SOFT: u8 = 0x1F;
    // TRLC-LINKS: REQ-SIM-008
    /// SPORT n's selection code.
    pub const fn sport(n: usize) -> u8 {
        [SP0, SP1, SP2, SP3, SP4, SP5, SP6, SP7][n]
    }
}

/// IVT index of P0I (PGR table B-2).
pub const VEC_P0: u8 = 11;

/// DPI SIC bit positions (HWR fig. A-9, table 2-2; open question 4).
#[allow(dead_code)] // used by the UART model
pub(crate) const DPI_INT_UART0_TX: u32 = 0;
pub(crate) const DPI_INT_UART0_RX: u32 = 2;
pub(crate) const DPI_INT_TWI: u32 = 4;
/// DAI SIC bit of IDP_FIFO_GTN_INT (clears by itself, HWR 2-10).
const DAI_IDP_GTN: u32 = 8;

const PICR0: u16 = 0;
const DAI_IMASK_FE: u16 = 4;
const DAI_IMASK_RE: u16 = 5;
const DAI_IRPTL_PRI: u16 = 6;
const DAI_IRPTL_H: u16 = 7;
const DAI_IRPTL_L: u16 = 8;
const DAI_IRPTL_HS: u16 = 9;
const DAI_IRPTL_LS: u16 = 10;
const DPI_IRPTL: u16 = 11;
const DPI_IRPTL_SH: u16 = 12;
const DPI_IMASK_FE: u16 = 13;
const DPI_IMASK_RE: u16 = 14;
const NREG: usize = 15;

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct IrqState {
    reg: [usize; NREG],
    src_level: [bool; 32],
    /// current level of P0I..P18I as driven to the core
    line: [bool; 19],
    dai_in: u32,
    dpi_in: u32,
    /// DPI bits that follow their source (TWI, UART RX), HWR 2-11
    dpi_levelbits: u32,
    /// Of these, the ones latched by an event: they stay until DPI_IRPTL is read.
    #[cfg_attr(feature = "snapshot", serde(default))]
    dpi_events: u32,
}

impl Adsp2146x {
    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn irq_init(&mut self) {
        let add = |p: &mut Self, (id, addr, name), (rst, wm, fl)| {
            p.irq.reg[id as usize] = p.r.add((addr, name), (rst, wm, 0, fl), (Blk::Irq, id, 0));
        };
        // HWR app. B "Programmable Interrupt Priority Control Registers", A-14..A-17
        add(
            self,
            (PICR0, 0x2200, "PICR0"),
            (0x0A41_8820, 0x3FFF_FFFF, 0),
        );
        add(self, (1, 0x2201, "PICR1"), (0x16A4_A0E6, 0x3FFF_FFFF, 0));
        add(self, (2, 0x2202, "PICR2"), (0x2307_B9AC, 0x3FFF_FFFF, 0));
        add(self, (3, 0x2203, "PICR3"), (0x0000_0012, 0x0000_001F, 0));
        // DAI SIC, A-18
        add(
            self,
            (DAI_IMASK_FE, 0x2480, "DAI_IMASK_FE"),
            (0, 0xFFFF_FFFF, 0),
        );
        add(
            self,
            (DAI_IMASK_RE, 0x2481, "DAI_IMASK_RE"),
            (0, 0xFFFF_FFFF, 0),
        );
        add(
            self,
            (DAI_IRPTL_PRI, 0x2484, "DAI_IRPTL_PRI"),
            (0, 0xFFFF_FFFF, 0),
        );
        add(self, (DAI_IRPTL_H, 0x2488, "DAI_IRPTL_H"), (0, 0, RO));
        add(self, (DAI_IRPTL_L, 0x2489, "DAI_IRPTL_L"), (0, 0, RO));
        add(self, (DAI_IRPTL_HS, 0x248C, "DAI_IRPTL_HS"), (0, 0, RO));
        add(self, (DAI_IRPTL_LS, 0x248D, "DAI_IRPTL_LS"), (0, 0, RO));
        // DPI SIC, A-19
        add(self, (DPI_IRPTL, 0x1C32, "DPI_IRPTL"), (0, 0, RO));
        add(self, (DPI_IRPTL_SH, 0x1C33, "DPI_IRPTL_SH"), (0, 0, RO));
        add(self, (DPI_IMASK_FE, 0x1C34, "DPI_IMASK_FE"), (0, 0x3FFF, 0));
        add(self, (DPI_IMASK_RE, 0x1C35, "DPI_IMASK_RE"), (0, 0x3FFF, 0));
        self.irq.dpi_levelbits = (1 << DPI_INT_UART0_RX) | (1 << DPI_INT_TWI);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn ir(&self, id: u16) -> u32 {
        self.r.v(self.irq.reg[id as usize])
    }
    // TRLC-LINKS: REQ-SIM-008
    fn ir_set(&mut self, id: u16, v: u32) {
        self.r.set(self.irq.reg[id as usize], v)
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn picr_sel(&self, n: usize) -> u8 {
        ((self.ir(PICR0 + (n / 6) as u16) >> (5 * (n % 6))) & 0x1F) as u8
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Whether PICR source code `s` exists on this chip (`PeriphSpec::picr_sources`).
    fn irq_source_available(&self, s: u8) -> bool {
        self.spec().periph.has_picr_source(s)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn update_lines(&mut self, link: &mut dyn CoreLink) {
        for n in 0..19 {
            let sel = self.picr_sel(n);
            let l = self.irq_source_available(sel)
                && (sel == src::SOFT || self.irq.src_level[sel as usize]);
            if l != self.irq.line[n] {
                self.irq.line[n] = l;
                link.irq_line(n as u8, l);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Level-held interrupt source.
    pub(crate) fn irq_level(&mut self, s: u8, level: bool, link: &mut dyn CoreLink) {
        if self.irq.src_level[s as usize] == level {
            return;
        }
        self.irq.src_level[s as usize] = level;
        self.update_lines(link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// One-shot interrupt: latches every Pn the source is routed to.
    pub(crate) fn irq_pulse(&mut self, s: u8, link: &mut dyn CoreLink) {
        if !self.irq_source_available(s) {
            return;
        }
        for n in 0..19 {
            if self.picr_sel(n) == s {
                link.irq_latch(n as u8);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Current level of a source (tests, debugger).
    pub fn irq_source_level(&self, s: u8) -> bool {
        self.irq.src_level[s as usize & 31]
    }

    // ---- DAI SIC (HWR 2-6..2-10, A-18) ----

    // TRLC-LINKS: REQ-SIM-008
    fn dai_outputs(&mut self, link: &mut dyn CoreLink) {
        let h = self.ir(DAI_IRPTL_H) != 0;
        let l = self.ir(DAI_IRPTL_L) != 0;
        self.irq_level(src::DAIHI, h, link);
        self.irq_level(src::DAILI, l, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DAI SIC input DAI_INTn changed level.
    pub(crate) fn dai_irq_event(&mut self, bit: u32, level: bool, link: &mut dyn CoreLink) {
        let b = 1u32 << bit;
        let old = self.irq.dai_in & b != 0;
        if level {
            self.irq.dai_in |= b
        } else {
            self.irq.dai_in &= !b
        }
        // Only unmasked edges latch; unmasking a high input latches (open question 5).
        if self.dai_edge(b, (old, level)) {
            let id = if self.ir(DAI_IRPTL_PRI) & b != 0 {
                DAI_IRPTL_H
            } else {
                DAI_IRPTL_L
            };
            let v = self.ir(id) | b;
            self.ir_set(id, v);
        }
        // IDP_FIFO_GTN_INT clears by itself when its condition goes away (HWR 2-10)
        if bit == DAI_IDP_GTN && !level {
            let h = self.ir(DAI_IRPTL_H) & !b;
            let l = self.ir(DAI_IRPTL_L) & !b;
            self.ir_set(DAI_IRPTL_H, h);
            self.ir_set(DAI_IRPTL_L, l);
        }
        self.dai_outputs(link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// An unmasked edge of DAI input `b` (rising or falling, per DAI_IMASK_RE/FE).
    fn dai_edge(&self, b: u32, (old, level): (bool, bool)) -> bool {
        self.dai_edge_on(b, (old, level), (DAI_IMASK_RE, DAI_IMASK_FE))
    }

    // TRLC-LINKS: REQ-SIM-008
    /// An edge of input `b` unmasked in the rising or falling edge mask register `masks`.
    fn dai_edge_on(&self, b: u32, (old, level): (bool, bool), masks: (u16, u16)) -> bool {
        let rise = !old && level;
        let fall = old && !level;
        let rose = rise && self.ir(masks.0) & b != 0;
        rose || (fall && self.ir(masks.1) & b != 0)
    }

    // ---- DPI SIC (HWR 2-10..2-11, A-19) ----

    // TRLC-LINKS: REQ-SIM-008
    fn dpi_outputs(&mut self, link: &mut dyn CoreLink) {
        let l = self.ir(DPI_IRPTL) != 0;
        self.irq_level(src::DPII, l, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DPI SIC input DPI_INTn changed level.
    pub(crate) fn dpi_irq_event(&mut self, bit: u32, level: bool, link: &mut dyn CoreLink) {
        let b = 1u32 << bit;
        let old = self.irq.dpi_in & b != 0;
        if level {
            self.irq.dpi_in |= b
        } else {
            self.irq.dpi_in &= !b
        }
        let lat = self.dpi_latch(b, (old, level));
        self.ir_set(DPI_IRPTL, lat);
        self.dpi_outputs(link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DPI_IRPTL after input `b` changed. TWII and UARTRXI are acknowledged in the
    /// peripheral's own latch (HWR 2-11): the DPI latch bit follows the masked request (open
    /// question 6); the others latch unmasked edges.
    fn dpi_latch(&self, b: u32, (old, level): (bool, bool)) -> u32 {
        let lat = self.ir(DPI_IRPTL);
        if self.irq.dpi_levelbits & b != 0 {
            return self.dpi_level_latch(lat, b, level);
        }
        if self.dai_edge_on(b, (old, level), (DPI_IMASK_RE, DPI_IMASK_FE)) {
            lat | b
        } else {
            lat
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DPI_IMASK_RE written: the latch bits of TWII and UARTRXI follow the masked request
    /// (HWR 2-11, open question 6), so a request that is already there appears when it is
    /// unmasked and goes when it is masked.
    fn dpi_mask_changed(&mut self, link: &mut dyn CoreLink) {
        let bits = self.irq.dpi_levelbits;
        let held = self.irq.dpi_in & self.ir(DPI_IMASK_RE) | self.irq.dpi_events;
        let requests = bits & held;
        let lat = self.ir(DPI_IRPTL) & !bits | requests;
        self.ir_set(DPI_IRPTL, lat);
        self.dpi_outputs(link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// An event of a level-acknowledged DPI input (a receive DMA is complete): latched if
    /// unmasked, and cleared by reading DPI_IRPTL "for DMA mode only" (HWR 21-19).
    pub(crate) fn dpi_irq_latch(&mut self, bit: u32, link: &mut dyn CoreLink) {
        let b = 1u32 << bit & self.ir(DPI_IMASK_RE);
        self.irq.dpi_events |= b;
        let lat = self.ir(DPI_IRPTL) | b;
        self.ir_set(DPI_IRPTL, lat);
        self.dpi_outputs(link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A level-acknowledged DPI input: its latch bit is the masked request, or a latched event.
    fn dpi_level_latch(&self, lat: u32, b: u32, level: bool) -> u32 {
        let request = level && self.ir(DPI_IMASK_RE) & b != 0;
        if request || self.irq.dpi_events & b != 0 {
            lat | b
        } else {
            lat & !b
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn irq_read(&mut self, i: usize, link: &mut dyn CoreLink) -> Option<u32> {
        let id = self.r.regs[i].id;
        let v = self.r.v(i);
        match id {
            DAI_IRPTL_H | DAI_IRPTL_L => {
                // read-to-clear, except IDP_FIFO_GTN_INT while its condition holds (HWR 2-10)
                self.r.set(i, v & (1 << DAI_IDP_GTN) & self.irq.dai_in);
                self.dai_outputs(link);
                Some(v)
            }
            DAI_IRPTL_HS => Some(self.ir(DAI_IRPTL_H)),
            DAI_IRPTL_LS => Some(self.ir(DAI_IRPTL_L)),
            DPI_IRPTL => {
                let keep = self.irq.dpi_levelbits & self.irq.dpi_in & self.ir(DPI_IMASK_RE);
                self.irq.dpi_events = 0;
                self.r.set(i, v & keep);
                self.dpi_outputs(link);
                Some(v)
            }
            DPI_IRPTL_SH => Some(self.ir(DPI_IRPTL)),
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn irq_write(&mut self, i: usize, v: u32, link: &mut dyn CoreLink) -> bool {
        let id = self.r.regs[i].id;
        if self.r.regs[i].flags & RO != 0 {
            return false;
        }
        let old = self.r.v(i);
        self.r.store(i, v);
        if id <= 3 {
            self.update_lines(link);
        }
        if id == DAI_IMASK_RE {
            // the rising-edge detector looks at the masked input: unmasking an input that is
            // already high is a rising edge (open question 5)
            let newly = self.r.v(i) & !old & self.irq.dai_in;
            if newly != 0 {
                let pri = self.ir(DAI_IRPTL_PRI);
                let h = self.ir(DAI_IRPTL_H) | (newly & pri);
                let l = self.ir(DAI_IRPTL_L) | (newly & !pri);
                self.ir_set(DAI_IRPTL_H, h);
                self.ir_set(DAI_IRPTL_L, l);
                self.dai_outputs(link);
            }
        }
        if id == DPI_IMASK_RE {
            self.dpi_mask_changed(link);
        }
        // DAI_IRPTL_PRI changed while bits are latched: pending bits stay where they were
        // captured (open question 7).
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn irq_reset(&mut self, link: &mut dyn CoreLink) {
        for n in 0..19 {
            if self.irq.line[n] {
                link.irq_line(n as u8, false);
            }
            self.irq.line[n] = false;
        }
        // source levels are re-driven by the blocks' own reset
        self.irq.src_level = [false; 32];
        self.irq.dai_in = 0;
        self.irq.dpi_in = 0;
        self.irq.dpi_events = 0;
        // link port boot: P1I is the LP0 interrupt at reset (HWR 24-21)
        if self.spec().boot.supports(4) && self.cfg.boot_cfg == 4 {
            let v = (self.ir(PICR0) & !(0x1F << 5)) | ((src::LP0 as u32) << 5);
            self.ir_set(PICR0, v);
        }
        self.update_lines(link);
    }
}

#[cfg(test)]
mod tests_2137x {
    use super::*;
    use crate::tests::T;
    use crate::{Chip, Config};

    // TRLC-LINKS: REQ-SIM-008
    #[test]
    fn picr_21371_defaults_ack_and_reroute() {
        let mut t = T::for_chip(
            Chip::Adsp21371,
            Config {
                boot_cfg: 3,
                ..Default::default()
            },
        );
        for n in 0..19 {
            assert_eq!(t.p.picr_sel(n), u8::try_from(n).unwrap());
        }
        // DAI_INT_28 falling edge -> DAIHI -> P0; reading H acknowledges (HWR 2-10).
        t.wn("DAI_IRPTL_PRI", 1 << 28);
        t.wn("DAI_IMASK_FE", 1 << 28);
        t.p.dai_irq_event(28, true, &mut t.c);
        assert!(!t.c.line[0]);
        t.p.dai_irq_event(28, false, &mut t.c);
        assert_eq!((t.c.line[0], t.rn("DAI_IRPTL_HS")), (true, 1 << 28));
        assert_eq!((t.c.line[0], t.rn("DAI_IRPTL_H")), (true, 1 << 28));
        assert!(!t.c.line[0]);
        for (s, n) in [
            (src::SPI, 1),
            (src::SP7, 11),
            (src::SP3, 4),
            (src::SPIB, 18),
        ] {
            t.p.irq_pulse(s, &mut t.c);
            assert_eq!(t.c.latched[n], 1);
        }
        // Remapping a held SPI source moves the level and deasserts its old line.
        t.p.irq_level(src::SPI, true, &mut t.c);
        assert!(t.c.line[1]);
        let v = t.rn("PICR0");
        t.wn("PICR0", (v & !0x3ff) | 1 | (0x1e << 5));
        assert!(t.c.line[0]);
        assert!(!t.c.line[1]);
        t.p.irq_pulse(src::LP0, &mut t.c);
        t.p.irq_level(src::LP0, true, &mut t.c);
        t.wn("PICR3", src::LP0 as u32);
        assert!(!t.c.line[18]);
        t.wn("PICR3", src::SOFT as u32);
        assert!(t.c.line[18]);
    }
}
