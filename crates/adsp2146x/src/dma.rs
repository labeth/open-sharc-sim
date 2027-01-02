// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! Generic IOP DMA channel (index/modify/count/chain pointer), HWR chapter 3.
//!
//! - Internal index registers are 19 bits offset by 0x80000 (HWR 3-28) and wrap within
//!   0x80000-0xFFFFF; external-capable channels (SPORT, HWR 3-28) have 28-bit indices without
//!   offset.
//! - Modify is a signed 16-bit value. Count is 16 bits.
//! - Chain pointer: bits 18-0 address of the TCB's last word (the index), bit 19 PCI; external
//!   channels: bits 28-20 = address bits 27-19 (HWR tables 3-11, 3-12). A TCB is loaded from CP
//!   down to CP-(n-1) (HWR 3-35 "points to the highest address of the TCB").
//! - PCI = 1: interrupt after this TCB; PCI = 0: only at the end of the chain (HWR 3-46). A
//!   chain ends at a chain pointer with a zero address field (HWR 3-33).

use crate::{Adsp2146x, CoreLink, DmaWidth};
use sim_core::Ps;

pub(crate) const BLOCK_DONE: u32 = 1;
pub(crate) const IRQ: u32 = 2;
pub(crate) const CHAIN_NEXT: u32 = 4;
pub(crate) const ALL_DONE: u32 = 8;
pub(crate) const ERR: u32 = 16;

#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct DmaCh {
    pub ii: usize,
    pub im: usize,
    pub c: usize,
    pub cp: Option<usize>,
    /// registers loaded from the TCB, ascending address order: tcb[0] is at CP-(n-1)...
    /// tcb[n-1] at CP. Per HWR 3-35 the word at CP is the index.
    pub tcb: Vec<usize>,
    pub ext: bool,
    pub chen: bool,
    pub active: bool,
    pub busy_until: Ps,
    /// TCB load time in core cycles (HWR table 3-32: SPI/SPORT/link 4 words 26, EP standard
    /// 6 words 34, circular 7 words 40, scatter/gather 8 words 42, circular S/G 10 words 50,
    /// IIR coefficient 5 words 22, IIR data 10 words 40, FIR 13 words 94).
    pub tcb_cyc: u64,
    /// arbitration requester (table 3-29)
    pub req: crate::arb::Req,
    /// completion time of the last word's bus transfer
    pub ready_at: Ps,
}

impl Adsp2146x {
    // TRLC-LINKS: REQ-SIM-008
    /// The DMA enable bit `den` of a control register written (`old` -> `v`): set, channel
    /// `ch` starts (with `chen` set, chained: it loads the first TCB); cleared, it stops (and
    /// resumes when set again).
    pub(crate) fn dma_enable_write(
        &mut self,
        (ch, den, chen): (usize, u32, u32),
        (old, v): (u32, u32),
        link: &mut dyn CoreLink,
    ) {
        if v & den != 0 && old & den == 0 {
            if v & chen != 0 {
                self.dma[ch].chen = true;
                self.dma_load_tcb(ch, link);
            } else {
                self.dma[ch].chen = false;
                self.dma[ch].active = true;
            }
        } else if v & den == 0 {
            self.dma[ch].active = false;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// No channel runs after a reset: the next enable loads its first TCB again.
    pub(crate) fn dma_reset(&mut self) {
        for d in &mut self.dma {
            d.active = false;
            d.chen = false;
            d.busy_until = 0;
            d.ready_at = 0;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn dma_new(&mut self, ch: DmaCh) -> usize {
        self.dma.push(ch);
        self.dma.len() - 1
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Address the channel's index register points at.
    pub(crate) fn dma_addr(&self, ch: usize) -> u32 {
        let d = &self.dma[ch];
        let ii = self.r.v(d.ii);
        if d.ext {
            ii & 0x0FFF_FFFF
        } else {
            0x80000 | (ii & 0x7FFFF)
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn cp_addr(&self, ch: usize, cp: u32) -> u32 {
        let lo = cp & 0x7FFFF;
        let hi = (cp >> 20) & 0x1FF;
        if self.dma[ch].ext && hi != 0 {
            return lo | (hi << 19);
        }
        // no external address bits: an internal TCB, offset like every IOP chain pointer
        // (HWR 3-12; open question 46)
        if lo != 0 {
            0x80000 | lo
        } else {
            0
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn mem_rd32(&mut self, addr: u32, link: &mut dyn CoreLink) -> u32 {
        self.arb.note_read(addr);
        match link.dma_read(addr, DmaWidth::W32) {
            Some(v) => v as u32,
            None => {
                self.info(format!("DMA read of unmapped address {addr:#010x}"));
                0
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn mem_wr32(&mut self, addr: u32, v: u32, link: &mut dyn CoreLink) {
        if !link.dma_write(addr, DmaWidth::W32, v as u64) {
            self.info(format!("DMA write of unmapped address {addr:#010x}"));
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn dma_advance(&mut self, ch: usize) {
        let d = &self.dma[ch];
        let (ii, im, c, ext) = (d.ii, d.im, d.c, d.ext);
        let m = (self.r.v(im) & 0xFFFF) as i16 as i32 as u32;
        let iv = self.r.v(ii);
        let nv = if ext {
            iv.wrapping_add(m) & 0x0FFF_FFFF
        } else {
            (iv & !0x7FFFF) | (iv.wrapping_add(m) & 0x7FFFF)
        };
        self.r.set(ii, nv);
        let cv = self.r.v(c).wrapping_sub(1) & 0xFFFF;
        self.r.set(c, cv);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Loads the TCB at CP; false if CP is zero.
    pub(crate) fn dma_load_tcb(&mut self, ch: usize, link: &mut dyn CoreLink) -> bool {
        let Some(cpi) = self.dma[ch].cp else {
            return false;
        };
        let p = self.cp_addr(ch, self.r.v(cpi));
        if p == 0 {
            return false;
        }
        let tcb = self.dma[ch].tcb.clone();
        let n = tcb.len() as u32;
        for (k, &ri) in tcb.iter().enumerate() {
            // each parameter register keeps only its width (HWR tables 3-2..3-5: internal
            // index 19 bits on the 0x80000 offset, modify and count 16, chain pointer 20, SPORT
            // index 28, chain pointer 29 with PCI at bit 19, table 3-12): a TCB index written as a full address (0xC62D4)
            // reads back as 0x462D4, as after a core write
            let v = self.mem_rd32(p - (n - 1 - k as u32), link) & self.r.regs[ri].wmask;
            self.r.set(ri, v);
            let a = self.r.regs[ri].addr;
            self.trace_reg(crate::Initiator::Dma(ch as u16), a, (v, true));
        }
        // the TCB load locks the bus for the table 3-32 cycles (HWR 3-37)
        let cost = self.cclk_ps(self.dma[ch].tcb_cyc);
        let busy = self.arb_xfer((self.dma[ch].req, p, false), (self.now, Some(cost)), link);
        let d = &mut self.dma[ch];
        d.busy_until = busy;
        d.active = true;
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    fn dma_block_end(&mut self, ch: usize, link: &mut dyn CoreLink) -> u32 {
        let f = BLOCK_DONE;
        let next = self.dma[ch]
            .cp
            .filter(|_| self.dma[ch].chen)
            .map(|cpi| self.r.v(cpi));
        if let Some(cp) = next.filter(|&cp| self.cp_addr(ch, cp) != 0) {
            let pci = cp >> 19 & 1 != 0;
            self.dma_load_tcb(ch, link);
            return f | CHAIN_NEXT | if pci { IRQ } else { 0 };
        }
        self.dma[ch].active = false;
        f | ALL_DONE | IRQ
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Peripheral -> memory, one word.
    pub(crate) fn dma_put(&mut self, ch: usize, w: u32, link: &mut dyn CoreLink) -> u32 {
        if !self.dma[ch].active {
            return ERR;
        }
        let a = self.dma_addr(ch);
        self.trace_mem(ch, a, (w as u64, true));
        self.mem_wr32(a, w, link);
        self.dma[ch].ready_at = self.arb_xfer((self.dma[ch].req, a, true), (self.now, None), link);
        self.dma_advance(ch);
        if self.r.v(self.dma[ch].c) == 0 {
            return self.dma_block_end(ch, link);
        }
        0
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Memory -> peripheral, one word.
    pub(crate) fn dma_get(&mut self, ch: usize, link: &mut dyn CoreLink) -> (u32, u32) {
        if !self.dma[ch].active {
            return (0, ERR);
        }
        let a = self.dma_addr(ch);
        let w = self.mem_rd32(a, link);
        self.trace_mem(ch, a, (w as u64, false));
        self.dma[ch].ready_at = self.arb_xfer((self.dma[ch].req, a, false), (self.now, None), link);
        self.dma_advance(ch);
        if self.r.v(self.dma[ch].c) == 0 {
            return (w, self.dma_block_end(ch, link));
        }
        (w, 0)
    }
}
