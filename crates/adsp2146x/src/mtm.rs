// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! Memory-to-memory DMA (MTM). HWR chapter 6, A-65.
//!
//! Internal normal-word memory to internal normal-word memory: source IIMTMR/IMMTMR/CMTMR,
//! destination IIMTMW/IMMTMW/CMTMW (app. B). Data moves through a two-word buffer at 12 PCLK
//! per 64 bits (HWR 6-5), starting 2 PCLK after MTMDEN (effect latency, 6-5). One MTM
//! interrupt (P15I by default) at the end of the block: the read and write completion
//! interrupts coincide and only one is triggered (HWR 6-4).

use crate::irq::src;
use crate::regs::Blk;
use crate::{Adsp2146x, CoreLink, Ev};
use sim_core::sched::EventId;
use sim_core::Ps;

const CTL: u16 = 0;
const IIW: u16 = 1;
const IIR: u16 = 2;
const IMW: u16 = 3;
const IMR: u16 = 4;
const CW: u16 = 5;
const CR: u16 = 6;

const MTMDEN: u32 = 1 << 0;
const MTMFLUSH: u32 = 1 << 1;
/// read (source) channel active (open question 28)
const MTMDMA1ACT: u32 = 1 << 16;
/// write (destination) channel active
const MTMDMA0ACT: u32 = 1 << 17;

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct MtmState {
    reg: [usize; 7],
    active: bool,
    ev: Option<EventId>,
}

impl Adsp2146x {
    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn mtm_init(&mut self) {
        let t: [(u16, u32, &str, u32); 7] = [
            (CTL, 0x2C01, "MTMCTL", 0x3),
            (IIW, 0x2C10, "IIMTMW", 0x7FFFF),
            (IIR, 0x2C11, "IIMTMR", 0x7FFFF),
            (IMW, 0x2C0E, "IMMTMW", 0xFFFF),
            (IMR, 0x2C0F, "IMMTMR", 0xFFFF),
            (CW, 0x2C16, "CMTMW", 0xFFFF),
            (CR, 0x2C17, "CMTMR", 0xFFFF),
        ];
        for (id, a, n, m) in t {
            self.mtm.reg[id as usize] = self.r.add((a, n), (0, m, 0, 0), (Blk::Mtm, id, 0));
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn mv(&self, id: u16) -> u32 {
        self.r.v(self.mtm.reg[id as usize])
    }
    // TRLC-LINKS: REQ-SIM-008
    fn mset(&mut self, id: u16, v: u32) {
        self.r.set(self.mtm.reg[id as usize], v)
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn mtm_step(&mut self, link: &mut dyn CoreLink) {
        self.mtm.ev = None;
        if !self.mtm.active {
            return;
        }
        if self.mtm_done(link) {
            return;
        }
        let mut words = 0u64;
        let mut t = self.now;
        while words < 32 && self.mtm_left() {
            t = self.mtm_word(t, link);
            words += 1;
        }
        // 12 PCLK per 64-bit pair (HWR 6-6); the transfer ends when its last words are moved
        let at = (self.now + self.pclk_ps(6 * words)).max(t);
        self.mtm.ev = Some(self.sched.at(at, Ev::Mtm));
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Words are left to move: neither count is zero.
    fn mtm_left(&self) -> bool {
        self.mv(CR) != 0 && self.mv(CW) != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A count reached zero: the transfer ends (counts that differ are reported).
    fn mtm_done(&mut self, link: &mut dyn CoreLink) -> bool {
        if self.mtm_left() {
            return false;
        }
        let (cr, cw) = (self.mv(CR), self.mv(CW));
        if cr != cw {
            self.info(format!(
                "MTM: source count {cr} and destination count {cw} differ"
            ));
        }
        self.mtm.active = false;
        self.mtm_finish(link);
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Move one word, timed from `t`; the time its write completes.
    fn mtm_word(&mut self, t: Ps, link: &mut dyn CoreLink) -> Ps {
        let (cr, cw) = (self.mv(CR), self.mv(CW));
        let s = 0x80000 | self.mv(IIR);
        let d = 0x80000 | self.mv(IIW);
        let v = self.mem_rd32(s, link);
        self.mem_wr32(d, v, link);
        // read on MTMRD (group I), write on MTMWR (group H), table 3-29
        use crate::arb::{grp, Req};
        let tr = self.arb_xfer((Req::new(grp::I, 0), s, false), (t, None), link);
        let t = self.arb_xfer((Req::new(grp::H, 0), d, true), (tr, None), link);
        let ir = (self.mv(IIR) as i32 + (self.mv(IMR) as u16 as i16) as i32) as u32 & 0x7FFFF;
        let iw = (self.mv(IIW) as i32 + (self.mv(IMW) as u16 as i16) as i32) as u32 & 0x7FFFF;
        self.mset(IIR, ir);
        self.mset(IIW, iw);
        self.mset(CR, cr - 1);
        self.mset(CW, cw - 1);
        t
    }

    // TRLC-LINKS: REQ-SIM-008
    fn mtm_finish(&mut self, link: &mut dyn CoreLink) {
        self.irq_pulse(src::MTM, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn mtm_read(&mut self, i: usize) -> Option<u32> {
        if self.r.regs[i].id != CTL {
            return None;
        }
        let mut v = self.r.v(i) & MTMDEN;
        if self.mtm.active {
            v |= MTMDMA0ACT | MTMDMA1ACT;
        }
        Some(v)
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn mtm_write(&mut self, i: usize, v: u32, _link: &mut dyn CoreLink) -> bool {
        if self.r.regs[i].id != CTL {
            return false;
        }
        let old = self.r.v(i);
        self.r.set(i, v & MTMDEN);
        if v & MTMFLUSH != 0 && v & MTMDEN != 0 {
            self.info("MTMCTL: MTMFLUSH set together with MTMDEN (HWR 6-3: data corruption)");
        }
        if v & MTMDEN == 0 {
            self.mtm.active = false;
            if let Some(e) = self.mtm.ev.take() {
                self.sched.cancel(e);
            }
        } else if old & MTMDEN == 0 {
            self.mtm_start();
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    /// MTMDEN set: the transfer starts two PCLK later (unless its clock is shut down).
    fn mtm_start(&mut self) {
        if self.pmctl1() & crate::sys::off::MTM != 0 {
            self.unimpl("MTM enabled with PMCTL1.DTCPOFF set: no clock");
            return;
        }
        self.mtm.active = true;
        let at = self.now + self.pclk_ps(2);
        self.mtm.ev = Some(self.sched.at(at, Ev::Mtm));
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn mtm_reset(&mut self) {
        self.mtm.active = false;
        self.mtm.ev = None;
    }
}
