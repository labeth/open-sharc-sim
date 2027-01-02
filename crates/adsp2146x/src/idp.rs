// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! Input data port, serial inputs SIP0-7. HWR chapter 12, A-174..A-182.
//!
//! Frame-level model: each enabled channel (IDP_EN, IDP_ENx) takes its clock, frame sync and
//! data from the SRU (IDP_CLKx_I, IDP_FSx_I, IDP_DATx_I) and, at the end of every frame, pushes
//! the left then the right word into the 8-deep FIFO in the IDP_FIFO format (table 12-8:
//! bits 31-4 data, bit 3 left, bits 2-0 channel; 32-bit modes carry plain data). FIFO words
//! leave by core reads of IDP_FIFO or by the channel's DMA (standard I/M/C or ping-pong
//! IA/IB/PC, channel bits cleared, HWR 12-20). Interrupts: DAI_INT_8 (IDP_FIFO_GTN, FIFO
//! holding more than IDP_NSET words, not with DMA), DAI_INT_9 (FIFO overflow, open question),
//! DAI_INT_10+x (end of channel x's DMA).
//!
//! PDAP (IDP_PP_CTL.IDP_PDAP_EN, 12-8..12-13, A-178): takes over IDP channel 0. On each
//! active edge of PDAP_CLK_I (the IDP0 clock input, or AMI_ADDR2 with IDP_PP_SELECT) that
//! PDAP_HOLD_I (the IDP0 frame sync input / AMI_ADDR3) does not hold, it latches the 20 data
//! inputs PDAP_20-1 (DAI_PB20-1 or AMI_ADDR23-4) through IDP_PDAPMASK and packs them:
//! - by 4: bits 19-12 into bytes 0, 1, 2, 3
//! - by 3: bits 19-10, then 19-9 twice, into bits 9-0, 20-10, 31-21
//! - by 2: bits 19-4 into halves 15-0, 31-16
//! - none: bits 19-0 into bits 31-12, the 12 LSBs cleared
//!
//! Each finished word enters the FIFO, or goes through channel 0's DMA, unchanged. The inputs
//! come from [`PdapPeer`] when the board provides one, otherwise from the static DAI pin
//! levels. PDAP_STRB_O is not driven.

use crate::regs::{Blk, RO};
use crate::sru::{dest, sig};
use crate::{Adsp2146x, CoreLink, Ev, Port};
use sim_core::sched::EventId;
use sim_core::Ps;
use std::collections::VecDeque;

const CTL0: u16 = 0;
const CTL1: u16 = 1;
const CTL2: u16 = 2;
const PPCTL: u16 = 3;
const FIFO: u16 = 4;
const STAT0: u16 = 5;
const STAT1: u16 = 6;
const I: u16 = 8; // ..15
const IA: u16 = 16;
const IB: u16 = 24;
const M: u16 = 32;
const C: u16 = 40;
const PC: u16 = 48;

const IDP_BHD: u32 = 1 << 4;
const IDP_DMA_EN: u32 = 1 << 5;
const IDP_CLROVR: u32 = 1 << 6;
const IDP_EN: u32 = 1 << 7;

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Ch {
    ev: Option<EventId>,
    frame: u64,
    origin: Ps,
    period: f64,
    bits: u32,
    /// ping-pong: false = A (ping) active
    pong: bool,
    /// running ping-pong count
    pcount: u32,
    dma_done: bool,
}

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct IdpState {
    reg: Vec<usize>,
    fifo: VecDeque<u32>,
    ch: [Ch; 8],
    ovf: u32,
    pdap: Pdap,
}

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Pdap {
    ev: Option<EventId>,
    /// active edge k is at `origin + k x num/den` ps
    origin: Ps,
    num: u128,
    den: u128,
    k: u64,
    /// samples packed so far into `acc`
    n: u32,
    acc: u32,
}

/// The device on the PDAP inputs (board side).
pub trait PdapPeer {
    /// The 20 data inputs PDAP_20-1 (bit 19 = PDAP_20) and the PDAP_HOLD_I level at the
    /// active clock edge at `at`.
    fn sample(&mut self, at: Ps) -> (u32, bool);
}

const PDAP_EN: u32 = 1 << 31;
const PDAP_RESET: u32 = 1 << 30;
const PDAP_CLKEDGE: u32 = 1 << 29;
const PP_SELECT: u32 = 1 << 26;

// TRLC-LINKS: REQ-SIM-008
/// The part of packed word for PDAP sample `n` (data `d`) in packing mode `mode` (A-180),
/// and the samples per word.
fn pdap_part(mode: u32, d: u32, n: u32) -> (u32, u32) {
    match mode {
        0 => (((d >> 12) & 0xFF) << (8 * n), 4),
        1 => (pdap_part_3(d, n), 3),
        2 => (((d >> 4) & 0xFFFF) << (16 * n), 2),
        _ => (d << 12, 1),
    }
}

// TRLC-LINKS: REQ-SIM-008
/// Three samples (10, 11, 11 bits) per word.
fn pdap_part_3(d: u32, n: u32) -> u32 {
    match n {
        0 => (d >> 10) & 0x3FF,
        1 => ((d >> 9) & 0x7FF) << 10,
        _ => ((d >> 9) & 0x7FF) << 21,
    }
}

// TRLC-LINKS: REQ-SIM-008
/// The `n` bits before `end` of a right-justified channel that starts at `start`, MSB first.
/// Bits before the channel (a frame shorter than the 64 bits of HWR 12-6) read 0.
pub(crate) fn right_justified(bits: &[bool], (start, end): (usize, usize), n: usize) -> u32 {
    let bit = |k: usize| k >= n + start && bits.get(k - n).copied().unwrap_or(false);
    (0..n).fold(0, |w, i| w << 1 | u32::from(bit(end + i)))
}

impl Adsp2146x {
    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn idp_init(&mut self) {
        let mut reg = vec![0usize; 56];
        for (id, n, wm, fl) in [
            (CTL0, "IDP_CTL0", 0xFFFF_FFBF, 0),
            (CTL1, "IDP_CTL1", 0x01FF_FFFF, 0),
            (CTL2, "IDP_CTL2", 0xFF, 0),
            (PPCTL, "IDP_PP_CTL", 0xBFFF_FFFF, 0),
            (FIFO, "IDP_FIFO", 0, RO),
            (STAT0, "DAI_STAT0", 0, RO),
            (STAT1, "DAI_STAT1", 0, RO),
        ] {
            reg[id as usize] = self.idp_reg((id, n.into()), (wm, fl));
        }
        for x in 0..8u16 {
            for (id, n, wm) in [
                (I, format!("IDP_DMA_I{x}"), 0x7FFFF),
                (IA, format!("IDP_DMA_I{x}A"), 0x7FFFF),
                (IB, format!("IDP_DMA_I{x}B"), 0x7FFFF),
                (M, format!("IDP_DMA_M{x}"), 0xFFFF),
                (C, format!("IDP_DMA_C{x}"), 0xFFFF),
                (PC, format!("IDP_DMA_PC{x}"), 0xFFFF),
            ] {
                reg[(id + x) as usize] = self.idp_reg((id + x, n), (wm, 0));
            }
        }
        self.idp.reg = reg;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Add IDP register `n` (id `id`) at its appendix B address with its reset value.
    fn idp_reg(&mut self, (id, n): (u16, String), (wm, fl): (u32, u8)) -> usize {
        let a = crate::appb::APPB
            .iter()
            .find(|e| e.0 == n.as_str())
            .unwrap();
        self.r.add((a.1, n), (a.2, wm, 0, fl), (Blk::Idp, id, 0))
    }

    // TRLC-LINKS: REQ-SIM-008
    fn dv(&self, id: u16) -> u32 {
        self.r.v(self.idp.reg[id as usize])
    }
    // TRLC-LINKS: REQ-SIM-008
    fn dset(&mut self, id: u16, v: u32) {
        let i = self.idp.reg[id as usize];
        self.r.set(i, v)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn idp_smode(&self, x: usize) -> u32 {
        (self.dv(CTL0) >> (8 + 3 * x)) & 7
    }

    // TRLC-LINKS: REQ-SIM-008
    fn idp_dma_on(&self, x: usize) -> bool {
        self.dv(CTL0) & IDP_DMA_EN != 0 && self.dv(CTL1) >> (8 + x) & 1 != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    /// (Re)starts the frame events of every enabled channel.
    pub(crate) fn idp_restart(&mut self, link: &mut dyn CoreLink) {
        let _ = link;
        self.pdap_restart();
        for x in 0..8 {
            let running = self.idp.ch[x].ev.take();
            let off = self.dv(CTL0) & IDP_EN == 0 || self.dv(CTL1) >> x & 1 == 0;
            if !off && !self.pdap_on(x) {
                self.idp_start_channel(x, running);
            } else if let Some(e) = running {
                self.sched.cancel(e);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Start channel `x` on its frame sync, or go on (`running`: the event at the end of its
    /// frame in progress) when its clocks are as before.
    fn idp_start_channel(&mut self, x: usize, running: Option<EventId>) {
        let clock = self.idp_clock(x);
        let ch = &mut self.idp.ch[x];
        if running.is_some() && clock == Some((ch.origin, ch.period, ch.bits)) {
            ch.ev = running;
            return;
        }
        if let Some(e) = running {
            self.sched.cancel(e);
        }
        let Some((o, period, bits)) = clock else {
            return;
        };
        let f0 = ((self.now as f64 - o as f64) / period).floor().max(0.0) as u64 + 1;
        let ch = &mut self.idp.ch[x];
        ch.origin = o;
        ch.period = period;
        ch.bits = bits;
        ch.frame = f0;
        // the frame's words are complete at the next frame start
        let at = o + ((f0 + 1) as f64 * period) as Ps;
        ch.ev = Some(self.sched.at(at, Ev::Idp(x as u8)));
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Frame origin, frame period (ps) and bits per frame of channel `x`; unused channels are
    /// routed to LOW (HWR 12-16).
    fn idp_clock(&mut self, x: usize) -> Option<(Ps, f64, u32)> {
        let i2s = self.idp_smode(x) & 1 == 1 && self.idp_smode(x) < 4;
        let s = self.sru_trace(dest::IDP_FS + x as u16);
        if s == sig::LOW || s == sig::HIGH {
            return None;
        }
        let Some((o, n, d)) = self.audio_src_frame(s, i2s) else {
            self.unimpl(format!(
                "IDP channel {x}: frame sync from a source without a modelled clock"
            ));
            return None;
        };
        let period = n as f64 / d as f64;
        let c = self.sru_trace(dest::IDP_CLK + x as u16);
        let bits = self
            .clock_period(c)
            .map(|(bn, bd)| (period / (bn as f64 / bd as f64)).round() as u32)
            .unwrap_or(64)
            .max(2);
        if bits < 64 {
            self.unimpl(format!(
                "IDP channel {x}: a frame of {bits} bits (64 expected, HWR 12-6)"
            ));
        }
        Some((o, period, bits))
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// The bit period of a serial clock signal: a DAI pin's, a PCG's or a SPORT's.
    fn clock_period(&mut self, c: u16) -> Option<(u128, u128)> {
        if (sig::DAI_PB1..sig::DAI_PB1 + 20).contains(&c) {
            self.pin_clock_in((c - sig::DAI_PB1 + 1) as u8)
        } else if (sig::PCG_CLK..sig::PCG_CLK + 4).contains(&c) {
            self.pcg_clk_period((c - sig::PCG_CLK) as usize)
        } else if (sig::SP_CLK..sig::SP_CLK + 8).contains(&c) {
            self.sport_bit_period((c - sig::SP_CLK) as usize)
        } else {
            None
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn pdap_on(&self, x: usize) -> bool {
        x == 0 && self.dv(PPCTL) & PDAP_EN != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    /// (Re)starts the PDAP clock edges.
    fn pdap_restart(&mut self) {
        if let Some(e) = self.idp.pdap.ev.take() {
            self.sched.cancel(e);
        }
        let pp = self.dv(PPCTL);
        if pp & PDAP_EN == 0 || self.dv(CTL0) & IDP_EN == 0 {
            return;
        }
        if pp & PP_SELECT != 0 {
            self.unimpl(
                "PDAP on the AMI_ADDR pins (IDP_PP_SELECT = 1): no clock source modelled there",
            );
            return;
        }
        let Some((num, den)) = self.clock_period(self.sru_trace(dest::IDP_CLK)) else {
            self.info("PDAP enabled; PDAP_CLK_I has no modelled clock: no samples");
            return;
        };
        // rising edges at k x period; falling edges half a period later (A-180)
        let half = if pp & PDAP_CLKEDGE != 0 {
            num / (2 * den)
        } else {
            0
        };
        let p = &mut self.idp.pdap;
        p.num = num;
        p.den = den.max(1);
        p.origin = half as Ps;
        let per = num as f64 / den.max(1) as f64;
        p.k = ((self.now as f64 - half as f64) / per).floor().max(-1.0) as i64 as u64 + 1;
        let at = (p.origin as u128 + p.k as u128 * num / p.den) as Ps;
        self.idp.pdap.ev = Some(self.sched.at(at.max(self.now), Ev::Pdap));
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn pdap_edge(&mut self, link: &mut dyn CoreLink) {
        self.idp.pdap.ev = None;
        let (data, hold) = self.pdap_sample(link);
        if !hold {
            self.pdap_pack(data, link);
        }
        let p = &mut self.idp.pdap;
        p.k += 1;
        let next = (p.origin as u128 + p.k as u128 * p.num / p.den) as Ps;
        self.idp.pdap.ev = Some(self.sched.at(next, Ev::Pdap));
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The PDAP data inputs and the hold level now: from the board's device, else from the
    /// DAI pins (hold routed to the IDP FS input).
    fn pdap_sample(&mut self, link: &mut dyn CoreLink) -> (u32, bool) {
        if let Some(p) = link.pdap_peer() {
            return p.sample(self.now);
        }
        let d = (0..20).fold(0u32, |w, k| {
            w | (self.pin(Port::Dai, k as u8 + 1) as u32) << k
        });
        let h = self.sru_trace(dest::IDP_FS);
        let hold = if (sig::DAI_PB1..sig::DAI_PB1 + 20).contains(&h) {
            self.pin(Port::Dai, (h - sig::DAI_PB1 + 1) as u8)
        } else {
            h == sig::HIGH
        };
        (d, hold)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Pack one PDAP sample per IDP_PP_CTL's packing mode; a complete word goes to the FIFO
    /// of channel 0.
    fn pdap_pack(&mut self, data: u32, link: &mut dyn CoreLink) {
        let pp = self.dv(PPCTL);
        let d = data & pp & 0xFFFFF;
        let p = &mut self.idp.pdap;
        let (part, need) = pdap_part((pp >> 27) & 3, d, p.n);
        p.acc |= part;
        p.n += 1;
        if p.n == need {
            let w = p.acc;
            p.acc = 0;
            p.n = 0;
            self.idp_push(0, w, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn idp_frame(&mut self, x: usize, link: &mut dyn CoreLink) {
        let ch = &self.idp.ch[x];
        let (f, o, per, fb) = (ch.frame, ch.origin, ch.period, ch.bits as usize);
        let at = o + (f as f64 * per) as Ps;
        let bits = self.idp_source_bits(x, (at, fb), link);
        let mode = self.idp_smode(x);
        let half = fb / 2;
        let word = |off: usize, len: usize| -> u32 {
            (0..len).fold(0u32, |w, i| {
                w << 1 | bits.get(off + i).copied().unwrap_or(false) as u32
            })
        };
        let fifo_word = |w: u32, left: bool| -> u32 { w & !0xF | (left as u32) << 3 | x as u32 };
        let words: [u32; 2] = match mode {
            // 24-bit left-justified / I2S: 24 data bits + 4 status bits (fig. 12-8)
            0 => [
                fifo_word(word(0, 28) << 4, true),
                fifo_word(word(half, 28) << 4, false),
            ],
            1 => [
                fifo_word(word(1, 28) << 4, true),
                fifo_word(word(half + 1, 28) << 4, false),
            ],
            2 => [word(0, 32), word(half, 32)],
            3 => [word(1, 32), word(half + 1, 32)],
            m => {
                let n = [24usize, 20, 18, 16][(m - 4) as usize];
                [
                    fifo_word(right_justified(&bits, (0, half), n) << (32 - n), true),
                    fifo_word(right_justified(&bits, (half, fb), n) << (32 - n), false),
                ]
            }
        };
        for w in words {
            self.idp_push(x, w, link);
        }
        let ch = &mut self.idp.ch[x];
        ch.frame = f + 1;
        let next = o + ((f + 2) as f64 * per) as Ps;
        ch.ev = Some(self.sched.at(next, Ev::Idp(x as u8)));
    }

    // TRLC-LINKS: REQ-SIM-008
    fn idp_source_bits(
        &mut self,
        x: usize,
        (at, fb): (Ps, usize),
        link: &mut dyn CoreLink,
    ) -> Vec<bool> {
        let s = self.sru_trace(dest::IDP_DAT + x as u16);
        if s == sig::DIR_DAT {
            return self.dir_output_bits(at, fb, link);
        }
        if (sig::SRC_DAT_OP..sig::SRC_DAT_OP + 4).contains(&s) {
            return self.asrc_output_bits((s - sig::SRC_DAT_OP) as usize, (at, fb), link);
        }
        if (sig::SP_DA..sig::SP_DB + 8).contains(&s) {
            let (m, c) = if s < sig::SP_DB {
                ((s - sig::SP_DA) as usize, 0)
            } else {
                ((s - sig::SP_DB) as usize, 1)
            };
            return self
                .sport_tx_bits_pub(m, c, at)
                .unwrap_or_else(|| vec![false; fb]);
        }
        if (sig::DAI_PB1..sig::DAI_PB1 + 20).contains(&s) {
            return self.idp_pin_bits((s - sig::DAI_PB1 + 1) as u8, (at, fb), link);
        }
        vec![s == sig::HIGH; fb]
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A two-slot frame from the device on DAI pin `pin`, or the pin's level.
    fn idp_pin_bits(
        &mut self,
        pin: u8,
        (at, fb): (Ps, usize),
        link: &mut dyn CoreLink,
    ) -> Vec<bool> {
        let sb = if fb.is_multiple_of(2) && fb / 2 <= 32 {
            fb / 2
        } else {
            32
        };
        let req = crate::FrameReq {
            at,
            slots: fb.div_ceil(sb),
            slot_bits: sb as u8,
        };
        let Some(p) = link.audio_peer(pin) else {
            return vec![self.pin(Port::Dai, pin); fb];
        };
        let fr = p.rx(pin, req);
        (0..fb)
            .map(|k| {
                fr.slots
                    .get(k / sb)
                    .map(|w| w >> (31 - k % sb) & 1 != 0)
                    .unwrap_or(false)
            })
            .collect()
    }

    // TRLC-LINKS: REQ-SIM-008
    fn idp_push(&mut self, x: usize, w: u32, link: &mut dyn CoreLink) {
        if self.idp_dma_on(x) {
            self.idp_dma_word(x, w, link);
            return;
        }
        if self.idp.fifo.len() >= 8 {
            // overflow: the word is lost (HWR 12-21)
            self.idp.ovf |= 1 << x;
            self.dai_irq_event(9, true, link);
            return;
        }
        self.idp.fifo.push_back(w);
        self.idp_gtn(link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Moves a word to memory by DMA. Data of a channel whose DMA is finished "is ignored by
    /// the DMA machine" (HWR 12-22, 12-23).
    fn idp_dma_word(&mut self, x: usize, w: u32, link: &mut dyn CoreLink) {
        let raw = self.idp_smode(x) == 2 || self.idp_smode(x) == 3;
        let data = if raw || self.pdap_on(x) { w } else { w & !7 };
        if self.dv(CTL1) >> (16 + x) & 1 != 0 {
            self.idp_ping_pong_word(x, data, link);
            return;
        }
        let x16 = x as u16;
        let c = self.dv(C + x16);
        if c == 0 {
            return;
        }
        self.idp_dma_store((x, I + x16), data, link);
        self.dset(C + x16, c - 1);
        if c == 1 {
            self.idp.ch[x].dma_done = true;
            self.dai_irq_event(10 + x as u32, true, link);
            self.dai_irq_event(10 + x as u32, false, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A ping-pong DMA word: every ping and pong ends with an interrupt; the other buffer
    /// starts (12-20).
    fn idp_ping_pong_word(&mut self, x: usize, data: u32, link: &mut dyn CoreLink) {
        let x16 = x as u16;
        let iid = if self.idp.ch[x].pong { IB } else { IA } + x16;
        if self.idp.ch[x].pcount == 0 {
            self.idp.ch[x].pcount = self.dv(PC + x16);
        }
        self.idp_dma_store((x, iid), data, link);
        self.idp.ch[x].pcount -= 1;
        if self.idp.ch[x].pcount == 0 {
            self.idp.ch[x].pong = !self.idp.ch[x].pong;
            self.dai_irq_event(10 + x as u32, true, link);
            self.dai_irq_event(10 + x as u32, false, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Write `data` at index register `iid` of channel `x` (internal memory, timed on the
    /// bus) and post-modify the index.
    fn idp_dma_store(&mut self, (x, iid): (usize, u16), data: u32, link: &mut dyn CoreLink) {
        let a = 0x80000 | self.dv(iid);
        self.mem_wr32(a, data, link);
        self.arb_xfer(
            (crate::arb::Req::new(crate::arb::grp::D, x as u8), a, true),
            (self.now, None),
            link,
        );
        let m = self.dv(M + x as u16) as u16 as i16 as i32;
        self.dset(iid, (self.dv(iid) as i32 + m) as u32 & 0x7FFFF);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn idp_gtn(&mut self, link: &mut dyn CoreLink) {
        // IDP_FIFO_GTN_INT: more than IDP_NSET words, not generated with DMA (HWR 12-25)
        let nset = (self.dv(CTL0) & 0xF) as usize;
        let dma = self.dv(CTL0) & IDP_DMA_EN != 0 && self.dv(CTL1) >> 8 & 0xFF != 0;
        let l = !dma && self.idp.fifo.len() > nset;
        self.dai_irq_event(8, l, link);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    pub(crate) fn idp_stall(&self, id: u16) -> bool {
        let ctl = self.dv(CTL0);
        let waits = ctl & IDP_BHD == 0 && ctl & IDP_EN != 0;
        id == FIFO && waits && self.idp.fifo.is_empty()
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn idp_read(&mut self, i: usize, link: &mut dyn CoreLink) -> Option<u32> {
        let id = self.r.regs[i].id;
        Some(match id {
            FIFO => {
                let v = self.idp.fifo.pop_front().unwrap_or(0);
                self.idp_gtn(link);
                v
            }
            STAT0 => self.dai_stat0(),
            _ => return None,
        })
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DAI_STAT0: FIFO fill, overflows, ping-pong buffers and active DMA channels.
    fn dai_stat0(&self) -> u32 {
        let mut v = (self.idp.fifo.len() as u32) << 28 | (self.idp.ovf & 0xFF) << 8;
        for x in 0..8 {
            v |= u32::from(self.idp.ch[x].pong) << x;
            v |= u32::from(self.idp_dma_active(x)) << (17 + x);
        }
        v
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Channel `x`'s DMA runs: ping-pong, or words left.
    fn idp_dma_active(&self, x: usize) -> bool {
        let ping = self.dv(CTL1) >> (16 + x) & 1 != 0;
        let left = self.dv(C + x as u16) != 0 && !self.idp.ch[x].dma_done;
        self.idp_dma_on(x) && (ping || left)
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn idp_write(&mut self, i: usize, v: u32, link: &mut dyn CoreLink) -> bool {
        let id = self.r.regs[i].id;
        let old = self.r.v(i);
        self.r.store(i, v);
        match id {
            CTL0 => self.idp_ctl0_written(old, v, link),
            CTL1 => {
                if v & (1 << 31) != 0 {
                    self.idp.fifo.clear(); // IDP_FFCLR
                    let i = self.idp.reg[CTL1 as usize];
                    self.r.clr(i, 1 << 31);
                }
                self.idp_gtn(link);
                self.idp_restart(link);
            }
            PPCTL => {
                if v & PDAP_RESET != 0 {
                    self.pdap_reset();
                }
                self.idp_restart(link);
            }
            _ if (C..C + 8).contains(&id) => {
                self.idp.ch[(id - C) as usize].dma_done = false;
            }
            _ => {}
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    /// IDP_CTL0 written: IDP_CLROVR clears the FIFO and the sticky overflow bits (HWR 12-23,
    /// A-175), disabling flushes the FIFO only (12-22).
    fn idp_ctl0_written(&mut self, old: u32, v: u32, link: &mut dyn CoreLink) {
        if v & IDP_CLROVR != 0 {
            self.idp.ovf = 0;
            self.idp.fifo.clear();
            self.dai_irq_event(9, false, link);
        }
        if old & IDP_EN != 0 && v & IDP_EN == 0 {
            self.idp.fifo.clear();
        }
        self.idp_gtn(link);
        self.idp_restart(link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// PDAP_RESET (RW1S, reads 0) clears the packing unit (A-180).
    fn pdap_reset(&mut self) {
        let i = self.idp.reg[PPCTL as usize];
        self.r.clr(i, PDAP_RESET);
        self.idp.pdap.n = 0;
        self.idp.pdap.acc = 0;
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn idp_reset(&mut self) {
        let reg = std::mem::take(&mut self.idp.reg);
        self.idp = IdpState {
            reg,
            ..Default::default()
        };
    }
}
