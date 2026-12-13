// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! Peripheral timers 0 and 1. HWR chapter 17, A-264..A-267.
//!
//! - PWM_OUT: on enable (3 PCLK effect latency, HWR 17-24) the period and width are checked
//!   (width 0, period < width or period == width set TIMxOVF and TIMxIRQ and the timer does not
//!   count, HWR 17-8). Otherwise TIMERx_O asserts for 2 x TMxW PCLK and deasserts for
//!   2 x (TMxPRD - TMxW) PCLK (HWR 17-7 "period 2 x TMxPRD and width 2 x TMxW"). Period and
//!   width are taken from the registers at each period start (the buffered update). PRDCNT = 1:
//!   interrupt at each period end; PRDCNT = 0: single pulse, interrupt at its end, timer stops.
//!   The counter counts at PCLK/2 from 0xFFFFFFFF - width (and - (period - width)).
//! - WDTH_CAP: TIMERx_I edges through SRU2. The leading edge (rising if PULSE) starts the count
//!   (TMxCNT = 1); the trailing edge captures the width, the next leading edge the period, both
//!   as PCLK cycles / 2 (HWR 17-11). PRDCNT selects the interrupt. A count reaching 0xFFFFFFFF
//!   disables the timer with TIMxOVF (HWR 17-12).
//! - EXT_CLK: rising edges of TIMERx_I; the first loads 0xFFFFFFFF - TMxPRD, each further edge
//!   increments; reaching 0xFFFFFFFE sets TIMxIRQ; the following edge reloads (HWR 17-13).
//! - TIMxIRQ is a level interrupt source (GPTMR0/1) while set; it is cleared by W1C.

use crate::irq::src;
use crate::regs::Blk;
use crate::sru::{dest, sig};
use crate::{Adsp2146x, CoreLink, Ev};
use sim_core::sched::EventId;
use sim_core::{Ps, PS_PER_S};

const STAT: u16 = 0;
const CTL: u16 = 1;
const CNT: u16 = 2;
const PRD: u16 = 3;
const W: u16 = 4;

// TMxCTL (table A-139)
const PULSE: u32 = 1 << 2;
const PRDCNT: u32 = 1 << 3;
const IRQEN: u32 = 1 << 4;

#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum Phase {
    #[default]
    Idle,
    /// waiting for the enable latency
    Starting,
    /// PWM: in the width part
    Width,
    /// PWM: in the period remainder
    Rest,
    /// WDTH_CAP: enabled, waiting for the first leading edge
    WaitLead,
    /// WDTH_CAP: counting after a leading edge (seen_trailing: width captured)
    Count,
    /// EXT_CLK running
    Ext,
}

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct TmrState {
    stat: usize,
    reg: [[usize; 5]; 2],
    en: [bool; 2],
    phase: [Phase; 2],
    ev: [Option<EventId>; 2],
    /// counter value at seg_t (PWM: PCLK/2 units; WDTH_CAP: PCLK units)
    cnt0: [u32; 2],
    seg_t: [Ps; 2],
    /// WDTH_CAP: a width has been captured since the last leading edge
    trailing_seen: [bool; 2],
    first_period: [bool; 2],
    ext_cnt: [Option<u32>; 2],
    input: [bool; 2],
    /// latched (P, W) of the running PWM period
    cur: [(u32, u32); 2],
}

// TRLC-LINKS: REQ-SIM-008
fn irq_bit(n: usize) -> u32 {
    1 << n
}
// TRLC-LINKS: REQ-SIM-008
fn ovf_bit(n: usize) -> u32 {
    1 << (4 + n)
}
// TRLC-LINKS: REQ-SIM-008
fn en_bits(n: usize) -> u32 {
    3 << (8 + 2 * n)
}

impl Adsp2146x {
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    pub(crate) fn timer_init(&mut self) {
        // HWR app. B: TMSTAT 0x1400 (aliases TM0STAT 0x1400, TM1STAT 0x1408)
        let st = self
            .r
            .add((0x1400, "TMSTAT"), (0, 0, 0, 0), (Blk::Tmr, STAT, 0));
        self.r
            .add((0x1408, "TM1STAT"), (0, 0, 0, 0), (Blk::Tmr, STAT, 1));
        self.tmr.stat = st;
        for n in 0..2usize {
            let b = 0x1401 + 8 * n as u32;
            let r = &mut self.r;
            self.tmr.reg[n] = [
                st,
                r.add(
                    (b, format!("TM{n}CTL")),
                    (0, 0x1F, 0, 0),
                    (Blk::Tmr, CTL, n as u8),
                ),
                r.add(
                    (b + 1, format!("TM{n}CNT")),
                    (0, 0, 0, crate::regs::RO),
                    (Blk::Tmr, CNT, n as u8),
                ),
                r.add(
                    (b + 2, format!("TM{n}PRD")),
                    (0, 0xFFFF_FFFF, 0, 0),
                    (Blk::Tmr, PRD, n as u8),
                ),
                r.add(
                    (b + 3, format!("TM{n}W")),
                    (0, 0xFFFF_FFFF, 0, 0),
                    (Blk::Tmr, W, n as u8),
                ),
            ];
        }
        self.sru_watch(dest::TIMER0);
        self.sru_watch(dest::TIMER1);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn tv(&self, n: usize, k: u16) -> u32 {
        self.r.v(self.tmr.reg[n][k as usize])
    }
    // TRLC-LINKS: REQ-SIM-008
    fn tset(&mut self, n: usize, k: u16, v: u32) {
        self.r.set(self.tmr.reg[n][k as usize], v)
    }
    // TRLC-LINKS: REQ-SIM-008
    fn tstat_or(&mut self, b: u32, link: &mut dyn CoreLink) {
        let st = self.tmr.stat;
        self.r.or(st, b);
        self.tmr_irq(link);
    }
    // TRLC-LINKS: REQ-SIM-008
    fn tmr_irq(&mut self, link: &mut dyn CoreLink) {
        let v = self.r.v(self.tmr.stat);
        self.irq_level(src::GPTMR0, v & 1 != 0, link);
        self.irq_level(src::GPTMR1, v & 2 != 0, link);
    }
    // TRLC-LINKS: REQ-SIM-008
    fn tmr_mode(&self, n: usize) -> u32 {
        self.tv(n, CTL) & 3
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    fn pclk_count(&self, t: Ps) -> u64 {
        (t as u128 * self.pclk_hz() as u128 / PS_PER_S as u128) as u64
    }

    // TRLC-LINKS: REQ-SIM-008
    fn tmr_sched(&mut self, n: usize, at: Ps, ev: Ev) {
        if let Some(e) = self.tmr.ev[n].take() {
            self.sched.cancel(e);
        }
        self.tmr.ev[n] = Some(self.sched.at(at, ev));
    }
    // TRLC-LINKS: REQ-SIM-008
    fn tmr_cancel(&mut self, n: usize) {
        if let Some(e) = self.tmr.ev[n].take() {
            self.sched.cancel(e);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn tmr_out(&mut self, n: usize, asserted: bool, link: &mut dyn CoreLink) {
        let pulse = self.tv(n, CTL) & PULSE != 0;
        let s = if n == 0 { sig::TIMER0 } else { sig::TIMER1 };
        self.sru_set(s, asserted == pulse, link);
    }
    // TRLC-LINKS: REQ-SIM-008
    fn tmr_pben(&mut self, n: usize, link: &mut dyn CoreLink) {
        // driven while TIMODE = 01 (HWR 17-6)
        let pb = if n == 0 {
            sig::TIMER0_PBEN
        } else {
            sig::TIMER1_PBEN
        };
        let pwm = self.tmr_mode(n) == 1;
        self.sru_set(pb, pwm, link);
        if pwm && self.tmr.phase[n] == Phase::Idle {
            self.tmr_out(n, false, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Current counter value as TMxCNT reads it.
    fn tmr_count(&self, n: usize) -> u32 {
        let t = &self.tmr;
        let el = self
            .pclk_count(self.now)
            .saturating_sub(self.pclk_count(t.seg_t[n]));
        match t.phase[n] {
            Phase::Width | Phase::Rest => t.cnt0[n].wrapping_add((el / 2) as u32),
            Phase::Count => t.cnt0[n].wrapping_add(el as u32),
            Phase::Ext => t.ext_cnt[n].unwrap_or(t.cnt0[n]),
            _ => t.cnt0[n],
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn tmr_enable(&mut self, n: usize) {
        if self.tmr.en[n] {
            return;
        }
        if self.pmctl1() & crate::sys::off::TMR != 0 {
            self.unimpl("timer enabled with PMCTL1.TMROFF set: the timers have no clock");
        }
        self.tmr.en[n] = true;
        self.tmr.phase[n] = Phase::Starting;
        // effect latency: the timer starts 3 PCLK cycles after TIMxEN (HWR 17-24)
        let at = self.now + self.pclk_ps(3);
        self.tmr_sched(n, at, Ev::TmrStart(n as u8));
    }

    // TRLC-LINKS: REQ-SIM-008
    fn tmr_disable(&mut self, n: usize, link: &mut dyn CoreLink) {
        if !self.tmr.en[n] {
            return;
        }
        // the counter keeps its state (HWR 17-4)
        let c = self.tmr_count(n);
        self.tmr.cnt0[n] = c;
        self.tmr.en[n] = false;
        self.tmr.phase[n] = Phase::Idle;
        self.tmr_cancel(n);
        if self.tmr_mode(n) == 1 {
            self.tmr_out(n, false, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn tmr_start(&mut self, n: usize, link: &mut dyn CoreLink) {
        self.tmr.ev[n] = None;
        match self.tmr_mode(n) {
            1 => self.pwm_period_start(n, true, link),
            2 => {
                self.tmr.cnt0[n] = 1;
                self.tmr.phase[n] = Phase::WaitLead;
                self.tmr.first_period[n] = true;
                self.tmr.trailing_seen[n] = false;
            }
            3 => {
                self.tmr.phase[n] = Phase::Ext;
                self.tmr.ext_cnt[n] = None;
            }
            _ => {
                // TIMODE = 00: clocks gated off (HWR A-265)
                self.tmr.phase[n] = Phase::Idle;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn pwm_period_start(&mut self, n: usize, first: bool, link: &mut dyn CoreLink) {
        let p = self.tv(n, PRD) & 0x7FFF_FFFF; // bit 31 ignored (HWR 17-7)
        let w = self.tv(n, W) & 0x7FFF_FFFF;
        if w == 0 || p <= w {
            // invalid: TIMxOVF and TIMxIRQ, the counter is not altered (HWR 17-8)
            let irq = if self.tv(n, CTL) & IRQEN != 0 {
                irq_bit(n)
            } else {
                0
            };
            self.tstat_or(ovf_bit(n) | irq, link);
            self.tmr.phase[n] = Phase::Idle;
            if !first {
                self.tmr_out(n, false, link);
            }
            return;
        }
        self.tmr.cur[n] = (p, w);
        self.tmr.phase[n] = Phase::Width;
        self.tmr.cnt0[n] = 0xFFFF_FFFF - w;
        self.tmr.seg_t[n] = self.now;
        self.tmr_out(n, true, link);
        let at = self.now + self.pclk_ps(2 * w as u64);
        self.tmr_sched(n, at, Ev::TmrSeg(n as u8));
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn tmr_seg(&mut self, n: usize, link: &mut dyn CoreLink) {
        self.tmr.ev[n] = None;
        let ctl = self.tv(n, CTL);
        match self.tmr.phase[n] {
            Phase::Width => self.tmr_width_end(n, ctl, link),
            Phase::Rest => {
                if ctl & IRQEN != 0 {
                    self.tstat_or(irq_bit(n), link);
                }
                self.pwm_period_start(n, false, link);
            }
            Phase::Count => {
                // WDTH_CAP count reached 0xFFFFFFFF: disabled, overflow (HWR 17-12)
                let irq = if ctl & IRQEN != 0 { irq_bit(n) } else { 0 };
                self.tmr_stop(n);
                self.tstat_or(ovf_bit(n) | irq, link);
            }
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The count stops at 0xFFFFFFFF and the timer is disabled.
    fn tmr_stop(&mut self, n: usize) {
        self.tmr.cnt0[n] = 0xFFFF_FFFF;
        self.tmr.en[n] = false;
        self.tmr.phase[n] = Phase::Idle;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// PWM_OUT pulse ended: the rest of the period follows, or a single pulse interrupts at
    /// its end and the timer stops (HWR 17-9).
    fn tmr_width_end(&mut self, n: usize, ctl: u32, link: &mut dyn CoreLink) {
        self.tmr_out(n, false, link);
        if ctl & PRDCNT == 0 {
            if ctl & IRQEN != 0 {
                self.tstat_or(irq_bit(n), link);
            }
            self.tmr_stop(n);
            return;
        }
        let (p, w) = self.tmr.cur[n];
        self.tmr.phase[n] = Phase::Rest;
        self.tmr.cnt0[n] = 0xFFFF_FFFF - (p - w);
        self.tmr.seg_t[n] = self.now;
        let at = self.now + self.pclk_ps(2 * (p - w) as u64);
        self.tmr_sched(n, at, Ev::TmrSeg(n as u8));
    }

    // TRLC-LINKS: REQ-SIM-008
    /// TIMERx_I changed (SRU2).
    pub(crate) fn tmr_input(&mut self, n: usize, level: bool, link: &mut dyn CoreLink) {
        let old = self.tmr.input[n];
        self.tmr.input[n] = level;
        if old == level || !self.tmr.en[n] {
            return;
        }
        let ctl = self.tv(n, CTL);
        match self.tmr.phase[n] {
            Phase::WaitLead | Phase::Count => self.tmr_capture_edge(n, (ctl, level), link),
            Phase::Ext if level => self.tmr_ext_edge(n, ctl, link),
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// WDTH_CAP: an edge of TIMERx_I (leading per PULSE_HI).
    fn tmr_capture_edge(&mut self, n: usize, (ctl, level): (u32, bool), link: &mut dyn CoreLink) {
        let lead = level == (ctl & PULSE != 0);
        let el = self.pclk_count(self.now) - self.pclk_count(self.tmr.seg_t[n]);
        let cnt = 1u64 + el;
        if lead {
            self.tmr_capture_lead(n, (ctl, cnt), link);
        } else if self.tmr.phase[n] == Phase::Count && !self.tmr.trailing_seen[n] {
            self.tmr_capture_trail(n, (ctl, cnt), link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// WDTH_CAP leading edge: the period is captured (count / 2) unless this is the first,
    /// and a new count starts.
    fn tmr_capture_lead(&mut self, n: usize, (ctl, cnt): (u32, u64), link: &mut dyn CoreLink) {
        if self.tmr.phase[n] == Phase::Count {
            self.tset(n, PRD, (cnt / 2) as u32);
            if ctl & PRDCNT != 0 && ctl & IRQEN != 0 {
                self.tstat_or(irq_bit(n), link);
            }
        }
        self.tmr.phase[n] = Phase::Count;
        self.tmr.cnt0[n] = 1;
        self.tmr.seg_t[n] = self.now;
        self.tmr.trailing_seen[n] = false;
        let at = self.now + self.pclk_ps(0xFFFF_FFFE);
        self.tmr_sched(n, at, Ev::TmrSeg(n as u8));
    }

    // TRLC-LINKS: REQ-SIM-008
    /// WDTH_CAP first trailing edge: the width is captured.
    fn tmr_capture_trail(&mut self, n: usize, (ctl, cnt): (u32, u64), link: &mut dyn CoreLink) {
        self.tmr.trailing_seen[n] = true;
        self.tset(n, W, (cnt / 2) as u32);
        if self.tmr.first_period[n] {
            // the first period is not measured yet: reads zero (HWR 17-12)
            self.tset(n, PRD, 0);
            self.tmr.first_period[n] = false;
        }
        if ctl & PRDCNT == 0 && ctl & IRQEN != 0 {
            self.tstat_or(irq_bit(n), link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// EXT_CLK rising edge: the count advances; it interrupts at 0xFFFFFFFE.
    fn tmr_ext_edge(&mut self, n: usize, ctl: u32, link: &mut dyn CoreLink) {
        let p = self.tv(n, PRD);
        let c = match self.tmr.ext_cnt[n] {
            Some(c) if c != 0xFFFF_FFFE => c.wrapping_add(1),
            _ => 0xFFFF_FFFF - p,
        };
        self.tmr.ext_cnt[n] = Some(c);
        if c == 0xFFFF_FFFE && ctl & IRQEN != 0 {
            self.tstat_or(irq_bit(n), link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn tmr_read(&mut self, i: usize) -> Option<u32> {
        let n = self.r.regs[i].unit as usize;
        match self.r.regs[i].id {
            STAT => {
                // TIMxEN on both bits (HWR A-264)
                let en = (0..2)
                    .filter(|&k| self.tmr.en[k])
                    .fold(0, |v, k| v | en_bits(k));
                Some(self.r.v(self.tmr.stat) & 0x33 | en)
            }
            CNT => {
                if self.tmr.en[n] {
                    self.unimpl(format!(
                        "TM{n}CNT read while the timer runs (HWR 17-4: not reliable)"
                    ));
                }
                Some(self.tmr_count(n))
            }
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn tmr_write(&mut self, i: usize, v: u32, link: &mut dyn CoreLink) -> bool {
        let n = self.r.regs[i].unit as usize;
        match self.r.regs[i].id {
            STAT => {
                // TIMxIRQ W1C; TIMxOVF cleared by writing one as well (open question)
                let st = self.tmr.stat;
                self.r.clr(st, v & 0x33);
                for k in 0..2 {
                    self.tmr_stat_enable(k, v, link);
                }
                self.tmr_irq(link);
                true
            }
            CTL => {
                if self.tmr.en[n] && (self.r.v(i) ^ v) & 3 != 0 {
                    self.info(format!(
                        "TM{n}CTL mode changed while running (HWR 17-25 forbids)"
                    ));
                }
                self.r.store(i, v);
                self.tmr_pben(n, link);
                true
            }
            _ => false,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// TMSTAT TIMxDIS (wins) and TIMxEN of timer `k`.
    fn tmr_stat_enable(&mut self, k: usize, v: u32, link: &mut dyn CoreLink) {
        if v >> (9 + 2 * k) & 1 != 0 {
            self.tmr_disable(k, link);
        } else if v >> (8 + 2 * k) & 1 != 0 {
            self.tmr_enable(k);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn tmr_reset(&mut self, link: &mut dyn CoreLink) {
        let inputs = [
            self.sru_dest_level(dest::TIMER0),
            self.sru_dest_level(dest::TIMER1),
        ];
        self.tmr = TmrState {
            stat: self.tmr.stat,
            reg: self.tmr.reg,
            input: inputs,
            ..Default::default()
        };
        for n in 0..2 {
            self.tmr_pben(n, link);
        }
        self.tmr_irq(link);
    }
}
