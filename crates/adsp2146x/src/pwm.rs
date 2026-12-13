// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! PWM groups 0-3, HWR chapter 8 (8-1..8-22) and A-66..A-72.
//!
//! Each group has a PCLK timer:
//!
//! - Edge-aligned: the period is PWMPERIOD PCLK (8-16).
//! - Center-aligned: each half period is PWMPERIOD PCLK, so Ts = 2 x PWMPERIOD (worked example,
//!   8-5; open question 53).
//!
//! What a period does:
//!
//! - At every period start the group latches PWMPERIOD, PWMDT, the duty registers and PWMSEG.
//!   In center-aligned double-update mode it latches them again at the mid-point (8-19).
//! - The same boundaries set the group's PWMGSTAT bit when PWM_IRQEN is set. PWMI is the OR of
//!   the PWMGSTAT bits, and they are cleared with W1C (8-20).
//! - PWMSTAT.PWM_PHASE is 0 in the first half of a center-aligned period. It is always 1 in
//!   edge-aligned mode.
//!
//! PWMGCTL takes the enable/disable pairs as described on A-66:
//!
//! - Disable wins over enable.
//! - PWM_SYNCEN starts the counter without enabling the outputs.
//!
//! On-times per output follow 8-8..8-10, with dead time, crossover and PWMSEG output disable.
//! [`Adsp2146x::pwm_on_times`] reports them per period.
//!
//! The pins (AMI address pins 8-23, table 8-3) are not driven, and PWMDBG reads 0. Emergency
//! dead time (8-13) is not modelled.

use crate::irq::src;
use crate::regs::{Blk, RO};
use crate::{Adsp2146x, CoreLink, Ev};
use sim_core::sched::EventId;
use sim_core::Ps;

const CTL: u16 = 0;
const STAT: u16 = 1;
const PERIOD: u16 = 2;
const DT: u16 = 3;
const A: u16 = 5;
const B: u16 = 6;
const SEG: u16 = 8;
const AL: u16 = 0xA;
const BL: u16 = 0xB;
const DBG: u16 = 0xE;
const POL: u16 = 0xF;
const GCTL: u16 = 0x100;
const GSTAT: u16 = 0x101;

const ALIGN: u32 = 1 << 0;
const PAIR: u32 = 1 << 1;
const UPDATE: u32 = 1 << 2;
const IRQEN: u32 = 1 << 5;

const BASE: [u32; 4] = [0x3000, 0x3010, 0x3400, 0x3410];

/// Values latched into the timing unit for one half (center) or one period (edge).
#[derive(Clone, Copy, Default, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Latch {
    ctl: u32,
    period: u32,
    dt: u32,
    duty: [i32; 4], // A, B, AL, BL
    seg: u32,
}

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Group {
    /// outputs enabled (PWM_EN)
    en: bool,
    /// counter runs without outputs (PWM_SYNCEN)
    sync: bool,
    ev: Option<EventId>,
    /// start of the current period / half
    t0: Ps,
    second_half: bool,
    /// latched values of the first and second half (edge: both the same)
    h: [Latch; 2],
}

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct PwmState {
    reg: [[usize; 16]; 4],
    gctl: usize,
    gstat: usize,
    g: [Group; 4],
}

impl Adsp2146x {
    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn pwm_init(&mut self) {
        let tab: [(u16, &str, u32, u32, u8); 11] = [
            (CTL, "PWMCTL", 0, 0x27, 0),
            (STAT, "PWMSTAT", 0x09, 0, RO),
            (PERIOD, "PWMPERIOD", 0, 0xFFFF, 0),
            (DT, "PWMDT", 0, 0x3FF, 0),
            (A, "PWMA", 0, 0xFFFF, 0),
            (B, "PWMB", 0, 0xFFFF, 0),
            (SEG, "PWMSEG", 0, 0x3F, 0),
            (AL, "PWMAL", 0, 0xFFFF, 0),
            (BL, "PWMBL", 0, 0xFFFF, 0),
            (DBG, "PWMDBG", 0, 0, RO),
            (POL, "PWMPOL", 0xFF, 0xFF, 0),
        ];
        for (g, &b) in BASE.iter().enumerate() {
            for &(id, n, rst, wm, fl) in &tab {
                self.pwm.reg[g][id as usize] = self.r.add(
                    (b + id as u32, format!("{n}{g}")),
                    (rst, wm, 0, fl),
                    (Blk::Pwm, id, g as u8),
                );
            }
        }
        self.pwm.gctl = self
            .r
            .add((0x3800, "PWMGCTL"), (0, 0, 0, 0), (Blk::Pwm, GCTL, 0));
        self.pwm.gstat = self
            .r
            .add((0x3801, "PWMGSTAT"), (0, 0, 0xF, 0), (Blk::Pwm, GSTAT, 0));
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn pwm_reset(&mut self) {
        let (reg, gctl, gstat) = (self.pwm.reg, self.pwm.gctl, self.pwm.gstat);
        self.pwm = PwmState {
            reg,
            gctl,
            gstat,
            ..Default::default()
        };
    }

    // TRLC-LINKS: REQ-SIM-008
    fn pv(&self, g: usize, id: u16) -> u32 {
        self.r.v(self.pwm.reg[g][id as usize])
    }

    // TRLC-LINKS: REQ-SIM-008
    fn pwm_latch(&self, g: usize) -> Latch {
        let s16 = |v: u32| v as u16 as i16 as i32;
        Latch {
            ctl: self.pv(g, CTL),
            period: self.pv(g, PERIOD),
            dt: self.pv(g, DT),
            duty: [
                s16(self.pv(g, A)),
                s16(self.pv(g, B)),
                s16(self.pv(g, AL)),
                s16(self.pv(g, BL)),
            ],
            seg: self.pv(g, SEG),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn pwm_irq(&mut self, link: &mut dyn CoreLink) {
        let st = self.r.v(self.pwm.gstat) & 0xF;
        self.irq_level(src::PWM, st != 0, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn pwm_stat(&mut self, g: usize) {
        let x = &self.pwm.g[g];
        let center = x.h[0].ctl & ALIGN != 0;
        let running = x.en || x.sync;
        let phase = !center || x.second_half || !running;
        let pair = x.h[0].ctl & PAIR != 0 && running;
        let i = self.pwm.reg[g][STAT as usize];
        let v = (self.r.v(i) & !5) | phase as u32 | (pair as u32) << 2;
        self.r.set(i, v);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A period starts now (`second` = false) or, center-aligned, its second half.
    fn pwm_boundary(&mut self, g: usize, second: bool, link: &mut dyn CoreLink) {
        let double = self.pwm_take_latch(g, second);
        // interrupt at the period start, and at the mid-point in double update (8-19)
        if (!second || double) && self.pv(g, CTL) & IRQEN != 0 {
            let i = self.pwm.gstat;
            let v = self.r.v(i) | 1 << g;
            self.r.set(i, v);
            self.pwm_irq(link);
        }
        self.pwm_stat(g);
        self.pwm_schedule(g, second);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The registers take effect at the period start, and at the mid-point in double update
    /// mode (returned).
    fn pwm_take_latch(&mut self, g: usize, second: bool) -> bool {
        let l = self.pwm_latch(g);
        let ctl = if second {
            self.pwm.g[g].h[0].ctl
        } else {
            l.ctl
        };
        let double = ctl & ALIGN != 0 && ctl & UPDATE != 0;
        let y = &mut self.pwm.g[g];
        y.second_half = second;
        y.t0 = self.now;
        if !second {
            y.h = [l, l];
        } else if double {
            y.h[1] = l;
        }
        double
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// The next boundary, one (half) period on.
    fn pwm_schedule(&mut self, g: usize, second: bool) {
        let p = self.pwm.g[g].h[second as usize].period;
        if p < 2 {
            self.info(format!(
                "PWM{g}: PWMPERIOD {p} is not defined (8-5); the group stops"
            ));
            self.pwm.g[g].ev = None;
            return;
        }
        let at = self.now + self.pclk_ps(p as u64);
        self.pwm.g[g].ev = Some(self.sched.at(at, Ev::Pwm(g as u8)));
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn pwm_event(&mut self, g: usize, link: &mut dyn CoreLink) {
        self.pwm.g[g].ev = None;
        if !self.pwm_running(g) {
            return;
        }
        let center = self.pwm.g[g].h[0].ctl & ALIGN != 0;
        let mid = center && !self.pwm.g[g].second_half;
        self.pwm_boundary(g, mid, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn pwm_running(&self, g: usize) -> bool {
        self.pwm.g[g].en || self.pwm.g[g].sync
    }

    // TRLC-LINKS: REQ-SIM-008
    fn pwm_gctl_write(&mut self, v: u32, link: &mut dyn CoreLink) {
        for g in 0..4 {
            self.pwm_group_ctl(g, v, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// PWMGCTL enable/disable and sync enable/disable bits of group `g` (disable wins).
    fn pwm_group_ctl(&mut self, g: usize, v: u32, link: &mut dyn CoreLink) {
        let was = self.pwm_running(g);
        let bit = |n: usize| v >> n & 1 != 0;
        set_unless_cleared(&mut self.pwm.g[g].en, (bit(2 * g), bit(2 * g + 1)));
        set_unless_cleared(&mut self.pwm.g[g].sync, (bit(8 + 2 * g), bit(9 + 2 * g)));
        let now = self.pwm_running(g);
        if now && !was {
            self.pwm_group_start(g, link);
        } else if !now && was {
            if let Some(e) = self.pwm.g[g].ev.take() {
                self.sched.cancel(e);
            }
            self.pwm.g[g].second_half = false;
            self.pwm_stat(g);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn pwm_group_start(&mut self, g: usize, link: &mut dyn CoreLink) {
        if self.pmctl1() & crate::sys::off::PWM != 0 {
            self.unimpl(format!(
                "PWM{g} enabled while PMCTL1.PWMOFF stops its clock (23-11)"
            ));
            return;
        }
        self.pwm_boundary(g, false, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn pwm_read(&mut self, i: usize) -> Option<u32> {
        match self.r.regs[i].id {
            GCTL => Some(self.pwm_gctl_status()),
            DBG => {
                if !self.r.regs[i].warned {
                    self.r.regs[i].warned = true;
                    self.info("PWMDBG output observation is not modelled; reads 0");
                }
                Some(0)
            }
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Enable status on both bits of each pair (A-66).
    fn pwm_gctl_status(&self) -> u32 {
        let mut v = 0;
        for (g, x) in self.pwm.g.iter().enumerate() {
            v |= if x.en { 3 << (2 * g) } else { 0 };
            v |= if x.sync { 3 << (8 + 2 * g) } else { 0 };
        }
        v
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn pwm_write(&mut self, i: usize, v: u32, link: &mut dyn CoreLink) -> bool {
        match self.r.regs[i].id {
            GCTL => {
                self.pwm_gctl_write(v & 0xFFFF, link);
                true
            }
            GSTAT => {
                self.r.store(i, v);
                self.pwm_irq(link);
                true
            }
            _ => false,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Length of group `g`'s current PWM period (both halves when center-aligned).
    pub fn pwm_period(&self, g: usize) -> Ps {
        let x = &self.pwm.g[g];
        if x.h[0].ctl & ALIGN != 0 {
            self.pclk_ps(x.h[0].period as u64 + x.h[1].period as u64)
        } else {
            self.pclk_ps(x.h[0].period as u64)
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Active (on) time of the outputs [AH, AL, BH, BL] of group `g` over the current period,
    /// or None if the group's outputs are not enabled. 8-8..8-10 (center), 8-16 (edge).
    pub fn pwm_on_times(&self, g: usize) -> Option<[Ps; 4]> {
        let x = &self.pwm.g[g];
        if !x.en {
            return None;
        }
        let l0 = x.h[0];
        let center = l0.ctl & ALIGN != 0;
        let paired = l0.ctl & PAIR != 0;
        // counts in PCLK per output [AH, AL, BH, BL]
        let mut on = [0i64; 4];
        let halves: &[Latch] = if center { &x.h } else { &x.h[..1] };
        for l in halves {
            for ch in 0..2 {
                let (th, tl) = channel_on(l, ch, (center, paired));
                let span = l.period as i64;
                on[2 * ch] += th.clamp(0, span);
                on[2 * ch + 1] += tl.clamp(0, span);
            }
        }
        Some(self.pwm_outputs(on, l0.seg))
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Crossover (A: bit 5, B: bit 4), then output disable (A-71), table order 8-14.
    fn pwm_outputs(&self, mut on: [i64; 4], seg: u32) -> [Ps; 4] {
        if seg & (1 << 5) != 0 {
            on.swap(0, 1);
        }
        if seg & (1 << 4) != 0 {
            on.swap(2, 3);
        }
        let dis = [seg >> 2 & 1, seg >> 3 & 1, seg & 1, seg >> 1 & 1];
        let mut out = [0; 4];
        for k in 0..4 {
            out[k] = if dis[k] != 0 {
                0
            } else {
                self.pclk_ps(on[k].max(0) as u64)
            };
        }
        out
    }
}

// TRLC-LINKS: REQ-SIM-008
/// `flag` set by `on`, cleared by `off` (which wins).
fn set_unless_cleared(flag: &mut bool, (on, off): (bool, bool)) {
    if off {
        *flag = false;
    } else if on {
        *flag = true;
    }
}

// TRLC-LINKS: REQ-SIM-008
/// High and low side on times of channel `ch` (A, B) over one (half) period of latch `l`.
fn channel_on(l: &Latch, ch: usize, (center, paired): (bool, bool)) -> (i64, i64) {
    let p = l.period as i64;
    let dt = l.dt as i64;
    let hi = l.duty[ch] as i64;
    let lo = if paired { -hi } else { l.duty[2 + ch] as i64 };
    if center {
        // per half: P/2 + duty - DT (dead time only between paired outputs)
        let d = if paired { dt } else { 0 };
        return (p / 2 + hi - d, p / 2 + lo - d);
    }
    // edge: width = ceil(P/2) + duty; paired low side = rest minus 2 DT
    let w = (p + 1) / 2 + hi;
    let wl = if paired {
        p - w.clamp(0, p) - 2 * dt
    } else {
        (p + 1) / 2 + lo
    };
    (w, wl)
}
