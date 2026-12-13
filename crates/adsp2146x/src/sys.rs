// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! Power management and PLL (PMCTL, PMCTL1), RUNRSTCTL, ROMID. HWR chapter 23, A-7..A-13;
//! DS "Clock signals" (fVCO = 2 x PLLM x fINPUT, CLK_CFG ratios).
//!
//! Clock model: fINPUT = CLKIN / (INDIV ? 2 : 1); multiplier M = PLLM (0 means 64, i.e. a
//! 128x VCO, HWR table 23-1); fVCO = 2 x M x fINPUT; CCLK = fVCO / PLLD divider (2, 4, 8, 16);
//! in bypass CCLK = CLKIN (HWR 23-7). PCLK = CCLK / 2 (HWR 23-5).
//! Latching: PLLD/EPCKR/LCKR take effect when DIVEN is written 1 (HWR A-9 "Register new
//! divider values"); PLLM/INDIV (VCO) take effect when the PLL leaves bypass (HWR 23-4: "the PLL
//! must be put in bypass mode before the change can take effect").

use crate::regs::{Blk, KEEP_SOFT, RO};
use crate::{Adsp2146x, CoreLink, ResetKind};
use sim_core::{Ps, PS_PER_S};

const PMCTL: u16 = 0;
const PMCTL1: u16 = 1;
const RUNRSTCTL: u16 = 2;

const PLLD_DIV: [u64; 4] = [2, 4, 8, 16];

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct SysState {
    reg: [usize; 4],
    eff_m: u32,
    eff_indiv: bool,
    eff_plld: u32,
    eff_epckr: u32,
    eff_lckr: u32,
    bypass: bool,
    bypass_since: Ps,
    cclk_reported: u64,
}

/// PMCTL1 clock shutdown bits (HWR A-12).
#[allow(dead_code)]
pub(crate) mod off {
    pub const UART0: u32 = 1 << 0;
    pub const TWI: u32 = 1 << 1;
    pub const PWM: u32 = 1 << 2;
    pub const MTM: u32 = 1 << 3;
    pub const DAI: u32 = 1 << 4;
    pub const EP: u32 = 1 << 5;
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// SPORT pair n/2 (SP01OFF .. SP67OFF)
    pub const fn sport(n: usize) -> u32 {
        1 << (6 + n / 2)
    }
    pub const SPI: u32 = 1 << 10;
    pub const TMR: u32 = 1 << 11;
    pub const LP0: u32 = 1 << 12;
    pub const LP1: u32 = 1 << 13;
    pub const ACC: u32 = 1 << 16;
    /// ACCSEL (bits 18-17): 00 FIR, 01 IIR, 10 FFT
    pub const ACCSEL_SHIFT: u32 = 17;
    pub const MLB: u32 = 1 << 19;
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
/// PLLM selected by CLK_CFG1-0 at reset (HWR table A-3, ADSP-2146x column).
fn clkcfg_pllm(cfg: u8) -> u32 {
    match cfg & 3 {
        1 => 32,
        2 => 16,
        _ => 6,
    }
}

impl Adsp2146x {
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    pub(crate) fn sys_init(&mut self) {
        let s = &mut self.sys;
        s.reg[0] = self.r.add(
            (0x2000, "PMCTL"),
            (0, 0, 0, KEEP_SOFT),
            (Blk::Sys, PMCTL, 0),
        );
        s.reg[1] = self.r.add(
            (0x2001, "PMCTL1"),
            (0, 0x000F_3FFF, 0, KEEP_SOFT),
            (Blk::Sys, PMCTL1, 0),
        ); // power management: hardware reset only (table 24-1)
        s.reg[2] = self.r.add(
            (0x2100, "RUNRSTCTL"),
            (0, 0x3, 0, 0),
            (Blk::Sys, RUNRSTCTL, 0),
        );
        // ROMID: "Hardware dependent" (HWR app. B), value unknown (open question 17)
        s.reg[3] = self
            .r
            .add((0x20FF, "ROMID"), (0, 0, 0, RO), (Blk::Sys, 3, 0));
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// Core clock from the effective PLL state.
    pub fn cclk_hz(&self) -> u64 {
        let s = &self.sys;
        if s.bypass {
            return self.cfg.clkin_hz;
        }
        let m = if s.eff_m == 0 { 64 } else { s.eff_m } as u128;
        // CCLK = 2 x M x fINPUT / PLLD, with fINPUT = CLKIN / (INDIV ? 2 : 1)
        let num = 2 * m * self.cfg.clkin_hz as u128;
        let den = if s.eff_indiv { 2 } else { 1 } * PLLD_DIV[(s.eff_plld & 3) as usize] as u128;
        (num / den) as u64
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// Peripheral clock, CCLK / 2 (HWR 23-5).
    pub fn pclk_hz(&self) -> u64 {
        self.cclk_hz() / 2
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// Duration of `n` PCLK cycles.
    pub(crate) fn pclk_ps(&self, n: u64) -> Ps {
        (n as u128 * PS_PER_S as u128 / self.pclk_hz().max(1) as u128) as Ps
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// Duration of `n` CCLK cycles.
    pub(crate) fn cclk_ps(&self, n: u64) -> Ps {
        (n as u128 * PS_PER_S as u128 / self.cclk_hz().max(1) as u128) as Ps
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// External port (AMI/DDR2) clock: CCLK / EPCKR ratio 2, 3 or 4 (HWR A-9, 4-8).
    pub fn ep_clk_hz(&self) -> u64 {
        let div = match self.sys.eff_epckr & 7 {
            2 => 3,
            4 => 4,
            _ => 2,
        };
        self.cclk_hz() / div
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// Link port clock: CCLK / LCKR ratio 2, 2.5, 3 or 4 (HWR A-9, 5-2), as (num, den) Hz.
    pub(crate) fn lp_clk(&self) -> (u64, u64) {
        let c = self.cclk_hz();
        match self.sys.eff_lckr & 3 {
            0 => (c, 2),
            1 => (2 * c, 5),
            2 => (c, 3),
            _ => (c, 4),
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    pub(crate) fn pmctl1(&self) -> u32 {
        self.r.v(self.sys.reg[1])
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// One-line summary of the clock configuration.
    pub fn clock_report(&self) -> String {
        let s = &self.sys;
        const EP: [&str; 8] = ["2.0", "rsv", "3.0", "rsv", "4.0", "rsv", "rsv", "rsv"];
        const LP: [&str; 4] = ["2.0", "2.5", "3.0", "4.0"];
        let c = self.cclk_hz() as f64;
        format!(
            "CLKIN {} MHz, {}, PLLM {}, INDIV {}, PLLD /{} -> CCLK {} MHz, PCLK {} MHz \
             (CCLK:PCLK = 2:1), EPCKR {}, LCKR {}",
            self.cfg.clkin_hz as f64 / 1e6,
            if s.bypass {
                "PLL bypassed"
            } else {
                "PLL locked"
            },
            s.eff_m,
            s.eff_indiv as u8,
            PLLD_DIV[(s.eff_plld & 3) as usize],
            c / 1e6,
            c / 2e6,
            EP[(s.eff_epckr & 7) as usize],
            LP[(s.eff_lckr & 3) as usize]
        )
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    fn clock_check(&mut self, link: &mut dyn CoreLink) {
        let f = self.cclk_hz();
        if f == self.sys.cclk_reported {
            return;
        }
        self.sys.cclk_reported = f;
        link.clock_changed(f);
        let m = format!("clocks: {}", self.clock_report());
        self.info(m);
        if f > 450_000_000 {
            self.info(format!(
                "CCLK {} MHz exceeds the 450 MHz data sheet maximum",
                f as f64 / 1e6
            ));
        }
    }

    // TRLC-LINKS: REQ-SIM-012
    pub(crate) fn sys_write(&mut self, i: usize, v: u32, link: &mut dyn CoreLink) -> bool {
        match self.r.regs[i].id {
            PMCTL => self.pmctl_write(i, v, link),
            PMCTL1 => {
                let old = self.r.v(i);
                self.r.store(i, v);
                let nv = self.r.v(i);
                if old != nv {
                    self.info(format!("PMCTL1 = {nv:#010x} (peripheral clock shutdowns)"));
                }
            }
            RUNRSTCTL => {
                self.r.store(i, v);
                if self.r.v(i) & 3 != 0 {
                    self.unimpl("RUNRSTCTL: running reset input / RESETOUT as RUNRSTIN not driven by the model");
                }
            }
            _ => return false,
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// PMCTL: bits 17-16 CRAT RO, 9 DIVEN self-clearing (reads 0), 31-23/14-13/11-10
    /// reserved (HWR A-8..A-10).
    fn pmctl_write(&mut self, i: usize, v: u32, link: &mut dyn CoreLink) {
        let old = self.r.v(i);
        let wm = 0x007C_91FFu32 & !(1 << 9);
        let mut nv = (old & !wm) | (v & wm);
        nv = (nv & !(3 << 16)) | ((self.cfg.clk_cfg as u32 & 3) << 16);
        self.r.set(i, nv);
        let bp = (old >> 15 & 1 != 0, nv >> 15 & 1 != 0);
        if v & (1 << 9) != 0 {
            self.diven(nv, bp);
        }
        self.pll_bypass_change(nv, bp);
        let outside = !bp.1 && !bp.0;
        if outside && (nv ^ old) & 0x13F != 0 {
            self.info(
                "PMCTL PLLM/INDIV changed outside bypass: takes effect at the next bypass exit",
            );
        }
        if (nv ^ old) >> 12 & 1 != 0 {
            self.info(format!(
                "PMCTL CLKOUTEN={} (CLKOUT pin not modelled)",
                nv >> 12 & 1
            ));
        }
        self.clock_check(link);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// DIVEN: the divisors of `nv` take effect (forbidden together with a PLLBP change,
    /// `bp` = (old, new)).
    fn diven(&mut self, nv: u32, (bp_old, bp_new): (bool, bool)) {
        if bp_old != bp_new {
            self.info("PMCTL: DIVEN and PLLBP changed in the same write (HWR A-9 forbids)");
        }
        self.sys.eff_plld = nv >> 6 & 3;
        self.sys.eff_epckr = nv >> 18 & 7;
        self.sys.eff_lckr = nv >> 21 & 3;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// Entering bypass records the time; leaving it applies PLLM/INDIV (checked against the
    /// 4096 CLKIN cycle lock time, HWR 23-8).
    fn pll_bypass_change(&mut self, nv: u32, (bp_old, bp_new): (bool, bool)) {
        if !bp_old && bp_new {
            self.sys.bypass = true;
            self.sys.bypass_since = self.now;
        }
        if !bp_old || bp_new {
            return;
        }
        let clkin_cycles = (self.now - self.sys.bypass_since) as u128 * self.cfg.clkin_hz as u128
            / PS_PER_S as u128;
        if clkin_cycles < 4096 {
            self.info(format!(
                "PLL left bypass after {clkin_cycles} CLKIN cycles (< 4096 lock time, HWR 23-8)"
            ));
        }
        self.sys.bypass = false;
        self.sys.eff_m = nv & 0x3F;
        self.sys.eff_indiv = nv >> 8 & 1 != 0;
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    pub(crate) fn sys_reset(&mut self, kind: ResetKind, link: &mut dyn CoreLink) {
        // HWR table 24-1: power management is reset only by a hardware reset
        if kind != ResetKind::PowerOn {
            return;
        }
        let pm = clkcfg_pllm(self.cfg.clk_cfg);
        // PMCTL reset: PLLM = CLK_CFG ratio, PLLD = 00 (/2), LCKR = 10 (3.0, HWR A-10),
        // CRAT = CLK_CFG pins; EPCKR not stated (open question 16): 000
        let v = pm | (2 << 21) | ((self.cfg.clk_cfg as u32 & 3) << 16);
        self.r.set(self.sys.reg[0], v);
        let s = &mut self.sys;
        s.eff_m = pm;
        s.eff_indiv = false;
        s.eff_plld = 0;
        s.eff_epckr = 0;
        s.eff_lckr = 2;
        s.bypass = false;
        s.cclk_reported = 0;
        self.clock_check(link);
    }
}
