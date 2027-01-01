// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! SDR SDRAM controller parameterized by [`sharc_chip::SdramSpec`].
//!
//! Public sources:
//! - ADSP-2137x HWR rev 2.2, 3-41..3-44, A-27..A-29, A-188
//! - ADSP-214xx HWR rev 1.1, 4-31..4-43, 4-157..4-158, tables A-13..A-15, app. B
//!
//! Storage remains board-owned, just as with DDR2. Timing is command-level, not pin-level.

use crate::regs::{Blk, KEEP_RUN, RO, STUB};
use crate::{Adsp2146x, CoreLink, Ev, ResetKind};
use sharc_chip::{ExtMemKind, SdramSpec};
use sim_core::{Ps, PS_PER_S};

const CTL: usize = 0;
const RRC: usize = 1;
const STAT: usize = 2;
const STAT1: usize = 3;
const SDPSS: u32 = 1 << 14;
const SDSRF: u32 = 1 << 15;
const DISABLE: u32 = 1 << 2;
const ACTIVE: u32 = 1 << 2;
const RESET: u32 = 1 << 3;
const SELF_REFRESH: u32 = 1 << 1;

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct SdramState {
    reg: [usize; 4],
    done_at: Option<Ps>,
}

impl Adsp2146x {
    // TRLC-LINKS: REQ-SIM-008
    fn sdram_spec(&self) -> Option<SdramSpec> {
        match self.spec().ext_mem.kind {
            ExtMemKind::Sdram(s) => Some(s),
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn sdram_init(&mut self) {
        let Some(s) = self.sdram_spec() else {
            return;
        };
        let specs = [
            (CTL, (0x1800, "SDCTL"), (s.ctl_reset, s.ctl_mask, KEEP_RUN)),
            (RRC, (0x1802, "SDRRC"), (s.rrc_reset, s.rrc_mask, KEEP_RUN)),
            (
                STAT,
                (0x1803, s.stat_name),
                (s.stat_reset, 0, KEEP_RUN | RO),
            ),
        ];
        for (id, loc, cfg) in specs {
            self.sdram_add_reg(id, loc, cfg);
        }
        if s.has_stat1 {
            self.sdram_add_reg(STAT1, (0x1843, "SDSTAT1"), (0, 0, KEEP_RUN | RO | STUB));
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sdram_add_reg(
        &mut self,
        id: usize,
        (addr, name): (u32, &str),
        (rst, mask, fl): (u32, u32, u8),
    ) {
        self.sdram.reg[id] = self.r.add(
            (addr, name),
            (rst, mask, 0, fl),
            (Blk::Sdram, u16::try_from(id).unwrap(), 0),
        );
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sd(&self, id: usize) -> u32 {
        self.r.v(self.sdram.reg[id])
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sd_set(&mut self, id: usize, value: u32) {
        self.r.set(self.sdram.reg[id], value);
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn sdram_write(&mut self, i: usize, v: u32, _: &mut dyn CoreLink) -> bool {
        if self.r.regs[i].id as usize != CTL {
            return false;
        }
        let Some(s) = self.sdram_spec() else {
            return false;
        };
        if s.sdpss_write_only {
            // Write-only command bits clear on store (2137x HWR A-27..28).
            self.r.store(i, v & !((3 << 14) | (7 << 20)));
        } else {
            // RW1S: writing zero does not cancel an armed or running initialization (HWR A-34).
            let pending = self.sd(CTL) & SDPSS;
            self.r.store(i, v | pending);
        }
        if v & SDPSS != 0 {
            self.sd_set(STAT, self.sd(STAT) | ACTIVE);
        }
        if v & SDSRF != 0 {
            if s.supports_self_refresh {
                self.sd_set(STAT, self.sd(STAT) | SELF_REFRESH);
            } else {
                self.unimpl("SDRAM self-refresh entry/exit is not modelled");
            }
        }
        if v & (7 << 20) != 0 {
            self.unimpl("SDRAM forced refresh/precharge/load-mode commands are not modelled");
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    /// True when the SDR SDRAM controller has completed initialization and is enabled.
    pub fn sdram_ready(&self) -> bool {
        let Some(s) = self.sdram_spec() else {
            return false;
        };
        let stat = self.sd(STAT);
        let ctl = self.sd(CTL);
        if s.sdrs_means_ready {
            stat & RESET != 0 && stat & SELF_REFRESH == 0 && ctl & DISABLE == 0
        } else {
            stat & (RESET | ACTIVE | SELF_REFRESH) == 0 && ctl & (DISABLE | SDSRF) == 0
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn sdram_access(&mut self) -> bool {
        let Some(s) = self.sdram_spec() else {
            return false;
        };
        let ctl = self.sd(CTL);
        if ctl & DISABLE != 0 {
            self.unimpl("SDRAM access with DSDCTL set: no external access (HWR A-33)");
            return false;
        }
        if !s.timed_init {
            return self.sdram_functional_access();
        }
        self.sdram_timed_access(ctl)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Functional SDRAM initialization on first access (2137x HWR 3-41..3-44).
    fn sdram_functional_access(&mut self) -> bool {
        if self.sd(STAT) & ACTIVE != 0 {
            self.sd_set(STAT, RESET);
            self.unimpl(
                "SDRAM initialization completes at first access; command/refresh timing is not modelled",
            );
        }
        let st = self.sd(STAT);
        self.sd_set(STAT, st & !SELF_REFRESH);
        st & RESET != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Command-level timed SDRAM power-up on first access (214xx HWR 4-31..4-42, 4-158).
    fn sdram_timed_access(&mut self, ctl: u32) -> bool {
        if ctl & SDPSS != 0 && self.sdram.done_at.is_none() {
            return self.sdram_start_init(ctl);
        }
        if !self.sdram_ready() {
            self.unimpl("SDRAM data access before initialization completed (HWR 4-158)");
            return false;
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sdram_start_init(&mut self, ctl: u32) -> bool {
        if sdram_ctl_invalid(ctl) {
            self.unimpl(
                "SDRAM initialization with reserved width/CAS/timing fields (HWR A-33..A-35)",
            );
            return false;
        }
        // HWR A-33: precharge, eight auto-refreshes and load-mode; tRFC=tRAS+tRP, tMRD=2 (4-42).
        let tras = u64::from(((ctl >> 4) & 15).max(1));
        let trp = sdram_trp(ctl);
        let clocks = trp + 8 * (tras + trp) + 2;
        let dt = clocks * PS_PER_S / self.ep_clk_hz().max(1);
        let at = self.now + dt.max(1);
        self.sdram.done_at = Some(at);
        self.sched.at(at, Ev::SdramInit);
        self.sd_set(STAT, (self.sd(STAT) | ACTIVE | 1) & !RESET);
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn sdram_init_done(&mut self) {
        self.sd_set(CTL, self.sd(CTL) & !SDPSS);
        self.sd_set(STAT, self.sd(STAT) & !(RESET | ACTIVE | 1));
        self.sdram.done_at = None;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Running reset retains the controller and any in-flight power-up deadline (HWR 4-43).
    pub(crate) fn sdram_reset(&mut self, kind: ResetKind) {
        if self.sdram_spec().is_none() {
            return;
        }
        if kind == ResetKind::Running {
            if let Some(at) = self.sdram.done_at {
                self.sched.at(at.max(self.now), Ev::SdramInit);
            }
        } else {
            self.sdram.done_at = None;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Conservative per-word SDRAM access time (2137x HWR 3-41..44; 214xx HWR 4-41..42).
    pub(crate) fn sdram_word_ps(&self) -> Ps {
        let Some(s) = self.sdram_spec() else {
            return self.pclk_ps(1);
        };
        let c = self.sd(CTL);
        let cas = u64::from(c & 3);
        let trcd = u64::from((c >> 24) & 7);
        let clocks = if s.word_clocks_include_trp {
            sdram_trp(c) + trcd.max(1) + cas + 2
        } else {
            trcd + cas + 2
        };
        clocks * PS_PER_S / self.ep_clk_hz().max(1)
    }
}

// TRLC-LINKS: REQ-SIM-008
/// True when `SDCTL` has reserved width, CAS or timing fields (HWR A-33..A-35).
fn sdram_ctl_invalid(ctl: u32) -> bool {
    let bad_width_cas = ctl & (1 << 16) == 0 || ctl & 3 < 2;
    let bad_timing = (ctl >> 4) & 15 == 0 || (ctl >> 24) & 7 == 0;
    bad_width_cas || bad_timing
}

// TRLC-LINKS: REQ-SIM-008
/// Three-bit `tRP` field represents 1..8 clocks, with zero encoding eight (HWR A-33).
fn sdram_trp(ctl: u32) -> u64 {
    let n = (ctl >> 8) & 7;
    if n == 0 {
        8
    } else {
        u64::from(n)
    }
}
