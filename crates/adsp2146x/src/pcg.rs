// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! Precision clock generators A-D. HWR chapter 15, A-189..A-195.
//!
//! Each unit divides an input clock (CLKIN, PCLK with CLKx_SOURCE_IOP/FSx_SOURCE_IOP, or
//! PCG_EXTx_I from the SRU) by CLKxDIV for its clock output and FSxDIV for its frame sync.
//! Divisors 0 and 1 bypass the divider (HWR 15-7, 15-8). Clock and frame sync start 3 input
//! clocks after enabling (HWR 15-19). A phase p makes the frame sync transitions lead the clock
//! transitions by p input clocks (HWR 15-9); the frame sync is high for PWFSx input clocks, or
//! for FSxDIV/2 ((FSxDIV-1)/2 for odd divisors) when PWFSx = 0 (HWR 15-10).
//! The outputs are not toggled as signals: SPORTs (and the board via
//! [`Adsp2146x::pin_clock`]) read their period and phase.
//! Not modelled (reported): external trigger synchronization (PCG_SYNCx FSx_SYNC/CLKx_SYNC),
//! bypass frame sync / one-shot strobe mode.

use crate::regs::Blk;
use crate::sru::{dest, sig};
use crate::{Adsp2146x, CoreLink, Port};
use sim_core::{Ps, PS_PER_S};

const CTL0: u16 = 0;
const PW: u16 = 2;
const SYNC: u16 = 3;

const ENCLK: u32 = 1 << 31;
const ENFS: u32 = 1 << 30;
const CLKSOURCE: u32 = 1 << 31;
const FSSOURCE: u32 = 1 << 30;

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct PcgState {
    /// per unit: CTLx0, CTLx1; PW and SYNC registers per pair (A/B = 0, C/D = 1)
    ctl: [[usize; 2]; 4],
    pw: [usize; 2],
    sync: [usize; 2],
    /// time the clock / frame sync divider started (input clock edge 0)
    clk_t0: [Option<Ps>; 4],
    fs_t0: [Option<Ps>; 4],
}

// TRLC-LINKS: REQ-SIM-012
/// The letter of PCG `k` in a message: A to D.
fn pcg_letter(k: usize) -> char {
    (b'A'..=b'D').nth(k).map_or('?', char::from)
}

impl Adsp2146x {
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    pub(crate) fn pcg_init(&mut self) {
        let addr = |n: &str| crate::appb::APPB.iter().find(|e| e.0 == n).unwrap().1;
        for (k, u) in ['A', 'B', 'C', 'D'].iter().enumerate() {
            for y in 0..2u16 {
                let n = format!("PCG_CTL{u}{y}");
                self.pcg.ctl[k][y as usize] = self.r.add(
                    (addr(&n), n),
                    (0, 0xFFFF_FFFF, 0, 0),
                    (Blk::Pcg, y, k as u8),
                );
            }
        }
        for p in 0..2usize {
            let n = format!("PCG_PW{}", p + 1);
            self.pcg.pw[p] = self.r.add(
                (addr(&n), n),
                (0, 0xFFFF_FFFF, 0, 0),
                (Blk::Pcg, PW, 2 * p as u8),
            );
            let n = format!("PCG_SYNC{}", p + 1);
            self.pcg.sync[p] = self.r.add(
                (addr(&n), n),
                (0, 0x000F_000F, 0, 0),
                (Blk::Pcg, SYNC, 2 * p as u8),
            );
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    fn pcg_sync_bits(&self, k: usize) -> u32 {
        (self.r.v(self.pcg.sync[k / 2]) >> (16 * (k % 2))) & 0xF
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// Input clock period (num/den ps) for the clock (`fs` = false) or frame sync divider.
    fn pcg_input(&mut self, k: usize, fs: bool) -> Option<(u128, u128)> {
        let c1 = self.r.v(self.pcg.ctl[k][1]);
        let sy = self.pcg_sync_bits(k);
        let iop = if fs { sy & 8 != 0 } else { sy & 4 != 0 };
        if iop {
            return Some((PS_PER_S as u128, self.pclk_hz().max(1) as u128));
        }
        let ext = if fs {
            c1 & FSSOURCE != 0
        } else {
            c1 & CLKSOURCE != 0
        };
        if !ext {
            return Some((PS_PER_S as u128, self.cfg.clkin_hz.max(1) as u128));
        }
        self.pcg_ext_input(k)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// The period of the external input of PCG `k` (another PCG's clock, a DAI pin or a
    /// SPORT clock).
    fn pcg_ext_input(&mut self, k: usize) -> Option<(u128, u128)> {
        let s = self.sru_trace(dest::PCG_EXT + k as u16);
        if (sig::PCG_CLK..sig::PCG_CLK + 4).contains(&s) && (s - sig::PCG_CLK) as usize != k {
            if self.pcg_feeds_itself(k) {
                self.unimpl(format!(
                    "PCG {} clocked by its own output through another PCG: no clock",
                    pcg_letter(k)
                ));
                return None;
            }
            return self.pcg_clk_period((s - sig::PCG_CLK) as usize);
        }
        if (sig::DAI_PB1..sig::DAI_PB1 + 20).contains(&s) {
            return self.pin_clock_in((s - sig::DAI_PB1 + 1) as u8);
        }
        if (sig::SP_CLK..sig::SP_CLK + 8).contains(&s) {
            return self.sport_bit_period((s - sig::SP_CLK) as usize);
        }
        None
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// The chain of external inputs from PCG `k` on leads into a ring of PCGs, in which no
    /// clock runs (a PCG's output cannot be fed to its own input, HWR 15-7).
    fn pcg_feeds_itself(&self, k: usize) -> bool {
        let mut j = k;
        for _ in 0..4 {
            let s = self.sru_trace(dest::PCG_EXT + j as u16);
            if !(sig::PCG_CLK..sig::PCG_CLK + 4).contains(&s) {
                return false;
            }
            j = (s - sig::PCG_CLK) as usize;
            let external = self.r.v(self.pcg.ctl[j][1]) & CLKSOURCE != 0;
            if !external || self.pcg_sync_bits(j) & 4 != 0 {
                return false;
            }
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    fn pcg_div(&self, k: usize, fs: bool) -> u32 {
        let v = self.r.v(self.pcg.ctl[k][if fs { 0 } else { 1 }]) & 0xF_FFFF;
        v.max(1) // 0 and 1 bypass: the input passes through
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// PCG clock output period per bit (num/den ps).
    pub(crate) fn pcg_clk_period(&mut self, k: usize) -> Option<(u128, u128)> {
        self.pcg.clk_t0[k]?;
        let (n, d) = self.pcg_input(k, false)?;
        Some((n * self.pcg_div(k, false) as u128, d))
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// PCG frame sync timing: (time of an active edge, period num/den ps); `falling` selects
    /// the falling edge (end of the high pulse).
    pub(crate) fn pcg_fs_timing(&mut self, k: usize, falling: bool) -> Option<(Ps, u128, u128)> {
        let t0 = self.pcg.fs_t0[k]?;
        let fsdiv = self.r.v(self.pcg.ctl[k][0]) & 0xF_FFFF;
        if fsdiv <= 1 {
            self.unimpl(format!(
                "PCG {} frame sync in bypass/one-shot mode (FSxDIV = {fsdiv})",
                pcg_letter(k)
            ));
            return None;
        }
        let (n, d) = self.pcg_input(k, true)?;
        let per_num = n * fsdiv as u128;
        let phase = ((self.r.v(self.pcg.ctl[k][0]) >> 20 & 0x3FF) << 10)
            | (self.r.v(self.pcg.ctl[k][1]) >> 20 & 0x3FF);
        let pwreg = self.r.v(self.pcg.pw[k / 2]) >> (16 * (k % 2)) & 0xFFFF;
        let pw = if pwreg == 0 { fsdiv / 2 } else { pwreg };
        // rising edges lead the clock by `phase` input clocks: t0 - phase + m x period
        let lead = (phase % fsdiv) as u128;
        let off = if falling { pw as u128 } else { 0 };
        let first = (t0 as u128 * d + (fsdiv as u128 - lead + off) * n) / d;
        Some((first as Ps, per_num, d))
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// Start of the clock or frame sync divider: 3 input clocks after enabling, or with
    /// FSx_SYNC/CLKx_SYNC 3 input clocks after the next rising edge of PCG_SYNC_CLKx_I
    /// (HWR 15-15, 15-21: the trigger delay of a synchronous trigger).
    fn pcg_start_time(&mut self, k: usize, fs: bool) -> Ps {
        let lat = self
            .pcg_input(k, fs)
            .map(|(n, d)| (3 * n / d) as Ps)
            .unwrap_or(0);
        let sy = self.pcg_sync_bits(k);
        let sync = if fs { sy & 1 != 0 } else { sy & 2 != 0 };
        if !sync {
            return self.now + lat;
        }
        let s = self.sru_trace(dest::PCG_SYNC + k as u16);
        match self.audio_src_frame(s, false) {
            Some((o, n, d)) => {
                let per = n as f64 / d as f64;
                let m = ((self.now as f64 - o as f64) / per).ceil().max(0.0);
                o + (m * per) as Ps + lat
            }
            None => {
                self.unimpl(format!(
                    "PCG {} synchronized to PCG_SYNC_CLK from a source without a modelled clock",
                    pcg_letter(k)
                ));
                self.now + lat
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// Bit period of a pin's declared clock.
    pub(crate) fn pin_clock_in(&self, pin: u8) -> Option<(u128, u128)> {
        if let Some((n, d)) = self.audio_pin_period.get(&pin) {
            return Some((*n, *d));
        }
        let fs = *self.audio_clk_pin.get(&pin)?;
        let c = self.audio_ext_clock(fs)?;
        Some((
            c.period_num as u128,
            c.period_den as u128 * c.bits_per_frame as u128,
        ))
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// Declares a free-running clock of period `period_num/period_den` ps on DAI pin `pin`
    /// (e.g. an audio master clock feeding a PCG through PCG_EXTx_I); `None` removes it.
    pub fn set_pin_clock(&mut self, pin: u8, period: Option<(u64, u64)>, link: &mut dyn CoreLink) {
        self.now = link.now();
        match period {
            Some((n, d)) => {
                self.audio_pin_period.insert(pin, (n as u128, d as u128));
            }
            None => {
                self.audio_pin_period.remove(&pin);
            }
        }
        self.clock_tree_changed(link);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// Frequency of the clock that drives DAI pin `pin` (a SPORT or PCG clock output routed to
    /// the pin), for board devices that need the rate of a chip-generated clock.
    pub fn pin_clock(&mut self, pin: u8) -> Option<f64> {
        let s = self.sru_pin_source(Port::Dai, pin as u16)?;
        let (n, d) = if (sig::PCG_CLK..sig::PCG_CLK + 4).contains(&s) {
            self.pcg_clk_period((s - sig::PCG_CLK) as usize)?
        } else if (sig::SP_CLK..sig::SP_CLK + 8).contains(&s) {
            self.sport_bit_period((s - sig::SP_CLK) as usize)?
        } else if (sig::PCG_FS..sig::PCG_FS + 4).contains(&s) {
            let (_, n, d) = self.pcg_fs_timing((s - sig::PCG_FS) as usize, false)?;
            (n, d)
        } else {
            return None;
        };
        Some(d as f64 * PS_PER_S as f64 / n as f64)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    pub(crate) fn pcg_write(&mut self, i: usize, v: u32, link: &mut dyn CoreLink) -> bool {
        let id = self.r.regs[i].id;
        let k = self.r.regs[i].unit as usize;
        let old = self.r.v(i);
        self.r.store(i, v);
        if id == SYNC {
            self.clock_tree_changed(link);
            return true;
        }
        if id == CTL0 {
            self.pcg_enables(k, (old, v));
        }
        // enabling in the same CTLx0 write that sets the divisor is the HWR 15-21 sequence
        let en_before = if id == CTL0 {
            old
        } else {
            self.r.v(self.pcg.ctl[k][0])
        };
        let changed = (old ^ v) & !(ENCLK | ENFS) != 0 && id != PW;
        if en_before & (ENCLK | ENFS) != 0 && changed {
            self.info(format!(
                "PCG {} divisors changed while enabled (HWR 15-20)",
                pcg_letter(k)
            ));
        }
        self.clock_tree_changed(link);
        true
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// CTLx0 written (`old` -> `v`): the clock and frame sync start 3 input clocks after
    /// enabling (HWR 15-19), together when enabled together (needed for the phase relation).
    fn pcg_enables(&mut self, k: usize, (old, v): (u32, u32)) {
        if self.pmctl1() & crate::sys::off::DAI != 0 && v & (ENCLK | ENFS) != 0 {
            self.unimpl("PCG enabled with PMCTL1.DAIOFF set: no clock");
        }
        for (bit, fs) in [(ENCLK, false), (ENFS, true)] {
            self.pcg_set_start(k, fs, (old & bit != 0, v & bit != 0));
        }
        if v & (ENCLK | ENFS) == ENCLK | ENFS && old & (ENCLK | ENFS) == 0 {
            self.pcg.fs_t0[k] = self.pcg.clk_t0[k];
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// Record the start time of the clock (`fs`: frame sync) of PCG `k` after an enable bit
    /// changed from `was` to `on`.
    fn pcg_set_start(&mut self, k: usize, fs: bool, edge: (bool, bool)) {
        let Some(t0) = self.pcg_enable_start(k, fs, edge) else {
            return;
        };
        if fs {
            self.pcg.fs_t0[k] = t0;
        } else {
            self.pcg.clk_t0[k] = t0;
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// The new start time of the clock (`fs`: frame sync) of PCG `k` when it was enabled
    /// (`Some(Some)`) or disabled (`Some(None)`); None when unchanged.
    fn pcg_enable_start(
        &mut self,
        k: usize,
        fs: bool,
        (was, on): (bool, bool),
    ) -> Option<Option<Ps>> {
        if on && !was {
            Some(Some(self.pcg_start_time(k, fs)))
        } else if !on {
            Some(None)
        } else {
            None
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// Something a clock derives from changed: SPORTs re-resolve their clocks.
    pub(crate) fn clock_tree_changed(&mut self, link: &mut dyn CoreLink) {
        self.sport_reclock(link);
        self.idp_restart(link);
        self.dit_restart();
        self.src_mute_reclock();
        self.dir_restart(link);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    pub(crate) fn pcg_reset(&mut self) {
        self.pcg.clk_t0 = [None; 4];
        self.pcg.fs_t0 = [None; 4];
    }
}
