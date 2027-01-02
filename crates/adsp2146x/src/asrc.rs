// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! Asynchronous sample rate converters SRC0-3. HWR chapter 13, A-183..A-188.
//!
//! Frame-level model. Input port: SRCx_CLK_IP/FS_IP/DAT_IP through the SRU (slave only); the
//! input samples (left, right) are taken per input frame in the SMODEIN format (left-justified,
//! I2S, TDM daisy chain, right-justified 24/20/18/16). Output port: SRCx_CLK_OP/FS_OP; each
//! output frame carries the converted pair in the SMODEOUT format and LENOUT word length.
//!
//! Deviation from silicon (documented, not bit-exact): the silicon uses a 64-tap polyphase FIR
//! with 2^20 phases and a digital servo loop (HWR 13-5..13-8) whose coefficients are not
//! published. The model interpolates the input sample history at the output frame time minus
//! the group delay (HWR 13-10: 16/fsin + 32/fsin) with a Blackman-windowed sinc of 64 taps,
//! cut off at 0.45 x min(fsin, fsout) and scaled by fsout/fsin when decimating (the input
//! scaling of HWR 13-8). Audio therefore passes with the right rate, delay and level, but
//! samples differ from the silicon in their low bits. Dither (SRCx_DITHER) is a deterministic
//! triangular PDF of one output LSB; de-emphasis is not applied (reported).
//! Mute: MUTE_OUT (SRCRATx.SRCx_MUTEOUT, DAI_INT_18+x) is asserted at enable and released after
//! 4096 input frames (HWR 13-25); with automatic muting (SRCMUTE bit clear) MUTE_IN follows it
//! and the input ramps linearly over 4096 input frames (soft mute, HWR 13-23). Hard mute and
//! soft mute bits act on the input; bypass passes input samples unchanged.

use crate::regs::{Blk, RO};
use crate::sru::{dest, sig};
use crate::{Adsp2146x, CoreLink, Ev, Port};
use sim_core::sched::EventId;
use sim_core::Ps;
use std::collections::VecDeque;

const CTL0: u16 = 0;
const CTL1: u16 = 1;
const MUTE: u16 = 2;
const RAT0: u16 = 3;
const RAT1: u16 = 4;

const TAPS: usize = 64;

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Src {
    enabled: bool,
    /// input samples (frame start time, left, right) as fractions of full scale
    hist: VecDeque<(Ps, f64, f64)>,
    /// input frames seen since enable
    in_frames: u64,
    /// soft mute gain 0..4096
    gain: u32,
    /// last input frame time pulled from a pin peer
    pulled: Option<Ps>,
    mute_out: bool,
    dither: u32,
    in_period: f64,
    enabled_at: Ps,
    out_period: f64,
    /// the end of the start-up mute
    #[cfg_attr(feature = "snapshot", serde(default))]
    mute_ev: Option<EventId>,
}

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct AsrcState {
    reg: [usize; 5],
    src: [Src; 4],
}

impl Src {
    // TRLC-LINKS: REQ-SIM-008
    /// Counts the input frame at `at` (the counters run on every input frame sync, `per` the
    /// input frame period); returns the frames advanced and whether MUTE_OUT was set before.
    fn count_input(&mut self, at: Ps, per: f64) -> (u32, bool) {
        let frames = if per > 0.0 {
            ((at.saturating_sub(self.enabled_at)) as f64 / per) as u64
        } else {
            self.in_frames + 1
        };
        let delta = frames.saturating_sub(self.in_frames).max(1) as u32;
        self.in_frames = frames.max(self.in_frames + 1);
        let was_muted = self.mute_out;
        if self.mute_out && self.in_frames >= 4096 {
            self.mute_out = false;
        }
        (delta, was_muted)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Windowed-sinc interpolation of the input history at output time `t` (at least two
    /// input samples).
    fn resample(&self, t: Ps) -> (f64, f64) {
        let n = self.hist.len();
        let tin = (self.hist[n - 1].0 - self.hist[0].0) as f64 / (n - 1) as f64;
        let tin = if tin > 0.0 {
            tin
        } else {
            self.in_period.max(1.0)
        };
        let fin = 1e12 / tin;
        let fout = if self.out_period > 0.0 {
            1e12 / self.out_period
        } else {
            fin
        };
        // group delay (HWR 13-10): 48 input periods
        let tq = t as f64 - 48.0 * tin;
        let fc = 0.45 * fin.min(fout) / fin; // cycles per input sample
        let pos = (tq - self.hist[0].0 as f64) / tin;
        let center = pos.floor() as i64;
        let (mut l, mut r, mut wsum) = (0.0, 0.0, 0.0);
        let taps = (center - TAPS as i64 / 2 + 1)..=(center + TAPS as i64 / 2);
        for j in taps.filter(|&j| j >= 0 && (j as usize) < n) {
            let h = src_tap(pos - j as f64, fc);
            l += h * self.hist[j as usize].1;
            r += h * self.hist[j as usize].2;
            wsum += h;
        }
        // unity DC gain
        if wsum.abs() > 1e-9 {
            (l / wsum, r / wsum)
        } else {
            (0.0, 0.0)
        }
    }
}

// TRLC-LINKS: REQ-SIM-008
/// Filter tap at distance `d` input samples: sinc with cutoff `fc` times a Blackman window.
fn src_tap(d: f64, fc: f64) -> f64 {
    let sinc = if d.abs() < 1e-12 {
        2.0 * fc
    } else {
        (2.0 * std::f64::consts::PI * fc * d).sin() / (std::f64::consts::PI * d)
    };
    let u = (d + TAPS as f64 / 2.0) / TAPS as f64;
    let win = if (0.0..=1.0).contains(&u) {
        0.42 - 0.5 * (2.0 * std::f64::consts::PI * u).cos()
            + 0.08 * (4.0 * std::f64::consts::PI * u).cos()
    } else {
        0.0
    };
    sinc * win
}

// TRLC-LINKS: REQ-SIM-008
/// One input frame of `bits_per` bits at `at` from the audio peer on `pin` (silence without
/// one), in slots of at most 32 bits.
fn pin_frame_bits(link: &mut dyn CoreLink, pin: u8, (at, bits_per): (Ps, usize)) -> Vec<bool> {
    let slot_bits = 32usize.min(bits_per.max(1));
    let n = bits_per.div_ceil(slot_bits);
    let fr = match link.audio_peer(pin) {
        Some(p) => p.rx(
            pin,
            crate::FrameReq {
                at,
                slots: n,
                slot_bits: slot_bits as u8,
            },
        ),
        None => sim_core::signal::AudioFrame {
            at,
            slots: vec![0; n],
            slot_bits: slot_bits as u8,
        },
    };
    (0..bits_per)
        .map(|i| {
            fr.slots
                .get(i / slot_bits)
                .map(|w| w >> (31 - i % slot_bits) & 1 != 0)
                .unwrap_or(false)
        })
        .collect()
}

// TRLC-LINKS: REQ-SIM-008
/// Output word length from SRCx_LEN_OP.
fn src_word_len(ctl: u32) -> usize {
    match (ctl >> 12) & 3 {
        0 => 24,
        1 => 20,
        2 => 18,
        _ => 16,
    }
}

// TRLC-LINKS: REQ-SIM-008
/// Left and right word positions in an output frame of `fb` bits per SRCx_SMODEOUT (left
/// justified, I2S, TDM, right justified).
fn src_out_offsets(mode: u32, fb: usize, len: usize) -> (usize, usize) {
    let half = fb / 2;
    match mode {
        0 => (0, half),
        1 => (1, half + 1),
        2 => (0, 32),
        _ => (half.saturating_sub(len), fb.saturating_sub(len)),
    }
}

// TRLC-LINKS: REQ-SIM-008
/// Writes the `n`-bit word `w` MSB first at `off` (bits beyond the frame are dropped).
fn put_bits(bits: &mut [bool], off: usize, (w, n): (u32, usize)) {
    for i in 0..n {
        if off + i < bits.len() {
            bits[off + i] = w >> (n - 1 - i) & 1 != 0;
        }
    }
}

// TRLC-LINKS: REQ-SIM-008
fn sext(v: u32, bits: u32) -> i64 {
    ((v << (32 - bits)) as i32 >> (32 - bits)) as i64
}

impl Adsp2146x {
    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn asrc_init(&mut self) {
        let t = [
            (CTL0, "SRCCTL0", 0xFFFF_FFFF, 0),
            (CTL1, "SRCCTL1", 0xFFFF_FFFF, 0),
            (MUTE, "SRCMUTE", 0xF, 0),
            (RAT0, "SRCRAT0", 0, RO),
            (RAT1, "SRCRAT1", 0, RO),
        ];
        for (id, n, wm, fl) in t {
            let a = crate::appb::APPB.iter().find(|e| e.0 == n).unwrap();
            self.asrc.reg[id as usize] = self.r.add((a.1, n), (a.2, wm, 0, fl), (Blk::Asrc, id, 0));
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The 16 control bits of SRC k.
    fn src_ctl(&self, k: usize) -> u32 {
        let r = self.r.v(self.asrc.reg[if k < 2 { 0 } else { 1 }]);
        (r >> (16 * (k % 2))) & 0xFFFF
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn src_in_timing(&mut self, k: usize) -> Option<(Ps, f64)> {
        let smode = (self.src_ctl(k) >> 2) & 7;
        let s = self.sru_trace(dest::SRC_FS_IP + k as u16);
        let (o, n, d) = self.audio_src_frame(s, smode == 1)?;
        Some((o, n as f64 / d as f64))
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn src_out_timing(&mut self, k: usize) -> Option<(Ps, f64)> {
        let smode = (self.src_ctl(k) >> 10) & 3;
        let s = self.sru_trace(dest::SRC_FS_OP + k as u16);
        let (o, n, d) = self.audio_src_frame(s, smode == 1)?;
        Some((o, n as f64 / d as f64))
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Decodes one input frame's wire bits into (left, right) fractions.
    fn src_decode(&self, k: usize, bits: &[bool], hop: usize) -> (f64, f64) {
        let smode = (self.src_ctl(k) >> 2) & 7;
        let fb = bits.len();
        let word = |off: usize, len: usize| -> u32 {
            (0..len).fold(0u32, |w, i| {
                w << 1 | bits.get(off + i).copied().unwrap_or(false) as u32
            })
        };
        let half = fb / 2;
        let (l, r) = match smode {
            0 => (sext(word(0, 24), 24), sext(word(half, 24), 24)),
            1 => (sext(word(1, 24), 24), sext(word(half + 1, 24), 24)),
            2 => {
                // TDM: 64-bit subframe of this SRC in the daisy chain (fig. 13-3/13-4)
                let o = 64 * hop;
                (sext(word(o, 24), 24), sext(word(o + 32, 24), 24))
            }
            m => {
                let n = match m {
                    4 => 24,
                    5 => 20,
                    6 => 18,
                    _ => 16,
                };
                let channel = |from: usize, to: usize| {
                    let w = crate::idp::right_justified(bits, (from, to), n);
                    sext(w, n as u32) << (24 - n)
                };
                (channel(0, half), channel(half, fb))
            }
        };
        (l as f64 / 8_388_608.0, r as f64 / 8_388_608.0)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Wire source of SRC k's data input and its position in a TDM daisy chain.
    fn src_input_source(&self, k: usize) -> (u16, usize) {
        let mut d = dest::SRC_DAT_IP + k as u16;
        let mut hop = 0;
        for _ in 0..4 {
            let s = self.sru_trace(d);
            if (sig::SRC_TDM_IP..sig::SRC_TDM_IP + 4).contains(&s) {
                // the previous SRC's TDM output: one 64-bit subframe further down the chain
                hop += 1;
                d = dest::SRC_DAT_IP + (s - sig::SRC_TDM_IP);
                continue;
            }
            return (s, hop);
        }
        (sig::LOW, hop)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A SPORT completed a transmit frame on `s` (SPORTx_DA_O/DB_O).
    pub(crate) fn asrc_from_sport(&mut self, s: u16, at: Ps, bits: &[bool]) {
        for k in 0..4 {
            if !self.asrc.src[k].enabled {
                continue;
            }
            let (src, hop) = self.src_input_source(k);
            if src == s {
                let (l, r) = self.src_decode(k, bits, hop);
                self.src_push(k, at, (l, r));
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn src_push(&mut self, k: usize, at: Ps, (l, r): (f64, f64)) {
        let ctl = self.src_ctl(k);
        let auto = self.r.v(self.asrc.reg[MUTE as usize]) >> k & 1 == 0;
        let per = self.src_in_timing(k).map(|t| t.1).unwrap_or(0.0);
        let x = &mut self.asrc.src[k];
        let (delta, was_muted) = x.count_input(at, per);
        let mute_in = (auto && was_muted) || ctl & (1 << 8) != 0;
        if mute_in {
            x.gain = x.gain.saturating_sub(delta);
        } else {
            x.gain = (x.gain + delta).min(4096);
        }
        let g = if ctl & 1 != 0 {
            0.0
        } else {
            x.gain as f64 / 4096.0
        };
        let (l, r) = if ctl & (1 << 5) != 0 {
            (l, r)
        } else {
            (l * g, r * g)
        };
        x.hist.push_back((at, l, r));
        while x.hist.len() > 4 * TAPS {
            x.hist.pop_front();
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Pulls input frames from a board pin up to time `t`.
    fn src_pull(&mut self, k: usize, t: Ps, link: &mut dyn CoreLink) {
        let (s, hop) = self.src_input_source(k);
        let from_dir = s == sig::DIR_DAT;
        if !from_dir && !(sig::DAI_PB1..sig::DAI_PB1 + 20).contains(&s) {
            return;
        }
        let pin = if from_dir {
            0
        } else {
            (s - sig::DAI_PB1 + 1) as u8
        };
        let Some((origin, per)) = self.src_in_timing(k) else {
            return;
        };
        let bits_per = self.src_bits_per_frame(k, per);
        let mut f = self.src_first_frame(k, (origin, per), t);
        loop {
            let at = origin + (f as f64 * per) as Ps;
            if at > t {
                break;
            }
            let bits = if from_dir {
                self.dir_output_bits(at, 64, link)
            } else {
                pin_frame_bits(link, pin, (at, bits_per))
            };
            let (l, r) = self.src_decode(k, &bits, hop);
            self.src_push(k, at, (l, r));
            self.asrc.src[k].pulled = Some(at);
            f += 1;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Bits per input frame from the SRC's input clock (64 when it is not a pin clock).
    fn src_bits_per_frame(&mut self, k: usize, per: f64) -> usize {
        match self.sru_trace(dest::SRC_CLK_IP + k as u16) {
            c if (sig::DAI_PB1..sig::DAI_PB1 + 20).contains(&c) => self
                .pin_clock_in((c - sig::DAI_PB1 + 1) as u8)
                .map(|(n, d)| (per / (n as f64 / d as f64)).round() as usize),
            _ => None,
        }
        .unwrap_or(64)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The first input frame to pull: the one after the last pulled, or (first time) enough
    /// frames before `t` to fill the filter.
    fn src_first_frame(&self, k: usize, (origin, per): (Ps, f64), t: Ps) -> i64 {
        let f = match self.asrc.src[k].pulled {
            Some(p) => ((p as f64 - origin as f64) / per).round() as i64 + 1,
            None => ((t as f64 - origin as f64) / per).floor() as i64 - (2 * TAPS as i64),
        };
        f.max(0)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Converted output (left, right) at output frame time `t`.
    fn src_sample(&mut self, k: usize, t: Ps, link: &mut dyn CoreLink) -> (f64, f64) {
        self.src_pull(k, t, link);
        let ctl = self.src_ctl(k);
        let x = &self.asrc.src[k];
        if x.hist.is_empty() {
            return (0.0, 0.0);
        }
        if ctl & (1 << 5) != 0 {
            // bypass: the latest input sample
            let &(_, l, r) = x.hist.back().unwrap();
            return (l, r);
        }
        if x.hist.len() < 2 {
            return (0.0, 0.0);
        }
        x.resample(t)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn src_quantize(&mut self, k: usize, v: f64) -> u32 {
        let ctl = self.src_ctl(k);
        let len = src_word_len(ctl);
        let full = (1i64 << (len - 1)) as f64;
        let mut x = v * full;
        if ctl & (1 << 9) != 0 && len < 24 {
            // triangular PDF dither of one LSB (deterministic generator)
            let s = &mut self.asrc.src[k].dither;
            let mut rnd = || {
                *s = s.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                (*s >> 8) as f64 / 16_777_216.0
            };
            x += rnd() - rnd();
        }
        let q = x.round().clamp(-full, full - 1.0) as i64;
        (q as u32) & ((1u64 << len) - 1) as u32
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Output frame bits of SRC k at output frame time `at` (`fb` bits).
    pub(crate) fn asrc_output_bits(
        &mut self,
        k: usize,
        (at, fb): (Ps, usize),
        link: &mut dyn CoreLink,
    ) -> Vec<bool> {
        let mut bits = vec![false; fb];
        if !self.asrc.src[k].enabled {
            return bits;
        }
        if let Some((_, per)) = self.src_out_timing(k) {
            self.asrc.src[k].out_period = per;
        }
        let (l, r) = self.src_sample(k, at, link);
        let len = src_word_len(self.src_ctl(k));
        let (ql, qr) = (self.src_quantize(k, l), self.src_quantize(k, r));
        let mode = (self.src_ctl(k) >> 10) & 3;
        let (lo, ro) = src_out_offsets(mode, fb, len);
        put_bits(&mut bits, lo, (ql, len));
        put_bits(&mut bits, ro, (qr, len));
        if mode == 2 && fb > 64 {
            // TDM output: the rest of the frame comes from SRCx_TDM_OP_I (daisy chain)
            if let Some(next) = self.src_tdm_next(k) {
                let rest = self.asrc_output_bits(next, (at, fb - 64), link);
                bits[64..].copy_from_slice(&rest);
            }
        }
        bits
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The other SRC whose output SRCx_TDM_OP_I of SRC `k` is routed from.
    fn src_tdm_next(&mut self, k: usize) -> Option<usize> {
        let s = self.sru_trace(dest::SRC_TDM_OP + k as u16);
        let other = (sig::SRC_DAT_OP..sig::SRC_DAT_OP + 4).contains(&s);
        (other && (s - sig::SRC_DAT_OP) as usize != k).then(|| (s - sig::SRC_DAT_OP) as usize)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn src_mute_irq(&mut self, k: usize, link: &mut dyn CoreLink) {
        let m = self.asrc.src[k].enabled && self.src_mute_out_at(k, self.now);
        // MUTE_OUT drives DAI_INT_18+x (table 2-2)
        self.dai_irq_event(18 + k as u32, m, link);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// The input clock of every SRC still in its start-up mute may have changed: MUTE_OUT and
    /// its interrupt end 4096 input frames after enabling (HWR 13-17).
    pub(crate) fn src_mute_reclock(&mut self) {
        for k in 0..4 {
            if let Some(e) = self.asrc.src[k].mute_ev.take() {
                self.sched.cancel(e);
            }
            if !self.asrc.src[k].enabled || !self.src_mute_out_at(k, self.now) {
                continue;
            }
            if let Some((_, per)) = self.src_in_timing(k) {
                let x = &mut self.asrc.src[k];
                #[allow(
                    clippy::cast_possible_truncation,
                    clippy::cast_sign_loss,
                    reason = "whole and positive: 4096 periods of a running input clock, far below 2^53 ps"
                )]
                let end = x.enabled_at + (4096.0 * per).ceil() as Ps;
                x.mute_ev = Some(self.sched.at(end, Ev::SrcMute(k as u8)));
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn src_mute_event(&mut self, k: usize, link: &mut dyn CoreLink) {
        self.asrc.src[k].mute_ev = None;
        self.src_mute_irq(k, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn asrc_read(&mut self, i: usize, link: &mut dyn CoreLink) -> Option<u32> {
        let id = self.r.regs[i].id;
        if id != RAT0 && id != RAT1 {
            return None;
        }
        let base = if id == RAT0 { 0 } else { 2 };
        let mut v = 0;
        for j in 0..2 {
            v |= self.src_rat(base + j, link) << (16 * j);
        }
        Some(v)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The SRCRAT half of SRC `k`: MUTE_OUT and the ratio.
    fn src_rat(&mut self, k: usize, link: &mut dyn CoreLink) -> u32 {
        // input frames arriving from pins are pulled up to now
        let now = self.now;
        if self.asrc.src[k].enabled {
            self.src_pull(k, now, link);
        }
        self.src_mute_irq(k, link);
        let ratio = match (self.src_in_timing(k), self.src_out_timing(k)) {
            (Some((_, pi)), Some((_, po))) if po > 0.0 => {
                ((pi / po) * 2048.0).round().min(32767.0) as u32
            }
            _ => 0x0800,
        };
        let mo = self.src_mute_out_at(k, now);
        (mo as u32) << 15 | ratio & 0x7FFF
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// MUTE_OUT: set until 4096 input frames after enabling (and while disabled).
    fn src_mute_out_at(&mut self, k: usize, now: Ps) -> bool {
        let tim = self.src_in_timing(k);
        let x = &self.asrc.src[k];
        let elapsed = match tim {
            Some((_, p)) if p > 0.0 => ((now - x.enabled_at) as f64 / p) as u64,
            _ => x.in_frames,
        };
        if x.enabled {
            x.mute_out && elapsed < 4096
        } else {
            true
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn asrc_write(&mut self, i: usize, v: u32, link: &mut dyn CoreLink) -> bool {
        let id = self.r.regs[i].id;
        let old = self.r.v(i);
        self.r.store(i, v);
        if id == CTL0 || id == CTL1 {
            let first = if id == CTL0 { 0 } else { 2 };
            for j in 0..2 {
                let en_bit = 1 << (15 + 16 * j);
                self.src_enable_write(first + j, (old & en_bit != 0, v & en_bit != 0), link);
            }
            self.src_mute_reclock();
            self.sport_reclock(link);
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The enable bit of SRC `k` written (was, now).
    fn src_enable_write(&mut self, k: usize, (was, on): (bool, bool), link: &mut dyn CoreLink) {
        if on && !was {
            self.src_enable(k);
        } else if !on {
            self.asrc.src[k].enabled = false;
        }
        self.src_mute_irq(k, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn src_enable(&mut self, k: usize) {
        if self.pmctl1() & crate::sys::off::DAI != 0 {
            self.unimpl("ASRC enabled with PMCTL1.DAIOFF set: no clock");
        }
        let per = self.src_in_timing(k).map(|t| t.1).unwrap_or(0.0);
        let enabled_at = self.now;
        self.asrc.src[k] = Src {
            enabled: true,
            mute_out: true,
            in_period: per,
            enabled_at,
            ..Default::default()
        };
        let c = self.src_ctl(k);
        if (c >> 6) & 3 != 0 {
            self.unimpl("ASRC de-emphasis filter (SRCx_DEEMPHASIS) not applied");
        }
        if !self.asrc_output_pins(k).is_empty() {
            self.unimpl("ASRC output routed directly to a DAI pin (frames reach the board only through a SPORT)");
        }
        if c & (1 << 14) != 0 {
            self.unimpl("ASRC matched-phase mode (ADSP-21488 only)");
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn asrc_reset(&mut self) {
        let reg = self.asrc.reg;
        self.asrc = AsrcState {
            reg,
            ..Default::default()
        };
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DAI pins driven by SRCx_DAT_OP_O (board-facing outputs without a SPORT).
    pub fn asrc_output_pins(&self, k: usize) -> Vec<u8> {
        (1..=20u8)
            .filter(|&p| {
                self.sru_pin_source(Port::Dai, p as u16) == Some(sig::SRC_DAT_OP + k as u16)
            })
            .collect()
    }
}
