// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! S/PDIF transmitter (DIT) and receiver (DIR). HWR chapter 14, A-196..A-208.
//!
//! Frame-level model; the biphase-mark line coding is not simulated. Board-side frames on the
//! DIT_O / DIR_I pins carry one S/PDIF frame (two subframes) per [`AudioFrame`] with two
//! 32-bit slots: bits 31-8 = 24-bit audio (left-aligned), bit 3 = block start (frame 0 of
//! the 192-frame block), bit 2 = V, bit 1 = U, bit 0 = C; `at` = start of subframe A.
//! - DIT: the serial input (DIT_CLK_I, DIT_FS_I, DIT_DAT_I through the SRU, slave) is read in
//!   the DIT_SMODEIN format each frame; channel status and user bits come from
//!   DITCHANA/B0-5 and DITUSRBITA/B0-5 (192 bits each, bit k of the block = bit k mod 32 of
//!   register k / 32), validity from DIT_VALIDL/R; DIT_MUTE sends zero audio.
//! - DIR: the stream arrives on the DAI pin routed to DIR_I; the board declares its frame rate
//!   with [`Adsp2146x::set_audio_clock`] on that pin. The receiver then provides DIR_FS_O
//!   (frame sync), DIR_CLK_O (64 x fs), DIR_TDMCLK_O (512 x fs) and DIR_DAT_O (32-bit I2S:
//!   24-bit audio, then V, U, C, block start, HWR 14-15) as SRU sources; DIRSTAT reports lock,
//!   no-stream, validity and channel status byte 0. DIR_MUTE outputs digital black.
//! - DIR interrupts (DAI_INT_7-0, figure A-8, HWR 14-19): the receiver takes every frame of a
//!   present stream itself (shared with DIR_DAT_O consumers):
//!   - DIR_VALID_INT (0): validity bit, level.
//!   - DIR_LOCK_INT (1): locked, level.
//!   - DIR_NOSTREAM_INT (2): no stream, level.
//!   - DIR_CRCERROR_INT (3): pulse at a block end, in professional mode, when the AES3 CRCC
//!     (channel status byte 23) does not match bytes 0-22.
//!   - DIR_EMPHASIS_INT (5): emphasis signalled in channel status byte 0, level.
//!   - DIR_STATCNG_INT (7): pulse when channel status bytes 0-4 differ from the previous
//!     block.
//!   - DIR_NOAUDIO_INT (4) and DIR_ERROR_INT (6) never occur: frames carry no SMPTE 337M
//!     detection and no parity or biphase errors (open question 55).

use crate::regs::{Blk, RO};
use crate::sru::{dest, sig};
use crate::{Adsp2146x, CoreLink, Ev, Port};
use sim_core::sched::EventId;
use sim_core::signal::AudioFrame;
use sim_core::Ps;

const DITCTL: u16 = 0;
const CHA: u16 = 1; // ..6
const CHB: u16 = 7; // ..12
const USRA: u16 = 13; // ..18
const USRB: u16 = 19; // ..24
const USRUPD: u16 = 25;
const DIRCTL: u16 = 26;
const DIRSTAT: u16 = 27;
const DIRCHANL: u16 = 28;
const DIRCHANR: u16 = 29;
const NREG: usize = 30;

// DAI interrupt bits of the receiver (figure A-8: the right column lists bits 0..7 from the
// top, as the DPI figure A-9 does; the left column bits 15..8 are the IDP sources)
const DIR_VALID_INT: u32 = 0;
const DIR_LOCK_INT: u32 = 1;
const DIR_NOSTREAM_INT: u32 = 2;
const DIR_CRCERROR_INT: u32 = 3;
#[allow(dead_code)]
const DIR_NOAUDIO_INT: u32 = 4;
const DIR_EMPHASIS_INT: u32 = 5;
#[allow(dead_code)]
const DIR_ERROR_INT: u32 = 6;
const DIR_STATCNG_INT: u32 = 7;
/// Frames the receiver needs before it reports lock: one channel-status block (4 ms at 48 kHz).
const DIR_LOCK_FRAMES: u32 = 192;

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct SpdifState {
    reg: [usize; NREG],
    ev: Option<EventId>,
    frame: u64,
    origin: Ps,
    period: f64,
    /// DIR: sticky status and received channel status bits of the current block
    dir_stat: u32,
    dir_c: [u32; 2],
    dir_last: (u32, u32),
    waiting: bool,
    /// DIR: the receiver's own frame events and the frames already taken from the stream
    dir_ev: Option<EventId>,
    dir_k: u64,
    dir_cache: std::collections::VecDeque<(u64, u32, u32)>,
    /// channel status of the block being received / of the previous block, per subframe
    dir_cs: [[u8; 24]; 2],
    dir_cs_prev: Option<[[u8; 24]; 2]>,
    dir_n: usize,
    /// frames received since the receiver (re)started on its input pin; the digital PLL
    /// reports lock after DIR_LOCK_FRAMES of them (open question 55)
    dir_lock_frames: u32,
    dir_lock_pin: Option<u8>,
}

// TRLC-LINKS: REQ-SIM-008
/// AES3 channel status CRCC: x^8 + x^4 + x^3 + x^2 + 1, preset to ones, bits in transmission
/// order (bit 0 of byte 0 first), over bytes 0-22 (open question 55).
pub(crate) fn aes3_crcc(cs: &[u8]) -> u8 {
    let crc = cs[..23]
        .iter()
        .fold(0xFFu8, |crc, &byte| crcc_byte(crc, byte));
    crc.reverse_bits()
}

// TRLC-LINKS: REQ-SIM-008
/// The CRCC after the eight bits of `byte` (bit 0 first).
fn crcc_byte(mut crc: u8, byte: u8) -> u8 {
    for b in 0..8 {
        let fb = (crc >> 7 ^ byte >> b) & 1;
        crc <<= 1;
        if fb != 0 {
            crc ^= 0x1D;
        }
    }
    crc
}

// TRLC-LINKS: REQ-SIM-008
/// The left and right words of a 64-bit serial input frame per DIT_SMODEIN (left
/// justified, I2S, right justified 24/20/18/16 bits), as 24-bit audio.
fn dit_input_words(bits: &[bool], mode: u32) -> (u32, u32) {
    let word = |off: usize, len: usize| -> u32 {
        (0..len).fold(0u32, |w, i| {
            w << 1 | bits.get(off + i).copied().unwrap_or(false) as u32
        })
    };
    match mode {
        0 => (word(0, 24), word(32, 24)),
        1 => (word(1, 24), word(33, 24)),
        m => {
            let n = match m {
                4 => 24,
                5 => 20,
                6 => 18,
                _ => 16,
            };
            (word(32 - n, n) << (24 - n), word(64 - n, n) << (24 - n))
        }
    }
}

// TRLC-LINKS: REQ-SIM-008
/// A 64-bit frame at `at` from the audio peer on `pin` as `fb` bits (zeros without one).
fn pin_input_bits(link: &mut dyn CoreLink, pin: u8, (at, fb): (Ps, usize)) -> Vec<bool> {
    let Some(p) = link.audio_peer(pin) else {
        return vec![false; fb];
    };
    let fr = p.rx(
        pin,
        crate::FrameReq {
            at,
            slots: 2,
            slot_bits: 32,
        },
    );
    (0..fb)
        .map(|k| {
            fr.slots
                .get(k / 32)
                .map(|w| w >> (31 - k % 32) & 1 != 0)
                .unwrap_or(false)
        })
        .collect()
}

// TRLC-LINKS: REQ-SIM-008
/// Writes the 32-bit word `w` MSB first at `off` (bits beyond the frame are dropped).
fn put_word(bits: &mut [bool], off: usize, w: u32) {
    for i in 0..32 {
        if off + i < bits.len() {
            bits[off + i] = w >> (31 - i) & 1 != 0;
        }
    }
}

impl Adsp2146x {
    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn spdif_init(&mut self) {
        let mut names: Vec<(u16, String)> = vec![(DITCTL, "DITCTL".into())];
        for k in 0..6u16 {
            names.push((CHA + k, format!("DITCHANA{k}")));
            names.push((CHB + k, format!("DITCHANB{k}")));
            names.push((USRA + k, format!("DITUSRBITA{k}")));
            names.push((USRB + k, format!("DITUSRBITB{k}")));
        }
        names.push((USRUPD, "DITUSRUPD".into()));
        names.push((DIRCTL, "DIRCTL".into()));
        names.push((DIRSTAT, "DIRSTAT".into()));
        names.push((DIRCHANL, "DIRCHANL".into()));
        names.push((DIRCHANR, "DIRCHANR".into()));
        for (id, n) in names {
            let a = crate::appb::APPB
                .iter()
                .find(|e| e.0 == n.as_str())
                .unwrap();
            let fl = if matches!(id, DIRSTAT | DIRCHANL | DIRCHANR) {
                RO
            } else {
                0
            };
            self.spdif.reg[id as usize] =
                self.r
                    .add((a.1, n), (a.2, 0xFFFF_FFFF, 0, fl), (Blk::Spdif, id, 0));
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn spv(&self, id: u16) -> u32 {
        self.r.v(self.spdif.reg[id as usize])
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DIT input frame timing restarts; with the clock as before, the frame in progress goes on.
    pub(crate) fn dit_restart(&mut self) {
        let running = self.spdif.ev.take();
        let clock = self.dit_clock();
        if running.is_some() && clock == Some((self.spdif.origin, self.spdif.period)) {
            self.spdif.ev = running;
            return;
        }
        if let Some(e) = running {
            self.sched.cancel(e);
        }
        let Some((o, period)) = clock else {
            return;
        };
        self.spdif.origin = o;
        self.spdif.period = period;
        self.spdif.frame = ((self.now as f64 - o as f64) / period).floor().max(0.0) as u64 + 1;
        let at = o + ((self.spdif.frame + 1) as f64 * period) as Ps;
        self.spdif.ev = Some(self.sched.at(at, Ev::Dit));
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Origin and period (ps) of the input frames of the enabled transmitter.
    fn dit_clock(&mut self) -> Option<(Ps, f64)> {
        if self.spv(DITCTL) & 1 == 0 {
            return None;
        }
        let i2s = (self.spv(DITCTL) >> 6) & 7 == 1;
        let s = self.sru_trace(dest::DIT_FS);
        let Some((o, n, d)) = self.audio_src_frame(s, i2s) else {
            if !self.spdif.waiting {
                self.spdif.waiting = true;
                self.info(
                    "S/PDIF transmitter: waiting for a frame sync (source without a running clock yet)",
                );
            }
            return None;
        };
        self.spdif.waiting = false;
        Some((o, n as f64 / d as f64))
    }

    // TRLC-LINKS: REQ-SIM-008
    fn dit_bit(&self, base: u16, k: u64) -> u32 {
        let k = (k % 192) as u16;
        (self.spv(base + k / 32) >> (k % 32)) & 1
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn dit_frame(&mut self, link: &mut dyn CoreLink) {
        let (f, o, per) = (self.spdif.frame, self.spdif.origin, self.spdif.period);
        let at = o + (f as f64 * per) as Ps;
        let ctl = self.spv(DITCTL);
        // the input frame's bits (64 bits per frame assumed for the serial input)
        let fb = 64usize;
        let bits = self.spdif_input_bits(at, fb, link);
        let (l, r) = dit_input_words(&bits, (ctl >> 6) & 7);
        let (l, r) = if ctl & 2 != 0 { (0, 0) } else { (l, r) };
        let k = f % 192;
        let slots = vec![
            self.dit_subframe((l, (ctl >> 10) & 1), (CHA, USRA), k),
            self.dit_subframe((r, (ctl >> 11) & 1), (CHB, USRB), k),
        ];
        let frame = AudioFrame {
            at,
            slots,
            slot_bits: 32,
        };
        self.dit_send(&frame, link);
        self.spdif.frame = f + 1;
        let next = o + ((f + 2) as f64 * per) as Ps;
        self.spdif.ev = Some(self.sched.at(next, Ev::Dit));
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Subframe `k` of the block: audio `a` with validity, channel status and user bits from
    /// `cbase`/`ubase`, block start.
    fn dit_subframe(&self, (a, valid): (u32, u32), (cbase, ubase): (u16, u16), k: u64) -> u32 {
        let blk = (k == 0) as u32;
        a << 8 | blk << 3 | valid << 2 | self.dit_bit(ubase, k) << 1 | self.dit_bit(cbase, k)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The frame to every DAI pin driven by DIT_O.
    fn dit_send(&mut self, frame: &AudioFrame, link: &mut dyn CoreLink) {
        for pin in 1..=20u8 {
            if self.sru_pin_source(Port::Dai, pin as u16) != Some(sig::DIT) {
                continue;
            }
            if let Some(p) = link.audio_peer(pin) {
                p.tx(pin, frame);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn spdif_input_bits(&mut self, at: Ps, fb: usize, link: &mut dyn CoreLink) -> Vec<bool> {
        let s = self.sru_trace(dest::DIT_DAT);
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
        if (sig::SRC_DAT_OP..sig::SRC_DAT_OP + 4).contains(&s) {
            return self.asrc_output_bits((s - sig::SRC_DAT_OP) as usize, (at, fb), link);
        }
        if (sig::DAI_PB1..sig::DAI_PB1 + 20).contains(&s) {
            let pin = (s - sig::DAI_PB1 + 1) as u8;
            return pin_input_bits(link, pin, (at, fb));
        }
        vec![false; fb]
    }

    // ---- receiver ----

    // TRLC-LINKS: REQ-SIM-008
    /// The DAI pin feeding DIR_I and its declared stream clock.
    fn dir_input(&self) -> Option<(u8, crate::ExtAudioClock)> {
        let s = self.sru_trace(dest::DIR);
        if !(sig::DAI_PB1..sig::DAI_PB1 + 20).contains(&s) {
            return None;
        }
        let pin = (s - sig::DAI_PB1 + 1) as u8;
        Some((pin, self.audio_ext_clock(pin)?))
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// DIR output frame sync timing (origin, period num/den) for SRU consumers.
    pub(crate) fn dir_fs_timing(&self) -> Option<(Ps, u128, u128)> {
        if self.spv(DIRCTL) & (1 << 9) != 0 {
            return None; // receiver held in reset
        }
        let (_, c) = self.dir_input()?;
        Some((c.origin, c.period_num as u128, c.period_den as u128))
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// DIR_CLK_O (64 x fs) or DIR_TDMCLK_O (512 x fs) bit period.
    pub(crate) fn dir_clk_period(&self, tdm: bool) -> Option<(u128, u128)> {
        let (_, n, d) = self.dir_fs_timing()?;
        Some((n, d * if tdm { 512 } else { 64 }))
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// The stream frame nearest `at`, taken from the board once and processed for status.
    fn dir_frame_at(&mut self, at: Ps, link: &mut dyn CoreLink) -> Option<(u32, u32)> {
        let (pin, c) = self.dir_input()?;
        let (n, d) = (c.period_num as u128, c.period_den.max(1) as u128);
        let rel = at.saturating_sub(c.origin) as u128;
        let k = ((rel * d + n / 2) / n.max(1)) as u64;
        if let Some(&(_, a, b)) = self.spdif.dir_cache.iter().find(|e| e.0 == k) {
            return Some((a, b));
        }
        let t = c.origin + (k as u128 * n / d) as Ps;
        let fr = match link.audio_peer(pin) {
            Some(p) => p.rx(
                pin,
                crate::FrameReq {
                    at: t,
                    slots: 2,
                    slot_bits: 32,
                },
            ),
            None => {
                self.spdif.dir_stat |= 1 << 5;
                self.dir_irq_levels(false, false, link);
                return None;
            }
        };
        let (a, b) = (
            fr.slots.first().copied().unwrap_or(0),
            fr.slots.get(1).copied().unwrap_or(0),
        );
        self.spdif.dir_cache.push_back((k, a, b));
        if self.spdif.dir_cache.len() > 8 {
            self.spdif.dir_cache.pop_front();
        }
        self.dir_status(a, b, link);
        Some((a, b))
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Status and interrupts for one received frame.
    fn dir_status(&mut self, a: u32, b: u32, link: &mut dyn CoreLink) {
        // locked after the PLL lock time, validity sticky, channel status from the block start
        self.spdif.dir_lock_frames = self.spdif.dir_lock_frames.saturating_add(1);
        let locked = self.spdif.dir_lock_frames >= DIR_LOCK_FRAMES;
        if locked {
            self.spdif.dir_stat |= 1 << 4;
        }
        let valid = (a | b) & 4 != 0;
        if valid {
            self.spdif.dir_stat |= 1 << 3;
        }
        if a & 8 != 0 {
            self.dir_block_end(link);
            self.spdif.dir_c = [0, 0];
            self.spdif.dir_n = 0;
            self.spdif.dir_cs = [[0; 24]; 2];
        }
        let n = self.spdif.dir_n;
        for (k, w) in [a, b].iter().enumerate() {
            self.spdif.dir_c[k] = self.spdif.dir_c[k] << 1 | (w & 1);
            if n < 192 {
                self.spdif.dir_cs[k][n / 8] |= ((w & 1) as u8) << (n % 8);
            }
        }
        self.spdif.dir_n = n + 1;
        self.dir_irq_levels(locked, valid && locked, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn dir_irq_levels(&mut self, locked: bool, valid: bool, link: &mut dyn CoreLink) {
        self.dai_irq_event(DIR_VALID_INT, valid, link);
        self.dai_irq_event(DIR_LOCK_INT, locked, link);
        self.dai_irq_event(DIR_NOSTREAM_INT, !locked, link);
        // emphasis: consumer byte 0 bits 5-3 / professional bits 4-2 non-zero (IEC 60958-3/-4)
        let cs0 = self.spdif.dir_cs_prev.map_or(0, |p| p[0][0]);
        let emph = if cs0 & 1 != 0 {
            (cs0 >> 2) & 7 > 1
        } else {
            (cs0 >> 3) & 7 != 0
        };
        self.dai_irq_event(DIR_EMPHASIS_INT, locked && emph, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A complete block (192 frames) has been received.
    fn dir_block_end(&mut self, link: &mut dyn CoreLink) {
        if self.spdif.dir_n < 192 {
            return; // first, partial block
        }
        let cs = self.spdif.dir_cs;
        if let Some(prev) = self.spdif.dir_cs_prev {
            if (0..2).any(|k| cs[k][..5] != prev[k][..5]) {
                self.dai_irq_event(DIR_STATCNG_INT, true, link);
                self.dai_irq_event(DIR_STATCNG_INT, false, link);
            }
        }
        if cs[0][0] & 1 != 0 && (0..2).any(|k| aes3_crcc(&cs[k]) != cs[k][23]) {
            self.dai_irq_event(DIR_CRCERROR_INT, true, link);
            self.dai_irq_event(DIR_CRCERROR_INT, false, link);
        }
        self.spdif.dir_cs_prev = Some(cs);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// (Re)starts the receiver's frame events.
    pub(crate) fn dir_restart(&mut self, link: &mut dyn CoreLink) {
        if let Some(e) = self.spdif.dir_ev.take() {
            self.sched.cancel(e);
        }
        if self.spv(DIRCTL) & (1 << 9) != 0 {
            self.spdif.dir_lock_frames = 0;
            self.dir_irq_levels(false, false, link);
            return;
        }
        let Some((pin, c)) = self.dir_input() else {
            self.spdif.dir_lock_frames = 0;
            self.spdif.dir_lock_pin = None;
            self.dir_irq_levels(false, false, link);
            return;
        };
        if self.spdif.dir_lock_pin != Some(pin) {
            // a new input: the PLL locks again
            self.spdif.dir_lock_pin = Some(pin);
            self.spdif.dir_lock_frames = 0;
        }
        let (n, d) = (c.period_num as u128, c.period_den.max(1) as u128);
        let rel = self.now.saturating_sub(c.origin) as u128;
        let k = (rel * d).div_ceil(n.max(1)) as u64;
        self.spdif.dir_k = k;
        let at = c.origin + (k as u128 * n / d) as Ps;
        self.spdif.dir_ev = Some(self.sched.at(at, Ev::Dir));
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn dir_event(&mut self, link: &mut dyn CoreLink) {
        self.spdif.dir_ev = None;
        let Some((_, c)) = self.dir_input() else {
            self.dir_irq_levels(false, false, link);
            return;
        };
        let now = self.now;
        self.dir_frame_at(now, link);
        let (n, d) = (c.period_num as u128, c.period_den.max(1) as u128);
        self.spdif.dir_k += 1;
        let at = c.origin + (self.spdif.dir_k as u128 * n / d) as Ps;
        self.spdif.dir_ev = Some(self.sched.at(at.max(now + 1), Ev::Dir));
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DIR_DAT_O for the output frame starting at `at` (32-bit I2S, HWR 14-15).
    pub(crate) fn dir_output_bits(
        &mut self,
        at: Ps,
        fb: usize,
        link: &mut dyn CoreLink,
    ) -> Vec<bool> {
        let mut bits = vec![false; fb];
        let Some((pin, _)) = self.dir_input() else {
            self.spdif.dir_stat |= 1 << 5; // no stream
            return bits;
        };
        let _ = pin;
        let Some((a, b)) = self.dir_frame_at(at, link) else {
            return bits;
        };
        let mute = self.spv(DIRCTL) & (1 << 6) != 0;
        let enc = |w: u32| -> u32 {
            if mute {
                return 0;
            }
            // 24-bit audio, V, U, C, block start
            (w >> 8) << 8 | (w >> 2 & 1) << 7 | (w >> 1 & 1) << 6 | (w & 1) << 5 | (w >> 3 & 1) << 4
        };
        let half = fb / 2;
        for (off, w) in [(1usize, enc(a)), (half + 1, enc(b))] {
            put_word(&mut bits, off, w);
        }
        self.spdif.dir_last = (a, b);
        bits
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn spdif_read(&mut self, i: usize) -> Option<u32> {
        let id = self.r.regs[i].id;
        Some(match id {
            DIRSTAT => {
                let mut v = self.spdif.dir_stat;
                if self.dir_input().is_none() {
                    v |= 1 << 5; // DIR_NOSTREAM (reset 1)
                }
                let c0 = |x: u32| (x.reverse_bits() >> 24) & 0xFF;
                v |= c0(self.spdif.dir_c[0]) << 16 | c0(self.spdif.dir_c[1]) << 24;
                // sticky bits clear on read (table A-108)
                self.spdif.dir_stat = 0;
                v
            }
            DIRCHANL => self.spdif.dir_c[0],
            DIRCHANR => self.spdif.dir_c[1],
            _ => return None,
        })
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn spdif_write(&mut self, i: usize, v: u32, link: &mut dyn CoreLink) -> bool {
        let id = self.r.regs[i].id;
        self.r.store(i, v);
        match id {
            DITCTL => {
                if v & (1 << 4) != 0 {
                    self.unimpl("S/PDIF transmitter single-channel double-frequency mode");
                }
                self.dit_restart();
            }
            DIRCTL => {
                if v & (1 << 5) != 0 {
                    self.unimpl("S/PDIF receiver single-channel double-frequency mode");
                }
                self.clock_tree_changed(link);
            }
            _ => {}
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn spdif_reset(&mut self) {
        let reg = self.spdif.reg;
        self.spdif = SpdifState {
            reg,
            ..Default::default()
        };
    }
}
