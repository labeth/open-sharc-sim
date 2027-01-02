// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! Serial ports SPORT0-7. HWR chapter 11, A-155..A-173, appendix C.
//!
//! Protocols: standard serial (framed/unframed, early/late FS, LSB/MSB first), I2S,
//! left-justified, multichannel (TDM, MFD, NCH, active channel select) and packed. Word length
//! 3-32 (SLEN + 1), 16/32 packing, sign extension, A-/µ-law companding (A channel; transmit on
//! SPORT0/2/4/6, receive on 1/3/5/7), DMA per channel with chaining and chain insertion
//! (SDEN = 0, SCHEN = 1), ETDINTEN, buffer status DXS, errors DERR and SPERRCTL/SPERRSTAT
//! (SPERRI), core-buffer interrupts, buffer hang ([`Adsp2146x::iop_stall`]).
//!
//! Timing model. A SPORT's frame is one frame-sync period: standard mode FSDIV + 1 serial
//! clocks (one word), I2S/left-justified 2 x (FSDIV + 1) (two half frames, one word each),
//! multichannel FSDIV + 1 with NCH + 1 slots of SLEN + 1 bits after MFD, packed 2 x (FSDIV + 1)
//! with NCH + 1 slots per half (HWR 11-27, fig. 11-6). Master SCLK = PCLK / (4 x (CLKDIV + 1))
//! (HWR 11-7). Slaves take SCLK/FS from what the SRU routes to SPORTx_CLK_I/FS_I: another
//! SPORT, a PCG, or a DAI pin on which the board declared a clock
//! ([`Adsp2146x::set_audio_clock`]). The SPORT starts 3 SCLK after it is enabled (HWR 11-56).
//! Each slot start and each word end is an event: a transmit word leaves the buffer at its
//! slot start (shifter load), a receive word enters the buffer at its last bit.
//!
//! Frame-level signals. Transmitted bits are assembled per frame and handed to the board's
//! [`AudioPeer`] of every DAI pin whose buffer is driven by SPORTx_DA_O/DB_O; received frames
//! are requested from the peer of the DAI pin the data input traces to (or taken from another
//! SPORT's transmit stream for internal routing). An [`AudioFrame`] starts at the frame-sync
//! edge (I2S: word select falling, left channel first; left-justified: rising), carries the
//! frame's wire bits in `slots` of `slot_bits` bits, left-aligned (bit 31 = first bit on the
//! wire): I2S data therefore starts at bit 30 of each slot (one SCLK delay, appendix C).

use crate::dma::{self, DmaCh};
use crate::irq::src;
use crate::regs::{Blk, RO};
use crate::sru::{dest, sig};
use crate::{Adsp2146x, CoreLink, Ev, Port};
use sim_core::sched::EventId;
use sim_core::signal::AudioFrame;
use sim_core::{Ps, PS_PER_S};
use std::collections::VecDeque;

/// A device on a DAI data pin, exchanging whole frames with the chip.
pub trait AudioPeer {
    /// The chip drove `frame` on DAI pin `pin` (called once the frame is complete).
    fn tx(&mut self, pin: u8, frame: &AudioFrame);
    /// The chip receives a frame on DAI pin `pin` starting at `req.at`: return its wire bits
    /// as `req.slots` slots of `req.slot_bits` bits, left-aligned.
    fn rx(&mut self, pin: u8, req: FrameReq) -> AudioFrame;
}

/// A receive frame the chip asks a DAI pin's device for: starting at `at`, `slots` slots of
/// `slot_bits` bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FrameReq {
    pub at: Ps,
    pub slots: usize,
    pub slot_bits: u8,
}

/// The DAI pins of an external audio clock: frame syncs on `fs`, the serial clock on `clk`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AudioClockPins {
    pub fs: u8,
    pub clk: Option<u8>,
}

/// An externally generated audio clock on DAI pins, declared by the board: frame sync edges
/// (frame starts, in the convention of [`AudioFrame`]) at `origin + k x period_num/period_den`
/// ps, `bits_per_frame` serial clocks per frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct ExtAudioClock {
    pub origin: Ps,
    pub period_num: u64,
    pub period_den: u64,
    pub bits_per_frame: u32,
}

impl ExtAudioClock {
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// A clock of `fs_hz` frames per second.
    pub fn from_rate(origin: Ps, fs_hz: u64, bits_per_frame: u32) -> Self {
        ExtAudioClock {
            origin,
            period_num: PS_PER_S,
            period_den: fs_hz,
            bits_per_frame,
        }
    }
}

// register ids (unit = SPORT number)
const SPCTL: u16 = 0;
const SPCTLN: u16 = 1;
const DIV: u16 = 2;
const SPMCTL: u16 = 3;
const CS0: u16 = 4; // ..7
const CCS0: u16 = 8; // ..11
const TXA: u16 = 12;
const TXB: u16 = 13;
const RXA: u16 = 14;
const RXB: u16 = 15;
const IIA: u16 = 16;
const IMA: u16 = 17;
const CA: u16 = 18;
const CPA: u16 = 19;
const IIB: u16 = 20;
const IMB: u16 = 21;
const CB: u16 = 22;
const CPB: u16 = 23;
const ERRCTL: u16 = 24;
const NREG: usize = 25;
const ERRSTAT: u16 = 100;

// SPCTLx (table A-84)
const SPEN_A: u32 = 1 << 0;
const LSBF: u32 = 1 << 3;
const PACK: u32 = 1 << 9;
const ICLK: u32 = 1 << 10;
const OPMODE: u32 = 1 << 11;
const FSR: u32 = 1 << 13;
const IFS: u32 = 1 << 14;
const DIFS: u32 = 1 << 15;
const LFS: u32 = 1 << 16;
const LAFS: u32 = 1 << 17;
const SDEN_A: u32 = 1 << 18;
const SCHEN_A: u32 = 1 << 19;
const SDEN_B: u32 = 1 << 20;
const SCHEN_B: u32 = 1 << 21;
const FS_BOTH: u32 = 1 << 22;
const BHD: u32 = 1 << 23;
const SPEN_B: u32 = 1 << 24;
const SPTRAN: u32 = 1 << 25;
const STATUS: u32 = 0xFC00_0000;
// SPCTLNx (table A-85)
const ETDINTEN: u32 = 1 << 1;
// SPMCTLx (table A-86)
const MCEA: u32 = 1 << 0;
const SPL: u32 = 1 << 12;
const MCEB: u32 = 1 << 23;
// SPERRCTLx (table A-87)
const DERRA_EN: u32 = 1 << 0;
const FSERR_EN: u32 = 1 << 2;
const DERRA_STAT: u32 = 1 << 4;
const FSERR_STAT: u32 = 1 << 6;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum Mode {
    #[default]
    Off,
    Std,
    I2s,
    Lj,
    Tdm,
    Packed,
}

/// Frame timing: frame f starts at origin + f x num / den ps.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct Timing {
    /// may precede time zero (I2S master: the canonical frame starts half a frame early)
    origin: i128,
    num: u128,
    den: u128,
    pub(crate) frame_bits: u32,
    /// first time the SPORT acts (enable + 3 SCLK)
    pub(crate) start: Ps,
}

impl Timing {
    // TRLC-LINKS: REQ-SIM-008
    fn at(&self, frame: u64, bit: u64) -> Ps {
        let b = frame as u128 * self.frame_bits as u128 + bit as u128;
        (self.origin + (b * self.num / (self.den * self.frame_bits as u128)) as i128).max(0) as Ps
    }

    // TRLC-LINKS: REQ-SIM-112
    /// The number in its frame of the first bit that starts at `at` or later.
    pub(crate) fn next_bit(&self, at: Ps) -> u32 {
        let fb = self.frame_bits as i128;
        let (num, den) = (self.num as i128, self.den as i128);
        let bits = (at as i128 - self.origin) * den * fb;
        let bit = (bits.div_euclid(num) + i128::from(bits.rem_euclid(num) != 0)).rem_euclid(fb);
        u32::try_from(bit).unwrap_or(0)
    }

    // TRLC-LINKS: REQ-SIM-112
    /// The same frames, `bits` bits later (or earlier).
    fn later(self, bits: i128) -> Self {
        let bit = self.num as i128 * bits / (self.den as i128 * self.frame_bits as i128);
        Timing {
            origin: self.origin + bit,
            ..self
        }
    }
}

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Chan {
    dma: usize,
    /// transmit: words waiting (front = the shifter's next word); receive: received words
    q: VecDeque<u32>,
    shifting: bool,
    /// the word in the shift register (transmit) for PACK's second half
    pack_hi: Option<u32>,
    pack_lo: Option<u32>,
    last_tx: u32,
    derr: bool,
    started: bool,
    /// ETDINTEN: interrupt when the last word has been shifted out
    etd_pending: bool,
    etd_armed: bool,
    /// the last DMA word has been loaded into the shifter
    last_word_out: bool,
    /// transmit: bus completion time of the newest DMA word in `q` (0: written by the core)
    fill_ready: Ps,
    /// receive: bus completion times of the two newest DMA writes (FIFO depth, HWR 11-45)
    rx_ready: [Ps; 2],
}

impl Chan {
    // TRLC-LINKS: REQ-SIM-008
    /// Disabling the channel flushes its buffers and clears the error status (HWR 11-45,
    /// 11-46): nothing of the old transfer, also no word half and no awaited last word, goes
    /// into the next one.
    fn flush(&mut self) {
        self.q.clear();
        self.shifting = false;
        self.derr = false;
        self.pack_hi = None;
        self.pack_lo = None;
        self.etd_pending = false;
        self.etd_armed = false;
        self.last_word_out = false;
        self.fill_ready = 0;
    }
}

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct SportState {
    reg: [usize; NREG],
    ch: [Chan; 2],
    mode: Mode,
    timing: Option<Timing>,
    /// next event: (frame, index) with index 2s = start of slot s, 2s+1 = end of word s
    cur: (u64, u32),
    ev: Option<EventId>,
    /// transmit bit streams of frames `tx_frame` and `tx_frame + 1`, per channel
    tx_frame: u64,
    tx_bits: [[Vec<bool>; 2]; 2],
    tx_active: [bool; 2],
    /// slots per transmit frame
    #[cfg_attr(feature = "snapshot", serde(default))]
    tx_slots: u32,
    /// received wire bits of frames `rx_frame` and `rx_frame + 1`, per channel
    rx_frame: u64,
    rx_bits: [[Vec<bool>; 2]; 2],
    /// the current frame was skipped (data-dependent frame sync without data)
    skip: bool,
    warned_clock: bool,
    /// bits by which the frames start after those of the clock's owner: by polarity, and by a start
    /// within an active frame sync
    skew: [u32; 2],
}

/// A frame-level receive cache per DAI pin, so one device frame feeds several SPORTs.
#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct AudioPins {
    ext_clock: [Option<ExtAudioClock>; 21],
    rx_cache: Vec<(u8, Ps, Vec<bool>)>,
    pub(crate) wires: crate::converter::Wires,
}

// TRLC-LINKS: REQ-SIM-008
fn uname(n: usize) -> String {
    format!("SPORT{n}")
}

// TRLC-LINKS: REQ-SIM-008
/// The register names of SPORT `n`, in register id order.
fn sport_reg_names(n: usize) -> [String; NREG] {
    [
        format!("SPCTL{n}"),
        format!("SPCTLN{n}"),
        format!("DIV{n}"),
        format!("SPMCTL{n}"),
        format!("SP{n}CS0"),
        format!("SP{n}CS1"),
        format!("SP{n}CS2"),
        format!("SP{n}CS3"),
        format!("SP{n}CCS0"),
        format!("SP{n}CCS1"),
        format!("SP{n}CCS2"),
        format!("SP{n}CCS3"),
        format!("TXSP{n}A"),
        format!("TXSP{n}B"),
        format!("RXSP{n}A"),
        format!("RXSP{n}B"),
        format!("IISP{n}A"),
        format!("IMSP{n}A"),
        format!("CSP{n}A"),
        format!("CPSP{n}A"),
        format!("IISP{n}B"),
        format!("IMSP{n}B"),
        format!("CSP{n}B"),
        format!("CPSP{n}B"),
        format!("SPERRCTL{n}"),
    ]
}

/// Write mask, flags and write-1-to-clear bits of each register, in register id order. The
/// transmit buffer reads back the last word written (table 3-9: RW).
const REG_ATTR: [(u32, u8, u32); NREG] = [
    (!STATUS, 0, 0),     // SPCTL
    (0x7F, 0, 0),        // SPCTLN
    (0xFFFF_FFFE, 0, 0), // DIV
    (0x0080_1FFF, 0, 0), // SPMCTL
    (0xFFFF_FFFF, 0, 0), // CS0
    (0xFFFF_FFFF, 0, 0), // CS1
    (0xFFFF_FFFF, 0, 0), // CS2
    (0xFFFF_FFFF, 0, 0), // CS3
    (0xFFFF_FFFF, 0, 0), // CCS0
    (0xFFFF_FFFF, 0, 0), // CCS1
    (0xFFFF_FFFF, 0, 0), // CCS2
    (0xFFFF_FFFF, 0, 0), // CCS3
    (0xFFFF_FFFF, 0, 0), // TXA
    (0xFFFF_FFFF, 0, 0), // TXB
    (0, RO, 0),          // RXA
    (0, RO, 0),          // RXB
    (0x0FFF_FFFF, 0, 0), // IIA
    (0xFFFF, 0, 0),      // IMA
    (0xFFFF, 0, 0),      // CA
    (0x1FFF_FFFF, 0, 0), // CPA
    (0x0FFF_FFFF, 0, 0), // IIB
    (0xFFFF, 0, 0),      // IMB
    (0xFFFF, 0, 0),      // CB
    (0x1FFF_FFFF, 0, 0), // CPB
    (0x7, 0, 0x70),      // ERRCTL
];

// TRLC-LINKS: REQ-SIM-008
/// The address of register `name` in the appendix B table.
fn appb_addr(name: &str) -> u32 {
    crate::appb::APPB
        .iter()
        .find(|e| e.0 == name)
        .map(|e| e.1)
        .unwrap_or_else(|| panic!("{name} missing in appendix B table"))
}

/// One slot of one channel of a SPORT: SPORT `n`, channel `c` (A, B), slot `s`.
#[derive(Clone, Copy, Debug)]
struct Slot {
    n: usize,
    c: usize,
    s: u32,
}

/// A receive frame of `fb` bits starting at `at` on channel `c` of SPORT `n`.
#[derive(Clone, Copy, Debug)]
struct RxFrame {
    n: usize,
    c: usize,
    at: Ps,
    fb: usize,
}

/// The serial clock of a SPORT: `num / den` ps per bit, and when it starts (3 SCLK after
/// enabling, HWR 11-56).
#[derive(Clone, Copy, Debug)]
struct Sclk {
    num: u128,
    den: u128,
    start: Ps,
}

/// The enable bits of each channel: SPEN in SPCTL, MCE in SPMCTL.
const CHAN_ENABLES: [(u32, u32); 2] = [(SPEN_A, MCEA), (SPEN_B, MCEB)];

/// The DMA bits of each channel in SPCTL: SDEN, SCHEN.
const CHAN_DMA_BITS: [(u32, u32); 2] = [(SDEN_A, SCHEN_A), (SDEN_B, SCHEN_B)];

// TRLC-LINKS: REQ-SIM-008
/// Slot bits of a frame of `fb` bits in `ns` slots (32 when they do not divide it evenly).
fn slot_bits_of(fb: usize, ns: usize) -> usize {
    if fb.is_multiple_of(ns) && fb / ns <= 32 {
        fb / ns
    } else {
        32
    }
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
/// Two frame timings with the same period, frame length and phase (the origins differ by
/// whole frames).
fn same_timing(a: &Timing, b: &Timing) -> bool {
    if a.num * b.den != b.num * a.den || a.frame_bits != b.frame_bits {
        return false;
    }
    let d = (a.origin - b.origin).unsigned_abs();
    let per = a.num / a.den;
    per > 0 && (d % per <= 1 || per - d % per <= 1)
}

// TRLC-LINKS: REQ-SIM-008
fn sport_int_dma_mask(k: usize, wm: u32) -> u32 {
    // 2137x HWR tables 2-2, 2-10: internal DMA indices are 19-bit offsets from 0x80000.
    if k == usize::from(IIA) || k == usize::from(IIB) {
        0x7FFFF
    } else if k == usize::from(CPA) || k == usize::from(CPB) {
        0xFFFFF
    } else {
        wm
    }
}

// TRLC-LINKS: REQ-SIM-008
fn sport_reg_attr(k: usize, periph: &sharc_chip::PeriphSpec) -> (u32, u8, u32) {
    let (mut wm, mut fl, w1c) = REG_ATTR[k];
    if !periph.sport_ext_dma {
        wm = sport_int_dma_mask(k, wm);
    }
    if !periph.sport_has_spctln && k == SPCTLN as usize {
        wm = 0;
        fl = RO;
    }
    (wm, fl, w1c)
}

impl Adsp2146x {
    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn sport_init(&mut self) {
        for n in 0..8usize {
            let reg = self.sport_regs(n);
            for c in 0..2 {
                self.sport[n].ch[c].dma = self.sport_dma_chan(&reg, (n, c));
            }
            self.sport[n].reg = reg;
        }
        let a = appb_addr("SPERRSTAT");
        self.sperrstat = self
            .r
            .add((a, "SPERRSTAT"), (0, 0, 0, RO), (Blk::Sport, ERRSTAT, 0));
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Add the registers of SPORT `n`.
    fn sport_regs(&mut self, n: usize) -> [usize; NREG] {
        let periph = self.spec().periph;
        let mut reg = [0usize; NREG];
        for (k, name) in sport_reg_names(n).iter().enumerate() {
            let addr = appb_addr(name);
            let (wm, fl, w1c) = sport_reg_attr(k, &periph);
            reg[k] = self.r.add(
                (addr, name.clone()),
                (0, wm, w1c, fl),
                (Blk::Sport, k as u16, n as u8),
            );
        }
        reg
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The DMA channel of channel `c` of SPORT `n` (table 3-15: CP, C, IM, II from CP-3 ..
    /// CP).
    fn sport_dma_chan(&mut self, reg: &[usize; NREG], (n, c): (usize, usize)) -> usize {
        let (ii, im, cc, cp) = if c == 0 {
            (IIA, IMA, CA, CPA)
        } else {
            (IIB, IMB, CB, CPB)
        };
        let [ii, im, cc, cp] = [ii, im, cc, cp].map(|id| reg[id as usize]);
        self.dma_new(DmaCh {
            ii,
            im,
            c: cc,
            cp: Some(cp),
            tcb: vec![cp, cc, im, ii],
            ext: self.spec().periph.sport_ext_dma,
            tcb_cyc: 26,
            req: crate::arb::Req::sport(n, c),
            ..Default::default()
        })
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sv(&self, n: usize, id: u16) -> u32 {
        self.r.v(self.sport[n].reg[id as usize])
    }
    // TRLC-LINKS: REQ-SIM-112
    /// SPCTL and SPCTLN of SPORT `n`.
    pub(crate) fn sport_ctl(&self, n: usize) -> (u32, u32) {
        (self.sv(n, SPCTL), self.sv(n, SPCTLN))
    }

    // TRLC-LINKS: REQ-SIM-112
    /// Bits by which the frames of SPORT `n` start after those of its clock's owner.
    pub(crate) fn sport_skew(&self, n: usize) -> u32 {
        self.sport[n].skew.iter().sum()
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sset(&mut self, n: usize, id: u16, v: u32) {
        let i = self.sport[n].reg[id as usize];
        self.r.set(i, v)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The operating mode. SPEN_x is reserved in multichannel/packed mode (table 11-9): MCE
    /// selects them; SPEN with MCE is invalid (table 11-8, reported on write).
    fn sport_mode(&self, n: usize) -> Mode {
        let c = self.sv(n, SPCTL);
        let m = self.sv(n, SPMCTL);
        let spen = c & (SPEN_A | SPEN_B) != 0;
        let mce = m & (MCEA | MCEB) != 0;
        let op = c & OPMODE != 0;
        if mce {
            return if op { Mode::Packed } else { Mode::Tdm };
        }
        if !spen {
            return Mode::Off;
        }
        if !op {
            Mode::Std
        } else if c & LAFS != 0 {
            Mode::Lj
        } else {
            Mode::I2s
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn chan_enabled(&self, n: usize, c: usize) -> bool {
        let ctl = self.sv(n, SPCTL);
        let m = self.sv(n, SPMCTL);
        match self.sport[n].mode {
            Mode::Off => false,
            Mode::Tdm | Mode::Packed => m & if c == 0 { MCEA } else { MCEB } != 0,
            _ => ctl & if c == 0 { SPEN_A } else { SPEN_B } != 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn wlen(&self, n: usize) -> u32 {
        ((self.sv(n, SPCTL) >> 4) & 0x1F) + 1
    }

    // TRLC-LINKS: REQ-SIM-008
    fn nslots(&self, n: usize) -> u32 {
        let nch = ((self.sv(n, SPMCTL) >> 5) & 0x7F) + 1;
        match self.sport[n].mode {
            Mode::Std => 1,
            Mode::I2s | Mode::Lj => 2,
            Mode::Tdm => nch,
            Mode::Packed => 2 * nch,
            Mode::Off => 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Bit offset of slot `s`'s first data bit in the frame.
    fn slot_data_off(&self, n: usize, s: u32) -> u32 {
        let t = self.sport[n].timing.unwrap_or_default();
        self.slot_data_off_t(n, &t, s)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn slot_active(&self, n: usize, s: u32) -> bool {
        match self.sport[n].mode {
            Mode::Tdm | Mode::Packed => {
                let per = (self.sv(n, SPMCTL) >> 5 & 0x7F) + 1;
                let c = s % per;
                self.sv(n, CS0 + (c / 32) as u16) >> (c % 32) & 1 != 0
            }
            Mode::Off => false,
            _ => true,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn slot_compand(&self, n: usize, s: u32) -> bool {
        let dtype = (self.sv(n, SPCTL) >> 1) & 3;
        match self.sport[n].mode {
            Mode::Std => dtype & 2 != 0,
            Mode::Tdm | Mode::Packed => {
                let per = (self.sv(n, SPMCTL) >> 5 & 0x7F) + 1;
                let c = s % per;
                dtype & 2 != 0 && self.sv(n, CCS0 + (c / 32) as u16) >> (c % 32) & 1 != 0
            }
            _ => false, // not for I2S / left-justified (HWR 11-16)
        }
    }

    // ---- clock resolution ----

    // TRLC-LINKS: REQ-SIM-008
    /// The frame sync is generated internally (ICLK for the I2S-like modes, IFS otherwise).
    fn sport_master_fs(&self, n: usize) -> bool {
        let ctl = self.sv(n, SPCTL);
        if matches!(self.sport[n].mode, Mode::I2s | Mode::Lj | Mode::Packed) {
            ctl & ICLK != 0
        } else {
            ctl & IFS != 0
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// SCLK as (ps numerator, denominator) per bit, and frame timing of the FS source.
    fn sport_resolve(&mut self, n: usize) -> Option<Timing> {
        let (num, den) = self.sport_sclk(n)?;
        if self.sport[n].mode == Mode::Off {
            return None;
        }
        let sclk = Sclk {
            num,
            den,
            start: self.now + (3 * num / den) as Ps, // 3 SCLK (HWR 11-56)
        };
        if self.sport_master_fs(n) {
            return Some(self.master_timing(n, sclk));
        }
        self.slave_timing(n, sclk)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// The serial clock period: PCLK / (4 x (CLKDIV + 1)) as master, else the routed clock.
    fn sport_sclk(&mut self, n: usize) -> Option<(u128, u128)> {
        let ctl = self.sv(n, SPCTL);
        if ctl & ICLK == 0 {
            let s = self.sru_trace(dest::SP_CLK + n as u16);
            return self.audio_src_bit(s);
        }
        let clkdiv = (self.sv(n, DIV) >> 1) & 0x7FFF;
        if clkdiv == 0 {
            self.unimpl(format!("{} CLKDIV = 0 (HWR 11-7: minimum 1)", uname(n)));
        }
        Some((
            4 * (clkdiv.max(1) as u128 + 1) * PS_PER_S as u128,
            self.pclk_hz().max(1) as u128,
        ))
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Frame timing with an internal frame sync: FSDIV + 1 bits per frame (two halves for
    /// the I2S-like modes; one word unframed).
    fn master_timing(&self, n: usize, sclk: Sclk) -> Timing {
        let ctl = self.sv(n, SPCTL);
        let mode = self.sport[n].mode;
        let fsdiv = self.sv(n, DIV) >> 16;
        let fb = match mode {
            // unframed: one initial FS, then continuous words
            Mode::Std if ctl & FSR == 0 => self.wlen(n),
            Mode::I2s | Mode::Lj | Mode::Packed => 2 * (fsdiv + 1),
            _ => fsdiv + 1,
        }
        .max(1);
        let num = sclk.num * fb as u128;
        let mut origin = sclk.start as i128;
        if mode == Mode::I2s || mode == Mode::Packed {
            // the SPORT drives FS high first (HWR 11-21): the canonical frame (word select
            // low first) began half a frame earlier
            origin -= (num / sclk.den / 2) as i128;
        }
        Timing {
            origin,
            num,
            den: sclk.den,
            frame_bits: fb,
            start: sclk.start,
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Frame timing from the routed frame sync. The frame starts at the falling FS edge for
    /// I2S (word select low = left) and for active-low frame syncs (LFS in standard and
    /// multichannel mode).
    fn slave_timing(&mut self, n: usize, sclk: Sclk) -> Option<Timing> {
        let s = self.sru_trace(dest::SP_FS + n as u16);
        let falling = self.starts_on_falling(n);
        let (origin, pnum, pden) = self.audio_src_frame(s, falling)?;
        // frame bits from the two periods
        let (bnum, bden) = (sclk.num, sclk.den);
        let fb = ((pnum * bden * 2 + bnum * pden) / (2 * bnum * pden)) as u32;
        let t = Timing {
            origin: origin as i128,
            num: pnum,
            den: pden,
            frame_bits: fb.max(1),
            start: sclk.start,
        };
        Some(t.later(i128::from(self.polarity_skew(n, falling))))
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// The frame-sync edge on which slave SPORT `n` starts its frame is the falling one.
    fn starts_on_falling(&self, n: usize) -> bool {
        let mode = self.sport[n].mode;
        let active_low = matches!(mode, Mode::Std | Mode::Tdm) && self.sv(n, SPCTL) & LFS != 0;
        mode == Mode::I2s || active_low
    }

    // TRLC-LINKS: REQ-SIM-112
    /// The timing `t` of SPORT `n` with what its clock's owner does otherwise than it expects.
    fn skewed(&mut self, n: usize, t: Timing) -> Timing {
        self.sport[n].skew = [0; 2];
        if self.sport_master_fs(n) {
            return t;
        }
        let falling = self.starts_on_falling(n);
        let level = if self.sport[n].mode == Mode::Tdm {
            self.level_start(n, &t, falling)
        } else {
            0
        };
        self.sport[n].skew = [self.polarity_skew(n, falling), level];
        t.later(i128::from(level))
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Bit period of a clock source signal.
    fn audio_src_bit(&mut self, s: u16) -> Option<(u128, u128)> {
        if (sig::SP_CLK..sig::SP_CLK + 8).contains(&s) {
            return self.sport_bit_period((s - sig::SP_CLK) as usize);
        }
        if (sig::PCG_CLK..sig::PCG_CLK + 4).contains(&s) {
            return self.pcg_clk_period((s - sig::PCG_CLK) as usize);
        }
        if s == sig::DIR_CLK || s == sig::DIR_TDMCLK {
            return self.dir_clk_period(s == sig::DIR_TDMCLK);
        }
        if (sig::DAI_PB1..sig::DAI_PB1 + 20).contains(&s) {
            return self.pin_clock_in((s - sig::DAI_PB1 + 1) as u8);
        }
        None
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Serial clock bit period of a running SPORT.
    pub(crate) fn sport_bit_period(&self, m: usize) -> Option<(u128, u128)> {
        let t = self.sport[m].timing?;
        Some((t.num, t.den * t.frame_bits as u128))
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// True if the board declared an external audio clock on DAI pin `pin`.
    pub fn pin_has_audio_clock(&self, pin: u8) -> bool {
        self.audio_ext_clock(pin).is_some()
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    pub(crate) fn audio_ext_clock(&self, fs_pin: u8) -> Option<ExtAudioClock> {
        *self.audio.ext_clock.get(fs_pin as usize)?
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// Re-resolve the clocks of all enabled slave SPORTs; restart those whose clock or frame
    /// sync changed.
    pub(crate) fn sport_reclock(&mut self, link: &mut dyn CoreLink) {
        for n in 0..8 {
            if self.sport[n].mode == Mode::Off || self.sport_master(n) {
                continue;
            }
            let cur = self.sport[n].timing;
            let new = self.sport_resolve(n);
            let same = match (cur, new) {
                (Some(a), Some(b)) => same_timing(&a.later(-i128::from(self.sport[n].skew[1])), &b),
                (None, None) => true,
                _ => false,
            };
            if !same {
                self.sport_restart(n, link);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The SPORT generates both its clock and its frame sync.
    fn sport_master(&self, n: usize) -> bool {
        let ctl = self.sv(n, SPCTL);
        let i2s = matches!(self.sport[n].mode, Mode::I2s | Mode::Lj | Mode::Packed);
        ctl & ICLK != 0 && (i2s || ctl & IFS != 0)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Frame timing (origin, period num/den) of a frame sync source signal.
    pub(crate) fn audio_src_frame(&mut self, s: u16, falling: bool) -> Option<(Ps, u128, u128)> {
        if s == sig::DIR_FS {
            return self.dir_fs_timing();
        }
        if (sig::SP_FS..sig::SP_FS + 8).contains(&s) {
            let m = (s - sig::SP_FS) as usize;
            let t = self.sport[m].timing?;
            return Some((t.origin.max(0) as Ps, t.num, t.den));
        }
        if (sig::PCG_FS..sig::PCG_FS + 4).contains(&s) {
            return self.pcg_fs_timing((s - sig::PCG_FS) as usize, falling);
        }
        if (sig::DAI_PB1..sig::DAI_PB1 + 20).contains(&s) {
            let pin = (s - sig::DAI_PB1 + 1) as usize;
            let c = self.audio.ext_clock[pin]?;
            return Some((c.origin, c.period_num as u128, c.period_den as u128));
        }
        None
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// Declares an external audio clock: frame syncs on DAI pin `pins.fs` (frame starts) and
    /// the serial clock on `pins.clk` (if any). `None` removes it. SPORTs, the IDP and the
    /// ASRC routed from these pins follow it.
    pub fn set_audio_clock(
        &mut self,
        pins: AudioClockPins,
        clock: Option<ExtAudioClock>,
        link: &mut dyn CoreLink,
    ) {
        self.now = link.now();
        let fs_pin = pins.fs;
        if !(1..=20).contains(&fs_pin) {
            return;
        }
        self.audio.ext_clock[fs_pin as usize] = clock;
        self.audio_clk_pin.retain(|_, f| *f != fs_pin);
        if let (Some(_), Some(cp)) = (clock, pins.clk) {
            self.audio_clk_pin.insert(cp, fs_pin);
        }
        self.clock_tree_changed(link);
    }

    // ---- start / stop ----

    // TRLC-LINKS: REQ-SIM-008
    fn sport_restart(&mut self, n: usize, link: &mut dyn CoreLink) {
        if let Some(e) = self.sport[n].ev.take() {
            self.sched.cancel(e);
        }
        self.sport_cut_frame(n, link);
        self.sport[n].mode = self.sport_mode(n);
        self.sport[n].timing = None;
        self.sport_pben(n, link);
        if self.sport[n].mode == Mode::Off || self.sport_clock_off(n) {
            return;
        }
        let Some(t) = self.sport_resolve(n) else {
            self.warn_no_clock(n);
            return;
        };
        let t = self.skewed(n, t);
        self.check_wires(n);
        self.check_receive_master(n);
        self.check_frame_length(n, &t, link);
        self.sport[n].timing = Some(t);
        self.sport_start_frames(n, &t);
        self.sport_schedule_next(n);
        // the S/PDIF transmitter, IDP channels and ASRC may be clocked by this SPORT
        self.dit_restart();
        self.idp_restart(link);
        self.src_mute_reclock();
        self.restart_followers(n, t.start, link);
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// A transmitter stops within a frame: the board gets the bits that have been on the pins.
    fn sport_cut_frame(&mut self, n: usize, link: &mut dyn CoreLink) {
        let Some(t) = self.sport[n].timing else {
            return;
        };
        let now = self.now;
        let s = &mut self.sport[n];
        let f = s.tx_frame;
        let sent = (0..t.frame_bits as usize)
            .take_while(|&k| t.at(f, k as u64 + 1) <= now)
            .count();
        for bits in &mut s.tx_bits[0] {
            bits.iter_mut().skip(sent).for_each(|b| *b = false);
        }
        if sent > 0 {
            self.sport_deliver(n, f, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    /// Enabled with its PMCTL1.SPxxOFF clock shutdown set (reported).
    fn sport_clock_off(&mut self, n: usize) -> bool {
        if self.pmctl1() & crate::sys::off::sport(n) == 0 {
            return false;
        }
        self.unimpl(format!(
            "{} enabled with its PMCTL1.SPxxOFF clock shutdown set",
            uname(n)
        ));
        true
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
    /// Report (once) a slave input routed from a source without a modelled or declared clock.
    fn warn_no_clock(&mut self, n: usize) {
        if self.sport[n].warned_clock {
            return;
        }
        self.sport[n].warned_clock = true;
        let m = format!(
            "{}: no clock/frame sync (slave input routed from a source without a modelled or declared clock: CLK_I from signal {}, FS_I from {})",
            uname(n),
            self.sru_trace(dest::SP_CLK + n as u16),
            self.sru_trace(dest::SP_FS + n as u16)
        );
        self.info(m);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A receive master must route its clock output back to its input (HWR 11-6).
    fn check_receive_master(&mut self, n: usize) {
        let ctl = self.sv(n, SPCTL);
        let looped = self.sru_trace(dest::SP_CLK + n as u16) == sig::SP_CLK + n as u16;
        if ctl & SPTRAN == 0 && ctl & ICLK != 0 && !looped {
            self.info(format!(
                "{} receive master without SPORT{n}_CLK_O routed to SPORT{n}_CLK_I (HWR 11-6)",
                uname(n)
            ));
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Words longer than the frame (standard and multichannel modes): FSERR when enabled.
    fn check_frame_length(&mut self, n: usize, t: &Timing, link: &mut dyn CoreLink) {
        let ns = self.nslots(n);
        let last_end = self.slot_data_off_t(n, t, ns.saturating_sub(1)) + self.wlen(n);
        if !matches!(self.sport[n].mode, Mode::Std | Mode::Tdm) || last_end <= t.frame_bits + 1 {
            return;
        }
        if self.sv(n, ERRCTL) & FSERR_EN != 0 {
            self.sport_err(n, FSERR_STAT, link);
        }
        self.info(format!(
            "{}: words ({last_end} bits) longer than the frame ({} bits)",
            uname(n),
            t.frame_bits
        ));
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The first frame and the frame buffers: master: the frame containing the start (earlier
    /// events are skipped); slave: the first frame sync after the start (an FS seen before
    /// enabling does not start a frame).
    fn sport_start_frames(&mut self, n: usize, t: &Timing) {
        let el = (t.start as i128 - t.origin).max(0) as u128;
        let mut f0 = (el * t.den / t.num) as u64;
        if !self.sport_master_fs(n) && t.at(f0, 0) < t.start {
            f0 += 1;
        }
        let slots = self.nslots(n).max(1);
        let s = &mut self.sport[n];
        s.cur = (f0, 0);
        s.tx_frame = f0;
        s.rx_frame = u64::MAX;
        for c in 0..2 {
            s.tx_bits[0][c] = vec![false; t.frame_bits as usize];
            s.tx_bits[1][c] = vec![false; t.frame_bits as usize];
            s.ch[c].started = false;
        }
        s.tx_active = [false; 2];
        s.tx_slots = slots;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Slaves clocked by SPORT `n` follow its new timing (that starts at `start`).
    fn restart_followers(&mut self, n: usize, start: Ps, link: &mut dyn CoreLink) {
        for m in 0..8 {
            if m == n || self.sport[m].mode == Mode::Off {
                continue;
            }
            let dep = self.sru_trace(dest::SP_CLK + m as u16) == sig::SP_CLK + n as u16
                || self.sru_trace(dest::SP_FS + m as u16) == sig::SP_FS + n as u16;
            if dep && self.sport[m].timing.map(|x| x.start) != Some(start) {
                self.sport_restart(m, link);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn slot_data_off_t(&self, n: usize, t: &Timing, s: u32) -> u32 {
        let mfd = (self.sv(n, SPMCTL) >> 1) & 0xF;
        let w = self.wlen(n);
        let ctl = self.sv(n, SPCTL);
        match self.sport[n].mode {
            // early frame sync: data one SCLK after the FS (HWR 11-36)
            Mode::Std => u32::from(ctl & LAFS == 0),
            // appendix C: I2S data one SCLK after the word select edge
            Mode::I2s => s * t.frame_bits / 2 + 1,
            Mode::Lj => s * t.frame_bits / 2,
            Mode::Tdm => mfd + s * w,
            Mode::Packed => {
                let per = self.nslots(n) / 2;
                (s / per) * (t.frame_bits / 2) + mfd + (s % per) * w
            }
            Mode::Off => 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// Time of event (frame, k): k = 2s slot start, 2s + 1 word end.
    fn sport_ev_time(&self, n: usize, f: u64, k: u32) -> Ps {
        let t = self.sport[n].timing.unwrap();
        let off = self.slot_data_off(n, k / 2) as u64;
        let bit = if k.is_multiple_of(2) {
            off
        } else {
            off + self.wlen(n) as u64
        };
        t.at(f, bit)
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn sport_schedule_next(&mut self, n: usize) {
        let Some(t) = self.sport[n].timing else {
            return;
        };
        let ns = self.nslots(n);
        let (mut f, mut k) = self.sport[n].cur;
        // skip events before the start time
        loop {
            let at = self.sport_ev_time(n, f, k);
            if at >= t.start {
                self.sport[n].cur = (f, k);
                let id = self.sched.at(at, Ev::Sport(n as u8));
                self.sport[n].ev = Some(id);
                return;
            }
            k += 1;
            if k >= 2 * ns {
                k = 0;
                f += 1;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn sport_event(&mut self, n: usize, link: &mut dyn CoreLink) {
        self.sport[n].ev = None;
        if self.sport[n].timing.is_none() {
            return;
        }
        let ns = self.nslots(n);
        let (f, k) = self.sport[n].cur;
        let s = k / 2;
        if k == 0 {
            self.sport_frame_boundary(n, f, link);
        }
        if !self.sport[n].skip {
            if k % 2 == 0 {
                self.sport_slot_start(n, s, link);
            } else {
                self.sport_word_end(n, (f, s), link);
            }
        }
        // next event in time order (word end of the last slot may follow the next frame start)
        let mut nk = k + 1;
        let mut nf = f;
        if nk >= 2 * ns {
            nk = 0;
            nf += 1;
        }
        self.sport[n].cur = (nf, nk);
        if self.sport[n].timing.is_some() {
            self.sport_schedule_next(n);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sport_tx(&self, n: usize) -> bool {
        self.sv(n, SPCTL) & SPTRAN != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Frame start: deliver the previous transmit frame, fetch the receive frame, decide on
    /// data-dependent frame syncs.
    fn sport_frame_boundary(&mut self, n: usize, f: u64, link: &mut dyn CoreLink) {
        if self.sport_tx(n) {
            self.sport_tx_frame(n, f, link);
        } else {
            self.sport_fetch_rx(n, f, link);
        }
        self.sport[n].skip = self.sport_skips_frame(n);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The transmit frame buffers at frame `f`: the previous frame is delivered and the next
    /// one cleared, or both are cleared after a gap.
    fn sport_tx_frame(&mut self, n: usize, f: u64, link: &mut dyn CoreLink) {
        if f > 0 && self.sport[n].tx_frame + 1 == f {
            self.sport_deliver(n, f - 1, link);
            let s = &mut self.sport[n];
            s.tx_bits.swap(0, 1);
            let fb = s.tx_bits[0][0].len();
            for c in 0..2 {
                s.tx_bits[1][c] = vec![false; fb];
            }
            s.tx_frame = f;
        } else if self.sport[n].tx_frame != f {
            let s = &mut self.sport[n];
            let fb = s.tx_bits[0][0].len();
            for c in 0..2 {
                s.tx_bits[0][c] = vec![false; fb];
                s.tx_bits[1][c] = vec![false; fb];
            }
            s.tx_frame = f;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Data-dependent frame sync (DIFS = 0, standard and I2S/LJ modes with an internal FS):
    /// the frame is skipped without data for the enabled channels.
    fn sport_skips_frame(&self, n: usize) -> bool {
        let ctl = self.sv(n, SPCTL);
        let mode = self.sport[n].mode;
        let internal_fs = if matches!(mode, Mode::I2s | Mode::Lj) {
            ctl & ICLK != 0
        } else {
            ctl & IFS != 0
        };
        let dd = internal_fs && ctl & DIFS == 0;
        if !dd || !matches!(mode, Mode::Std | Mode::I2s | Mode::Lj) {
            return false;
        }
        let both = if mode == Mode::Std {
            ctl & FS_BOTH != 0
        } else {
            ctl & SPEN_A != 0 && ctl & SPEN_B != 0
        };
        !self.frame_data_ready(n, both)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The channels have data for a data-dependent frame sync: both (`both`), or either
    /// enabled one.
    fn frame_data_ready(&self, n: usize, both: bool) -> bool {
        let (a, b) = (self.chan_ready(n, 0, both), self.chan_ready(n, 1, both));
        if both {
            return a && b;
        }
        let a_ok = a && self.chan_enabled(n, 0);
        a_ok || (b && self.chan_enabled(n, 1))
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Channel `c` has a word to transmit (room for one received word); a disabled channel
    /// counts only when not both are needed.
    fn chan_ready(&self, n: usize, c: usize, both: bool) -> bool {
        if !self.chan_enabled(n, c) {
            return !both;
        }
        let q = self.sport[n].ch[c].q.len();
        if self.sport_tx(n) {
            q > 0
        } else {
            q < 2
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sport_deliver(&mut self, n: usize, f: u64, link: &mut dyn CoreLink) {
        let t = self.sport[n].timing.unwrap();
        let at = t.at(f, 0);
        let ns = self.sport[n].tx_slots.max(1);
        let slot_bits = slot_bits_of(t.frame_bits as usize, ns as usize) as u32;
        for c in 0..2 {
            if !self.sport[n].tx_active[c] {
                continue;
            }
            let bits = self.sport[n].tx_bits[0][c].clone();
            let s = if c == 0 { sig::SP_DA } else { sig::SP_DB } + n as u16;
            self.asrc_from_sport(s, at, &bits);
            self.drive_pins((n, s), (at, &bits, slot_bits), link);
        }
        self.sport[n].tx_active = [false; 2];
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Hand the frame of SPORT `n` (start, wire bits, bits per slot) to the peer of every DAI pin whose
    /// buffer signal `s` drives, as that peer takes it.
    fn drive_pins(
        &mut self,
        (n, s): (usize, u16),
        (at, bits, slot_bits): (Ps, &[bool], u32),
        link: &mut dyn CoreLink,
    ) {
        for pin in 1..=20u8 {
            if self.sru_pin_source(Port::Dai, pin as u16) != Some(s) {
                continue;
            }
            let Some((at, bits)) = self.as_taken((n, pin), at, bits) else {
                continue;
            };
            if let Some(p) = link.audio_peer(pin) {
                p.tx(pin, &bits_to_frame(&bits, at, slot_bits));
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sport_fetch_rx(&mut self, n: usize, f: u64, link: &mut dyn CoreLink) {
        let t = self.sport[n].timing.unwrap();
        let fb = t.frame_bits as usize;
        // move frame f into slot 0, fetch f + 1 (words may spill past the frame end)
        for c in 0..2 {
            let sp = &self.sport[n];
            let kept =
                sp.rx_frame != u64::MAX && sp.rx_frame + 1 == f && sp.rx_bits[1][c].len() == fb;
            let cur = if kept {
                std::mem::take(&mut self.sport[n].rx_bits[1][c])
            } else {
                let at = t.at(f, 0);
                self.sport_rx_source(RxFrame { n, c, at, fb }, link)
            };
            let at = t.at(f + 1, 0);
            let next = self.sport_rx_source(RxFrame { n, c, at, fb }, link);
            self.sport[n].rx_bits[0][c] = cur;
            self.sport[n].rx_bits[1][c] = next;
        }
        self.sport[n].rx_frame = f;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The signal channel `c` of SPORT `n` receives; SPL loopback pairs SPORT 2k / 2k+1 (HWR
    /// 11-60).
    fn sport_data_source(&self, n: usize, c: usize, s: u16) -> u16 {
        if self.sv(n, SPMCTL) & SPL != 0 {
            return if c == 0 { sig::SP_DA } else { sig::SP_DB } + (n ^ 1) as u16;
        }
        s
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Wire bits of a receive frame on channel `r.c`'s data input.
    fn sport_rx_source(&mut self, r: RxFrame, link: &mut dyn CoreLink) -> Vec<bool> {
        let d = if r.c == 0 { dest::SP_DA } else { dest::SP_DB } + r.n as u16;
        let s = self.sport_data_source(r.n, r.c, self.sru_dest_source(d));
        let traced = if (sig::DAI_PB1..sig::DAI_PB1 + 20).contains(&s) {
            let pin = s - sig::DAI_PB1 + 1;
            self.sru_pin_source(Port::Dai, pin).unwrap_or(s)
        } else {
            s
        };
        if traced == sig::DIR_DAT {
            return self.dir_output_bits(r.at, r.fb, link);
        }
        if (sig::SRC_DAT_OP..sig::SRC_DAT_OP + 4).contains(&traced) {
            let k = (traced - sig::SRC_DAT_OP) as usize;
            return self.asrc_output_bits(k, (r.at, r.fb), link);
        }
        if (sig::DAI_PB1..sig::DAI_PB1 + 20).contains(&traced) {
            return self.pin_rx_bits(r, (traced - sig::DAI_PB1 + 1) as u8, link);
        }
        // internal sources (SP_DA..SP_DB + 8): a placeholder, filled lazily from the source
        // SPORT at word end
        vec![traced == sig::HIGH; r.fb]
    }

    // TRLC-LINKS: REQ-SIM-008
    /// What SPORT `r.n` reads on DAI pin `pin` in a frame.
    fn pin_rx_bits(&mut self, r: RxFrame, pin: u8, link: &mut dyn CoreLink) -> Vec<bool> {
        let step = self.step(r.n, pin);
        if step.plain() {
            return self.device_bits(r, pin, link);
        }
        let frame = self.bits_long(r.n, u32::try_from(r.fb).unwrap_or(u32::MAX));
        let at = r.at.saturating_sub(self.bits_long(r.n, step.skew));
        let before = self.device_bits_seen(at.saturating_sub(frame), pin, r.fb);
        let now = self.device_bits(RxFrame { at, ..r }, pin, link);
        let after = if step.needs_next() {
            let at = at + frame;
            self.device_bits(RxFrame { at, ..r }, pin, link)
        } else {
            Vec::new()
        };
        step.read(r.at, [&before.unwrap_or_default(), &now, &after])
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The bits of the frame at `at` that the device on DAI pin `pin` was already asked for. Two sums of
    /// periods for the same frame may differ by the rounding.
    fn device_bits_seen(&self, at: Ps, pin: u8, fb: usize) -> Option<Vec<bool>> {
        let seen =
            |e: &&(u8, Ps, Vec<bool>)| e.0 == pin && e.1.abs_diff(at) <= 4 && e.2.len() == fb;
        Some(self.audio.rx_cache.iter().find(seen)?.2.clone())
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A frame from the device on DAI pin `pin` (one device frame feeds several SPORTs through the
    /// cache), or the pin's level.
    fn device_bits(&mut self, r: RxFrame, pin: u8, link: &mut dyn CoreLink) -> Vec<bool> {
        let (at, fb) = (r.at, r.fb);
        if let Some(bits) = self.device_bits_seen(at, pin, fb) {
            return bits;
        }
        let slot_bits = slot_bits_of(fb, self.nslots(r.n).max(1) as usize);
        let nslot = fb.div_ceil(slot_bits);
        let req = FrameReq {
            at,
            slots: nslot,
            slot_bits: slot_bits as u8,
        };
        let bits = match link.audio_peer(pin) {
            Some(p) => frame_to_bits(&p.rx(pin, req), fb, slot_bits),
            None => vec![self.pin(Port::Dai, pin); fb],
        };
        self.audio.rx_cache.retain(|e| e.1 + 1_000_000_000 > at);
        self.audio.rx_cache.push((pin, at, bits.clone()));
        bits
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Bits of channel c of SPORT m's transmit stream in the frame that starts at `at`.
    pub(crate) fn sport_tx_bits_pub(&self, m: usize, c: usize, at: Ps) -> Option<Vec<bool>> {
        self.sport_tx_bits_at(m, c, at).cloned()
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    fn sport_tx_bits_at(&self, m: usize, c: usize, at: Ps) -> Option<&Vec<bool>> {
        let t = self.sport[m].timing?;
        let f = self.sport[m].tx_frame;
        if t.at(f, 0) == at {
            Some(&self.sport[m].tx_bits[0][c])
        } else if t.at(f + 1, 0) == at {
            Some(&self.sport[m].tx_bits[1][c])
        } else {
            None
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// The I2S-like modes start each channel with the selected half (L_FIRST, table 11-5):
    /// until then the channel skips slots. Canonical slot 0 = left; I2S/packed: L_FIRST = 1
    /// left first, 0 right first; left-justified: L_FIRST = 0 left first. Whether slot `sl`
    /// is still skipped (else the channel has started).
    fn waits_for_first(&mut self, sl: Slot) -> bool {
        let (n, c, s) = (sl.n, sl.c, sl.s);
        let mode = self.sport[n].mode;
        if !matches!(mode, Mode::I2s | Mode::Lj | Mode::Packed) || self.sport[n].ch[c].started {
            return false;
        }
        let per = (self.nslots(n) / 2).max(1);
        let lfirst = self.sv(n, SPCTL) & LFS != 0;
        let want_left = if mode == Mode::Lj { !lfirst } else { lfirst };
        let wrong_half = (s / per == 0) != want_left;
        if wrong_half || (mode == Mode::Packed && !s.is_multiple_of(per)) {
            return true;
        }
        self.sport[n].ch[c].started = true;
        false
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sport_slot_start(&mut self, n: usize, s: u32, link: &mut dyn CoreLink) {
        if !self.sport_tx(n) || !self.slot_active(n, s) {
            return;
        }
        for c in 0..2 {
            let sl = Slot { n, c, s };
            if self.chan_enabled(n, c) && !self.waits_for_first(sl) {
                self.slot_transmit(sl, link);
            }
        }
        self.sport_irq(n, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Load channel `sl.c`'s next word into the frame at slot `sl.s` (companded on the
    /// A channel of the even SPORTs).
    fn slot_transmit(&mut self, sl: Slot, link: &mut dyn CoreLink) {
        let w = self.sport_tx_word(sl.n, sl.c, link);
        let w = if sl.c == 0 && sl.n.is_multiple_of(2) && self.slot_compand(sl.n, sl.s) {
            self.compress(sl.n, w)
        } else {
            w
        };
        self.sport_place_bits(sl, w);
        self.sport[sl.n].tx_active[sl.c] = true;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Compression of the right-justified 16-bit (µ-law 14, A-law 13) value, G.711.
    fn compress(&self, n: usize, w: u32) -> u32 {
        let lin = (w as u16) as i16;
        (if (self.sv(n, SPCTL) >> 1) & 3 == 3 {
            crate::g711::alaw_encode(lin)
        } else {
            crate::g711::ulaw_encode(lin)
        }) as u32
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Takes the next transmit word (16-bit halves with PACK); underflow repeats the last word.
    fn sport_tx_word(&mut self, n: usize, c: usize, link: &mut dyn CoreLink) -> u32 {
        let pack = self.sv(n, SPCTL) & PACK != 0;
        if pack {
            if let Some(hi) = self.sport[n].ch[c].pack_hi.take() {
                return hi;
            }
        }
        let w = match self.next_tx_word(n, c) {
            Some(w) => w,
            None => {
                // underflow: the previous value is transmitted, DERR (HWR 11-47)
                self.sport_derr(n, c, link);
                self.sport[n].ch[c].last_tx
            }
        };
        self.sport[n].ch[c].last_tx = w;
        self.sport_dma_fill(n, c, link);
        if pack {
            self.sport[n].ch[c].pack_hi = Some(w >> 16);
            return w & 0xFFFF;
        }
        w
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The next queued transmit word into the shifter; None when the only queued word is a
    /// DMA word still on the bus (underflow, HWR 11-47, 3-38) or none is queued.
    fn next_tx_word(&mut self, n: usize, c: usize) -> Option<u32> {
        let x = &self.sport[n].ch[c];
        if x.q.len() == 1 && x.fill_ready > self.now {
            self.arb.stats.sport_tx_late += 1;
            return None;
        }
        let x = &mut self.sport[n].ch[c];
        let w = x.q.pop_front()?;
        x.shifting = true;
        if x.etd_armed && x.q.is_empty() {
            x.last_word_out = true;
        }
        Some(w)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Whether the SPORT shifts LSB first (standard and multichannel modes with LSBF).
    fn lsb_first(&self, n: usize) -> bool {
        let lsbf_mode = matches!(self.sport[n].mode, Mode::Std | Mode::Tdm | Mode::Packed);
        lsbf_mode && self.sv(n, SPCTL) & LSBF != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sport_place_bits(&mut self, sl: Slot, w: u32) {
        let (n, c) = (sl.n, sl.c);
        let fb = self.sport[n].timing.unwrap().frame_bits as usize;
        let off = self.slot_data_off(n, sl.s) as usize;
        let wl = self.wlen(n) as usize;
        let lsbf = self.lsb_first(n);
        let st = &mut self.sport[n];
        for i in 0..wl {
            let sh = if lsbf { i } else { wl - 1 - i };
            let bit = w >> sh & 1 != 0;
            let p = off + i;
            if p < fb {
                st.tx_bits[0][c][p] = bit;
            } else if p < 2 * fb {
                st.tx_bits[1][c][p - fb] = bit;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sport_word_end(&mut self, n: usize, (f, s): (u64, u32), link: &mut dyn CoreLink) {
        let tx = self.sport_tx(n);
        let active = self.slot_active(n, s);
        for c in 0..2 {
            if !self.chan_enabled(n, c) {
                continue;
            }
            if tx {
                self.tx_word_done(n, c, link);
            } else if active {
                self.rx_word_end(Slot { n, c, s }, f, link);
            }
        }
        self.sport_irq(n, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A transmit word was shifted out: refill, and ETDINTEN's interrupt after the last bit
    /// of the last word (table A-85).
    fn tx_word_done(&mut self, n: usize, c: usize, link: &mut dyn CoreLink) {
        let x = &self.sport[n].ch[c];
        if x.pack_hi.is_some() || !x.shifting {
            return;
        }
        self.sport[n].ch[c].shifting = false;
        self.sport_dma_fill(n, c, link);
        let ch = &mut self.sport[n].ch[c];
        if ch.last_word_out && ch.etd_pending {
            ch.last_word_out = false;
            ch.etd_pending = false;
            ch.etd_armed = false;
            self.irq_pulse(src::sport(n), link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The end of a received word of an active slot.
    fn rx_word_end(&mut self, sl: Slot, f: u64, link: &mut dyn CoreLink) {
        if self.waits_for_first(sl) {
            return;
        }
        if self.sport[sl.n].rx_frame != f {
            self.sport_fetch_rx(sl.n, f, link);
        }
        let w = self.sport_extract(sl, f);
        self.sport_rx_word(sl, w, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The wire bits of frames `f` and `f + 1` channel `c` of SPORT `n` receives: internal
    /// sources are read from the transmitting SPORT now.
    fn rx_frame_bits(&self, sl: Slot, f: u64) -> (Vec<bool>, Vec<bool>) {
        let (n, c) = (sl.n, sl.c);
        let t = self.sport[n].timing.unwrap();
        let fb = t.frame_bits as usize;
        let d = if c == 0 { dest::SP_DA } else { dest::SP_DB } + n as u16;
        let src = self.sport_data_source(n, c, self.sru_trace(d));
        if (sig::SP_DA..sig::SP_DB + 8).contains(&src) {
            let (m, mc) = if src < sig::SP_DB {
                ((src - sig::SP_DA) as usize, 0)
            } else {
                ((src - sig::SP_DB) as usize, 1)
            };
            let bits = |at| {
                self.sport_tx_bits_at(m, mc, at)
                    .cloned()
                    .unwrap_or_else(|| vec![false; fb])
            };
            return (bits(t.at(f, 0)), bits(t.at(f + 1, 0)));
        }
        if self.sport[n].rx_frame == f {
            let b = &self.sport[n].rx_bits;
            return (b[0][c].clone(), b[1][c].clone());
        }
        (vec![false; fb], vec![false; fb])
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Received word of slot `sl.s` from the wire bits.
    fn sport_extract(&mut self, sl: Slot, f: u64) -> u32 {
        let fb = self.sport[sl.n].timing.unwrap().frame_bits as usize;
        let off = self.slot_data_off(sl.n, sl.s) as usize;
        let wl = self.wlen(sl.n) as usize;
        let (b0, b1) = self.rx_frame_bits(sl, f);
        let lsbf = self.lsb_first(sl.n);
        let mut w = 0u32;
        for i in 0..wl {
            let p = off + i;
            let bit = if p < fb { b0.get(p) } else { b1.get(p - fb) }
                .copied()
                .unwrap_or(false) as u32;
            w |= bit << if lsbf { i } else { wl - 1 - i };
        }
        w
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A received word as stored: expanded (A channel of the odd SPORTs) or sign-extended
    /// (DTYPE bit 0, all modes except companding).
    fn rx_value(&self, sl: Slot, w: u32) -> u32 {
        let ctl = self.sv(sl.n, SPCTL);
        let wl = self.wlen(sl.n);
        if sl.c == 0 && sl.n % 2 == 1 && self.slot_compand(sl.n, sl.s) {
            let lin = if (ctl >> 1) & 3 == 3 {
                crate::g711::alaw_decode(w as u8)
            } else {
                crate::g711::ulaw_decode(w as u8)
            };
            return lin as i32 as u32;
        }
        if ctl & (1 << 1) != 0 && wl < 32 {
            return ((w << (32 - wl)) as i32 >> (32 - wl)) as u32;
        }
        w
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sport_rx_word(&mut self, sl: Slot, w: u32, link: &mut dyn CoreLink) {
        let (n, c) = (sl.n, sl.c);
        let mut v = self.rx_value(sl, w);
        if self.sv(n, SPCTL) & PACK != 0 {
            match self.sport[n].ch[c].pack_lo.take() {
                None => {
                    self.sport[n].ch[c].pack_lo = Some(v & 0xFFFF);
                    return;
                }
                Some(lo) => v = (v << 16) | lo,
            }
        }
        let ch = &mut self.sport[n].ch[c];
        if ch.q.len() >= 2 {
            // the third word overwrites the second (HWR 11-45)
            ch.q[1] = v;
            self.sport_derr(n, c, link);
        } else {
            ch.q.push_back(v);
        }
        self.sport_dma_drain(n, c, link);
    }

    // ---- DMA ----

    // TRLC-LINKS: REQ-SIM-008
    fn sdma_enabled(&self, n: usize, c: usize) -> bool {
        self.sv(n, SPCTL) & if c == 0 { SDEN_A } else { SDEN_B } != 0
    }
    // TRLC-LINKS: REQ-SIM-008
    fn schen(&self, n: usize, c: usize) -> bool {
        self.sv(n, SPCTL) & if c == 0 { SCHEN_A } else { SCHEN_B } != 0
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sport_dma_fill(&mut self, n: usize, c: usize, link: &mut dyn CoreLink) {
        let ch = self.sport[n].ch[c].dma;
        let cap = if self.sport[n].ch[c].shifting { 1 } else { 2 };
        while self.sport[n].ch[c].q.len() < cap && self.dma[ch].active {
            let (w, fl) = self.dma_get(ch, link);
            self.sport[n].ch[c].q.push_back(w);
            self.sport[n].ch[c].fill_ready = self.dma[ch].ready_at;
            self.sport_dma_flags((n, c), fl, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sport_dma_drain(&mut self, n: usize, c: usize, link: &mut dyn CoreLink) {
        let ch = self.sport[n].ch[c].dma;
        while !self.sport[n].ch[c].q.is_empty() && self.dma[ch].active {
            let w = self.sport[n].ch[c].q.pop_front().unwrap();
            // both FIFO words still waiting for the bus: this word overflows (HWR 11-41,
            // arbitration HWR 3-38)
            let rr = self.sport[n].ch[c].rx_ready;
            if rr[0] > self.now && rr[1] > self.now {
                self.arb.stats.sport_rx_late += 1;
                self.sport_derr(n, c, link);
            }
            let fl = self.dma_put(ch, w, link);
            let x = &mut self.sport[n].ch[c];
            x.rx_ready = [x.rx_ready[1], self.dma[ch].ready_at];
            self.sport_dma_flags((n, c), fl, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sport_dma_flags(&mut self, (n, c): (usize, usize), fl: u32, link: &mut dyn CoreLink) {
        if fl & dma::BLOCK_DONE == 0 {
            return;
        }
        let ch = self.sport[n].ch[c].dma;
        // chain insertion mode (SDEN = 0, SCHEN = 1): the block ends without a TCB load
        if fl & dma::CHAIN_NEXT != 0 && !self.sdma_enabled(n, c) {
            self.dma[ch].active = false;
        }
        if fl & dma::IRQ == 0 {
            return;
        }
        self.block_irq((n, c), fl, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The interrupt of a finished DMA block; with ETDINTEN after the last block, not before
    /// its last word has been shifted out.
    fn block_irq(&mut self, (n, c): (usize, usize), fl: u32, link: &mut dyn CoreLink) {
        let etd = self.sv(n, SPCTLN) & ETDINTEN != 0 && self.sport_tx(n);
        if !etd || fl & dma::ALL_DONE == 0 {
            self.irq_pulse(src::sport(n), link);
            return;
        }
        let x = &mut self.sport[n].ch[c];
        x.etd_pending = true;
        x.etd_armed = true;
        if x.q.is_empty() && !x.shifting {
            x.etd_pending = false;
            self.irq_pulse(src::sport(n), link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sport_dma_start(&mut self, n: usize, c: usize, link: &mut dyn CoreLink) {
        let ch = self.sport[n].ch[c].dma;
        if self.dma[ch].active {
            return;
        }
        if self.schen(n, c) {
            if !self.dma_load_tcb(ch, link) {
                return; // waits for a chain pointer
            }
            self.dma[ch].chen = true;
        } else {
            self.dma[ch].chen = false;
            self.dma[ch].active = true;
        }
        if self.sport_tx(n) {
            // the transmit buffer fills as soon as the DMA runs (HWR 11-48)
            self.sport_dma_fill(n, c, link);
        }
    }

    // ---- status, errors, interrupts ----

    // TRLC-LINKS: REQ-SIM-008
    fn sport_derr(&mut self, n: usize, c: usize, link: &mut dyn CoreLink) {
        self.sport[n].ch[c].derr = true;
        if self.sv(n, ERRCTL) & (DERRA_EN << c) != 0 {
            self.sport_err(n, DERRA_STAT << c, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sport_err(&mut self, n: usize, bit: u32, link: &mut dyn CoreLink) {
        let v = self.sv(n, ERRCTL) | bit;
        self.sset(n, ERRCTL, v);
        self.sperr_update(link);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sperr_update(&mut self, link: &mut dyn CoreLink) {
        // SPERRSTAT: bits 2n/2n+1 DERRA/B, bit 16+n FSERR (fig. A-100)
        let mut st = 0u32;
        for n in 0..8 {
            let e = self.sv(n, ERRCTL);
            st |= ((e >> 4) & 3) << (2 * n);
            st |= ((e >> 6) & 1) << (16 + n);
        }
        let i = self.sperrstat;
        self.r.set(i, st);
        link.sperri(st != 0);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Core buffer service request: transmit buffer not full / receive buffer not empty, only
    /// without DMA (HWR 11-51); the SPORT's level request shares the selection code with its
    /// DMA pulses.
    fn sport_irq(&mut self, n: usize, link: &mut dyn CoreLink) {
        let l = (0..2).any(|c| self.core_service(n, c));
        self.irq_level(src::sport(n), l, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Channel `c` requests core service.
    fn core_service(&self, n: usize, c: usize) -> bool {
        if !self.chan_enabled(n, c) || self.sdma_enabled(n, c) {
            return false;
        }
        let x = &self.sport[n].ch[c];
        let cnt = x.q.len() + x.shifting as usize;
        if self.sport_tx(n) {
            cnt < 2
        } else {
            !x.q.is_empty()
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Pin buffer enables (table 11-3): clock and FS only as master, data as transmitter.
    fn sport_pben(&mut self, n: usize, link: &mut dyn CoreLink) {
        let ctl = self.sv(n, SPCTL);
        let mode = self.sport_mode(n);
        let on = mode != Mode::Off;
        let i2s = matches!(mode, Mode::I2s | Mode::Lj | Mode::Packed);
        let mclk = on && ctl & ICLK != 0;
        let fs = if i2s { ctl & ICLK != 0 } else { ctl & IFS != 0 };
        let tx_on = on && ctl & SPTRAN != 0;
        let (a, b) = self.data_pben(n, tx_on);
        let k = n as u16;
        self.sru_set(sig::SP_CLK_PBEN + k, mclk, link);
        self.sru_set(sig::SP_FS_PBEN + k, on && fs, link);
        self.sru_set(sig::SP_DA_PBEN + k, a, link);
        self.sru_set(sig::SP_DB_PBEN + k, b, link);
        let tdv = tx_on && matches!(mode, Mode::Tdm | Mode::Packed);
        self.sru_set(sig::SP_TDV_PBEN + k, tdv, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The data pin buffer enables of an enabled transmitter's channels.
    fn data_pben(&self, n: usize, tx_on: bool) -> (bool, bool) {
        let ctl = self.sv(n, SPCTL);
        let m = self.sv(n, SPMCTL);
        let a = ctl & SPEN_A != 0 || m & MCEA != 0;
        let b = ctl & SPEN_B != 0 || m & MCEB != 0;
        (tx_on && a, tx_on && b)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn dxs(&self, n: usize, c: usize) -> u32 {
        let x = &self.sport[n].ch[c];
        let cnt = x.q.len()
            + if self.sport_tx(n) {
                x.shifting as usize
            } else {
                0
            };
        match cnt {
            0 => 0,
            1 => 2,
            _ => 3,
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// True if a core access to `addr` would hang (full transmit / empty receive buffer
    /// without BHD, HWR 11-41). The core then waits and retries.
    pub fn iop_stall(&self, addr: u32, write: bool) -> bool {
        let Some(i) = self.r.lookup(addr) else {
            return false;
        };
        let r = &self.r.regs[i];
        match r.blk {
            Blk::Twi => self.twi_stall(r.id),
            Blk::Idp => self.idp_stall(r.id),
            Blk::Lp => self.lp_stall(r.unit as usize, r.id),
            Blk::Sport => self.sport_stall((r.unit as usize, r.id), write),
            _ => false,
        }
    }

    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
    /// A SPORT buffer access that would hang.
    fn sport_stall(&self, (n, id): (usize, u16), write: bool) -> bool {
        if n >= 8 || self.sv(n, SPCTL) & BHD != 0 {
            return false;
        }
        let running = self.sport[n].timing.is_some();
        match id {
            // only an active transmitter ever drains its buffer (HWR 11-40)
            TXA | TXB if write => self.dxs(n, (id - TXA) as usize) == 3 && running,
            RXA | RXB if !write => self.sport[n].ch[(id - RXA) as usize].q.is_empty() && running,
            _ => false,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn sport_read(&mut self, i: usize, link: &mut dyn CoreLink) -> Option<u32> {
        let n = self.r.regs[i].unit as usize;
        let id = self.r.regs[i].id;
        match id {
            SPCTL => {
                let mut v = self.r.v(i) & !STATUS;
                v |= self.dxs(n, 0) << 30 | (self.sport[n].ch[0].derr as u32) << 29;
                v |= self.dxs(n, 1) << 27 | (self.sport[n].ch[1].derr as u32) << 26;
                Some(v)
            }
            SPMCTL => Some(self.spmctl_read(i, n)),
            RXA | RXB => {
                let c = (id - RXA) as usize;
                let x = &mut self.sport[n].ch[c];
                // empty with BHD: previously read data (table A-84)
                let v = x.q.pop_front().unwrap_or(x.last_tx);
                x.last_tx = v;
                self.sport_irq(n, link);
                Some(v)
            }
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// SPMCTL with the current channel (CHNL) and the DMA status of this SPORT and its pair.
    fn spmctl_read(&self, i: usize, n: usize) -> u32 {
        let mut v = self.r.v(i) & 0x0080_1FFF;
        let (_, k) = self.sport[n].cur;
        let per = ((self.r.v(i) >> 5) & 0x7F) + 1;
        v |= ((k / 2) % per) << 16; // CHNL
        for (m, sh) in [(n, 24u32), (n ^ 1, 26)] {
            for c in 0..2 {
                v |= self.dma_status_bits(self.sport[m].ch[c].dma, sh + c as u32);
            }
        }
        v
    }

    // TRLC-LINKS: REQ-SIM-008
    /// DMA channel `ch` active (at bit `bit`) and busy (at bit `bit + 4`).
    fn dma_status_bits(&self, ch: usize, bit: u32) -> u32 {
        let active = u32::from(self.dma[ch].active) << bit;
        let busy = u32::from(self.now < self.dma[ch].busy_until) << (bit + 4);
        active | busy
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn sport_write(&mut self, i: usize, v: u32, link: &mut dyn CoreLink) -> bool {
        let n = self.r.regs[i].unit as usize;
        let id = self.r.regs[i].id;
        let old = self.r.v(i);
        match id {
            SPCTL | SPMCTL | DIV | SPCTLN => {
                self.r.store(i, v);
                self.control_written(n, (old, id), link);
            }
            TXA | TXB => self.tx_buffer_write((n, i), v, link),
            CPA | CPB => self.chain_pointer_write((n, i), v, link),
            ERRCTL => self.errctl_write((n, i), v, link),
            _ => return false,
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A control register written (`old`: its previous value).
    fn control_written(&mut self, n: usize, (old, id): (u32, u16), link: &mut dyn CoreLink) {
        if id == SPCTL || id == SPMCTL {
            self.sport_ctl_changed(n, (old, id), link);
        } else if id == DIV && self.sport[n].mode != Mode::Off {
            self.sport_restart(n, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A core write to a transmit buffer; full with BHD: overwrite the data not yet
    /// transmitted (table A-84).
    fn tx_buffer_write(&mut self, (n, i): (usize, usize), v: u32, link: &mut dyn CoreLink) {
        let c = (self.r.regs[i].id - TXA) as usize;
        let x = &mut self.sport[n].ch[c];
        let cnt = x.q.len() + x.shifting as usize;
        if cnt < 2 {
            x.q.push_back(v);
        } else if let Some(last) = x.q.back_mut() {
            *last = v;
        }
        x.fill_ready = 0;
        self.r.set(i, v);
        self.sport_irq(n, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Writing a chain pointer starts a chain when SDEN and SCHEN are set (address field:
    /// bits 28-20 and 18-0, table 3-12).
    fn chain_pointer_write(&mut self, (n, i): (usize, usize), v: u32, link: &mut dyn CoreLink) {
        self.r.store(i, v);
        let c = usize::from(self.r.regs[i].id == CPB);
        let ch = self.sport[n].ch[c].dma;
        let armed = self.sdma_enabled(n, c) && self.schen(n, c);
        if armed && !self.dma[ch].active && self.r.v(i) & 0x1FF7_FFFF != 0 {
            self.sport_dma_start(n, c, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// SPERRCTL: RW1C of a status bit also clears SPEN/MCE and DERR (HWR 11-55).
    fn errctl_write(&mut self, (n, i): (usize, usize), v: u32, link: &mut dyn CoreLink) {
        let w1 = v & 0x70;
        self.r.store(i, v);
        if w1 != 0 {
            self.clear_on_error(n, w1, link);
        }
        self.sperr_update(link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The channels whose error status bits `w1` cleared are disabled and flushed.
    fn clear_on_error(&mut self, n: usize, w1: u32, link: &mut dyn CoreLink) {
        let (oc, om) = (self.sv(n, SPCTL), self.sv(n, SPMCTL));
        let (mut ctl, mut m) = (oc, om);
        for (c, (spen, mce)) in CHAN_ENABLES.into_iter().enumerate() {
            if w1 & (DERRA_STAT << c) == 0 && w1 & FSERR_STAT == 0 {
                continue;
            }
            ctl &= !spen;
            m &= !mce;
            self.sport[n].ch[c].flush();
        }
        self.sset(n, SPCTL, ctl);
        self.sset(n, SPMCTL, m);
        if oc != ctl || om != m {
            self.sport_ctl_changed(n, (oc, SPCTL), link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn sport_ctl_changed(&mut self, n: usize, (old, id): (u32, u16), link: &mut dyn CoreLink) {
        let ctl = self.sv(n, SPCTL);
        self.check_spen_mce(n);
        self.flush_disabled(n, (old, id));
        if id == SPCTL {
            for c in 0..2 {
                self.dma_enable_changed((n, c), old, link);
            }
        }
        let mode = self.sport_mode(n);
        let relevant = ICLK
            | IFS
            | OPMODE
            | LAFS
            | (0x1F << 4)
            | FSR
            | SPTRAN
            | LFS
            | SPEN_A
            | SPEN_B
            | PACK
            | DIFS;
        if id == SPMCTL || (old ^ ctl) & relevant != 0 || mode != self.sport[n].mode {
            self.sport_restart(n, link);
        }
        self.sport_pben(n, link);
        self.sport_irq(n, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// SPEN set together with MCE is reported (SPEN is reserved in multichannel mode, table
    /// 11-9).
    fn check_spen_mce(&mut self, n: usize) {
        let spen = self.sv(n, SPCTL) & (SPEN_A | SPEN_B) != 0;
        if spen && self.sv(n, SPMCTL) & (MCEA | MCEB) != 0 {
            self.info(format!(
                "{}: SPEN set together with MCE (SPEN is reserved in multichannel mode, table 11-9)",
                uname(n)
            ));
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Disabling a channel flushes its buffers and clears DERR (table A-84, A-86); `old` is
    /// the previous value of register `id` (SPCTL or SPMCTL).
    fn flush_disabled(&mut self, n: usize, (old, id): (u32, u16)) {
        let ctl = self.sv(n, SPCTL);
        let m = self.sv(n, SPMCTL);
        let (old_ctl, old_m) = if id == SPCTL { (old, m) } else { (ctl, old) };
        for (c, (spen, mce)) in CHAN_ENABLES.into_iter().enumerate() {
            let was = old_ctl & spen != 0 || old_m & mce != 0;
            let now = ctl & spen != 0 || m & mce != 0;
            if was && !now {
                self.sport[n].ch[c].flush();
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// SDEN set starts the channel's DMA; cleared without SCHEN stops it; cleared with SCHEN
    /// is chain insertion mode: the current block finishes, no TCB is loaded.
    fn dma_enable_changed(&mut self, (n, c): (usize, usize), old: u32, link: &mut dyn CoreLink) {
        let ctl = self.sv(n, SPCTL);
        let (sden, schen) = CHAN_DMA_BITS[c];
        let (on, was) = (ctl & sden != 0, old & sden != 0);
        if on && !was {
            self.sport_dma_start(n, c, link);
        } else if !on {
            let ch = self.sport[n].ch[c].dma;
            self.dma_disabled(ch, ctl & schen != 0, was);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// SDEN clear: a channel just disabled without SCHEN stops; with SCHEN (chain insertion)
    /// a running block finishes without loading a TCB.
    fn dma_disabled(&mut self, ch: usize, chain: bool, was: bool) {
        if !chain && was {
            self.dma[ch].active = false;
        }
        if chain && self.dma[ch].active {
            self.dma[ch].chen = false;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn sport_reset(&mut self) {
        for n in 0..8 {
            let s = &mut self.sport[n];
            s.mode = Mode::Off;
            s.timing = None;
            s.ev = None;
            s.warned_clock = false;
            s.skew = [0; 2];
            for c in 0..2 {
                let dma = s.ch[c].dma;
                s.ch[c] = Chan {
                    dma,
                    ..Default::default()
                };
            }
        }
        self.audio.rx_cache.clear();
        self.wires_reset();
    }
}

// TRLC-LINKS: REQ-SIM-008
fn bits_to_frame(bits: &[bool], at: Ps, slot_bits: u32) -> AudioFrame {
    let sb = slot_bits.clamp(1, 32) as usize;
    let slots = bits
        .chunks(sb)
        .map(|ch| {
            ch.iter()
                .enumerate()
                .fold(0u32, |w, (i, &b)| w | (b as u32) << (31 - i))
        })
        .collect();
    AudioFrame {
        at,
        slots,
        slot_bits: sb as u8,
    }
}

// TRLC-LINKS: REQ-SIM-008
fn frame_to_bits(f: &AudioFrame, fb: usize, slot_bits: usize) -> Vec<bool> {
    let mut v = vec![false; fb];
    for (k, b) in v.iter_mut().enumerate() {
        let (s, i) = (k / slot_bits, k % slot_bits);
        if let Some(w) = f.slots.get(s) {
            *b = w >> (31 - i) & 1 != 0;
        }
    }
    v
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
/// Frame-level helpers for tests and boards: wire bits of one word.
pub fn word_at(frame: &AudioFrame, bit: usize, len: usize) -> u32 {
    let sb = frame.slot_bits as usize;
    let mut w = 0u32;
    for i in 0..len {
        let k = bit + i;
        let b = frame
            .slots
            .get(k / sb)
            .map(|s| s >> (31 - k % sb) & 1)
            .unwrap_or(0);
        w = (w << 1) | b;
    }
    w
}
