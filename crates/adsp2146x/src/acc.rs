// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! FIR and IIR accelerators. HWR chapter 7, A-73..A-96, TCBs table 3-19/3-20.
//!
//! The accelerator in use is selected by PMCTL1.ACCSEL (00 FIR, 01 IIR, 10 FFT) and clocked
//! unless PMCTL1.ACCOFF (HWR A-12). Channels are processed in TDM order from the TCB chain
//! (CPFIR/CPIIR point at the last TCB word, FIRCTL2/IIRCTL2); after each channel window the
//! input and output index fields of the TCB in memory are written back (HWR 7-45, 7-69).
//!
//! FIR arithmetic (HWR 7-34..7-46): coefficients in memory order C[N-1]..C[0] are paired with
//! the delay line oldest-first; four MACs take every fourth tap (MAC k: taps k, k+4, ...), each
//! accumulating its products in tap order (the first product initializes the accumulator); the
//! result is ((MAC0 + MAC1) + (MAC2 + MAC3)) + partial sum, partial sum = 0 in the first
//! iteration and the previous iteration's result for soft filters above 1024 taps. Every
//! multiplication and addition is exact IEEE single precision rounded once with FIR_RND
//! (sf.rs). Fixed point (FIR_FXD): 32 x 32 products accumulated in 80 bits, written as three
//! words (LSW, MSW, 16-bit overflow). Decimation and interpolation per HWR 7-38.
//! IIR arithmetic (HWR 7-63): transposed direct form II, per biquad
//! y = A0 x + D2, D2' = (A1 x + B1 y) + D1, D1' = A2 x + B2 y, 32- or 40-bit floating point.
//! Timing in PCLK, per channel: FIR 49 + 4N + W(N/4 + 2), with a decimation ratio M also
//! 7(W - 1)(M - 1) (HWR 7-50); IIR 36 + 5BW (38 in 40-bit mode, HWR 7-74), 7 less for all
//! channels together, after a coefficient pass of 18 + 14B for an odd and 17 + 14B for an even
//! number of biquads (both corrected by the HWR's published errata, DOC-1709). The outputs
//! appear in memory at the end of that time.
//! The FFT accelerator is not modelled yet: its use is reported.
//!
//! Interrupts: ACC0I (DMA status) is one request per completion event, latched once in IRPTL:
//! at the end of each channel with FIR_CCINTR/IIR_CCINTR, and when all channels are done
//! (HWR 7-47 "This interrupt is generated at the end of each channel ... when all the channels
//! are complete"). The FIRDMASTAT/IIRDMASTAT bits stay sticky until read (ROC), but the request
//! is not held until that read. Observed in the simulator with the maker's DSP firmware (3.80),
//! which does not work with a held request; not in a public manual, not confirmed on hardware.
//! A request held until the read would come again after every RTI and starve all lower
//! priorities. ACC1I (MAC status) stays a level from the sticky MAC status: HWR 7-48 describes
//! it as generated continuously until a later iteration clears it. Neither is verified on a
//! unit.

use crate::arb::Work;
use crate::irq::src;
use crate::regs::{Blk, RO};
use crate::sf::{Flags, Fmt, Rnd, F32, F40};
use crate::{Adsp2146x, CoreLink, Ev};
use sim_core::sched::EventId;

// FIR register ids
const FCTL1: u16 = 0;
const FDMASTAT: u16 = 1;
const FMACSTAT: u16 = 2;
const FDBGCTL: u16 = 3;
const FDBGADDR: u16 = 4;
const FDBGWR: u16 = 5;
const FDBGRD: u16 = 6;
const FCTL2: u16 = 7;
const FII: u16 = 8;
const FIM: u16 = 9;
const FIC: u16 = 10;
const FIB: u16 = 11;
const FOI: u16 = 12;
const FOM: u16 = 13;
const FOC: u16 = 14;
const FOB: u16 = 15;
const FCI: u16 = 16;
const FCM: u16 = 17;
const FCC: u16 = 18;
const FCP: u16 = 19;
const NF: usize = 20;
// IIR register ids (offset 32)
const ICTL1: u16 = 32;
const IDMASTAT: u16 = 33;
const IMACSTAT: u16 = 34;
const ICTL2: u16 = 35;
const III: u16 = 36;
const IIM: u16 = 37;
const IIC: u16 = 38;
const IIB: u16 = 39;
const IOI: u16 = 40;
const IOM: u16 = 41;
const IOC: u16 = 42;
const IOB: u16 = 43;
const ICI: u16 = 44;
const ICM: u16 = 45;
const ICC: u16 = 46;
const ICP: u16 = 47;
const NI: usize = 16;

const EN: u32 = 1 << 0;
const DMAEN: u32 = 1 << 8;
const CAI: u32 = 1 << 9;
const IIR_SS: u32 = 1 << 10;
const CCINTR: u32 = 1 << 11;
const FIR_FXD: u32 = 1 << 12;
const FIR_TC: u32 = 1 << 13;
const IIR_40: u32 = 1 << 12;
const WDONE: u32 = 1 << 5;
const ACDONE: u32 = 1 << 6;

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
enum Unit {
    #[default]
    None,
    Fir,
    Iir,
}

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct AccState {
    fir: [usize; NF],
    iir: [usize; NI],
    running: Unit,
    ev: Option<EventId>,
    /// channel index within the TDM round, and the TCB address (CP field) of the next channel
    chan: u32,
    /// IIR: pass 0 loads coefficients/states, pass 1 processes data
    iir_pass: u8,
    /// IIR local memory per channel: coefficients A0, A1, B1, A2, B2 and states D2, D1 per biquad
    iir_coef: Vec<Vec<[u64; 5]>>,
    iir_state: Vec<Vec<[u64; 2]>>,
    /// TCB address of the channel being processed (its CP-relative last word)
    tcb_at: u32,
    /// pending outputs of the channel being processed (address, value)
    out: Vec<(u32, u32)>,
    mac_sticky: u32,
    mac_last: u32,
    dma_sticky: u32,
    fir_dbg_coef: Vec<u32>,
    fir_dbg_data: Vec<u32>,
}

/// A circular buffer [base, base + len) walked with a signed modify (DMA parameters from a
/// TCB: index and base 19 bits on the 0x80000 offset, count 16, modify 16-bit signed).
#[derive(Clone, Copy)]
struct Ring {
    base: u32,
    len: u32,
    step: i32,
}

impl Ring {
    // TRLC-LINKS: REQ-SIM-008
    fn from_tcb(b: u32, c: u32, m: u32) -> Ring {
        Ring {
            base: nw(b),
            len: c & 0xFFFF,
            step: (m & 0xFFFF) as i16 as i32,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Circular index advance.
    fn next(&self, i: u32) -> u32 {
        if self.len == 0 {
            return i.wrapping_add(self.step as u32);
        }
        let off = (i as i64 - self.base as i64 + self.step as i64).rem_euclid(self.len as i64);
        self.base + off as u32
    }
}

/// A linear walk over 32-bit (one word) or 40-bit (two words: low 32 bits, then the high 8)
/// values with modify `m`.
struct ValPtr {
    a: u32,
    m: i32,
    f40: bool,
}

// TRLC-LINKS: REQ-SIM-008
fn nw(a: u32) -> u32 {
    0x80000 | (a & 0x7FFFF)
}

const FIR_NAMES: [&str; NF] = [
    "FIRCTL1",
    "FIRDMASTAT",
    "FIRMACSTAT",
    "FIRDEBUGCTL",
    "FIRDBGADDR",
    "FIRDBGWRDATA",
    "FIRDBGRDDATA",
    "FIRCTL2",
    "IIFIR",
    "IMFIR",
    "ICFIR",
    "IBFIR",
    "OIFIR",
    "OMFIR",
    "OCFIR",
    "OBFIR",
    "CIFIR",
    "CMFIR",
    "CCFIR",
    "CPFIR",
];

const IIR_NAMES: [&str; NI] = [
    "IIRCTL1",
    "IIRDMASTAT",
    "IIRMACSTAT",
    "IIRCTL2",
    "IIIIR",
    "IMIIR",
    "ICIIR",
    "IBIIR",
    "OIIIR",
    "OMIIR",
    "OCIIR",
    "OBIIR",
    "CIIIR",
    "CMIIR",
    "CCIIR",
    "CPIIR",
];

/// TCB order, table 3-19: CP, CC, CM, CI, OB, OC, OM, OI, IB, IC, IM, II, FIRCTL2.
const FIR_TCB: [u16; 13] = [
    FCP, FCC, FCM, FCI, FOB, FOC, FOM, FOI, FIB, FIC, FIM, FII, FCTL2,
];
/// TCB order, table 3-20: CP, CC, CM, CI, OB, OC, OM, OI, IB, IC, IM, II, IIRCTL2.
const IIR_TCB: [u16; 13] = [
    ICP, ICC, ICM, ICI, IOB, IOC, IOM, IOI, IIB, IIC, IIM, III, ICTL2,
];

// TRLC-LINKS: REQ-SIM-008
/// DMA parameter widths, HWR tables 3-2..3-6: index and base 19 bits (on the 0x80000
/// offset), modify and count 16, chain pointer 20; control and status 32.
fn param_width(n: &str) -> u32 {
    if n.starts_with("FIR") || n.starts_with("IIR") {
        return 0xFFFF_FFFF;
    }
    match n.as_bytes()[1] {
        b'I' | b'B' => 0x7FFFF,
        b'M' | b'C' => 0xFFFF,
        b'P' => 0xFFFFF,
        _ => 0xFFFF_FFFF,
    }
}

/// FIR channel parameters from FIRCTL1 and the TCB's FIRCTL2.
pub(crate) struct FirCfg {
    /// taps
    n: u32,
    /// window size
    w: u32,
    dec: u32,
    interp: u32,
    fixed: bool,
    tc: bool,
    mode: Rnd,
}

impl FirCfg {
    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn new(ctl1: u32, ctl2: u32) -> FirCfg {
        let ratio = ((ctl2 >> 25) & 7) + 1;
        let src = ctl2 >> 29 & 1 != 0;
        let up = ctl2 >> 30 & 1 != 0;
        let (dec, interp) = match (src, up) {
            (true, false) => (ratio, 1),
            (true, true) => (1, ratio),
            _ => (1, 1),
        };
        FirCfg {
            n: (ctl2 & 0xFFF) + 1,
            w: (ctl2 >> 14) & 0x3FF,
            dec,
            interp,
            fixed: ctl1 & FIR_FXD != 0,
            tc: ctl1 & FIR_TC != 0,
            mode: Rnd::from_field(ctl1 >> 14),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// PCLK cycles of one channel (HWR 7-50).
    pub(crate) fn cycles(&self) -> u64 {
        let (n, w) = (self.n as u64, self.w as u64);
        let skipped = w.saturating_sub(1) * (self.dec as u64 - 1);
        49 + 4 * n + w * (n / 4 + 2) + 7 * skipped
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The inputs before the window that fill the delay line.
    fn old_inputs(&self) -> u32 {
        (self.n - 1).div_ceil(self.interp)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The inputs that the window adds.
    fn new_inputs(&self) -> u32 {
        if self.interp > 1 {
            self.w / self.interp
        } else {
            self.w * self.dec
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The time of one channel. The TCB, the coefficients and the delay line come at full speed at its
    /// start (HWR 7-42, 7-50); then one input is fetched while an output is computed (7-34).
    fn work(&self) -> Work {
        let words = FIR_TCB.len() + (self.n + self.old_inputs()) as usize;
        Work {
            cycles: self.cycles(),
            burst: (words, 49 + 4 * self.n as u64),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Stream position of the oldest tap of output `wi`.
    fn window_start(&self, wi: u32, base: i64) -> i64 {
        if self.interp > 1 {
            base + wi as i64
        } else {
            (wi * self.dec) as i64
        }
    }
}

// TRLC-LINKS: REQ-SIM-008
/// PCLK cycles of the coefficient pass of one IIR channel with `nb` biquads (HWR 7-74 as
/// corrected by DOC-1709). The correction names no 40-bit case: there every word is read twice.
pub(crate) fn iir_load_cycles(nb: u64, f40: bool) -> u64 {
    let words = if f40 { 2 } else { 1 };
    17 + nb % 2 + 14 * nb * words
}

/// The coefficients and input stream of one FIR window, from stream position `p0`.
struct FirWindow<'a> {
    stream: &'a [u32],
    coef: &'a [u32],
    p0: i64,
}

impl FirWindow<'_> {
    // TRLC-LINKS: REQ-SIM-008
    fn x(&self, j: u32) -> u32 {
        self.stream[(self.p0 + j as i64) as usize]
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Fixed point: 32 x 32 products (two's complement with `tc`) summed exactly.
    fn fixed_sum(&self, n: u32, tc: bool) -> i128 {
        let mut acc: i128 = 0;
        for j in 0..n {
            let (x, c) = (self.x(j), self.coef[j as usize]);
            acc += if tc {
                (x as i32 as i128) * (c as i32 as i128)
            } else {
                x as i128 * c as i128
            };
        }
        acc
    }
}

// TRLC-LINKS: REQ-SIM-008
/// 80-bit accumulator: overflow beyond 80 bits sets ARI (table A-47).
fn fixed_overflow(acc: i128, tc: bool) -> bool {
    let lim: i128 = 1 << 79;
    if tc {
        acc >= lim || acc < -lim
    } else {
        acc >= 1 << 80
    }
}

impl Adsp2146x {
    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn acc_init(&mut self) {
        for (k, n) in FIR_NAMES.iter().enumerate() {
            self.acc.fir[k] = self.acc_add_reg(n, k as u16);
        }
        for (k, n) in IIR_NAMES.iter().enumerate() {
            self.acc.iir[k] = self.acc_add_reg(n, ICTL1 + k as u16);
        }
        self.acc.fir_dbg_coef = vec![0; 1024];
        self.acc.fir_dbg_data = vec![0; 1024];
    }

    // TRLC-LINKS: REQ-SIM-008
    fn acc_add_reg(&mut self, n: &'static str, id: u16) -> usize {
        let addr = crate::appb::APPB.iter().find(|e| e.0 == n).unwrap().1;
        let fl = if matches!(id, FDMASTAT | FMACSTAT | FDBGRD | IDMASTAT | IMACSTAT) {
            RO
        } else {
            0
        };
        self.r
            .add((addr, n), (0, param_width(n), 0, fl), (Blk::Acc, id, 0))
    }

    // TRLC-LINKS: REQ-SIM-008
    fn fv(&self, id: u16) -> u32 {
        self.r.v(self.acc.fir[id as usize])
    }
    // TRLC-LINKS: REQ-SIM-008
    fn fset(&mut self, id: u16, v: u32) {
        let i = self.acc.fir[id as usize];
        self.r.set(i, v)
    }
    // TRLC-LINKS: REQ-SIM-008
    fn iv(&self, id: u16) -> u32 {
        self.r.v(self.acc.iir[(id - ICTL1) as usize])
    }
    // TRLC-LINKS: REQ-SIM-008
    fn iset(&mut self, id: u16, v: u32) {
        let i = self.acc.iir[(id - ICTL1) as usize];
        self.r.set(i, v)
    }
    // TRLC-LINKS: REQ-SIM-008
    fn acc_reg(&self, id: u16) -> usize {
        if id >= ICTL1 {
            self.acc.iir[(id - ICTL1) as usize]
        } else {
            self.acc.fir[id as usize]
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn acc_selected(&self) -> u32 {
        (self.pmctl1() >> crate::sys::off::ACCSEL_SHIFT) & 3
    }

    // TRLC-LINKS: REQ-SIM-008
    fn acc_irq(&mut self, link: &mut dyn CoreLink) {
        self.irq_level(src::ACC1, self.acc.mac_sticky != 0, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Reads a TCB of `n` words ending at the CP address; returns the words ascending.
    fn acc_tcb(&mut self, cp: u32, n: u32, link: &mut dyn CoreLink) -> Vec<u32> {
        let top = nw(cp);
        (0..n)
            .map(|k| self.mem_rd32(top - (n - 1 - k), link))
            .collect()
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Loads the TCB of the channel being processed into the registers `ids` (each keeps
    /// its width, HWR tables 3-2..3-5) and moves on to the next TCB; returns the words and
    /// this TCB's address.
    fn acc_load_tcb(&mut self, ids: &[u16; 13], link: &mut dyn CoreLink) -> (Vec<u32>, u32) {
        let t = self.acc_tcb(self.acc.tcb_at, 13, link);
        for (k, &id) in ids.iter().enumerate() {
            let i = self.acc_reg(id);
            let m = self.r.regs[i].wmask;
            self.r.set(i, t[k] & m);
        }
        let this_tcb = self.acc.tcb_at;
        self.acc.tcb_at = t[0] & 0x7FFFF;
        (t, this_tcb)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Writes back the updated input and output indices into the TCB (II at CP-1, OI at
    /// CP-5: table 3-19/3-20 order).
    fn acc_write_back(&mut self, this_tcb: u32, t: &[u32], (ii, oi): (u32, u32)) {
        let top = nw(this_tcb);
        self.acc
            .out
            .push((top - 1, ii & 0x7FFFF | (t[11] & !0x7FFFF)));
        self.acc
            .out
            .push((top - 5, oi & 0x7FFFF | (t[7] & !0x7FFFF)));
    }

    // TRLC-LINKS: REQ-SIM-008
    fn acc_rd_val(&mut self, p: &mut ValPtr, link: &mut dyn CoreLink) -> u64 {
        let lo = self.mem_rd32(nw(p.a), link) as u64;
        p.a = p.a.wrapping_add(p.m as u32);
        if p.f40 {
            let hi = (self.mem_rd32(nw(p.a), link) & 0xFF) as u64;
            p.a = p.a.wrapping_add(p.m as u32);
            lo | hi << 32
        } else {
            lo
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn acc_wr_val(&mut self, p: &mut ValPtr, v: u64, link: &mut dyn CoreLink) {
        self.mem_wr32(nw(p.a), v as u32, link);
        p.a = p.a.wrapping_add(p.m as u32);
        if p.f40 {
            self.mem_wr32(nw(p.a), (v >> 32) as u32 & 0xFF, link);
            p.a = p.a.wrapping_add(p.m as u32);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn acc_start(&mut self, unit: Unit, link: &mut dyn CoreLink) {
        let want = if unit == Unit::Fir { 0 } else { 1 };
        if self.acc_selected() != want || self.pmctl1() & crate::sys::off::ACC != 0 {
            self.unimpl(format!(
                "{} accelerator enabled while PMCTL1 selects ACCSEL={} / ACCOFF={}",
                if unit == Unit::Fir { "FIR" } else { "IIR" },
                self.acc_selected(),
                self.pmctl1() >> 16 & 1
            ));
            return;
        }
        self.acc.running = unit;
        self.acc.chan = 0;
        self.acc.iir_pass = 0;
        let cp = if unit == Unit::Fir {
            self.fv(FCP)
        } else {
            self.iv(ICP)
        };
        self.acc.tcb_at = cp & 0x7FFFF;
        if unit == Unit::Iir {
            let nch = ((self.iv(ICTL1) >> 1) & 0x1F) as usize + 1;
            self.acc.iir_coef = vec![Vec::new(); nch];
            self.acc.iir_state = vec![Vec::new(); nch];
        }
        self.acc_next(link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Processes the next channel now and schedules its completion.
    fn acc_next(&mut self, link: &mut dyn CoreLink) {
        self.arb_job_begin();
        let work = match self.acc.running {
            Unit::Fir => self.fir_channel(link),
            Unit::Iir => self.iir_channel(link),
            Unit::None => return,
        };
        let writes: Vec<u32> = self.acc.out.iter().map(|w| w.0).collect();
        let at = self.arb_job(work, &writes, link);
        self.acc.ev = Some(self.sched.at(at, Ev::Acc));
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn acc_event(&mut self, link: &mut dyn CoreLink) {
        self.acc.ev = None;
        let wait = self.arb_job_wait();
        if wait > 0 {
            self.acc.ev = Some(self.sched.at(self.now + wait, Ev::Acc));
            return;
        }
        // the channel's results reach memory
        for (a, v) in std::mem::take(&mut self.acc.out) {
            self.mem_wr32(a, v, link);
        }
        let unit = self.acc.running;
        let Some(ctl) = self.acc_ctl1(unit) else {
            return;
        };
        let nch = ((ctl >> 1) & 0x1F) + 1;
        let coef_pass = unit == Unit::Iir && self.acc.iir_pass == 0;
        if !coef_pass {
            self.acc_window_done(ctl, link);
        }
        self.acc.chan += 1;
        if self.acc.chan >= nch && self.acc_round_done(ctl, coef_pass, link) {
            return;
        }
        self.acc_irq(link);
        self.acc_next(link);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// FIRCTL1 or IIRCTL1 of the running unit.
    fn acc_ctl1(&self, unit: Unit) -> Option<u32> {
        match unit {
            Unit::Fir => Some(self.fv(FCTL1)),
            Unit::Iir => Some(self.iv(ICTL1)),
            Unit::None => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn acc_window_done(&mut self, ctl: u32, link: &mut dyn CoreLink) {
        self.acc.dma_sticky |= WDONE;
        if ctl & CCINTR != 0 {
            // window complete: one ACC0I request per channel (see the module notes)
            self.irq_pulse(src::ACC0, link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// All channels of the TDM round processed; true when the accelerator stops.
    fn acc_round_done(&mut self, ctl: u32, coef_pass: bool, link: &mut dyn CoreLink) -> bool {
        self.acc.chan = 0;
        if coef_pass {
            // coefficients of all channels loaded: loop back to the first channel (HWR 7-69)
            self.acc.iir_pass = 1;
            return false;
        }
        self.acc.dma_sticky |= ACDONE;
        if ctl & CCINTR == 0 {
            // all channels complete: one ACC0I request (with CCINTR the last channel's
            // request above covers it)
            self.irq_pulse(src::ACC0, link);
        }
        if ctl & CAI != 0 {
            return false;
        }
        self.acc.running = Unit::None;
        self.acc_irq(link);
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    fn mac_flags(&mut self, k: u32, m: Flags, a: Flags) {
        let b = (m.zero as u32)
            | (m.inf as u32) << 1
            | (m.invalid as u32) << 2
            | (a.zero as u32) << 3
            | (a.inf as u32) << 4
            | (a.invalid as u32) << 5;
        self.acc.mac_sticky |= b << (6 * k);
        self.acc.mac_last |= b << (6 * k);
    }

    // TRLC-LINKS: REQ-SIM-008
    /// One FIR channel; returns its processing time.
    fn fir_channel(&mut self, link: &mut dyn CoreLink) -> Work {
        let (t, this_tcb) = self.acc_load_tcb(&FIR_TCB, link);
        let mut f = FirCfg::new(self.fv(FCTL1), t[12]);
        if f.fixed && f.n > 1024 {
            self.unimpl("FIR fixed point with more than 1024 taps (not supported, HWR 7-44)");
        }
        if !f.w.is_multiple_of(f.interp) {
            self.unimpl(
                "FIR interpolation with a window that is no multiple of the ratio (HWR 7-41)",
            );
            f.w -= f.w % f.interp;
        }
        // coefficients (not circular)
        let coef = self.fir_coefs(&t, f.n, link);
        let (stream, wb_ii, base) = self.fir_input(&t, &f, link);
        let out = Ring::from_tcb(t[4], t[5], t[6]);
        let mut oi = nw(t[7]);
        self.acc.mac_last = 0;
        for wi in 0..f.w {
            let win = FirWindow {
                stream: &stream,
                coef: &coef,
                p0: f.window_start(wi, base),
            };
            let words = if f.fixed {
                self.fir_fixed_words(&win, &f)
            } else {
                vec![self.fir_float_sum(&win, &f) as u32]
            };
            for word in words {
                self.acc.out.push((oi, word));
                oi = out.next(oi);
            }
        }
        self.fir_more_passes(&t, &f);
        self.acc_write_back(this_tcb, &t, (wb_ii, oi));
        self.fset(FII, wb_ii);
        self.fset(FOI, oi);
        f.work()
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Above 1024 taps: each further pass fills its delay line and goes through the window again, reads
    /// the sums so far from the output buffer and writes the new ones there (HWR 7-33, fig. 7-5). Only
    /// the final sums are computed here; the words of the passes compete with the other requesters.
    fn fir_more_passes(&mut self, t: &[u32], f: &FirCfg) {
        let ring = Ring::from_tcb(t[8], t[9], t[10]);
        let sums = self.acc.out.clone();
        for _ in 1..f.n.div_ceil(1024) {
            let mut ii = nw(t[11]);
            for _ in 1..f.new_inputs() {
                self.arb.note_read(ii);
                ii = ring.next(ii);
            }
            for &(addr, _) in &sums {
                self.arb.note_read(addr);
            }
            self.acc.out.extend(&sums);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn fir_coefs(&mut self, t: &[u32], n: u32, link: &mut dyn CoreLink) -> Vec<u32> {
        let mut ci = t[3];
        let cm = (t[2] & 0xFFFF) as i16 as i32;
        (0..n)
            .map(|_| {
                let c = self.mem_rd32(nw(ci), link);
                ci = ci.wrapping_add(cm as u32);
                c
            })
            .collect()
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The input samples, circular in [IB, IB + IC) (upsampled for interpolation), the
    /// index the next window starts at (W, W x M or W / L samples later, HWR 7-45) and the
    /// stream position of the first window's oldest tap with interpolation.
    fn fir_input(
        &mut self,
        t: &[u32],
        f: &FirCfg,
        link: &mut dyn CoreLink,
    ) -> (Vec<u32>, u32, i64) {
        let ring = Ring::from_tcb(t[8], t[9], t[10]);
        let mut ii = nw(t[11]);
        let k_old = f.old_inputs();
        let n_new = f.new_inputs();
        let mut s = Vec::with_capacity((k_old + n_new) as usize);
        let start_ii = ii;
        for _ in 0..k_old + n_new {
            s.push(self.mem_rd32(ii, link));
            ii = ring.next(ii);
        }
        let wb_ii = (0..n_new).fold(start_ii, |a, _| ring.next(a));
        if f.interp <= 1 {
            return (s, wb_ii, 0);
        }
        let mut u = vec![0u32; ((k_old + n_new) * f.interp) as usize];
        for (i, &x) in s.iter().enumerate() {
            u[i * f.interp as usize] = x;
        }
        let base = (k_old * f.interp) as i64 - (f.n as i64 - 1);
        (u, wb_ii, base)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Fixed point output: the 80-bit sum as three words (LSW, MSW, 16-bit overflow).
    fn fir_fixed_words(&mut self, win: &FirWindow, f: &FirCfg) -> Vec<u32> {
        let acc = win.fixed_sum(f.n, f.tc);
        if fixed_overflow(acc, f.tc) {
            self.acc.mac_sticky |= 1 << 4;
        }
        let v = acc as u128;
        vec![v as u32, (v >> 32) as u32, ((v >> 64) & 0xFFFF) as u32]
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Floating point output: per 1024-tap iteration ((MAC0 + MAC1) + (MAC2 + MAC3)) +
    /// partial sum, the partial sum 0 in the first iteration (fig. 7-5).
    fn fir_float_sum(&mut self, win: &FirWindow, f: &FirCfg) -> u64 {
        let mode = f.mode;
        let mut result: u64 = 0;
        for it in 0..f.n.div_ceil(1024) {
            let lo = it * 1024;
            let hi = ((it + 1) * 1024).min(f.n);
            let mac = self.fir_macs(win, (lo, hi), mode);
            let v = |k: usize| mac[k].unwrap_or(0);
            let mut af = Flags::default();
            let s01 = F32.add((v(0), v(1)), mode, &mut af);
            let s23 = F32.add((v(2), v(3)), mode, &mut af);
            let sum = F32.add((s01, s23), mode, &mut af);
            result = F32.add((sum, result), mode, &mut af);
            self.mac_flags(0, Flags::default(), af);
        }
        result
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The four MAC accumulators over taps `lo..hi` (MAC k: taps k, k+4, ...; the first
    /// product initializes the accumulator).
    fn fir_macs(&mut self, win: &FirWindow, (lo, hi): (u32, u32), mode: Rnd) -> [Option<u64>; 4] {
        let mut mac: [Option<u64>; 4] = [None; 4];
        for j in lo..hi {
            let x = win.x(j) as u64;
            let c = win.coef[j as usize] as u64;
            let k = (j - lo) % 4;
            let mut mf = Flags::default();
            let mut af = Flags::default();
            let p = F32.mul((c, x), mode, &mut mf);
            mac[k as usize] = Some(match mac[k as usize] {
                None => p,
                Some(a) => F32.add((a, p), mode, &mut af),
            });
            self.mac_flags(k, mf, af);
        }
        mac
    }

    // TRLC-LINKS: REQ-SIM-008
    /// One IIR channel (coefficient pass or data pass); returns its processing time.
    fn iir_channel(&mut self, link: &mut dyn CoreLink) -> Work {
        Work {
            cycles: self.iir_pass(link),
            burst: (0, 0),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// One pass of an IIR channel; returns PCLK cycles.
    fn iir_pass(&mut self, link: &mut dyn CoreLink) -> u64 {
        let (t, this_tcb) = self.acc_load_tcb(&IIR_TCB, link);
        let f40 = self.iv(ICTL1) & IIR_40 != 0;
        let nb = (t[12] & 0xF) as usize + 1;
        let ch = self.acc.chan as usize;
        if self.acc.iir_pass == 0 {
            self.iir_load_coefs(&t, (ch, nb), link);
            return iir_load_cycles(nb as u64, f40);
        }
        let w = (t[12] >> 14) & 0x3FF;
        let (ii, oi) = self.iir_run(&t, (ch, w), link);
        self.acc_write_back(this_tcb, &t, (ii, oi));
        self.iset(III, ii);
        self.iset(IOI, oi);
        let last = self.acc.chan == (self.iv(ICTL1) >> 1) & 0x1F;
        let tcb = if f40 { 38 } else { 36 };
        tcb + 5 * nb as u64 * w as u64 - if last { 7 } else { 0 }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Coefficient pass: A0, A1, B1, A2, B2, D2, D1 per biquad into the local memory of
    /// channel `ch` (HWR 7-66).
    fn iir_load_coefs(&mut self, t: &[u32], (ch, nb): (usize, usize), link: &mut dyn CoreLink) {
        let mut p = ValPtr {
            a: t[3],
            m: (t[2] & 0xFFFF) as i16 as i32,
            f40: self.iv(ICTL1) & IIR_40 != 0,
        };
        let mut coef = Vec::with_capacity(nb);
        let mut st = Vec::with_capacity(nb);
        for _ in 0..nb {
            let mut c = [0u64; 5];
            for x in c.iter_mut() {
                *x = self.acc_rd_val(&mut p, link);
            }
            let d2 = self.acc_rd_val(&mut p, link);
            let d1 = self.acc_rd_val(&mut p, link);
            coef.push(c);
            st.push([d2, d1]);
        }
        if ch < self.acc.iir_coef.len() {
            self.acc.iir_coef[ch] = coef;
            self.acc.iir_state[ch] = st;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Data pass of channel `ch` over `w` samples; returns the final input and output
    /// indices.
    fn iir_run(&mut self, t: &[u32], (ch, w): (usize, u32), link: &mut dyn CoreLink) -> (u32, u32) {
        let ctl1 = self.iv(ICTL1);
        let f40 = ctl1 & IIR_40 != 0;
        let fmt: Fmt = if f40 { F40 } else { F32 };
        let mode = Rnd::from_field(ctl1 >> 14);
        let inp = Ring::from_tcb(t[8], t[9], t[10]);
        let out = Ring::from_tcb(t[4], t[5], t[6]);
        let mut ii = nw(t[11]);
        let mut oi = nw(t[7]);
        self.acc.mac_last = 0;
        let coef = self.acc.iir_coef.get(ch).cloned().unwrap_or_default();
        let mut st = self.acc.iir_state.get(ch).cloned().unwrap_or_default();
        for _ in 0..w {
            let mut x = self.mem_rd32(ii, link) as u64;
            ii = inp.next(ii);
            if f40 {
                x |= ((self.mem_rd32(ii, link) & 0xFF) as u64) << 32;
                ii = inp.next(ii);
            }
            let y = self.iir_sample((&coef, &mut st), x, (fmt, mode));
            self.acc.out.push((oi, y as u32));
            oi = out.next(oi);
            if f40 {
                self.acc.out.push((oi, (y >> 32) as u32 & 0xFF));
                oi = out.next(oi);
            }
        }
        if ch < self.acc.iir_state.len() {
            self.acc.iir_state[ch] = st;
        }
        (ii, oi)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// One sample through the biquad cascade (transposed direct form II).
    fn iir_sample(
        &mut self,
        (coef, st): (&[[u64; 5]], &mut [[u64; 2]]),
        mut x: u64,
        (fmt, mode): (Fmt, Rnd),
    ) -> u64 {
        for (b, c) in coef.iter().enumerate() {
            let [d2, d1] = st[b];
            let (mut mf, mut af) = (Flags::default(), Flags::default());
            let y = fmt.add((fmt.mul((c[0], x), mode, &mut mf), d2), mode, &mut af);
            let p1 = fmt.mul((c[1], x), mode, &mut mf);
            let p2 = fmt.mul((c[2], y), mode, &mut mf);
            let nd2 = fmt.add((fmt.add((p1, p2), mode, &mut af), d1), mode, &mut af);
            let p3 = fmt.mul((c[3], x), mode, &mut mf);
            let p4 = fmt.mul((c[4], y), mode, &mut mf);
            let nd1 = fmt.add((p3, p4), mode, &mut af);
            st[b] = [nd2, nd1];
            self.mac_flags(0, mf, af);
            x = y;
        }
        x
    }

    // TRLC-LINKS: REQ-SIM-008
    /// IIR_SS: the biquad states go back to the coefficient buffers (HWR 7-68).
    fn iir_save_state(&mut self, link: &mut dyn CoreLink) {
        let f40 = self.iv(ICTL1) & IIR_40 != 0;
        let nch = self.acc.iir_state.len();
        let mut cp = self.iv(ICP) & 0x7FFFF;
        for ch in 0..nch {
            let t = self.acc_tcb(cp, 13, link);
            let mut p = ValPtr {
                a: t[3],
                m: (t[2] & 0xFFFF) as i16 as i32,
                f40,
            };
            self.iir_save_channel(&mut p, ch, link);
            cp = t[0] & 0x7FFFF;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The states of channel `ch`: per biquad skip the five coefficients, write D2, D1.
    fn iir_save_channel(&mut self, p: &mut ValPtr, ch: usize, link: &mut dyn CoreLink) {
        let st = self.acc.iir_state[ch].clone();
        for s in st {
            let skip = if p.f40 { 10 } else { 5 };
            p.a = p.a.wrapping_add((p.m * skip) as u32);
            self.acc_wr_val(p, s[0], link);
            self.acc_wr_val(p, s[1], link);
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn acc_read(&mut self, i: usize, link: &mut dyn CoreLink) -> Option<u32> {
        let id = self.r.regs[i].id;
        let v = match id {
            FDMASTAT | IDMASTAT => self.acc_dma_stat(id, link),
            FMACSTAT | IMACSTAT => {
                let v = self.acc.mac_sticky;
                // sticky; a read clears the bits the last MAC operations did not set (HWR 7-48)
                self.acc.mac_sticky = self.acc.mac_last;
                self.acc_irq(link);
                v
            }
            FDBGRD => {
                let a = self.fv(FDBGADDR);
                let v = if a & (1 << 11) != 0 {
                    self.acc.fir_dbg_coef[(a & 0x3FF) as usize]
                } else {
                    self.acc.fir_dbg_data[(a & 0x3FF) as usize]
                };
                self.fir_dbg_step(a);
                v
            }
            _ => return None,
        };
        Some(v)
    }

    // TRLC-LINKS: REQ-SIM-008
    /// FIRDMASTAT/IIRDMASTAT: the sticky done bits (cleared by the read), MAC processing in
    /// progress and (FIR) the channel being processed.
    fn acc_dma_stat(&mut self, id: u16, link: &mut dyn CoreLink) -> u32 {
        let busy = self.acc.running != Unit::None;
        let unit = if id == FDMASTAT { Unit::Fir } else { Unit::Iir };
        let mut v = self.acc.dma_sticky & (WDONE | ACDONE);
        if busy && self.acc.running == unit {
            v |= 1 << if id == FDMASTAT { 3 } else { 2 }; // MAC processing in progress
            if id == FDMASTAT {
                v |= (self.acc.chan & 0x1F) << 7;
            }
        }
        self.acc.dma_sticky &= !(WDONE | ACDONE);
        self.acc_irq(link);
        v
    }

    // TRLC-LINKS: REQ-SIM-008
    /// FIRDBGADDR auto-increment after a debug data access (FIRDEBUGCTL bit 5).
    fn fir_dbg_step(&mut self, a: u32) {
        if self.fv(FDBGCTL) & (1 << 5) != 0 {
            self.fset(FDBGADDR, (a & 0x800) | ((a + 1) & 0x3FF));
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn acc_write(&mut self, i: usize, v: u32, link: &mut dyn CoreLink) -> bool {
        let id = self.r.regs[i].id;
        let old = self.r.v(i);
        self.r.store(i, v);
        match id {
            FCTL1 => self.acc_ctl1_write(Unit::Fir, (old, v), link),
            ICTL1 => {
                if v & IIR_SS != 0 && old & IIR_SS == 0 {
                    self.iir_save_state(link);
                }
                self.acc_ctl1_write(Unit::Iir, (old, v), link);
            }
            FDBGWR => {
                let a = self.fv(FDBGADDR);
                if a & (1 << 11) != 0 {
                    self.acc.fir_dbg_coef[(a & 0x3FF) as usize] = v;
                } else {
                    self.acc.fir_dbg_data[(a & 0x3FF) as usize] = v;
                }
                self.fir_dbg_step(a);
            }
            _ => {}
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    /// FIRCTL1/IIRCTL1 written: EN with DMAEN starts the unit, clearing EN stops it. A stopped run
    /// writes nothing more (docs/open-questions.md, "FIR/IIR timing").
    fn acc_ctl1_write(&mut self, unit: Unit, (old, v): (u32, u32), link: &mut dyn CoreLink) {
        if v & (EN | DMAEN) == EN | DMAEN && old & EN == 0 {
            self.acc_start(unit, link);
        } else if v & DMAEN & !old != 0 && v & EN != 0 {
            self.unimpl("FIR/IIR DMA enabled after the unit (docs/open-questions.md 59)");
        } else if v & EN == 0 && self.acc.running == unit {
            self.acc_stop();
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A stopped run writes nothing more (docs/open-questions.md, "FIR/IIR timing").
    fn acc_stop(&mut self) {
        self.acc.running = Unit::None;
        self.acc.out.clear();
        if let Some(e) = self.acc.ev.take() {
            self.sched.cancel(e);
            self.arb_job_stop();
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn acc_reset(&mut self) {
        self.acc.running = Unit::None;
        self.acc.ev = None;
        self.acc.out.clear();
        self.acc.mac_sticky = 0;
        self.acc.mac_last = 0;
        self.acc.dma_sticky = 0;
    }
}
