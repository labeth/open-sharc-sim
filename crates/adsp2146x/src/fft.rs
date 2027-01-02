// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! FFT accelerator. HWR chapter 7 (7-3..7-20), A-66..A-72, TCBs tables 3-21/3-22.
//!
//! Radix-2 decimation-in-time complex FFT, N = 2^LOG2VDIM points for N <= 256 (NOVER256 = 0),
//! and the three-step V x H method for N > 256: H vertical V-point FFTs, N/128 special
//! products of 128 points with the special twiddles, V horizontal H-point FFTs (HWR 7-12).
//! Twiddles are stored Re, Im, -Im, Re per coefficient (HWR 7-9); a butterfly computes
//! t = (br Re + bi Im, br (-Im) + bi Re), a' = a + t, b' = a - t, i.e. four multiplications
//! and six additions, each exact IEEE single precision rounded to nearest (open question 48).
//! The input is taken in bit-reversed order, stages run with spans 2, 4, ... N and the twiddle
//! of butterfly k in a stage of span 2m is coefficient k x N/(2m).
//! DMA: input chain (CPIFFT; bit 20 of the pointer, COEFFSEL, marks a coefficient TCB) and
//! output chain (CPOFFT), circular buffers (IB/IL, OB/OL). The DMA moves 32-bit words, the
//! index stepping by the modifier per word; a block's stream is Re/Im pairs (packed) or its
//! reals then its imaginaries (open question 48 for the large-FFT streams). A job starts when
//! started and both chain pointers are set, in either order (HWR 7-22). Results reach memory, and the
//! input/output DMA interrupts (ACC0I, FFTDMASTAT) occur, when the time given by HWR 7-15
//! (reads 2 PCLK per word, writes 1, butterflies 2 PCLK each) has elapsed.

use crate::regs::{Blk, RO};
use crate::sf::{Flags, Rnd, F32};
use crate::{Adsp2146x, CoreLink, Ev};
use sim_core::sched::EventId;
use std::collections::HashMap;

const CTL1: u16 = 0;
const CTL2: u16 = 1;
const MACSTAT: u16 = 2;
const II: u16 = 3;
const IM: u16 = 4;
const IC: u16 = 5;
const IL: u16 = 6;
const IB: u16 = 7;
const ICP: u16 = 8;
const OI: u16 = 9;
const OM: u16 = 10;
const OC: u16 = 11;
const OL: u16 = 12;
const OB: u16 = 13;
const OCP: u16 = 14;
const DMASTAT: u16 = 15;
const SHDMASTAT: u16 = 16;
const NREG: usize = 17;

const FFT_RST: u32 = 1 << 0;
const FFT_EN: u32 = 1 << 1;
const FFT_START: u32 = 1 << 2;
const FFT_DMAEN: u32 = 1 << 3;

#[derive(Clone, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct FftState {
    reg: [usize; NREG],
    ev: Option<EventId>,
    busy: bool,
    pending: Vec<(u32, u32)>,
    dmastat: u32,
    macstat: u32,
    in_done: bool,
    out_done: bool,
    coef: Vec<u32>,
    /// started (EN|START|DMAEN), waiting for the chain pointers
    armed: bool,
}

/// State of one FFT job's DMA chains.
#[derive(Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct FftRun {
    inw: Option<Walk>,
    outw: Option<Walk>,
    icp: u32,
    ocp: u32,
    in_coef: bool,
    coef_got: usize,
    #[cfg_attr(
        feature = "snapshot",
        serde(serialize_with = "sim_core::snap::sorted_map")
    )]
    ov: HashMap<u32, u32>,
    cycles: u64,
    irq_in: bool,
    irq_out: bool,
}

/// One DMA channel walking its TCB chain.
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Walk {
    i: u32,
    m: i32,
    c: u32,
    l: u32,
    b: u32,
    cp: u32,
    irq: bool,
}

impl Walk {
    // TRLC-LINKS: REQ-SIM-008
    /// The next word's address; the index advances circularly and the count down.
    fn next(&mut self) -> u32 {
        let a = self.i;
        self.i = if self.l == 0 {
            (self.i as i32 + self.m) as u32
        } else {
            self.b
                + (self.i as i64 - self.b as i64 + self.m as i64).rem_euclid(self.l as i64) as u32
        };
        self.c -= 1;
        a
    }
}

// TRLC-LINKS: REQ-SIM-008
/// `x` permuted into bit-reversed order.
fn bit_reverse(x: &mut [(u32, u32)]) {
    let n = x.len();
    let bits = n.trailing_zeros();
    for i in 0..n {
        let j = (i.reverse_bits() >> (usize::BITS - bits)) & (n - 1);
        if j > i {
            x.swap(i, j);
        }
    }
}

/// One FFT phase: `blocks` transforms of `pts` points; `special` the special product
/// instead; `pack_in`/`pack_out` packed Re/Im pairs instead of reals then imaginaries.
struct Phase {
    pts: usize,
    blocks: usize,
    special: bool,
    pack_in: bool,
    pack_out: bool,
}

// TRLC-LINKS: REQ-SIM-008
/// A dimension V or H of a transform is 16..256 (HWR 7-25, table A-41).
fn fft_dims_ok(ctl2: u32) -> bool {
    let dim_ok = |log2: u32| (4..=8).contains(&(log2 & 0xF));
    let large = (ctl2 >> 21) & 0xFF != 0;
    dim_ok(ctl2 >> 3) && (!large || dim_ok(ctl2 >> 12))
}

// TRLC-LINKS: REQ-SIM-008
/// Phases from FFTCTL2. The DMA moves words, the index stepping by the modifier per
/// word (HWR 7-22..7-26: counts of 2N words). Large FFTs: the vertical and horizontal
/// inputs are read with modify 2H / 2V over a circular buffer of 2N - 1 (7-25, 7-26),
/// i.e. a block's reals then its imaginaries; the special buffer is written and read
/// with modify 1 as Re/Im pairs; the horizontal output is reals then imaginaries
/// again, written with modify 2V (open question 48).
fn fft_phases(ctl2: u32) -> Vec<Phase> {
    let log2v = (ctl2 >> 3) & 0xF;
    let log2h = (ctl2 >> 12) & 0xF;
    let n256 = (ctl2 >> 21) & 0xFF;
    let large = n256 != 0;
    let v = 1usize << log2v;
    let h = if large { 1usize << log2h } else { 1 };
    let n = v * h;
    if large {
        vec![
            Phase {
                pts: v,
                blocks: h,
                special: false,
                pack_in: false,
                pack_out: true,
            },
            Phase {
                pts: 128,
                blocks: n / 128,
                special: true,
                pack_in: true,
                pack_out: true,
            },
            Phase {
                pts: h,
                blocks: v,
                special: false,
                pack_in: false,
                pack_out: false,
            },
        ]
    } else {
        vec![Phase {
            pts: n,
            blocks: 1,
            special: false,
            pack_in: ctl2 >> 1 & 1 != 0,
            pack_out: ctl2 >> 2 & 1 != 0,
        }]
    }
}

// TRLC-LINKS: REQ-SIM-008
/// The end of a chain: interrupts after the entire sequence or per TCB (PCI).
fn chain_done(w: &Option<Walk>) -> bool {
    w.as_ref()
        .is_some_and(|w| w.c == 0 && (w.irq || w.cp & 0x7FFFF == 0))
}

impl Adsp2146x {
    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn fft_init(&mut self) {
        let t = [
            (CTL1, "FFTCTL1"),
            (CTL2, "FFTCTL2"),
            (MACSTAT, "FFTMACSTAT"),
            (II, "IIFFT"),
            (IM, "IMFFT"),
            (IC, "ICFFT"),
            (IL, "ILFFT"),
            (IB, "IBFFT"),
            (ICP, "CPIFFT"),
            (OI, "OIFFT"),
            (OM, "OMFFT"),
            (OC, "OCFFT"),
            (OL, "OLFFT"),
            (OB, "OBFFT"),
            (OCP, "CPOFFT"),
            (DMASTAT, "FFTDMASTAT"),
            (SHDMASTAT, "FFTSHDMASTAT"),
        ];
        for (id, n) in t {
            let a = crate::appb::APPB.iter().find(|e| e.0 == n).unwrap().1;
            let fl = if matches!(id, MACSTAT | DMASTAT | SHDMASTAT) {
                RO
            } else {
                0
            };
            self.fft.reg[id as usize] =
                self.r
                    .add((a, n), (0, 0xFFFF_FFFF, 0, fl), (Blk::Fft, id, 0));
        }
        self.fft.coef = vec![0; 2048];
    }

    // TRLC-LINKS: REQ-SIM-008
    fn ffv(&self, id: u16) -> u32 {
        self.r.v(self.fft.reg[id as usize])
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Reads memory through the not-yet-visible results of this FFT run.
    fn fft_rd(&mut self, a: u32, ov: &HashMap<u32, u32>, link: &mut dyn CoreLink) -> u32 {
        match ov.get(&a) {
            Some(&v) => v,
            None => self.mem_rd32(a, link),
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn walk_load(
        &mut self,
        cp: u32,
        ov: &HashMap<u32, u32>,
        link: &mut dyn CoreLink,
    ) -> Option<(Walk, bool)> {
        let a = cp & 0x7FFFF;
        if a == 0 {
            return None;
        }
        let top = 0x80000 | a;
        // TCB words ascending: CP, B, L, C, M, I (tables 3-21, 3-22)
        let w: Vec<u32> = (0..6u32)
            .map(|k| self.fft_rd(top - 5 + k, ov, link))
            .collect();
        if w[3] & 0xFFFF == 0 {
            self.unimpl("FFT TCB with a count of 0");
            return None;
        }
        Some((
            Walk {
                i: 0x80000 | (w[5] & 0x7FFFF),
                m: (w[4] & 0xFFFF) as i16 as i32,
                c: w[3] & 0xFFFF,
                l: w[2] & 0xFFFF,
                b: 0x80000 | (w[1] & 0x7FFFF),
                cp: w[0],
                irq: cp >> 19 & 1 != 0,
            },
            cp >> 20 & 1 != 0,
        ))
    }

    // TRLC-LINKS: REQ-SIM-008
    fn fft_mul_conj(&mut self, x: (u32, u32), c: &[u32]) -> (u32, u32) {
        let mut fl = Flags::default();
        let r = Rnd::NearestEven;
        let m = |a: u32, b: u32, fl: &mut Flags| F32.mul((a as u64, b as u64), r, fl);
        let tr = F32.add((m(x.0, c[0], &mut fl), m(x.1, c[1], &mut fl)), r, &mut fl) as u32;
        let ti = F32.add((m(x.0, c[2], &mut fl), m(x.1, c[3], &mut fl)), r, &mut fl) as u32;
        self.fft_flags(fl, &[x.0, x.1, tr, ti]);
        (tr, ti)
    }

    // TRLC-LINKS: REQ-SIM-008
    fn fft_flags(&mut self, fl: Flags, vals: &[u32]) {
        if fl.invalid {
            self.fft.macstat |= 1; // FFT_NAN
        }
        if fl.inf {
            self.fft.macstat |= 4; // FFT_OVR
        }
        for &v in vals {
            if v & 0x7F80_0000 == 0 && v & 0x7F_FFFF != 0 {
                self.fft.macstat |= 2; // FFT_DENORM
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// In-place radix-2 DIT FFT of `x` with twiddle table `cf` (4 words per coefficient,
    /// coefficient count n/2 of the table's own size `tn`).
    fn fft_compute(&mut self, x: &mut [(u32, u32)], cf: &[u32], tn: usize) {
        let n = x.len();
        bit_reverse(x);
        let mut m = 1;
        while m < n {
            let stride = tn / (2 * m);
            for start in (0..n).step_by(2 * m) {
                self.fft_stage_block(x, (start, m), (cf, stride));
            }
            m *= 2;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The butterflies of one block of a stage: `m` pairs from `start`.
    fn fft_stage_block(
        &mut self,
        x: &mut [(u32, u32)],
        (start, m): (usize, usize),
        (cf, stride): (&[u32], usize),
    ) {
        for k in 0..m {
            let ci = 4 * k * stride;
            let c = [cf[ci], cf[ci + 1], cf[ci + 2], cf[ci + 3]];
            let (a, b) = self.fft_butterfly(x[start + k], x[start + k + m], &c);
            x[start + k] = a;
            x[start + k + m] = b;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    fn fft_butterfly(
        &mut self,
        a: (u32, u32),
        b: (u32, u32),
        c: &[u32],
    ) -> ((u32, u32), (u32, u32)) {
        let r = Rnd::NearestEven;
        let t = self.fft_mul_conj(b, c);
        let mut fl = Flags::default();
        let ar = F32.add((a.0 as u64, t.0 as u64), r, &mut fl) as u32;
        let ai = F32.add((a.1 as u64, t.1 as u64), r, &mut fl) as u32;
        let br = F32.add((a.0 as u64, (t.0 ^ 0x8000_0000) as u64), r, &mut fl) as u32;
        let bi = F32.add((a.1 as u64, (t.1 ^ 0x8000_0000) as u64), r, &mut fl) as u32;
        self.fft_flags(fl, &[ar, ai, br, bi]);
        ((ar, ai), (br, bi))
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Next data word of the input chain. Coefficient TCBs met on the way are loaded into the
    /// coefficient memory. None if the chain ends.
    fn fft_in_word(&mut self, st: &mut FftRun, link: &mut dyn CoreLink) -> Option<u32> {
        loop {
            if st.inw.as_ref().is_none_or(|w| w.c == 0) {
                self.fft_in_tcb(st, link)?;
            }
            let a = st.inw.as_mut().unwrap().next();
            let coef = st.in_coef;
            let v = self.fft_rd(a, &st.ov, link);
            st.cycles += 2;
            if !coef {
                return Some(v);
            }
            if st.coef_got < self.fft.coef.len() {
                self.fft.coef[st.coef_got] = v;
            }
            st.coef_got += 1;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The input TCB is exhausted: load the next one (None if the chain ends).
    fn fft_in_tcb(&mut self, st: &mut FftRun, link: &mut dyn CoreLink) -> Option<()> {
        if st.inw.as_ref().is_some_and(|w| w.irq) {
            st.irq_in = true;
        }
        let (w, coef) = self.walk_load(st.icp, &st.ov, link)?;
        st.icp = w.cp;
        st.in_coef = coef;
        if coef {
            st.coef_got = 0;
        }
        st.inw = Some(w);
        st.cycles += 34;
        Some(())
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Writes one word through the output chain; false if the chain ends.
    fn fft_out_word(&mut self, st: &mut FftRun, v: u32, link: &mut dyn CoreLink) -> bool {
        if st.outw.as_ref().is_none_or(|w| w.c == 0) {
            if st.outw.as_ref().is_some_and(|w| w.irq) {
                st.irq_out = true;
            }
            let Some((w, _)) = self.walk_load(st.ocp, &st.ov, link) else {
                return false;
            };
            st.ocp = w.cp;
            st.outw = Some(w);
            st.cycles += 34;
        }
        let a = st.outw.as_mut().unwrap().next();
        st.ov.insert(a, v);
        st.cycles += 1;
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Runs the programmed FFT frame; returns its time in PCLK cycles.
    fn fft_run(&mut self, link: &mut dyn CoreLink) -> u64 {
        let phases = fft_phases(self.ffv(CTL2));
        let mut st = FftRun {
            icp: self.ffv(ICP),
            ocp: self.ffv(OCP),
            ..Default::default()
        };
        self.fft_phases_run(&mut st, &phases, link);
        if chain_done(&st.inw) {
            st.irq_in = true;
        }
        if chain_done(&st.outw) {
            st.irq_out = true;
        }
        self.fft.in_done = st.irq_in;
        self.fft.out_done = st.irq_out;
        self.fft.pending = st.ov.into_iter().collect();
        self.fft.pending.sort_unstable();
        st.cycles
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Runs the phases until done or a chain ends.
    fn fft_phases_run(&mut self, st: &mut FftRun, phases: &[Phase], link: &mut dyn CoreLink) {
        let blocks = phases.iter().flat_map(|ph| (0..ph.blocks).map(move |_| ph));
        for ph in blocks {
            if !self.fft_block(st, ph, link) {
                return;
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// One block of a phase: read, transform, write; false if a chain ended.
    fn fft_block(&mut self, st: &mut FftRun, ph: &Phase, link: &mut dyn CoreLink) -> bool {
        let pts = ph.pts;
        let mut data: Vec<u32> = Vec::with_capacity(2 * pts);
        while data.len() < 2 * pts {
            let Some(w) = self.fft_in_word(st, link) else {
                self.unimpl("FFT input chain ended before the frame's data was read");
                return false;
            };
            data.push(w);
        }
        let mut x: Vec<(u32, u32)> = if ph.pack_in {
            data.chunks(2).map(|c| (c[0], c[1])).collect()
        } else {
            (0..pts).map(|k| (data[k], data[pts + k])).collect()
        };
        self.fft_transform(st, &mut x, ph.special);
        let words: Vec<u32> = if ph.pack_out {
            x.iter().flat_map(|e| [e.0, e.1]).collect()
        } else {
            x.iter().map(|e| e.0).chain(x.iter().map(|e| e.1)).collect()
        };
        for w in words {
            if !self.fft_out_word(st, w, link) {
                self.unimpl("FFT output chain ended before the frame's results were written");
                return false;
            }
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    /// The FFT (or the special product) of one block.
    fn fft_transform(&mut self, st: &mut FftRun, x: &mut [(u32, u32)], special: bool) {
        let pts = x.len();
        let cf = self.fft.coef.clone();
        if special {
            for (k, e) in x.iter_mut().enumerate() {
                *e = self.fft_mul_conj(*e, &cf[4 * k..4 * k + 4]);
            }
            st.cycles += 2 * pts as u64;
        } else {
            self.fft_compute(x, &cf, pts);
            st.cycles += pts as u64 * pts.trailing_zeros() as u64;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn fft_event(&mut self, link: &mut dyn CoreLink) {
        self.fft.ev = None;
        let wait = self.arb_job_wait();
        if wait > 0 {
            self.fft.ev = Some(self.sched.at(self.now + wait, Ev::Fft));
            return;
        }
        for (a, v) in std::mem::take(&mut self.fft.pending) {
            self.mem_wr32(a, v, link);
        }
        if self.fft.in_done {
            self.fft.dmastat |= 1 << 2;
        }
        if self.fft.out_done {
            self.fft.dmastat |= 1 << 5;
        }
        self.fft.busy = false;
        // FFT_RPT: the next frame with the same chains (HWR 7-13)
        if self.ffv(CTL2) & 1 != 0 && self.ffv(CTL1) & (FFT_EN | FFT_START) == FFT_EN | FFT_START {
            self.fft_kick(link);
        }
        self.fft_irq(link);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn fft_irq(&mut self, link: &mut dyn CoreLink) {
        self.irq_level(crate::irq::src::ACC0, self.fft.dmastat & 0x24 != 0, link);
        self.irq_level(crate::irq::src::ACC1, self.fft.macstat != 0, link);
    }

    // TRLC-LINKS: REQ-SIM-008
    fn fft_kick(&mut self, link: &mut dyn CoreLink) {
        if (self.pmctl1() >> crate::sys::off::ACCSEL_SHIFT) & 3 != 2
            || self.pmctl1() & crate::sys::off::ACC != 0
        {
            self.unimpl(
                "FFT accelerator started while PMCTL1 does not select it (ACCSEL != 10 or ACCOFF)",
            );
            return;
        }
        if !fft_dims_ok(self.ffv(CTL2)) {
            self.unimpl("FFT started with a dimension outside 16..256 (HWR 7-25)");
            return;
        }
        self.fft.busy = true;
        self.arb_job_begin();
        let work = crate::arb::Work {
            cycles: self.fft_run(link),
            burst: (0, 0),
        };
        let writes: Vec<u32> = self.fft.pending.iter().map(|w| w.0).collect();
        let at = self.arb_job(work, &writes, link);
        self.fft.ev = Some(self.sched.at(at, Ev::Fft));
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn fft_read(&mut self, i: usize, link: &mut dyn CoreLink) -> Option<u32> {
        let id = self.r.regs[i].id;
        Some(match id {
            DMASTAT | SHDMASTAT => {
                let mut v = self.fft.dmastat;
                if self.fft.busy {
                    v |= (1 << 1) | (1 << 4);
                }
                if id == DMASTAT {
                    self.fft.dmastat = 0;
                    self.fft_irq(link);
                }
                v
            }
            MACSTAT => {
                let v = self.fft.macstat;
                self.fft.macstat = 0;
                self.fft_irq(link);
                v
            }
            _ => return None,
        })
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn fft_write(&mut self, i: usize, v: u32, link: &mut dyn CoreLink) -> bool {
        let id = self.r.regs[i].id;
        let old = self.r.v(i);
        self.r.store(i, v);
        if id == CTL1 {
            self.fft_ctl1_write(old, v);
        }
        // HWR 7-22..7-26 set FFTCTL1 (step 4) before the DMAs (steps 5-7): the job starts once
        // started and both chain pointers are set, whichever comes last (HWR 3-35: writing a
        // chain pointer starts the chain)
        if matches!(id, CTL1 | ICP | OCP) && self.fft_ready() {
            self.fft.armed = false;
            self.fft_kick(link);
        }
        if id == CTL1 && v & (1 << 6) != 0 {
            self.unimpl("FFT debug mode (local memory access) not modelled");
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-008
    /// FFTCTL1: FFT_RST aborts the job; EN, START and DMAEN arm it.
    fn fft_ctl1_write(&mut self, old: u32, v: u32) {
        let go = FFT_EN | FFT_START | FFT_DMAEN;
        if v & FFT_RST != 0 {
            if let Some(e) = self.fft.ev.take() {
                self.sched.cancel(e);
                self.arb_job_stop();
            }
            self.fft.busy = false;
            self.fft.armed = false;
            self.fft.pending.clear();
        } else if v & go == go && old & FFT_START == 0 {
            self.fft.armed = true;
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Armed, idle, and both chain pointers set.
    fn fft_ready(&self) -> bool {
        let chains = self.ffv(ICP) & 0x7FFFF != 0 && self.ffv(OCP) & 0x7FFFF != 0;
        self.fft.armed && !self.fft.busy && chains
    }

    // TRLC-LINKS: REQ-SIM-008
    pub(crate) fn fft_reset(&mut self) {
        let reg = self.fft.reg;
        self.fft = FftState {
            reg,
            coef: vec![0; 2048],
            ..Default::default()
        };
    }
}
