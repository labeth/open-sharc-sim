// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! FIR/IIR accelerator tests.

use crate::sf::{Flags, Rnd, F32};
use crate::tests::T;

// TRLC-LINKS: REQ-SIM-008
fn f(x: f32) -> u32 {
    x.to_bits()
}

// TRLC-LINKS: REQ-SIM-008
/// Reference FIR in the accelerator's order (4 MACs, then ((0+1)+(2+3)) + 0).
fn fir_ref(c_mem: &[f32], x: &[f32]) -> f32 {
    let mut mac = [None::<u64>; 4];
    let mut fl = Flags::default();
    for j in 0..c_mem.len() {
        let p = F32.mul(
            (f(c_mem[j]) as u64, f(x[j]) as u64),
            Rnd::NearestEven,
            &mut fl,
        );
        mac[j % 4] = Some(match mac[j % 4] {
            None => p,
            Some(a) => F32.add((a, p), Rnd::NearestEven, &mut fl),
        });
    }
    let v = |k: usize| mac[k].unwrap_or(0);
    let s = F32.add(
        (
            F32.add((v(0), v(1)), Rnd::NearestEven, &mut fl),
            F32.add((v(2), v(3)), Rnd::NearestEven, &mut fl),
        ),
        Rnd::NearestEven,
        &mut fl,
    );
    f32::from_bits(F32.add((s, 0), Rnd::NearestEven, &mut fl) as u32)
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
#[test]
fn fir_single_channel_window_and_writeback() {
    let mut t = T::noboot();
    let n = 10usize; // taps
    let w = 6usize; // window
    let c: Vec<f32> = (0..n).map(|k| 0.1 * (k as f32 + 1.0) - 0.37).collect(); // C[k]
    let x: Vec<f32> = (0..n - 1 + w).map(|k| (k as f32 * 0.731).sin()).collect();
    // coefficients stored C[N-1] .. C[0] (HWR 7-37)
    for k in 0..n {
        t.c.wr(0x9E000 + k as u32, f(c[n - 1 - k]));
    }
    for (k, v) in x.iter().enumerate() {
        t.c.wr(0x9E100 + k as u32, f(*v));
    }
    // TCB at 0x9E200..0x9E20C: CP, CC, CM, CI, OB, OC, OM, OI, IB, IC, IM, II, FIRCTL2
    let ctl2 = (n as u32 - 1) | ((w as u32) << 14);
    let tcb = [
        0, n as u32, 1, 0x9E000, 0x9E300, 64, 1, 0x9E300, 0x9E100, 64, 1, 0x9E100, ctl2,
    ];
    for (k, v) in tcb.iter().enumerate() {
        t.c.wr(0x9E200 + k as u32, *v);
    }
    t.wn("CPFIR", 0x9E20C);
    t.wn("FIRCTL1", 1 | (1 << 8)); // EN, DMAEN, one channel
                                   // completion after 49 + 4N + W(N/4 + 2) PCLK
    let cyc = 49 + 4 * n as u64 + w as u64 * (n as u64 / 4 + 2);
    t.run(cyc * 1_000_000_000_000 / 75_000_000 - 1000);
    assert_eq!(t.c.rd(0x9E300), 0);
    t.run(2000);
    for k in 0..w {
        let cm: Vec<f32> = (0..n).map(|j| c[n - 1 - j]).collect();
        let want = fir_ref(&cm, &x[k..k + n]);
        assert_eq!(t.c.rd(0x9E300 + k as u32), f(want), "output {k}");
        // and it is the convolution sum to float accuracy
        let exact: f64 = (0..n).map(|i| c[i] as f64 * x[k + n - 1 - i] as f64).sum();
        assert!((want as f64 - exact).abs() < 1e-5);
    }
    // index write back: II + W, OI + W (HWR 7-41)
    assert_eq!(t.c.rd(0x9E20B), 0x9E100 + w as u32);
    assert_eq!(t.c.rd(0x9E207), 0x9E300 + w as u32);
    let st = t.rn("FIRDMASTAT");
    assert_eq!(st & 0x60, 0x60); // window and all channels done
    assert_eq!(t.rn("FIRDMASTAT") & 0x60, 0); // read-to-clear
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn fir_acc0_is_one_request_per_completion() {
    // Application code that routes ACC0I to P15I (PICR2 bits 19-15 = 0x1B), runs two channels
    // and acknowledges with RTI only (never reads FIRDMASTAT): one latch, no held line.
    let mut t = T::noboot();
    let v = t.rd(0x2202);
    t.wr(0x2202, (v & !(0x1F << 15)) | (0x1B << 15));
    for ch in 0..2u32 {
        fir_two_channel_setup(&mut t, ch);
    }
    t.wn("CPFIR", 0x9E20C);
    t.wn("FIRCTL1", 1 | (1 << 1) | (1 << 8)); // EN, two channels, DMAEN, no CCINTR
    t.run(10_000_000); // 10 us: both channels done
    assert_eq!(t.c.latched[15], 1, "one ACC0I request for all channels");
    assert!(!t.c.line[15], "ACC0I not held until FIRDMASTAT is read");
    // the status is still there (sticky) and clears on read; no further request
    let after = (
        t.rn("FIRDMASTAT") & 0x60,
        t.rn("FIRDMASTAT") & 0x60,
        t.c.latched[15],
    );
    assert_eq!(after, (0x60, 0, 1));
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn a_stopped_fir_run_writes_nothing_later() {
    let mut t = T::noboot();
    for ch in 0..2u32 {
        fir_two_channel_setup(&mut t, ch);
    }
    t.wn("CPFIR", 0x9E60C);
    t.wn("FIRCTL1", 1 | (1 << 8)); // EN, DMAEN, one channel
    t.wn("FIRCTL1", 0);
    t.wn("CPFIR", 0x9E20C);
    t.wn("FIRCTL1", 1 | (1 << 8));
    t.run(10_000_000);
    assert_ne!(t.c.rd(0x9E301), 0, "the second run has its results");
    let first = (0..4).map(|k| t.c.rd(0x9E700 + k));
    assert_eq!(first.collect::<Vec<_>>(), [0; 4], "results of the first");
    let indices = (t.c.rd(0x9E60B), t.c.rd(0x9E607));
    assert_eq!(indices, (0x9E500, 0x9E700), "II and OI of the first");
}

// TRLC-LINKS: REQ-SIM-008
/// Channel `ch` of two: 8 taps, window 4, its TCB ending at 0x9E20C + 0x400 ch.
fn fir_two_channel_setup(t: &mut T, ch: u32) {
    let n = 8u32;
    let w = 4u32;
    {
        let b = 0x9E000 + ch * 0x400;
        for k in 0..n {
            t.c.wr(b + k, f(0.25));
        }
        for k in 0..n + w {
            t.c.wr(b + 0x100 + k, f(k as f32));
        }
        // TCB ending at b + 0x20C; CP of channel 0 chains to channel 1 (TDM order)
        let cp = if ch == 0 { 0x9E400 + 0x20C } else { 0 };
        let tcb = [
            cp,
            n,
            1,
            b,
            b + 0x300,
            64,
            1,
            b + 0x300,
            b + 0x100,
            64,
            1,
            b + 0x100,
            (n - 1) | (w << 14),
        ];
        for (k, x) in (0u32..).zip(tcb.iter()) {
            t.c.wr(b + 0x200 + k, *x);
        }
    }
}

// TRLC-LINKS: REQ-SIM-008
#[test]
#[allow(clippy::needless_range_loop)]
fn iir_one_biquad_matches_direct_form() {
    let mut t = T::noboot();
    t.wn("PMCTL1", 1 << 17); // ACCSEL = 01: IIR
                             // y = b0 x + b1 x1 + b2 x2 - a1 y1 - a2 y2
    let (b0, b1, b2, a1, a2) = (0.25f32, 0.5f32, 0.25f32, -0.3f32, 0.1f32);
    let coef = [b0, b1, -a1, b2, -a2, 0.0, 0.0]; // A0, A1, B1, A2, B2, D2, D1
    for (k, v) in coef.iter().enumerate() {
        t.c.wr(0x9F000 + k as u32, f(*v));
    }
    let x: Vec<f32> = (0..8).map(|k| if k == 0 { 1.0 } else { 0.0 }).collect();
    for (k, v) in x.iter().enumerate() {
        t.c.wr(0x9F100 + k as u32, f(*v));
    }
    let ctl2 = 8 << 14; // 1 biquad, window 8
                        // TCB pointing at itself (chain of one channel)
    let tcb = [
        0x9F20C & 0x7FFFF,
        7,
        1,
        0x9F000,
        0x9F300,
        64,
        1,
        0x9F300,
        0x9F100,
        64,
        1,
        0x9F100,
        ctl2,
    ];
    for (k, v) in tcb.iter().enumerate() {
        t.c.wr(0x9F200 + k as u32, *v);
    }
    t.wn("CPIIR", 0x9F20C);
    t.wn("IIRCTL1", 1 | (1 << 8));
    t.run(100_000_000);
    // reference in f64
    let (mut x1, mut x2, mut y1, mut y2) = (0f64, 0f64, 0f64, 0f64);
    for k in 0..8 {
        let xn = x[k] as f64;
        let y = b0 as f64 * xn + b1 as f64 * x1 + b2 as f64 * x2 - a1 as f64 * y1 - a2 as f64 * y2;
        (x2, x1, y2, y1) = (x1, xn, y1, y);
        let got = f32::from_bits(t.c.rd(0x9F300 + k as u32));
        assert!((got as f64 - y).abs() < 1e-6, "y[{k}] {got} vs {y}");
    }
    // the coefficient-load pass must not count as a processed window: one window done
    assert_eq!(t.rn("IIRDMASTAT") & 0x40, 0x40);
}

// TRLC-LINKS: REQ-SIM-008
/// Twiddle `k` at `at`: cos + j sin (`th`), stored Re, Im, -Im, Re (HWR 7-9).
fn put_cf(t: &mut T, at: u32, (k, th): (usize, f64)) {
    let (c, s) = (th.cos() as f32, th.sin() as f32);
    for (j, x) in [c, s, -s, c].iter().enumerate() {
        t.c.wr(at + (4 * k + j) as u32, f(*x));
    }
}

// TRLC-LINKS: REQ-SIM-008
/// Test input: complex samples, stored Re/Im pairs at `at`.
fn put_signal(t: &mut T, at: u32, x: &[(f32, f32)]) {
    for (i, (re, im)) in x.iter().enumerate() {
        t.c.wr(at + 2 * i as u32, f(*re));
        t.c.wr(at + 2 * i as u32 + 1, f(*im));
    }
}

// TRLC-LINKS: REQ-SIM-008
/// DFT bin `k` of `x` in f64 (the angle index reduced modulo N with `wrap`).
fn dft_bin(x: &[(f32, f32)], k: usize, wrap: bool) -> (f64, f64) {
    let n = x.len();
    let (mut sr, mut si) = (0f64, 0f64);
    for (i, (re, im)) in x.iter().enumerate() {
        let ik = if wrap { (i * k) % n } else { i * k };
        let a = -2.0 * std::f64::consts::PI * ik as f64 / n as f64;
        sr += *re as f64 * a.cos() - *im as f64 * a.sin();
        si += *re as f64 * a.sin() + *im as f64 * a.cos();
    }
    (sr, si)
}

// TRLC-LINKS: REQ-SIM-008
/// Every output bin at `out` (Re/Im pairs) within `tol` of the DFT; the largest error.
fn check_bins(t: &T, (x, wrap): (&[(f32, f32)], bool), (out, tol): (u32, f64)) -> f64 {
    let mut worst = 0f64;
    for k in 0..x.len() {
        let (sr, si) = dft_bin(x, k, wrap);
        let gr = f32::from_bits(t.c.rd(out + 2 * k as u32)) as f64;
        let gi = f32::from_bits(t.c.rd(out + 2 * k as u32 + 1)) as f64;
        worst = worst.max((gr - sr).abs()).max((gi - si).abs());
        assert!(
            (gr - sr).abs() < tol && (gi - si).abs() < tol,
            "bin {k}: {gr},{gi} vs {sr},{si}"
        );
    }
    worst
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn fft_small_matches_dft() {
    let mut t = T::noboot();
    t.wn("PMCTL1", 2 << 17); // ACCSEL = 10: FFT
    let n = 64usize;
    // twiddles CF[k] = cos + j sin (2 pi k / N)
    for k in 0..n / 2 {
        put_cf(
            &mut t,
            0x9C000,
            (k, 2.0 * std::f64::consts::PI * k as f64 / n as f64),
        );
    }
    let x: Vec<(f32, f32)> = (0..n)
        .map(|i| ((i as f32 * 0.37).sin(), (i as f32 * 0.11).cos() * 0.5))
        .collect();
    put_signal(&mut t, 0x9C100, &x);
    // input chain: coefficient TCB (COEFFSEL) -> data TCB; output TCB. TCB: CP, B, L, C, M, I
    // the index steps by the modifier per 32-bit word (counts of 2N words, HWR 7-23)
    let data_tcb = [0u32, 0, 0, 2 * n as u32, 1, 0x9C100];
    let coef_tcb = [0x9C215 & 0x7FFFF, 0, 0, 2 * n as u32, 1, 0x9C000];
    let out_tcb = [0u32, 0, 0, 2 * n as u32, 1, 0x9C400];
    for k in 0..6 {
        t.c.wr(0x9C200 + k, coef_tcb[k as usize]);
        t.c.wr(0x9C210 + k, data_tcb[k as usize]);
        t.c.wr(0x9C220 + k, out_tcb[k as usize]);
    }
    t.wn("FFTCTL2", (6 << 3) | (4 << 7) | 6); // LOG2VDIM 6, VDIM = N/16, packed in/out
                                              // HWR 7-22 order: reset, start (step 4), then the DMAs (steps 5-7)
    t.wn("FFTCTL1", 1);
    t.wn("FFTCTL1", 2 | 4 | 8);
    t.wn("CPIFFT", (0x9C205 & 0x7FFFF) | (1 << 20)); // first TCB holds coefficients
    assert_eq!(t.rn("FFTDMASTAT") & 2, 0); // waits for the output chain
    t.wn("CPOFFT", 0x9C225 & 0x7FFFF);
    assert_eq!(t.c.rd(0x9C400), 0); // results appear after the computation time
    t.run(100_000_000);
    check_bins(&t, (&x, false), (0x9C400, 1e-4));
    assert_ne!(t.rn("FFTDMASTAT") & 0x20, 0); // output DMA done
}

/// Writes FFT TCBs [CP, B, L, C, M, I] 8 words apart.
struct TcbWriter {
    at: u32,
}

impl TcbWriter {
    // TRLC-LINKS: REQ-SIM-008
    /// A TCB of B, L, C, M, I; its pointer (the TCB's top word, COEFFSEL with `coef`).
    fn put(&mut self, t: &mut T, blcmi: [u32; 5], coef: bool) -> u32 {
        let [b, l, c, m, i] = blcmi;
        for (k, w) in [0, b, l, c, m, i].iter().enumerate() {
            t.c.wr(self.at + k as u32, *w);
        }
        self.at += 8;
        ((self.at - 3) & 0x7FFFF) | if coef { 1 << 20 } else { 0 }
    }
}

const TAU: f64 = 2.0 * std::f64::consts::PI;
const V: usize = 32;
const H: usize = 16;
const N: usize = V * H;
const INB: u32 = 0x92000;
const SP: u32 = 0x92400;
const OUT: u32 = 0x92800;
const VCF: u32 = 0x93000;
const HCF: u32 = 0x93100;
const SCF: u32 = 0x94000;

// TRLC-LINKS: REQ-SIM-008
/// Vertical and horizontal twiddles; the special buffer: column c of the vertical FFTs at
/// complex index c V + k1 gets W_N^(c k1).
fn large_fft_twiddles(t: &mut T) {
    for k in 0..V / 2 {
        put_cf(t, VCF, (k, TAU * k as f64 / V as f64));
    }
    for k in 0..H / 2 {
        put_cf(t, HCF, (k, TAU * k as f64 / H as f64));
    }
    for j in 0..N {
        let (c, k1) = (j / V, j % V);
        put_cf(t, SCF, (j, TAU * (c * k1) as f64 / N as f64));
    }
}

// TRLC-LINKS: REQ-SIM-008
/// The input and output chains of the recipe, linked; their first pointers.
fn large_fft_chains(t: &mut T) -> (u32, u32) {
    let mut w = TcbWriter { at: 0x95000 };
    let n2 = 2 * N as u32;
    let mut ins = vec![
        w.put(t, [0, 0, V as u32 * 2, 1, VCF], true),
        w.put(t, [INB, n2 - 1, n2 - 1, 2 * H as u32, INB], false),
        w.put(t, [0, 0, 1, 1, INB + n2 - 1], false),
    ];
    let mut outs = vec![w.put(t, [0, 0, n2, 1, SP], false)];
    for b in 0..(N / 128) as u32 {
        ins.push(w.put(t, [0, 0, 512, 1, SCF + 512 * b], true));
        ins.push(w.put(t, [0, 0, 256, 1, SP + 256 * b], false));
        outs.push(w.put(t, [0, 0, 256, 1, SP + 256 * b], false));
    }
    ins.push(w.put(t, [0, 0, H as u32 * 2, 1, HCF], true));
    ins.push(w.put(t, [SP, n2 - 1, n2 - 1, 2 * V as u32, SP], false));
    ins.push(w.put(t, [0, 0, 1, 1, SP + n2 - 1], false));
    outs.push(w.put(t, [OUT, n2 - 1, n2 - 1, 2 * V as u32, OUT], false));
    outs.push(w.put(t, [0, 0, 1, 1, OUT + n2 - 1], false));
    // link each chain: the CP word is the TCB's lowest word (top - 5)
    for chain in [&ins, &outs] {
        for k in 0..chain.len() - 1 {
            t.c.wr((0x80000 | (chain[k] & 0x7FFFF)) - 5, chain[k + 1]);
        }
    }
    (ins[0], outs[0])
}

// TRLC-LINKS: REQ-SIM-008
/// N = 512 as V x H = 32 x 16, programmed per the HWR 7-24..7-26 recipe: vertical input with
/// modify 2H over a circular buffer of 2N - 1 plus a count-1 TCB for the last imaginary
/// point, special products with modify 1, horizontal input and output with modify 2V.
#[test]
fn fft_large_recipe_matches_dft() {
    let mut t = T::noboot();
    t.wn("PMCTL1", 2 << 17);
    large_fft_twiddles(&mut t);
    let x: Vec<(f32, f32)> = (0..N)
        .map(|i| {
            (
                (i as f32 * 0.013).sin() + 0.25,
                (i as f32 * 0.071).cos() * 0.5,
            )
        })
        .collect();
    put_signal(&mut t, INB, &x);
    let (icp, ocp) = large_fft_chains(&mut t);
    // LOG2VDIM 5, VDIM 2, LOG2HDIM 4, HDIM 1, NOVER256 2
    t.wn(
        "FFTCTL2",
        (5 << 3) | (2 << 7) | (4 << 12) | (1 << 16) | (2 << 21),
    );
    t.wn("FFTCTL1", 1);
    t.wn("FFTCTL1", 2 | 4 | 8);
    t.wn("CPIFFT", icp);
    t.wn("CPOFFT", ocp);
    t.run(2_000_000_000);
    assert!(t.p.take_log().iter().all(|l| !l.unimpl));
    let worst = check_bins(&t, (&x, true), (OUT, 1e-3));
    assert!(worst < 1e-3);
    assert_ne!(t.rn("FFTDMASTAT") & 0x20, 0);
}
