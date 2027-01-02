// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! SPORT tests: protocols, DMA, interrupts, errors, frame-level board exchange.

use crate::tests::T;
use crate::{word_at, AudioPeer, ExtAudioClock, ResetKind};
use sim_core::signal::AudioFrame;
use sim_core::Ps;
use std::cell::RefCell;
use std::rc::Rc;

type Frames = Rc<RefCell<Vec<AudioFrame>>>;

/// Records transmitted frames; answers receive requests with `gen`.
struct Dev {
    tx: Frames,
    gen: Box<dyn FnMut(Ps, usize, u8) -> AudioFrame>,
}
impl AudioPeer for Dev {
    // TRLC-LINKS: REQ-SIM-008
    fn tx(&mut self, _pin: u8, f: &AudioFrame) {
        self.tx.borrow_mut().push(f.clone());
    }
    // TRLC-LINKS: REQ-SIM-008
    fn rx(&mut self, _pin: u8, r: crate::FrameReq) -> AudioFrame {
        let crate::FrameReq {
            at,
            slots,
            slot_bits,
        } = r;
        (self.gen)(at, slots, slot_bits)
    }
}

// TRLC-LINKS: REQ-SIM-008
fn recorder(t: &mut T, pin: u8) -> Frames {
    let f: Frames = Default::default();
    t.c.audio.push((
        pin,
        Box::new(Dev {
            tx: f.clone(),
            gen: Box::new(|at, n, b| AudioFrame {
                at,
                slots: vec![0; n],
                slot_bits: b,
            }),
        }),
    ));
    f
}

// TRLC-LINKS: REQ-SIM-008
/// SRU field helper: set `width` bits at `shift` of register `addr` to `v`.
fn field(t: &mut T, addr: u32, ((shift, width), v): ((u32, u32), u32)) {
    let m = ((1u32 << width) - 1) << shift;
    let old = t.rd(addr);
    t.wr(addr, (old & !m) | (v << shift));
}

// TRLC-LINKS: REQ-SIM-011, REQ-SIM-050
#[test]
fn sport_i2s_master_tx_dma_frames() {
    let mut t = T::noboot();
    // DAI_PB01_I = SPORT0_DA_O (group D 0x14), PBEN01 = SPORT0_DA_PBEN_O (group F 0x0A)
    field(&mut t, 0x2460, ((0, 7), 0x14));
    field(&mut t, 0x2478, ((0, 6), 0x0A));
    let frames = recorder(&mut t, 1);
    for i in 0..8 {
        t.c.wr(0x9A000 + i, 0x10_0000 * (i + 1) + i);
    }
    t.wn("IISP0A", 0x9A000);
    t.wn("IMSP0A", 1);
    t.wn("CSP0A", 8);
    // CLKDIV = 1 -> SCLK = PCLK/8; FSDIV = 31 -> 32 SCLK per half
    t.wn("DIV0", (31 << 16) | (1 << 1));
    // I2S (OPMODE), MSTR, SLEN 23, SPEN_A, SPTRAN, SDEN_A, DIFS
    t.wn(
        "SPCTL0",
        (1 << 11) | (1 << 10) | (23 << 4) | 1 | (1 << 25) | (1 << 18) | (1 << 15),
    );
    t.run(200_000_000);
    let f = frames.borrow();
    assert!(f.len() >= 4, "{} frames", f.len());
    assert_eq!(f[0].slot_bits, 32);
    assert_eq!(f[0].slots.len(), 2);
    // L_FIRST = 0: right channel first; frame 0 = [L idle, R w0], frame 1 = [w1, w2] ...
    let w = |i: u32| (0x10_0000 * (i + 1) + i) & 0xFF_FFFF;
    assert_eq!(word_at(&f[0], 33, 24), w(0));
    assert_eq!(word_at(&f[1], 1, 24), w(1));
    assert_eq!(word_at(&f[1], 33, 24), w(2));
    assert_eq!(word_at(&f[3], 33, 24), w(6));
    // frame period: 64 SCLK at 75/8 MHz
    let per = f[2].at - f[1].at;
    assert!((per as i64 - 6_826_666).abs() <= 1, "period {per}");
    assert_eq!(t.c.latched[6], 1); // SP0I -> P6I (table A-6), count expired
                                   // eight reads of SPORT0A on IOD0 (group A), none late
    let st = t.p.dma_stats();
    assert_eq!(st.group[crate::dma_grp::A as usize].grants, 8);
    assert_eq!(st.sport_tx_late, 0);
}

// TRLC-LINKS: REQ-SIM-011, REQ-SIM-050
#[test]
fn sport_disabled_after_its_last_word() {
    // SPORT0 as an I2S master (32 SCLK per half, SCLK = PCLK/8) with the interrupt after the
    // last bit of the last word (ETDINTEN, HWR 11-54): a program that clears SPEN on this
    // interrupt, before the next frame sync, has sent all its words
    let mut t = T::noboot();
    field(&mut t, 0x2460, ((0, 7), 0x14));
    field(&mut t, 0x2478, ((0, 6), 0x0A));
    let frames = recorder(&mut t, 1);
    for i in 0..3 {
        t.c.wr(0x9A000 + i, 0x11_1111 * (i + 1));
    }
    t.wn("IISP0A", 0x9A000);
    t.wn("IMSP0A", 1);
    t.wn("CSP0A", 3);
    t.wn("DIV0", (31 << 16) | (1 << 1));
    let ctl = (1 << 11) | (1 << 10) | (23 << 4) | 1 | (1 << 25) | (1 << 15);
    t.wn("SPCTL0", ctl | (1 << 18));
    // frame 0 = [idle, w0], frame 1 = [w1, w2]: w2 ends 7 SCLK before the frame does; one SCLK
    // is 8 PCLK at 75 MHz
    let sclk = 8 * 1_000_000_000_000u64 / 75_000_000;
    while frames.borrow().is_empty() {
        t.run(1000);
    }
    t.run(59 * sclk);
    assert_eq!(frames.borrow().len(), 1);
    t.wn("SPCTL0", 0);
    t.run(100_000_000);
    let f = frames.borrow();
    assert_eq!(f.len(), 2);
    assert_eq!(f[1].slots.len(), 2);
    let words = (word_at(&f[1], 1, 24), word_at(&f[1], 33, 24));
    assert_eq!(words, (0x22_2222, 0x33_3333));
}

// TRLC-LINKS: REQ-SIM-011, REQ-SIM-050
#[test]
fn sport_disabled_within_a_word() {
    // the bits not yet shifted out never reach the pin
    let mut t = T::noboot();
    field(&mut t, 0x2460, ((0, 7), 0x14));
    field(&mut t, 0x2478, ((0, 6), 0x0A));
    let frames = recorder(&mut t, 1);
    t.wn("DIV0", (31 << 16) | (1 << 1));
    let a = t.p.reg_addr("TXSP0A").unwrap();
    let ctl = (1 << 11) | (1 << 10) | (23 << 4) | 1 | (1 << 25) | (1 << 15);
    t.wn("SPCTL0", ctl);
    t.wr(a, 0xFF_FFFF);
    t.wr(a, 0xFF_FFFF);
    let sclk = 8 * 1_000_000_000_000u64 / 75_000_000;
    while frames.borrow().is_empty() {
        t.run(1000);
    }
    t.run(12 * sclk);
    t.wn("SPCTL0", 0);
    let f = frames.borrow();
    let w = word_at(&f[1], 1, 24);
    assert!(
        w.leading_ones() == 0 && w.count_ones() <= 12 && w >> 14 == 0x3FF,
        "{w:#x}"
    );
}

// TRLC-LINKS: REQ-SIM-008
/// SPORT0 A sends two buffers of eight words in a chain, for ever: the first four frames.
fn chained_frames(t: &mut T) -> Vec<AudioFrame> {
    let frames = recorder(t, 1);
    field(t, 0x2460, ((0, 7), 0x14));
    field(t, 0x2478, ((0, 6), 0x0A));
    for i in 0..16 {
        t.c.wr(0x9A000 + i, 0x10_0000 + i);
    }
    // TCBs {CP, C, IM, II}; a chain pointer addresses II
    for (tcb, next, first) in [(0x9A020, 0x9A033, 0x9A000), (0x9A030, 0x9A023, 0x9A008)] {
        for (at, v) in (tcb..).zip([next & 0x7_FFFF, 8, 1, first]) {
            t.c.wr(at, v);
        }
    }
    t.wn("DIV0", (31 << 16) | (1 << 1));
    t.wn("CPSP0A", 0x9A023 & 0x7_FFFF);
    // I2S, MSTR, SLEN 23, SPEN_A, SPTRAN, DIFS, SDEN_A, SCHEN_A
    let i2s = (1 << 11) | (1 << 10) | (23 << 4) | 1 | (1 << 25) | (1 << 15);
    t.wn("SPCTL0", i2s | (1 << 18) | (1 << 19));
    t.run(40_000_000);
    let f = frames.borrow();
    f.iter().take(4).cloned().collect()
}

/// Every reset of the chip ends the DMA (HWR table 24-1, "Peripherals"; SPCTL, the counts and the
/// chain pointers are 0 after it, appendix B): at whatever word of the chain it comes, the port
/// starts after it as it did the first time, with the first word of the first buffer.
// TRLC-LINKS: REQ-SIM-008
#[test]
fn a_reset_ends_the_dma_of_a_sport() {
    let slots = |f: &[AudioFrame]| f.iter().map(|f| f.slots.clone()).collect::<Vec<_>>();
    let mut t = T::noboot();
    let first = slots(&chained_frames(&mut t));
    assert_eq!(first.len(), 4);
    assert!(first.iter().flatten().any(|w| *w != 0));
    let kinds = [ResetKind::PowerOn, ResetKind::Soft, ResetKind::Running];
    for (step, kind) in (0..64).zip(kinds.into_iter().cycle()) {
        t.run(853_333 * step);
        t.p.reset(kind, &mut t.c);
        t.c.audio.clear();
        assert_eq!(
            slots(&chained_frames(&mut t)),
            first,
            "restart {step}, {kind:?}"
        );
    }
}

/// After reset SRU_PBEN0 to 3 tie the enables of DAI pins to the serial ports (HWR appendix B):
/// DAI5 is driven by SPORT1's channel A as soon as that port transmits, without any routing.
// TRLC-LINKS: REQ-SIM-110
#[test]
fn a_transmitting_sport_drives_its_reset_pin() {
    let spctl = (1 << 11) | (1 << 10) | (23 << 4) | 1 | (1 << 25);
    let driven = |cleared: bool| {
        let mut t = T::noboot();
        if cleared {
            (0x2478..0x247C).for_each(|r| t.wr(r, 0));
        }
        t.wn("DIV1", (31 << 16) | (1 << 1));
        t.wn("SPCTL1", spctl);
        t.run(20_000_000);
        let pins = t.p.driven_pins().into_iter();
        pins.map(|p| p.pin).collect::<Vec<_>>()
    };
    let at_reset = driven(false);
    assert!(at_reset.contains(&"DAI5".to_string()), "{at_reset:?}");
    let cleared = driven(true);
    assert!(!cleared.iter().any(|p| p.starts_with("DAI")), "{cleared:?}");
}

// TRLC-LINKS: REQ-SIM-008
/// The 32 bits of `w`, MSB first, from bit `p0` of `bits` (those that fit).
fn put_word(bits: &mut [bool], p0: usize, w: u32) {
    for k in 0..32 {
        if let Some(b) = bits.get_mut(p0 + k) {
            *b = w >> (31 - k) & 1 != 0;
        }
    }
}

// TRLC-LINKS: REQ-SIM-011, REQ-SIM-050
#[test]
fn sport_tdm_slave_rx_from_external_clock() {
    let mut t = T::noboot();
    // SPORT1: CLK_I = DAI_PB02_O (group A 1), FS_I = DAI_PB03_O (group C 2),
    // DA_I = DAI_PB04_O (group B 3)
    field(&mut t, 0x2430, ((5, 5), 1));
    field(&mut t, 0x2450, ((5, 5), 2));
    field(&mut t, 0x2440, ((12, 6), 3));
    // the codec: 8 slots of 32 bits, MFD 1 (one bit delay), slot i word = 0xA0000000 + i
    let gen = |at: Ps, n: usize, b: u8| {
        assert_eq!((n, b), (8, 32));
        let mut bits = vec![false; 256];
        for i in 0..8u32 {
            put_word(&mut bits, 1 + 32 * i as usize, 0xA000_0000u32 + i);
        }
        bits[0] = true; // LSB of the previous frame's slot 7 (one bit delay)
        let slots = bits
            .chunks(32)
            .map(|c| {
                c.iter()
                    .enumerate()
                    .fold(0u32, |w, (i, &x)| w | (x as u32) << (31 - i))
            })
            .collect();
        AudioFrame {
            at,
            slots,
            slot_bits: 32,
        }
    };
    t.c.audio.push((
        4,
        Box::new(Dev {
            tx: Default::default(),
            gen: Box::new(gen),
        }),
    ));
    t.p.set_audio_clock(
        crate::AudioClockPins {
            fs: 3,
            clk: Some(2),
        },
        Some(ExtAudioClock::from_rate(1_000_000, 48_000, 256)),
        &mut t.c,
    );
    t.wn("SP1CS0", 0xFF);
    t.wn("IISP1A", 0x9B000);
    t.wn("IMSP1A", 1);
    t.wn("CSP1A", 16);
    // multichannel receive: SLEN 31, SDEN_A; SPMCTL: MCEA, MFD 1, NCH 7
    t.wn("SPCTL1", (31 << 4) | (1 << 18));
    t.wn("SPMCTL1", 1 | (1 << 1) | (7 << 5));
    t.run(1_000_000_000);
    // the first frame whose slot 0 starts after enable + 3 SCLK is received completely
    let got: Vec<u32> = (0..16).map(|i| t.c.rd(0x9B000 + i)).collect();
    let want: Vec<u32> = (0..16).map(|i| 0xA000_0000 + (i % 8)).collect();
    assert_eq!(got, want);
    assert_eq!(t.c.latched[3], 1); // SP1I -> P3I
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn sport_core_tx_interrupt_underflow_and_error_registers() {
    let mut t = T::noboot();
    // standard serial master, 16-bit, ICLK, IFS, FSR, DIFS, SPTRAN, SPEN_A; FSDIV 15 CLKDIV 3
    t.wn("DIV2", (15 << 16) | (3 << 1));
    t.wn("SPERRCTL2", 1); // DERRA_EN
    t.wn(
        "SPCTL2",
        1 | (15 << 4) | (1 << 10) | (1 << 13) | (1 << 14) | (1 << 15) | (1 << 25),
    );
    // empty transmit buffer: core service request (SP2I -> P7I level, table A-6)
    assert!(t.c.line[7]);
    assert_eq!(t.rn("SPCTL2") >> 30, 0);
    let a = t.p.reg_addr("TXSP2A").unwrap();
    t.wr(a, 0x1234);
    t.wr(a, 0x5678);
    assert_eq!(t.rn("SPCTL2") >> 30, 3); // full
    assert!(!t.c.line[7]);
    assert!(t.p.iop_stall(a, true)); // core would hang on a third write
    t.run(100_000_000);
    // both words sent, then underflow: DERR_A, SPERRSTAT SP2_DERRA (bit 4), SPERRI
    assert_ne!(t.rn("SPCTL2") & (1 << 29), 0);
    assert_ne!(t.rn("SPERRCTL2") & (1 << 4), 0);
    assert_eq!(t.rn("SPERRSTAT"), 1 << 4);
    assert!(t.c.sperri);
    // RW1C clears the status, SPERRSTAT and SPEN_A (HWR 11-55)
    t.wn("SPERRCTL2", 1 | (1 << 4));
    assert_eq!(t.rn("SPERRSTAT"), 0);
    assert!(!t.c.sperri);
    assert_eq!(t.rn("SPCTL2") & 1, 0);
    assert_eq!(t.rn("SPCTL2") & (1 << 29), 0);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn sport_error_clear_flushes_a_multichannel_transmitter() {
    // clearing the error status resets MCEA (HWR 11-57), which flushes the buffer: enabled
    // again, the first word is the program's, not the second half of the repeated one
    let mut t = T::noboot();
    field(&mut t, 0x2460, ((0, 7), 0x14));
    field(&mut t, 0x2478, ((0, 6), 0x0A));
    let frames = recorder(&mut t, 1);
    t.wn("SPERRCTL0", 1); // DERRA_EN
    t.wn("SP0CS0", 0xF);
    t.wn("DIV0", (63 << 16) | (1 << 1)); // 64 SCLK: 4 channels of 16 bits
                                         // SLEN 15, PACK, ICLK, IFS, SPTRAN; MCEA, MFD 1, NCH 3
    let ctl = (15 << 4) | (1 << 9) | (1 << 10) | (1 << 14) | (1 << 25);
    let mcm = 1 | (1 << 1) | (3 << 5);
    let a = t.p.reg_addr("TXSP0A").unwrap();
    t.wn("SPCTL0", ctl);
    t.wn("SPMCTL0", mcm);
    t.wr(a, 0x2222_1111);
    while t.rn("SPERRCTL0") & (1 << 4) == 0 {
        t.run(1000);
    }
    t.wn("SPERRCTL0", 1 | (1 << 4));
    assert_eq!(t.rn("SPMCTL0") & 1, 0);
    let before = frames.borrow().len();
    t.wn("SPMCTL0", mcm);
    t.wr(a, 0x4444_3333);
    t.wr(a, 0x6666_5555);
    t.run(20_000_000);
    let f = frames.borrow();
    let words: Vec<u32> = (0..4)
        .map(|k| word_at(&f[before], 1 + 16 * k, 16))
        .collect();
    assert_eq!(words, [0x3333, 0x4444, 0x5555, 0x6666]);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn sport_disabled_before_the_last_word_interrupt() {
    // ETDINTEN: a DMA stopped before its last word is out has no interrupt left for the next
    // use of the channel
    let mut t = T::noboot();
    t.c.wr(0x9A000, 0x1234);
    t.c.wr(0x9A001, 0x5678);
    t.wn("IISP0A", 0x9A000);
    t.wn("IMSP0A", 1);
    t.wn("CSP0A", 2);
    t.wn("DIV0", (15 << 16) | (3 << 1));
    t.wn("SPCTLN0", 1 << 1); // ETDINTEN
                             // standard serial master of 16-bit words, DIFS
    let ctl = 1 | (15 << 4) | (1 << 10) | (1 << 13) | (1 << 14) | (1 << 15) | (1 << 25);
    t.wn("SPCTL0", ctl | (1 << 18));
    t.run(1_000_000); // count expired, the first word is still being shifted
    assert_eq!((t.rn("CSP0A"), t.c.latched[6]), (0, 0));
    t.wn("SPCTL0", 0);
    t.wn("SPCTL0", ctl);
    let a = t.p.reg_addr("TXSP0A").unwrap();
    t.wr(a, 0x9ABC);
    t.run(20_000_000);
    assert_eq!(t.c.latched[6], 0);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-050
#[test]
fn sport_internal_loopback_std_mode_and_packing() {
    let mut t = T::noboot();
    // SPORT1 CLK_I = SPORT0_CLK_O (group A 0x14), FS_I = SPORT0_FS_O (group C 0x14),
    // DA_I = SPORT0_DA_O (group B 0x14)
    field(&mut t, 0x2430, ((5, 5), 0x14));
    field(&mut t, 0x2450, ((5, 5), 0x14));
    field(&mut t, 0x2440, ((12, 6), 0x14));
    // receiver first: 16-bit, PACK, sign extend, SPEN_A, external clock/FS
    t.wn("SPCTL1", 1 | (1 << 1) | (15 << 4) | (1 << 9) | (1 << 13));
    t.wn("DIV0", (15 << 16) | (1 << 1));
    let tx = (1 << 25) | 1 | (15 << 4) | (1 << 9) | (1 << 10) | (1 << 13) | (1 << 14) | (1 << 15);
    t.wn("SPCTL0", tx);
    let a = t.p.reg_addr("TXSP0A").unwrap();
    t.wr(a, 0x8001_7FFE); // packed: 0x7FFE then 0x8001
    t.run(30_000_000);
    let rx = t.p.reg_addr("RXSP1A").unwrap();
    assert_ne!(t.rn("SPCTL1") >> 30, 0);
    // sign-extended 16-bit halves re-packed: low half first
    assert_eq!(t.rd(rx), 0x8001_7FFE);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn sport_mulaw_transmit_compression() {
    let mut t = T::noboot();
    field(&mut t, 0x2460, ((0, 7), 0x14));
    field(&mut t, 0x2478, ((0, 6), 0x0A));
    let frames = recorder(&mut t, 1);
    t.wn("DIV0", (7 << 16) | (1 << 1));
    // standard, 8-bit, DTYPE = 10 (µ-law), master, FSR, DIFS, late FS (data with the FS)
    t.wn(
        "SPCTL0",
        1 | (2 << 1)
            | (7 << 4)
            | (1 << 10)
            | (1 << 13)
            | (1 << 14)
            | (1 << 15)
            | (1 << 17)
            | (1 << 25),
    );
    let a = t.p.reg_addr("TXSP0A").unwrap();
    t.wr(a, 0); // linear 0 -> 0xFF
    t.run(3_000_000);
    let f = frames.borrow();
    assert!(!f.is_empty());
    assert_eq!(word_at(&f[0], 0, 8), 0xFF);
}

// TRLC-LINKS: REQ-SIM-011, REQ-SIM-050
#[test]
fn pcg_clocks_an_i2s_slave_sport() {
    let mut t = T::noboot();
    // PCG A from CLKIN (25 MHz): CLKDIV 4 (6.25 MHz SCLK), FSDIV 256 (97.656 kHz), phase 2
    t.wn("PCG_CTLA1", 4 | (2 << 20));
    t.wn("PCG_CTLA0", 256 | (1 << 31) | (1 << 30));
    assert!(
        (t.p.pcg_clk_period(0)
            .map(|(n, d)| d as f64 * 1e12 / n as f64)
            .unwrap()
            - 6.25e6)
            .abs()
            < 1.0
    );
    // SPORT2 I2S slave: CLK_I = PCG_CLKA_O (group A 0x1C), FS_I = PCG_FSA_O (group C 0x1C)
    field(&mut t, 0x2430, ((10, 5), 0x1C));
    field(&mut t, 0x2450, ((10, 5), 0x1C));
    // DAI_PB05 = SPORT2_DA_O (group D 0x18), PBEN05 = SPORT2_DA_PBEN (group F 0x12)
    field(&mut t, 0x2461, ((0, 7), 0x18));
    field(&mut t, 0x2478, ((24, 6), 0x12));
    let frames = recorder(&mut t, 5);
    t.wn("SPCTL2", (1 << 11) | (31 << 4) | 1 | (1 << 25) | (1 << 15));
    let a = t.p.reg_addr("TXSP2A").unwrap();
    t.wr(a, 0x1111_1111);
    t.wr(a, 0x2222_2222);
    t.run(100_000_000);
    let f = frames.borrow();
    assert!(f.len() >= 3);
    assert_eq!(f[0].slots.len(), 2);
    assert_eq!(f[0].slot_bits, 32);
    let per = f[2].at - f[1].at;
    assert_eq!(per, 10_240_000); // 256 / 25 MHz
                                 // canonical frame start = word select falling edge: rise at t0 - 2 + k*256 input clocks,
                                 // falling 128 input clocks later
    let t0_plus = (f[1].at as i64 - 3 * 40_000 + 2 * 40_000 - 128 * 40_000).rem_euclid(10_240_000);
    assert_eq!(t0_plus, 0, "frame start phase");
    assert_eq!(word_at(&f[0], 33, 31), 0x1111_1111 >> 1);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
#[test]
fn pcgs_that_feed_each_other_have_no_clock() {
    // PCG_EXTA_I = PCG_CLKB_O, PCG_EXTB_I = PCG_CLKA_O (SRU_CLK4, group A 29 and 28); both on
    // their external input, clocking SPORT2 as a slave: reported, no frames
    let mut t = T::noboot();
    field(&mut t, 0x2434, ((0, 10), 28 << 5 | 29));
    t.wn("PCG_CTLA1", 4 | (1 << 31));
    t.wn("PCG_CTLB1", 4 | (1 << 31));
    t.wn("PCG_CTLA0", 256 | (3 << 30));
    t.wn("PCG_CTLB0", 256 | (3 << 30));
    field(&mut t, 0x2430, ((10, 5), 0x1C));
    field(&mut t, 0x2450, ((10, 5), 0x1C));
    t.wn("SPCTL2", (1 << 11) | (31 << 4) | 1 | (1 << 25) | (1 << 15));
    t.run(1_000_000);
    let log = t.p.take_log();
    assert!(log.iter().any(|l| l.unimpl && l.msg.contains("own output")));
    // PCG B on CLKIN again: the chain has a source, 25 MHz / 4 / 4
    t.wn("PCG_CTLB1", 4);
    let (n, d) = t.p.pcg_clk_period(0).unwrap();
    assert_eq!(n / d, 640_000);
}

// TRLC-LINKS: REQ-SIM-050
#[test]
fn asrc_converts_44k1_to_48k_through_sports() {
    let mut t = T::noboot();
    let fin = 44_100u64;
    asrc_input(&mut t, fin);
    asrc_output(&mut t);
    // the input is soft-unmuted over 4096 input frames after enabling (HWR 13-23)
    t.run(100_000_000_000);
    assert_eq!(t.rn("SRCRAT0") & 0x8000, 0); // MUTE_OUT released after 4096 frames
                                             // SPORT1 I2S slave receiver, 32-bit words, DMA 2048 words
    t.wn("IISP1A", 0x9A000);
    t.wn("IMSP1A", 1);
    t.wn("CSP1A", 2048);
    t.wn("SPCTL1", (1 << 11) | (31 << 4) | 1 | (1 << 18));
    t.run(25_000_000_000); // 25 ms
    check_asrc_sine(&mut t, fin);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
#[test]
fn asrc_mute_out_interrupts_when_it_ends() {
    // DAI_IMASK_FE: the interrupt on leaving mute, 4096 input frames after enabling (HWR
    // 13-17), without any access to the converter in between
    let mut t = T::noboot();
    asrc_input(&mut t, 44_100);
    t.wn("DAI_IMASK_FE", 1 << 18);
    asrc_output(&mut t);
    let ms = 1_000_000_000;
    t.run(92 * ms);
    assert_eq!(t.rn("DAI_IRPTL_L"), 0);
    t.run(ms);
    assert_eq!(t.rn("DAI_IRPTL_L"), 1 << 18);
    assert_eq!(t.rn("SRCRAT0") & 0x8000, 0);
}

// TRLC-LINKS: REQ-SIM-008
/// A 1 kHz sine at 44.1 kHz, I2S, 64 bits/frame, from a board ADC on DAI pin 4, clocks on
/// pins 2 (SCLK) and 3 (LRCLK); SRC0 input port slave to them.
fn asrc_input(t: &mut T, fin: u64) {
    let gen = move |at: Ps, n: usize, b: u8| {
        let ts = at as f64 * 1e-12;
        let v = (0.5 * (2.0 * std::f64::consts::PI * 1000.0 * ts).sin() * 8_388_607.0) as i32
            as u32
            & 0xFF_FFFF;
        let mut slots = vec![0u32; n];
        // I2S: data one bit after the word select edge, 24 bits, left and right equal
        slots[0] = v << 7;
        slots[1] = v << 7;
        AudioFrame {
            at,
            slots,
            slot_bits: b,
        }
    };
    t.c.audio.push((
        4,
        Box::new(Dev {
            tx: Default::default(),
            gen: Box::new(gen),
        }),
    ));
    t.p.set_audio_clock(
        crate::AudioClockPins {
            fs: 3,
            clk: Some(2),
        },
        Some(ExtAudioClock::from_rate(0, fin, 64)),
        &mut t.c,
    );
    // SRU: SRC0_CLK_IP = PB02 (A 1), SRC0_FS_IP = PB03 (C 2), SRC0_DAT_IP = PB04 (B 3)
    field(t, 0x2431, ((0, 5), 1));
    field(t, 0x2451, ((0, 5), 2));
    field(t, 0x2442, ((12, 6), 3));
}

// TRLC-LINKS: REQ-SIM-008
/// SRC0's output port and SPORT1, clocked by PCG A at 48 kHz-ish from CLKIN 25 MHz (CLKDIV
/// 8, FSDIV 512: 48.828 kHz, 64 bits/frame); SRC0 enabled (I2S in and out, 24 bits).
fn asrc_output(t: &mut T) {
    // SRC0_CLK_OP = PCG_CLKA (A 0x1C), SRC0_FS_OP = PCG_FSA (C 0x1C)
    t.wn("PCG_CTLA1", 8 | (4 << 20));
    t.wn("PCG_CTLA0", 512 | (3 << 30));
    field(t, 0x2431, ((5, 5), 0x1C));
    field(t, 0x2451, ((5, 5), 0x1C));
    // SPORT1 receives SRC0's output: CLK/FS from PCG A, DA_I = SRC0_DAT_OP_O (group B 0x20)
    field(t, 0x2430, ((5, 5), 0x1C));
    field(t, 0x2450, ((5, 5), 0x1C));
    field(t, 0x2440, ((12, 6), 0x20));
    t.wn("SRCMUTE", 1); // manual muting: MUTE_IN not tied to MUTE_OUT
    t.wn("SRCCTL0", (1 << 2) | (1 << 10) | (1 << 15));
}

// TRLC-LINKS: REQ-SIM-008
/// The received left samples are a 1 kHz sine at 48.8 kHz of amplitude ~0.5, and the ratio
/// register holds fsout/fsin.
fn check_asrc_sine(t: &mut T, fin: u64) {
    let fout = 25_000_000.0 / 512.0;
    let vals: Vec<f64> = (0..1024)
        .map(|i| ((t.c.rd(0x9A000 + 2 * i) as i32) >> 8) as f64 / 8_388_608.0)
        .collect();
    let tail = &vals[600..1000];
    let peak = tail.iter().cloned().fold(0.0f64, |a, b| a.max(b.abs()));
    assert!((peak - 0.5).abs() < 0.02, "peak {peak}");
    // zero crossings: about 2 per period of 1 kHz
    let zc = tail
        .windows(2)
        .filter(|w| w[0] < 0.0 && w[1] >= 0.0)
        .count();
    let expect = 400.0 / fout * 1000.0;
    assert!(
        (zc as f64 - expect).abs() <= 1.0,
        "zero crossings {zc} vs {expect}"
    );
    // ratio register: fsout/fsin in 4.11
    let r = t.rn("SRCRAT0") & 0x7FFF;
    assert!(
        (r as f64 / 2048.0 - fout / fin as f64).abs() < 0.002,
        "ratio {r:#x}"
    );
}

// TRLC-LINKS: REQ-SIM-008
/// A 48 kHz I2S source with 64 bits per frame (0x123456, 0xABCDEF) on IDP channel 2.
fn idp_channel2_from_pins(t: &mut T) {
    // IDP channel 2 from DAI pins: CLK = PB02 (group A 1, SRU_CLK2 bits 24-20... IDP_CLK2 at
    // SRU_CLK2 bits 29-25), FS = PB03 (group C 2, SRU_FS2 bits 29-25), DAT = PB04 (group B 3,
    // SRU_DAT4 bits 23-18)
    field(t, 0x2432, ((25, 5), 1));
    field(t, 0x2452, ((25, 5), 2));
    field(t, 0x2444, ((18, 6), 3));
    let gen = |at: Ps, n: usize, b: u8| {
        let mut slots = vec![0u32; n];
        slots[0] = 0x123456 << 7; // I2S: left 0x123456 one bit after the edge
        slots[1] = 0xABCDEF << 7;
        AudioFrame {
            at,
            slots,
            slot_bits: b,
        }
    };
    t.c.audio.push((
        4,
        Box::new(Dev {
            tx: Default::default(),
            gen: Box::new(gen),
        }),
    ));
    t.p.set_audio_clock(
        crate::AudioClockPins {
            fs: 3,
            clk: Some(2),
        },
        Some(ExtAudioClock::from_rate(0, 48_000, 64)),
        &mut t.c,
    );
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-050
#[test]
fn idp_channel_core_fifo_and_dma() {
    let mut t = T::noboot();
    idp_channel2_from_pins(&mut t);
    // I2S 24-bit on channel 2, only channel 2 enabled, NSET = 1
    t.wn("IDP_CTL1", 1 << 2);
    t.wn("IDP_CTL0", 1 | (1 << 7) | (1 << (8 + 3 * 2)));
    t.wn("DAI_IMASK_RE", 1 << 8);
    t.run(100_000_000); // ~4.8 frames
    let st = t.rn("DAI_STAT0") >> 28;
    assert!(st >= 2);
    assert!(t.c.line[12] || t.c.line[0]); // IDP_FIFO_GTN on the DAI SIC
    let l = t.rn("IDP_FIFO");
    let r = t.rn("IDP_FIFO");
    assert_eq!(l, 0x1234_5600 | 8 | 2);
    assert_eq!(r, 0xABCD_EF00 | 2);
    // DMA: 4 words to 0x9B800, channel bits cleared
    t.wn("IDP_CTL0", 0); // disable flushes
    t.wn("IDP_DMA_I2", 0x9B800);
    t.wn("IDP_DMA_M2", 1);
    t.wn("IDP_DMA_C2", 4);
    t.wn("IDP_CTL1", (1 << 2) | (1 << 10));
    t.wn("IDP_CTL0", (1 << 5) | (1 << 7) | (1 << (8 + 3 * 2)));
    t.run(100_000_000);
    let got: Vec<u32> = (0..4).map(|i| t.c.rd(0x9B800 + i)).collect();
    assert_eq!(got, [0x1234_5608, 0xABCD_EF00, 0x1234_5608, 0xABCD_EF00]);
    // data of a channel whose DMA is finished is ignored (HWR 12-22, 12-23): no FIFO words, no
    // overflow
    t.run(200_000_000);
    assert_eq!(t.rn("DAI_STAT0"), 0);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-041
#[test]
fn routing_of_other_signals_leaves_the_audio_stream_alone() {
    // a routing write that changes no clock of the IDP channel or the S/PDIF transmitter must
    // not cost them the frame in progress; PBEN20 toggles once per frame
    let run = |writes: bool| -> (usize, usize) {
        let mut t = T::noboot();
        // PBEN02..PBEN04 = LOW: by default SPORT0 drives these pins
        field(&mut t, 0x2478, ((6, 18), 0));
        idp_channel2_from_pins(&mut t);
        let frames = spdif_transmitter(&mut t);
        t.wn("IDP_DMA_I2", 0x9B800);
        t.wn("IDP_DMA_M2", 1);
        t.wn("IDP_DMA_C2", 64);
        t.wn("IDP_CTL1", (1 << 2) | (1 << 10));
        t.wn("IDP_CTL0", (1 << 5) | (1 << 7) | (1 << (8 + 3 * 2)));
        for k in 0..20 {
            t.run(1_000_000_000_000 / 48_000);
            if writes {
                field(&mut t, 0x247B, ((24, 6), k % 2));
            }
        }
        let n = frames.borrow().len();
        (64 - t.rn("IDP_DMA_C2") as usize, n)
    };
    let quiet = run(false);
    assert!(quiet.0 >= 36 && quiet.1 >= 18, "{quiet:?}");
    assert_eq!(run(true), quiet);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn right_justified_words_longer_than_the_channel() {
    // HWR 12-6: frames are 64 bits. A shorter one has fewer bits than a 24-bit right-justified
    // word: the missing upper bits read 0, in the IDP and in the ASRC's input port
    let bits: Vec<bool> = (0..64).map(|k| k % 3 == 0).collect();
    let all = |a: usize, b: usize| (a..b).fold(0u32, |w, k| w << 1 | u32::from(k % 3 == 0));
    let word = crate::idp::right_justified;
    assert_eq!(word(&bits, (0, 32), 24), all(8, 32));
    assert_eq!(word(&bits, (32, 64), 24), all(40, 64));
    assert_eq!(word(&bits[..32], (0, 16), 24), all(0, 16));
    assert_eq!(word(&bits[..32], (16, 32), 24), all(16, 32));
    let mut t = T::noboot();
    idp_channel2_from_pins(&mut t);
    let (pins, clock) = (
        crate::AudioClockPins {
            fs: 3,
            clk: Some(2),
        },
        ExtAudioClock::from_rate(0, 48_000, 32),
    );
    t.p.set_audio_clock(pins, Some(clock), &mut t.c);
    t.wn("IDP_CTL1", 1 << 2);
    t.wn("IDP_CTL0", (1 << 7) | (4 << (8 + 3 * 2)));
    t.run(50_000_000);
    assert_ne!(t.rn("DAI_STAT0") >> 28, 0);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn idp_overflow_bits_stay_until_cleared() {
    // HWR 12-23: sticky, cleared by IDP_CLROVR; clearing IDP_EN flushes the FIFO (A-175)
    let mut t = T::noboot();
    idp_channel2_from_pins(&mut t);
    let ctl0 = (1 << 7) | (1 << (8 + 3 * 2));
    t.wn("IDP_CTL1", 1 << 2);
    t.wn("IDP_CTL0", ctl0);
    t.run(200_000_000);
    assert_eq!(t.rn("DAI_STAT0"), 8 << 28 | 1 << 10);
    t.wn("IDP_CTL0", 0);
    assert_eq!(t.rn("DAI_STAT0"), 1 << 10);
    t.wn("IDP_CTL0", 1 << 6);
    assert_eq!(t.rn("DAI_STAT0"), 0);
}

// TRLC-LINKS: REQ-SIM-050
#[test]
fn spdif_receiver_feeds_sport_and_transmitter_sends_frames() {
    let mut t = T::noboot();
    spdif_receiver(&mut t);
    t.run(200_000_000);
    // 24-bit audio then V, U, C, block start in the 32-bit I2S word (HWR 14-15)
    // L_FIRST = 0: the right channel comes first (table 11-5)
    assert_eq!(t.c.rd(0x9A400), 0x0F0F_0F00);
    assert_eq!(t.c.rd(0x9A401), 0x6543_2180);
    assert_eq!(t.rn("DIRSTAT") & (1 << 4), 0); // not locked yet (one block of lock time)
    t.run(5_000_000_000);
    assert_ne!(t.rn("DIRSTAT") & (1 << 4), 0); // locked
    let frames = spdif_transmitter(&mut t);
    t.run(200_000_000);
    let f = frames.borrow();
    assert!(!f.is_empty());
    assert!(f
        .iter()
        .any(|fr| fr.slots[0] >> 8 == 0x112233 || fr.slots[1] >> 8 == 0x112233));
}

// TRLC-LINKS: REQ-SIM-008
/// DIR_I = DAI_PB06 (group B 5, SRU_DAT5 bits 29-24), a stream at 48 kHz declared on pin 6;
/// SPORT1 an I2S slave on DIR_CLK_O (group A 0x1A), DIR_FS_O (group C 0x1A), DIR_DAT_O (B
/// 0x28) with DMA.
fn spdif_receiver(t: &mut T) {
    field(t, 0x2445, ((24, 6), 5));
    t.p.set_audio_clock(
        crate::AudioClockPins { fs: 6, clk: None },
        Some(ExtAudioClock::from_rate(0, 48_000, 64)),
        &mut t.c,
    );
    let gen = |at: Ps, n: usize, b: u8| {
        assert_eq!((n, b), (2, 32));
        AudioFrame {
            at,
            slots: vec![0x654321 << 8 | 4, 0x0F0F0F << 8],
            slot_bits: b,
        }
    };
    t.c.audio.push((
        6,
        Box::new(Dev {
            tx: Default::default(),
            gen: Box::new(gen),
        }),
    ));
    field(t, 0x2430, ((5, 5), 0x1A));
    field(t, 0x2450, ((5, 5), 0x1A));
    field(t, 0x2440, ((12, 6), 0x28));
    t.wn("IISP1A", 0x9A400);
    t.wn("IMSP1A", 1);
    t.wn("CSP1A", 4);
    t.wn("SPCTL1", (1 << 11) | (31 << 4) | 1 | (1 << 18));
}

// TRLC-LINKS: REQ-SIM-008
/// The transmitter: SPORT0 I2S master -> DIT, DIT_O on DAI_PB07; the recorder of pin 7.
fn spdif_transmitter(t: &mut T) -> Frames {
    field(t, 0x2432, ((10, 5), 0x14)); // DIT_CLK_I = SPORT0_CLK_O
    field(t, 0x2452, ((10, 5), 0x14)); // DIT_FS_I = SPORT0_FS_O
    field(t, 0x2444, ((0, 6), 0x14)); // DIT_DAT_I = SPORT0_DA_O
    field(t, 0x2461, ((14, 7), 0x45)); // DAI_PB07_I = DIT_O
    field(t, 0x2479, ((6, 6), 1)); // PBEN07 = HIGH
    let frames = recorder(t, 7);
    t.wn("DITCHANA0", 1); // channel status bit 0 of the block
    t.wn("DITCTL", 1 | (1 << 6)); // enabled, I2S input
    t.wn("DIV0", (31 << 16) | (5 << 1));
    let a = t.p.reg_addr("TXSP0A").unwrap();
    t.wn(
        "SPCTL0",
        (1 << 11) | (1 << 10) | (23 << 4) | 1 | (1 << 25) | (1 << 15),
    );
    for _ in 0..2 {
        t.wr(a, 0x112233);
    }
    frames
}

/// A parallel source: sample k carries 0x100 + k in bits 19-4; held every fourth edge.
struct Par(u32);
impl crate::PdapPeer for Par {
    // TRLC-LINKS: REQ-SIM-008
    fn sample(&mut self, _at: Ps) -> (u32, bool) {
        self.0 += 1;
        let hold = self.0.is_multiple_of(4);
        ((0x100 + self.0) << 4, hold)
    }
}

// TRLC-LINKS: REQ-SIM-008
// PDAP on IDP channel 0: packing by 2 with hold, DMA to memory (12-10..12-13).
#[test]
fn pdap_packing_by_2_with_hold_and_dma() {
    let mut t = T::noboot();
    // PDAP_CLK_I = IDP_CLK0 (SRU_CLK2 bits 19-15) from PB01, a 1 MHz pin clock
    field(&mut t, 0x2432, ((15, 5), 0));
    t.p.set_pin_clock(1, Some((1_000_000, 1)), &mut t.c);
    t.c.pdap = Some(Box::new(Par(0)));
    t.wn("IDP_DMA_I0", 0x9B000);
    t.wn("IDP_DMA_M0", 1);
    t.wn("IDP_DMA_C0", 3);
    t.wn("IDP_CTL1", 1 | (1 << 8));
    t.wn("IDP_PP_CTL", (1 << 31) | (2 << 27) | 0xFFFFF);
    t.wn("IDP_CTL0", (1 << 5) | (1 << 7));
    t.run(20_000_000);
    // samples 1, 2, 3, (4 held), 5, 6, (8 held) 7 ... -> words (2:1), (5:3), (7:6)
    let w = |lo: u32, hi: u32| (0x100 + hi) << 16 | (0x100 + lo);
    let got: Vec<u32> = (0..3).map(|i| t.c.rd(0x9B000 + i)).collect();
    assert_eq!(got, [w(1, 2), w(3, 5), w(6, 7)]);
    assert!(t.p.take_log().iter().all(|l| !l.unimpl));
}

// TRLC-LINKS: REQ-SIM-008
// S/PDIF receiver interrupts (DAI_INT_7-0): lock, validity, emphasis, status change, CRCC.
#[test]
fn spdif_receiver_interrupts() {
    let mut t = T::noboot();
    field(&mut t, 0x2445, ((24, 6), 5)); // DIR_I = DAI_PB06
                                         // professional mode, emphasis 50/15 us (byte 0 bits 4-2 = 110), CRCC in byte 23; the
                                         // third block changes byte 1 without updating the CRCC
    let mut cs = [0u8; 24];
    cs[0] = 1 | (3 << 2);
    cs[23] = crate::spdif::aes3_crcc(&cs);
    let gen = move |at: Ps, _n: usize, b: u8| {
        let k = ((at as u128 * 48_000 + 500_000_000_000) / 1_000_000_000_000) as usize;
        let (blk, i) = (k / 192, k % 192);
        let mut c = cs;
        if blk >= 2 {
            c[1] = 0x40;
        }
        let bit = (c[i / 8] >> (i % 8) & 1) as u32;
        let start = if i == 0 { 8 } else { 0 };
        let v = if k == 300 { 4 } else { 0 };
        AudioFrame {
            at,
            slots: vec![(k as u32) << 8 | start | v | bit, bit],
            slot_bits: b,
        }
    };
    t.c.audio.push((
        6,
        Box::new(Dev {
            tx: Default::default(),
            gen: Box::new(gen),
        }),
    ));
    // all eight receiver interrupts on rising edges
    t.wn("DAI_IMASK_RE", 0xFF);
    t.p.set_audio_clock(
        crate::AudioClockPins { fs: 6, clk: None },
        Some(ExtAudioClock::from_rate(0, 48_000, 64)),
        &mut t.c,
    );
    let ms = 1_000_000_000u64;
    t.run(ms / 2);
    let l = t.rn("DAI_IRPTL_L") | t.rn("DAI_IRPTL_H");
    assert_eq!(l & (1 << 1), 0, "no lock before one block (4 ms)");
    t.run(6 * ms);
    let l = t.rn("DAI_IRPTL_L") | t.rn("DAI_IRPTL_H");
    assert_ne!(l & (1 << 1), 0, "lock");
    assert_ne!(l & (1 << 0), 0, "validity in frame 300");
    assert_eq!(l & 0x1C, 0);
    // after the first full block (with lock): emphasis
    assert_ne!(l & (1 << 5), 0, "emphasis");
    t.run(ms);
    let l = t.rn("DAI_IRPTL_L") | t.rn("DAI_IRPTL_H");
    assert_eq!(l & ((1 << 7) | (1 << 3)), 0);
    t.run(9 * ms);
    let l = t.rn("DAI_IRPTL_L") | t.rn("DAI_IRPTL_H");
    assert_ne!(l & (1 << 7), 0, "status change");
    assert_ne!(l & (1 << 3), 0, "CRC error");
    assert_eq!(l & (1 << 2), 0, "no stream");
}

// TRLC-LINKS: REQ-SIM-008
// Unmasking the receiver LOCK interrupt after the receiver has locked still latches it.
#[test]
fn spdif_lock_latched_when_unmasked_late() {
    let mut t = T::noboot();
    field(&mut t, 0x2445, ((24, 6), 5)); // DIR_I = DAI_PB06
    t.c.audio.push((
        6,
        Box::new(Dev {
            tx: Default::default(),
            gen: Box::new(|at, n, b| AudioFrame {
                at,
                slots: vec![0; n],
                slot_bits: b,
            }),
        }),
    ));
    t.p.set_audio_clock(
        crate::AudioClockPins { fs: 6, clk: None },
        Some(ExtAudioClock::from_rate(0, 48_000, 64)),
        &mut t.c,
    );
    t.run(10_000_000_000); // locked after 4 ms
    assert_eq!(t.rn("DAI_IRPTL_L") & 2, 0);
    t.wn("DAI_IMASK_RE", 2);
    assert_ne!(t.rn("DAI_IRPTL_L") & 2, 0, "lock latched at unmask");
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn sport_transmit_buffer_reads_back() {
    // TXSPxA is RW (HWR table 3-9): a read returns the last word written
    let mut t = T::noboot();
    t.wn("TXSP0A", 0x1234_5678);
    assert_eq!(t.rn("TXSP0A"), 0x1234_5678);
}

// TRLC-LINKS: REQ-SIM-008
fn part_21371() -> T {
    T::for_chip(
        crate::Chip::Adsp21371,
        crate::Config {
            clkin_hz: 16_000_000,
            boot_cfg: 3,
            ..Default::default()
        },
    )
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn sport_21371_dma_internal_offsets_and_reserved_extensions() {
    let mut t = part_21371();
    for n in 0..8 {
        for c in ['A', 'B'] {
            let ii = format!("IISP{n}{c}");
            let cp = format!("CPSP{n}{c}");
            t.wn(&ii, 0xFFFF_FFFF);
            t.wn(&cp, 0xFFFF_FFFF);
            assert_eq!(t.rn(&ii), 0x7FFFF);
            assert_eq!(t.rn(&cp), 0xFFFFF);
        }
        t.wn(&format!("SPCTLN{n}"), 0x7F);
        assert_eq!(t.rn(&format!("SPCTLN{n}")), 0);
    }

    // An offset-only index must fetch internal memory, not IOP space.
    t.c.wr(0x98000, 0x1122_3344);
    t.c.wr(0x98001, 0x5566_7788);
    t.wn("IISP0A", 0x18000);
    t.wn("IMSP0A", 1);
    t.wn("CSP0A", 2);
    t.wn("SPCTL0", (1 << 25) | (1 << 18));
    assert_eq!(t.rn("IISP0A"), 0x18002);
    assert_eq!(t.rn("CSP0A"), 0);
    assert_eq!(t.c.latched[6], 1);

    // Preserve 21469 external addressing and its control extensions.
    let mut old = T::noboot();
    old.wn("IISP0A", 0x0400_0000);
    old.wn("CPSP0A", 0x1000_0001);
    old.wn("SPCTLN0", 2);
    assert_eq!(old.rn("IISP0A"), 0x0400_0000);
    assert_eq!(old.rn("CPSP0A"), 0x1000_0001);
    assert_eq!(old.rn("SPCTLN0"), 2);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn sport_21371_dma_signed_modify_wraps_at_19_bits() {
    let mut t = part_21371();
    t.c.wr(0x80000, 0x1357_2468);
    t.c.wr(0xFFFFF, 0xAABB_CCDD);
    t.wn("IISP0A", 0);
    t.wn("IMSP0A", 0xFFFF);
    t.wn("CSP0A", 2);
    t.wn("SPCTL0", (1 << 25) | (1 << 18));
    assert_eq!(t.rn("IISP0A"), 0x7FFFE);
    assert_eq!(t.rn("CSP0A"), 0);
    assert_eq!(t.c.latched[6], 1);
}

// TRLC-LINKS: REQ-SIM-008
fn attach_tdm_rx_lane(t: &mut T, pin: u8, (origin, period): (Ps, Ps)) {
    t.c.audio.push((
        pin,
        Box::new(Dev {
            tx: Default::default(),
            gen: Box::new(move |at, n, b| {
                let frame = u32::try_from((at - origin) / period).unwrap();
                AudioFrame {
                    at,
                    // MFD=1: carry the preceding word's LSB across slots and frames.
                    slots: (0..n)
                        .map(|s| {
                            let i = frame * 8 + u32::try_from(s).unwrap();
                            let word = 0x9000_0000 | u32::from(pin) << 16 | i;
                            (word >> 1) | (i.wrapping_sub(1) << 31)
                        })
                        .collect(),
                    slot_bits: b,
                }
            }),
        }),
    ));
}

// TRLC-LINKS: REQ-SIM-008
fn write_ping_pong_tcb(t: &mut T, lane: char, (desc, buf): (u32, u32)) {
    for block in 0..2 {
        let next = desc + (1 - block) * 4 + 3;
        for (k, w) in [next, 128, 1, buf + block * 128].into_iter().enumerate() {
            t.c.wr(desc + block * 4 + u32::try_from(k).unwrap(), w);
        }
    }
    t.wn(&format!("CPSP7{lane}"), (desc + 3) & 0x7FFFF);
}

// TRLC-LINKS: REQ-SIM-008
fn verify_tdm_lane_buffer(t: &T, pin: u32, buf: u32) {
    for i in 0..32 * 8u32 {
        assert_eq!(
            t.c.rd(buf + i),
            0x9000_0000 | pin << 16 | i,
            "pin {pin}, word {i}"
        );
    }
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn sport_21371_tdm_ping_pong_two_lanes() {
    let mut t = part_21371();
    for a in 0x2478..=0x247B {
        t.wr(a, 0);
    }
    field(&mut t, 0x2435, ((5, 5), 1)); // SPORT7 clock from PB02
    field(&mut t, 0x2454, ((5, 5), 0)); // SPORT7 FS from PB01
    field(&mut t, 0x2446, ((12, 6), 2)); // SPORT7 A from PB03
    field(&mut t, 0x2446, ((18, 6), 3)); // SPORT7 B from PB04
    const ORIGIN: Ps = 1_000_000;
    const PERIOD: Ps = 10_000_000;
    attach_tdm_rx_lane(&mut t, 3, (ORIGIN, PERIOD));
    attach_tdm_rx_lane(&mut t, 4, (ORIGIN, PERIOD));
    t.p.set_audio_clock(
        crate::AudioClockPins {
            fs: 1,
            clk: Some(2),
        },
        Some(ExtAudioClock::from_rate(ORIGIN, 100_000, 256)),
        &mut t.c,
    );
    write_ping_pong_tcb(&mut t, 'A', (0x98100, 0x99000));
    write_ping_pong_tcb(&mut t, 'B', (0x98110, 0x99200));
    t.wr(0x4809, 0xFF);
    t.wn("SPCTL7", (31 << 4) | (1 << 13) | (0xF << 18));
    t.wn("SPMCTL7", (7 << 5) | (1 << 1) | 1 | (1 << 23));
    t.run(ORIGIN + 32 * PERIOD + 100_000);
    verify_tdm_lane_buffer(&t, 3, 0x99000);
    verify_tdm_lane_buffer(&t, 4, 0x99200);
    assert_eq!(
        (
            t.c.latched[11],
            t.rn("CSP7A"),
            t.rn("IISP7A"),
            t.rn("SPERRSTAT")
        ),
        (4, 128, 0x19000, 0)
    );
    let ctl = t.rn("SPCTL7");
    t.wn("SPCTL7", ctl & !((1 << 18) | (1 << 19)));
    t.wn("SPMCTL7", (7 << 5) | (1 << 1) | (1 << 23));
    t.run(2 * PERIOD);
    assert_eq!(t.rn("IISP7A"), 0x19000);
    assert_ne!(t.rn("IISP7B"), 0x19200);
}

// TRLC-LINKS: REQ-SIM-008
fn fill_tx_block(t: &mut T, (desc, next): (u32, u32), (buf, tag): (u32, u32)) {
    for (i, w) in [next, 128, 1, buf].into_iter().enumerate() {
        t.c.wr(desc + u32::try_from(i).unwrap(), w);
    }
    for i in 0..128 {
        t.c.wr(buf + i, tag | i);
    }
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn sport_21371_tdm_tx_preserves_last_bit_across_dma_blocks() {
    let mut t = part_21371();
    field(&mut t, 0x2430, ((0, 5), 1)); // PB02 -> SPORT0 clock
    field(&mut t, 0x2450, ((0, 5), 0)); // PB01 -> SPORT0 FS
    field(&mut t, 0x2460, ((14, 7), 0x14)); // SPORT0 DA -> PB03
    t.wr(0x2478, 0x0A << 12); // SPORT0 DA enables PB03
    let frames = recorder(&mut t, 3);
    t.p.set_audio_clock(
        crate::AudioClockPins {
            fs: 1,
            clk: Some(2),
        },
        Some(ExtAudioClock::from_rate(1_000_000, 48_000, 256)),
        &mut t.c,
    );
    fill_tx_block(&mut t, (0x98100, 0x98113), (0x99000, 0x8123_0000));
    fill_tx_block(&mut t, (0x98110, 0x98103), (0x99200, 0x4567_0000));
    t.wn("CPSP0A", 0x18103);
    t.wn("SP0CS0", 0xff);
    t.wn("SPCTL0", (31 << 4) | (1 << 13) | (3 << 18) | (1 << 25));
    t.wn("SPMCTL0", (7 << 5) | (1 << 1) | 1);
    t.run(700_000_000);
    let wire: Vec<_> = frames
        .borrow()
        .iter()
        .flat_map(|f| f.slots.iter().copied())
        .collect();
    for i in 0..256 {
        let tag = if i < 128 { 0x8123_0000 } else { 0x4567_0000 };
        assert_eq!(
            (wire[i] << 1) | (wire[i + 1] >> 31),
            tag | (u32::try_from(i).unwrap() % 128),
            "word {i}"
        );
    }
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn sport_21371_first_frame_irq_through_sru() {
    let mut t = part_21371();
    t.wr(0x2478, 0);
    t.wn("DAI_PIN_PULLUP", 0xdfff0);
    assert!(!t.p.pin(crate::Port::Dai, 1));
    t.p.set_pin((crate::Port::Dai, 1), true, &mut t.c);
    assert!(t.p.pin(crate::Port::Dai, 1));
    field(&mut t, 0x2470, ((0, 5), 0)); // PB01 -> MISCA0/DAI28
    t.wn("DAI_IRPTL_PRI", 1 << 28);
    t.wn("DAI_IMASK_FE", 1 << 28);
    t.wn("DAI_IMASK_RE", 0);
    // The board drives actual FS edges separately from frame-level clock metadata.
    for _ in 0..2 {
        t.p.set_pin((crate::Port::Dai, 1), true, &mut t.c);
        assert!(!t.c.line[0]);
        t.p.set_pin((crate::Port::Dai, 1), false, &mut t.c);
        assert!(t.c.line[0]);
        assert_eq!(t.rn("DAI_IRPTL_H"), 1 << 28);
        assert!(!t.c.line[0]);
    }
    // Masking future frame syncs yields a one-shot startup interrupt.
    t.wn("DAI_IMASK_FE", 0);
    t.p.set_pin((crate::Port::Dai, 1), true, &mut t.c);
    t.p.set_pin((crate::Port::Dai, 1), false, &mut t.c);
    assert_eq!(t.rn("DAI_IRPTL_H"), 0);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn spi_21371_reserved_extensions_and_slave_core_status() {
    let mut t = part_21371();
    t.wn("SPICTL", (3 << 21) | (1 << 9));
    assert_eq!(t.rn("SPICTL"), 1 << 9);
    t.wn("SPIDMAC", 1 << 3);
    assert_eq!(t.rn("SPIDMAC") & (1 << 3), 0);
    t.wn("SPIBAUD", 0xFFFF_FFFF);
    assert_eq!(t.rn("SPIBAUD"), 0xFFFE);
    // SPI mode 3, MSB first, 32-bit, TIMOD=00. Default SRU maps
    // DPI04 to slave select (HWR A-210); hold it low for the exchange.
    t.p.set_pin((crate::Port::Dpi, 4), false, &mut t.c);
    t.wn(
        "SPICTL",
        (1 << 14) | (3 << 10) | (1 << 9) | (2 << 7) | (1 << 4),
    );
    t.wn("TXSPI", 0x89AB_CDEF);
    let out = t.p.spi_slave_xfer(0, (0x1234_5678, 32), &mut t.c);
    assert_eq!(
        (
            out,
            t.rn("SPISTAT") & (1 << 5) != 0,
            t.rn("SPISTAT") & (1 << 3)
        ),
        (0x89AB_CDEF, true, 0)
    );
    assert_eq!((t.c.line[1], t.rn("RXSPI_SHADOW")), (true, 0x1234_5678));
    assert_eq!((t.c.line[1], t.rn("RXSPI")), (true, 0x1234_5678));
    assert!(!t.c.line[1]);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn spi_21371_slave_receive_chain_initial_block_and_completion() {
    let mut t = part_21371();
    t.p.set_pin((crate::Port::Dpi, 4), false, &mut t.c);
    t.wn("SPICTL", (1 << 14) | (3 << 10) | (1 << 9) | (2 << 7) | 2);
    for (k, w) in [0, 2, 1, 0x99100].into_iter().enumerate() {
        t.c.wr(0x98100 + u32::try_from(k).unwrap(), w);
    }
    t.wn("IISPI", 0x99000);
    t.wn("IMSPI", 1);
    t.wn("CSPI", 3);
    t.wn("SPIDMAC", 1 | 2 | 4 | 0x10);
    t.wn("CPSPI", 0x18103 | (1 << 19));
    for i in 0..5 {
        t.p.spi_slave_xfer(0, (0xA000_0000 | i, 32), &mut t.c);
    }
    for i in 0..3 {
        assert_eq!(t.c.rd(0x99000 + i), 0xA000_0000 | i);
    }
    for i in 0..2 {
        assert_eq!(t.c.rd(0x99100 + i), 0xA000_0003 + i);
    }
    assert_eq!(t.c.latched[1], 2);
    t.run(1_000_000); // finish chain-load bus occupancy
    assert_eq!(t.rn("SPIDMAC") & ((1 << 15) | (1 << 16) | (3 << 12)), 0);
    assert_ne!(t.rn("SPISTAT") & (1 << 7), 0);
}

// TRLC-LINKS: REQ-SIM-015
#[test]
fn spi_21371_slave_boot_targets_21371_vector_ram() {
    let ivt_nw = crate::Chip::Adsp21371.spec().mem.ivt_ram_nw;
    let mut t = T::for_chip(
        crate::Chip::Adsp21371,
        crate::Config {
            boot_cfg: 0,
            ..Default::default()
        },
    );
    assert_eq!(t.rn("SPICTL"), 0x4D22);
    assert_eq!(t.rn("CSPI"), 0x180);
    t.p.set_pin((crate::Port::Dpi, 4), false, &mut t.c);
    for i in 0..0x180u32 {
        // Boot is LSB first; the public board-side API uses wire order.
        t.p.spi_slave_xfer(0, ((0x1234_0000 | i).reverse_bits(), 32), &mut t.c);
    }
    for i in 0..0x180 {
        assert_eq!(t.c.rd(ivt_nw + i), 0x1234_0000 | i);
    }
    assert_eq!(t.rn("CSPI"), 0);
    assert_eq!(t.c.latched[1], 1);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn spi_21371_slave_transmit_chain_wire_order_and_pci() {
    for pci in [false, true] {
        let mut t = part_21371();
        t.p.set_pin((crate::Port::Dpi, 4), false, &mut t.c);
        t.wn("SPICTL", (1 << 14) | (3 << 10) | (1 << 9) | (2 << 7) | 2);
        for i in 0..12 {
            t.c.wr(0x99000 + i, 0x1234_0000 | i);
        }
        for (k, w) in [0, 4, 1, 0x99008].into_iter().enumerate() {
            t.c.wr(0x98100 + u32::try_from(k).unwrap(), w);
        }
        t.wn("IISPI", 0x99000);
        t.wn("IMSPI", 1);
        t.wn("CSPI", 8);
        t.wn("SPIDMAC", 1 | 4 | 0x10);
        t.wn("CPSPI", 0x18103 | (u32::from(pci) << 19));
        for i in 0..12 {
            let out = t.p.spi_slave_xfer(0, (0, 32), &mut t.c);
            assert_eq!(out, 0x1234_0000 | i, "word {i}, PCI={pci}");
            t.run(10_000_000);
        }
        assert_eq!(t.c.latched[1], if pci { 2 } else { 1 });
        assert_eq!(t.rn("SPIDMAC") & ((1 << 15) | (1 << 16) | (3 << 12)), 0);
        assert_eq!(t.rn("SPISTAT") & (1 << 3), 0);
        assert_ne!(t.rn("SPISTAT") & (1 << 7), 0);
    }
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn sport_21371_finite_chain_pci_controls_block_irq() {
    for pci in [false, true] {
        let mut t = part_21371();
        // CP points at the index word, not the first word of each TCB.
        for (k, w) in [
            0x18107 | (u32::from(pci) << 19),
            1,
            1,
            0x99000,
            0,
            1,
            1,
            0x99001,
        ]
        .into_iter()
        .enumerate()
        {
            t.c.wr(0x98100 + u32::try_from(k).unwrap(), w);
        }
        t.c.wr(0x99000, 0xABCD_0001);
        t.c.wr(0x99001, 0xABCD_0002);
        t.wn("CPSP0A", 0x18103);
        t.wn("SPCTL0", (1 << 25) | (1 << 18) | (1 << 19));
        // The two-word transmit buffer has fetched both one-word blocks.
        assert_eq!(t.rn("IISP0A"), 0x19002);
        assert_eq!(t.rn("CSP0A"), 0);
        assert_eq!(t.c.latched[6], if pci { 2 } else { 1 });
    }
}
