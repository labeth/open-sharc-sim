// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! Register-level tests from HWR examples and tables (ported from the C prototype's suite and
//! extended).

use crate::mock::MockCore;
use crate::{irq_src as src, Adsp2146x, Config, Output, Port, ResetKind};
use sim_core::signal::SpiPeer;
use sim_core::Ps;

pub(crate) struct T {
    pub p: Adsp2146x,
    pub c: MockCore,
}

#[allow(dead_code)]
impl T {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new(cfg: Config) -> T {
        Self::for_chip(crate::Chip::Adsp21469, cfg)
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn for_chip(chip: crate::Chip, cfg: Config) -> T {
        let mut t = T {
            p: Adsp2146x::for_chip(chip, cfg),
            c: MockCore::new(),
        };
        t.p.reset(ResetKind::PowerOn, &mut t.c);
        t
    }
    // TRLC-LINKS: REQ-SIM-015
    pub fn noboot() -> T {
        T::new(Config {
            boot_cfg: 3,
            ..Default::default()
        })
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn rd(&mut self, a: u32) -> u32 {
        self.p.iop_read(a, &mut self.c)
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn wr(&mut self, a: u32, v: u32) {
        self.p.iop_write(a, v, &mut self.c)
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn rn(&mut self, n: &str) -> u32 {
        let a = self
            .p
            .reg_addr(n)
            .unwrap_or_else(|| panic!("no register {n}"));
        self.rd(a)
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn wn(&mut self, n: &str, v: u32) {
        let a = self
            .p
            .reg_addr(n)
            .unwrap_or_else(|| panic!("no register {n}"));
        self.wr(a, v)
    }
    // TRLC-LINKS: REQ-SIM-008
    /// Advance time, running events.
    pub fn run(&mut self, dt: Ps) {
        let end = self.c.now + dt;
        while let Some(t) = self.p.next_event() {
            if t > end {
                break;
            }
            self.c.now = t;
            self.p.run_until(t, &mut self.c);
        }
        self.c.now = end;
        self.p.run_until(end, &mut self.c);
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn reset(&mut self, k: ResetKind) {
        self.p.reset(k, &mut self.c);
    }
}

// TRLC-LINKS: REQ-SIM-008
fn rev16(v: u32) -> u32 {
    (v as u16).reverse_bits() as u32
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn picr_defaults_and_routing() {
    let mut t = T::noboot();
    // reset values, app. B
    assert_eq!(t.rd(0x2200), 0x0A41_8820);
    assert_eq!(t.rd(0x2201), 0x16A4_A0E6);
    assert_eq!(t.rd(0x2202), 0x2307_B9AC);
    assert_eq!(t.rd(0x2203), 0x12);
    // default routing: SPIHI -> P1I
    t.p.irq_pulse(src::SPIHI, &mut t.c);
    assert_eq!(t.c.latched[1], 1);
    // HWR 2-5 example: route PWM (0x18) to P17I (PICR2 bits 29-25)
    let v = t.rd(0x2202);
    t.wr(0x2202, (v & !(0x1F << 25)) | (0x18 << 25));
    t.p.irq_level(src::PWM, true, &mut t.c);
    assert!(t.c.line[17]);
    t.p.irq_level(src::PWM, false, &mut t.c);
    assert!(!t.c.line[17]);
    // software interrupt: 11111 -> P2I is held high until changed (HWR 2-5)
    let v = t.rd(0x2200);
    t.wr(0x2200, v | (0x1F << 10));
    assert!(t.c.line[2]);
    t.wr(0x2200, v & !(0x1F << 10));
    assert!(!t.c.line[2]);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn picr_default_sources_match_table() {
    // HWR table 2-3 default routing, decoded from the reset values
    let t = T::noboot();
    let want = [
        src::DAIHI,
        src::SPIHI,
        src::GPTMR0,
        src::SP1,
        src::SP3,
        src::SP5,
        src::SP0,
        src::SP2,
        src::SP4,
        src::EPDM0,
        src::GPTMR1,
        src::SP7,
        src::DAILI,
        src::EPDM1,
        src::DPII,
        src::MTM,
        src::SP6,
        0x11,
        src::SPILI,
    ];
    for (n, &w) in want.iter().enumerate() {
        assert_eq!(t.p.picr_sel(n), w, "P{n}I");
    }
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn dpi_sic_misc_edge_through_sru2() {
    let mut t = T::noboot();
    // SRU2_INPUT4 MISCB0_I (19-15) = DPI_PB06_O (code 7), rising-edge mask DPI_INT_05
    t.wr(0x1C04, 0x7 << 15);
    t.wr(0x1C35, 1 << 5);
    t.p.set_pin((Port::Dpi, 6), false, &mut t.c);
    assert_eq!(t.rd(0x1C33), 0);
    t.p.set_pin((Port::Dpi, 6), true, &mut t.c);
    // the shadow does not clear; DPII -> P14I; a read of the latch clears it
    let got = (
        t.rd(0x1C33),
        t.c.line[14],
        t.rd(0x1C32),
        t.rd(0x1C32),
        t.c.line[14],
    );
    assert_eq!(got, (1 << 5, true, 1 << 5, 0, false));
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn dai_sic_priority_and_falling_edge() {
    let mut t = T::noboot();
    // MISCA1_I (DAI_INT_29) from DAI_PB05_O (code 4): SRU_EXT_MISCA bits 9-5
    let v = t.rd(0x2470);
    t.wr(0x2470, (v & !(0x1F << 5)) | (4 << 5));
    t.wr(0x2480, 1 << 29); // falling edge
    t.wr(0x2484, 1 << 29); // high priority
    t.p.set_pin((Port::Dai, 5), false, &mut t.c);
    // DAIHI -> P0I; the shadow, then the latch cleared by its read
    let got = (
        t.c.line[0],
        t.rd(0x248C),
        t.rd(0x2488),
        t.rd(0x2488),
        t.c.line[0],
    );
    assert_eq!(got, (true, 1 << 29, 1 << 29, 0, false));
    // rising edge is not enabled: no latch
    t.p.set_pin((Port::Dai, 5), true, &mut t.c);
    assert_eq!(t.rd(0x248C), 0);
    // low priority
    t.wr(0x2484, 0);
    t.p.set_pin((Port::Dai, 5), false, &mut t.c);
    assert!(t.c.line[12]); // DAILI -> P12I
    assert_eq!(t.rd(0x2489), 1 << 29);
}

// TRLC-LINKS: REQ-SIM-012
#[test]
fn pmctl_listing_23_3() {
    let mut t = T::noboot();
    // CLK_CFG = 00 -> PLLM = 6, PLLD = /2 -> 6:1 (HWR A-8: 25 MHz -> 150 MHz)
    assert_eq!(t.rd(0x2000) & 0x3F, 6);
    assert_eq!(t.p.cclk_hz(), 150_000_000);
    assert_eq!(t.c.cclk_hz, 150_000_000);
    // listing 23-3: PLLM = 16, PLLD = /4, bypass; leave bypass; then DIVEN
    let v = t.rd(0x2000);
    let v = (v & !0x3F & !(3 << 6)) | 16 | (1 << 6) | (1 << 15);
    t.wr(0x2000, v);
    assert_eq!(t.p.cclk_hz(), 25_000_000); // bypass: CCLK = CLKIN
    t.run(200_000_000); // 200 us >> 4096 CLKIN cycles
    t.wr(0x2000, v & !(1 << 15));
    assert_eq!(t.p.cclk_hz(), 400_000_000); // 2 x 16 x 25 / 2, old PLLD still active
    t.wr(0x2000, (v & !(1 << 15)) | (1 << 9));
    assert_eq!(t.p.cclk_hz(), 200_000_000); // DIVEN latched PLLD = /4
    assert_eq!(t.rd(0x2000) & (1 << 9), 0); // DIVEN reads 0
    assert!(t.p.clock_report().contains("PCLK 100"));
    assert_eq!(t.p.pclk_hz(), 100_000_000);
}

// TRLC-LINKS: REQ-SIM-012
#[test]
fn pmctl_clk_cfg_and_indiv() {
    for (cfg, m) in [(1u8, 32u64), (2, 16)] {
        let t = T::new(Config {
            clk_cfg: cfg,
            boot_cfg: 3,
            ..Default::default()
        });
        assert_eq!(t.p.cclk_hz(), 2 * m * 25_000_000 / 2);
        assert_eq!(t.p.peek(0x2000).unwrap() >> 16 & 3, cfg as u32); // CRAT
    }
    let mut t = T::noboot();
    let v = t.rd(0x2000);
    t.wr(0x2000, v | (1 << 15) | (1 << 8));
    t.run(1_000_000_000);
    t.wr(0x2000, (v | (1 << 8)) & !(1 << 15));
    assert_eq!(t.p.cclk_hz(), 75_000_000); // INDIV halves the input
                                           // soft reset keeps the PLL (HWR table 24-1)
    t.reset(ResetKind::Soft);
    assert_eq!(t.p.cclk_hz(), 75_000_000);
    t.reset(ResetKind::PowerOn);
    assert_eq!(t.p.cclk_hz(), 150_000_000);
}

// TRLC-LINKS: REQ-SIM-015
#[test]
fn spi_slave_boot_end_to_end() {
    let mut t = T::new(Config::default());
    assert!(t.c.boot_idle);
    assert_eq!(t.rd(0x1000), 0x4D22);
    assert_eq!(t.rd(0x1084) & 7, 7);
    t.p.spi_set_ds(0, true, &mut t.c);
    t.p.spi_set_ds(0, false, &mut t.c);
    // 384 words as 768 16-bit frames, low half first, each LSB first on the wire (CPHASE=1,
    // MSBF=0 of the boot SPICTL)
    for i in 0..384u32 {
        let w = 0x1111_0000u32
            .wrapping_mul(i & 0xF)
            .wrapping_add(i * 3 + 0x5566);
        t.p.spi_slave_xfer(0, (rev16(w & 0xFFFF), 16), &mut t.c);
        t.p.spi_slave_xfer(0, (rev16(w >> 16), 16), &mut t.c);
        if i == 382 {
            assert_eq!(t.c.latched[1], 0);
        }
        if i == 383 {
            assert_eq!(t.c.latched[1], 1); // P1I once at the last word
        }
    }
    for i in 0..384u32 {
        let w = 0x1111_0000u32
            .wrapping_mul(i & 0xF)
            .wrapping_add(i * 3 + 0x5566);
        assert_eq!(t.c.rd(0x92000 + i), w, "word {i}");
    }
    assert_eq!(t.rd(0x1082), 0); // CSPI
    assert_eq!(t.rd(0x1084) & (1 << 15), 0); // SPIDMAS idle
    assert_eq!(t.rd(0x1080), (0x92000 + 0x180) & 0x7FFFF);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn spi_core_slave_tx_interrupt_and_underflow() {
    let mut t = T::noboot();
    // slave, TIMOD = 01 (interrupt when TXSPI empty), 16-bit, MSB first, CPHASE = 1
    t.wr(0x1000, (1 << 14) | (1 << 10) | (1 << 9) | (1 << 7) | 1);
    assert!(t.c.line[1]); // TXSPI empty -> level request on P1I
    t.wr(0x1003, 0xBEEF);
    assert!(!t.c.line[1]);
    t.p.spi_set_ds(0, false, &mut t.c);
    let miso = t.p.spi_slave_xfer(0, (0x1234, 16), &mut t.c);
    assert_eq!(miso, 0xBEEF);
    assert_eq!(t.rd(0x1006), 0x1234); // shadow: RXS stays set
    assert_ne!(t.rd(0x1002) & 1, 0); // SPIF
    let miso = t.p.spi_slave_xfer(0, (0x0001, 16), &mut t.c); // TX empty: TUNF, resend
    assert_eq!(miso, 0xBEEF);
    assert_ne!(t.rd(0x1002) & (1 << 2), 0);
    assert_ne!(t.rd(0x1002) & (1 << 4), 0); // ROVF: RXSPI not read
    t.wr(0x1002, 0xFF);
    assert_eq!(t.rd(0x1002) & 0x56, 0);
    t.p.spi_set_ds(0, true, &mut t.c);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn spi_slave_not_selected_floats() {
    let mut t = T::noboot();
    t.wr(0x1000, (1 << 14) | (1 << 10) | (1 << 9) | (1 << 7) | 1);
    t.wr(0x1003, 0x0);
    // DS high: not selected
    t.p.spi_set_ds(0, true, &mut t.c);
    assert_eq!(t.p.spi_slave_xfer(0, (0x1234, 16), &mut t.c), 0xFFFF);
    assert_eq!(t.rd(0x1002) & (1 << 5), 0); // nothing received
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn sru2_flag_to_dpi_pin_and_irq0() {
    let mut t = T::noboot();
    assert_eq!(t.rd(0x1C00), 0x0002_1462);
    assert_eq!(t.rd(0x1C31), 0x3FFF); // DPI_PIN_STAT, pull-ups
                                      // route FLAG7_O to DPI pin 9 with its enable
    let p1 = t.rd(0x1C11);
    t.wr(0x1C11, (p1 & !(0x3F << 18)) | (0x26 << 18)); // DPI_PB09_I = FLAG7_O
    let e1 = t.rd(0x1C21);
    t.wr(0x1C21, (e1 & !(0x3F << 18)) | (0x1B << 18)); // PBEN09 = FLAG7_PBEN_O
    t.p.take_outputs();
    t.p.flag_out(7, Some(false), &mut t.c);
    assert!(!t.p.pin(Port::Dpi, 9));
    assert_eq!(t.rd(0x1C31) & (1 << 8), 0);
    let out = t.p.take_outputs();
    assert!(out.contains(&Output::Flag {
        at: 0,
        n: 7,
        level: false
    }));
    assert!(out.contains(&Output::Pin {
        at: 0,
        port: Port::Dpi,
        pin: 9,
        level: Some(false)
    }));
    t.p.flag_out(7, Some(true), &mut t.c);
    assert!(t.p.pin(Port::Dpi, 9));
    t.p.flag_out(7, None, &mut t.c); // input again: released, pull-up
    assert!(t.p.take_outputs().contains(&Output::Pin {
        at: 0,
        port: Port::Dpi,
        pin: 9,
        level: None
    }));
    // FLAG7 reads its pin through SRU2 FLAG7_I only if routed; FLAG0 is a dedicated pin
    // FLAG0 as IRQ0 when SYSCTL.IRQ0EN (bit 16)
    t.c.sysctl = 1 << 16;
    t.p.set_flag_pin(0, false, &mut t.c);
    assert_eq!(t.c.irq_pin[0], Some(false));
    t.p.set_flag_pin(0, true, &mut t.c);
    assert_eq!(t.c.irq_pin[0], Some(true));
    assert!(t.p.flag_in(0));
}

// TRLC-LINKS: REQ-SIM-008
/// The core's FLAGS view of an input FLAG pin is the resolved pin level: the external drive,
/// else the pin's own pull-up (DS pin table: FLAG3-0 ipu, input after reset; PGR table A-5).
#[test]
fn flag_input_pins_reach_the_core_view() {
    let mut t = T::noboot();
    assert_eq!(
        t.c.flag_pins & 0xF,
        0xF,
        "undriven FLAG3-0 inputs read high (ipu)"
    );
    t.p.set_flag_pin(2, false, &mut t.c);
    assert_eq!(t.c.flag_pins & 0xF, 0xB);
    t.p.set_flag_pin(2, true, &mut t.c);
    assert_eq!(t.c.flag_pins & 0xF, 0xF);
    // an output shows its own value; released, the external level again
    t.p.flag_out(2, Some(false), &mut t.c);
    assert_eq!(t.c.flag_pins & 0xF, 0xB);
    t.p.flag_out(2, None, &mut t.c);
    assert_eq!(t.c.flag_pins & 0xF, 0xF);
    // external levels are the board's: a reset keeps them
    t.p.set_flag_pin(3, false, &mut t.c);
    t.reset(ResetKind::PowerOn);
    assert_eq!(t.c.flag_pins & 0xF, 0x7);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
#[test]
fn sru_reset_values_and_default_pins() {
    let mut t = T::noboot();
    for (a, v) in [
        (0x2430u32, 0x252630C2u32),
        (0x2440, 0x08144040),
        (0x2450, 0x2736B4E3),
        (0x2460, 0x04C80A94),
        (0x2478, 0x0E2482CA),
        (0x24B9, 0xFFFFF),
    ] {
        assert_eq!(t.rd(a), v, "{a:#x}");
    }
    // DAI pins all undriven at reset (PBEN defaults select LOW / SPORT enables that are off)
    for p in 1..=20 {
        assert!(!t.p.sru_pin_driven(Port::Dai, p), "DAI pin {p}");
    }
    // a DAI pin as GPIO output: SRU_PIN0 PB01 = HIGH(0x7F)/LOW(0x7E), PBEN0 PB01 = HIGH(1)
    let v = t.rd(0x2460);
    t.wr(0x2460, (v & !0x7F) | 0x7E);
    let e = t.rd(0x2478);
    t.wr(0x2478, (e & !0x3F) | 1);
    assert!(t.p.sru_pin_driven(Port::Dai, 1));
    assert_eq!(t.rd(0x24B9) & 1, 0);
    t.p.set_pin((Port::Dai, 1), true, &mut t.c); // external drive loses against the buffer
    assert!(!t.p.pin(Port::Dai, 1));
    // PB01 inversion does not exist; PB19 does (SRU_PIN4 bit 28)
    let v = t.rd(0x2464);
    t.wr(0x2464, (v & !(0x7F << 21)) | (0x7E << 21) | (1 << 28)); // PB19 = LOW, inverted
    let e = t.rd(0x247B);
    t.wr(0x247B, (e & !(0x3F << 24)) | (1 << 24)); // PBEN19 = HIGH
    assert!(t.p.pin(Port::Dai, 19));
    // a reserved code is logged as unimplemented and reads LOW
    t.p.take_log();
    let v = t.rd(0x2460);
    t.wr(0x2460, (v & !0x7F) | 0x60);
    assert!(t
        .p
        .take_log()
        .iter()
        .any(|l| l.unimpl && l.msg.contains("reserved source")));
    assert!(!t.p.pin(Port::Dai, 1));
}

// TRLC-LINKS: REQ-SIM-009
#[test]
fn unmapped_iop_access_is_logged() {
    let mut t = T::noboot();
    t.p.take_log();
    assert_eq!(t.rd(0x2FFFF), 0);
    t.wr(0x2FFFF, 5);
    let l = t.p.take_log();
    assert!(l.iter().all(|e| e.unimpl));
    assert_eq!(l.len(), 2);
}

/// Records the words a master sends and answers with a counter.
struct Echo {
    log: std::rc::Rc<std::cell::RefCell<Vec<(u32, u8, bool)>>>,
    next: u32,
}
impl SpiPeer for Echo {
    // TRLC-LINKS: REQ-SIM-008
    fn select(&mut self, _at: Ps, selected: bool) {
        self.log.borrow_mut().push((0xFFFF_FFFF, 0, selected));
    }
    // TRLC-LINKS: REQ-SIM-008
    fn exchange(&mut self, w: sim_core::signal::SpiWord) -> u32 {
        let sim_core::signal::SpiWord { mosi, bits, .. } = w;
        self.log.borrow_mut().push((mosi, bits, true));
        self.next += 1;
        self.next
    }
}

// TRLC-LINKS: REQ-SIM-011
#[test]
fn spi_master_core_tx_with_device() {
    let mut t = T::noboot();
    let log = std::rc::Rc::new(std::cell::RefCell::new(Vec::new()));
    t.c.spi.push((
        (0, Some(1)),
        Box::new(Echo {
            log: log.clone(),
            next: 0x40,
        }),
    ));
    // BAUDR = 4 -> SPICLK = PCLK / 16; 8-bit words
    t.wr(0x1005, 4 << 1);
    t.wr(0x1001, 0x2); // SPIFLG: FLS1 (slave select 1 enabled)
                       // master, TIMOD = 01 (transmit on TXSPI write), MSBF, CPHASE = 0 (automatic select)
    t.wr(0x1000, (1 << 14) | (1 << 12) | (1 << 9) | 1);
    t.wr(0x1003, 0xA5);
    assert_eq!(t.rd(0x1002) & (1 << 3), 0); // loaded into the shift register at once
                                            // word time: 8 bits x 16 PCLK at 75 MHz = 1706.67 ns
    t.run(1_700_000);
    assert!(log.borrow().iter().all(|e| e.0 == 0xFFFF_FFFF));
    t.run(10_000);
    let l = log.borrow().clone();
    assert!(l.contains(&(0xA5, 8, true)));
    assert_eq!(t.rd(0x1006), 0x41); // received word in RXSPI
                                    // CS released after the word (CPHASE = 0)
    assert_eq!(l.last().unwrap(), &(0xFFFF_FFFF, 0, false));
}

// TRLC-LINKS: REQ-SIM-008
/// The MOSI words of `bits` bits in the order sent.
fn sent_words(log: &std::cell::RefCell<Vec<(u32, u8, bool)>>, bits: u8) -> Vec<u32> {
    let l = log.borrow();
    l.iter().filter(|e| e.1 == bits).map(|e| e.0).collect()
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn spi_master_core_tx_sends_a_word_written_during_a_transfer() {
    // HWR 16-14: TIMOD = 01 starts a transfer "upon write to TXSPI and previous transfer
    // completed"; 16-23: programs write TXSPI well before the load to the shift register
    let mut t = T::noboot();
    let log = std::rc::Rc::new(std::cell::RefCell::new(Vec::new()));
    let echo = Echo {
        log: log.clone(),
        next: 0,
    };
    t.c.spi.push(((0, None), Box::new(echo)));
    t.wr(0x1005, 4 << 1);
    t.wr(0x1000, (1 << 14) | (1 << 12) | (1 << 9) | 1);
    t.wr(0x1003, 0xA5);
    t.run(1_000_000); // the first word is in the shift register
    t.wr(0x1003, 0x3C);
    t.run(100_000_000);
    assert_eq!(sent_words(&log, 8), [0xA5, 0x3C]);
    assert_eq!(t.rd(0x1002) & (1 << 3), 0); // TXS: sent
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
#[test]
fn spi_master_packed_words_are_sent_whole() {
    // HWR 16-22: with PACKEN 0xXXLMXXJK sends 0xJK, then 0xLM
    let mut t = T::noboot();
    let log = std::rc::Rc::new(std::cell::RefCell::new(Vec::new()));
    let echo = Echo {
        log: log.clone(),
        next: 0,
    };
    t.c.spi.push(((0, None), Box::new(echo)));
    t.wr(0x1005, 2 << 1);
    let ctl = (1 << 14) | (1 << 12) | (1 << 15) | (1 << 9);
    t.wr(0x1000, ctl | 1);
    t.wr(0x1003, 0x0034_0012);
    t.run(100_000_000);
    assert_eq!(sent_words(&log, 8), [0x12, 0x34]);
    assert_eq!(t.rd(0x1006), 0x0002_0001);
    // transmit DMA with the interrupt after the last bit (INTETC): both bytes of the last word
    t.wr(0x1000, 0);
    log.borrow_mut().clear();
    t.c.wr(0x91000, 0x0078_0056);
    t.wr(0x1080, 0x91000 & 0x7FFFF);
    t.wr(0x1081, 1);
    t.wr(0x1082, 1);
    t.wr(0x1000, ctl | 2);
    t.wr(0x1084, 1 | 8);
    // one byte: 8 bits x 8 PCLK at 75 MHz = 853 ns
    t.run(900_000);
    assert_eq!((sent_words(&log, 8), t.c.latched[1]), (vec![0x56], 0));
    t.run(100_000_000);
    assert_eq!((sent_words(&log, 8), t.c.latched[1]), (vec![0x56, 0x78], 1));
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
#[test]
fn spi_master_rx_dma_chained() {
    let mut t = T::noboot();
    let log = std::rc::Rc::new(std::cell::RefCell::new(Vec::new()));
    t.c.spi.push((
        (0, None),
        Box::new(Echo {
            log: log.clone(),
            next: 0x100,
        }),
    ));
    // the first block is programmed explicitly (HWR 3-35 note: SPI exception), CP points at
    // the next TCB (table 3-16: CP, C, IM, II ascending; CP register points at II) with PCI
    let tcb2 = [0u32, 2, 1, 0x90100 & 0x7FFFF];
    for (k, &w) in tcb2.iter().enumerate() {
        t.c.wr(0x90210 + k as u32, w);
    }
    t.wr(0x1005, 2 << 1);
    t.wr(0x1080, 0x90000 & 0x7FFFF);
    t.wr(0x1081, 1);
    t.wr(0x1082, 3);
    t.wr(0x1000, (1 << 14) | (1 << 12) | (1 << 9) | (2 << 7) | 2); // 32-bit, TIMOD = DMA
    t.wr(0x1083, (0x90213 & 0x7FFFF) | (1 << 19));
    t.wr(0x1084, 1 | 2 | 4 | 0x10); // SPIDEN, SPIRCV, INTEN, SPICHEN
    t.run(100_000_000);
    let got: Vec<u32> = (0..3).map(|i| t.c.rd(0x90000 + i)).collect();
    assert_eq!(got, [0x101, 0x102, 0x103]);
    assert_eq!([t.c.rd(0x90100), t.c.rd(0x90101)], [0x104, 0x105]);
    // PCI after TCB 1 and the end of chain: two DMA interrupts on P1I
    assert_eq!(t.c.latched[1], 2);
    assert_eq!(t.rd(0x1084) & (1 << 15), 0);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
#[test]
fn spi_master_chain_starts_on_the_chain_pointer_write() {
    // HWR 16-28: with the port, its DMA and chaining enabled and II, IM, C initialised, the
    // write to CPSPI begins the chain
    let mut t = T::noboot();
    let log = std::rc::Rc::new(std::cell::RefCell::new(Vec::new()));
    let echo = Echo {
        log: log.clone(),
        next: 0,
    };
    t.c.spi.push(((0, None), Box::new(echo)));
    for (k, w) in [0u32, 1, 1, 0x91001 & 0x7FFFF].into_iter().enumerate() {
        t.c.wr(0x90210 + k as u32, w);
    }
    t.c.wr(0x91000, 0x11);
    t.c.wr(0x91001, 0x22);
    t.wr(0x1005, 2 << 1);
    t.wr(0x1000, (1 << 14) | (1 << 12) | (1 << 9) | 2);
    t.wr(0x1084, 1 | 4 | 0x10); // SPIDEN, transmit, INTEN, SPICHEN
    t.wr(0x1080, 0x91000 & 0x7FFFF);
    t.wr(0x1081, 1);
    t.wr(0x1082, 1);
    t.run(1_000_000);
    assert_eq!(sent_words(&log, 8), []);
    t.wr(0x1083, 0x90213 & 0x7FFFF);
    t.run(100_000_000);
    assert_eq!(sent_words(&log, 8), [0x11, 0x22]);
}

// TRLC-LINKS: REQ-SIM-011
#[test]
fn spi_master_tx_dma_intetc() {
    let mut t = T::noboot();
    let log = std::rc::Rc::new(std::cell::RefCell::new(Vec::new()));
    t.c.spi.push((
        (0, None),
        Box::new(Echo {
            log: log.clone(),
            next: 0,
        }),
    ));
    for i in 0..5 {
        t.c.wr(0x91000 + i, 0x10 + i);
    }
    t.wr(0x1005, 2 << 1);
    t.wr(0x1080, 0x91000 & 0x7FFFF);
    t.wr(0x1081, 1);
    t.wr(0x1082, 5);
    t.wr(0x1000, (1 << 14) | (1 << 12) | (1 << 9) | (1 << 7) | 2); // 16-bit
    t.wr(0x1084, 1 | 8); // SPIDEN, transmit, INTETC
                         // the count reaches zero while the last words are still in the FIFO: no interrupt yet
    assert_eq!(t.c.latched[1], 0);
    t.run(100_000_000);
    let sent: Vec<u32> = log
        .borrow()
        .iter()
        .filter(|e| e.1 == 16)
        .map(|e| e.0)
        .collect();
    assert_eq!(sent, [0x10, 0x11, 0x12, 0x13, 0x14]);
    assert_eq!(t.c.latched[1], 1);
    assert_ne!(t.rd(0x1002) & (1 << 7), 0); // SPIFE
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn spi_multimaster_error() {
    let mut t = T::noboot();
    // SPI_DS_I low (DPI pin 4 by default), master with ISSEN: MME
    t.p.spi_set_ds(0, false, &mut t.c);
    t.wr(0x1000, (1 << 14) | (1 << 12) | (1 << 4) | 1);
    assert_ne!(t.rd(0x1002) & (1 << 1), 0);
    assert_eq!(t.rd(0x1000) & ((1 << 14) | (1 << 12)), 0);
    assert!(t.c.line[1]);
    t.wr(0x1002, 1 << 1);
    assert!(!t.c.line[1]);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn spi_multimaster_error_during_a_word() {
    // the error disables the port: the word it interrupts is dropped, and a slave enabled
    // afterwards starts with a whole word
    let mut t = T::noboot();
    t.p.spi_set_ds(0, true, &mut t.c);
    t.wr(0x1005, 4 << 1);
    t.wr(0x1000, (1 << 14) | (1 << 12) | (1 << 9) | (1 << 4) | 1);
    t.wr(0x1003, 0xA5);
    t.run(100_000);
    t.p.spi_set_ds(0, false, &mut t.c);
    assert_ne!(t.rd(0x1002) & (1 << 1), 0);
    t.wr(0x1002, 1 << 1);
    t.wr(0x1000, (1 << 14) | (1 << 9) | 1); // slave
    t.wr(0x1003, 0x3C);
    assert_eq!(t.p.spi_slave_xfer(0, (0x81, 8), &mut t.c), 0x3C);
    assert_eq!(t.rd(0x1004), 0x81);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn spi_packing_8_to_16() {
    let mut t = T::noboot();
    // slave, core RX, PACKEN, 8-bit, MSB first
    t.wr(0x1000, (1 << 14) | (1 << 15) | (1 << 10) | (1 << 9));
    t.p.spi_set_ds(0, false, &mut t.c);
    t.p.spi_slave_xfer(0, (0x12, 8), &mut t.c);
    assert_eq!(t.rd(0x1002) & (1 << 5), 0); // first byte does not complete a word
    t.p.spi_slave_xfer(0, (0x34, 8), &mut t.c);
    assert_eq!(t.rd(0x1004), 0x0034_0012);
}

// TRLC-LINKS: REQ-SIM-041
#[test]
fn trace_records_core_and_dma_accesses() {
    let mut t = T::noboot();
    t.p.trace_enabled = true;
    t.c.now = 1234;
    t.wr(0x1C35, 0x20);
    assert_eq!(t.rd(0x1C35), 0x20);
    let tr = t.p.take_trace();
    assert_eq!(tr.len(), 2);
    assert_eq!(tr[0].name, "DPI_IMASK_RE");
    assert!(tr[0].write && !tr[1].write);
    assert_eq!(
        (tr[0].at, tr[0].initiator, tr[0].value),
        (1234, crate::Initiator::Core, 0x20)
    );
    // a slave receive DMA of one word: DMA initiator on memory
    t.wr(0x1080, 0x90000 & 0x7FFFF);
    t.wr(0x1081, 1);
    t.wr(0x1082, 1);
    t.wr(0x1000, (1 << 14) | (1 << 10) | (1 << 9) | (2 << 7) | 2);
    t.wr(0x1084, 1 | 2);
    t.p.spi_set_ds(0, false, &mut t.c);
    t.p.take_trace();
    t.p.spi_slave_xfer(0, (0xCAFE_F00D, 32), &mut t.c);
    let tr = t.p.take_trace();
    assert!(tr
        .iter()
        .any(|r| matches!(r.initiator, crate::Initiator::Dma(_))
            && r.name == "mem"
            && r.addr == 0x90000
            && r.value == 0xCAFE_F00D
            && r.write));
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn every_register_resets_to_appendix_b() {
    let t = T::noboot();
    let mut bad = Vec::new();
    for &(name, addr, rst, other, undef) in crate::appb::APPB {
        // reset "hardware dependent" or composed by the model (documented exceptions)
        let exception = matches!(name, "PMCTL" | "ROMID" | "UART0MODE");
        if other.is_empty() && !undef && !exception {
            bad.extend(appb_mismatches(&t, (name, addr, rst)));
        }
    }
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

// TRLC-LINKS: REQ-SIM-008
/// How the register `name` at `addr` differs from appendix B (reset value `rst`, name).
fn appb_mismatches(t: &T, (name, addr, rst): (&str, u32, u32)) -> Vec<String> {
    let mut bad = Vec::new();
    match t.p.peek(addr) {
        None => bad.push(format!("{name} {addr:#x} not mapped")),
        Some(v) if v != rst => bad.push(format!("{name} {addr:#x}: {v:#x} != {rst:#x}")),
        _ => {}
    }
    let alias = crate::appb::APPB.iter().any(|e| e.1 == addr && e.0 != name);
    if !alias && t.p.reg_name(addr) != Some(name) {
        bad.push(format!(
            "{addr:#x}: {name} is named {:?}",
            t.p.reg_name(addr)
        ));
    }
    bad
}

// TRLC-LINKS: REQ-SIM-009
#[test]
fn other_variant_registers_are_reported() {
    let mut t = T::noboot();
    t.p.take_log();
    t.rd(0x5400); // WDTCTL: ADSP-2147x/2148x only
    let l = t.p.take_log();
    assert!(l[0].unimpl && l[0].msg.contains("WDTCTL") && l[0].msg.contains("not present"));
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
fn route_timer0_to_dpi10(t: &mut T) {
    let v = t.rd(0x1C11);
    t.wr(0x1C11, (v & !(0x3F << 24)) | (0x10 << 24)); // DPI_PB10_I = TIMER0_O
    let v = t.rd(0x1C21);
    t.wr(0x1C21, (v & !(0x3F << 24)) | (0x05 << 24)); // DPI_PBEN10_I = TIMER0_PBEN_O
}

// TRLC-LINKS: REQ-SIM-008
fn pin_edges(out: &[Output], port: Port, pin: u8) -> Vec<(Ps, Option<bool>)> {
    out.iter()
        .filter_map(|o| match *o {
            Output::Pin {
                at,
                port: p,
                pin: n,
                level,
            } if p == port && n == pin => Some((at, level)),
            _ => None,
        })
        .collect()
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
#[test]
fn timer_pwm_out_waveform_and_irq() {
    let mut t = T::noboot();
    route_timer0_to_dpi10(&mut t);
    // PWM_OUT, PULSE = 1, PRDCNT, IRQEN; period 10, width 3 (PCLK = 75 MHz)
    t.wr(0x1401, 0x1D);
    t.wr(0x1403, 10);
    t.wr(0x1404, 3);
    t.p.take_outputs();
    t.c.now = 1_000_000;
    t.wr(0x1400, 1 << 8); // TIM0EN
    assert_eq!(t.rd(0x1400) & 0x300, 0x300); // enable reads on both bits
    t.run(2_000_000);
    let pclk = |n: u64| (n as u128 * 1_000_000_000_000 / 75_000_000) as u64;
    let e = pin_edges(&t.p.take_outputs(), Port::Dpi, 10);
    let t0 = 1_000_000 + pclk(3); // 3 PCLK enable latency
    let want = [
        (t0, Some(true)),
        (t0 + pclk(6), Some(false)),
        (t0 + pclk(6) + pclk(14), Some(true)),
    ];
    assert_eq!(e[..3], want);
    // GPTMR0 -> P2I, level until W1C
    assert_eq!((t.c.line[2], t.rd(0x1400) & 1), (true, 1));
    t.wr(0x1400, 1);
    assert!(!t.c.line[2]);
    // disable: output deasserts, counter frozen
    t.wr(0x1400, 1 << 9);
    assert_eq!(t.rd(0x1400) & 0x300, 0);
    let c = t.rd(0x1402);
    t.run(1_000_000);
    assert_eq!(t.rd(0x1402), c);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn timer_pwm_invalid_width_sets_ovf() {
    let mut t = T::noboot();
    t.wr(0x1409, 0x1D); // timer 1
    t.wr(0x140B, 5);
    t.wr(0x140C, 5); // width == period
    t.wr(0x1400, 1 << 10);
    t.run(1_000_000);
    let st = t.rd(0x1400);
    assert_eq!(st & 0x22, 0x22); // TIM1OVF | TIM1IRQ
    assert!(t.c.line[10]); // GPTMR1 -> P10I
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn timer_single_pulse_stops() {
    let mut t = T::noboot();
    t.wr(0x1401, 0x15); // PWM, PULSE, IRQEN, PRDCNT = 0
    t.wr(0x1403, 100);
    t.wr(0x1404, 50);
    t.wr(0x1400, 1 << 8);
    t.run(10_000_000);
    assert_eq!(t.rd(0x1400) & 0x301, 1); // IRQ, disabled again
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
#[test]
fn timer_width_capture_and_ext_clk() {
    let mut t = T::noboot();
    // TIMER0_I = DPI_PB05_O (SRU2_INPUT2 bits 4-0, code 6)
    t.wr(0x1C02, 6);
    t.p.set_pin((Port::Dpi, 5), false, &mut t.c);
    t.wr(0x1401, 0x1E); // WDTH_CAP, PULSE (rising lead), PRDCNT, IRQEN
    t.wr(0x1400, 1 << 8);
    t.run(1_000_000);
    let pclk = |n: u64| (n as u128 * 1_000_000_000_000 / 75_000_000) as u64;
    // high for 200 PCLK, low for 300 PCLK
    let base = t.c.now;
    for k in 0..2u64 {
        t.c.now = base + pclk(500 * k);
        t.p.set_pin((Port::Dpi, 5), true, &mut t.c);
        t.c.now = base + pclk(500 * k + 200);
        t.p.set_pin((Port::Dpi, 5), false, &mut t.c);
    }
    t.c.now = base + pclk(1000);
    t.p.set_pin((Port::Dpi, 5), true, &mut t.c);
    assert_eq!(t.rd(0x1404), 100); // width = 200 PCLK / 2
    assert_eq!(t.rd(0x1403), 250); // period = 500 PCLK / 2
    assert_eq!(t.rd(0x1400) & 1, 1);
    // EXT_CLK: period 3 -> IRQ every 3 rising edges
    t.wr(0x1400, (1 << 9) | 1);
    t.wr(0x1401, 0x13);
    t.wr(0x1403, 3);
    t.wr(0x1400, 1 << 8);
    t.run(1_000_000);
    let mut irqs = 0;
    for _ in 0..9 {
        t.p.set_pin((Port::Dpi, 5), false, &mut t.c);
        t.p.set_pin((Port::Dpi, 5), true, &mut t.c);
        if t.rd(0x1400) & 1 != 0 {
            irqs += 1;
            t.wr(0x1400, 1);
        }
    }
    assert_eq!(irqs, 3);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
#[test]
fn ddr2_power_up_sequence_and_access_checks() {
    let mut t = T::noboot();
    assert_eq!(t.rd(0x181E), 0x9); // CI | RS
    assert_ne!(t.rd(0x1853) & (1 << 30), 0); // DLL locked after reset
    t.wn("EPCTL", 0xF1); // bank 0 is DDR2
    assert!(!t.p.ext_access(0x20_0000, false, &mut t.c)); // before power-up: reported
    t.wn("DDR2RRC", 0x60C);
    t.wn("DDR2CTL0", 0x0001_8018 | (1 << 15)); // DDR2PSS
    assert_eq!(
        t.rd(0x1812) & (1 << 15),
        0,
        "RW1S: clears on the next clock (A-40)"
    );
    let st = t.rd(0x181E);
    assert_eq!(st & 0x5, 0x4); // PUA set, CI clear
    let ns = |n: u64| n * 1_000_000_000_000 / 75_000_000; // DDR2 clock 75 MHz
    t.run(ns(680) - 1);
    assert_ne!(t.rd(0x181E) & 0x4, 0);
    t.run(1);
    let st = t.rd(0x181E);
    assert_eq!(st & 0x8C, 0x80); // RS and PUA clear, calibrating
    t.run(ns(660));
    assert_eq!(t.rd(0x181E) & 0x18F, 0x101); // CI | DLLCALDONE
    assert_eq!(t.rd(0x1812) & (1 << 15), 0);
    assert!(t.p.ddr2_ready());
    assert!(t.p.ext_access(0x20_0000, true, &mut t.c));
    // interface disabled: access error, sticky, cleared by writing 0
    let c = t.rd(0x1812);
    t.wr(0x1812, c | 1);
    assert!(!t.p.ext_access(0x20_0004, false, &mut t.c));
    assert_ne!(t.rd(0x181E) & 0x10, 0);
    t.wr(0x181E, 0);
    assert_eq!(t.rd(0x181E) & 0x10, 0);
    // AMI bank 1 without AMIEN: void access
    assert!(!t.p.ext_access(0x0400_0000, false, &mut t.c));
    t.wn("AMICTL1", 1 | (3 << 6));
    assert!(t.p.ext_access(0x0400_0000, false, &mut t.c));
    assert_eq!(t.p.ami_config(1).wait_states, 3);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn ep_dma_standard_and_circular() {
    let mut t = T::noboot();
    t.wn("AMICTL0", 1 | (1 << 6)); // bank 0 AMI, WS 1
    for i in 0..8 {
        t.c.wr(0x91000 + i, 0x100 + i);
    }
    // internal -> external, standard
    t.wn("IIEP0", 0x91000);
    t.wn("IMEP0", 1);
    t.wn("ICEP0", 8);
    t.wn("EIEP0", 0x20_0000);
    t.wn("EMEP0", 2);
    assert_eq!(t.rn("ECEP0"), 8);
    t.wn("DMAC0", 1 | 2); // DEN | TRAN
    assert_ne!(t.rn("DMAC0") & (1 << 20), 0); // DMAS
    t.run(100_000_000);
    for i in 0..8 {
        assert_eq!(t.c.rd(0x20_0000 + 2 * i), 0x100 + i);
    }
    assert_eq!(t.c.latched[9], 1); // EPDM0 -> P9I
    assert_eq!(t.rn("DMAC0") & (1 << 20), 0);
    // circular external -> internal: base 0x300000, length 3
    for i in 0..3 {
        t.c.wr(0x30_0000 + i, 0xA0 + i);
    }
    t.wn("DMAC0", 0);
    t.wn("IIEP0", 0x92000);
    t.wn("ICEP0", 7);
    t.wn("EIEP0", 0x30_0001);
    t.wn("EMEP0", 1);
    t.wn("EBEP0", 0x30_0000);
    t.wn("ELEP0", 3);
    t.wn("DMAC0", 1 | 0x10);
    t.run(100_000_000);
    let got: Vec<u32> = (0..7).map(|i| t.c.rd(0x92000 + i)).collect();
    assert_eq!(got, [0xA1, 0xA2, 0xA0, 0xA1, 0xA2, 0xA0, 0xA1]);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
#[test]
fn ep_dma_interrupts_after_its_last_word() {
    // the interrupt comes at the end of the block, not before the external port has moved
    // its words
    let mut t = T::noboot();
    t.wn("AMICTL0", 1 | (31 << 6)); // bank 0 AMI, 31 wait states
    t.wn("IIEP0", 0x91000);
    t.wn("IMEP0", 1);
    t.wn("ICEP0", 8);
    t.wn("EIEP0", 0x20_0000);
    t.wn("EMEP0", 1);
    t.wn("DMAC0", 1 | 2);
    let start = t.c.now;
    while t.c.latched[9] == 0 {
        assert_ne!(t.rn("DMAC0") & (1 << 20), 0); // DMAS
        t.run(1000);
    }
    let busy = t.p.dma_stats().ext.busy_ps as Ps;
    assert!(busy > 0 && t.c.now - start >= busy, "{busy}");
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn ep_dma_chained_direction_on_the_fly() {
    let mut t = T::noboot();
    t.wn("AMICTL0", 1);
    for i in 0..4 {
        t.c.wr(0x91000 + i, 0x55 + i);
    }
    // TCB order CP, EM, EI, C, IM, II (table 3-23); CP register points at II
    // TCB A at 0x90100..0x90105: internal 0x91000 -> external 0x200100, 4 words, then TCB B
    // TCB B at 0x90200..0x90205: external 0x200100 -> internal 0x93000 (CPDR = 0), end
    let b_ptr = 0x90205 & 0x7FFFF;
    let a = [b_ptr | (1 << 19), 1, 0x20_0100, 4, 1, 0x91000];
    let b = [0, 1, 0x20_0100, 4, 1, 0x93000];
    for k in 0..6 {
        t.c.wr(0x90100 + k, a[k as usize]);
        t.c.wr(0x90200 + k, b[k as usize]);
    }
    t.wn("DMAC0", 1 | 4 | (1 << 8)); // DEN | CHEN | OFCEN
    t.wn("CPEP0", (0x90105 & 0x7FFFF) | (1 << 20)); // TCB A, CPDR = 1 (internal reads)
    t.run(100_000_000);
    let got: Vec<u32> = (0..4).map(|i| t.c.rd(0x93000 + i)).collect();
    assert_eq!(got, [0x55, 0x56, 0x57, 0x58]);
    assert_eq!(t.c.latched[9], 2); // PCI after A, end of chain after B
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
#[test]
fn mtm_block_copy_timing_and_interrupt() {
    let mut t = T::noboot();
    for i in 0..10 {
        t.c.wr(0x98000 + i, 0xC0 + i);
    }
    t.wn("IIMTMR", 0x98000);
    t.wn("IMMTMR", 1);
    t.wn("CMTMR", 10);
    t.wn("IIMTMW", 0x99000);
    t.wn("IMMTMW", 1);
    t.wn("CMTMW", 10);
    t.wn("MTMCTL", 2); // flush
    t.wn("MTMCTL", 1);
    // 2 PCLK latency + 5 x 12 PCLK at 75 MHz (HWR 6-6)
    let end = 62 * 1_000_000_000_000 / 75_000_000;
    t.run(end - 1000);
    let active = t.rn("MTMCTL") & (3 << 16);
    assert_eq!((active, t.c.latched[15]), (3 << 16, 0));
    t.run(1001);
    for i in 0..10 {
        assert_eq!(t.c.rd(0x99000 + i), 0xC0 + i);
    }
    assert_eq!(t.c.latched[15], 1); // MTM -> P15I
    assert_eq!(t.rn("MTMCTL") & (3 << 16), 0);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn spistat_spif_at_reset_and_after_disable() {
    let mut t = T::noboot();
    assert_eq!(t.rd(0x1002) & 1, 1);
    assert_eq!(t.rd(0x2802) & 1, 1);
    // SPI slave boot leaves a word in progress; disabling the port sets SPIF again
    let mut t = T::new(Config::default());
    t.wr(0x1000, 0);
    assert_eq!(t.rd(0x1002) & 1, 1);
}

// TRLC-LINKS: REQ-SIM-008
// Scatter (figure 4-28): 3 taps of 4 words, offsets from a tap list; gather back with
// a circular external buffer.
#[test]
fn ep_dma_scatter_gather() {
    let mut t = T::noboot();
    t.wn("AMICTL0", 1);
    ep_scatter(&mut t);
    ep_gather_circular(&mut t);
}

// TRLC-LINKS: REQ-SIM-008
fn ep_scatter(t: &mut T) {
    for i in 0..12 {
        t.c.wr(0x91000 + i, 0x300 + i);
    }
    let tl = [0x10u32, 0x40, (-0x8i32 as u32) & 0x07FF_FFFF];
    for (k, v) in tl.iter().enumerate() {
        t.c.wr(0x91100 + k as u32, *v);
    }
    t.wn("IIEP0", 0x91000);
    t.wn("IMEP0", 1);
    t.wn("ICEP0", 4);
    t.wn("EIEP0", 0x20_0100);
    t.wn("EMEP0", 1);
    t.wn("TPEP0", 0x91100);
    t.wn("TCEP0", 3);
    t.wn("DMAC0", 1 | 2 | (1 << 9)); // DEN | TRAN | TLEN
    t.run(100_000_000);
    for (k, off) in [0x10i32, 0x40, -0x8].iter().enumerate() {
        let got: Vec<u32> = (0..4)
            .map(|j| t.c.rd((0x20_0100 + off + j) as u32))
            .collect();
        let want: Vec<u32> = (0..4).map(|j| 0x300 + 4 * k as u32 + j).collect();
        assert_eq!(got, want, "tap {k}");
    }
    assert_eq!(t.rn("EIEP0"), 0x20_0100); // pre-modify: EIEP unchanged
    assert_eq!(t.c.latched[9], 1);
}

// TRLC-LINKS: REQ-SIM-008
/// Gather, circular: base 0x200100, length 0x20; tap offset 0x1E wraps after two words.
fn ep_gather_circular(t: &mut T) {
    t.wn("DMAC0", 0);
    t.c.wr(0x91100, 0x1E);
    t.wn("IIEP0", 0x92000);
    t.wn("ICEP0", 4);
    t.wn("EIEP0", 0x20_0100);
    t.wn("EBEP0", 0x20_0100);
    t.wn("ELEP0", 0x20);
    t.wn("TPEP0", 0x91100);
    t.wn("TCEP0", 1);
    for j in 0..4 {
        let a = 0x20_0100 + (0x1E + j) % 0x20;
        t.c.wr(a, 0x700 + j);
    }
    t.wn("DMAC0", 1 | (1 << 9) | (1 << 4)); // DEN | TLEN | CBEN
    t.run(100_000_000);
    let got: Vec<u32> = (0..4).map(|i| t.c.rd(0x92000 + i)).collect();
    assert_eq!(got, [0x700, 0x701, 0x702, 0x703]);
    assert_eq!(t.c.latched[9], 2);
}

// TRLC-LINKS: REQ-SIM-008
// Delay line (figures 4-32/4-33): 4 writes into a circular delay line, EIEP written back,
// then 2 taps of 2 reads relative to the new write pointer.
#[test]
fn ep_dma_delay_line() {
    let mut t = T::noboot();
    t.wn("AMICTL0", 1);
    for i in 0..4 {
        t.c.wr(0x91000 + i, 0x500 + i);
    }
    // delay line 0x200000..0x20000F; old contents
    for i in 0..16 {
        t.c.wr(0x20_0000 + i, 0x900 + i);
    }
    t.c.wr(0x91100, (-4i32 as u32) & 0x07FF_FFFF); // the newest 4 written words
    t.c.wr(0x91101, 2); // 2 words past the write pointer: old data
                        // TCB ascending from top-12: CPEP, TPEP, TCEP, RMEP, RCEP, RIEP, ELEP, EBEP, EMEP, EIEP,
                        // ICEP, IMEP, IIEP
    let tcb = [
        0, 0x91100, 2, 1, 2, 0x93000, 16, 0x20_0000, 1, 0x20_000E, 4, 1, 0x91000,
    ];
    for (k, v) in tcb.iter().enumerate() {
        t.c.wr(0x90300 + k as u32, *v);
    }
    t.wn("DMAC0", 1 | 4 | (1 << 3) | (1 << 4)); // DEN | CHEN | DLEN | CBEN
    t.wn("CPEP0", 0x9030C & 0x7FFFF);
    t.run(100_000_000);
    // writes at 0x20000E, F, 0, 1 (circular); the write pointer is now 0x200002
    assert_eq!(t.c.rd(0x20_000E), 0x500);
    assert_eq!(t.c.rd(0x20_0001), 0x503);
    assert_eq!(t.c.rd(0x9030C - 3), 0x20_0002); // EIEP written back
                                                // tap 0: 0x200002 - 4 = 0x20000E, F; tap 1: 0x200004, 5
    let got: Vec<u32> = (0..4).map(|i| t.c.rd(0x93000 + i)).collect();
    assert_eq!(got, [0x500, 0x501, 0x904, 0x905]);
    assert_eq!(t.c.latched[9], 1);
}

// TRLC-LINKS: REQ-SIM-008
// Center-aligned paired PWM: period start interrupts, phase bit, on-times with dead time.
#[test]
fn pwm_center_paired_and_interrupts() {
    let mut t = T::noboot();
    let v = t.rd(0x2202);
    t.wr(0x2202, (v & !(0x1F << 25)) | (0x18 << 25)); // PWM -> P17I
    t.wn("PWMPERIOD0", 100);
    t.wn("PWMDT0", 5);
    t.wn("PWMA0", 10);
    t.wn("PWMB0", (-60i32) as u32 & 0xFFFF); // below the range: B high side full off
    t.wn("PWMCTL0", 1 | 2 | (1 << 5)); // center, paired, IRQEN
    t.wn("PWMGCTL", 1); // PWM_EN0
    assert_eq!(t.rn("PWMGCTL") & 3, 3);
    assert!(t.c.line[17]);
    assert_eq!(t.rn("PWMGSTAT"), 1);
    assert_eq!(t.rn("PWMSTAT0") & 5, 4); // first half, paired
    t.wn("PWMGSTAT", 1);
    assert!(!t.c.line[17]);
    let pclk = 1_000_000_000_000u64 / 75_000_000;
    // per half: AH = 50 + 10 - 5, AL = 50 - 10 - 5 (8-8, 8-9)
    let on = t.p.pwm_on_times(0).unwrap();
    assert_eq!(on[0], t.p.pwm_period(0) * 110 / 200);
    assert_eq!(on[1], t.p.pwm_period(0) * 70 / 200);
    assert_eq!(on[2], 0);
    assert!(on[3] > 0);
    // mid-point: second half, no interrupt in single update
    t.run(100 * pclk + pclk / 2);
    assert_eq!(t.rn("PWMSTAT0") & 1, 1);
    assert!(!t.c.line[17]);
    // next period start: interrupt again
    t.run(100 * pclk);
    assert!(t.c.line[17]);
    assert_eq!(t.rn("PWMSTAT0") & 1, 0);
    // disable: counter stops, outputs report None
    t.wn("PWMGCTL", 2);
    assert_eq!(t.rn("PWMGCTL") & 3, 0);
    assert!(t.p.pwm_on_times(0).is_none());
    // output disable and crossover on A
    t.wn("PWMSEG0", (1 << 5) | (1 << 2)); // A crossover, AH disabled
    t.wn("PWMGCTL", 1);
    let on = t.p.pwm_on_times(0).unwrap();
    assert_eq!(on[0], 0);
    assert_eq!(on[1], t.p.pwm_period(0) * 110 / 200);
}

// TRLC-LINKS: REQ-SIM-008
// SPI transmits by DMA and SPIB receives by DMA on the same slave pins: SRU2 routes SPIB's
// clock, MOSI and DS inputs from SPI's pins, and the board's transfer reaches both ports.
#[test]
fn spi_and_spib_slaves_share_pins() {
    let mut t = T::noboot();
    let i0 = t.rd(0x1C00);
    let f = |v: u32, sh: u32| (v >> sh) & 31;
    // SPIB_MOSI_I (INPUT0 bits 24-20) = SPI_MOSI_I's source; SPIB_DS_I / SPIB_CLK_I
    // (INPUT1 bits 4-0 / 9-5) = SPI_DS_I / SPI_CLK_I's sources
    t.wr(0x1C00, (i0 & !(31 << 20)) | f(i0, 0) << 20);
    let i1 = t.rd(0x1C01);
    t.wr(0x1C01, (i1 & !0x3FF) | f(i0, 10) | f(i0, 15) << 5);
    for k in 0..4u32 {
        t.c.wr(0x9C000 + k, 0xA000 + k);
    }
    // SPI: slave, TX DMA of 4 words; SPIB: slave, RX DMA of 4 words (16-bit, MSB first)
    let ctl = (1 << 14) | (1 << 10) | (1 << 9) | (1 << 7) | 2;
    t.wn("IISPI", 0x9C000);
    t.wn("IMSPI", 1);
    t.wn("CSPI", 4);
    t.wn("SPICTL", ctl);
    t.wn("SPIDMAC", 1 | 4);
    t.wn("IISPIB", 0x9C100);
    t.wn("IMSPIB", 1);
    t.wn("CSPIB", 4);
    t.wn("SPICTLB", ctl);
    t.wn("SPIDMACB", 1 | 2 | 4);
    t.p.spi_set_ds(0, true, &mut t.c);
    t.p.spi_set_ds(0, false, &mut t.c);
    let mut miso = vec![];
    for k in 0..4u32 {
        miso.push(t.p.spi_slave_xfer(0, (0x5000 + k, 16), &mut t.c));
    }
    let got: Vec<u32> = (0..4).map(|k| t.c.rd(0x9C100 + k) & 0xFFFF).collect();
    assert_eq!(got, [0x5000, 0x5001, 0x5002, 0x5003]);
    assert_eq!(miso, [0xA000, 0xA001, 0xA002, 0xA003]);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
/// DDR2 bank 0 powered up with the HWR 4-149 example timings (CL 4, AL 0, tRCD 4, tRP 4, 8
/// banks: tRP + 1), 512 columns, refresh every 1000 clocks for tRFC 20, read optimisation off.
/// Returns the DDR2CTL0 value, the DDR2 clock, the core's instruction overlap (one CCLK,
/// rounded up: the core is held for an access less its own cycle) and a time well inside
/// the first refresh interval.
fn ddr2_timed() -> (T, u32, Ps, Ps, Ps) {
    let mut t = T::noboot();
    t.wn("EPCTL", 0xF0 | 1); // bank 0 DDR2
    t.wn("DDR2CTL1", (4 << 12) | (4 << 5) | 9);
    t.wn("DDR2CTL2", (4 << 4) | 2);
    t.wn("DDR2RRC", (20 << 21) | 1000);
    let c0 = (2 << 2) | (1 << 5) | (1 << 16);
    t.wn("DDR2CTL0", c0 | (1 << 15));
    t.run(1_000_000_000);
    assert!(t.p.ddr2_ready());
    let ck = 1_000_000_000_000u64 / t.p.ep_clk_hz();
    let ov = 1_000_000_000_000u64.div_ceil(t.p.cclk_hz());
    let at = t.c.now + 10 * ck;
    (t, c0, ck, ov, at)
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
// DDR2 access timing (open question 57): CAS, rows and read optimisation.
#[test]
fn ddr2_core_access_timing() {
    use crate::ExtKind::{Read, Write};
    let (mut t, c0, ck, ov, at) = ddr2_timed();
    // isolated non-sequential read: CL + 6.5 clocks; the first one also activates (tRCD 4)
    let rd = 21 * ck / 2;
    let a = t.p.ext_core_time((0x20_0000, Read), at, &mut t.c);
    assert_eq!(a, 4 * ck + rd - ov);
    // same row, not sequential (optimisation off)
    let a =
        t.p.ext_core_time((0x20_0010, Read), at + 100 * ck, &mut t.c);
    assert_eq!(a, rd - ov);
    // posted write in the same row: 1
    let a =
        t.p.ext_core_time((0x20_0011, Write), at + 200 * ck, &mut t.c);
    assert_eq!(a, ck - ov);
    // another row of the same bank: tRP + 1 + tRCD (page interleaving: 512 columns x 8 banks
    // = 4096 units = 2048 words per row)
    let a =
        t.p.ext_core_time((0x20_0000 + 2048, Read), at + 300 * ck, &mut t.c);
    assert_eq!(a, (5 + 4) * ck + rd - ov);
    // read optimisation with modifier 1: a sequential read issued back to back (in the
    // instruction after the previous read's data) takes 1 clock (HWR 4-101)
    t.wn("DDR2CTL0", c0 | (1 << 27) | (1 << 28));
    let h =
        t.p.ext_core_time((0x20_0800, Read), at + 400 * ck, &mut t.c);
    let next = at + 400 * ck + ov + h;
    let a = t.p.ext_core_time((0x20_0801, Read), next, &mut t.c);
    assert_eq!(a, ck - ov);
    // with a cycle between them, not sequential: CL + 6.5, + 0.5 for the wrong prediction
    let h =
        t.p.ext_core_time((0x20_0802, Read), next + ov + a + ov, &mut t.c);
    assert_eq!(h, 11 * ck - ov);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
// DDR2 refresh and instruction fetch timing (open question 57).
#[test]
fn ddr2_refresh_and_fetch_timing() {
    use crate::ExtKind::{Fetch, Read};
    let (mut t, c0, ck, ov, at) = ddr2_timed();
    t.wn("DDR2CTL0", c0 | (1 << 27) | (1 << 28));
    // during a refresh (at k x RDIV, tRFC long) the access waits and the row is closed:
    // tRFC - 5, tRCD, CL + 6.5 + 0.5 (DDR2OPT on, interrupted)
    let t0 = t.p.ddr2_refresh_origin();
    let k = (at + 600 * ck - t0) / (1000 * ck) + 1;
    let r = t0 + k * 1000 * ck + 5 * ck;
    let a = t.p.ext_core_time((0x20_0803, Read), r, &mut t.c);
    assert_eq!(a, 15 * ck + 4 * ck + 11 * ck - ov);
    // VISA parcels at 0x600000+ are sequential when they step by 1-3 parcels (half a clock
    // each), ISA words when they step by 1 (1.5 clocks); the core is held for them less its
    // instruction cycle, as for data
    let f0 = r + 100 * ck;
    t.p.ext_core_time((0x60_0000, Fetch), f0, &mut t.c);
    let f = |t: &mut T, a: u32, d: u64| t.p.ext_core_time((a, Fetch), f0 + d * ck, &mut t.c);
    assert_eq!(f(&mut t, 0x60_0003, 50), 3 * ck / 2 - ov);
    assert_eq!(f(&mut t, 0x60_0004, 60), (ck / 2).saturating_sub(ov));
    // another internal bank, closed: tRCD + CL + 8
    assert_eq!(f(&mut t, 0x60_0100, 70), (4 + 12) * ck - ov);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
/// Core cycles of each of 64 instructions fetched from DDR2 one after the other, issued as
/// the core does (each takes one CCLK plus its hold rounded up to CCLK), from ISA word
/// 0x201000 stepping by `step` words; with `data`, each instruction also reads DDR2
/// where its fetch's hold ended (`sharc::Core::fetch`, `mem_read`).
fn ddr2_fetch_cycles(t: &mut T, step: u32, data: bool) -> Vec<u64> {
    use crate::ExtKind::{Fetch, Read};
    let hz = t.p.cclk_hz();
    let mut at = t.c.now + 1_000_000;
    let cycle = 1_000_000_000_000u64.div_ceil(hz);
    let mut v = vec![];
    for k in 0..64u32 {
        let mut hold =
            t.p.ext_core_time((0x20_1000 + k * step, Fetch), at, &mut t.c);
        if data {
            // another internal bank (512 columns): its row stays open
            hold +=
                t.p.ext_core_time((0x20_1100 + 2 * k, Read), at + hold, &mut t.c);
        }
        let n = 1 + (hold as u128 * hz as u128).div_ceil(1_000_000_000_000) as u64;
        v.push(n);
        at += n * cycle;
    }
    v
}

// TRLC-LINKS: REQ-SIM-008
// Code in DDR2 runs at the HWR table 4-37 rates (CL 3): 2 ISA instructions per 3 DDR2 clocks
// sequentially (3 CCLK each at 2:1), 1 per 11 clocks (CL + 8 = 22 CCLK) non-sequentially; the
// data access of such an instruction does not overlap the instruction's cycle a second time.
#[test]
fn ddr2_fetch_throughput() {
    let (mut t, c0, _, _, _) = ddr2_timed();
    t.wn("DDR2CTL2", (3 << 4) | 2);
    t.wn("DDR2CTL0", c0);
    assert_eq!(t.p.cclk_hz(), 2 * t.p.ep_clk_hz());
    // all at the rate but the row openings (one per row used) and one refresh (every 1000
    // clocks)
    let at_rate = |v: &[u64], n: u64| v.iter().filter(|&&x| x != n).count() <= 3;
    let seq = ddr2_fetch_cycles(&mut t, 1, false);
    assert!(at_rate(&seq, 3), "{seq:?}");
    let non = ddr2_fetch_cycles(&mut t, 3, false);
    assert!(at_rate(&non, 22), "{non:?}");
    // a non-sequential read (CL + 6.5 = 9.5 clocks, 19 CCLK) in each instruction: it waits
    // for its fetch to leave the port (3 CCLK from the instruction's start) and gets no
    // second overlap: 1 + 3 + 19
    let both = ddr2_fetch_cycles(&mut t, 1, true);
    assert!(at_rate(&both, 1 + 3 + 19), "{both:?}");
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
/// DDR2 clocks a core loop of 1024 reads takes (HWR Listings 4-8..4-13, 4-149..4-152: CL 4,
/// AL 0, tRCD 4, tRP 4, core to DDR2 clock ratio 2:1), issuing the reads as the core does:
/// each read instruction takes one CCLK plus its stall (`ext_core_time` rounded up to CCLK,
/// `sharc::CoreSide::take_mem_stalls`), then `gap` instructions (NOPs) follow.
fn ddr2_listing_clocks(opt: bool, step: u32, gap: u64) -> f64 {
    use crate::ExtKind::Read;
    let mut t = T::noboot();
    t.wn("EPCTL", 0xF0 | 1);
    t.wn("DDR2CTL1", (4 << 12) | (4 << 5) | 9);
    t.wn("DDR2CTL2", (4 << 4) | 2);
    let c0 = (2 << 2) | (1 << 5) | (1 << 16);
    t.wn("DDR2CTL0", c0 | (1 << 15));
    t.run(1_000_000_000);
    assert!(t.p.ddr2_ready());
    // DDR2OPT with DDR2MODIFY = 1 as in every listing ("bit set ustat1 DDR2OPT|DDR2MODIFY1")
    let opt_bits = if opt { (1 << 27) | (1 << 28) } else { 0 };
    t.wn("DDR2CTL0", c0 | opt_bits);
    assert_eq!(t.p.cclk_hz(), 2 * t.p.ep_clk_hz());
    let hz = t.p.cclk_hz();
    let ck = 1_000_000_000_000u64 / t.p.ep_clk_hz();
    // core time of cycle n, exact to the ps as `CoreSide::time_of`
    let t0 = t.c.now + 10 * ck;
    let time = |n: u64| t0 + (n as u128 * 1_000_000_000_000 / hz as u128) as Ps;
    let mut n = 0u64;
    for k in 0..1024u32 {
        let at = time(n);
        let hold =
            t.p.ext_core_time((0x20_0000 + k * step, Read), at, &mut t.c);
        let stall = (hold as u128 * hz as u128).div_ceil(1_000_000_000_000) as u64;
        n += 1 + stall + gap;
    }
    let at = time(n);
    (at - t0) as f64 / ck as f64
}

// TRLC-LINKS: REQ-SIM-008
// HWR read optimisation listings: back-to-back reads only (open question 57). The model is
// within 5 % of each listing's DDR2 clock count.
#[test]
fn ddr2_read_optimisation_listings() {
    let cases = [
        ("4-8 opt, M 1, back to back", true, 1, 0, 1070.0),
        ("4-9 opt, M 1, NOP between", true, 1, 1, 11794.0),
        ("4-10 opt, M 2, back to back", true, 2, 0, 11269.0),
        ("4-11 no opt, M 1, back to back", false, 1, 0, 5655.0),
        ("4-12 no opt, M 1, NOP between", false, 1, 1, 11272.0),
        ("4-13 no opt, M 2, back to back", false, 2, 0, 10249.0),
    ];
    for (name, opt, step, gap, hwr) in cases {
        let got = ddr2_listing_clocks(opt, step, gap);
        let err = (got - hwr) / hwr;
        eprintln!(
            "Listing {name}: {got:.0} DDR2 clocks (HWR {hwr}, {:+.1} %)",
            100.0 * err
        );
        assert!(err.abs() < 0.05, "Listing {name}: {got} vs {hwr}");
    }
    // the gain of DDR2OPT needs back-to-back reads; with a cycle between them it costs
    assert!(ddr2_listing_clocks(true, 1, 0) * 5.0 < ddr2_listing_clocks(false, 1, 0));
    assert!(ddr2_listing_clocks(true, 1, 1) > ddr2_listing_clocks(false, 1, 1));
}

// TRLC-LINKS: REQ-SIM-008
// Queued frames give the same memory and MISO words as per-frame calls.
#[test]
fn spi_slave_block_equals_per_frame() {
    let setup = || {
        let mut t = T::noboot();
        for k in 0..8u32 {
            t.c.wr(0x9C000 + k, 0xA000 + k);
        }
        t.wn("IISPI", 0x9C000);
        t.wn("IMSPI", 1);
        t.wn("CSPI", 8);
        t.wn("SPICTL", (1 << 14) | (1 << 10) | (1 << 9) | (1 << 7) | 2);
        t.wn("SPIDMAC", 1 | 4);
        t.p.spi_set_ds(0, true, &mut t.c);
        t.p.spi_set_ds(0, false, &mut t.c);
        t
    };
    let frame = 2_000_000u64; // 2 us per 16-bit frame
    let mut a = setup();
    let t0 = a.c.now;
    let mut ma = vec![];
    for k in 0..8u32 {
        a.c.now = t0 + (k as u64 + 1) * frame;
        ma.push(a.p.spi_slave_xfer(0, (0x100 + k, 16), &mut a.c));
    }
    let mut b = setup();
    let words: Vec<(Ps, u32)> = (0..8u32)
        .map(|k| (t0 + (k as u64 + 1) * frame, 0x100 + k))
        .collect();
    b.p.spi_slave_xfer_block(0, &words, 16);
    b.run(9 * frame);
    assert_eq!(b.p.spi_slave_take_miso(0), ma);
    assert_eq!(a.c.latched, b.c.latched);
    assert_eq!(a.rn("SPISTAT"), b.rn("SPISTAT"));
    assert_eq!(a.rn("CSPI"), b.rn("CSPI"));
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
// EP DMA from DDR2 pays the row activations: one per new row, tRP + 1 + tRCD on a conflict
// (open question 57).
#[test]
fn ddr2_ep_dma_row_timing() {
    let mut t = T::noboot();
    t.wn("EPCTL", 0xF0 | 1);
    t.wn("DDR2CTL1", (4 << 12) | (4 << 5) | 9);
    t.wn("DDR2CTL2", (4 << 4) | 2);
    t.wn("DDR2RRC", (20 << 21) | 0x3FFF);
    t.wn("DDR2CTL0", (2 << 2) | (1 << 5) | (1 << 16) | (1 << 15));
    t.run(1_000_000_000);
    let ck = 1_000_000_000_000u64 / t.p.ep_clk_hz();
    let dma = |t: &mut T, ext: u32| {
        t.p.dma_stats_clear();
        t.wn("DMAC0", 0);
        t.wn("IIEP0", 0x92000);
        t.wn("IMEP0", 1);
        t.wn("ICEP0", 8);
        t.wn("EIEP0", ext);
        t.wn("EMEP0", 1);
        t.wn("DMAC0", 1); // external -> internal
        t.run(10_000_000);
        t.p.dma_stats().ext.busy_ps as u64
    };
    // 8 words in one row: tRCD once + 8 x 1 clock
    assert_eq!(dma(&mut t, 0x20_0000), (4 + 8) * ck);
    // words 2044..2051: bank 7 row 0 (new: tRCD), then bank 0 row 1 while row 0 is open
    // (tRP + 1 + tRCD)
    assert_eq!(dma(&mut t, 0x20_0000 + 2044), (4 + 9 + 8) * ck);
}

// TRLC-LINKS: REQ-SIM-008
// HWR listing 23-2 (first method), x18 /2 from CLKIN 25 MHz: 450 MHz.
#[test]
fn pmctl_listing_23_2_450mhz() {
    let mut t = T::noboot();
    let v = t.rd(0x2000);
    let v = (v & !0x3F & !(3 << 6)) | 18 | (1 << 9); // PLLM 18, PLLD /2, DIVEN
    t.wr(0x2000, v);
    let v = (v | (1 << 15)) & !(1 << 9); // PLLBP, DIVEN clear
    t.wr(0x2000, v);
    assert_eq!(t.p.cclk_hz(), 25_000_000);
    t.run(200_000_000);
    let v = t.rd(0x2000) & !(1 << 15);
    t.wr(0x2000, v);
    assert_eq!(t.p.cclk_hz(), 450_000_000);
    assert_eq!(t.c.cclk_hz, 450_000_000);
}

// TRLC-LINKS: REQ-SIM-008
// Pure reads: stored registers yes; FIFO, read-to-clear and computed registers no.
#[test]
fn read_is_pure_classification() {
    let mut t = T::noboot();
    let a = |t: &T, n: &str| t.p.reg_addr(n).unwrap();
    for n in ["SPICTL", "IISPI", "SRU_CLK0", "PICR0", "DAI_IMASK_RE"] {
        let ad = a(&t, n);
        assert!(t.p.read_is_pure(ad), "{n}");
    }
    for n in [
        "UART0IIR",
        "UART0LSR",
        "LSTAT0",
        "RXLB0",
        "IDP_FIFO",
        "DIRSTAT",
        "FFTDMASTAT",
    ] {
        let ad = a(&t, n);
        assert!(!t.p.read_is_pure(ad), "{n}");
    }
    assert!(!t.p.read_is_pure(0x3_FFFF));
    // probing has no effect on the chip
    t.wn("UART0IER", 2);
    t.wn("UART0TXCTL", 1);
    let ad = a(&t, "UART0IIR");
    let _ = t.p.read_is_pure(ad);
    assert_eq!(t.rn("UART0IIR"), 2);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
// Many core accesses to DDR2 stay cheap: grants before the core's time are dropped.
#[test]
fn ext_core_time_does_not_accumulate() {
    let mut t = T::noboot();
    t.wn("EPCTL", 0xF0 | 1);
    t.wn("DDR2RRC", (20 << 21) | 1000);
    t.wn("DDR2CTL0", (2 << 2) | (1 << 5) | (1 << 16) | (1 << 15));
    t.run(1_000_000_000);
    let w0 = std::time::Instant::now();
    for k in 0..200_000u32 {
        let at = t.c.now + 100_000;
        let d = t.p.ext_core_time(
            (0x20_0000 + (k & 0xFFF), crate::ExtKind::Read),
            at,
            &mut t.c,
        );
        t.c.now = at + d;
    }
    assert!(w0.elapsed().as_secs_f64() < 5.0, "{:?}", w0.elapsed());
}

// TRLC-LINKS: REQ-SIM-008
// Core-fed slave TX (TIMOD = 01, 32-bit words over 16-bit host frames): the request rises
// when TXSPI enters the shift register, so an ISR that runs after the next host frame refills
// in time; RXSPI then holds the previous word and the word written goes out after the one
// shifting (the transmit position runs two words ahead of the receive position).
#[test]
fn spi_slave_core_tx_per_word_isr() {
    let mut t = T::noboot();
    // slave, 32-bit (WL = 10), MSB first, CPHASE = 1, CLKPL = 1, GM, TIMOD = 01
    let ctl = (1 << 14) | (1 << 11) | (1 << 10) | (1 << 9) | (2 << 7) | (1 << 3) | 1;
    t.wr(0x1000, ctl);
    t.p.spi_set_ds(0, true, &mut t.c);
    t.p.spi_set_ds(0, false, &mut t.c);
    let mut next = 0u32;
    // the ISR answers a request one host frame late (latency between one and two frames):
    // `pending` is the SPI request line (P1I) seen after the previous frame
    // (seen one frame ago, seen now): the ISR acts on a request that is a frame old
    let mut pending = (t.c.line[1], t.c.line[1]);
    let mut miso = vec![];
    let mut half = |t: &mut T, mosi: u32, pending: &mut (bool, bool)| -> u32 {
        if pending.0 && t.c.line[1] {
            let _ = t.rd(0x1004); // RXSPI
            t.wr(0x1003, 0xA000_0000 + next);
            next += 1;
        }
        let m = t.p.spi_slave_xfer(0, (mosi, 16), &mut t.c);
        *pending = (pending.1, t.c.line[1]);
        m
    };
    for _ in 0..16 {
        let hi = half(&mut t, 0x1234, &mut pending);
        let lo = half(&mut t, 0x5678, &mut pending);
        miso.push(hi << 16 | lo);
    }
    // every word in order: the request of word N is answered in time for word N+1
    for (k, w) in miso.iter().enumerate() {
        assert_eq!(*w, 0xA000_0000 + k as u32, "word {k}: {miso:x?}");
    }
    assert_eq!(t.rd(0x1002) & (1 << 2), 0, "no TUNF");
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn spi_slave_xfer_at_behind_the_core() {
    // the same frames delivered on time and late (core already 200 ns further, inside a
    // stall) give the same MISO, receive data and requests; peripheral time ends at the core's
    let run = |late: bool| {
        let mut t = T::noboot();
        let ctl = (1 << 14) | (1 << 11) | (1 << 10) | (1 << 9) | (2 << 7) | (1 << 3) | 1;
        t.wr(0x1000, ctl);
        t.p.spi_set_ds(0, true, &mut t.c);
        t.p.spi_set_ds(0, false, &mut t.c);
        let mut out = vec![];
        for k in 0..8u32 {
            if t.c.line[1] {
                let _ = t.rd(0x1004);
                t.wr(0x1003, 0xB000_0000 + k);
            }
            let at = t.c.now + 784_000;
            t.c.now = if late { at + 200_000 } else { at };
            let m = t.p.spi_slave_xfer_at(0, (at, 0x1234 + k, 16), &mut t.c);
            assert!(t.p.now >= t.c.now);
            out.push((m, t.c.line[1]));
            t.c.now = at;
        }
        out
    };
    assert_eq!(run(false), run(true));
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn chained_dma_index_register_holds_19_bits() {
    // a TCB whose index is written as the full internal address: the register keeps bits 18-0
    // (HWR 3-4: 18-bit address on the 0x80000 offset), the DMA still reaches the address
    let mut t = T::noboot();
    let log = std::rc::Rc::new(std::cell::RefCell::new(Vec::new()));
    t.c.spi.push((
        (0, None),
        Box::new(Echo {
            log: log.clone(),
            next: 0x100,
        }),
    ));
    // count and modify with junk above their 16 bits, index as a full address
    let tcb2 = [0u32, 0xABC0_0002, 0xFFFF_0001, 0x90100];
    for (k, &w) in tcb2.iter().enumerate() {
        t.c.wr(0x90210 + k as u32, w);
    }
    t.wr(0x1005, 2 << 1);
    t.wr(0x1080, 0x90000 & 0x7FFFF);
    t.wr(0x1081, 1);
    t.wr(0x1082, 3);
    t.wr(0x1000, (1 << 14) | (1 << 12) | (1 << 9) | (2 << 7) | 2);
    t.wr(0x1083, 0x90213 & 0x7FFFF);
    t.wr(0x1084, 1 | 2 | 4 | 0x10);
    t.run(100_000_000);
    assert_eq!([t.c.rd(0x90100), t.c.rd(0x90101)], [0x104, 0x105]);
    assert_eq!(t.rd(0x1080), 0x10102);
    assert_eq!(t.rd(0x1081), 1);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn accelerator_dma_registers_have_hwr_widths() {
    // HWR tables 3-2..3-5: index 19 bits, modify and count 16, chain pointer 20
    let mut t = T::noboot();
    for (n, w) in [
        ("IIFIR", 0x7FFFFu32),
        ("IMFIR", 0xFFFF),
        ("ICFIR", 0xFFFF),
        ("CPFIR", 0xFFFFF),
        ("OIIIR", 0x7FFFF),
        ("CPIIR", 0xFFFFF),
    ] {
        t.wn(n, 0xFFFF_FFFF);
        assert_eq!(t.rn(n), w, "{n}");
    }
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn running_reset_keeps_ddr2_controller_and_power_management() {
    // HWR table 24-1: a running reset resets the peripherals except SDRAM/DDR2, and power
    // management only on a hardware reset
    let mut t = T::noboot();
    t.wn("DDR2CTL1", 0x1234_5678);
    t.wn("DDR2RRC", 0x60C);
    t.wn("PMCTL1", 0x10);
    t.wn("SPICTL", 0x4001);
    t.p.reset(ResetKind::Running, &mut t.c);
    assert_eq!(t.rn("DDR2CTL1"), 0x1234_5678);
    assert_eq!(t.rn("DDR2RRC"), 0x60C);
    assert_eq!(t.rn("PMCTL1"), 0x10);
    assert_eq!(t.rn("SPICTL"), 0x400);
    t.p.reset(ResetKind::Soft, &mut t.c);
    assert_eq!(t.rn("DDR2CTL1"), 0x9452_3466);
    assert_eq!(t.rn("PMCTL1"), 0x10);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
#[test]
fn core_ext_stall_bound_holds() {
    // one instruction's external accesses (CORE_EXT_ACCESSES, alternating rows, banks and
    // kinds) never take longer than max_core_ext_stall_ps, for every EPBR, with an EP DMA burst
    // on the bus and refreshes due
    for epbr in 0..4u32 {
        let mut t = T::noboot();
        t.wn("EPCTL", (0xF0 & !0x30) | 1 | (epbr << 4));
        t.wn("DDR2CTL1", (4 << 12) | (4 << 5) | 9);
        t.wn("DDR2CTL2", (4 << 4) | 2);
        t.wn("DDR2RRC", (20 << 21) | 200);
        t.wn("DDR2CTL0", (2 << 2) | (1 << 5) | (1 << 16) | (1 << 15));
        t.run(1_000_000_000);
        let mut worst = 0;
        for burst in 0..20u32 {
            let w = core_ext_burst(&mut t, burst, epbr);
            worst = worst.max(w);
        }
        assert!(worst > 0);
    }
}

// TRLC-LINKS: REQ-SIM-008
/// 60 instructions with an EP DMA burst on the bus, each within the stall bound; the
/// longest.
fn core_ext_burst(t: &mut T, burst: u32, epbr: u32) -> Ps {
    let bound = t.p.max_core_ext_stall_ps();
    t.wn("DMAC0", 0);
    t.wn("IIEP0", 0x92000);
    t.wn("IMEP0", 1);
    t.wn("ICEP0", 64);
    t.wn("EIEP0", 0x20_0000 + burst * 4093);
    t.wn("EMEP0", 37);
    t.wn("DMAC0", 1);
    let mut worst = 0;
    let mut at = t.c.now + 1_000 * burst as u64;
    for k in 0..60u32 {
        let d = core_ext_instruction(t, (k, burst), at);
        worst = worst.max(d);
        assert!(d <= bound, "EPBR {epbr}: {d} > {bound}");
        at += d + 3_000;
    }
    // one core: the next burst starts after this one's accesses
    let gap = at - t.c.now + 2_000_000;
    t.run(gap);
    worst
}

// TRLC-LINKS: REQ-SIM-008
/// The external accesses of instruction `k` of `burst` starting at `at`; their total time.
fn core_ext_instruction(t: &mut T, (k, burst): (u32, u32), mut at: Ps) -> Ps {
    use crate::ExtKind::{Fetch, Read, Write};
    let start = at;
    for j in 0..u32::try_from(crate::CORE_EXT_ACCESSES).unwrap() {
        let a = 0x20_0000 + (k * 7919 + j * 104_729 + burst * 31) % 0x40_0000;
        let kind = [Fetch, Read, Write][(j % 3) as usize];
        at += t.p.ext_core_time((a, kind), at, &mut t.c);
    }
    at - start
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
#[test]
fn core_ext_stall_bound_formula() {
    // DDR2 bank 0 only, EPBR = 10 (core first): one tRFC + 5 x (tRP + 1 + tRCD + CL + AL + 8)
    let mut t = T::noboot();
    t.wn("EPCTL", (0xF0 & !0x30) | 1 | (2 << 4));
    t.wn("DDR2CTL1", (4 << 12) | (4 << 5) | 9);
    t.wn("DDR2CTL2", (4 << 4) | 2);
    t.wn("DDR2RRC", (20 << 21) | 200);
    let ck = 1_000_000_000_000u64 / t.p.ep_clk_hz();
    assert_eq!(t.p.max_core_ext_stall_ps(), (20 + 5 * (5 + 4 + 4 + 8)) * ck);
    // core last: plus 48 DMA words ahead, each a row conflict and one clock
    t.wn("EPCTL", (0xF0 & !0x30) | 1);
    assert_eq!(
        t.p.max_core_ext_stall_ps(),
        (20 + 5 * (5 + 4 + 4 + 8) + 48 * (5 + 4 + 1)) * ck
    );
}

// TRLC-LINKS: REQ-SIM-008
/// Walks the events up to `end`: the SPI DMA registers keep their value until the time
/// `iop_stable_until` gave at the last read, and change only there. Returns the number of
/// changes of IISPI.
fn walk_stable(t: &mut T, end: Ps) -> usize {
    let regs: Vec<u32> = ["IISPI", "CSPI", "CPSPI", "SPICTL"]
        .iter()
        .map(|n| t.p.reg_addr(n).unwrap())
        .collect();
    let mut changes = 0;
    loop {
        let st: Vec<Ps> = regs
            .iter()
            .map(|&a| {
                t.p.iop_stable_until(a)
                    .expect("stored SPI registers are stable")
            })
            .collect();
        let vals: Vec<u32> = regs.iter().map(|&a| t.p.peek(a).unwrap()).collect();
        let Some(at) = t.p.next_event() else { break };
        if at > end {
            break;
        }
        t.c.now = at;
        t.p.run_until(at, &mut t.c);
        let changed = check_stable(t, (&regs, &vals, &st), at);
        // IISPI is the first register
        changes += changed[0] as usize;
    }
    changes
}

// TRLC-LINKS: REQ-SIM-008
/// After the event at `at`: registers change only at (never before) the stable limit `st`
/// reported with their old values `vals`, and no event lies beyond an unchanged register's
/// limit. Returns which changed.
fn check_stable(t: &T, (regs, vals, st): (&[u32], &[u32], &[Ps]), at: Ps) -> Vec<bool> {
    let mut changed = Vec::new();
    for (k, &a) in regs.iter().enumerate() {
        let v = t.p.peek(a).unwrap();
        if v != vals[k] {
            assert_eq!(at, st[k], "{a:#x}: {:#x} -> {v:#x} at {at}", vals[k]);
        } else {
            assert!(at <= st[k], "{a:#x}: event at {at} after its stable limit");
        }
        changed.push(v != vals[k]);
    }
    changed
}

// TRLC-LINKS: REQ-SIM-008
// Poll fast-forward (`iop_stable_until`): while a master receive DMA runs, IISPI and the
// other SPI DMA registers are stable until the next scheduled word or gap end, and change
// exactly there; read-side-effect registers are not stable.
#[test]
fn spi_dma_registers_stable_until_the_next_spi_event_master() {
    let mut t = T::noboot();
    let log = std::rc::Rc::new(std::cell::RefCell::new(Vec::new()));
    t.c.spi.push((
        (0, None),
        Box::new(Echo {
            log: log.clone(),
            next: 0x100,
        }),
    ));
    let tcb2 = [0u32, 6, 1, 0x90100 & 0x7FFFF];
    for (k, w) in (0u32..).zip(tcb2) {
        t.c.wr(0x90210 + k, w);
    }
    t.wr(0x1005, 2 << 1);
    t.wr(0x1080, 0x90000 & 0x7FFFF);
    t.wr(0x1081, 1);
    t.wr(0x1082, 8);
    t.wr(0x1000, (1 << 14) | (1 << 12) | (1 << 9) | (2 << 7) | 2);
    t.wr(0x1083, (0x90213 & 0x7FFFF) | (1 << 19));
    t.wr(0x1084, 1 | 2 | 4 | 0x10);
    // a master word is in flight: IISPI stable until it ends
    let ii = t.p.reg_addr("IISPI").unwrap();
    assert_eq!(t.p.iop_stable_until(ii), t.p.next_event());
    assert!(t.p.iop_stable_until(ii).unwrap() > t.c.now);
    let end = t.c.now + 100_000_000;
    let changes = walk_stable(&mut t, end);
    assert_eq!(changes, 14, "{log:?}");
    // the chain has ended: nothing scheduled, stable for good
    assert_eq!(t.p.iop_stable_until(ii), Some(Ps::MAX));
    // read side effects, computed status, and counters that advance with time
    for n in ["RXSPI", "SPIDMAC", "UART0LSR", "TM0CNT", "TM1CNT"] {
        let a = t.p.reg_addr(n).unwrap();
        assert_eq!(t.p.iop_stable_until(a), None, "{n}");
    }
}

// TRLC-LINKS: REQ-SIM-008
// Slave receive DMA fed by a queued burst (`spi_slave_xfer_block`): the registers are stable
// until the next queued frame's event, also past other events, and change only there.
#[test]
fn spi_dma_registers_stable_until_the_next_spi_event_slave_burst() {
    let mut t = T::noboot();
    t.wn("IISPI", 0x9C000);
    t.wn("IMSPI", 1);
    t.wn("CSPI", 8);
    t.wn("SPICTL", (1 << 14) | (1 << 10) | (1 << 9) | (1 << 7) | 2);
    t.wn("SPIDMAC", 1 | 2 | 4);
    t.p.spi_set_ds(0, true, &mut t.c);
    t.p.spi_set_ds(0, false, &mut t.c);
    let ii = t.p.reg_addr("IISPI").unwrap();
    assert_eq!(t.p.iop_stable_until(ii), Some(Ps::MAX));
    let frame = 2_000_000u64;
    let t0 = t.c.now;
    let words: Vec<(Ps, u32)> = (0..12u32)
        .map(|k| (t0 + (k as u64 + 1) * frame, 0x100 + k))
        .collect();
    t.p.spi_slave_xfer_block(0, &words, 16);
    assert_eq!(t.p.iop_stable_until(ii), Some(t0 + frame));
    let changes = walk_stable(&mut t, t0 + 13 * frame);
    // one word per 16-bit frame; the count stops the DMA after 8
    assert_eq!(changes, 8);
    assert_eq!(t.p.iop_stable_until(ii), Some(Ps::MAX));
}
