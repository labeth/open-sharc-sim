// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! UART0 tests.

use crate::tests::T;
use crate::Output;
use sim_core::signal::UartChar;

// TRLC-LINKS: REQ-SIM-008
fn route_uart(t: &mut T) {
    // DPI_PB09_I = UART0_TX_O (group B 0x13), PBEN09 = UART0_TX_PBEN_O (group C 8);
    // UART0_RX_I = DPI_PB10_O (group A 0x0B, SRU2_INPUT1 bits 14-10)
    let f = |t: &mut T, (a, sh, w): (u32, u32, u32), v: u32| {
        let m = ((1u32 << w) - 1) << sh;
        let o = t.rd(a);
        t.wr(a, (o & !m) | (v << sh));
    };
    f(t, (0x1C11, 18, 6), 0x13);
    f(t, (0x1C21, 18, 6), 0x08);
    f(t, (0x1C01, 10, 5), 0x0B);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
#[test]
fn uart_tx_timing_iir_and_lsr() {
    let mut t = T::noboot();
    route_uart(&mut t);
    assert_eq!(t.rn("UART0LSR"), 0x60);
    assert_eq!(t.rn("UART0IIR"), 1);
    // 75 MHz PCLK, divisor 40 -> 117187.5 baud; 8N1
    t.wn("UART0LCR", 0x80);
    t.wn("UART0THR", 40); // DLL
    t.wn("UART0IER", 0); // DLH
    t.wn("UART0LCR", 0x03);
    t.wn("UART0TXCTL", 1);
    t.wn("UART0IER", 2); // THR empty interrupt: requested at once
    assert_eq!(t.rn("UART0IIR"), 2);
    assert_eq!(t.rn("UART0IIR"), 1); // read cleared it
    t.p.take_outputs();
    t.wn("UART0THR", 0x41);
    t.wn("UART0THR", 0x42);
    assert_eq!(t.rn("UART0LSR") & 0x60, 0); // THR and TSR full
    t.run(200_000_000);
    let out: Vec<(u64, u16, Option<u8>)> =
        t.p.take_outputs()
            .into_iter()
            .filter_map(|o| match o {
                Output::Uart { pin, ch } => Some((ch.end(), ch.data, pin)),
                _ => None,
            })
            .collect();
    let char_ps = 10 * 16 * 40 * 1_000_000_000_000u64 / 75_000_000;
    assert_eq!((out.len(), out[0].1, out[0].2), (2, 0x41, Some(9)));
    assert!((out[0].0 as i64 - char_ps as i64).abs() <= 10);
    assert!((out[1].0 as i64 - 2 * char_ps as i64).abs() <= 20);
    assert_eq!(t.rn("UART0LSR") & 0x60, 0x60);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn uart_rx_overrun_parity_and_dma() {
    let mut t = T::noboot();
    route_uart(&mut t);
    t.wn("UART0MODE", 0); // no packing
    t.wn("UART0RXCTL", 1);
    t.wn("UART0IER", 1 | 4);
    let bit_ps = 16 * 40 * 1_000_000_000_000u64 / 75_000_000;
    t.wn("UART0LCR", 0x80);
    t.wn("UART0THR", 40);
    t.wn("UART0LCR", 0x03);
    let ch = |d: u16| UartChar {
        at: 0,
        data: d,
        bits: 8,
        framing_error: false,
        bit_ps,
        parity: None,
        stop_bits: 1,
    };
    t.p.uart_rx(10, ch(0x55), &mut t.c);
    assert_eq!(t.rn("UART0IIR"), 4);
    assert!(t.p.irq_source_level(crate::irq_src::UART0RX));
    t.p.uart_rx(10, ch(0x66), &mut t.c); // not read: overrun
    let iir_lsr = (t.rn("UART0IIR"), t.rn("UART0LSR") & 0x03);
    assert_eq!(iir_lsr, (6, 0x03));
    assert_eq!(t.rn("UART0LSR") & 0x02, 0); // OE read-to-clear
    assert_eq!(t.rn("UART0THR"), 0x66); // RBR
    assert_eq!(t.rn("UART0LSR") & 1, 0);
    // receive DMA of three characters, interrupt at the count
    t.wn("RXI_UAC0", 0x9C000);
    t.wn("RXM_UAC0", 1);
    t.wn("RXC_UAC0", 3);
    let v = t.rd(0x2202);
    t.wr(0x2202, (v & !(0x1F << 25)) | (0x13 << 25)); // P17I = UART0RXI
    t.wn("UART0RXCTL", 1 | 2);
    for d in [1u16, 2, 3] {
        t.p.uart_rx(10, ch(d), &mut t.c);
    }
    assert_eq!(
        [t.c.rd(0x9C000), t.c.rd(0x9C001), t.c.rd(0x9C002)],
        [1, 2, 3]
    );
    assert_eq!(t.c.latched[17], 1); // receive DMA complete
}

// TRLC-LINKS: REQ-SIM-008
// TX finished (TEMT) requests once per completed transmission; rewriting UART0TXCTL on an
// idle transmitter raises nothing (HWR 21-11, 21-19).
#[test]
fn uart_temt_irq_only_after_a_character() {
    let mut t = T::noboot();
    route_uart(&mut t);
    t.wn("UART0LCR", 0x80);
    t.wn("UART0THR", 40);
    t.wn("UART0IER", 0);
    t.wn("UART0LCR", 0x03);
    t.wn("UART0TXCTL", 1);
    t.wn("UART0IER", 1 << 3); // UARTTXFIE: requests at once while idle (as TBEIE)
    let _ = t.rn("UART0IIR");
    let _ = t.rn("UART0IIR");
    assert_eq!(t.rn("UART0IIR"), 1);
    t.wn("UART0TXCTL", 1);
    assert_eq!(t.rn("UART0IIR"), 1, "idle TXCTL rewrite must not request");
    t.wn("UART0THR", 0x55);
    t.run(200_000_000);
    assert_eq!(t.rn("UART0IIR"), 0, "TEMT after the character");
    assert_eq!(t.rn("UART0IIR"), 1);
    t.wn("UART0TXCTL", 1);
    assert_eq!(t.rn("UART0IIR"), 1);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn uart_tx_chain_starts_on_chain_pointer_write() {
    // UART0TXCTL with EN, DEN, CHEN first, then TXCP_UAC0: the write starts the chain (HWR 3-35)
    let mut t = T::noboot();
    route_uart(&mut t);
    t.wn("UART0LCR", 0x80);
    t.wn("UART0THR", 40);
    t.wn("UART0IER", 0);
    t.wn("UART0LCR", 0x03);
    t.c.wr(0x9E000, 0x55);
    // TCB ascending: CP (end of chain), C, IM, II; the chain pointer points at II
    for (k, w) in [0u32, 1, 1, 0x9E000].iter().enumerate() {
        t.c.wr(0x9E100 + k as u32, *w);
    }
    t.p.take_outputs();
    t.wn("UART0TXCTL", 1 | 2 | 4);
    t.run(200_000_000);
    let n = |t: &mut T| {
        t.p.take_outputs()
            .into_iter()
            .filter(|o| matches!(o, Output::Uart { .. }))
            .count()
    };
    assert_eq!(
        n(&mut t),
        0,
        "nothing sent before the chain pointer is written"
    );
    t.wn("TXCP_UAC0", 0x9E103 & 0x7FFFF);
    t.run(200_000_000);
    assert_eq!(n(&mut t), 1);
}
