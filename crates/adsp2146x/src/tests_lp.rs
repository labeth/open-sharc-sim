// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! Link port tests: two chips connected LP0 <-> LP0.

use crate::tests::T;
use crate::LinkPeer;
use sim_core::Ps;
use std::cell::RefCell;
use std::rc::Rc;

/// Transmit side peer: delivers into chip B (held in a RefCell).
struct ToB(Rc<RefCell<T>>);
impl LinkPeer for ToB {
    // TRLC-LINKS: REQ-SIM-008
    fn send(&mut self, at: Ps, w: u32) -> bool {
        let mut b = self.0.borrow_mut();
        b.c.now = at;
        let b = &mut *b;
        b.p.lp_receive(0, w, &mut b.c)
    }
    // TRLC-LINKS: REQ-SIM-008
    fn ready(&mut self, _at: Ps) {}
}
/// Receive side peer: records LACK rising for the test to forward to A.
struct ToA(Rc<RefCell<Vec<Ps>>>);
impl LinkPeer for ToA {
    // TRLC-LINKS: REQ-SIM-008
    fn send(&mut self, _at: Ps, _w: u32) -> bool {
        false
    }
    // TRLC-LINKS: REQ-SIM-008
    fn ready(&mut self, at: Ps) {
        self.0.borrow_mut().push(at);
    }
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
#[test]
fn link_port_dma_between_two_chips_with_flow_control() {
    let b = Rc::new(RefCell::new(T::noboot()));
    let readies = Rc::new(RefCell::new(Vec::new()));
    b.borrow_mut().c.link[0] = Some(Box::new(ToA(readies.clone())));
    let mut a = T::noboot();
    a.c.link[0] = Some(Box::new(ToB(b.clone())));
    // B: receiver, core mode (no DMA), enabled first
    {
        let mut bb = b.borrow_mut();
        bb.wn("LCTL0", 1);
    }
    assert_eq!(readies.borrow().len(), 1);
    // A: transmit DMA of 5 words
    for i in 0..5 {
        a.c.wr(0x9D000 + i, 0xC0DE_0000 + i);
    }
    a.wn("IILB0", 0x9D000);
    a.wn("IMLB0", 1);
    a.wn("CLB0", 5);
    a.wn("LCTL0", 1 | 2 | 8 | (1 << 10)); // LEN, LDEN, LTRAN, DMACH_IRPT_MSK
                                          // LCLK = 150 MHz / 3 = 50 MHz: a word every 80 ns
    a.run(80_000 * 2);
    assert_eq!(b.borrow().p.peek(0x4C01).unwrap(), 0); // LSTAT reads via peek: no ROC bits
    {
        let mut bb = b.borrow_mut();
        let st = bb.rn("LSTAT0");
        assert_eq!((st >> 5) & 3, 3); // receive buffer full (2 words)
    }
    a.run(80_000 * 4);
    // the third word was refused (LACK low) and is held in A's shift register
    assert_ne!(a.rn("LSTAT0_SHADOW") & (1 << 8), 0);
    // B reads two words; its LACK rises; the board forwards it to A
    let w: Vec<u32> = (0..2).map(|_| b.borrow_mut().rn("RXLB0")).collect();
    assert_eq!(w, [0xC0DE_0000, 0xC0DE_0001]);
    assert_eq!(readies.borrow().len(), 2);
    a.p.lp_ready(0, &mut a.c);
    a.run(80_000 * 10);
    let w: Vec<u32> = (0..2).map(|_| b.borrow_mut().rn("RXLB0")).collect();
    assert_eq!(w, [0xC0DE_0002, 0xC0DE_0003]);
    a.p.lp_ready(0, &mut a.c);
    a.run(80_000 * 10);
    assert_eq!(b.borrow_mut().rn("RXLB0"), 0xC0DE_0004);
    // DMA count interrupt latched in A's LSTAT (read-to-clear)
    assert_ne!(a.rn("LSTAT0") & 4, 0);
    assert_eq!(a.rn("LSTAT0") & 4, 0);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn link_port_boot_loads_384_words_and_raises_p1i() {
    let mut t = T::new(crate::Config {
        boot_cfg: 4,
        ..Default::default()
    });
    assert!(t.c.boot_idle);
    assert_eq!(t.rn("LCTL0"), 0x403);
    assert_eq!((t.rd(0x2200) >> 5) & 0x1F, crate::irq_src::LP0 as u32);
    for i in 0..384u32 {
        assert!(
            t.p.lp_receive(0, 0xB000_0000 + i, &mut t.c) || {
                // FIFO full: the DMA drains on each receive, so this never happens
                false
            }
        );
    }
    assert_eq!(t.c.rd(0x92000), 0xB000_0000);
    assert_eq!(t.c.rd(0x92000 + 383), 0xB000_0000 + 383);
    assert!(t.c.line[1]); // LP0 DMA count interrupt on P1I
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn ami_boot_copies_kernel_from_bank_1() {
    let mut c = crate::mock::MockCore::new();
    for i in 0..384u32 {
        c.wr(0x0400_0000 + i, 0xA000_0000 + i);
    }
    let mut p = crate::Adsp2146x::new(crate::Config {
        boot_cfg: 2,
        ..Default::default()
    });
    p.reset(crate::ResetKind::PowerOn, &mut c);
    assert!(c.boot_idle);
    let end = 100_000_000_000;
    while let Some(t) = p.next_event() {
        if t > end {
            break;
        }
        c.now = t;
        p.run_until(t, &mut c);
    }
    assert_eq!(c.rd(0x92000 + 383), 0xA000_0000 + 383);
    assert_eq!(c.latched[1], 1); // EP DMA 0 completion on P1I
}

/// An SPI flash on SPI_FLG0: answers the read header with 0xA5, then words 0x1000 + k.
struct Flash {
    log: Rc<RefCell<Vec<(u32, u8)>>>,
    n: u32,
}
impl sim_core::signal::SpiPeer for Flash {
    // TRLC-LINKS: REQ-SIM-008
    fn select(&mut self, _at: Ps, _sel: bool) {}
    // TRLC-LINKS: REQ-SIM-008
    fn exchange(&mut self, w: sim_core::signal::SpiWord) -> u32 {
        let sim_core::signal::SpiWord { mosi, bits, .. } = w;
        self.log.borrow_mut().push((mosi, bits));
        match self.log.borrow().len() {
            1 => 0,
            2 => 0xA5,
            _ => {
                self.n += 1;
                0x1000 + self.n - 1
            }
        }
    }
}

// TRLC-LINKS: REQ-SIM-015
// SPI master boot (HWR 24-12..24-14): header 0x03 + address 0, the 0xA5 check, then the DMA.
#[test]
fn spi_master_boot_header_and_dma() {
    let cfg = crate::Config {
        boot_cfg: 1,
        ..Default::default()
    };
    let mut t = T {
        p: crate::Adsp2146x::new(cfg),
        c: crate::mock::MockCore::new(),
    };
    let log: Rc<RefCell<Vec<(u32, u8)>>> = Default::default();
    t.c.spi.push((
        (0, Some(0)),
        Box::new(Flash {
            log: log.clone(),
            n: 0,
        }),
    ));
    t.p.reset(crate::ResetKind::PowerOn, &mut t.c);
    t.run(200_000_000);
    let l = log.borrow();
    assert_eq!(l[0], (0x0300_0000, 32));
    assert_eq!(l[1].1, 8);
    assert!(l.len() > 3, "DMA words follow the header");
    // LSB-first master: the stored word is the wire word reversed (open question 20)
    let w0 = t.c.rd(0x92000);
    assert_eq!(w0, 0x1000u32.reverse_bits());
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn lp_activity_while_a_transfer_is_pending() {
    let b = Rc::new(RefCell::new(T::noboot()));
    let readies = Rc::new(RefCell::new(Vec::new()));
    b.borrow_mut().c.link[0] = Some(Box::new(ToA(readies.clone())));
    let mut a = T::noboot();
    a.c.link[0] = Some(Box::new(ToB(b.clone())));
    assert_eq!(a.p.lp_activity(), None);
    b.borrow_mut().wn("LCTL0", 1); // receiver, core mode, empty: idle
    assert_eq!(b.borrow().p.lp_activity(), None);
    a.wn("LCTL0", 1 | 8); // transmitter, core mode, empty: idle
    assert_eq!(a.p.lp_activity(), None);
    a.wn("TXLB0", 0x1234_5678);
    // LCLK = 150 MHz / 3 = 50 MHz: 4 cycles = 80 ns
    assert_eq!(a.p.lp_activity(), Some(80_000));
    a.run(80_000 * 2);
    assert_eq!(a.p.lp_activity(), None); // word delivered
    assert_eq!(b.borrow().p.lp_activity(), Some(80_000)); // unread in B
    assert_eq!(b.borrow_mut().rn("RXLB0"), 0x1234_5678);
    assert_eq!(b.borrow().p.lp_activity(), None);
    // transmit DMA keeps the port active until the last word has gone
    for i in 0..3 {
        a.c.wr(0x9D000 + i, i);
    }
    a.wn("LCTL0", 0);
    a.wn("IILB0", 0x9D000);
    a.wn("IMLB0", 1);
    a.wn("CLB0", 3);
    a.wn("LCTL0", 1 | 2 | 8);
    assert!(a.p.lp_activity().is_some());
    a.run(80_000 * 3);
    (0..2).for_each(|_| {
        b.borrow_mut().rn("RXLB0");
    });
    a.p.lp_ready(0, &mut a.c);
    a.run(80_000 * 3);
    b.borrow_mut().rn("RXLB0");
    a.run(80_000);
    assert_eq!(a.p.lp_activity(), None);
    a.wn("LCTL0", 0);
    assert_eq!(a.p.lp_activity(), None);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn lp_tx_pending_only_for_words_that_can_cross() {
    let b = Rc::new(RefCell::new(T::noboot()));
    let readies = Rc::new(RefCell::new(Vec::new()));
    b.borrow_mut().c.link[0] = Some(Box::new(ToA(readies.clone())));
    let mut a = T::noboot();
    a.c.link[0] = Some(Box::new(ToB(b.clone())));
    // B: armed receive DMA, nothing sent: active for lp_activity, not pending
    {
        let mut bb = b.borrow_mut();
        bb.wn("IILB0", 0x9E000);
        bb.wn("IMLB0", 1);
        bb.wn("CLB0", 8);
        bb.wn("LCTL0", 1 | 2);
        assert!(bb.p.lp_activity().is_some());
        assert_eq!(bb.p.lp_tx_pending(), None);
    }
    a.wn("LCTL0", 1 | 8);
    assert_eq!(a.p.lp_tx_pending(), None);
    a.wn("TXLB0", 0xAB);
    assert_eq!(a.p.lp_tx_pending(), Some(80_000));
    a.run(80_000 * 2);
    assert_eq!(a.p.lp_tx_pending(), None);
    assert_eq!(b.borrow().p.lp_tx_pending(), None);
    // a word held by LACK low still counts
    b.borrow_mut().wn("LCTL0", 0);
    a.wn("TXLB0", 0xCD);
    a.run(80_000 * 2);
    assert_ne!(a.rn("LSTAT0_SHADOW") & (1 << 8), 0);
    assert_eq!(a.p.lp_tx_pending(), Some(80_000));
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn lp_receive_at_behind_the_core() {
    let mut b = T::noboot();
    b.wn("LCTL0", 1);
    b.c.now = 1_000_000;
    assert!(b.p.lp_receive_at(0, (500_000, 0x11), &mut b.c));
    assert!(b.p.now >= 1_000_000);
    let later = [
        b.p.lp_receive_at(0, (900_000, 0x22), &mut b.c),
        b.p.lp_receive_at(0, (950_000, 0x33), &mut b.c),
    ];
    assert_eq!(later, [true, false]); // full: LACK low
    assert_eq!(b.rn("RXLB0"), 0x11);
    assert_eq!(b.rn("RXLB0"), 0x22);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn lp_chain_starts_on_chain_pointer_write() {
    // LCTL first (LEN, LDEN, LCHEN, LTRAN), then CPLB0: the write starts the chain (HWR 3-35)
    let b = Rc::new(RefCell::new(T::noboot()));
    let readies = Rc::new(RefCell::new(Vec::new()));
    b.borrow_mut().c.link[0] = Some(Box::new(ToA(readies.clone())));
    let mut a = T::noboot();
    a.c.link[0] = Some(Box::new(ToB(b.clone())));
    b.borrow_mut().wn("LCTL0", 1);
    for i in 0..2 {
        a.c.wr(0x9D000 + i, 0x5A00 + i);
    }
    // TCB ascending: CP (end of chain), C, IM, II; the chain pointer points at II
    for (k, w) in [0u32, 2, 1, 0x9D000].iter().enumerate() {
        a.c.wr(0x9D100 + k as u32, *w);
    }
    a.wn("LCTL0", 1 | 2 | 4 | 8);
    a.run(80_000 * 4);
    assert_eq!(
        b.borrow().p.lp_activity(),
        None,
        "nothing sent before CPLB0 is written"
    );
    a.wn("CPLB0", 0x9D103 & 0x7FFFF);
    a.run(80_000 * 4);
    let w: Vec<u32> = (0..2).map(|_| b.borrow_mut().rn("RXLB0")).collect();
    assert_eq!(w, [0x5A00, 0x5A01]);
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn lp_disable_clears_lstat() {
    // LEN 1 -> 0 flushes the buffer; "the corresponding LSTAT and LRERR bits are also cleared"
    // (HWR table A-31)
    let mut a = T::noboot();
    a.wn("LCTL0", 1);
    a.wn("LCTL0", 0);
    // a word offered to a disabled port latches LRRQ
    assert!(!a.p.lp_receive(0, 1, &mut a.c));
    assert_ne!(a.rn("LSTAT0_SHADOW") & 2, 0);
    a.wn("LCTL0", 1);
    a.wn("LCTL0", 0);
    assert_eq!(a.rn("LSTAT0_SHADOW") & 0x1F, 0);
}
