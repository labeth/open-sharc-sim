// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! TWI tests.

use crate::tests::T;
use sim_core::signal::{I2cEvent, I2cTarget};
use sim_core::Ps;
use std::cell::RefCell;
use std::rc::Rc;

/// A register-file device: first written byte selects the register.
struct Regs {
    log: Rc<RefCell<Vec<(Ps, I2cEvent)>>>,
    mem: [u8; 16],
    ptr: Option<usize>,
}
impl I2cTarget for Regs {
    // TRLC-LINKS: REQ-SIM-008
    fn event(&mut self, at: Ps, ev: I2cEvent, out: &mut u8) -> bool {
        self.log.borrow_mut().push((at, ev));
        match ev {
            I2cEvent::Start { read, .. } => {
                if !read {
                    self.ptr = None;
                }
                true
            }
            I2cEvent::Write(b) => {
                match self.ptr {
                    None => self.ptr = Some(b as usize & 15),
                    Some(p) => {
                        self.mem[p] = b;
                        self.ptr = Some((p + 1) & 15);
                    }
                }
                true
            }
            I2cEvent::Read { .. } => {
                let p = self.ptr.unwrap_or(0);
                *out = self.mem[p];
                self.ptr = Some((p + 1) & 15);
                true
            }
            I2cEvent::Stop => false,
        }
    }
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-011
#[test]
fn twi_master_write_then_read_with_timing() {
    let mut t = T::noboot();
    let log = Rc::new(RefCell::new(Vec::new()));
    let mut mem = [0u8; 16];
    mem[5] = 0xA5;
    mem[6] = 0x5A;
    t.c.i2c.push((
        0x1A,
        Box::new(Regs {
            log: log.clone(),
            mem,
            ptr: None,
        }),
    ));
    // 75 MHz PCLK: prescale 8 (9.4 MHz reference), 100 kHz-ish: CLKLOW 47, CLKHI 47
    t.wn("TWIMITR", 8 | (1 << 7));
    t.wn("TWIDIV", 47 | (47 << 8));
    t.wn("TWIIMASK", 0x30);
    let scl = 8 * 94 * 1_000_000_000_000u64 / 75_000_000;
    twi_write_register(&mut t, &log, scl);
    twi_read_register(&mut t, scl);
    // a missing device: address NAK, master error
    t.wn("TWIIRPTL", 0xFF);
    t.wn("TWIMADDR", 0x20);
    t.wn("TXTWI8", 1);
    t.wn("TWIMCTL", 1 | (1 << 6));
    t.run(scl * 20);
    assert_eq!(t.rn("TWIIRPTL") & 0x20, 0x20);
    assert_eq!(t.rn("TWIMSTAT") & 0x04, 0x04);
}

// TRLC-LINKS: REQ-SIM-008
/// Write register 5 = 3 at the device 0x1A: the bus events and their timing.
fn twi_write_register(t: &mut T, log: &Rc<RefCell<Vec<(Ps, I2cEvent)>>>, scl: Ps) {
    t.wn("TWIMADDR", 0x1A);
    t.wn("TXTWI16", 0x0305); // register 5, then data 3
    t.wn("TWIMCTL", 1 | (2 << 6)); // MEN, 2 bytes, transmit
    t.run(scl * 10 - 10);
    assert!(log.borrow().is_empty());
    t.run(scl * 30);
    assert_eq!(t.rn("TWIIRPTL") & 0x10, 0x10); // MCOM
    assert_eq!(t.rn("TWIMCTL") & 1, 0); // MEN self-clears
    let l: Vec<I2cEvent> = log.borrow().iter().map(|e| e.1).collect();
    assert_eq!(
        l,
        [
            I2cEvent::Start {
                addr7: 0x1A,
                read: false
            },
            I2cEvent::Write(5),
            I2cEvent::Write(3),
            I2cEvent::Stop
        ]
    );
    let at = log.borrow()[1].0 - log.borrow()[0].0;
    assert_eq!(at, scl * 9);
    t.wn("TWIIRPTL", 0xFF);
}

// TRLC-LINKS: REQ-SIM-008
/// Read 2 bytes from register 5 (pointer set again).
fn twi_read_register(t: &mut T, scl: Ps) {
    t.wn("TXTWI8", 5);
    t.wn("TWIMCTL", 1 | (1 << 6));
    t.run(scl * 30);
    t.wn("TWIMCTL", 1 | (1 << 2) | (2 << 6));
    t.run(scl * 40);
    assert_eq!(t.rn("TWIFIFOSTAT") >> 2, 3);
    assert_eq!(t.rn("RXTWI16"), 0x5A03); // register 5 was written with 3 above
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn twi_slave_receives_and_transmits() {
    let mut t = T::noboot();
    t.wn("TWIMITR", 8 | (1 << 7));
    t.wn("TWISADDR", 0x33);
    t.wn("TXTWI8", 0x77);
    t.wn("TWISCTL", 1 | 4);
    let mut o = 0u8;
    let write = |addr7| I2cEvent::Start { addr7, read: false };
    for (e, acked) in [
        (write(0x34), false),
        (write(0x33), true),
        (I2cEvent::Write(0x42), true),
    ] {
        assert_eq!(t.p.twi_slave_event(e, &mut o, &mut t.c), acked, "{e:?}");
    }
    t.p.twi_slave_event(I2cEvent::Stop, &mut o, &mut t.c);
    let got = (t.rn("TWIIRPTL") & 3, t.rn("RXTWI8"));
    assert_eq!(got, (3, 0x42)); // SINIT, SCOMP; the byte
    let read = [
        I2cEvent::Start {
            addr7: 0x33,
            read: true,
        },
        I2cEvent::Read { ack: false },
    ]
    .map(|e| t.p.twi_slave_event(e, &mut o, &mut t.c));
    assert_eq!(read, [true, true]);
    assert_eq!(o, 0x77);
    assert_ne!(t.rn("TWIIRPTL") & (1 << 3), 0); // SOVF: SCOMP still set at the new address phase
}

// TRLC-LINKS: REQ-SIM-008
#[test]
fn twi_master_disabled_during_a_transfer() {
    // HWR A-248: clearing TWIMEN aborts the transfer and resets the master logic, also between
    // two transfers joined by a repeated start
    let mut t = T::noboot();
    let log = Rc::new(RefCell::new(Vec::new()));
    let regs = Regs {
        log,
        mem: [0; 16],
        ptr: None,
    };
    t.c.i2c.push((0x1A, Box::new(regs)));
    t.wn("TWIMITR", 8 | (1 << 7));
    t.wn("TWIDIV", 47 | (47 << 8));
    t.wn("TWIMADDR", 0x1A);
    let scl = 8 * 94 * 1_000_000_000_000u64 / 75_000_000;
    let status = |t: &mut T| t.rn("TWIMSTAT") & 0x101; // TWIMPROG, TWIBUSY
                                                       // transmit, one byte, repeated start: the byte ends 19 SCL periods after the start
    for periods in [5, 19] {
        t.wn("TXTWI8", 1);
        t.wn("TWIMCTL", 1 | (1 << 5) | (1 << 6));
        assert_eq!(status(&mut t), 0x101);
        t.run(scl * periods + scl / 2);
        assert_ne!(status(&mut t), 0);
        t.wn("TWIMCTL", 0);
        assert_eq!(status(&mut t), 0);
        t.wn("TWIFIFOCTL", 1);
        t.wn("TWIFIFOCTL", 0);
    }
}
