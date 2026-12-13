// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! A stand-in core for tests and for driving the peripherals without the `sharc` crate: flat
//! memory, interrupt lines and latch counters, settable time and SYSCTL.

use crate::{AudioPeer, LinkPeer, PdapPeer};
use crate::{CoreLink, DmaWidth};
use sim_core::signal::{I2cTarget, SpiPeer};
use sim_core::Ps;
use std::collections::HashMap;

/// ((unit, select line), device)
pub type SpiDev = ((usize, Option<u8>), Box<dyn SpiPeer>);

#[derive(Default)]
pub struct MockCore {
    pub now: Ps,
    /// word-addressed memory (any address is mapped)
    pub mem: HashMap<u32, u64>,
    /// level of P0I..P18I lines
    pub line: [bool; 19],
    /// one-shot latches received per Pn
    pub latched: [u32; 19],
    pub irq_pin: [Option<bool>; 3],
    pub sysctl: u32,
    pub cclk_hz: u64,
    pub boot_idle: bool,
    /// SPI devices: ((unit, select line), device)
    pub spi: Vec<SpiDev>,
    /// audio devices per DAI pin
    pub audio: Vec<(u8, Box<dyn AudioPeer>)>,
    pub sperri: bool,
    /// I2C devices by 7-bit address
    pub i2c: Vec<(u8, Box<dyn I2cTarget>)>,
    /// the other ends of LP0/LP1
    pub link: [Option<Box<dyn LinkPeer>>; 2],
    pub pdap: Option<Box<dyn PdapPeer>>,
    /// FLAG0-15 levels last sent for the core's FLAGS view (bit n = FLAGn).
    pub flag_pins: u16,
}

impl MockCore {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new() -> Self {
        Self::default()
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn rd(&self, a: u32) -> u32 {
        self.mem.get(&a).copied().unwrap_or(0) as u32
    }
    // TRLC-LINKS: REQ-SIM-008
    pub fn wr(&mut self, a: u32, v: u32) {
        self.mem.insert(a, v as u64);
    }
    // TRLC-LINKS: REQ-SIM-008
    /// Pn is requested (level held or latched at least once).
    pub fn pending(&self, p: u8) -> bool {
        self.line[p as usize] || self.latched[p as usize] > 0
    }
}

impl CoreLink for MockCore {
    // TRLC-LINKS: REQ-SIM-008
    fn now(&self) -> Ps {
        self.now
    }
    // TRLC-LINKS: REQ-SIM-008
    fn dma_read(&mut self, addr: u32, _w: DmaWidth) -> Option<u64> {
        Some(self.mem.get(&addr).copied().unwrap_or(0))
    }
    // TRLC-LINKS: REQ-SIM-008
    fn dma_write(&mut self, addr: u32, w: DmaWidth, v: u64) -> bool {
        let m = match w {
            DmaWidth::W16 => 0xFFFF,
            DmaWidth::W32 => 0xFFFF_FFFF,
            DmaWidth::W48 => 0xFFFF_FFFF_FFFF,
            DmaWidth::W64 => u64::MAX,
        };
        self.mem.insert(addr, v & m);
        true
    }
    // TRLC-LINKS: REQ-SIM-008
    fn irq_line(&mut self, p: u8, level: bool) {
        self.line[p as usize] = level;
    }
    // TRLC-LINKS: REQ-SIM-008
    fn irq_latch(&mut self, p: u8) {
        self.latched[p as usize] += 1;
    }
    // TRLC-LINKS: REQ-SIM-008
    fn irq_pin(&mut self, irq: u8, level: bool) {
        self.irq_pin[irq as usize] = Some(level);
    }
    // TRLC-LINKS: REQ-SIM-008
    fn sysctl(&self) -> u32 {
        self.sysctl
    }
    // TRLC-LINKS: REQ-SIM-008, REQ-SIM-012
    fn clock_changed(&mut self, hz: u64) {
        self.cclk_hz = hz;
    }
    // TRLC-LINKS: REQ-SIM-015
    fn boot_idle(&mut self) {
        self.boot_idle = true;
    }
    // TRLC-LINKS: REQ-SIM-008
    fn audio_peer(&mut self, pin: u8) -> Option<&mut dyn AudioPeer> {
        let d = self.audio.iter_mut().find(|(p, _)| *p == pin)?;
        Some(d.1.as_mut())
    }
    // TRLC-LINKS: REQ-SIM-008
    fn pdap_peer(&mut self) -> Option<&mut dyn PdapPeer> {
        match &mut self.pdap {
            Some(b) => Some(b.as_mut()),
            None => None,
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    fn link_peer(&mut self, lp: usize) -> Option<&mut dyn LinkPeer> {
        match &mut self.link[lp & 1] {
            Some(b) => Some(b.as_mut()),
            None => None,
        }
    }
    // TRLC-LINKS: REQ-SIM-008
    fn twi_target(&mut self, addr7: u8) -> Option<&mut dyn I2cTarget> {
        let d = self.i2c.iter_mut().find(|(a, _)| *a == addr7)?;
        Some(d.1.as_mut())
    }
    // TRLC-LINKS: REQ-SIM-008
    fn sperri(&mut self, level: bool) {
        self.sperri = level;
    }
    // TRLC-LINKS: REQ-SIM-008
    fn flag_pins(&mut self, levels: u16) {
        self.flag_pins = levels;
    }
    // TRLC-LINKS: REQ-SIM-008
    fn spi_peer(&mut self, unit: usize, flg: Option<u8>) -> Option<&mut dyn SpiPeer> {
        let d = self.spi.iter_mut().find(|(k, _)| *k == (unit, flg))?;
        Some(d.1.as_mut())
    }
}
