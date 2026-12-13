// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! IOP register file: every peripheral register of HWR appendix B below 0x30000, with its reset
//! value, writable mask, write-1-to-clear bits and access flags (HWR A-3 bit types: RW, RO,
//! W1C, RW1S, ROC). Blocks with behaviour hook reads and writes by block id; plain storage
//! registers and stubs are handled here.

/// Peripheral IOP space owned by this crate: 0x00000-0x2FFFF (the core owns 0x30000+).
pub const IOP_SIZE: u32 = 0x30000;

pub(crate) const RO: u8 = 1; // writes ignored (logged once)
pub(crate) const WO: u8 = 2; // reads return 0
pub(crate) const STUB: u8 = 4; // function not modelled: first write (and read) logged
pub(crate) const KEEP_SOFT: u8 = 8; // not reset by a soft or running reset
pub(crate) const KEEP_RUN: u8 = 16; // not reset by a running reset (HWR table 24-1: SDRAM/DDR2)

/// Which block handles a register.
#[allow(dead_code)] // variants are filled in as blocks are modelled
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) enum Blk {
    Irq,
    Sys,
    Sru,
    Spi,
    Tmr,
    Ep,
    Mtm,
    Sport,
    Pcg,
    Idp,
    Spdif,
    Asrc,
    Uart,
    Twi,
    Lp,
    Pwm,
    Acc,
    Fft,
    Shreg,
    /// storage only
    Plain,
}

#[derive(Clone, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct Reg {
    pub addr: u32,
    pub name: String,
    pub rst: u32,
    pub wmask: u32,
    pub w1c: u32,
    pub flags: u8,
    pub blk: Blk,
    /// block-local register number
    pub id: u16,
    /// block-local instance (SPI 0/1, SPORT 0..7, ...)
    pub unit: u8,
    pub warned: bool,
    pub val: u32,
}

#[derive(Clone)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct RegFile {
    pub regs: Vec<Reg>,
    map: Vec<u16>,
}

const NONE: u16 = u16::MAX;

impl RegFile {
    // TRLC-LINKS: REQ-SIM-008
    pub fn new() -> Self {
        RegFile {
            regs: Vec::new(),
            map: vec![NONE; IOP_SIZE as usize],
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Registers a register at `addr` named `name`: its reset value, writable mask,
    /// write-1-to-clear bits and flags, and the block, block-local id and unit that handle
    /// it. Panics on an address collision (a table bug).
    pub fn add<S: Into<String>>(
        &mut self,
        (addr, name): (u32, S),
        (rst, wmask, w1c, flags): (u32, u32, u32, u8),
        (blk, id, unit): (Blk, u16, u8),
    ) -> usize {
        let name = name.into();
        assert!(
            addr < IOP_SIZE,
            "{name} at {addr:#x} outside the peripheral IOP space"
        );
        let e = self.map[addr as usize];
        assert!(
            e == NONE,
            "{name} at {addr:#x} collides with {}",
            self.regs[e as usize].name
        );
        let i = self.regs.len();
        assert!(i < NONE as usize);
        self.regs.push(Reg {
            addr,
            name,
            rst,
            wmask,
            w1c,
            flags,
            blk,
            id,
            unit,
            warned: false,
            val: rst,
        });
        self.map[addr as usize] = i as u16;
        i
    }

    // TRLC-LINKS: REQ-SIM-008
    /// A read/write storage register whose function is not modelled.
    pub fn stub<S: Into<String>>(&mut self, at: (u32, S), rst: u32, wmask: u32) -> usize {
        self.add(at, (rst, wmask, 0, STUB), (Blk::Plain, 0, 0))
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn lookup(&self, addr: u32) -> Option<usize> {
        match self.map.get(addr as usize) {
            Some(&e) if e != NONE => Some(e as usize),
            _ => None,
        }
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn by_name(&self, name: &str) -> Option<usize> {
        self.regs.iter().position(|r| r.name == name)
    }

    // TRLC-LINKS: REQ-SIM-008
    #[inline]
    pub fn v(&self, i: usize) -> u32 {
        self.regs[i].val
    }
    // TRLC-LINKS: REQ-SIM-008
    #[inline]
    pub fn set(&mut self, i: usize, v: u32) {
        self.regs[i].val = v;
    }
    // TRLC-LINKS: REQ-SIM-008
    #[inline]
    pub fn or(&mut self, i: usize, b: u32) {
        self.regs[i].val |= b;
    }
    // TRLC-LINKS: REQ-SIM-008
    #[inline]
    pub fn clr(&mut self, i: usize, b: u32) {
        self.regs[i].val &= !b;
    }

    // TRLC-LINKS: REQ-SIM-008
    /// Default store: writable bits take the new value, W1C bits written 1 clear.
    pub fn store(&mut self, i: usize, v: u32) {
        let r = &mut self.regs[i];
        r.val = (r.val & !r.wmask) | (v & r.wmask);
        r.val &= !(v & r.w1c);
    }

    // TRLC-LINKS: REQ-SIM-008
    pub fn reset(&mut self, hard: bool, running: bool) {
        for r in &mut self.regs {
            if !hard && r.flags & KEEP_SOFT != 0 {
                continue;
            }
            if running && r.flags & KEEP_RUN != 0 {
                continue;
            }
            r.val = r.rst;
        }
    }
}
