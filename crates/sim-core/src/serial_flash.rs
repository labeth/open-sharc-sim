// ENGMODEL-OWNER-UNIT: FU-SIM-CORE
//! Serial NOR flash at transaction level (opcode, address, mode/dummy, data on 1/2/4 lanes),
//! as framed by a quad-SPI controller such as LPC43xx SPIFI or a plain SPI master.

use crate::Ps;

/// Data phase of one serial-flash transaction.
#[derive(Debug)]
pub enum FlashData<'a> {
    None,
    Read(&'a mut [u8]),
    Write(&'a [u8]),
}

/// One serial (1/2/4-lane) NOR flash transaction as framed by SPIFI or an SPI master:
/// opcode, optional address, dummy cycles, data. Lane counts are 1, 2 or 4.
#[derive(Debug)]
pub struct FlashXfer<'a> {
    /// None for a transaction without opcode (SPIFI "no opcode" frame in continuous read mode).
    pub opcode: Option<u8>,
    pub opcode_lanes: u8,
    /// (address, number of address bytes 1..4)
    pub addr: Option<(u32, u8)>,
    pub addr_lanes: u8,
    /// Intermediate (mode) bytes as sent by SPIFI, with their count; the flash sees them as
    /// the mode byte followed by dummy clocks.
    pub intermediate: Option<(u32, u8)>,
    pub dummy_cycles: u8,
    pub data_lanes: u8,
    pub data: FlashData<'a>,
}

pub trait SerialFlash {
    fn transfer(&mut self, at: Ps, x: FlashXfer<'_>);
    /// Write-in-progress (status register WIP) at `at`.
    fn busy(&self, at: Ps) -> bool;
}
