// ENGMODEL-OWNER-UNIT: FU-SIM-CORE
//! The USB cable between a host port and a device, at transaction level (USB 2.0 ch. 8).
//!
//! A host model (the `usbip` crate's host) drives a device model (for example the LPC43xx
//! device controller wrapped with its DMA memory) through [`UsbDevicePort`]: bus events (VBUS,
//! reset, SOF, suspend/resume) and one call per token phase. Each call returns what the device
//! puts on the wire in reply: a handshake, a data packet, or nothing (`None`: no response, which
//! the host sees as a timeout, USB 2.0 §8.6.4). The bus is error-free: CRC, bit-stuff and
//! timeout retries are not modelled; a returned IN data packet is treated as ACKed by the host
//! (§8.5.2), so the device advances its data toggle on return.
//!
//! Endpoint numbers are 0..15; direction is implied by the call (`input` = IN, `out`/`ping` =
//! OUT, `setup` = control SETUP). Addresses are 7-bit.

use crate::Ps;

/// Bus speed the device ended up at after reset (USB 2.0 §7.1.7.5 chirp handshake).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum UsbSpeed {
    Low,
    Full,
    High,
}

/// Data packet PID (USB 2.0 Table 8-1). DATA2/MDATA only on high-bandwidth isochronous and
/// split transactions (§5.9.2).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum DataPid {
    Data0,
    Data1,
    Data2,
    MData,
}

impl DataPid {
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-061
    /// PID byte as sent on the wire (PID plus its complement, §8.3.1).
    pub fn byte(self) -> u8 {
        match self {
            DataPid::Data0 => 0xC3,
            DataPid::Data1 => 0x4B,
            DataPid::Data2 => 0x87,
            DataPid::MData => 0x0F,
        }
    }
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-061
    /// The other of DATA0/DATA1 (data toggle, §8.6). DATA2/MDATA are returned unchanged.
    pub fn toggled(self) -> Self {
        match self {
            DataPid::Data0 => DataPid::Data1,
            DataPid::Data1 => DataPid::Data0,
            p => p,
        }
    }
}

/// Handshake packet (USB 2.0 §8.4.5).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Handshake {
    Ack,
    Nak,
    Stall,
    /// High speed only (§8.5.1).
    Nyet,
}

impl Handshake {
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-061
    pub fn byte(self) -> u8 {
        match self {
            Handshake::Ack => 0xD2,
            Handshake::Nak => 0x5A,
            Handshake::Stall => 0x1E,
            Handshake::Nyet => 0x96,
        }
    }
}

/// The device's answer to an IN token.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum InResponse {
    Data(DataPid, Vec<u8>),
    Nak,
    Stall,
}

/// The token a host transaction starts with: sent at `at` to device address `addr`, endpoint
/// number `ep` (direction bit clear).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UsbToken {
    pub at: Ps,
    pub addr: u8,
    pub ep: u8,
}

/// A USB device as seen from the host port (one downstream cable).
pub trait UsbDevicePort {
    /// VBUS applied (`true`) or removed by the host port.
    fn set_vbus(&mut self, at: Ps, on: bool);
    /// The device's pull-up: `Some(Full)` = D+ pulled up (full/high-speed capable),
    /// `Some(Low)` = D- pulled up, `None` = no pull-up (detached), USB 2.0 §7.1.7.3.
    fn pullup(&mut self, at: Ps) -> Option<UsbSpeed>;
    /// The host starts driving reset (SE0). `host_hs` = the host port will answer a device
    /// chirp, i.e. high speed is possible.
    fn bus_reset_start(&mut self, at: Ps, host_hs: bool);
    /// The host ends reset; returns the speed the device operates at from now on (`None` if the
    /// device is not attached).
    fn bus_reset_end(&mut self, at: Ps) -> Option<UsbSpeed>;
    /// A start-of-frame packet carrying the 11-bit frame number (§8.4.3). At high speed the host
    /// sends one per 125 µs microframe, eight with the same number per frame.
    fn sof(&mut self, at: Ps, frame: u16);
    /// The bus has been idle (no SOF, no traffic) for 3 ms: the device enters Suspend (§7.1.7.6).
    fn suspend(&mut self, at: Ps);
    /// Host-driven resume signalling (K state) begins (`end = false`) or ends with the EOP
    /// that returns the bus to operation (`end = true`), §7.1.7.7.
    fn resume(&mut self, at: Ps, end: bool);
    /// The device drives remote-wakeup resume signalling (K) on a suspended bus (§7.1.7.7).
    fn remote_wakeup(&mut self, at: Ps) -> bool;

    /// SETUP token + DATA0 with the 8-byte request.
    fn setup(&mut self, tok: UsbToken, pkt: [u8; 8]) -> Option<Handshake>;
    /// OUT token + data packet. Isochronous OUT has no handshake (`None`).
    fn out(&mut self, tok: UsbToken, pid: DataPid, data: &[u8]) -> Option<Handshake>;
    /// PING token (high speed bulk/control OUT flow control, §8.5.1).
    fn ping(&mut self, tok: UsbToken) -> Option<Handshake>;
    /// IN token; `max` is the largest packet the host accepts (the endpoint's wMaxPacketSize).
    fn input(&mut self, tok: UsbToken, max: usize) -> Option<InResponse>;
}

#[cfg(test)]
mod tests {
    use super::*;
    // TRLC-LINKS: REQ-SIM-060, REQ-SIM-061
    #[test]
    fn pid_bytes() {
        // Each PID byte is the 4-bit PID followed by its complement (USB 2.0 §8.3.1).
        for b in [
            DataPid::Data0.byte(),
            DataPid::Data1.byte(),
            DataPid::Data2.byte(),
            DataPid::MData.byte(),
            Handshake::Ack.byte(),
            Handshake::Nak.byte(),
            Handshake::Stall.byte(),
            Handshake::Nyet.byte(),
        ] {
            assert_eq!(b & 0x0F, !(b >> 4) & 0x0F);
        }
        assert_eq!(DataPid::Data0.toggled(), DataPid::Data1);
        assert_eq!(DataPid::Data2.toggled(), DataPid::Data2);
    }
}
