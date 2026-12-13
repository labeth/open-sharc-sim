// ENGMODEL-OWNER-UNIT: FU-SIM-CORE
//! Signals exchanged between chips through the board. Every signal carries the time it occurs.

use crate::Ps;

/// A digital level on a named pin or net. `None` = released / high impedance.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
// ENGMODEL-LINKS: IF-SIGNALS
pub struct Level {
    pub at: Ps,
    pub high: Option<bool>,
}

/// One UART character as sent on the line. `at` is the time of the start-bit edge; the
/// character ends at `at + (1 + bits + parity + stop_bits) * bit_ps`. The receiver compares
/// `bit_ps`, `bits`, `parity` and `stop_bits` with its own configuration (a baud-rate mismatch
/// is a framing error there).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct UartChar {
    /// Start-bit edge.
    pub at: Ps,
    pub data: u16,
    /// Data bits (5..9).
    pub bits: u8,
    /// The sender forced a framing error (e.g. a break: all-zero character, no stop bit).
    pub framing_error: bool,
    /// The sender's bit period.
    pub bit_ps: Ps,
    /// The parity bit sent; None = no parity bit.
    pub parity: Option<bool>,
    /// Stop bits sent (1 or 2; 1.5 is reported as 2).
    pub stop_bits: u8,
}

impl UartChar {
    // TRLC-LINKS: REQ-SIM-011
    /// Time the stop bit(s) end.
    pub fn end(&self) -> Ps {
        let n = 1 + self.bits as u64 + self.parity.is_some() as u64 + self.stop_bits as u64;
        self.at + n * self.bit_ps
    }
}

/// One synchronous serial word, both directions of a full-duplex exchange.
pub trait SpiPeer {
    /// Chip select changed (true = selected).
    fn select(&mut self, at: Ps, selected: bool);
    /// Exchange one word of `bits` bits (1..=32). `mosi` and the returned MISO word are wire
    /// values: bit `bits - 1` is the first bit on the wire, bit 0 the last (what an MSB-first
    /// shift register holds). A master that shifts LSB first reverses its word before calling
    /// (and `mode.lsb_first` tells the peer it did); peers that are MSB-first devices therefore
    /// see their natural word. Bits beyond `bits` are zero. The call happens when the word is
    /// complete; `at` is the time of its last clock edge.
    fn exchange(&mut self, w: SpiWord) -> u32;
}

/// One word of a synchronous serial exchange (`SpiPeer::exchange`): its last clock edge at
/// `at`, `bits` bits of `mosi`, in `mode`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SpiWord {
    pub at: Ps,
    pub mosi: u32,
    pub bits: u8,
    pub mode: SpiMode,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct SpiMode {
    pub cpol: bool,
    pub cpha: bool,
    pub lsb_first: bool,
    /// Bit clock in Hz, for timing checks.
    pub hz: u64,
}

/// One TDM/I2S frame on a serial audio link: `slots[i]` is slot i's word, left-aligned.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct AudioFrame {
    pub at: Ps,
    pub slots: Vec<u32>,
    pub slot_bits: u8,
}

/// An I2C bus transaction element seen by a target.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum I2cEvent {
    Start {
        addr7: u8,
        read: bool,
    },
    Write(u8),
    /// The controller asks for a byte; `ack` = the controller acknowledges it.
    Read {
        ack: bool,
    },
    Stop,
}

pub trait I2cTarget {
    /// Returns true for ACK on Start/Write; for Read returns the byte through `out`.
    fn event(&mut self, at: Ps, ev: I2cEvent, out: &mut u8) -> bool;
}
