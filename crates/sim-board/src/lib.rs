// ENGMODEL-OWNER-UNIT: FU-SIM-CORE
//! What the boards built from simulated chips share beyond the time and signals of `sim-core`:
//! which pins a chip has driven, a state as text, and the SD card on a bus. Apart from
//! `sim-core` because of its licence: `sim-core` is MIT, this is GPL-3.0-or-later.

pub mod driven;
pub mod sd;
#[cfg(feature = "snapshot")]
pub mod snaptext;
