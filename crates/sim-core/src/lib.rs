// ENGMODEL-OWNER-UNIT: FU-SIM-CORE
//! Shared foundation of the simulator: time, clocks, a deterministic event queue, and the
//! signal types chips use to talk to each other. See `docs/architecture.md`.

pub mod clock;
pub mod sched;
pub mod sd;
pub mod serial_flash;
pub mod signal;
#[cfg(feature = "snapshot")]
pub mod snap;
pub mod usb;

/// `&'static str` (a name from a static table). Spelled through this alias in state types so
/// that serde derives (feature `snapshot`) do not treat it as borrowed from the input.
pub type StaticStr = &'static str;

/// Global simulation time in picoseconds. 2^64 ps is about 213 days.
pub type Ps = u64;

pub const PS_PER_US: Ps = 1_000_000;
pub const PS_PER_MS: Ps = 1_000_000_000;
pub const PS_PER_S: Ps = 1_000_000_000_000;
