// ENGMODEL-OWNER-UNIT: FU-SHARC
//! ADSP-2146x (ADSP-21469) SHARC core simulator: computation units, internal memory,
//! sequencer, DAGs, interrupts, core timer, debug; and the SHARC+ core of the ADSP-2156x
//! (`plus`, selected with `Sharc::set_cpu`).
//!
//! Written from the SHARC Processor Programming Reference rev 2.4 (PGR), the ADSP-214xx
//! Hardware Reference rev 1.1 (HWR) and the ADSP-21469 data sheet (DS). Every behaviour cites
//! its page; ambiguities are listed in `docs/open-questions.md` under "sharc".

pub mod alu;
pub mod core;
pub mod dap;
pub mod ddr2;
pub mod debug;
pub mod elf;
pub mod exec;
pub mod float;
pub mod gdb;
pub(crate) mod jit;
pub mod json;
pub mod mem;
pub mod memview;
pub mod mul;
pub mod pe;
pub mod plus;
pub mod profile;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod same_word;
pub mod shifter;

pub use crate::core::Core;
pub use exec::{Exit, ResetKind, Sharc, Skipped, Snapshot, Stop, TraceEvent};
pub use mem::{CoreSide, ExtAccess, ExtMem, ExtTiming, MemWrite, NullBus, SharcBus, Width};
pub use sharc_chip as chip;
pub use sharc_chip::{Chip, ChipSpec};
pub use sharc_isa::Ureg;
