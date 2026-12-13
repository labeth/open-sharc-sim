// ENGMODEL-OWNER-UNIT: FU-SHARC
//! SHARC+ core (ADSP-2156x) parts of the simulator, selected by the target switch
//! (`sharc_isa::target::Cpu`). Written from the SHARC+ Core Programming Reference rev 1.5
//! ("PRM") and the ADSP-2156x data sheet rev D ("DS-2156x"). The ADSP-2146x model does not use
//! any of it.

/// The branch predictor, from the shared machine model.
pub use sharc_isa::btb;
pub mod bytes;
pub mod cache;
pub mod dmc;
pub mod dp;
pub mod dp_exec;
pub mod ext;
pub mod icache;
pub mod sec;
pub mod sysmem;
pub mod timing;

use sharc_isa::dp::DpOp;
use sharc_isa::target::{Cpu, Ext};

/// How a counter loop on the loop stack ends (PRM 4-33..4-37): its DO's mode bit `(F)` and
/// the count it started with.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LoopMode {
    pub f1: bool,
    pub count: u32,
}

/// The SHARC+ state of a core (`Sharc::set_cpu`): not part of the ADSP-2146x snapshot.
#[derive(Clone, Debug)]
pub struct PlusState {
    pub cpu: Cpu,
    /// The SHARC+ parts of the instruction being executed.
    pub ext: Ext,
    pub dp: Option<DpOp>,
    /// Stall history of the issue model.
    pub hist: timing::Hist,
    /// Branch predictor and target buffer.
    pub btb: btb::Btb,
    /// SHL1C_CFG (PRM table 33-2) and SHBTB_CFG (table 31-2).
    pub shl1c_cfg: u32,
    pub shbtb_cfg: u32,
    /// The I-cache and the DM and PM data caches when SHL1C_CFG enables them.
    pub icache: Option<icache::ICache>,
    pub dm_cache: Option<cache::Cache>,
    pub pm_cache: Option<cache::Cache>,
    /// The DDR3 controller and the system event controller.
    pub dmc: dmc::Dmc,
    pub sec: sec::Sec,
    /// Access times outside L1 (`plus::ext`).
    pub mem_timing: ext::MemTiming,
    /// The mode of each loop stack entry, by stack position (`Core::loops`).
    pub loops: [LoopMode; crate::core::LOOP_DEPTH],
    /// Issue cycles of the current and the previous instruction.
    pub issue: u64,
    pub prev_issue: u64,
}

impl PlusState {
    // TRLC-LINKS: REQ-SIM-002
    pub fn new(cpu: Cpu) -> PlusState {
        PlusState {
            cpu,
            ext: Ext::default(),
            dp: None,
            hist: timing::Hist::default(),
            btb: btb::Btb::new(&sharc_isa::machine::SharcPlus),
            shl1c_cfg: 0,
            shbtb_cfg: 0,
            mem_timing: ext::MemTiming::default(),
            icache: None,
            dm_cache: None,
            pm_cache: None,
            dmc: dmc::Dmc::default(),
            sec: sec::Sec::default(),
            loops: [LoopMode::default(); crate::core::LOOP_DEPTH],
            issue: 0,
            prev_issue: u64::MAX,
        }
    }
}
