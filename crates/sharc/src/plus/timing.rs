// ENGMODEL-OWNER-UNIT: FU-SHARC
//! SHARC+ stall model: an issue model of the 11-stage pipeline (PRM rev 1.5 "Pipeline Flushes
//! and Stalls", tables 4-35..4-43 pp. 4-64..4-68, and the 64-bit execution tables 3-13..3-19
//! pp. 3-23..3-34).
//!
//! Every instruction issues one cycle after the previous one ends, unless an operand it needs
//! is not ready: each producing event records the cycle from which a consumer may issue
//! without stalling, and the consumer waits until then. A stall of n cycles behind instruction
//! N-1 is therefore n - (d - 1) behind instruction N-d, as the tables give ("N-1 to Nth" 2,
//! "N-2 to Nth" 1). Stalls of different causes overlap (the pipeline waits for the latest
//! operand). Changes of flow add the flush cycles of tables 4-39..4-42 on top ("additive",
//! PRM 4-66).
//!
//! The stall values come from the shared machine model (`sharc_isa::machine::SharcPlus`) where
//! it has them, so the compiler's scheduler and this simulator cannot drift apart; the values
//! it does not have yet are cited here. Table 4-38 (4 stalls DAG load-to-use) and table 4-44
//! (2 stalls, listing ADSP-SC58x with the 5-stage parts) disagree: the 4-38 value is used
//! (docs/open-questions.md, SHARC+ section). What is not modelled is listed there too.

use sharc_isa::machine::{Flow, Hazard, Machine, SharcPlus};

/// Ready cycles of the resources the stall rules track (absolute core cycles).
#[derive(Clone, Debug, Default)]
pub struct Hist {
    /// Data register (PEx numbering) produced by a two-cycle unit (floating-point ALU, any
    /// multiplier operation, a conditional fixed-point compute on a condition set just
    /// before): first cycle a compute may read it without stalling (table 4-36 row 1).
    pub fp_ready: [u64; 16],
    /// The producer of `fp_ready` was a floating-point multiply (no stall into a fixed-point
    /// ALU operation, table 4-36 row 3).
    pub fp_by_fmul: u16,
    /// Data register written by any compute or load: first cycle a 64-bit compute may read it
    /// (table 4-37).
    pub dp_in_ready: [u64; 16],
    /// Data register written by a 64-bit compute: first cycle any compute may read it.
    pub dp_out_ready: [u64; 16],
    /// (issue cycle, registers written by the ALU or multiplier) of the last two instructions
    /// (dual forwarding into the multiplier, table 4-36 row 2).
    pub alu_mul: [(u64, u16); 2],
    /// Result of a floating-point compute or any multiplier operation: first cycle it may be
    /// moved to a register outside the PE (table 4-43 row 1).
    pub out_ready: [u64; 16],
    /// DAG registers by class I, M, L, B: first cycle they may generate an address or an
    /// indirect branch target (tables 4-38 rows 1-3, 4-40 rows 3-4).
    pub dag_ready: [[u64; 16]; 4],
    /// I6/I7 after CJUMP or RFRAME (table 4-40 rows 1-2).
    pub i67_ready: u64,
    /// Issue cycle of the last instruction that executed a compute (sets conditions).
    pub cond_at: Option<u64>,
}

/// What an instruction needs.
#[derive(Clone, Copy, Debug, Default)]
pub struct Uses {
    /// Data registers its compute reads.
    pub reads: u16,
    /// The compute is a fixed-point ALU operation.
    pub fixed_alu: bool,
    /// Both multiplier operands.
    pub mul_xy: Option<(u8, u8)>,
    /// The compute is a 64-bit operation.
    pub dp: bool,
    /// DAG registers it uses to generate addresses or branch targets, by class I, M, L, B.
    pub dag: [u16; 4],
    /// It uses or reads I6/I7.
    pub i67: bool,
    /// Data registers it moves to a register outside the PE.
    pub moved_out: u16,
    /// It reads a register of table 4-43 row 4: one stall.
    pub slow_read: bool,
}

/// What an instruction produced.
#[derive(Clone, Copy, Debug, Default)]
pub struct Writes {
    /// Registers written by a two-cycle unit (see [`Hist::fp_ready`]); `fp_fmul`: by a
    /// floating-point multiply.
    pub fp: u16,
    pub fp_fmul: bool,
    /// Registers written by the ALU or multiplier.
    pub alu_mul: u16,
    /// Registers written by any compute or load.
    pub any: u16,
    /// Registers written by a 64-bit compute.
    pub dp: u16,
    /// DAG registers loaded from memory or another register (not an immediate), by class.
    pub dag: [u16; 4],
    /// Those loads were conditional on a condition set by the instruction just before.
    pub dag_cond: bool,
    /// CJUMP or RFRAME.
    pub cjump: bool,
    /// A compute executed.
    pub compute: bool,
}

// TRLC-LINKS: REQ-SIM-010
/// Own stall cycles of a 64-bit operation (PRM table 3-13 "No. of Stalls (Unconditional)").
pub fn dp_own_stalls(template: &str) -> u32 {
    const FIVE: [&str; 6] = [
        "Dn = Dx + Dy",
        "Dn = Dx - Dy",
        "COMP(Dx, Dy)",
        "Dn = Dx * Dy",
        "Dn = Dx * Fy",
        "Dn = Fx * Fy",
    ];
    const TWO: [&str; 6] = [
        "Rn = FIX Dx",
        "Rn = FIX Dx BY Ry",
        "Rn = TRUNC Dx",
        "Rn = TRUNC Dx BY Ry",
        "Dn = FLOAT Rx BY Ry",
        "Fn = CVT Dx",
    ];
    if FIVE.contains(&template) {
        5
    } else if TWO.contains(&template) {
        2
    } else {
        0
    }
}

// TRLC-LINKS: REQ-SIM-010
fn bits(m: u16) -> impl Iterator<Item = usize> {
    (0..16).filter(move |&k| m >> k & 1 != 0)
}

// TRLC-LINKS: REQ-SIM-010
/// The latest of `ready[r]` over the registers of `m`.
fn latest(ready: &[u64; 16], m: u16) -> u64 {
    bits(m).map(|r| ready[r]).max().unwrap_or(0)
}

impl Hist {
    // TRLC-LINKS: REQ-SIM-010
    /// Ready cycle of the compute operands (tables 4-36 rows 1 and 3, 4-37).
    fn operands(&self, u: &Uses) -> u64 {
        // a float multiply into a fixed-point ALU operation does not stall (row 3)
        let excused = if u.fixed_alu { self.fp_by_fmul } else { 0 };
        let fp = latest(&self.fp_ready, u.reads & !excused);
        let dp_in = if u.dp {
            latest(&self.dp_in_ready, u.reads)
        } else {
            0
        };
        fp.max(dp_in).max(latest(&self.dp_out_ready, u.reads))
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Ready cycle of the multiplier operands when both come from one earlier instruction
    /// (table 4-36 row 2: N-1 two stalls, N-2 one).
    fn mul_operands(&self, u: &Uses) -> u64 {
        let Some((x, y)) = u.mul_xy else {
            return 0;
        };
        let both = 1u16 << (x & 15) | 1 << (y & 15);
        let n = SharcPlus.stall(Hazard::MulOperandsFresh, 1) as u64;
        self.alu_mul
            .iter()
            .filter(|e| e.1 & both == both)
            .map(|e| e.0 + 1 + n)
            .max()
            .unwrap_or(0)
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Ready cycle of the DAG registers and I6/I7 (tables 4-38, 4-40).
    fn dag(&self, u: &Uses) -> u64 {
        let regs = (0..4).map(|c| latest(&self.dag_ready[c], u.dag[c])).max();
        let i67 = if u.i67 { self.i67_ready } else { 0 };
        regs.unwrap_or(0).max(i67)
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Stall cycles of an instruction issuing at cycle `t` with `u`.
    pub fn stall(&self, t: u64, u: &Uses) -> u32 {
        let ready = [
            self.operands(u),
            self.mul_operands(u),
            latest(&self.out_ready, u.moved_out),
            self.dag(u),
        ]
        .into_iter()
        .max()
        .unwrap_or(0);
        (ready.saturating_sub(t) as u32).max(u.slow_read as u32)
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Record the compute results of an instruction issued at `t`.
    fn record_compute(&mut self, t: u64, w: &Writes) {
        for r in bits(w.any) {
            self.fp_ready[r] = 0;
            self.dp_in_ready[r] = t + 3;
            self.dp_out_ready[r] = 0;
        }
        // tables 4-36 row 1 and 4-43 row 1: the shared model's two-cycle result stall
        let two = t + 1 + SharcPlus.stall(Hazard::TwoCycleResult, 1) as u64;
        for r in bits(w.fp) {
            self.fp_ready[r] = two;
            self.out_ready[r] = two;
        }
        self.fp_by_fmul &= !w.any;
        self.fp_by_fmul |= if w.fp_fmul { w.fp } else { 0 };
        // table 4-37: two stalls at N-1
        for r in bits(w.dp) {
            self.dp_out_ready[r] = t + 3;
        }
        self.alu_mul = [(t, w.alu_mul), self.alu_mul[0]];
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Record the DAG register loads and CJUMP/RFRAME of an instruction issued at `t`.
    fn record_dag(&mut self, t: u64, w: &Writes) {
        let m = SharcPlus;
        let n = m.stall(Hazard::DagLoadToAddr, 1) as u64 + w.dag_cond as u64;
        for (c, &mask) in w.dag.iter().enumerate() {
            for r in bits(mask) {
                self.dag_ready[c][r] = t + 1 + n;
            }
        }
        if w.cjump {
            self.i67_ready = t + 1 + m.stall(Hazard::CjumpToI67, 1) as u64;
        }
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Record the results of an instruction that issued at `t` (after its stalls).
    pub fn record(&mut self, t: u64, w: &Writes) {
        self.record_compute(t, w);
        self.record_dag(t, w);
        if w.compute {
            self.cond_at = Some(t);
        }
    }
}

/// A loop that terminates, for [`loop_exit_cost`].
#[derive(Clone, Copy, Debug)]
pub struct LoopExit {
    /// Instructions in the body.
    pub len: u32,
    /// Terminated by a condition other than LCE (an arithmetic loop).
    pub arith: bool,
    /// The DO's mode bit `(F)`, with MODE2.SLOWLOOP clear.
    pub f1: bool,
    /// The loop count the DO started with.
    pub count: u32,
}

/// The pipeline flush of an E2-active counter loop's termination: "eleven lost cycles"
/// (PRM 4-35, table 4-41).
const E2_EXIT_FLUSH: u32 = 11;

// TRLC-LINKS: REQ-SIM-010
/// Flush cycles when a loop terminates (table 4-41): arithmetic-condition loops and E2-active
/// counter loops of any length flush the pipeline; an F1-active loop ends without overhead,
/// unless its fully unrolled length is below eleven instructions (it then runs E2-active,
/// PRM 4-37).
pub fn loop_exit_cost(x: LoopExit) -> u32 {
    if x.arith {
        return SharcPlus.flow_cost(Flow::ArithLoopExit);
    }
    let f1_active = x.f1 && u64::from(x.len) * u64::from(x.count) >= 11;
    if f1_active {
        0
    } else {
        E2_EXIT_FLUSH
    }
}

// TRLC-LINKS: REQ-SIM-010
/// Jump with loop abort (table 4-42).
pub fn loop_abort_cost() -> u32 {
    SharcPlus.flow_cost(Flow::LoopAbort)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn reads(r: &[usize]) -> Uses {
        Uses {
            reads: r.iter().map(|&k| 1u16 << k).sum(),
            ..Default::default()
        }
    }

    /// Stalls of `u` issued 1, 2, ... cycles after a producer recorded at cycle 10.
    fn after(w: Writes, u: Uses, n: u64) -> Vec<u32> {
        let mut h = Hist::default();
        h.record(10, &w);
        (1..=n).map(|d| h.stall(10 + d, &u)).collect()
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Table 4-36 row 1: a float result used by the next compute stalls 1, by the one after 0;
    /// row 3: a float multiply into a fixed-point ALU operation does not stall.
    #[test]
    fn table_4_36_float_forwarding() {
        let fp = Writes {
            fp: 1 << 3,
            any: 1 << 3,
            ..Default::default()
        };
        assert_eq!(after(fp, reads(&[3]), 2), [1, 0]);
        assert_eq!(after(fp, reads(&[4]), 1), [0]);
        let fmul = Writes {
            fp_fmul: true,
            ..fp
        };
        let fixed = Uses {
            fixed_alu: true,
            ..reads(&[3])
        };
        assert_eq!(
            (after(fmul, fixed, 1), after(fmul, reads(&[3]), 1)),
            (vec![0], vec![1])
        );
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Table 4-36 row 2: both multiplier operands from N-1 stall 2, from N-2 stall 1.
    #[test]
    fn table_4_36_dual_forwarding() {
        let w = Writes {
            alu_mul: 1 << 1 | 1 << 2,
            any: 1 << 1 | 1 << 2,
            ..Default::default()
        };
        let u = Uses {
            mul_xy: Some((1, 2)),
            ..Default::default()
        };
        assert_eq!(after(w, u, 3), [2, 1, 0]);
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Table 4-37: into or out of a 64-bit compute, N-1 stalls 2 and N-2 stalls 1.
    #[test]
    fn table_4_37_dp_forwarding() {
        let load = Writes {
            any: 1 << 2,
            ..Default::default()
        };
        let dp = Uses {
            dp: true,
            ..reads(&[2, 3])
        };
        assert_eq!(after(load, dp, 3), [2, 1, 0]);
        assert_eq!(after(load, reads(&[2]), 1), [0]);
        let dp_out = Writes {
            dp: 1 << 4 | 1 << 5,
            any: 1 << 4 | 1 << 5,
            ..Default::default()
        };
        assert_eq!(after(dp_out, reads(&[5]), 3), [2, 1, 0]);
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Table 4-38 rows 1-2: a DAG register load stalls its use 4 cycles behind N-1 (5 when the
    /// load was conditional on a condition set just before); the M registers of other numbers
    /// do not.
    #[test]
    fn table_4_38_dag_loads() {
        let mut w = Writes::default();
        w.dag[0] = 1 << 3;
        let mut u = Uses::default();
        u.dag[0] = 1 << 3;
        assert_eq!(after(w, u, 5), [4, 3, 2, 1, 0]);
        let cond = Writes {
            dag_cond: true,
            ..w
        };
        assert_eq!(after(cond, u, 1), [5]);
        u.dag = [0, 1 << 3, 0, 0];
        assert_eq!(after(w, u, 1), [0]);
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Table 4-40 rows 1-2: CJUMP/RFRAME, then I6/I7, 6 stalls.
    #[test]
    fn table_4_40_cjump() {
        let w = Writes {
            cjump: true,
            ..Default::default()
        };
        let u = Uses {
            i67: true,
            ..Default::default()
        };
        assert_eq!(after(w, u, 4), [6, 5, 4, 3]);
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Table 4-43 rows 1 and 4.
    #[test]
    fn table_4_43_moves() {
        let w = Writes {
            fp: 1,
            any: 1,
            ..Default::default()
        };
        let out = Uses {
            moved_out: 1,
            ..Default::default()
        };
        let slow = Uses {
            slow_read: true,
            ..Default::default()
        };
        assert_eq!((after(w, out, 2), after(w, slow, 1)), (vec![1, 0], vec![1]));
    }

    // TRLC-LINKS: REQ-SIM-010
    /// Tables 4-41, 4-42 and the 64-bit own stalls of table 3-13.
    #[test]
    fn loops_and_dp_cycles() {
        let e2 = LoopExit {
            len: 5,
            arith: false,
            f1: false,
            count: 4,
        };
        let f1 = LoopExit { f1: true, ..e2 };
        let loops = [
            e2,
            f1,
            LoopExit {
                len: 2,
                count: 3,
                ..f1
            },
            LoopExit { arith: true, ..f1 },
        ]
        .map(loop_exit_cost);
        assert_eq!((loops, loop_abort_cost()), ([11, 0, 11, 11], 4));
        let own = ["Dn = Dx + Dy", "Fn = CVT Dx", "Dn = PASS Dx"].map(dp_own_stalls);
        assert_eq!(own, [5, 2, 0]);
    }
}
