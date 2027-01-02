//! Lockstep check on the benchmark kernels (`examples/common/kernels.rs`): the reference interpreter and
//! the fast tiers (blocks, and blocks with the JIT) run the same program in the same run chunks;
//! after every chunk the cycle count, the instruction count and the core state hash
//! (`exec::state_hash`) must agree, every few chunks also the whole core and memory
//! (`exec::full_hash`). Whole programs on a board: `SHARC_RUNLOG` and
//! `sharc-runlog-diff` (crates/sharc-tools).

#[path = "../examples/common/kernels.rs"]
mod kernels;

use sharc::exec::{full_hash, state_hash};
use sharc::{NullBus, Sharc};

/// A core with `prog` at `base` on the reference interpreter (`slow`) or the fast tiers.
fn core(base: u32, prog: &[u64], (slow, jit): (bool, bool)) -> Sharc {
    let mut s = Sharc::new(450_000_000);
    s.load_pm48(base, prog).unwrap();
    s.core.pc = base;
    s.slow_only = slow;
    s.jit = jit;
    s.jit_promote_work = 0;
    s
}

/// Run kernel `name` on both tiers in the same chunks, comparing after each.
fn lockstep(name: &str, jit: bool) {
    let (base, prog) = kernels::build(name);
    let (mut a, mut b) = (
        core(base, &prog, (true, false)),
        core(base, &prog, (false, jit)),
    );
    // chunk lengths from a fixed sequence: short and long runs, block and loop boundaries
    let mut x = 0x2545_f491_4f6c_dd1du64;
    for k in 0..400 {
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        let chunk = 1 + x % if k % 9 == 0 { 20_000 } else { 300 };
        let (ra, rb) = (
            a.run(&mut NullBus, chunk, None),
            b.run(&mut NullBus, chunk, None),
        );
        assert_eq!(ra, rb, "{name} jit={jit} run {k}: exit");
        assert_eq!(
            (a.side.cycles, a.core.insns, state_hash(&a.core)),
            (b.side.cycles, b.core.insns, state_hash(&b.core)),
            "{name} jit={jit} run {k} (pc {:#x} / {:#x})",
            a.core.pc,
            b.core.pc
        );
        if k % 16 == 0 {
            assert_eq!(
                full_hash(&a),
                full_hash(&b),
                "{name} jit={jit} run {k}: whole state"
            );
        }
    }
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-020
#[test]
fn bench_kernels_in_lockstep() {
    for name in ["full", "fir", "nop", "alu"] {
        for jit in [false, true] {
            lockstep(name, jit);
        }
    }
}
