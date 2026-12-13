// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Simulation speed benchmark: a DSP-like inner loop (multiply-accumulate with dual data moves,
//! SIMD on and off), run for N instructions. `cargo run --release --example bench -p sharc`.
//! BENCH=full|fir|nop|alu selects the kernel (`kernels.rs`).
use sharc::{NullBus, Sharc};

#[path = "common/kernels.rs"]
mod kernels;

fn main() {
    let n: u64 = std::env::args()
        .nth(1)
        .map(|s| s.parse().unwrap())
        .unwrap_or(50_000_000);
    let (base, prog) = kernels::build(std::env::var("BENCH").as_deref().unwrap_or("full"));
    let mut s = Sharc::new(450_000_000);
    s.load_pm48(base, &prog).unwrap();
    s.core.pc = base;
    let mut bus = NullBus;
    let cpu = || {
        // process CPU time (less sensitive to a busy machine than wall time)
        let mut ts = [0i64; 2];
        let f = std::fs::read_to_string("/proc/self/stat").unwrap_or_default();
        let v: Vec<&str> = f
            .rsplit(')')
            .next()
            .unwrap_or("")
            .split_whitespace()
            .collect();
        ts[0] = v.get(11).and_then(|s| s.parse().ok()).unwrap_or(0);
        ts[0] as f64 / 100.0
    };
    let t = std::time::Instant::now();
    let c0 = cpu();
    s.jit = std::env::var("JIT").is_ok();
    s.jit_promote_work = 0;
    let x = s.run(&mut bus, n, None);
    let wall = t.elapsed().as_secs_f64();
    let dt = (cpu() - c0).max(0.01);
    let insns = s.core.insns;
    println!(
        "{insns} instructions, {} cycles in {dt:.2} s CPU ({wall:.2} s wall): {:.1} MIPS, {:.2}x real time at 450 MHz ({:?}) {:?}",
        x.cycles,
        insns as f64 / dt / 1e6,
        x.cycles as f64 / dt / 450e6,
        x.reason,
        s.stats
    );
}
