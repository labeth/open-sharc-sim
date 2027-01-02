// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Core cost of external and contended memory accesses: the core charges the waits the bus
//! reports (`SharcBus::ext_wait`, `SharcBus::block_conflict`) as stall cycles. The bus here is a
//! small DDR2-like stand-in following the HWR external-memory timing chapter's structure
//! (open row per bank: page hit = CAS latency, page miss = precharge + activate + CAS; a
//! refresh window during which accesses wait; the external port bus held by DMA); the real
//! timing comes from the external port model (adsp2146x) through the board.
mod common;

use common::*;
use sharc::ddr2::Ddr2X16;
use sharc::mem::{ExtAccess, Width};
use sharc::{CoreSide, SharcBus, Ureg};
use sharc_isa::Op;
use sim_core::Ps;

/// CCLK period of `common::machine` (400 MHz).
const CCLK: Ps = 2_500;
const T_CL: Ps = 7_500;
const T_RP_RCD: Ps = 15_000;

#[derive(Default)]
struct Ddr2Bus {
    /// Open row per bank (4 banks, 1024 16-bit units per row).
    open: [Option<u32>; 4],
    /// Refresh window [start, end).
    refresh: Option<(Ps, Ps)>,
    /// External port bus held by DMA until this time.
    dma_until: Ps,
    /// Internal block 1 held by DMA from this time on.
    blk1_dma_from: Option<Ps>,
    log: Vec<(u32, ExtAccess, Ps, Ps)>,
}

impl SharcBus for Ddr2Bus {
    fn iop_read(&mut self, _addr: u32, _side: &mut CoreSide) -> u32 {
        0
    }
    fn iop_write(&mut self, _addr: u32, _v: u32, _side: &mut CoreSide) {}
    fn ext_wait(&mut self, acc: sharc::ExtTiming, _side: &mut CoreSide) -> Ps {
        let sharc::ExtTiming { addr, k, w, at } = acc;
        let unit = match (k, w) {
            (ExtAccess::Fetch, Width::W48) => addr * 3,
            (ExtAccess::Fetch, _) | (_, Width::W16) => addr,
            _ => addr * 2,
        };
        let (bank, row) = ((unit >> 10) as usize & 3, unit >> 12);
        let mut t = at.max(self.dma_until);
        if let Some((s, e)) = self.refresh {
            if t >= s && t < e {
                t = e;
                self.open = [None; 4]; // refresh closes all rows
            }
        }
        let page = if self.open[bank] == Some(row) {
            T_CL
        } else {
            T_RP_RCD + T_CL
        };
        self.open[bank] = Some(row);
        let wait = t - at + page;
        self.log.push((addr, k, at, wait));
        wait
    }
    fn block_conflict(&mut self, addr: u32, at: Ps) -> bool {
        // block 1 normal-word addresses
        (0xA_0000..0xC_0000).contains(&addr) && self.blk1_dma_from.is_some_and(|t| at >= t)
    }
    fn internal_dma_from(&mut self, now: Ps) -> Option<Ps> {
        self.blk1_dma_from.map(|t| t.max(now))
    }
}

fn ceil_cycles(ps: Ps) -> u64 {
    ps.div_ceil(CCLK)
}

/// Run `prog` to its end with `bus`, external DDR2 installed; returns cycles.
fn run(prog: &[u64], bus: &mut Ddr2Bus) -> (u64, sharc::Sharc) {
    let mut s = machine(prog);
    s.side.ext = Some(Box::new(Ddr2X16::default()));
    let end = after(prog);
    let mut c = 0;
    for _ in 0..10_000 {
        if s.core.pc == end {
            break;
        }
        c += s.step(bus).expect("step") as u64;
    }
    assert_eq!(s.core.pc, end);
    (c, s)
}

/// The same program with all memory waits zero (baseline).
fn baseline(prog: &[u64]) -> u64 {
    struct Zero;
    impl SharcBus for Zero {
        fn iop_read(&mut self, _a: u32, _s: &mut CoreSide) -> u32 {
            0
        }
        fn iop_write(&mut self, _a: u32, _v: u32, _s: &mut CoreSide) {}
    }
    let mut s = machine(prog);
    s.side.ext = Some(Box::new(Ddr2X16::default()));
    let end = after(prog);
    let mut c = 0;
    while s.core.pc != end {
        c += s.step(&mut Zero).unwrap() as u64;
    }
    c
}

const EXT: u32 = 0x20_0000;

// TRLC-LINKS: REQ-SIM-010
#[test]
fn page_miss_then_hits() {
    // three reads in one row, then one in another row of the same bank
    let prog = [
        abs_move(DM_READ, Ureg::r(0), EXT),
        abs_move(DM_READ, Ureg::r(1), EXT + 1),
        abs_move(DM_READ, Ureg::r(2), EXT + 2),
        abs_move(DM_READ, Ureg::r(3), EXT + 0x2000),
    ];
    let mut bus = Ddr2Bus::default();
    let (c, _) = run(&prog, &mut bus);
    let miss = ceil_cycles(T_RP_RCD + T_CL);
    let hit = ceil_cycles(T_CL);
    assert_eq!(c - baseline(&prog), miss + 2 * hit + miss, "{:?}", bus.log);
    assert_eq!(bus.log.len(), 4);
    // each access starts after the previous instruction's stalls
    assert!(bus.log.windows(2).all(|w| w[1].2 > w[0].2));
}

// TRLC-LINKS: REQ-SIM-010
#[test]
fn refresh_window_delays_access() {
    let prog = [
        abs_move(DM_READ, Ureg::r(0), EXT),
        abs_move(DM_READ, Ureg::r(1), EXT + 1),
    ];
    let mut bus = Ddr2Bus::default();
    let (_, _) = run(&prog, &mut bus);
    let t1 = bus.log[1].2;
    // a refresh covering the second access: it waits for the end, and the row is closed
    let mut bus = Ddr2Bus {
        refresh: Some((t1, t1 + 50_000)),
        ..Default::default()
    };
    let (c, _) = run(&prog, &mut bus);
    let expect = ceil_cycles(T_RP_RCD + T_CL) + ceil_cycles(50_000 + T_RP_RCD + T_CL);
    assert_eq!(c - baseline(&prog), expect, "{:?}", bus.log);
}

// TRLC-LINKS: REQ-SIM-010
#[test]
fn port_held_by_dma() {
    let prog = [abs_move(DM_WRITE, Ureg::r(0), EXT)];
    let mut bus = Ddr2Bus {
        dma_until: 40_000,
        ..Default::default()
    };
    let (c, s) = run(&prog, &mut bus);
    assert_eq!(bus.log[0].1, ExtAccess::Write);
    assert_eq!(
        c - baseline(&prog),
        ceil_cycles(40_000 - bus.log[0].2 + T_RP_RCD + T_CL)
    );
    let _ = s;
}

// TRLC-LINKS: REQ-SIM-009, REQ-SIM-010
#[test]
fn undefined_opcode_pays_its_external_fetch() {
    // reported and treated as a NOP: its fetch takes the time of a NOP's, and none of it is
    // charged to the next instruction
    let cycles = |word: u64| {
        let mut s = machine(&[]);
        s.side.ext = Some(Box::new(Ddr2X16::default()));
        for (k, w) in (0u32..).zip([word, 0]) {
            for n in 0..3u32 {
                let a = 3 * (EXT + k) + n;
                let e = s.side.ext.as_mut().unwrap();
                e.write(a, Width::W16, (w >> (16 * n)) & 0xFFFF);
            }
        }
        s.core.pc = EXT;
        let mut bus = Ddr2Bus::default();
        [s.step(&mut bus).unwrap(), s.step(&mut bus).unwrap()]
    };
    let undefined = (0..0x1_0000u64)
        .map(|k| k << 32)
        .find(|&w| sharc_isa::decode(w, sharc_isa::Space::Isa).is_err())
        .unwrap();
    assert_eq!(cycles(undefined), cycles(0));
}

// TRLC-LINKS: REQ-SIM-010
#[test]
fn waits_of_one_instruction_add_up() {
    // a dual move to two external rows in one instruction (type 1): the second access starts
    // after the first one's wait
    let prog = [
        li(Ureg::i(0), EXT),
        li(Ureg::i(8), EXT + 0x40_0000),
        li(Ureg::m(0), 0),
        li(Ureg::m(8), 0),
        dual(Op::None, (false, 0, 0, 0), (false, 8, 8, 1)),
    ];
    let mut bus = Ddr2Bus::default();
    let (c, _) = run(&prog, &mut bus);
    assert_eq!(bus.log.len(), 2);
    assert_eq!(bus.log[1].2, bus.log[0].2 + bus.log[0].3);
    let total = bus.log[0].3 + bus.log[1].3;
    assert_eq!(c - baseline(&prog), ceil_cycles(total));
}

/// Write `prog` as ISA code into DDR2 at `at` (three 16-bit units per instruction, low first).
fn store_ext_code(d: &mut Ddr2X16, at: u32, prog: &[u64]) {
    use sharc::ExtMem;
    for (k, w) in (0u32..).zip(prog) {
        let u = 3 * (at + k);
        for i in 0..3 {
            d.write(u + i, Width::W16, (w >> (16 * i)) & 0xFFFF);
        }
    }
}

// TRLC-LINKS: REQ-SIM-010
#[test]
fn external_instruction_fetch_waits() {
    // code in DDR2 (ISA at L = 0x200000): two NOPs
    let mut s = machine(&[]);
    let mut d = Ddr2X16::default();
    store_ext_code(&mut d, EXT, &[nop(), nop()]);
    s.side.ext = Some(Box::new(d));
    s.core.pc = EXT;
    let mut bus = Ddr2Bus::default();
    let c0 = s.step(&mut bus).unwrap() as u64;
    let c1 = s.step(&mut bus).unwrap() as u64;
    assert_eq!(bus.log[0].1, ExtAccess::Fetch);
    assert_eq!(c0 - c1, ceil_cycles(T_RP_RCD + T_CL) - ceil_cycles(T_CL));
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-010
#[test]
fn internal_block_conflict_and_fast_tier() {
    // a loop of internal reads from block 1; DMA takes block 1 from 200 ns on
    let prog = [
        li(Ureg::i(0), DATA),
        li(Ureg::m(0), 0),
        do_lce(200, 1),
        mem3((T, Op::None), DM_READ, (Ureg::r(0), post(0, 0))),
    ];
    let mut quiet = Ddr2Bus::default();
    let mut s = machine(&prog);
    let c_free = s.run(&mut quiet, 100_000, None).cycles;
    let mut s = machine(&prog);
    let mut busy = Ddr2Bus {
        blk1_dma_from: Some(200_000),
        ..Default::default()
    };
    let mut slow = machine(&prog);
    slow.slow_only = true;
    let x = s.run(&mut busy, 100_000, None).cycles;
    let mut busy2 = Ddr2Bus {
        blk1_dma_from: Some(200_000),
        ..Default::default()
    };
    let y = slow.run(&mut busy2, 100_000, None).cycles;
    // the fast tier stops where DMA may start; both tiers then charge one cycle per read
    assert_eq!(x, y);
    assert_eq!(format!("{:?}", s.core), format!("{:?}", slow.core));
    // one extra cycle per read from 200 ns on (about 80 cycles in)
    let extra = x - c_free;
    assert!((100..=125).contains(&extra), "{extra}");
    assert!(s.stats.block + s.stats.jit > 0, "{:?}", s.stats);
}

// CCLK changes in the middle of a run (PMCTL write through the bus): time keeps advancing at
// the new rate, in all tiers, with runs bounded by `until` as the board drives them.

/// A bus whose PMCTL-like register at 0x2000 switches CCLK to 450 MHz.
struct Pll;
impl SharcBus for Pll {
    fn iop_read(&mut self, _a: u32, _s: &mut CoreSide) -> u32 {
        0
    }
    fn iop_write(&mut self, a: u32, _v: u32, s: &mut CoreSide) {
        if a == 0x2000 {
            s.clock_changed(450_000_000);
        }
    }
}

/// Run to IDLE in 1 us slices (bounded by `until` as the board drives them), checking that no
/// slice overruns; the cycle count and time when the new clock was first seen.
fn run_in_slices(s: &mut sharc::Sharc) -> (u64, Ps) {
    let mut t = 0;
    let mut c0 = None;
    while !s.core.idle {
        t += 1_000_000; // 1 us slices
        s.run(&mut Pll, u64::MAX, Some(t));
        if c0.is_none() && s.side.clock.hz == 450_000_000 {
            c0 = Some((s.side.cycles, s.side.now()));
        }
        assert!(
            s.side.now() <= t + 20_000,
            "overran the slice: {} > {t}",
            s.side.now()
        );
    }
    c0.unwrap()
}

/// CCLK changes in the middle of a run (PMCTL write through the bus): time keeps advancing at
/// the new rate, in all tiers, with runs bounded by `until` as the board drives them.
// TRLC-LINKS: REQ-SIM-012, REQ-SIM-021
#[test]
fn clock_change_mid_run() {
    // PMCTL-like write, then a 100000-iteration loop of two NOPs, then IDLE
    let prog = [
        abs_move(DM_WRITE, Ureg::r(0), 0x2000),
        do_lce(50_000, 2),
        nop(),
        nop(),
        idle(),
    ];
    for (slow, jit) in [(true, false), (false, false), (false, true)] {
        let mut s = machine(&prog);
        s.side.clock_changed(150_000_000);
        s.slow_only = slow;
        s.jit = jit;
        let (c0, t0) = run_in_slices(&mut s);
        let dc = s.side.cycles - c0;
        let dt = s.side.now() - t0;
        // ~100000 cycles at 450 MHz = ~222 us
        assert!(dc >= 90_000, "{dc} cycles ({slow} {jit})");
        let expect = dc as u128 * 1_000_000_000_000 / 450_000_000;
        assert!(
            (dt as i128 - expect as i128).abs() < 10_000,
            "{dt} ps for {dc} cycles"
        );
    }
}

/// Run the loop `nop; nop; jump` from DDR2 for 2000 instructions with `mode2` on the reference
/// interpreter (`slow`) or the fast tiers; checks the external fetch count (three when the
/// cache keeps the loop, else more than 30) and returns (cycles, instructions, fetches).
fn ext_loop_fetches(mode2: u32, slow: bool, cached: bool) -> (u64, u64, usize) {
    let mut s = machine(&[]);
    let mut d = Ddr2X16::default();
    store_ext_code(&mut d, EXT, &[nop(), nop(), jump(T, JUMP, EXT)]);
    s.side.ext = Some(Box::new(d));
    s.core.pc = EXT;
    s.core.mode2 |= mode2;
    s.slow_only = slow;
    let mut bus = Ddr2Bus::default();
    let x = s.run(&mut bus, 2_000, None);
    let fetches = bus.log.iter().filter(|e| e.1 == ExtAccess::Fetch).count();
    if cached {
        assert_eq!(fetches, 3, "mode2 {mode2:#x}");
    } else {
        assert!(fetches > 30, "mode2 {mode2:#x}: {fetches}");
    }
    (x.cycles, s.core.insns, fetches)
}

/// External instruction fetches go through the instruction cache (PGR 4-82): a loop in DDR2
/// pays the fetch waits once; with MODE2.CADIS or EXTCADIS every fetch waits; CAFRZ keeps the
/// cache from filling. All tiers agree.
// TRLC-LINKS: REQ-SIM-010
#[test]
fn external_fetch_instruction_cache() {
    use sharc::regs::mode2 as M2;
    for (m2, expect_once) in [
        (0, true),
        (M2::CADIS, false),
        (M2::EXTCADIS, false),
        (M2::CAFRZ, false),
    ] {
        let slow = ext_loop_fetches(m2, true, expect_once);
        let fast = ext_loop_fetches(m2, false, expect_once);
        assert_eq!(slow, fast, "tiers differ, mode2 {m2:#x}");
    }
}

/// The program of `external_data_moves_in_blocks`: DAG and dual moves over external data in a
/// 40-pass counter loop, then IDLE.
fn ext_data_program() -> Vec<u64> {
    use sharc_isa::compute::AluOp;
    let body = [
        mem3(
            (T, Op::Compute(alu(AluOp::Add, [5, 5, 0]))),
            DM_READ,
            (Ureg::r(0), post(0, 0)),
        ),
        dual(
            Op::Compute(alu(AluOp::Add, [3, 0, 1])),
            (true, 1, 1, 3),
            (false, 8, 8, 4),
        ),
        abs_move(DM_WRITE, Ureg::r(4), EXT + 0x300),
        abs_move(DM_READ, Ureg::m(2), EXT + 0x301),
        comp(alu(AluOp::Add, [6, 6, 4])),
    ];
    let mut prog = vec![
        li(Ureg::i(0), EXT),
        li(Ureg::m(0), 1),
        li(Ureg::i(1), EXT + 0x100),
        li(Ureg::m(1), 1),
        li(Ureg::i(8), EXT + 0x40_0000),
        li(Ureg::m(8), 1),
        li(Ureg::r(1), 3),
        do_lce(40, i32::try_from(body.len()).unwrap()),
    ];
    prog.extend_from_slice(&body);
    prog.push(idle());
    prog
}

/// What one tier's run of the external data program leaves: cycles, core state, external
/// accesses, and the written external memory.
type ExtRun = (u64, String, Vec<(u32, ExtAccess, Ps, Ps)>, Vec<u64>);

/// Run the external data program from internal or external code (`in_ext`) on one tier
/// (`slow`, `jit`); the run must end in IDLE, and the block tier must have carried it.
fn ext_data_run(prog: &[u64], in_ext: bool, (slow, jit): (bool, bool)) -> ExtRun {
    let mut s = machine(if in_ext { &[] } else { prog });
    s.jit = jit;
    s.jit_promote_work = 20;
    let mut d = Ddr2X16::default();
    fill_ext_data(&mut d);
    if in_ext {
        // the same program in DDR2 (ISA at 0x200000 + 0x1000), absolute targets moved
        store_ext_code(&mut d, EXT + 0x1000, prog);
        s.core.pc = EXT + 0x1000;
    }
    s.side.ext = Some(Box::new(d));
    s.slow_only = slow;
    let mut bus = Ddr2Bus {
        refresh: Some((400_000, 460_000)),
        ..Default::default()
    };
    let x = s.run(&mut bus, 200_000, None);
    assert_eq!(x.reason, sharc::Stop::Idle, "ext code {in_ext}");
    if !slow && !jit {
        assert!(s.stats.block > 150, "ext code {in_ext}: {:?}", s.stats);
        assert!(s.stats.general + s.stats.step < 40, "{:?}", s.stats);
    }
    let mem = written_ext_data(&mut s);
    (x.cycles, format!("{:?}", s.core), bus.log, mem)
}

/// The external data the program reads.
fn fill_ext_data(d: &mut Ddr2X16) {
    use sharc::ExtMem;
    for k in 0..64u32 {
        d.write(EXT + k, Width::W32, 0x1000 + k as u64 * 7);
        d.write(EXT + 0x40_0000 + k, Width::W32, 0x2000 + k as u64 * 5);
    }
    d.write(EXT + 0x301, Width::W32, 2);
}

/// The external memory the program writes.
fn written_ext_data(s: &mut sharc::Sharc) -> Vec<u64> {
    let e = s.side.ext.as_mut().unwrap();
    let mut mem: Vec<u64> = (0..64)
        .map(|k| e.read(EXT + 0x100 + k, Width::W32).unwrap())
        .collect();
    mem.push(e.read(EXT + 0x300, Width::W32).unwrap());
    mem
}

/// DDR2 data moves in the block tier: a loop over external data (DAG reads with a compute, a
/// dual move with two external accesses, absolute loads and stores, a DAG register loaded from
/// external memory), from internal code and from external code (fetch and data waits in one
/// instruction). The fast tiers run it in blocks with exactly the reference interpreter's
/// waits, order of accesses, cycles, state and memory.
// TRLC-LINKS: REQ-SIM-002, REQ-SIM-010
#[test]
fn external_data_moves_in_blocks() {
    let prog = ext_data_program();
    for in_ext in [false, true] {
        // reference, blocks, blocks with the loop JIT (it must leave external data alone)
        let out: Vec<ExtRun> = [(true, false), (false, false), (false, true)]
            .into_iter()
            .map(|tier| ext_data_run(&prog, in_ext, tier))
            .collect();
        for k in 1..3 {
            assert_eq!(out[0].0, out[k].0, "ext code {in_ext} tier {k}: cycles");
            assert_eq!(out[0].1, out[k].1, "ext code {in_ext} tier {k}: state");
            assert_eq!(out[0].2, out[k].2, "ext code {in_ext} tier {k}: accesses");
            assert_eq!(out[0].3, out[k].3, "ext code {in_ext} tier {k}: memory");
        }
    }
}

/// A bus on which every external access makes an event due 300 ns later, as a controller does
/// that answers by DMA; it notes when the core lets it handle the event.
#[derive(Default)]
struct EventBus {
    due: Option<Ps>,
    handled: Vec<(Ps, Ps, u64)>,
}

impl SharcBus for EventBus {
    fn iop_read(&mut self, _a: u32, _s: &mut CoreSide) -> u32 {
        0
    }
    fn iop_write(&mut self, _a: u32, _v: u32, _s: &mut CoreSide) {}
    fn ext_wait(&mut self, acc: sharc::ExtTiming, _side: &mut CoreSide) -> Ps {
        self.due.get_or_insert(acc.at + 300_000);
        T_CL
    }
    fn next_event(&mut self) -> Option<Ps> {
        self.due
    }
    fn run_until(&mut self, t: Ps, side: &mut CoreSide) {
        if let Some(d) = self.due.take_if(|d| *d <= t) {
            self.handled.push((d, t, side.cycles));
        }
    }
}

/// 40 passes of an inner loop that sums 32 words: the first 20 from internal memory, the others
/// from external memory at the same instructions.
fn sum_loop_program() -> Vec<u64> {
    use sharc_isa::compute::AluOp;
    let inner = [
        mem3((T, Op::None), DM_READ, (Ureg::r(0), post(0, 0))),
        comp(alu(AluOp::Add, [2, 2, 0])),
    ];
    let mut outer = vec![mov(Ureg::i(0), Ureg::r(10)), do_lce(32, 2)];
    outer.extend(inner);
    outer.extend([
        comp(alu(AluOp::Sub, [12, 12, 13])),
        mov_if(sharc_isa::Cond::EQ, Ureg::r(10), Ureg::r(11)),
        nop(),
        nop(),
    ]);
    let mut prog = vec![
        li(Ureg::m(0), 1),
        li(Ureg::r(10), DATA),
        li(Ureg::r(11), EXT),
        li(Ureg::r(12), 20),
        li(Ureg::r(13), 1),
        do_lce(40, i32::try_from(outer.len()).unwrap()),
    ];
    prog.extend(outer);
    prog.push(idle());
    prog
}

/// Compiled loop code leaves external memory to the block tier: a loop compiled over internal
/// data is entered again with its index register in external memory. Cycles, state and the cycle
/// in which the bus handles each event that an access made due are those of the reference.
// TRLC-LINKS: REQ-SIM-002, REQ-SIM-010
#[test]
fn compiled_loop_entered_with_external_data() {
    let prog = sum_loop_program();
    let out = [(true, false), (false, false), (false, true)].map(|(slow, jit)| {
        let mut s = machine(&prog);
        let mut d = Ddr2X16::default();
        fill_ext_data(&mut d);
        s.side.ext = Some(Box::new(d));
        (s.slow_only, s.jit, s.jit_promote_work) = (slow, jit, 20);
        let mut bus = EventBus::default();
        let x = s.run(&mut bus, 200_000, None);
        assert_eq!(x.reason, sharc::Stop::Idle);
        if cfg!(feature = "jit") {
            assert_eq!(s.stats.jit > 0, jit, "{:?}", s.stats);
        }
        assert!(bus.handled.len() > 5, "{:?}", bus.handled);
        (x.cycles, bus.handled, format!("{:?}", s.core))
    });
    assert_eq!(out[0], out[1], "blocks");
    assert_eq!(out[0], out[2], "blocks with the loop JIT");
}
