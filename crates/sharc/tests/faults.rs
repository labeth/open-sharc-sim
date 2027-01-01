// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Universal simulator fault tests (red on origin/main, green here) and their
//! neighbouring cases across addressing modes, PEs, widths, memory blocks, and tiers.
mod common;
use common::*;
use sharc::ddr2::Ddr2X16;
use sharc::mem::Width;
use sharc::regs::{mode1 as M1, sysctl as SC};
use sharc::{NullBus, Sharc, Stop, Ureg};
use sharc_isa::compute::AluOp;
use sharc_isa::{Addr, Cond, FormId, Kind, Move, MoveReg, Op};

fn store_t3(c: Cond, x: Xfer, reg: Ureg, addr: Addr) -> u64 {
    mem3((c, Op::None), x, (reg, addr))
}

fn store_t4a(x: Xfer, reg: Ureg, addr: Addr) -> u64 {
    let mv = Move {
        pm: x.pm,
        write: x.write,
        addr,
        reg: MoveReg::Reg(reg),
        lw: x.lw,
    };
    insn(FormId::T4a, (T, Op::None), ([Some(mv), None], Kind::Plain))
}

fn store_t15(x: Xfer, reg: Ureg, i: u8, disp: i32) -> u64 {
    let mv = Move {
        pm: x.pm,
        write: x.write,
        addr: Addr::PreImm { i, imm: disp },
        reg: MoveReg::Reg(reg),
        lw: x.lw,
    };
    insn(FormId::T15a, (T, Op::None), ([Some(mv), None], Kind::Plain))
}

fn run_both_tiers(prog: &[u64], init: impl Fn(&mut Sharc)) -> [Sharc; 2] {
    let mut out = Vec::with_capacity(2);
    for slow in [true, false] {
        let mut s = machine(prog);
        s.slow_only = slow;
        init(&mut s);
        let _ = s.run(&mut NullBus, 2000, None);
        out.push(s);
    }
    out.try_into().unwrap()
}

fn assert_dm32_slice(s: &Sharc, base: u32, want: &[u32], ctx: &str) {
    let got: Vec<Option<u32>> = (0..want.len())
        .map(|k| s.read_dm32(base + k as u32))
        .collect();
    let exp: Vec<Option<u32>> = want.iter().copied().map(Some).collect();
    assert_eq!(got, exp, "{ctx}");
}

// TRLC-LINKS: REQ-SIM-002
/// Red on origin/main: SIMD stores of I, M, L and B registers must replicate into PEy's
/// implicit word (`addr + 1`), while complemented pairs store their complement and
/// uncomplemented non-DAG registers (e.g. TPERIOD) write only PEx's word.
#[test]
fn simd_dag_store_all_classes_exact_and_fast() {
    let prog = [
        li(Ureg::i(4), DATA),
        li(Ureg::m(4), 2),
        li(Ureg::i(12), 0x1111),
        li(Ureg::m(14), 0x2222),
        li(Ureg::l(12), 0x3333),
        li(Ureg::b(13), 0x4444),
        li(Ureg::r(0), 0x5555),
        li(Ureg::s(0), 0x6666),
        li(Ureg::USTAT1, 0x7777),
        li(Ureg::USTAT2, 0x8888),
        li(Ureg::TPERIOD, 0x9999),
        li(Ureg::MODE1, M1::PEYEN),
        nop(),
        store_t3(T, DM_WRITE, Ureg::i(12), post(4, 4)),
        store_t3(T, DM_WRITE, Ureg::m(14), post(4, 4)),
        store_t3(T, DM_WRITE, Ureg::l(12), post(4, 4)),
        store_t3(T, DM_WRITE, Ureg::b(13), post(4, 4)),
        store_t3(T, DM_WRITE, Ureg::r(0), post(4, 4)),
        store_t3(T, DM_WRITE, Ureg::USTAT1, post(4, 4)),
        store_t3(T, DM_WRITE, Ureg::TPERIOD, post(4, 4)),
        idle(),
    ];
    let want = [
        0x1111, 0x1111, 0x2222, 0x2222, 0x3333, 0x3333, 0x4444, 0x4444, 0x5555, 0x6666, 0x7777,
        0x8888, 0x9999, 0xDEAD,
    ];
    let [exact, fast] = run_both_tiers(&prog, |s| {
        s.side.mem.write(DATA + 13, Width::W32, 0xDEAD).unwrap();
    });
    assert_dm32_slice(&exact, DATA, &want, "exact");
    assert_dm32_slice(&fast, DATA, &want, "fast");
    assert!(fast.stats.block > 0, "fast tier should run XMove directly");
}

// TRLC-LINKS: REQ-SIM-002
/// Every addressing mode encodable for DAG stores (Post, Pre, Abs, 32-bit PreImm) on DM and
/// PM buses, plus self-store pre-modify value and 6-bit PostImm/PreImm for data registers,
/// in both exact and fast tiers.
#[test]
fn simd_dag_store_every_addressing_mode_and_bus() {
    let prog = [
        li(Ureg::i(4), DATA),
        li(Ureg::m(4), 2),
        li(Ureg::i(12), DATA + 0x20),
        li(Ureg::m(12), 2),
        li(Ureg::m(14), 0xA1),
        li(Ureg::l(12), 0xA2),
        li(Ureg::b(13), 0xA3),
        li(Ureg::m(6), 0xB1),
        li(Ureg::l(4), 0xB2),
        li(Ureg::r(0), 0xC1),
        li(Ureg::s(0), 0xC2),
        li(Ureg::MODE1, M1::PEYEN),
        nop(),
        // DM: Post (T3a), Pre (T3a), 32-bit PreImm (T15a), Abs (T14a), self-store (T3a),
        // and 6-bit PostImm/PreImm (T4a) for data registers
        store_t3(T, DM_WRITE, Ureg::i(12), post(4, 4)), // DATA+0..1 = DATA+0x20; I4->DATA+2
        store_t3(T, DM_WRITE, Ureg::m(14), pre(4, 4)),  // DATA+4..5 = 0xA1
        store_t15(DM_WRITE, Ureg::l(12), 4, 0),         // DATA+2..3 = 0xA2
        store_t15(DM_WRITE, Ureg::b(13), 4, 4),         // DATA+6..7 = 0xA3
        abs_move(DM_WRITE, Ureg::i(12), DATA + 8),      // DATA+8..9 = DATA+0x20
        store_t3(T, DM_WRITE, Ureg::i(4), post(4, 4)),  // DATA+2..3 = DATA+2; I4->DATA+4
        store_t4a(DM_WRITE, Ureg::r(0), Addr::PostImm { i: 4, imm: 6 }), // DATA+4..5 = C1,C2; I4->DATA+10
        store_t4a(DM_WRITE, Ureg::r(0), Addr::PreImm { i: 4, imm: 0 }),  // DATA+10..11 = C1,C2
        // PM: Post (T3a), Pre (T3a), 32-bit PreImm (T15a), Abs (T14a)
        store_t3(T, PM_WRITE, Ureg::i(4), post(12, 12)), // +0x20..+0x21 = DATA+10; I12->+0x22
        store_t3(T, PM_WRITE, Ureg::m(6), pre(12, 12)),  // +0x24..+0x25 = 0xB1
        store_t15(PM_WRITE, Ureg::l(4), 12, 0),          // +0x22..+0x23 = 0xB2
        abs_move(PM_WRITE, Ureg::i(4), DATA + 0x26),     // +0x26..+0x27 = DATA+10
        idle(),
    ];
    let dm_want = [
        DATA + 0x20,
        DATA + 0x20,
        DATA + 2,
        DATA + 2,
        0xC1,
        0xC2,
        0xA3,
        0xA3,
        DATA + 0x20,
        DATA + 0x20,
        0xC1,
        0xC2,
    ];
    let pm_want = [
        DATA + 10,
        DATA + 10,
        0xB2,
        0xB2,
        0xB1,
        0xB1,
        DATA + 10,
        DATA + 10,
    ];
    let [exact, fast] = run_both_tiers(&prog, |_| {});
    assert_dm32_slice(&exact, DATA, &dm_want, "dm exact");
    assert_dm32_slice(&fast, DATA, &dm_want, "dm fast");
    assert_dm32_slice(&exact, DATA + 0x20, &pm_want, "pm exact");
    assert_dm32_slice(&fast, DATA + 0x20, &pm_want, "pm fast");
}

// TRLC-LINKS: REQ-SIM-002
/// Conditional SIMD DAG store under all four (PEx, PEy) predicate pairs:
/// (T, T), (T, F), (F, T), (F, F). Post-modify fires iff either PE's condition holds.
#[test]
fn simd_dag_store_both_processing_elements() {
    let cases = [
        (0u32, 0u32, [0x7777, 0x7777], DATA + 2),
        (0, 1, [0x7777, 0xBEEF], DATA + 2),
        (1, 0, [0xCAFE, 0x7777], DATA + 2),
        (1, 1, [0xCAFE, 0xBEEF], DATA),
    ];
    for (rx, sx, want, want_i4) in cases {
        let prog = [
            li(Ureg::i(4), DATA),
            li(Ureg::m(4), 2),
            li(Ureg::i(12), 0x7777),
            li(Ureg::r(0), rx),
            li(Ureg::s(0), sx),
            li(Ureg::MODE1, M1::PEYEN),
            nop(),
            comp(alu(AluOp::Pass, [1, 0, 0])), // sets AZ per PE
            store_t3(Cond(0), DM_WRITE, Ureg::i(12), post(4, 4)), // IF EQ
            idle(),
        ];
        let [exact, fast] = run_both_tiers(&prog, |s| {
            s.side.mem.write(DATA, Width::W32, 0xCAFE).unwrap();
            s.side.mem.write(DATA + 1, Width::W32, 0xBEEF).unwrap();
        });
        assert_dm32_slice(&exact, DATA, &want, "pe exact");
        assert_dm32_slice(&fast, DATA, &want, "pe fast");
        assert_eq!(
            (exact.core.dag.i[4], fast.core.dag.i[4]),
            (want_i4, want_i4)
        );
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Long-word (LW space and forced LW) overrides SIMD (stores pair, no implicit PEy write);
/// 40-bit IMDW applies to data registers only on classic SHARC, while PX is always 48-bit
/// explicit-only.
#[test]
fn simd_dag_store_long_word_imdw_and_px() {
    let lw_write = Xfer {
        lw: true,
        ..DM_WRITE
    };
    let prog = [
        li(Ureg::i(4), DATA),
        li(Ureg::m(4), 2),
        li(Ureg::i(12), 0x1122_3344),
        li(Ureg::i(13), 0x5566_7788),
        li(Ureg::r(0), 0xAABB_CCDD),
        li(Ureg::s(0), 0x1234_5678),
        li(Ureg::MODE1, M1::PEYEN),
        nop(),
        // Forced LW in NW space: stores I13:I12 into DATA..=DATA+1, leaves DATA+2..3 alone.
        store_t3(T, lw_write, Ureg::i(12), post(4, 4)),
        // Native LW space (Block 1 LW 0x5_9000 -> NW 0xB_2000..1): stores I13:I12, no PEy.
        abs_move(DM_WRITE, Ureg::i(12), 0x5_9000),
        // Enable IMDW2 on Block 2 (0xC_0000): R0 is 48-bit explicit-only, I12 is 32-bit SIMD.
        li(Ureg::r(1), SC::IMDW0 << 2),
        abs_move(DM_WRITE, Ureg::r(1), 0x3_0024),
        nop(),
        abs_move(DM_WRITE, Ureg::r(0), 0xC_0010),
        abs_move(DM_WRITE, Ureg::i(12), 0xC_0020),
        abs_move(DM_WRITE, Ureg::PX, 0xC_0030),
        idle(),
    ];
    let [exact, fast] = run_both_tiers(&prog, |s| {
        s.core.px = 0x1234_5678_9ABC_0000;
        s.side.mem.write(DATA + 2, Width::W32, 0xDEAD).unwrap();
        s.side.mem.write(0xB_2002, Width::W32, 0xDEAD).unwrap();
        s.side
            .mem
            .write(0xC_0011, Width::W48, 0x5555_5555_5555)
            .unwrap();
        s.side
            .mem
            .write(0xC_0031, Width::W48, 0x6666_6666_6666)
            .unwrap();
    });
    for (tag, s) in [("exact", &exact), ("fast", &fast)] {
        assert_dm32_slice(s, DATA, &[0x1122_3344, 0x5566_7788, 0xDEAD], tag);
        assert_dm32_slice(s, 0xB_2000, &[0x1122_3344, 0x5566_7788, 0xDEAD], tag);
        assert_eq!(s.side.mem.read(0xC_0011, Width::W48), Ok(0x5555_5555_5555));
        assert_dm32_slice(s, 0xC_0020, &[0x1122_3344, 0x1122_3344], tag);
        assert_eq!(s.side.mem.read(0xC_0030, Width::W48), Ok(0x1234_5678_9ABC));
        assert_eq!(s.side.mem.read(0xC_0031, Width::W48), Ok(0x6666_6666_6666));
    }
}

// TRLC-LINKS: REQ-SIM-002
/// SIMD DAG stores across all four internal memory blocks (0..=3), block boundary fault,
/// short-word space (step 2), and external memory, in exact and fast tiers.
#[test]
fn simd_dag_store_each_memory_block_sw_and_ext() {
    let blocks = [0x9_2100u32, 0xB_2100, 0xC_0100, 0xE_0100];
    let sw = 0x18_0400u32; // Block 2 SW
    let ext = 0x20_0000u32;
    let prog = [
        li(Ureg::i(12), 0x1234_5678),
        li(Ureg::MODE1, M1::PEYEN),
        nop(),
        abs_move(DM_WRITE, Ureg::i(12), blocks[0]),
        abs_move(DM_WRITE, Ureg::i(12), blocks[1]),
        abs_move(DM_WRITE, Ureg::i(12), blocks[2]),
        abs_move(DM_WRITE, Ureg::i(12), blocks[3]),
        abs_move(DM_WRITE, Ureg::i(12), sw),
        abs_move(DM_WRITE, Ureg::i(12), ext),
        idle(),
    ];
    let [mut exact, mut fast] = run_both_tiers(&prog, |s| {
        s.side.ext = Some(Box::new(Ddr2X16::default()));
        s.side.mem.write(sw + 1, Width::W16, 0xBEEF).unwrap();
    });
    for (tag, s) in [("exact", &mut exact), ("fast", &mut fast)] {
        for &b in &blocks {
            assert_dm32_slice(s, b, &[0x1234_5678, 0x1234_5678], tag);
        }
        assert_eq!(s.side.mem.read(sw, Width::W16), Ok(0x5678));
        assert_eq!(s.side.mem.read(sw + 1, Width::W16), Ok(0xBEEF));
        assert_eq!(s.side.mem.read(sw + 2, Width::W16), Ok(0x5678));
        let e = s.side.ext.as_mut().unwrap();
        assert_eq!(
            (e.read(ext, Width::W32), e.read(ext + 1, Width::W32)),
            (Some(0x1234_5678), Some(0x1234_5678))
        );
    }
    // Block boundary: last NW of Block 2 (0xC_FFFF) faults on PEy's 0xD_0000 in both tiers.
    let edge = [
        li(Ureg::i(4), 0xC_FFFF),
        li(Ureg::m(4), 0),
        li(Ureg::i(12), 0x42),
        li(Ureg::MODE1, M1::PEYEN),
        nop(),
        store_t3(T, DM_WRITE, Ureg::i(12), post(4, 4)),
        idle(),
    ];
    for slow in [true, false] {
        let mut s = machine(&edge);
        s.slow_only = slow;
        let stop = s.run(&mut NullBus, 100, None);
        assert!(
            matches!(stop.reason, Stop::Halt(_)),
            "slow={slow}: {stop:?}"
        );
    }
}

// TRLC-LINKS: REQ-SIM-002
/// SHARC+ (ADSP-2156x): SIMD DAG store replicates in word space and byte space, while an
/// IMDW block suppresses the implicit PEy store (PRM 6-22, 7-4, 7-8).
#[test]
fn simd_dag_store_sharc_plus_word_byte_and_imdw() {
    let prog = [
        li(Ureg::i(12), 0x1357_2468),
        li(Ureg::MODE1, M1::PEYEN),
        nop(),
        abs_move(DM_WRITE, Ureg::i(12), 0xB_2100), // Block 1 NW (word space)
        abs_move(DM_WRITE, Ureg::i(12), 0x2C_8400), // Block 1 byte space (NW 0xB_2100 * 4 = 0x2C8400)
        abs_move(DM_WRITE, Ureg::i(12), 0x2C_8410), // next 4-byte-aligned pair
        li(Ureg::r(1), SC::IMDW0 << 2),
        abs_move(DM_WRITE, Ureg::r(1), 0x3_0024), // CMMR_SYSCTL.IMDWBLK2
        nop(),
        abs_move(DM_WRITE, Ureg::i(12), 0xC_0100), // IMDW block: explicit-only on SHARC+
        idle(),
    ];
    let mut s = Sharc::new(1_000_000_000);
    s.set_cpu(sharc_isa::target::Cpu::Adsp2156x);
    s.load_pm48(0x9_0000, &prog).unwrap();
    s.core.pc = 0x9_0000;
    s.side.mem.write(0xC_0101, Width::W32, 0xDEAD).unwrap();
    let _ = s.run(&mut NullBus, 1000, None);
    assert_dm32_slice(&s, 0xB_2100, &[0x1357_2468, 0x1357_2468], "plus nw");
    assert_dm32_slice(&s, 0xB_2104, &[0x1357_2468, 0x1357_2468], "plus byte");
    assert_dm32_slice(&s, 0xC_0100, &[0x1357_2468, 0xDEAD], "plus imdw");
}

// TRLC-LINKS: REQ-SIM-002
/// Red on origin/main: classic 5-stage pipeline keeps three already-fetched instructions in
/// flight when a loop-end instruction rewrites itself (PGR 4-58, EE-345 listing 7), across
/// 1-, 2-, 3-, and 4-instruction loops in both exact and fast tiers.
#[test]
fn self_rewriting_loop_lengths_exact_and_fast() {
    let cases = [(1u32, 4u16, 0u32), (2, 4, 2), (3, 3, 1), (4, 2, 1)];
    let inc = comp(alu(AluOp::Add, [7, 7, 8]));
    for (len, iters, want_r7) in cases {
        let mut prog = vec![li(Ureg::r(8), 1), do_lce(iters, len as i32)];
        for _ in 1..len {
            prog.push(nop());
        }
        let end = CODE + 1 + len;
        prog.push(abs_move(PM_WRITE, Ureg::PX, end));
        prog.push(idle());
        let [exact, fast] = run_both_tiers(&prog, |s| {
            s.core.px = inc << 16;
        });
        assert_eq!(fx(&exact, 7), want_r7, "len={len} exact");
        assert_eq!(fx(&fast, 7), want_r7, "len={len} fast");
        assert_eq!(exact.side.cycles, fast.side.cycles, "len={len} cycles");
        assert_eq!(exact.side.mem.read48(end), Ok(inc));
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Red on origin/main: a loop-end 32-bit NW store aliasing the instruction's own shorts in
/// Block 2 must trigger `Prefetch::LoopStore` identically in exact, fast, and JIT tiers.
#[test]
fn self_rewriting_loop_32bit_alias_exact_fast_jit() {
    // Block 2 PM48 0xC_0010 spans shorts 0x30..0x33; NW32 0xC_0018 spans shorts 0x30..0x32
    // (low 32 bits of the 48-bit instruction at 0xC_0010).
    let base = 0xC_000D;
    let end = 0xC_0010;
    let alias_nw = 0xC_0018;
    // Pass 1 writes 0xDEAD_BEEF to alias_nw (corrupting the low 32 bits of `end`!) and steps
    // I4 by 4 (past `idle()` at shorts 0x33..0x36); passes 2 and 3 execute the already-fetched
    // store from `Prefetch::LoopStore`, writing alias_nw+4 and alias_nw+8 (I4 == alias_nw+12).
    let prog = [
        li(Ureg::i(4), alias_nw),
        li(Ureg::m(4), 4),
        do_lce(3, 1),
        store_t3(T, DM_WRITE, Ureg::r(0), post(4, 4)),
        idle(),
    ];
    let mut ref_res = None;
    for (slow, jit) in [(true, false), (false, false), (false, true)] {
        let mut s = Sharc::new(450_000_000);
        s.slow_only = slow;
        s.jit = jit;
        s.jit_promote_work = 0;
        s.load_pm48(base, &prog).unwrap();
        s.core.pc = base;
        s.core.pe[0].r[0] = 0xDEAD_BEEFu64 << 8;
        let stop = s.run(&mut NullBus, 200, None);
        assert_eq!(stop.reason, Stop::Idle, "slow={slow} jit={jit}");
        assert_eq!(s.core.dag.i[4], alias_nw + 12, "slow={slow} jit={jit}");
        assert_eq!(s.read_dm32(alias_nw + 4), Some(0xDEAD_BEEF));
        assert_eq!(s.read_dm32(alias_nw + 8), Some(0xDEAD_BEEF));
        let snap = (stop.cycles, s.core.insns, s.side.mem.read48(end));
        if let Some(exp) = ref_res {
            assert_eq!(snap, exp, "slow={slow} jit={jit}");
        } else {
            ref_res = Some(snap);
        }
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Red on origin/main: Loader Manual 5-30..5-32 `FINAL_INIT` 1-instruction `DO UNTIL EQ`
/// loop at 0x8C004 executes `R0=R0-R0, DM(I4,M5)=R9, PM(I12,M13)=R11` (`0x3973_2D80_2000`)
/// four times while clearing `SYSCTL.IMDW0`, patches 0x8C004 without faulting on ROM, and
/// executes the patched instruction when branched back to.
#[test]
fn final_init_loop_patches_reset_vector_exact_and_fast() {
    let rsti = 0x8_C004;
    // Low byte is 0 so 40-bit R9 holds the entire 48-bit instruction (`store48(D40) = d << 8`).
    let patch = li(Ureg::r(5), 0x4200);
    assert_eq!(patch & 0xFF, 0);
    let setup = [
        li(Ureg::i(4), rsti),
        li(Ureg::m(5), 0),
        li(Ureg::i(12), 0x3_0024),
        li(Ureg::m(13), 0),
        li(Ureg::r(11), SC::IIVT),
        li(Ureg::r(1), SC::IIVT | SC::IMDW0),
        abs_move(DM_WRITE, Ureg::r(1), 0x3_0024),
        nop(),
        jump(T, JUMP, rsti - 1),
    ];
    let loop_code = [
        do_until(Cond(0), 1), // DO (PC, 1) UNTIL EQ
        0x3973_2D80_2000,     // R0 = R0 - R0, DM(I4, M5) = R9, PM(I12, M13) = R11
        jump(T, JUMP, rsti),  // jump back to execute patched instruction at rsti
    ];
    for slow in [true, false] {
        let mut s = machine(&setup);
        s.slow_only = slow;
        s.core.pe[0].r[9] = patch >> 8;
        s.load_pm48(rsti - 1, &loop_code).unwrap();
        s.breakpoints.insert(rsti + 1);
        let first = s.run(&mut NullBus, 500, None);
        assert_eq!(first.reason, Stop::Breakpoint(rsti + 1), "slow={slow}");
        assert_eq!(
            fx(&s, 5),
            0,
            "patched insn must not run during loop: slow={slow}"
        );
        assert_eq!(s.core.sysctl, SC::IIVT);
        assert_eq!(s.side.mem.read48(rsti), Ok(patch));
        let second = s.run(&mut NullBus, 500, None);
        assert_eq!(second.reason, Stop::Breakpoint(rsti + 1), "slow={slow}");
        assert_eq!(fx(&s, 5), 0x4200, "slow={slow}");
    }
}

// TRLC-LINKS: REQ-SIM-002
/// Circular buffer (`MODE1.CBUFEN`) and bit-reversed (`MODE1.BR0`) post-modify addressing
/// modes with SIMD DAG stores, in exact and fast tiers.
#[test]
fn simd_dag_store_circular_and_bitrev() {
    let prog = [
        li(Ureg::b(4), DATA),
        li(Ureg::l(4), 4),
        li(Ureg::i(4), DATA + 2),
        li(Ureg::m(4), 2),
        li(Ureg::i(12), 0x4242),
        li(Ureg::i(0), 0x000C_0100u32.reverse_bits()),
        li(Ureg::m(0), 0),
        li(Ureg::MODE1, M1::PEYEN | M1::CBUFEN | M1::BR0),
        nop(),
        store_t3(T, DM_WRITE, Ureg::i(12), post(4, 4)), // writes DATA+2..3, wraps I4 -> DATA
        store_t3(T, DM_WRITE, Ureg::i(12), post(0, 0)), // writes 0xC_0100..1 via BR0
        idle(),
    ];
    let [exact, fast] = run_both_tiers(&prog, |_| {});
    assert_dm32_slice(&exact, DATA + 2, &[0x4242, 0x4242], "circ exact");
    assert_dm32_slice(&fast, DATA + 2, &[0x4242, 0x4242], "circ fast");
    assert_eq!((exact.core.dag.i[4], fast.core.dag.i[4]), (DATA, DATA));
    assert_dm32_slice(&exact, 0xC_0100, &[0x4242, 0x4242], "br0 exact");
    assert_dm32_slice(&fast, 0xC_0100, &[0x4242, 0x4242], "br0 fast");
}

// TRLC-LINKS: REQ-SIM-002
/// Red on origin/main: `Sharc::clone` must preserve `slow_only = true` on classic cores.
#[test]
fn clone_preserves_slow_only_tier() {
    let prog = [do_lce(10, 1), nop(), idle()];
    let mut s = machine(&prog);
    s.slow_only = true;
    let mut c = s.clone();
    assert!(c.slow_only);
    let stop = c.run(&mut NullBus, 200, None);
    assert_eq!(stop.reason, Stop::Idle);
    assert_eq!(c.stats.block, 0);
    assert!(c.stats.step > 0);
}

// TRLC-LINKS: REQ-SIM-002
/// Clearing `IMDW2` during an in-flight `Prefetch::LoopStore` self-store in Block 2 must
/// honour 32-bit mode on Pass 3 (instead of forcing 48-bit and clobbering the patched code).
#[test]
fn loop_store_in_block2_honours_cleared_imdw2() {
    let at = 0xC_0020;
    let patch = li(Ureg::r(5), 0x3300);
    assert_eq!(patch & 0xFF, 0);
    let setup = [
        li(Ureg::i(4), at),
        li(Ureg::m(5), 0),
        li(Ureg::i(12), 0x3_0024),
        li(Ureg::m(13), 0),
        li(Ureg::r(11), 0),
        li(Ureg::r(1), SC::IMDW0 << 2),
        abs_move(DM_WRITE, Ureg::r(1), 0x3_0024),
        nop(),
        jump(T, JUMP, at - 1),
    ];
    let loop_code = [
        do_until(Cond(0), 1),
        0x3973_2D80_2000, // R0=R0-R0, DM(I4,M5)=R9, PM(I12,M13)=R11
        idle(),
    ];
    let [exact, fast] = run_both_tiers(&setup, |s| {
        s.core.pe[0].r[9] = patch >> 8;
        s.load_pm48(at - 1, &loop_code).unwrap();
    });
    for (tag, s) in [("exact", &exact), ("fast", &fast)] {
        assert_eq!(s.side.mem.read48(at), Ok(patch), "{tag} pm48");
        // Pass 3/4 wrote 32-bit NW at `at` (shorts 0x40..0x42, disjoint from PM48 shorts 0x60..0x63).
        assert_eq!(s.read_dm32(at), Some((patch >> 16) as u32), "{tag} nw32");
    }
}

// TRLC-LINKS: REQ-SIM-002
/// A non-delayed jump flushes the 5-stage pipeline, including any active `Prefetch::LoopStore`.
#[test]
fn non_delayed_jump_flushes_loop_store_prefetch() {
    let inc = comp(alu(AluOp::Add, [7, 7, 8]));
    let prog = [
        li(Ureg::r(8), 1),
        li(Ureg::r(1), 1),
        do_lce(4, 3),
        comp(alu(AluOp::Sub, [1, 1, 8])), // pass 1: 0 (EQ); pass 2: -1 (NE)
        jump_la(Cond(16), CODE + 5),      // IF NE JUMP (CODE+5) (LA): flushes pipeline on pass 2
        abs_move(PM_WRITE, Ureg::PX, CODE + 5),
        idle(),
    ];
    let [exact, fast] = run_both_tiers(&prog, |s| {
        s.core.px = inc << 16;
    });
    assert_eq!((fx(&exact, 7), fx(&fast, 7)), (1, 1));
    assert_eq!(exact.side.cycles, fast.side.cycles);
}
