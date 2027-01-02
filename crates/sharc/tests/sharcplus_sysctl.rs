// ENGMODEL-OWNER-UNIT: FU-SHARC
//! CMMR_SYSCTL of the SHARC+ core written by the program (PRM table 30-8): the data width of
//! each L1 block for DM and PM moves, alone and paired, in word and byte space; the effect
//! latency; read-back and reports; the vector table selection. Then the ADSP-2146x fast tiers
//! against the interpreter when a program switches the width around and inside hot loops (a
//! SHARC+ core runs in the interpreter only).
mod common;

use common::*;
use sharc::exec::state_hash;
use sharc::regs::{mode1 as M1, sysctl as SC, sysctl_plus as SP};
use sharc::{NullBus, Sharc, Ureg, Width};
use sharc_isa::compute::AluOp;
use sharc_isa::insn::BitOp;
use sharc_isa::target::{Cpu, Ext, MemMod, PlusOp, SubWord, TInsn};
use sharc_isa::{Addr, Cond, FormId, Insn, Kind, Move, MoveReg, Op};

const SYSCTL: u32 = 0x3_0024;
/// A 40-bit value whose low 8 bits a 32-bit move loses, and its 48-bit memory image.
const X: u64 = 0x12_3456_789A;
const X48: u64 = 0x1234_5678_9A00;
const Y: u64 = 0xFE_DCBA_9876;
const Y48: u64 = 0xFEDC_BA98_7600;
/// A normal word of each L1 block that has RAM in the 32-bit and in the 48-bit view.
const BLOCKS: [u32; 4] = [0x9_0500, 0xB_0500, 0xC_0500, 0xE_0500];

/// A SHARC+ core with `prog` at CODE, started like a loaded executable (IIVT set).
fn plus(prog: &[u64]) -> Sharc {
    let mut s = Sharc::new(400_000_000);
    s.set_cpu(Cpu::Adsp2156x);
    s.load_pm48(CODE, prog).unwrap();
    s.core.sysctl |= SC::IIVT;
    s.core.pc = CODE;
    s
}

/// `prog` run to its end on a SHARC+ core with R4 = X, R5 = Y.
fn run_plus(prog: &[u64]) -> Sharc {
    let mut s = plus(prog);
    s.core.pe[0].r[4] = X;
    s.core.pe[0].r[5] = Y;
    run_to(&mut s, code_end(prog), 200);
    s
}

/// `USTAT1 = v; DM(SYSCTL) = USTAT1; NOP`.
fn set_sysctl(v: u32) -> [u64; 3] {
    [
        li(Ureg::USTAT1, v),
        abs_move(DM_WRITE, Ureg::USTAT1, SYSCTL),
        nop(),
    ]
}

/// `set_sysctl(v)` followed by `rest`.
fn with_sysctl(v: u32, rest: &[u64]) -> Vec<u64> {
    let mut p = set_sysctl(v).to_vec();
    p.extend_from_slice(rest);
    p
}

fn rd(s: &Sharc, a: u32, w: Width) -> u64 {
    s.side.mem.read(a, w).unwrap()
}

/// The run met nothing the simulator does not model.
fn assert_modelled(s: &Sharc) {
    assert!(s.side.unimpl.is_empty(), "{:?}", s.side.unimpl);
}

/// A store and a load of R4 at `a` in block `b`, over DM or PM, with the bit of block `bit` set.
fn block_moves_by_its_bit(bit: usize, (b, a): (usize, u32), (st, ld): (Xfer, Xfer)) {
    let moves = [abs_move(st, Ureg::r(4), a), abs_move(ld, Ureg::r(6), a)];
    let s = run_plus(&with_sysctl(SC::IIVT | SC::IMDW0 << bit, &moves));
    let (reg, width, stored) = if b == bit {
        (X, Width::W48, X48)
    } else {
        (X & !0xFF, Width::W32, X >> 8)
    };
    let got = (s.core.pe[0].r[6], rd(&s, a, width));
    assert_eq!(got, (reg, stored), "bit {bit} block {b}");
    assert_modelled(&s);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-103
/// IMDWBLKn makes the data-register accesses of block n 40-bit, over DM and PM, and of no
/// other block.
#[test]
fn each_bit_covers_its_l1_block() {
    for bit in 0..4 {
        for block in BLOCKS.into_iter().enumerate() {
            block_moves_by_its_bit(bit, block, (DM_WRITE, DM_READ));
            block_moves_by_its_bit(bit, block, (PM_WRITE, PM_READ));
        }
    }
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-103
/// The bit of an address is its block's over the whole L1 map (DS-2156x table 2).
#[test]
fn block_of_the_l1_limits() {
    let limits = [
        (0x9_0000, 0x9_BFFF),
        (0xB_0000, 0xB_BFFF),
        (0xC_0000, 0xC_7FFF),
        (0xE_0000, 0xE_7FFF),
    ];
    let mut s = plus(&[]);
    for bit in 0..4 {
        s.core.sysctl = SC::IMDW0 << bit;
        for (b, (lo, hi)) in limits.into_iter().enumerate() {
            assert_eq!((s.core.imdw(lo), s.core.imdw(hi)), (b == bit, b == bit));
        }
    }
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-103
/// The PRM's example (6-21): read-modify-write of SYSCTL, a NOP, then a dual move with a
/// 32-bit DM store to block 1 and a 40-bit PM store to block 0; a dual load reads both back.
#[test]
fn paired_32_and_40_bit_moves() {
    let prog = [
        li(Ureg::i(9), 0x9_0500),
        li(Ureg::m(9), 1),
        li(Ureg::i(5), 0xB_8000),
        li(Ureg::m(5), 1),
        abs_move(DM_READ, Ureg::USTAT1, SYSCTL),
        bit(BitOp::Set, Ureg::USTAT1, SC::IMDW0),
        abs_move(DM_WRITE, Ureg::USTAT1, SYSCTL),
        nop(),
        dual(Op::None, (true, 5, 5, 4), (true, 9, 9, 5)),
        li(Ureg::i(9), 0x9_0500),
        li(Ureg::i(5), 0xB_8000),
        dual(Op::None, (false, 5, 5, 6), (false, 9, 9, 7)),
    ];
    let s = run_plus(&prog);
    let stored = (rd(&s, 0xB_8000, Width::W32), rd(&s, 0x9_0500, Width::W48));
    assert_eq!(stored, (X >> 8, Y48));
    assert_eq!((s.core.pe[0].r[6], s.core.pe[0].r[7]), (X & !0xFF, Y));
    let left = (s.reg(Ureg::i(9)), s.core.sysctl);
    assert_eq!(left, (0x9_0501, SC::IIVT | SC::IMDW0));
    assert_modelled(&s);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-103
/// Both moves of a pair 40-bit, in two blocks and in one.
#[test]
fn paired_40_bit_moves() {
    for (a, b) in [(BLOCKS[2], BLOCKS[3]), (BLOCKS[2], BLOCKS[2] + 8)] {
        let start = [
            li(Ureg::i(5), a),
            li(Ureg::i(9), b),
            li(Ureg::m(5), 0),
            li(Ureg::m(9), 0),
            nop(),
            dual(Op::None, (true, 5, 5, 4), (true, 9, 9, 5)),
            dual(Op::None, (false, 5, 5, 6), (false, 9, 9, 7)),
        ];
        let s = run_plus(&with_sysctl(SC::IIVT | SP::IMDW, &start));
        assert_eq!((rd(&s, a, Width::W48), rd(&s, b, Width::W48)), (X48, Y48));
        assert_eq!((s.core.pe[0].r[6], s.core.pe[0].r[7]), (X, Y));
    }
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-103
/// Registers outside the data register file move 32 bits in a 40-bit block (#px-imdw), and a
/// long word overrides the width (PRM 2-9 note, 6-22).
#[test]
fn other_registers_and_long_words_keep_their_width() {
    let a = BLOCKS[1];
    let lw = Xfer {
        lw: true,
        ..DM_WRITE
    };
    let prog = with_sysctl(
        SC::IIVT | SP::IMDW,
        &[
            li(Ureg::i(0), a),
            li(Ureg::m(0), 0),
            li(Ureg::USTAT2, 0x1122_3344),
            abs_move(DM_WRITE, Ureg::USTAT2, a + 2),
            abs_move(DM_READ, Ureg::i(3), a + 2),
            nop(),
            mem3((T, Op::None), lw, (Ureg::r(4), post(0, 0))),
        ],
    );
    let s = run_plus(&prog);
    assert_eq!(rd(&s, a + 2, Width::W32), 0x1122_3344);
    assert_eq!(s.reg(Ureg::i(3)), 0x1122_3344);
    assert_eq!(rd(&s, a, Width::W32), X >> 8);
    assert_eq!(rd(&s, a + 1, Width::W32), Y >> 8);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-103
/// The new width acts from the second instruction after the write (PRM 6-21 "NOP; effect
/// latency"), and the other move of the writing instruction sees the old one. The write costs
/// the five stalls of PRM table 4-42 row "SREG or SYSCTL update to N+2 instruction".
#[test]
fn effect_latency() {
    let a = BLOCKS[2];
    let prog = [
        li(Ureg::i(12), SYSCTL),
        li(Ureg::m(13), 0),
        li(Ureg::i(4), a),
        li(Ureg::m(5), 4),
        li(Ureg::r(1), SC::IIVT | SC::IMDW0 << 2),
        nop(),
        dual(Op::None, (true, 4, 5, 4), (true, 12, 13, 1)), // DM(I4,M5) = R4, PM(SYSCTL) = R1
        mem3((T, Op::None), DM_WRITE, (Ureg::r(4), post(4, 5))),
        mem3((T, Op::None), DM_WRITE, (Ureg::r(4), post(4, 5))),
        nop(),
    ];
    let mut s = plus(&prog);
    s.core.pe[0].r[4] = X;
    run_to(&mut s, CODE + 6, 20);
    // one more cycle: the PM access misses the conflict cache (table 4-35 row 1)
    assert_eq!(run_to(&mut s, CODE + 7, 1 + 1), 1 + 5 + 1);
    assert_eq!(run_to(&mut s, CODE + 9, 5), 2);
    // in the writing instruction, and one later
    let old = [a, a + 4].map(|a| rd(&s, a, Width::W32));
    assert_eq!(old, [X >> 8; 2]);
    assert_eq!(rd(&s, a + 8, Width::W48), X48, "two later");
}

// TRLC-LINKS: REQ-SIM-008
/// The register is accessed at the effective address: pre-modify, post-modify, and not under a
/// false condition.
#[test]
fn addressing_modes() {
    let v = SC::IIVT | SC::IMDW0;
    let prog = [
        li(Ureg::r(1), v),
        li(Ureg::r(2), SC::IIVT),
        li(Ureg::i(0), 0x3_0000),
        li(Ureg::m(0), 0x24),
        li(Ureg::i(1), SYSCTL),
        li(Ureg::m(1), 3),
        nop(),
        mem3((T, Op::None), DM_WRITE, (Ureg::r(1), pre(0, 0))),
        mem3((T, Op::None), DM_READ, (Ureg::r(3), post(1, 1))),
        li(Ureg::i(1), SYSCTL),
        comp(alu(AluOp::Sub, [0, 1, 1])), // AZ
        nop(),
        mem3((Cond(16), Op::None), DM_WRITE, (Ureg::r(2), post(1, 1))), // IF NE
    ];
    let mut s = plus(&prog);
    run_to(&mut s, CODE + 9, 20);
    assert_eq!((fx(&s, 3), s.reg(Ureg::i(1))), (v, SYSCTL + 3));
    run_to(&mut s, code_end(&prog), 20);
    assert_eq!((s.core.sysctl, s.reg(Ureg::i(1))), (v, SYSCTL));
    assert!(s.side.unimpl.is_empty(), "{:?}", s.side.unimpl);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
/// Every bit of the register reads back and reserved bits read 0; each bit the model leaves
/// out is reported once however often it is set. PFB_INVAL is the 2146x's IRQ0EN bit: FLAG0
/// low does not become an interrupt.
#[test]
fn read_back_and_reports() {
    let mut prog = with_sysctl(u32::MAX, &[abs_move(DM_READ, Ureg::r(3), SYSCTL)]);
    prog.extend(set_sysctl(u32::MAX));
    let mut s = plus(&prog);
    s.side.irq.irq_pin_high = [false; 3];
    run_to(&mut s, code_end(&prog), 40);
    assert_eq!(fx(&s, 3), 0x4603_FE0D);
    assert_eq!((s.core.irptl, s.core.lirptl), (0, 0));
    for (_, name, _) in SP::UNMODELLED {
        let n = format!("CMMR_SYSCTL.{name} set");
        let k = s.side.unimpl.iter().filter(|m| m.contains(&n)).count();
        assert_eq!(k, 1, "{name}: {:?}", s.side.unimpl);
    }
    assert_eq!(s.side.unimpl.len(), SP::UNMODELLED.len() + 1);
    assert!(s.side.unimpl.iter().any(|m| m.contains("reserved")));
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-009
/// Table 4-47: IIVT selects the L1 table whatever EIVT is, EIVT alone the L3 one; a program
/// that writes the whole register with both clear selects the boot ROM's, which is reported
/// and served from L1.
#[test]
fn vector_table_selection() {
    let at = |v: u32| {
        let s = run_plus(&set_sysctl(v));
        (s.core.ivt_base(), s.side.unimpl.len())
    };
    assert_eq!(at(SC::IIVT), (0x9_0000, 0));
    assert_eq!(at(SC::IIVT | SP::EIVT), (0x9_0000, 0));
    assert_eq!(at(SP::EIVT), (0x40_0000, 0));
    assert_eq!(at(SC::IMDW0), (0x9_0000, 1));
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-103
/// SIMD in a 40-bit block makes only the explicit access, whatever the register (PRM 6-22);
/// a 32-bit block keeps the implicit one. In word and byte space.
#[test]
fn simd_accesses_are_explicit_only() {
    for scale in [1, 4] {
        let (wide, narrow) = (BLOCKS[2] * scale, BLOCKS[3] * scale);
        let prog = with_sysctl(
            SC::IIVT | SC::IMDW0 << 2,
            &[
                bit(BitOp::Set, Ureg::MODE1, M1::PEYEN),
                nop(),
                li(Ureg::USTAT1, 1),
                li(Ureg::USTAT2, 2),
                li(Ureg::i(0), wide),
                li(Ureg::i(1), narrow),
                li(Ureg::m(0), 0),
                li(Ureg::m(1), 2),
                nop(),
                mem3((T, Op::None), DM_READ, (Ureg::r(8), post(0, 1))),
                mem3((T, Op::None), DM_WRITE, (Ureg::r(4), post(0, 1))),
                mem3((T, Op::None), DM_READ, (Ureg::USTAT1, post(0, 0))),
                mem3((T, Op::None), DM_READ, (Ureg::r(9), post(1, 0))),
            ],
        );
        let mut s = plus(&prog);
        s.core.pe[0].r[4] = X;
        s.core.pe[1].r[4] = Y;
        let w = BLOCKS[2];
        s.side.mem.write(w, Width::W48, Y48).unwrap();
        s.side.mem.write(w + 1, Width::W48, X48).unwrap();
        s.write_dm32(w + 4, &[0x77, 0x88]).unwrap();
        s.write_dm32(BLOCKS[3], &[0x55, 0x66]).unwrap();
        run_to(&mut s, code_end(&prog), 60);
        assert_eq!((s.core.pe[0].r[8], s.core.pe[1].r[8]), (Y, 0), "x{scale}");
        let kept = (rd(&s, w + 2, Width::W48), s.core.ustat[1]);
        assert_eq!(kept, (X48, 2), "x{scale}");
        assert_eq!((fx(&s, 9), sfx(&s, 9)), (0x55, 0x66), "x{scale}");
        assert_modelled(&s);
    }
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-103
/// Byte space: the block is that of the address accessed, also when a pre-modifier leaves the
/// index's block.
#[test]
fn byte_space_takes_the_block_accessed() {
    let words = BLOCKS[3] - BLOCKS[1];
    for (bit, wide) in [(1, false), (3, true)] {
        let prog = with_sysctl(
            SC::IIVT | SC::IMDW0 << bit,
            &[
                li(Ureg::i(0), BLOCKS[1] * 4),
                li(Ureg::m(0), words),
                nop(),
                mem3((T, Op::None), DM_WRITE, (Ureg::r(4), pre(0, 0))),
                mem3((T, Op::None), DM_READ, (Ureg::r(6), pre(0, 0))),
            ],
        );
        let s = run_plus(&prog);
        let want = if wide { X } else { X & !0xFF };
        assert_eq!(s.core.pe[0].r[6], want, "bit {bit}");
    }
}

// TRLC-LINKS: REQ-SIM-009, REQ-SIM-103
/// A `(bw)` access in byte space of a 40-bit block (PRM table 6-3) is reported, not made as if
/// the block were 32-bit.
#[test]
fn sub_word_access_in_a_40_bit_block_is_reported() {
    let mv = Move {
        pm: false,
        write: true,
        addr: Addr::PostImm { i: 0, imm: 0 },
        reg: MoveReg::Reg(Ureg::r(4)),
        lw: false,
    };
    let t = TInsn {
        cpu: Cpu::Adsp2156x,
        insn: Insn {
            form: FormId::T4d,
            cond: T,
            op: Op::None,
            mv: [Some(mv), None],
            kind: Kind::Plain,
            reserved: 0,
        },
        ext: Ext {
            mem: MemMod {
                sub: Some(SubWord::Byte),
                se: false,
                ex: false,
            },
            op: PlusOp::None,
        },
    };
    let store = [
        li(Ureg::i(0), BLOCKS[1] * 4),
        nop(),
        nop(),
        t.encode().unwrap(),
    ];
    let s = run_plus(&with_sysctl(SC::IIVT | SC::IMDW0 << 1, &store));
    assert_eq!(rd(&s, BLOCKS[1], Width::W32), 0);
    assert_eq!(s.side.unimpl.len(), 1, "{:?}", s.side.unimpl);
    assert!(s.side.unimpl[0].contains("40-bit (bw)/(sw)"));
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-008
/// ADSP-2146x: a program that switches IMDW1 between passes of two hot loops, and inside a
/// third, gives the same state, memory and cycles in the interpreter, the blocks and the JIT.
/// The loops copy through R6, so a compiled 32-bit access to the 40-bit block would lose the
/// low 8 bits. A SHARC+ core is held to the interpreter by `set_cpu`.
#[test]
fn tiers_agree_when_the_width_changes() {
    const SRC: u32 = 0xB_2000; // block 1: RAM in both views
    const DST: u32 = 0xB_2400;
    let copy = || {
        [
            mem3((T, Op::None), DM_READ, (Ureg::r(6), post(4, 5))),
            comp(alu(AluOp::Add, [8, 8, 6])),
            mem3((T, Op::None), DM_WRITE, (Ureg::r(6), post(6, 5))),
        ]
    };
    let set = |r: u8| mem3((T, Op::None), DM_WRITE, (Ureg::r(r), post(0, 0)));
    let point = |k: u32| [li(Ureg::i(4), SRC), li(Ureg::i(6), DST + 0x100 * k), nop()];
    let mut prog = vec![
        li(Ureg::r(1), SC::IIVT),
        li(Ureg::r(2), SC::IIVT | SC::IMDW0 << 1),
        li(Ureg::i(0), SYSCTL),
        li(Ureg::m(0), 0),
        li(Ureg::m(5), 1),
    ];
    // 32-bit, 40-bit, 32-bit passes of the same loop body at the same addresses
    prog.push(do_lce(6, 24));
    for (k, r) in [(0, 1), (1, 2)] {
        prog.extend(point(k));
        prog.extend([set(r), nop(), do_lce(100, 3)]);
        prog.extend(copy());
        prog.extend([nop(), nop(), nop()]);
    }
    // the width switched inside the loop
    prog.extend(point(2));
    prog.push(do_lce(50, 9));
    for r in [2, 1] {
        prog.push(set(r));
        prog.extend(copy());
    }
    prog.push(nop());
    prog.extend([nop(), idle()]);
    let run = |slow: bool, jit: bool| {
        let mut s = machine(&prog);
        for k in 0..100u32 {
            let v = X48 + (u64::from(k) << 8);
            s.side.mem.write(SRC + k, Width::W48, v).unwrap();
        }
        s.slow_only = slow;
        s.jit = jit;
        s.jit_promote_work = 0;
        let _ = s.run(&mut NullBus, 100_000, None);
        assert!(s.core.idle, "slow {slow} jit {jit}: at {:#x}", s.core.pc);
        s
    };
    let r = run(true, false);
    assert_eq!(rd(&r, DST + 0x100, Width::W48), X48, "40-bit pass");
    for jit in [false, true] {
        let s = run(false, jit);
        assert_eq!(state_hash(&s.core), state_hash(&r.core), "jit {jit}");
        assert_eq!(s.core.sysctl, r.core.sysctl);
        assert_eq!((s.side.cycles, s.core.insns), (r.side.cycles, r.core.insns));
        for a in 0xB_2000..0xB_4000 {
            assert_eq!(rd(&s, a, Width::W32), rd(&r, a, Width::W32), "{a:#x}");
        }
        for a in SRC..SRC + 0x800 {
            assert_eq!(rd(&s, a, Width::W48), rd(&r, a, Width::W48), "{a:#x}");
        }
        assert_eq!(s.stats.jit > 0, jit && cfg!(feature = "jit"), "jit {jit}");
    }
    let mut p = plus(&[]);
    assert!(p.slow_only && !p.jit);
    p.set_cpu(Cpu::Adsp2156x);
    assert!(p.slow_only);
}
