// ENGMODEL-OWNER-UNIT: FU-SHARC
//! SHARC+ core (ADSP-2156x) behind the target switch (`Sharc::set_cpu`): new instruction forms,
//! 64-bit float, byte space, and the stall model of the PRM rev 1.5 tables. Instructions are
//! built as `sharc_isa::target::TInsn` values and encoded by the shared tables; a few words are
//! also written out by hand from the PRM's opcode drawings as an independent check of those
//! tables.
mod common;

use common::*;
use sharc::mem::Width;
use sharc::Ureg;
use sharc_isa::compute::{AluOp, Compute};
use sharc_isa::dp::DpOp;
use sharc_isa::target::{self, Cpu, Ext, MemMod, PlusOp, SubWord, TInsn};
use sharc_isa::{Addr, Cond, FormId, Insn, Kind, Move, MoveReg, Op, Space};

/// A SHARC+ core with `prog` at CODE: the target is selected before loading, as the 48-bit
/// view depends on it.
fn plus(prog: &[u64]) -> sharc::Sharc {
    let mut s = sharc::Sharc::new(400_000_000);
    s.set_cpu(Cpu::Adsp2156x);
    s.load_pm48(CODE, prog).unwrap();
    s.core.sysctl |= sharc::regs::sysctl::IIVT;
    s.core.pc = CODE;
    s
}

/// A SHARC+ instruction without compute.
fn tinsn(form: FormId, mv: Option<Move>, ext: Ext) -> u64 {
    let t = TInsn {
        cpu: Cpu::Adsp2156x,
        insn: Insn {
            form,
            cond: Cond::TRUE,
            op: Op::None,
            mv: [mv, None],
            kind: Kind::Plain,
            reserved: 0,
        },
        ext,
    };
    t.encode().unwrap_or_else(|e| panic!("encode {t:?}: {e}"))
}

/// A sub-word move with an immediate modifier (type 4d, PRM 14-34).
#[derive(Clone, Copy)]
struct Sub {
    write: bool,
    dreg: u8,
    i: u8,
    imm: i32,
    post: bool,
    sub: SubWord,
    se: bool,
}

impl Sub {
    /// `Rd = DM(Ii, 0) (bw/sw)`.
    fn load(dreg: u8, i: u8, sub: SubWord) -> Sub {
        Sub {
            write: false,
            dreg,
            i,
            imm: 0,
            post: true,
            sub,
            se: false,
        }
    }
    fn word(self) -> u64 {
        let (i, imm) = (self.i, self.imm);
        let mv = Move {
            pm: false,
            write: self.write,
            addr: if self.post {
                Addr::PostImm { i, imm }
            } else {
                Addr::PreImm { i, imm }
            },
            reg: MoveReg::Reg(Ureg::r(self.dreg)),
            lw: false,
        };
        let mem = MemMod {
            sub: Some(self.sub),
            se: self.se,
            ex: false,
        };
        tinsn(
            FormId::T4d,
            Some(mv),
            Ext {
                mem,
                op: PlusOp::None,
            },
        )
    }
}

/// A B2W/W2B (type 7d, PRM 14-52).
fn conv(op: PlusOp) -> u64 {
    tinsn(
        FormId::T7d,
        None,
        Ext {
            mem: MemMod::default(),
            op,
        },
    )
}

fn dp(text: &str) -> u64 {
    let d = DpOp::parse(text).unwrap_or_else(|| panic!("64-bit op {text}"));
    comp(Compute::Invalid(d.encode()))
}

fn pair(s: &sharc::Sharc, n: usize) -> f64 {
    f64::from_bits((fx(s, n | 1) as u64) << 32 | fx(s, n & !1) as u64)
}

fn set_pair(prog: &mut Vec<u64>, n: u8, v: f64) {
    let b = v.to_bits();
    prog.push(li(Ureg::r(n | 1), (b >> 32) as u32));
    prog.push(li(Ureg::r(n & !1), b as u32));
}

/// Cycles of the instruction at `CODE + k` after running the ones before it.
fn cycles_of(s: &mut sharc::Sharc, k: u32) -> u64 {
    run_to(s, CODE + k, 20);
    run_to(s, CODE + k + 1, 20)
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-010
/// Hand-encoded words from the PRM opcode drawings decode as the shared tables say: SYNC (type
/// 26a, figure 17-13: bit 38 set, PRM 17-19) and the 64-bit add `F5:4 = F3:2 + F1:0` (ALU
/// opcode 0x11 in the compute field, table 18-6; pair fields hold the even register, table
/// 18-28).
#[test]
fn hand_encoded_words() {
    let t = target::decode(0x0040_0000_0000, Space::Isa, Cpu::Adsp2156x).unwrap();
    assert_eq!(t.ext.op, PlusOp::Sync);
    let d = DpOp::decode(0x11 << 12 | 4 << 8 | 2 << 4).unwrap();
    assert_eq!((d.template(), d.rn, d.rx, d.ry), ("Dn = Dx + Dy", 4, 2, 0));
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-010
/// A program runs on the 2156x core with SYNC as a no-op; the ADSP-2146x stays the default.
#[test]
fn target_switch() {
    assert_eq!(machine(&[nop()]).cpu(), Cpu::Adsp2146x);
    let mut s = plus(&[0x0040_0000_0000, nop()]);
    run_to(&mut s, CODE + 2, 10);
    assert_eq!(s.cpu(), Cpu::Adsp2156x);
    assert!(s.side.unimpl.is_empty(), "{:?}", s.side.unimpl);
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-008
/// A program filling block 0 (DS-2156x table 2: ISA 0x90000-0x97FFF) loads and runs: the
/// 48-bit view starts at the RAM (ISA 0x90000 = NW 0x90000), so programs over 10922
/// instructions (the limit of the 21469 rule on this layout) fit, and the instruction words
/// are where the normal-word view and the linker (sharc-ld adsp21569.mem) put them.
#[test]
fn program_filling_block_0() {
    let n = 0x8000usize;
    let mut prog = vec![li(Ureg::r(1), 1), li(Ureg::r(0), 0)];
    prog.resize(n - 2, comp(alu(AluOp::Add, [0, 0, 1])));
    prog.push(jump(T, JUMP, 0xB_0000));
    prog.push(nop());
    let mut s = plus(&prog);
    s.load_pm48(0xB_0000, &[comp(alu(AluOp::Add, [0, 0, 1])), idle()])
        .unwrap();
    // instruction 0 is NW 0x90000 and the low half of 0x90001; the last ends at NW 0x9BFFF
    assert_eq!(
        s.side.mem.read(CODE, Width::W32).unwrap(),
        prog[0] & 0xFFFF_FFFF,
        "ISA 0x90000 = NW 0x90000"
    );
    assert_eq!(
        s.side.mem.read(0x9_BFFF, Width::W32).unwrap(),
        prog[n - 1] >> 16
    );
    assert!(s.load_pm48(CODE + n as u32, &[nop()]).is_err());
    run_to(&mut s, 0xB_0001, 2 * n);
    assert_eq!(fx(&s, 0) as usize, n - 4 + 1);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-010
/// 64-bit add on register pairs (PRM 20-22) and its cycles: 5 own stalls (table 3-13) plus
/// 2 when an operand was written by the instruction just before, 1 by the one before that
/// (table 4-37).
#[test]
fn dp_add_and_stalls() {
    let prog = |gap: usize| {
        let mut p = vec![];
        set_pair(&mut p, 2, 2.5);
        set_pair(&mut p, 0, 0.25);
        p.extend(std::iter::repeat_n(nop(), gap));
        p.push(dp("F5:4 = F3:2 + F1:0"));
        p
    };
    let mut s = plus(&prog(0));
    assert_eq!(cycles_of(&mut s, 4), 1 + 5 + 2);
    assert_eq!(pair(&s, 4), 2.75);
    let mut s = plus(&prog(1));
    assert_eq!(cycles_of(&mut s, 5), 1 + 5 + 1);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-010
/// FIX and CVT of a pair, and a 64-bit multiply (PRM 20-28, 20-36, 23-2).
#[test]
fn dp_convert_and_multiply() {
    let mut prog = vec![];
    set_pair(&mut prog, 2, -7.75);
    set_pair(&mut prog, 6, 3.0);
    prog.push(dp("R8 = FIX F3:2"));
    prog.push(dp("F9 = CVT F3:2"));
    prog.push(dp("F11:10 = F3:2 * F7:6"));
    let mut s = plus(&prog);
    run_to(&mut s, code_end(&prog), 40);
    let got = (fx(&s, 8) as i32, f32::from_bits(fx(&s, 9)), pair(&s, 10));
    assert_eq!(got, (-8, -7.75, -23.25));
}

/// L1 block 2 byte address of normal word 0xC0001 (DS-2156x table 2).
const B: u32 = 0x0030_0004;

/// Runs `prog` on a SHARC+ core with I0 = I1 = `B` and 0x81827F03 at `B`.
fn on_bytes(prog: &[u64]) -> sharc::Sharc {
    let mut p = vec![li(Ureg::i(0), B), li(Ureg::i(1), B)];
    p.extend_from_slice(prog);
    let mut s = plus(&p);
    s.side.mem.write(0xC_0001, Width::W32, 0x8182_7F03).unwrap();
    run_to(&mut s, code_end(&p), 40);
    assert!(s.side.unimpl.is_empty(), "{:?}", s.side.unimpl);
    s
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-010
/// Byte-space loads (PRM 6-9..6-12, table 6-2): sub-word loads with and without sign
/// extension in little-endian lanes; the post-modify counts units of the access size.
#[test]
fn byte_space_loads() {
    let bwse = Sub {
        se: true,
        imm: 3,
        ..Sub::load(0, 0, SubWord::Byte)
    };
    let pre = Sub {
        post: false,
        ..Sub::load(1, 0, SubWord::Byte)
    };
    let sw = Sub {
        imm: 1,
        ..Sub::load(2, 1, SubWord::Short)
    };
    let s = on_bytes(&[
        bwse.word(), // R0 = DM(I0, 3) (BWSE)
        pre.word(),  // R1 = DM(0, I0) (BW): byte B + 3
        sw.word(),   // R2 = DM(I1, 1) (SW)
    ]);
    assert_eq!((fx(&s, 0), fx(&s, 1), fx(&s, 2)), (0x03, 0x81, 0x7F03));
    assert_eq!((s.core.dag.i[0], s.core.dag.i[1]), (B + 3, B + 2));
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-010
/// A byte store keeps the other bytes of the word (PRM table 6-2).
#[test]
fn byte_space_store() {
    let st = Sub {
        write: true,
        post: false,
        imm: 2,
        ..Sub::load(3, 1, SubWord::Byte)
    };
    let s = on_bytes(&[li(Ureg::r(3), 0x1AB), st.word()]); // DM(2, I1) = R3 (BW)
    assert_eq!(s.side.mem.read(0xC_0001, Width::W32).unwrap(), 0x81AB_7F03);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-010
/// B2W and W2B (type 7d, PRM table 6-4) on I and B registers; a B conversion leaves I alone.
#[test]
fn byte_word_pointer_conversion() {
    let i_conv = |to_byte, src, dst| {
        conv(PlusOp::Conv {
            breg: false,
            to_byte,
            src,
            dst,
        })
    };
    let b5_w2b = PlusOp::Conv {
        breg: true,
        to_byte: true,
        src: 5,
        dst: 5,
    };
    let prog = [
        li(Ureg::i(2), 0x0030_0008),
        i_conv(false, 2, 3), // I3 = B2W(I2)
        i_conv(true, 3, 4),  // I4 = W2B(I3)
        li(Ureg::b(5), 0x000C_0010),
        li(Ureg::i(5), 0x1234),
        conv(b5_w2b), // B5 = W2B(B5)
    ];
    let mut s = plus(&prog);
    run_to(&mut s, code_end(&prog), 20);
    let d = &s.core.dag;
    assert_eq!((d.i[3], d.i[4]), (0x000C_0002, 0x0030_0008));
    assert_eq!((d.b[5], d.i[5]), (0x0030_0040, 0x1234));
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-010
/// Table 4-38 row 1: a DAG register loaded from memory, then used for an address, stalls
/// 4 cycles; row 4: loaded with an immediate, no stall.
#[test]
fn dag_load_to_use() {
    let use_i0 = mem3((T, Op::None), DM_READ, (Ureg::r(5), post(0, 0)));
    let mut s = plus(&[abs_move(DM_READ, Ureg::i(0), DATA), use_i0]);
    s.side.mem.write(DATA, Width::W32, DATA as u64 + 1).unwrap();
    assert_eq!(cycles_of(&mut s, 1), 1 + 4);
    let mut s = plus(&[li(Ureg::i(0), DATA), use_i0]);
    assert_eq!(cycles_of(&mut s, 1), 1);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-010
/// A conditional loop branch learns in the BTB (PRM table 4-4): taken on a miss 11, taken as
/// predicted 2, then not taken against the prediction 11.
#[test]
fn btb_learns_a_loop_branch() {
    use sharc_isa::compute::AluOp;
    let prog = [
        li(Ureg::r(0), 3),
        li(Ureg::r(1), 1),
        comp(alu(AluOp::Sub, [0, 0, 1])),
        jump(Cond(16), JUMP, CODE + 2), // IF NE JUMP
    ];
    let mut s = plus(&prog);
    let c = run_to(&mut s, CODE + 4, 40);
    assert_eq!(c, 2 + (1 + 1 + 11) + (1 + 1 + 2) + (1 + 1 + 11));
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-010
/// Table 4-4: an unconditional jump not yet in the BTB flushes 6 cycles.
#[test]
fn branch_flush() {
    let mut s = plus(&[jump(Cond::TRUE, JUMP, CODE + 2), nop(), nop()]);
    assert_eq!(run_to(&mut s, CODE + 2, 10), 1 + 6);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-010
/// The ADSP-2156x vector table (PRM table 4-46): a software interrupt SFT0I (number 28) is
/// latched in IRPTL bit 28, taken through the vector at 0x90000 + 4 x 28 (L1 block 0 with
/// IIVT, table 4-47) with eleven cycles of branching (PRM 4-70), and marked in IMASKP bit 28.
#[test]
fn vector_table() {
    use sharc_isa::insn::BitOp;
    const START: u32 = 0x9_0080;
    let prog = [
        bit(BitOp::Set, Ureg::IMASK, 1 << 28),
        bit(BitOp::Set, Ureg::MODE1, 1 << 12), // IRPTEN
        nop(),
        bit(BitOp::Set, Ureg::IRPTL, 1 << 28),
        nop(),
        nop(),
        nop(),
    ];
    let mut s = sharc::Sharc::new(400_000_000);
    s.set_cpu(Cpu::Adsp2156x);
    s.load_pm48(START, &prog).unwrap();
    s.load_pm48(0x9_0070, &[nop(), nop(), nop(), nop()])
        .unwrap();
    s.core.sysctl |= sharc::regs::sysctl::IIVT;
    s.core.pc = START;
    let mut bus = sharc::NullBus;
    let mut entry = 0;
    for _ in 0..12 {
        let c = s.step(&mut bus).unwrap();
        if s.core.pc == 0x9_0070 {
            entry = c;
            break;
        }
    }
    assert_eq!((s.core.pc, entry), (0x9_0070, 11));
    assert_eq!(s.core.imaskp >> 28 & 1, 1);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-010
/// DS-2156x table 2: L1 blocks 0 and 1 hold RAM at normal words 0x90000-0x9BFFF (the 21469
/// has ROM below 0x92000 and RAM up to 0x9DFFF).
#[test]
fn l1_layout() {
    let w = |s: &mut sharc::Sharc, a: u32| s.side.mem.write(a, Width::W32, 1).is_ok();
    let mut p = plus(&[]);
    let mut m = machine(&[]);
    assert_eq!((w(&mut p, 0x9_0000), w(&mut p, 0x9_C000)), (true, false));
    assert_eq!((w(&mut m, 0x9_0000), w(&mut m, 0x9_C000)), (false, true));
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-010
/// L2 RAM (DS-2156x table 3) as the SHARC+ core's external memory: a store and a load of
/// normal word 0x08000010 wait the `MemTiming` cycles (unpublished, #sp-l2-latency).
#[test]
fn l2_access() {
    let t = sharc::plus::ext::MemTiming::default();
    let prog = [
        li(Ureg::r(0), 0x1234),
        abs_move(DM_WRITE, Ureg::r(0), 0x0800_0010),
        abs_move(DM_READ, Ureg::r(1), 0x0800_0010),
    ];
    let mut s = plus(&prog);
    assert_eq!(cycles_of(&mut s, 1), 1 + t.l2_write as u64);
    assert_eq!(run_to(&mut s, CODE + 3, 10), 1 + t.l2_read as u64);
    assert_eq!(fx(&s, 1), 0x1234);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-010
/// SHBTB_CFG.DIS (PRM table 31-2) turns the BTB off: the loop branch of
/// `btb_learns_a_loop_branch` then costs 11 every time it is taken; SHL1C_CFG reads back.
#[test]
fn core_mmrs() {
    use sharc_isa::compute::AluOp;
    let prog = [
        li(Ureg::r(2), 1),
        abs_move(DM_WRITE, Ureg::r(2), 0x3_1400), // SHBTB_CFG = DIS
        abs_move(DM_WRITE, Ureg::r(2), 0x3_E000), // SHL1C_CFG = ICAEN
        abs_move(DM_READ, Ureg::r(3), 0x3_E000),
        li(Ureg::r(0), 3),
        li(Ureg::r(1), 1),
        comp(alu(AluOp::Sub, [0, 0, 1])),
        jump(Cond(16), JUMP, CODE + 6), // IF NE JUMP
    ];
    let mut s = plus(&prog);
    run_to(&mut s, CODE + 4, 10);
    assert_eq!(fx(&s, 3), 1);
    let c = run_to(&mut s, CODE + 8, 40);
    assert_eq!(c, 2 + (1 + 1 + 11) + (1 + 1 + 11) + (1 + 1));
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-010
/// DM and PM data caches (PRM 8-7, 8-8) enabled through SHL1C_CFG: a DM read of L2 misses
/// (line fill), the next read of the line hits, and a PM read of it is a cross-check hit.
#[test]
fn data_caches() {
    let t = sharc::plus::ext::MemTiming::default();
    let prog = [
        li(Ureg::r(2), 1 << 8 | 1 << 16), // DMCAEN, PMCAEN, 128 Kbit each
        abs_move(DM_WRITE, Ureg::r(2), 0x3_E000),
        abs_move(DM_READ, Ureg::r(0), 0x0800_0020),
        abs_move(DM_READ, Ureg::r(1), 0x0800_0021),
        abs_move(PM_READ, Ureg::r(3), 0x0800_0022),
    ];
    let mut s = plus(&prog);
    let c: Vec<u64> = (2..5).map(|k| cycles_of(&mut s, k)).collect();
    // the PM read also misses the conflict cache once (table 4-35 row 1)
    assert_eq!(c, [1 + t.line_fill as u64, 1, 1 + 2 + 1]);
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-010
/// Table 6-13: an unaligned normal-word load in SISD reads across two words (little
/// endian); a long-word load at a long-word boundary fills a register pair (PRM 7-4).
#[test]
fn byte_space_unaligned_and_long() {
    let mut s = plus(&[
        li(Ureg::i(0), B + 1),
        mem3((T, Op::None), DM_READ, (Ureg::r(4), post(0, 0))),
        li(Ureg::i(1), B - 4),
        mem3(
            (T, Op::None),
            Xfer {
                lw: true,
                ..DM_READ
            },
            (Ureg::r(6), post(1, 0)),
        ), // (LW)
    ]);
    s.side.mem.write(0xC_0000, Width::W32, 0x5566_7788).unwrap();
    s.side.mem.write(0xC_0001, Width::W32, 0x8182_7F03).unwrap();
    s.side.mem.write(0xC_0002, Width::W32, 0x1122_3344).unwrap();
    run_to(&mut s, CODE + 4, 20);
    assert!(s.side.unimpl.is_empty(), "{:?}", s.side.unimpl);
    assert_eq!(
        (fx(&s, 4), fx(&s, 6), fx(&s, 7)),
        (0x4481_827F, 0x5566_7788, 0x8182_7F03)
    );
}

// TRLC-LINKS: REQ-SIM-008, REQ-SIM-010
/// PRM 7-4 item 5, 7-5: in SIMD a byte load fills the explicit register from the address and
/// its PEy pair from the next byte.
#[test]
fn byte_space_simd() {
    use sharc_isa::insn::BitOp;
    let s = on_bytes(&[
        bit(BitOp::Set, Ureg::MODE1, 1 << 21), // PEYEN
        nop(),
        Sub::load(0, 0, SubWord::Byte).word(), // R0 = DM(I0, 0) (BW), S0 = byte B + 1
    ]);
    assert_eq!((fx(&s, 0), sfx(&s, 0)), (0x03, 0x7F));
}

/// A `len`-instruction counter loop of `count` passes of NOPs; its DO has the mode bit 23
/// `(F)` set when `f1` (PRM 15-23), and MODE2.SLOWLOOP (bit 7, PRM table 29-21) is set
/// before it when `slow`.
#[derive(Clone, Copy)]
struct CounterLoop {
    len: i32,
    count: u16,
    f1: bool,
    slow: bool,
}

impl CounterLoop {
    /// Cycles beyond the zero-overhead `1 + len x count` from the DO at CODE to the
    /// instruction after the loop.
    fn overhead(self) -> u64 {
        use sharc_isa::insn::BitOp;
        let mut prog = vec![nop(), nop(), nop()];
        if self.slow {
            prog[0] = bit(BitOp::Set, Ureg::MODE2, 1 << 7);
        }
        prog.push(do_lce(self.count, self.len) | (self.f1 as u64) << 23);
        prog.extend((0..=self.len).map(|_| nop()));
        let mut s = plus(&prog);
        run_to(&mut s, CODE + 3, 10);
        let c = run_to(&mut s, CODE + 4 + self.len as u32, 2000);
        c - (1 + self.len as u64 * self.count as u64)
    }
}

// TRLC-LINKS: REQ-SIM-010
/// PRM table 4-41 and 4-33..4-37: a counter loop ends with an eleven-cycle pipeline flush when
/// it is E2-active (bit 23 clear) whatever its length, with no overhead when it is F1-active,
/// and E2-active again when its fully unrolled length is below eleven instructions or
/// MODE2.SLOWLOOP is set.
#[test]
fn loop_exit_by_loop_mode() {
    let e2 = CounterLoop {
        len: 5,
        count: 4,
        f1: false,
        slow: false,
    };
    let f1 = CounterLoop { f1: true, ..e2 };
    let cases = [
        ("E2", e2, 11),
        ("F1", f1, 0),
        (
            "E2, length 7",
            CounterLoop {
                len: 7,
                count: 2,
                ..e2
            },
            11,
        ),
        (
            "F1 unrolled 6 < 11",
            CounterLoop {
                len: 2,
                count: 3,
                ..f1
            },
            11,
        ),
        (
            "F1 unrolled 11",
            CounterLoop {
                len: 1,
                count: 11,
                ..f1
            },
            0,
        ),
        ("SLOWLOOP", CounterLoop { slow: true, ..f1 }, 11),
    ];
    let got: Vec<(&str, u64)> = cases.iter().map(|&(n, l, _)| (n, l.overhead())).collect();
    let want: Vec<(&str, u64)> = cases.iter().map(|&(n, _, w)| (n, w)).collect();
    assert_eq!(got, want);
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-009
/// PRM 4-37: only loops without a change of flow or IDLE among their last eleven instructions
/// may run F1-active. An `(F)` DO whose body breaks that is reported (undefined: strict mode
/// stops); the same body as an E2-active loop is not.
#[test]
fn f1_loop_with_a_branch_near_its_end() {
    use sharc::exec::LoopRule;
    let body = |f1: bool| {
        let mut p = vec![do_lce(3, 12) | (f1 as u64) << 23];
        p.extend((0..12).map(|_| nop()));
        p[3] = jump(Cond::TRUE, JUMP, CODE + 4); // 10th last instruction
        p.push(jump(Cond::TRUE, JUMP, CODE + 13));
        p
    };
    let rules = |f1: bool| {
        let mut s = plus(&body(f1));
        let _ = s.run(&mut sharc::NullBus, 300, None);
        s.violations.iter().map(|v| v.rule).collect::<Vec<_>>()
    };
    assert_eq!(rules(true), [LoopRule::F1LoopFlow]);
    assert_eq!(rules(false), []);
    assert!(LoopRule::F1LoopFlow.undefined());
}

// TRLC-LINKS: REQ-SIM-103
/// PRM table 6-2 with MODE1.BR0: the space is tested on the reversed index and the address is
/// reversed; a (bw) post-modify adds the modifier unscaled, a normal-word one scaled down by
/// four.
#[test]
fn byte_space_bit_reversed() {
    use sharc_isa::insn::BitOp;
    let bw = Sub {
        imm: 3,
        ..Sub::load(0, 0, SubWord::Byte)
    };
    let prog = [
        bit(BitOp::Set, Ureg::MODE1, sharc::regs::mode1::BR0),
        li(Ureg::i(0), (B + 1).reverse_bits()),
        bw.word(), // R0 = DM(I0, 3) (BW): byte B + 1
        li(Ureg::i(0), B.reverse_bits()),
        li(Ureg::m(0), 8),
        mem3((T, Op::None), DM_READ, (Ureg::r(4), post(0, 0))), // R4 = DM(I0, M0)
    ];
    let mut s = plus(&prog);
    s.side.mem.write(0xC_0001, Width::W32, 0x8182_7F03).unwrap();
    run_to(&mut s, code_end(&prog), 40);
    assert!(s.side.unimpl.is_empty(), "{:?}", s.side.unimpl);
    assert_eq!((fx(&s, 0), fx(&s, 4)), (0x7F, 0x8182_7F03));
    assert_eq!(s.core.dag.i[0], B.reverse_bits() + 2);
}

// TRLC-LINKS: REQ-SIM-103
/// PRM table 6-3: a 40-bit (PX) normal-word access in byte space reaches the 48-bit location of
/// the byte address's normal word, as the same access in word space does.
#[test]
fn byte_space_40_bit() {
    let px_via = |index: u32| {
        let prog = [
            li(Ureg::i(0), index),
            mem3((T, Op::None), DM_READ, (Ureg::PX, post(0, 0))), // PX = DM(I0, M0)
        ];
        let mut s = plus(&prog);
        s.side
            .mem
            .write(0xC_0001, Width::W48, 0x1234_5678_9ABC)
            .unwrap();
        run_to(&mut s, CODE + 2, 20);
        assert!(s.side.unimpl.is_empty(), "{:?}", s.side.unimpl);
        s.core.px
    };
    let (byte, word) = (px_via(B), px_via(0xC_0001));
    assert_eq!(byte, word);
    assert_eq!(byte >> 16, 0x1234_5678_9ABC);
}

// TRLC-LINKS: REQ-SIM-106
/// PRM table 6-12: a (bw) access outside byte space raises ILAD and is performed as a normal
/// word access; B2W of a long-word address raises it, B2W of a normal-word one is legal.
#[test]
fn ilad_interrupt() {
    let b2w = |src, dst| {
        conv(PlusOp::Conv {
            breg: false,
            to_byte: false,
            src,
            dst,
        })
    };
    let prog = [
        li(Ureg::i(1), 0xC_0001),
        Sub::load(0, 1, SubWord::Byte).word(), // R0 = DM(I1, 0) (BW): word space
        li(Ureg::i(2), 0xC_0002),
        b2w(2, 3), // legal: I3 = I2
    ];
    let mut s = plus(&prog);
    s.side.mem.write(0xC_0001, Width::W32, 0x8182_7F03).unwrap();
    run_to(&mut s, CODE + 2, 20);
    let ilad = sharc::regs::ivt::ILADI;
    assert!(s.core.latched(ilad));
    assert_eq!(fx(&s, 0), 0x8182_7F03);
    s.core.clear_latch(ilad);
    run_to(&mut s, CODE + 4, 20);
    assert!(!s.core.latched(ilad) && s.core.dag.i[3] == 0xC_0002);
    let mut t = plus(&[li(Ureg::i(2), 0x4_8000), b2w(2, 3)]);
    run_to(&mut t, CODE + 2, 20);
    assert!(t.core.latched(ilad));
}

/// The program of `icache_keeps_code_until_invalidated`: calls of an L2 function at ISA
/// 0x5C0000 with the I-cache on, a second call after the test rewrote the function, and a third
/// after an ICAINV.
fn l2_caller() -> Vec<u64> {
    let call = jump(T, CALL, 0x5C_0000);
    vec![
        li(Ureg::r(2), 1), // SHL1C_CFG = ICAEN
        abs_move(DM_WRITE, Ureg::r(2), 0x3_E000),
        call,
        mov(Ureg::r(3), Ureg::r(0)),
        call,
        mov(Ureg::r(5), Ureg::r(0)),
        li(Ureg::r(2), 1 | 1 << 6), // ICAEN | ICAINV
        abs_move(DM_WRITE, Ureg::r(2), 0x3_E000),
        call,
        mov(Ureg::r(4), Ureg::r(0)),
    ]
}

// TRLC-LINKS: REQ-SIM-102, REQ-SIM-101
/// PRM 8-6, 8-11: code in L2 (ISA 0x5C0000, DS-2156x table 3) runs through the I-cache: the
/// first call misses (a line fill), the second hits; code rewritten in L2 keeps running from
/// the cache until ICAINV (which takes about 32 cycles) invalidates it.
#[test]
fn icache_keeps_code_until_invalidated() {
    let t = sharc::plus::ext::MemTiming::default();
    let prog = l2_caller();
    let mut s = plus(&prog);
    let load_l2 = |s: &mut sharc::Sharc, v: u32| {
        assert!(s.side.dma_write(0x5C_0000, Width::W48, li(Ureg::r(0), v)));
        assert!(s.side.dma_write(0x5C_0001, Width::W48, rts(T, false)));
    };
    load_l2(&mut s, 1);
    run_to(&mut s, CODE + 2, 10);
    let first = run_to(&mut s, CODE + 3, 40);
    load_l2(&mut s, 2);
    let second = run_to(&mut s, CODE + 5, 40);
    run_to(&mut s, CODE + 7, 40);
    let inval = cycles_of(&mut s, 7);
    run_to(&mut s, code_end(&prog), 80);
    assert!(s.side.unimpl.is_empty(), "{:?}", s.side.unimpl);
    assert_eq!((fx(&s, 3), fx(&s, 5), fx(&s, 4)), (1, 1, 2));
    // the first call waits for the line fill; the BTB also learns the call and return
    assert!(first > second + t.line_fill as u64 / 2, "{first} {second}");
    let ic = s
        .plus_state()
        .and_then(|p| p.icache.as_ref())
        .expect("I-cache");
    assert_eq!(ic.misses, 2, "one fill, and one more after ICAINV");
    assert_eq!(inval, 1 + t.cache_inval as u64);
}

// TRLC-LINKS: REQ-SIM-102
/// Without the I-cache every instruction fetched from L2 waits an uncached L2 read.
#[test]
fn uncached_l2_fetch() {
    let t = sharc::plus::ext::MemTiming::default();
    let mut s = plus(&[jump(T, JUMP, 0x5C_0000)]);
    for (k, w) in [nop(), nop(), idle()].into_iter().enumerate() {
        assert!(s.side.dma_write(0x5C_0000 + k as u32, Width::W48, w));
    }
    run_to(&mut s, 0x5C_0000, 20);
    assert_eq!(run_to(&mut s, 0x5C_0002, 20), 2 * (1 + t.l2_read as u64));
}

// TRLC-LINKS: REQ-SIM-104
/// DS-2156x table 6, HWR chapter 9: normal word 0x10000000 is DMC0; an uncached read waits the
/// crossbar plus tRCD + CL + one burst on an idle bank, CL + burst on the open row (DMC timing
/// estimates while unprogrammed; the access is reported).
#[test]
fn dmc_read_timing() {
    let t = sharc::plus::ext::MemTiming::default();
    let prog = [
        abs_move(DM_READ, Ureg::r(0), 0x1000_0000),
        abs_move(DM_READ, Ureg::r(1), 0x1000_0004),
    ];
    let mut s = plus(&prog);
    assert!(s.side.dma_write(0x1000_0004, Width::W32, 0x5A5A));
    let d = t.ddr_default;
    let ck_core = 1e12 / 400e6;
    let ck_ddr = 1e12 / t.dclk_hz as f64;
    let cost = |ddr: u32| {
        1 + ((t.dmc_fabric as f64 * ck_core + ddr as f64 * ck_ddr) / ck_core).ceil() as u64
    };
    let got = [cycles_of(&mut s, 0), cycles_of(&mut s, 1)];
    assert_eq!(got, [cost(d.trcd + d.cl + 4), cost(d.cl + 4)]);
    assert_eq!(fx(&s, 1), 0x5A5A);
    assert!(s
        .side
        .unimpl
        .iter()
        .any(|m| m.contains("DMC0 access before")));
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-010
/// Mode register writes cost what the shared machine model gives (PRM table 4-42 rows 6-7): a
/// MODE1 bit set other than PEYEN 5 cycles beyond its issue cycle, PEYEN alone none.
#[test]
fn mode_writes_from_the_machine_model() {
    use sharc_isa::insn::BitOp;
    use sharc_isa::machine::{Extra, Machine, SharcPlus};
    let m1 = sharc::regs::mode1::CBUFEN;
    let peyen = sharc::regs::mode1::PEYEN;
    let prog = [
        nop(),
        bit(BitOp::Set, Ureg::MODE1, m1),
        nop(),
        bit(BitOp::Set, Ureg::MODE1, peyen),
        nop(),
        nop(),
    ];
    let mut s = plus(&prog);
    let cbuf = cycles_of(&mut s, 1);
    let mut s = plus(&prog);
    let simd = cycles_of(&mut s, 3);
    assert_eq!(cbuf, 1 + u64::from(SharcPlus.extra(Extra::ModeWrite)));
    assert_eq!(simd, 1 + u64::from(SharcPlus.extra(Extra::SimdModeToggle)));
    assert_eq!((cbuf, simd), (6, 1));
}
