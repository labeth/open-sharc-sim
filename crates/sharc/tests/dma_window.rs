//! The fast tiers stop before a DMA access to internal memory can begin
//! (`SharcBus::internal_dma_from`); the reference interpreter charges the block conflict
//! (`SharcBus::block_conflict`, PGR 7-20). A DMA word that starts partway through a core cycle
//! already conflicts with an access in that cycle, so the fast tiers must stop one cycle
//! earlier than the cycle that contains the DMA start.

mod common;

use common::*;
use sharc::{CoreSide, SharcBus, Ureg};
use sharc_isa::compute::AluOp;
use sim_core::Ps;

/// One DMA access holding internal block 1 for `len` from `start`.
struct DmaBus {
    start: Ps,
    len: Ps,
}

impl SharcBus for DmaBus {
    fn iop_read(&mut self, _addr: u32, _side: &mut CoreSide) -> u32 {
        0
    }
    fn iop_write(&mut self, _addr: u32, _v: u32, _side: &mut CoreSide) {}
    fn block_conflict(&mut self, addr: u32, at: Ps) -> bool {
        let block1 = (0xA_0000..0xC_0000).contains(&addr);
        block1 && at < self.start + self.len && self.start < at + 2500
    }
    fn internal_dma_from(&mut self, now: Ps) -> Option<Ps> {
        (now < self.start + self.len).then_some(self.start.max(now))
    }
}

/// The state after each of 40 runs of 7 cycles: (cycles, instructions, state hash).
fn run(slow: bool, offset: Ps) -> Vec<(u64, u64, u64)> {
    // a store loop into block 1: every instruction accesses the block
    let mut p = vec![li(Ureg::i(0), DATA), li(Ureg::m(0), 1), li(Ureg::l(0), 0)];
    for _ in 0..200 {
        p.push(mem3(
            (
                sharc_isa::Cond::TRUE,
                sharc_isa::Op::Compute(alu(AluOp::Add, [1, 1, 2])),
            ),
            DM_WRITE,
            (Ureg::r(1), post(0, 0)),
        ));
    }
    let mut s = machine(&p);
    s.slow_only = slow;
    // 400 MHz: 2500 ps per cycle; the DMA starts `offset` into cycle 100
    let start = s.side.time_of(100) + offset;
    // a short access inside cycle 100: only an instruction in that cycle can conflict
    let mut bus = DmaBus { start, len: 1 };
    (0..40)
        .map(|_| {
            let _ = s.run(&mut bus, 7, None);
            (
                s.side.cycles,
                s.core.insns,
                sharc::exec::state_hash(&s.core),
            )
        })
        .collect()
}

// TRLC-LINKS: REQ-SIM-010, REQ-SIM-011
#[test]
fn fast_tiers_stop_before_a_dma_word_inside_a_cycle() {
    for offset in [0, 1, 1250, 2499] {
        let (a, b) = (run(true, offset), run(false, offset));
        for (k, (x, y)) in a.iter().zip(&b).enumerate() {
            assert_eq!(x, y, "DMA start {offset} ps into a cycle: run {k}");
        }
        // the conflicts happened (the reference charged extra cycles)
        let (cycles, insns, _) = *a.last().expect("runs");
        assert!(cycles > insns, "{offset}");
    }
}
