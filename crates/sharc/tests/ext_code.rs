// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Code in external memory: what a closed memory controller does to it in each tier, the SDRAM's
//! two instruction formats and bank limits, and how the memory is saved.
mod common;
use common::*;
use sharc::ddr2::{Ddr2X16, SdramX16};
use sharc::mem::Width;
use sharc::{Chip, CoreSide, ExtMem, Sharc, SharcBus, Stop, Ureg};

const EXT: u32 = 0x20_0000;

/// A bus whose memory controller lets `allowed` accesses pass and then refuses them.
struct Gate {
    allowed: u32,
    /// The address and the core's cycle of each access asked for.
    asked: Vec<(u32, u64)>,
}
impl Gate {
    fn new(allowed: u32) -> Self {
        Gate {
            allowed,
            asked: Vec::new(),
        }
    }
}
impl SharcBus for Gate {
    fn iop_read(&mut self, _a: u32, _s: &mut CoreSide) -> u32 {
        0
    }
    fn iop_write(&mut self, _a: u32, _v: u32, _s: &mut CoreSide) {}
    fn ext_enabled(&mut self, a: u32, _w: bool, s: &mut CoreSide) -> bool {
        self.asked.push((a, s.cycles));
        let open = self.allowed > 0;
        self.allowed = self.allowed.saturating_sub(1);
        open
    }
}

/// `prog` as 48-bit instructions at `EXT` of `m`.
fn store_isa(m: &mut dyn ExtMem, prog: &[u64]) {
    for (k, w) in (0u32..).zip(prog) {
        for i in 0..3 {
            assert!(m.write(3 * (EXT + k) + i, Width::W16, (w >> (16 * i)) & 0xFFFF));
        }
    }
}

fn ext_machine(chip: Chip, m: Box<dyn ExtMem>) -> Sharc {
    let mut s = machine(&[]);
    s.set_chip(chip);
    s.side.ext = Some(m);
    s.core.pc = EXT;
    s
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-010
/// A fetch the controller refuses halts the core at the same instruction, cycle and registers
/// in the reference and the block tier, which ask it the same at the same time.
#[test]
fn a_closed_controller_stops_the_fetch_in_both_tiers() {
    let prog: Vec<u64> = (0..6)
        .map(|k| li(Ureg::r(k), 0x100 + u32::from(k)))
        .chain([
            li(Ureg::r(6), 7),
            abs_move(DM_WRITE, Ureg::r(6), EXT + 0x100),
            abs_move(DM_READ, Ureg::r(5), EXT + 0x100),
        ])
        .collect();
    for allowed in 0..12 {
        let run = |slow| {
            let mut d = Ddr2X16::default();
            store_isa(&mut d, &prog);
            let mut s = ext_machine(Chip::Adsp21469, Box::new(d));
            s.slow_only = slow;
            let mut gate = Gate::new(allowed);
            let stop = s.run(&mut gate, 100, None);
            assert!(matches!(stop.reason, Stop::Halt(_)), "{stop:?}");
            (
                s.core.insns,
                s.core.pc,
                s.side.cycles,
                gate.asked,
                [0, 1, 2, 3, 4, 5].map(|r| fx(&s, r)),
            )
        };
        let exact = run(true);
        assert!(allowed > 7 || exact.0 == u64::from(allowed));
        assert_eq!(run(false), exact, "allowed={allowed}");
    }
}

// TRLC-LINKS: REQ-SIM-018
/// An SDRAM of the ADSP-21489 serves both instruction formats as the DDR2 does, from bank 0
/// only (DS-2148x table 7), and the ADSP-21371 has no VISA.
#[test]
fn sdram_serves_isa_and_visa_from_bank_0() {
    let mut m = SdramX16::for_chip(Chip::Adsp21489);
    let mut d = Ddr2X16::default();
    for (k, v) in [(0, 0x1111_2222u64), (1, 0x3333_4444)] {
        for a in [0x30_0000, 0x430_0000] {
            assert!(m.write(a + k, Width::W32, v) && d.write(a + k, Width::W32, v));
        }
    }
    let visa = m.fetch(0x60_0000, true);
    assert_eq!(visa, Some(0x2222_1111_4444));
    assert_eq!(
        (visa, m.fetch(EXT, false)),
        (d.fetch(0x60_0000, true), d.fetch(EXT, false))
    );
    assert_eq!(
        (m.fetch(0x860_0000, true), m.fetch(0x2CA_AAAB, false)),
        (None, None)
    );
    assert_eq!(m.fetch(0x1F_FFFF, false), None);
    let mut old = SdramX16::for_chip(Chip::Adsp21371);
    assert_eq!(old.fetch(0x60_0000, true), None);
}

// TRLC-LINKS: REQ-SIM-002, REQ-SIM-018
/// Code in the SDRAM runs in the block tier too, and is read again after a store to it.
#[test]
fn sdram_code_runs_in_blocks_and_is_read_again_when_written() {
    for slow in [true, false] {
        let mut m = SdramX16::for_chip(Chip::Adsp21489);
        let end = jump(T, JUMP, EXT + 2);
        store_isa(&mut m, &[li(Ureg::r(1), 5), nop(), end]);
        let mut s = ext_machine(Chip::Adsp21489, Box::new(m));
        s.slow_only = slow;
        s.breakpoints.insert(EXT + 2);
        let _ = s.run(&mut Gate::new(99), 100, None);
        assert_eq!(fx(&s, 1), 5);
        assert_eq!(s.stats.block > 0, !slow, "{:?}", s.stats);
        store_isa(&mut **s.side.ext.as_mut().unwrap(), &[li(Ureg::r(1), 6)]);
        s.core.icache.flush();
        s.core.pc = EXT;
        let _ = s.run(&mut Gate::new(99), 100, None);
        assert_eq!(fx(&s, 1), 6, "slow={slow}");
    }
}

#[cfg(feature = "snapshot")]
mod snapshots {
    use super::*;

    fn saved(m: Option<Box<dyn ExtMem>>) -> Vec<u8> {
        let mut s = machine(&[nop()]);
        s.side.ext = m;
        postcard::to_stdvec(&s.snapshot()).unwrap()
    }

    // TRLC-LINKS: REQ-SIM-020
    /// The saved form of no memory and of a DDR2 is the one of `Option<Ddr2X16>`, as before there
    /// was an SDRAM; each kind comes back as itself with its contents.
    #[test]
    fn each_memory_kind_comes_back_as_itself() {
        let mut d = Ddr2X16::default();
        d.write(EXT, Width::W32, 0x1234_5678);
        let part = postcard::to_stdvec(&Some(d.clone())).unwrap();
        let whole = saved(Some(Box::new(d)));
        assert!(whole.windows(part.len()).any(|w| w == part));
        assert_eq!(whole.len() + 1, saved(None).len() + part.len());
        let mut m = SdramX16::for_chip(Chip::Adsp21489);
        m.write(EXT, Width::W32, 0x1234_5678);
        for (bytes, sdram) in [(whole, false), (saved(Some(Box::new(m))), true)] {
            let mut s = machine(&[]);
            s.restore(&postcard::from_bytes(&bytes).unwrap());
            let e = s.side.ext.as_mut().unwrap();
            assert_eq!(e.read(EXT, Width::W32), Some(0x1234_5678));
            assert_eq!(e.snapshot_any().unwrap().is::<SdramX16>(), sdram);
        }
    }
}
