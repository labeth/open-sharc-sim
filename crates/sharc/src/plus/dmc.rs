// ENGMODEL-OWNER-UNIT: FU-SHARC
//! DMC0, the DDR3 controller of the ADSP-2156x (HWR chapter 9; register list table A-56 p. A-45):
//! its registers as the core sees them, and the DDR3 timing of an access, as the 21469's DDR2
//! model does it (adsp2146x `ddr2_cost`): an open row per internal bank, activation and
//! precharge on a row miss, CAS (plus additive) latency on a read, BL8 bursts on the x16 bus
//! (16 bytes in four DCLK cycles, HWR 9-2: "16-bit data only interface", "Burst length BL = 8"),
//! and auto-refresh every tREF that takes tRFC and closes every row.
//!
//! Bank and row of a byte offset: HWR tables 9-3 (bank interleaving, DMC_CTL.ADDRMODE = 0)
//! and 9-4 (page interleaving, ADDRMODE = 1) by DMC_CFG.SDRSIZE; the 4 Gbit rows the tables
//! leave out follow the other sizes. Registers: the timing fields of DMC_TR0, DMC_TR1, DMC_MR
//! and DMC_MR1 (tables 9-40, 9-41, 9-14, 9-15) are used once DMC_STAT.INITDONE is set; before that the
//! estimate `MemTiming::ddr_default` is used and the access is reported (on silicon it waits
//! for the initialisation, HWR 9-7). DMC_CTL commands (INIT, RESET, DLLCAL, ZQCS, ZQCL,
//! SRREQ, PDREQ) complete at once: their DMC_STAT done bits are set by the write (estimate:
//! the sequences' durations are not modelled). Not modelled: the efficiency controller
//! (page-based and same-ID scheduling, priorities, postponed refresh, the read data buffer),
//! the closed-page per-bank option, self-refresh and power-down states, PHY calibration.

use super::ext::{DdrTimes, MemTiming};
use sim_core::Ps;

/// First byte of the DMC0 registers.
pub const DMC0_REGS: u32 = 0x3107_0000;
/// Register offsets and reset values (HWR table A-56).
const REGS: [(u32, u32); 17] = [
    (0x04, 0),           // DMC_CTL
    (0x08, 1),           // DMC_STAT (IDLE)
    (0x0C, 0x0044_0000), // DMC_EFFCTL
    (0x10, 0),           // DMC_PRIO
    (0x14, 0),           // DMC_PRIOMSK
    (0x18, 0),           // DMC_PRIO2
    (0x1C, 0),           // DMC_PRIOMSK2
    (0x40, 0),           // DMC_CFG
    (0x44, 0),           // DMC_TR0
    (0x48, 0),           // DMC_TR1
    (0x4C, 0),           // DMC_TR2
    (0x5C, 0),           // DMC_MSK
    (0x60, 0),           // DMC_MR
    (0x64, 0),           // DMC_MR1
    (0x68, 0),           // DMC_MR2
    (0x6C, 0),           // DMC_EMR3
    (0x80, 0x054B),      // DMC_DLLCTL
];
const CTL: u32 = 0x04;
const STAT: u32 = 0x08;
const CFG: u32 = 0x40;
const TR0: u32 = 0x44;
const TR1: u32 = 0x48;
const MR: u32 = 0x60;
const MR1: u32 = 0x64;
/// DMC_STAT.INITDONE (table 9-39) and DMC_CTL.INIT (table 9-7).
const INITDONE: u32 = 1 << 2;
const INIT: u32 = 1 << 2;
/// DMC_CTL command bits and the DMC_STAT bits that report them done (tables 9-7, 9-39): INIT,
/// SRREQ, PDREQ, RESET, DLLCAL, ZQCS, ZQCL.
const COMMANDS: [(u32, u32); 7] = [
    (1 << 2, 1 << 2),
    (1 << 3, 1 << 3),
    (1 << 4, 1 << 4),
    (1 << 7, 1 << 7),
    (1 << 13, 1 << 13),
    (1 << 24, 1 << 24),
    (1 << 25, 1 << 25),
];
/// DMC_CTL.RESET reads 0 (table 9-7).
const CTL_RESET: u32 = 1 << 7;
/// DMC_CTL.ADDRMODE.
const ADDRMODE: u32 = 1 << 8;

/// What an access does on the DDR3 bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DdrAccess {
    /// Byte offset in DMC0.
    pub off: u32,
    pub read: bool,
    /// BL8 bursts (16 bytes each): 1 for a word, 4 for a cache line.
    pub bursts: u32,
    /// Simulated time the access starts.
    pub at: Ps,
}

/// DMC0 state.
#[derive(Clone, Debug)]
pub struct Dmc {
    regs: Vec<(u32, u32)>,
    /// Open row of each of the eight internal banks.
    open: [Option<u32>; 8],
    /// Refresh interval count last seen, and the time the refresh clock started (INIT).
    refresh_k: u64,
    t0: Ps,
}

impl Default for Dmc {
    // TRLC-LINKS: REQ-SIM-104
    fn default() -> Self {
        Dmc {
            regs: REGS.to_vec(),
            open: [None; 8],
            refresh_k: 0,
            t0: 0,
        }
    }
}

// TRLC-LINKS: REQ-SIM-104
/// DMC_MR.CL with CL0 (table 9-14): "0010" = 5 .. "1110" = 11, "0001" = 12 .. "0101" = 14.
fn cas_latency(mr: u32) -> u32 {
    let v = (mr >> 4 & 7) << 1 | (mr >> 2 & 1);
    if v & 1 == 0 {
        4 + v / 2
    } else {
        12 + v / 2
    }
}

// TRLC-LINKS: REQ-SIM-104
/// DMC_MR1.AL (table 9-15): 0 off, 1 = CL - 1, 2 = CL - 2 (JESD79-3 MR1).
fn additive_latency(mr1: u32, cl: u32) -> u32 {
    match mr1 >> 3 & 3 {
        1 => cl - 1,
        2 => cl - 2,
        _ => 0,
    }
}

// TRLC-LINKS: REQ-SIM-104
/// (lowest bank bit, bank bits) by DMC_CFG.SDRSIZE for bank interleaving (HWR table 9-3;
/// 4 Gbit: as the neighbours); an unprogrammed size reads as 4 Gbit.
fn bank_bits(sdrsize: u32) -> (u32, u32) {
    match sdrsize {
        3 => (24, 2),
        4 => (24, 3),
        5 => (25, 3),
        7 => (27, 3),
        _ => (26, 3),
    }
}

impl Dmc {
    // TRLC-LINKS: REQ-SIM-104
    fn reg(&self, off: u32) -> u32 {
        self.regs.iter().find(|r| r.0 == off).map_or(0, |r| r.1)
    }

    // TRLC-LINKS: REQ-SIM-104
    fn set_reg(&mut self, off: u32, v: u32) {
        if let Some(r) = self.regs.iter_mut().find(|r| r.0 == off) {
            r.1 = v;
        }
    }

    // TRLC-LINKS: REQ-SIM-104
    /// Whether DDR3 initialisation has completed (DMC_STAT.INITDONE).
    pub fn initialised(&self) -> bool {
        self.reg(STAT) & INITDONE != 0
    }

    // TRLC-LINKS: REQ-SIM-104
    /// A register read at byte offset `off` from [`DMC0_REGS`]; `None` for an offset the model
    /// does not have.
    pub fn read(&self, off: u32) -> Option<u32> {
        self.regs.iter().find(|r| r.0 == off).map(|r| r.1)
    }

    // TRLC-LINKS: REQ-SIM-104
    /// A register write; DMC_STAT is read-only, DMC_CTL commands complete at once. Returns
    /// whether the offset is a register.
    pub fn write(&mut self, off: u32, v: u32, now: Ps) -> bool {
        if self.read(off).is_none() {
            return false;
        }
        match off {
            STAT => {}
            CTL => self.command(v, now),
            _ => self.set_reg(off, v),
        }
        true
    }

    // ENGMODEL-LINKS: TR-DMC-INIT, EVT-DMC-INIT
    // TRLC-LINKS: REQ-SIM-104
    fn command(&mut self, v: u32, now: Ps) {
        self.set_reg(CTL, v & !CTL_RESET);
        let done = COMMANDS
            .iter()
            .filter(|c| v & c.0 != 0)
            .fold(0, |a, c| a | c.1);
        if v & INIT != 0 {
            self.t0 = now;
            self.refresh_k = 0;
            self.open = [None; 8];
        }
        let st = self.reg(STAT);
        self.set_reg(STAT, st | done);
    }

    // TRLC-LINKS: REQ-SIM-104
    /// The DDR3 timing in DCLK cycles: the registers once initialised, else `fallback`.
    pub fn times(&self, fallback: DdrTimes) -> DdrTimes {
        if !self.initialised() {
            return fallback;
        }
        let (tr0, tr1) = (self.reg(TR0), self.reg(TR1));
        let cl = cas_latency(self.reg(MR));
        DdrTimes {
            cl,
            al: additive_latency(self.reg(MR1), cl),
            trcd: tr0 & 0xF,
            trp: tr0 >> 8 & 0xF,
            tref: tr1 & 0x3FFF,
            trfc: tr1 >> 16 & 0x1FF,
        }
    }

    // TRLC-LINKS: REQ-SIM-104
    /// Internal bank and row of byte offset `off` (tables 9-3, 9-4).
    pub fn bank_row(&self, off: u32) -> (usize, u32) {
        let (lo, n) = bank_bits(self.reg(CFG) >> 8 & 0xF);
        let mask = (1 << n) - 1;
        if self.reg(CTL) & ADDRMODE == 0 {
            (
                (off >> lo & mask) as usize,
                (off >> 11) & ((1 << (lo - 11)) - 1),
            )
        } else {
            ((off >> 11 & mask) as usize, off >> (11 + n))
        }
    }

    // ENGMODEL-LINKS: TR-DMC-REFRESH, EVT-DMC-REFRESH
    // TRLC-LINKS: REQ-SIM-104
    /// Wait for a refresh in progress at `at`: the last tRFC of every tREF interval (estimate:
    /// the controller's refresh placement is not published); a new interval closes every row.
    fn refresh_wait(&mut self, at: Ps, t: &DdrTimes, ck: Ps) -> Ps {
        if t.tref == 0 || at < self.t0 {
            return 0;
        }
        let per = t.tref as u64 * ck;
        let k = (at - self.t0) / per;
        if k != self.refresh_k {
            self.refresh_k = k;
            self.open = [None; 8];
        }
        let into = (at - self.t0) % per;
        let start = per.saturating_sub(t.trfc as u64 * ck);
        if into >= start {
            per - into
        } else {
            0
        }
    }

    // ENGMODEL-LINKS: SM-SIM-DMC-BANK, STATE-DMC-IDLE, STATE-DMC-OPEN, TR-DMC-ACTIVATE, TR-DMC-ROW-HIT, TR-DMC-ROW-MISS, EVT-DMC-ACCESS-IDLE, EVT-DMC-ROW-HIT, EVT-DMC-ROW-MISS
    // TRLC-LINKS: REQ-SIM-104
    /// Activation cycles for `off`: none on an open row, tRCD on an idle bank, tRP + tRCD on a
    /// row miss; the row is open afterwards.
    fn activate(&mut self, off: u32, t: &DdrTimes) -> u32 {
        let (b, row) = self.bank_row(off);
        let cost = match self.open[b] {
            Some(r) if r == row => 0,
            Some(_) => t.trp + t.trcd,
            None => t.trcd,
        };
        self.open[b] = Some(row);
        cost
    }

    // TRLC-LINKS: REQ-SIM-104
    /// Time of access `a` on the DDR3 bus (without the crossbar).
    pub fn cost(&mut self, a: DdrAccess, mt: &MemTiming) -> Ps {
        let t = self.times(mt.ddr_default);
        let ck = (sim_core::PS_PER_S / mt.dclk_hz.max(1)).max(1);
        let wait = self.refresh_wait(a.at, &t, ck);
        let act = self.activate(a.off, &t);
        let cas = if a.read { t.cl + t.al } else { 0 };
        wait + (act + cas + 4 * a.bursts) as u64 * ck
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-104
    /// Table 9-14 CAS latency encodings; table 9-15 additive latency.
    #[test]
    fn mode_register_fields() {
        let cl = |bits: u32| cas_latency((bits >> 1) << 4 | (bits & 1) << 2);
        assert_eq!(
            [cl(0b0010), cl(0b1110), cl(0b0001), cl(0b0101)],
            [5, 11, 12, 14]
        );
        assert_eq!(additive_latency(1 << 3, 7), 6);
    }

    // TRLC-LINKS: REQ-SIM-104
    /// Tables 9-3/9-4 for a 2 Gbit part: bank interleaving puts the bank at bits 27:25, page
    /// interleaving at 13:11.
    #[test]
    fn bank_and_row() {
        let mut d = Dmc::default();
        d.write(CFG, 5 << 8, 0);
        assert_eq!(d.bank_row(3 << 25 | 5 << 11), (3, 5));
        d.write(CTL, ADDRMODE, 0);
        assert_eq!(d.bank_row(3 << 11 | 5 << 14), (3, 5));
    }

    // TRLC-LINKS: REQ-SIM-104
    /// INIT sets INITDONE; then the registers time an access: an idle bank costs tRCD + CL +
    /// a burst, the same row again CL + burst, another row tRP + tRCD + CL + burst.
    #[test]
    fn row_timing() {
        let mt = MemTiming {
            dclk_hz: 1_000_000_000,
            ..MemTiming::default()
        };
        let mut d = Dmc::default();
        d.write(TR0, 3 << 8 | 4, 0); // tRP 3, tRCD 4
        d.write(MR, 0b001 << 4, 0); // CL 5
        d.write(CTL, INIT, 0);
        assert!(d.initialised());
        let at = |off: u32| DdrAccess {
            off,
            read: true,
            bursts: 1,
            at: 0,
        };
        let got = [at(0), at(16), at(1 << 11)].map(|a| d.cost(a, &mt) / 1000);
        assert_eq!(got, [4 + 5 + 4, 5 + 4, 3 + 4 + 5 + 4]);
    }

    // TRLC-LINKS: REQ-SIM-104
    /// A refresh at the end of every tREF interval: an access during its tRFC waits for the
    /// end (the next interval starts with the rows closed).
    #[test]
    fn refresh() {
        let mt = MemTiming {
            dclk_hz: 1_000_000_000,
            ..MemTiming::default()
        };
        let mut d = Dmc::default();
        d.write(TR1, 20 << 16 | 1000, 0); // tRFC 20, tREF 1000
        d.write(CTL, INIT, 0);
        let a = |at: Ps| DdrAccess {
            off: 0,
            read: false,
            bursts: 1,
            at,
        };
        let first = d.cost(a(0), &mt) / 1000;
        let open = d.cost(a(100_000), &mt) / 1000;
        let busy = d.cost(a(985_000), &mt) / 1000; // refresh 980-1000: 15 left
        let after = d.cost(a(1_005_000), &mt) / 1000; // next interval: the row is open again
        assert_eq!([first, open, busy, after], [4, 4, 15 + 4, 4]);
    }
}
