// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Core state: register files, DAGs, sequencer stacks, interrupt registers, and the universal
//! register and memory transfer rules (PGR ch. 2, 4, 6, 7, appendix A).

use crate::float::MASK40;
use crate::mem::{self, CoreSide, ExtAccess, ExtTiming, MemWrite, SharcBus, Space, Width};
use crate::pe::Pe;
use crate::regs::{
    astat as A, ivt, mode1 as M1, mode2 as M2, stky as S, sysctl as SC, sysctl_plus,
};
use sharc_isa::Ureg;

/// Pseudo register code used to track SYSCTL's one-cycle effect latency (PGR A-45).
const SYSCTL_LAT: Ureg = Ureg(0x80);

/// Depths of the hardware stacks (PGR table 4-4).
pub const PCSTK_DEPTH: usize = 30;
pub const LOOP_DEPTH: usize = 6;
pub const STS_DEPTH: usize = 15;

/// DAG register file (PGR 6-2) with alternates (PGR 6-28).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Dag {
    pub i: [u32; 16],
    pub m: [u32; 16],
    pub l: [u32; 16],
    pub b: [u32; 16],
    pub alt: [[u32; 16]; 4],
}

impl Dag {
    // TRLC-LINKS: REQ-SIM-002
    /// Swap I, M, L and B registers `lo..lo + 4` with their alternates.
    fn swap_alternates(&mut self, lo: usize) {
        for k in lo..lo + 4 {
            std::mem::swap(&mut self.i[k], &mut self.alt[0][k]);
            std::mem::swap(&mut self.m[k], &mut self.alt[1][k]);
            std::mem::swap(&mut self.l[k], &mut self.alt[2][k]);
            std::mem::swap(&mut self.b[k], &mut self.alt[3][k]);
        }
    }
}

/// One index register update: modifier, buffer length, circular even without CBUFEN.
#[derive(Clone, Copy, Debug)]
pub struct DagStep {
    pub m: u32,
    pub l: u32,
    pub force_circ: bool,
}

/// One loop stack entry: LADDR (end address, termination code, loop type; PGR table A-4) and the
/// loop counter.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct LoopEntry {
    pub laddr: u32,
    pub count: u32,
}

impl LoopEntry {
    // TRLC-LINKS: REQ-SIM-002
    pub fn end(&self) -> u32 {
        self.laddr & 0xFF_FFFF
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn term(&self) -> u8 {
        ((self.laddr >> 24) & 31) as u8
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn kind(&self) -> u8 {
        (self.laddr >> 29) as u8
    }
}

/// An interrupt being serviced: which vector, and whether the status stack was pushed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct IsrFrame {
    pub ivt: u8,
    pub sts: bool,
}

/// A pending delayed branch (PGR 4-19): remaining delay slots and target.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Delay {
    pub slots: u8,
    pub target: u32,
}

/// A register write whose effect is delayed by one instruction (PGR tables A-10, A-11).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Latent {
    #[cfg_attr(feature = "snapshot", serde(with = "crate::mem::ureg_ser"))]
    pub reg: Ureg,
    pub old: u32,
    /// Instruction count at which the write happened.
    pub at: u64,
}

/// State used by arithmetic-loop termination: status after each instruction.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct CondSnap {
    pub astat: [u32; 2],
    pub flags: u32,
    pub curlcntr: u32,
}

/// What the previous instruction did, for the data/control hazard stalls (PGR 4-110..4-118).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct PrevInsn {
    /// PEx data registers written by the ALU or multiplier.
    pub alu_mul_dst: u16,
    /// A floating-point multiply executed.
    pub fmul: bool,
    /// A compute (or bit manipulation) executed.
    pub compute: bool,
    /// The multiplier executed.
    pub mul: bool,
    /// An IOP peripheral register was written.
    pub iop_write: bool,
}

/// Value moved between universal registers, with its alignment class (PGR 2-10, 6-5).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum Uv {
    /// A 40-bit data register image.
    D40(u64),
    /// The 64-bit PX register.
    Px(u64),
    /// Any other (32-bit) register.
    W32(u32),
}

impl Uv {
    // TRLC-LINKS: REQ-SIM-002
    /// As a 40-bit data register value.
    pub fn to_d40(self) -> u64 {
        match self {
            Uv::D40(v) => v & MASK40,
            Uv::Px(v) => (v >> 24) & MASK40,
            Uv::W32(v) => (v as u64) << 8,
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    /// As a 32-bit value.
    pub fn to_w32(self) -> u32 {
        match self {
            Uv::D40(v) => (v >> 8) as u32,
            Uv::Px(v) => v as u32,
            Uv::W32(v) => v,
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    /// As the 64-bit PX value (PGR 2-10, 2-16: a 32-bit source loads both PX1 and PX2).
    pub fn to_px(self) -> u64 {
        match self {
            Uv::D40(v) => (v & MASK40) << 24,
            Uv::Px(v) => v,
            Uv::W32(v) => (v as u64) << 32 | v as u64,
        }
    }
}

/// Instruction cache (PGR 4-80..4-84): 16 sets (instruction address bits 3-0) of two entries
/// with an LRU bit. On the ADSP-214xx every external instruction fetch looks it up (PGR 4-82);
/// a hit makes no external access. Internal-memory PM-conflict caching is not modelled.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct ICache {
    /// (valid, address, fetched word) per set and entry.
    pub entry: [[(bool, u32, u64); 2]; 16],
    /// The entry not placed last (to be replaced next), per set.
    pub lru: [u8; 16],
}

impl ICache {
    // TRLC-LINKS: REQ-SIM-002
    /// A PM-bus data access by an instruction running from internal memory conflicts with the
    /// fetch of instruction n+2 at `n2` (PGR 4-80, Tables 4-30..4-33): a cache hit fetches it
    /// from the cache; a miss stalls one cycle and loads it into the cache (unless frozen).
    /// MODE2.CADIS: no caching, every conflict stalls. Returns the stall cycles.
    pub fn pm_conflict(&mut self, mode2: u32, n2: u32, word: u64) -> u32 {
        use crate::regs::mode2 as M2;
        if mode2 & M2::CADIS != 0 {
            return 1;
        }
        if self.lookup(n2).is_some() {
            return 0;
        }
        if mode2 & M2::CAFRZ == 0 {
            self.fill(n2, word);
        }
        1
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Look up `pc`; on a hit return the word and update the LRU bit.
    pub fn lookup(&mut self, pc: u32) -> Option<u64> {
        let set = (pc & 15) as usize;
        for k in 0..2 {
            let (v, a, w) = self.entry[set][k];
            if v && a == pc {
                // the other entry did not contain the instruction: it becomes the LRU one
                self.lru[set] = (1 - k) as u8;
                return Some(w);
            }
        }
        None
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Place a fetched instruction in the LRU entry of its set.
    pub fn fill(&mut self, pc: u32, w: u64) {
        let set = (pc & 15) as usize;
        let k = self.lru[set] as usize;
        self.entry[set][k] = (true, pc, w);
        self.lru[set] = (1 - k) as u8;
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Whether `pc` is cached (no LRU update).
    pub fn contains(&self, pc: u32) -> bool {
        self.entry[(pc & 15) as usize]
            .iter()
            .any(|e| e.0 && e.1 == pc)
    }
    // TRLC-LINKS: REQ-SIM-002
    /// FLUSH CACHE: invalidate all entries.
    pub fn flush(&mut self) {
        *self = ICache::default();
    }
}

/// An instruction that is in the pipeline already: the word fetched at `addr`. Words fetched
/// before an IDLE are saved to the bytes of `(addr, word, visa)`, the form before there was `Loop`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Prefetch {
    pub addr: u32,
    pub word: u64,
    pub kind: PrefetchKind,
}

/// Why a fetched word is kept.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub enum PrefetchKind {
    /// Fetched before an IDLE, 48-bit instruction.
    Isa,
    /// Fetched before an IDLE, VISA parcels.
    Visa,
    /// A store of the loop has rewritten it since; it executes as instruction number `at`
    /// (`Core::insns`).
    Loop { at: u64, visa: bool },
}

/// The SHARC core state.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
// ENGMODEL-LINKS: IF-SHARC-CORE
pub struct Core {
    pub icache: ICache,
    pub pe: [Pe; 2],
    pub dag: Dag,
    pub px: u64,
    pub ustat: [u32; 4],
    pub mode1: u32,
    pub mode2: u32,
    pub mmask: u32,
    pub flags: u32,
    pub irptl: u32,
    pub imask: u32,
    pub imaskp: u32,
    pub lirptl: u32,
    pub tperiod: u32,
    pub tcount: u32,
    pub timer_reload: bool,
    pub sysctl: u32,
    pub brkctl: u32,
    /// Core IOP registers 0x30020-0x300BF not otherwise modelled (breakpoint registers etc.).
    #[cfg_attr(feature = "snapshot", serde(with = "sim_core::snap::arr"))]
    pub iop_core: [u32; 0xA0],
    /// The processor this core models (`Sharc::set_chip` / `Sharc::set_cpu`; not saved, so
    /// the 2146x snapshot bytes are unchanged).
    #[cfg_attr(feature = "snapshot", serde(skip))]
    pub chip: sharc_chip::Chip,

    /// Address of the next instruction to execute.
    pub pc: u32,
    pub pcstk: [u32; PCSTK_DEPTH],
    /// PC stack pointer: number of entries (31 = overflowed, PGR A-11).
    pub pcstkp: u32,
    pub loops: [LoopEntry; LOOP_DEPTH],
    pub lsp: usize,
    pub lcntr: u32,
    pub sts: [[u32; 3]; STS_DEPTH],
    pub ssp: usize,
    pub isr: Vec<IsrFrame>,
    pub delay: Option<Delay>,
    /// An interrupt recognized while it could not be processed (delay slots): serviced at the
    /// first allowed boundary (PGR table 4-10, loader manual 5-31).
    pub pending_irq: Option<u8>,
    pub idle: bool,
    /// Already fetched instructions execute from here unless the flow changes.
    pub prefetch: Vec<Prefetch>,
    /// Boot idle: the boot peripheral's interrupt is serviced regardless of masks (PGR 4-29).
    pub boot: bool,
    pub latent: Vec<Latent>,
    /// MODE1 value whose alternate-register selections are currently applied.
    pub applied_mode1: u32,
    pub hist: [CondSnap; 4],
    pub irq_pin_prev: [bool; 3],
    pub emuclk: u64,

    /// Instruction count.
    pub insns: u64,
    /// Registers written by the previous two instructions, for DAG stalls: (mask of DAG reg
    /// numbers per class I/M/L/B for k-1, k-2).
    pub dag_written: [[u16; 4]; 2],
    pub prev: PrevInsn,
}

impl Default for Core {
    // TRLC-LINKS: REQ-SIM-002
    fn default() -> Self {
        let mut c = Core {
            pe: Default::default(),
            dag: Dag::default(),
            px: 0,
            ustat: [0; 4],
            mode1: 0,
            mode2: M2::RESET,
            mmask: M1::PEYEN,
            flags: 0,
            irptl: 0,
            imask: 3,
            imaskp: 0,
            lirptl: 0,
            tperiod: 0,
            tcount: 0,
            timer_reload: false,
            sysctl: 0,
            brkctl: 0,
            iop_core: [0; 0xA0],
            chip: sharc_chip::Chip::Adsp21469,
            pc: 0,
            pcstk: [0; PCSTK_DEPTH],
            pcstkp: 0,
            loops: [LoopEntry::default(); LOOP_DEPTH],
            lsp: 0,
            lcntr: 0,
            sts: [[0; 3]; STS_DEPTH],
            ssp: 0,
            isr: Vec::new(),
            delay: None,
            pending_irq: None,
            idle: false,
            prefetch: Vec::new(),
            boot: false,
            latent: Vec::new(),
            applied_mode1: 0,
            hist: Default::default(),
            icache: ICache::default(),
            irq_pin_prev: [true; 3],
            emuclk: 0,
            insns: 0,
            dag_written: [[0; 4]; 2],
            prev: PrevInsn::default(),
        };
        c.pe[0].stky = S::RESET;
        c.pe[1].stky = S::RESET;
        c
    }
}

impl Core {
    // ---------------------------------------------------------------- effect latency

    // TRLC-LINKS: REQ-SIM-002
    /// Effective value of a register with one instruction of effect latency (PGR A-31): an
    /// explicit write by the previous instruction is not yet visible, and neither is a write by
    /// the current instruction to its other operations (all of an instruction's moves see the
    /// state before it; loader manual 5-32 FINAL_INIT `R0=R0-R0, DM(I4,M5)=R9, PM(I12,M13)=R11`
    /// restores SYSCTL.IMDW0 in the PM move while the DM move still needs IMDW0 = 1).
    /// The oldest still-latent record wins, so a write in the previous instruction followed by
    /// one in the current instruction reads the value from before both.
    pub fn eff(&self, reg: Ureg, cur: u32) -> u32 {
        for l in &self.latent {
            if l.reg == reg && (l.at + 1 == self.insns || l.at == self.insns) {
                return l.old;
            }
        }
        cur
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn eff_mode1(&self) -> u32 {
        self.eff(Ureg::MODE1, self.mode1)
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn eff_mode2(&self) -> u32 {
        self.eff(Ureg::MODE2, self.mode2)
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn eff_astat(&self, pe: usize) -> u32 {
        let r = if pe == 0 { Ureg::ASTATX } else { Ureg::ASTATY };
        self.eff(r, self.pe[pe].astat_read())
    }
    // TRLC-LINKS: REQ-SIM-002
    fn note_latent(&mut self, reg: Ureg, old: u32) {
        let at = self.insns;
        self.latent.retain(|l| l.at + 1 >= at);
        // keep the first record of this instruction for the register (the pre-instruction value)
        if !self.latent.iter().any(|l| l.reg == reg && l.at == at) {
            self.latent.push(Latent { reg, old, at });
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Drop latency records that no longer matter.
    pub fn age_latent(&mut self) {
        let at = self.insns;
        self.latent.retain(|l| l.at + 1 >= at);
    }

    // TRLC-LINKS: REQ-SIM-002
    pub fn simd(&self) -> bool {
        self.eff_mode1() & M1::PEYEN != 0
    }

    // ---------------------------------------------------------------- alternate registers

    // TRLC-LINKS: REQ-SIM-002
    /// Apply alternate register selections when the effective MODE1 changes (PGR 2-14, 6-28,
    /// 3-39).
    pub fn apply_alternates(&mut self) {
        let m = self.eff_mode1();
        let d = m ^ self.applied_mode1;
        self.swap_data_alternates(d);
        self.swap_dag_alternates(d);
        if d & M1::SRCU != 0 {
            for pe in &mut self.pe {
                pe.mr.swap(0, 1);
            }
        }
        self.applied_mode1 = m;
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Swap the low and/or high data registers with their alternates (`d`: the MODE1 bits
    /// that changed).
    fn swap_data_alternates(&mut self, d: u32) {
        for (bit, lo) in [(M1::SRRFL, 0), (M1::SRRFH, 8)] {
            if d & bit != 0 {
                self.pe.iter_mut().for_each(|pe| pe.swap_alternates(lo));
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Swap the DAG register groups with their alternates (`d`: the MODE1 bits that
    /// changed).
    fn swap_dag_alternates(&mut self, d: u32) {
        for (bit, lo) in [
            (M1::SRD1L, 0),
            (M1::SRD1H, 4),
            (M1::SRD2L, 8),
            (M1::SRD2H, 12),
        ] {
            if d & bit != 0 {
                self.dag.swap_alternates(lo);
            }
        }
    }

    // ---------------------------------------------------------------- stacks

    // TRLC-LINKS: REQ-SIM-002
    pub fn pcstk_top(&self) -> u32 {
        if self.pcstkp == 0 {
            0x3FF_FFFF
        } else {
            self.pcstk[(self.pcstkp.min(PCSTK_DEPTH as u32) - 1) as usize]
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Push the PC stack (PGR 4-11). Returns false on overflow.
    pub fn pc_push(&mut self, v: u32) -> bool {
        if self.pcstkp as usize >= PCSTK_DEPTH {
            self.pcstkp = 31;
            self.raise(ivt::SOVFI);
            self.update_stack_flags();
            return false;
        }
        self.pcstk[self.pcstkp as usize] = v & 0x3FF_FFFF;
        self.pcstkp += 1;
        // SOVFI at the almost-full state (29 of 30, PGR 4-12)
        if self.pcstkp as usize >= PCSTK_DEPTH - 1 {
            self.raise(ivt::SOVFI);
        }
        self.update_stack_flags();
        true
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn pc_pop(&mut self) -> u32 {
        let v = self.pcstk_top();
        if self.pcstkp > 0 {
            self.pcstkp = (self.pcstkp.min(PCSTK_DEPTH as u32)) - 1;
        }
        self.update_stack_flags();
        v
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn loop_push(&mut self, e: LoopEntry) {
        if self.lsp >= LOOP_DEPTH {
            self.pe[0].stky |= S::LSOV;
            self.raise(ivt::SOVFI);
            return;
        }
        self.loops[self.lsp] = e;
        self.lsp += 1;
        self.update_stack_flags();
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn loop_pop(&mut self) {
        if self.lsp > 0 {
            self.lsp -= 1;
        }
        self.update_stack_flags();
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn loop_top(&self) -> Option<LoopEntry> {
        self.lsp.checked_sub(1).map(|i| self.loops[i])
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Whether the kept words are those of a loop that rewrites itself (else of an IDLE).
    pub(crate) fn keeps_loop_words(&self) -> bool {
        matches!(
            self.prefetch.first(),
            Some(Prefetch {
                kind: PrefetchKind::Loop { .. },
                ..
            })
        )
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Keep `p`, unless a word fetched for the same instruction before an earlier store is kept.
    pub(crate) fn keep_loop_word(&mut self, p: Prefetch) {
        let same = |q: &Prefetch| q.addr == p.addr && q.kind == p.kind;
        if !self.prefetch.iter().any(same) {
            self.prefetch.push(p);
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    /// The word (and whether it is VISA) kept for the instruction at `pc` that executes as
    /// number `n` (`Core::insns`).
    pub(crate) fn loop_word(&self, n: u64, pc: u32) -> Option<(u64, bool)> {
        self.prefetch.iter().find_map(|p| match p.kind {
            PrefetchKind::Loop { at, visa } if at == n && p.addr == pc => Some((p.word, visa)),
            _ => None,
        })
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Push the status stack, applying MMASK to MODE1 (PGR 4-14, 4-40).
    pub fn sts_push(&mut self) {
        if self.ssp >= STS_DEPTH {
            self.pe[0].stky |= S::SSOV;
            self.raise(ivt::SOVFI);
        } else {
            self.sts[self.ssp] = [self.mode1, self.pe[0].astat, self.pe[1].astat];
            self.ssp += 1;
        }
        let new = self.mode1 & !self.mmask;
        self.set_mode1(new);
        self.update_stack_flags();
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn sts_pop(&mut self) {
        if self.ssp > 0 {
            self.ssp -= 1;
            let [m, ax, ay] = self.sts[self.ssp];
            self.set_mode1(m);
            // SF is not restored (PGR 3-31); it is derived from the bit FIFO anyway
            self.pe[0].astat = ax & !A::SF;
            self.pe[1].astat = ay & !A::SF;
        }
        self.update_stack_flags();
    }
    // TRLC-LINKS: REQ-SIM-002
    fn set_mode1(&mut self, v: u32) {
        let old = self.mode1;
        self.mode1 = v & M1::MASK;
        if old != self.mode1 {
            self.note_latent(Ureg::MODE1, old);
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Stack status bits in STKYx (PGR table A-7).
    pub fn update_stack_flags(&mut self) {
        let s = &mut self.pe[0].stky;
        let set = |s: &mut u32, b: u32, on: bool| {
            if on {
                *s |= b
            } else {
                *s &= !b
            }
        };
        set(s, S::PCFL, self.pcstkp as usize >= PCSTK_DEPTH);
        set(s, S::PCEM, self.pcstkp == 0);
        set(s, S::SSEM, self.ssp == 0);
        set(s, S::LSEM, self.lsp == 0);
    }

    // ---------------------------------------------------------------- interrupts

    // TRLC-LINKS: REQ-SIM-002
    /// Where interrupt `idx`'s latch bit is: (`true` = LIRPTL, bit), or `None` when the core
    /// has no such interrupt (a 2146x peripheral interrupt on a SHARC+ core). SHARC+: IRPTL bit
    /// = interrupt number (PRM table 4-46; LIRPTL removed).
    fn latch_bit(&self, idx: u8) -> Option<(bool, u8)> {
        if self.chip.is_plus() {
            ivt::plus_number(idx).map(|n| (false, n))
        } else {
            Some(ivt::latch_bit(idx))
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Latch interrupt `idx` (IVT position).
    pub fn raise(&mut self, idx: u8) {
        match self.latch_bit(idx) {
            Some((true, b)) => self.lirptl |= 1 << b,
            Some((false, b)) => self.irptl |= 1 << b,
            None => {}
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn latched(&self, idx: u8) -> bool {
        match self.latch_bit(idx) {
            Some((true, b)) => self.lirptl >> b & 1 != 0,
            Some((false, b)) => self.irptl >> b & 1 != 0,
            None => false,
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn clear_latch(&mut self, idx: u8) {
        match self.latch_bit(idx) {
            Some((true, b)) => self.lirptl &= !(1 << b),
            Some((false, b)) => self.irptl &= !(1 << b),
            None => {}
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    /// The interrupt is in service (its IMASKP / LIRPTL mask-pointer bit is set).
    pub fn in_service(&self, idx: u8) -> bool {
        match self.latch_bit(idx) {
            Some((true, b)) => self.lirptl >> (20 + b) & 1 != 0,
            Some((false, b)) => self.imaskp >> b & 1 != 0,
            None => false,
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn set_in_service(&mut self, idx: u8, on: bool) {
        let Some((l, b)) = self.latch_bit(idx) else {
            return;
        };
        let (reg, bit) = if l {
            (&mut self.lirptl, 20 + b)
        } else {
            (&mut self.imaskp, b)
        };
        if on {
            *reg |= 1 << bit;
        } else {
            *reg &= !(1 << bit);
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    /// Unmasked by IMASK / LIRPTL mask bits (effective values).
    fn unmasked(&self, idx: u8) -> bool {
        if idx <= ivt::RSTI {
            return true; // EMUI, RSTI non-maskable (PGR A-37)
        }
        match self.latch_bit(idx) {
            Some((true, b)) => self.eff(Ureg::LIRPTL, self.lirptl) >> (10 + b) & 1 != 0,
            Some((false, b)) => self.eff(Ureg::IMASK, self.imask) >> b & 1 != 0,
            None => false,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The interrupt indices in priority order (highest first): the 2146x IVT order, or the
    /// SHARC+ one (PRM table 4-46; reserved numbers are `ivt::NONE`).
    fn priority_order(&self) -> &'static [u8] {
        const ORDER_2146X: [u8; ivt::COUNT as usize] = {
            let mut a = [0u8; ivt::COUNT as usize];
            let mut k = 0;
            while k < a.len() {
                a[k] = k as u8;
                k += 1;
            }
            a
        };
        if self.chip.is_plus() {
            &ivt::PLUS_TABLE
        } else {
            &ORDER_2146X
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Whether latched interrupt `i` may be taken while `cur` (a priority rank) is in service.
    fn nesting_allows(&self, rank: usize, i: u8, cur: Option<usize>) -> bool {
        match cur {
            Some(c) if self.eff_mode1() & M1::NESTM != 0 => rank < c,
            Some(_) => i <= ivt::RSTI,
            None => true,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Whether latched interrupt `i` passes the masks (IMASK, IRPTEN; PGR 4-27, 4-41).
    fn enabled(&self, i: u8) -> bool {
        self.unmasked(i) && (i <= ivt::RSTI || self.eff_mode1() & M1::IRPTEN != 0)
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Static hardware description of the selected processor.
    #[inline]
    pub fn spec(&self) -> &'static sharc_chip::ChipSpec {
        self.chip.spec()
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The vector address of interrupt `idx`: four instructions per vector.
    pub fn vector(&self, idx: u8) -> u32 {
        let pos = if self.chip.is_plus() {
            ivt::plus_number(idx).unwrap_or(0)
        } else {
            idx
        };
        self.ivt_base() + 4 * pos as u32
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The highest-priority interrupt that the sequencer would respond to now (PGR 4-27,
    /// 4-41): latched, unmasked, globally enabled, and allowed by the nesting state.
    pub fn recognize(&self) -> Option<u8> {
        if self.irptl == 0 && self.lirptl & 0x3FF == 0 {
            return None;
        }
        if !self.chip.is_plus() {
            return self.recognize_2146x();
        }
        self.recognize_in_order()
    }

    // TRLC-LINKS: REQ-SIM-002
    /// [`Core::recognize`] for the 2146x IVT, where the priority rank is the IVT index: the
    /// same search over the latched interrupts only, from bit masks (this runs before every
    /// instruction while an interrupt is latched but not taken).
    fn recognize_2146x(&self) -> Option<u8> {
        // the 2146x position 7 is reserved (PGR table B-1)
        let mut latched = ivt::index_mask(self.irptl, self.lirptl) & !(1 << 7);
        let in_service = ivt::index_mask(self.imaskp, self.lirptl >> 20);
        let in_isr = (in_service != 0).then(|| in_service.trailing_zeros() as usize);
        while latched != 0 {
            let i = latched.trailing_zeros() as u8;
            latched &= latched - 1;
            let ok = self.boot || (self.enabled(i) && self.nesting_allows(i as usize, i, in_isr));
            if ok {
                return Some(i);
            }
        }
        None
    }

    // TRLC-LINKS: REQ-SIM-002
    /// [`Core::recognize`] by walking the priority order (any IVT).
    fn recognize_in_order(&self) -> Option<u8> {
        let order = self.priority_order();
        let in_isr = order
            .iter()
            .position(|&i| i != ivt::NONE && self.in_service(i));
        // the 2146x position 7 is reserved (PGR table B-1)
        let latched = |&(_, &i): &(usize, &u8)| i != ivt::NONE && i != 7 && self.latched(i);
        order
            .iter()
            .enumerate()
            .filter(latched)
            .find_map(|(rank, &i)| {
                let ok = self.boot || (self.enabled(i) && self.nesting_allows(rank, i, in_isr));
                ok.then_some(i)
            })
    }

    // TRLC-LINKS: REQ-SIM-002
    /// IVT base from [`sharc_chip::MemMap`]: internal RAM when `SYSCTL.IIVT`, else ROM
    /// (PGR 7-27, DS table 3, 2137x HWR 17-27). SHARC+: see `plus_ivt_base`.
    pub fn ivt_base(&self) -> u32 {
        let iivt = self.sysctl & SC::IIVT != 0;
        if self.chip.is_plus() {
            self.plus_ivt_base(iivt)
        } else if iivt {
            self.spec().mem.ivt_ram_pm
        } else {
            self.spec().mem.ivt_rom_pm
        }
    }

    // TRLC-LINKS: REQ-SIM-002, REQ-SIM-008
    /// SHARC+ IVT base (PRM table 4-47): with IIVT, whatever EIVT is, the start of L1 block 0,
    /// ISA 0x90000 (table 30-8 p. 30-12 printed "0x900000"; open question #sp-ivt); with EIVT
    /// alone L3, ISA 0x400000 (table 30-8 p. 30-11). With neither it is in the L2 boot ROM,
    /// which is not modelled: the L1 address is used.
    fn plus_ivt_base(&self, iivt: bool) -> u32 {
        if !iivt && self.sysctl & sysctl_plus::EIVT != 0 {
            0x40_0000
        } else {
            0x9_0000
        }
    }

    // ---------------------------------------------------------------- DAG

    // TRLC-LINKS: REQ-SIM-002
    /// Bit-reverse a 32-bit address (PGR 6-25).
    pub fn bitrev(v: u32) -> u32 {
        v.reverse_bits()
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Circular-buffer post-modify (PGR 6-23). Returns the new index and whether it wrapped.
    pub fn circ(i: u32, m: u32, buf: CircBuf) -> (u32, bool) {
        // the comparisons are on the unwrapped sum (PGR 6-23 equations)
        let n = i as i64 + m as i32 as i64;
        let (b, l) = (buf.b as i64, buf.l as i64);
        if (m as i32) >= 0 {
            if n >= b + l {
                ((n - l) as u32, true)
            } else {
                (n as u32, false)
            }
        } else if n < b {
            ((n + l) as u32, true)
        } else {
            (n as u32, false)
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Update index register `ix` by modifier `m`, circular per mode (PGR 6-23..6-31).
    /// `force_circ`: MODIFY instruction (circular whenever L != 0, independent of CBUFEN).
    pub fn dag_update(&mut self, ix: usize, m: u32, force_circ: bool) -> u32 {
        let l = self.dag.l[ix];
        self.dag_step(ix, DagStep { m, l, force_circ })
    }

    // TRLC-LINKS: REQ-SIM-002
    /// [`Self::dag_update`] with the buffer length given (SHARC+ byte-space scaling multiplies
    /// the modifier and Lx by the access size, PRM table 6-2).
    pub fn dag_step(&mut self, ix: usize, s: DagStep) -> u32 {
        let DagStep { m, l, force_circ } = s;
        let i = self.dag.i[ix];
        let b = self.dag.b[ix];
        // L = 0 is a linear buffer in either case (PGR 6-23: circular addressing needs a
        // nonzero length)
        let circ_on = l != 0 && (force_circ || self.eff_mode1() & M1::CBUFEN != 0);
        if !circ_on {
            return i.wrapping_add(m);
        }
        let (n, wrapped) = Core::circ(i, m, CircBuf { b, l });
        if wrapped {
            if ix == 7 {
                self.pe[0].stky |= S::CB7S;
                self.raise(ivt::CB7I);
            } else if ix == 15 {
                self.pe[0].stky |= S::CB15S;
                self.raise(ivt::CB15I);
            }
        }
        n
    }

    // ---------------------------------------------------------------- universal registers

    // TRLC-LINKS: REQ-SIM-002
    /// Read a universal register (`y` selects the PEy view of complementary registers when the
    /// caller already mapped the code; data registers: R = PEx file, S = PEy file).
    /// Whether core register `u` advances with time on its own (EMUCLK, EMUCLK2, the core
    /// timer count TCOUNT). The core's counterpart of a peripheral register that
    /// `SharcBus::iop_stable_until` reports unstable: a poll pass that reads one never repeats
    /// exactly (a wait with a timeout), so it is never skipped.
    pub fn counts_time(u: Ureg) -> bool {
        matches!(u, Ureg::EMUCLK | Ureg::EMUCLK2 | Ureg::TCOUNT)
    }

    // TRLC-LINKS: REQ-SIM-002
    pub fn ureg_read(&self, u: Ureg, side: &CoreSide, pc: u32) -> Uv {
        let n = u.index() as usize;
        match u.group() {
            0 => Uv::D40(self.pe[0].r[n]),
            5 => Uv::D40(self.pe[1].r[n]),
            1 => Uv::W32(self.dag.i[n]),
            2 => Uv::W32(self.dag.m[n]),
            3 => Uv::W32(self.dag.l[n]),
            4 => Uv::W32(self.dag.b[n]),
            _ => self.other_read(u, side, pc),
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// PX and its halves, or a 32-bit system register.
    fn other_read(&self, u: Ureg, side: &CoreSide, pc: u32) -> Uv {
        match u {
            Ureg::PX => Uv::Px(self.px),
            Ureg::PX1 => Uv::W32(self.px as u32),
            Ureg::PX2 => Uv::W32((self.px >> 32) as u32),
            _ => Uv::W32(self.sreg_read(u, side, pc)),
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Read a 32-bit system or sequencer register.
    pub fn sreg_read(&self, u: Ureg, side: &CoreSide, pc: u32) -> u32 {
        match u {
            Ureg::FADDR | Ureg::DADDR | Ureg::PC | Ureg::PCSTK | Ureg::PCSTKP => {
                self.pc_reg_read(u, pc)
            }
            Ureg::LADDR | Ureg::CURLCNTR | Ureg::LCNTR | Ureg::TPERIOD | Ureg::TCOUNT => {
                self.count_reg_read(u)
            }
            Ureg::EMUCLK
            | Ureg::EMUCLK2
            | Ureg::USTAT1
            | Ureg::USTAT2
            | Ureg::USTAT3
            | Ureg::USTAT4 => self.user_reg_read(u),
            Ureg::MODE1 | Ureg::MODE2 | Ureg::MMASK | Ureg::FLAGS => self.mode_reg_read(u, side),
            Ureg::ASTATX | Ureg::ASTATY | Ureg::STKYX | Ureg::STKYY => self.status_reg_read(u),
            Ureg::IRPTL | Ureg::IMASK | Ureg::IMASKP | Ureg::LIRPTL => self.irq_reg_read(u),
            _ => 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// FADDR/DADDR/PC (PGR A-9): fetch1, decode and execute stage addresses; linear-flow
    /// values relative to the executing instruction (ISA). The PC stack and its pointer.
    fn pc_reg_read(&self, u: Ureg, pc: u32) -> u32 {
        match u {
            Ureg::FADDR => pc.wrapping_add(4) & 0xFF_FFFF,
            Ureg::DADDR => pc.wrapping_add(2) & 0xFF_FFFF,
            Ureg::PC => pc & 0xFF_FFFF,
            Ureg::PCSTK => self.pcstk_top(),
            Ureg::PCSTKP => self.eff(Ureg::PCSTKP, self.pcstkp),
            _ => 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The loop registers and the core timer.
    fn count_reg_read(&self, u: Ureg) -> u32 {
        match u {
            Ureg::LADDR => self.loop_top().map_or(0xFFFF_FFFF, |l| l.laddr),
            Ureg::CURLCNTR => self.loop_top().map_or(0xFFFF_FFFF, |l| l.count),
            Ureg::LCNTR => self.lcntr,
            Ureg::TPERIOD => self.tperiod,
            Ureg::TCOUNT => self.tcount,
            _ => 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The emulation clock and the user status registers.
    fn user_reg_read(&self, u: Ureg) -> u32 {
        match u {
            Ureg::EMUCLK => self.emuclk as u32,
            Ureg::EMUCLK2 => (self.emuclk >> 32) as u32,
            Ureg::USTAT1 => self.ustat[0],
            Ureg::USTAT2 => self.ustat[1],
            Ureg::USTAT3 => self.ustat[2],
            Ureg::USTAT4 => self.ustat[3],
            _ => 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// MODE1, MODE2, MMASK and FLAGS.
    fn mode_reg_read(&self, u: Ureg, side: &CoreSide) -> u32 {
        match u {
            Ureg::MODE1 => self.mode1,
            Ureg::MODE2 => self.mode2,
            Ureg::MMASK => self.mmask,
            Ureg::FLAGS => self.flags_read(side),
            _ => 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// ASTAT and STKY of each PE.
    fn status_reg_read(&self, u: Ureg) -> u32 {
        match u {
            Ureg::ASTATX => self.pe[0].astat_read(),
            Ureg::ASTATY => self.pe[1].astat_read(),
            Ureg::STKYX => self.pe[0].stky,
            Ureg::STKYY => self.pe[1].stky,
            _ => 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The interrupt latch and mask registers; IMASKP has one cycle of read latency (PGR
    /// table A-11).
    fn irq_reg_read(&self, u: Ureg) -> u32 {
        match u {
            Ureg::IRPTL => self.irptl,
            Ureg::IMASK => self.imask,
            Ureg::IMASKP => self.eff(Ureg::IMASKP, self.imaskp),
            Ureg::LIRPTL => self.lirptl,
            _ => 0,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// FLAGS read: input pins show the pin level, outputs the output value (PGR table A-5).
    pub fn flags_read(&self, side: &CoreSide) -> u32 {
        let mut v = self.flags;
        for n in 0..16 {
            if self.flags >> (2 * n + 1) & 1 == 0 {
                let pin = side.irq.flag_in >> n & 1;
                v = (v & !(1 << (2 * n))) | (pin as u32) << (2 * n);
            }
        }
        v
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Write a universal register with its side effects. Returns false for read-only or
    /// unassigned registers.
    pub fn ureg_write(&mut self, rw: RegW, side: &mut CoreSide, bus: &mut dyn SharcBus) -> bool {
        let RegW { reg: u, val: v } = rw;
        let n = u.index() as usize;
        let w = v.to_w32();
        match u.group() {
            0 => self.pe[0].r[n] = v.to_d40(),
            5 => self.pe[1].r[n] = v.to_d40(),
            1 => {
                self.dag.i[n] = w;
                self.mark_dag(n, 0);
            }
            2 => {
                self.dag.m[n] = w;
                self.mark_dag(n, 1);
            }
            3 => {
                self.dag.l[n] = w;
                self.mark_dag(n, 2);
            }
            4 => {
                // a B write also loads I (PGR 6-24)
                self.dag.b[n] = w;
                self.dag.i[n] = w;
                self.mark_dag(n, 3);
                self.mark_dag(n, 0);
            }
            _ => return self.sreg_write(rw, side, bus),
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-002
    fn mark_dag(&mut self, n: usize, class: usize) {
        self.dag_written[0][class] |= 1 << n;
    }

    // TRLC-LINKS: REQ-SIM-002
    fn sreg_write(&mut self, rw: RegW, side: &mut CoreSide, bus: &mut dyn SharcBus) -> bool {
        let (u, w) = (rw.reg, rw.val.to_w32());
        match u {
            Ureg::PCSTK | Ureg::PCSTKP | Ureg::LADDR | Ureg::CURLCNTR | Ureg::LCNTR => {
                self.seq_reg_write(u, w)
            }
            Ureg::PX
            | Ureg::PX1
            | Ureg::PX2
            | Ureg::EMUCLK
            | Ureg::EMUCLK2
            | Ureg::TPERIOD
            | Ureg::TCOUNT
            | Ureg::USTAT1
            | Ureg::USTAT2
            | Ureg::USTAT3
            | Ureg::USTAT4 => self.data_reg_write(rw),
            Ureg::MODE1 | Ureg::MODE2 | Ureg::MMASK => self.mode_reg_write(u, w),
            Ureg::FLAGS => self.flags_write(w, side, bus),
            Ureg::ASTATX | Ureg::ASTATY | Ureg::STKYX | Ureg::STKYY => self.status_reg_write(u, w),
            Ureg::IRPTL | Ureg::IMASK | Ureg::IMASKP | Ureg::LIRPTL => self.irq_reg_write(u, w),
            // FADDR, DADDR, PC and unassigned registers
            _ => return false,
        }
        true
    }

    // TRLC-LINKS: REQ-SIM-002
    /// PX, the emulation clock, the core timer and the user status registers.
    fn data_reg_write(&mut self, rw: RegW) {
        match rw.reg {
            Ureg::PX | Ureg::PX1 | Ureg::PX2 => self.px_write(rw),
            u => self.user_reg_write(u, rw.val.to_w32()),
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// PX (from a 48-bit or 64-bit value) or one of its 32-bit halves.
    fn px_write(&mut self, rw: RegW) {
        let w = rw.val.to_w32();
        match rw.reg {
            Ureg::PX => self.px = rw.val.to_px(),
            Ureg::PX1 => self.px = (self.px & !0xFFFF_FFFF) | w as u64,
            _ => self.px = (self.px & 0xFFFF_FFFF) | (w as u64) << 32,
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The PC stack and its pointer, the loop registers.
    fn seq_reg_write(&mut self, u: Ureg, w: u32) {
        match u {
            Ureg::PCSTK => self.pcstk_write(w),
            Ureg::PCSTKP => self.pcstkp_write(w),
            _ => self.loop_reg_write(u, w),
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// PCSTK: no effect when the stack is empty (PGR 4-13).
    fn pcstk_write(&mut self, w: u32) {
        if self.pcstkp > 0 {
            let i = (self.pcstkp.min(PCSTK_DEPTH as u32) - 1) as usize;
            self.pcstk[i] = w & 0x3FF_FFFF;
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// PCSTKP: no effect when overflowed; one cycle of effect latency (PGR A-11).
    fn pcstkp_write(&mut self, w: u32) {
        if self.pcstkp != 31 {
            let old = self.pcstkp;
            self.pcstkp = (w & 31).min(31);
            self.note_latent(Ureg::PCSTKP, old);
            self.update_stack_flags();
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// LADDR and CURLCNTR of the top loop entry; LCNTR, discarded when the loop stack is full
    /// (PGR 4-70).
    fn loop_reg_write(&mut self, u: Ureg, w: u32) {
        let top = self.lsp.checked_sub(1);
        match (u, top) {
            (Ureg::LADDR, Some(i)) => self.loops[i].laddr = w,
            (Ureg::CURLCNTR, Some(i)) => self.loops[i].count = w,
            (Ureg::LCNTR, _) if self.lsp < LOOP_DEPTH => self.lcntr = w,
            _ => {}
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The emulation clock, the core timer and the user status registers.
    fn user_reg_write(&mut self, u: Ureg, w: u32) {
        match u {
            Ureg::EMUCLK => self.emuclk = (self.emuclk & !0xFFFF_FFFF) | w as u64,
            Ureg::EMUCLK2 => self.emuclk = (self.emuclk & 0xFFFF_FFFF) | (w as u64) << 32,
            Ureg::TPERIOD => self.tperiod = w,
            Ureg::TCOUNT => {
                // explicit write wins over reload and decrement (PGR 5-2)
                self.tcount = w;
                self.timer_reload = false;
            }
            _ => self.ustat_write(u, w),
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// USTAT1-4.
    fn ustat_write(&mut self, u: Ureg, w: u32) {
        let k = match u {
            Ureg::USTAT1 => 0,
            Ureg::USTAT2 => 1,
            Ureg::USTAT3 => 2,
            _ => 3,
        };
        self.ustat[k] = w;
    }

    // TRLC-LINKS: REQ-SIM-002
    /// MODE1, MODE2 (writable bits) and MMASK, with effect latency.
    fn mode_reg_write(&mut self, u: Ureg, w: u32) {
        match u {
            Ureg::MODE1 => self.set_mode1(w),
            Ureg::MODE2 => {
                let old = self.mode2;
                let m = M2::WRITABLE | if self.chip.is_plus() { M2::SLOWLOOP } else { 0 };
                self.mode2 = (self.mode2 & !m) | (w & m);
                self.note_latent(Ureg::MODE2, old);
            }
            _ => {
                let old = self.mmask;
                self.mmask = w & M1::MASK;
                self.note_latent(Ureg::MMASK, old);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// ASTAT (not SF) and STKY (writable bits) of a PE, with effect latency.
    fn status_reg_write(&mut self, u: Ureg, w: u32) {
        let pe = matches!(u, Ureg::ASTATY | Ureg::STKYY) as usize;
        if matches!(u, Ureg::ASTATX | Ureg::ASTATY) {
            let old = self.pe[pe].astat_read();
            self.pe[pe].astat = w & A::MASK & !A::SF;
            self.note_latent(u, old);
            return;
        }
        let old = self.pe[pe].stky;
        self.pe[pe].stky = (old & !S::WRITABLE) | (w & S::WRITABLE);
        if pe == 0 {
            // SSOV and LSOV are sticky status but not writable bits in the figure; keep
            self.update_stack_flags();
        }
        self.note_latent(u, old);
    }

    // TRLC-LINKS: REQ-SIM-002
    /// IRPTL (RSTI and EMUI read-only, PGR A-37), IMASK (RSTI, EMUI always set), IMASKP and
    /// LIRPTL, with effect latency.
    fn irq_reg_write(&mut self, u: Ureg, w: u32) {
        let v = match u {
            Ureg::IRPTL => (w & !3) | (self.irptl & 3),
            Ureg::IMASK => (w & !3) | 3,
            Ureg::IMASKP => w,
            _ => w & 0x3FFF_FFFF,
        };
        let reg = match u {
            Ureg::IRPTL => &mut self.irptl,
            Ureg::IMASK => &mut self.imask,
            Ureg::IMASKP => &mut self.imaskp,
            _ => &mut self.lirptl,
        };
        let old = std::mem::replace(reg, v);
        self.note_latent(u, old);
    }

    // TRLC-LINKS: REQ-SIM-002
    /// FLAGS write: report output changes to the chip (PGR 4-90, table A-5).
    fn flags_write(&mut self, w: u32, side: &mut CoreSide, bus: &mut dyn SharcBus) {
        let old = self.flags;
        self.flags = w;
        self.note_latent(Ureg::FLAGS, old);
        for n in 0..16u8 {
            let dir_o = old >> (2 * n + 1) & 1 != 0;
            let dir_n = w >> (2 * n + 1) & 1 != 0;
            let val_o = old >> (2 * n) & 1 != 0;
            let val_n = w >> (2 * n) & 1 != 0;
            if dir_n && (!dir_o || val_o != val_n) {
                bus.flag_out(n, Some(val_n), side);
            } else if dir_o && !dir_n {
                bus.flag_out(n, None, side);
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Reset (PGR table A-18): registers to their reset values; memory is kept.
    pub fn reset(&mut self) {
        let (iop, chip) = (self.iop_core, self.chip);
        *self = Core::default();
        self.iop_core = iop;
        self.chip = chip;
        self.update_stack_flags();
    }
}

/// What a memory transfer moves: register class and direction resolved for one PE.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Xfer {
    pub addr: u32,
    pub w: Width,
}

// TRLC-LINKS: REQ-SIM-002
/// An internal memory write; only a write that changes memory counts (poll detection: a loop
/// that stores the same values every pass, such as a call's stack pushes, repeats).
fn internal_write(wr: MemWrite, side: &mut CoreSide) -> Result<(), MemErr> {
    let MemWrite { addr, w, v } = wr;
    let before = side.mem.read(addr, w).ok();
    side.mem.write(addr, w, v).map_err(MemErr::Fault)?;
    if before.is_none() || side.mem.read(addr, w).ok() != before {
        side.mem_writes += 1;
    }
    Ok(())
}

/// A circular buffer: base `b`, length `l`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CircBuf {
    pub b: u32,
    pub l: u32,
}

/// A register write: `reg` takes `val`.
#[derive(Clone, Copy, Debug)]
pub struct RegW {
    pub reg: Ureg,
    pub val: Uv,
}

/// Memory access result for the core.
#[derive(Debug)]
pub enum MemErr {
    /// Unmapped/ROM/reserved internal address.
    Fault(mem::Fault),
    /// The IOP access must be retried later (buffer hang).
    Stall,
}

// TRLC-LINKS: REQ-SIM-002
/// "The LW mnemonic is not applicable to external memory" (ADSP-214xx HWR 4-170): a long word
/// access there faults on classic SHARC parts. The SHARC+ manuals state no such restriction.
fn check_ext_width(addr: u32, w: Width, side: &CoreSide) -> Result<(), MemErr> {
    if w == Width::W64 && !side.mem.chip.spec().mem.ext_lw_allowed {
        return Err(MemErr::Fault(mem::Fault {
            addr,
            region: mem::Region::ExternalLongWord,
        }));
    }
    Ok(())
}

impl Core {
    // TRLC-LINKS: REQ-SIM-002
    /// Choose the access width for a transfer of register `u` at `addr` (PGR 2-11, 6-4, 7-44).
    pub fn width_for(&self, u: Option<Ureg>, addr: u32, lw: bool) -> Width {
        match mem::space(addr) {
            Space::Lw => Width::W64,
            Space::Nw => self.nw_width(u, addr, lw),
            Space::Sw => Width::W16,
            Space::Iop => Width::W32,
            Space::Ext => {
                if lw {
                    Width::W64
                } else {
                    Width::W32
                }
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The width of a normal-word transfer: forced long word, PX (48-bit, PGR 2-11), a data
    /// register in a block with IMDW (48-bit), else 32-bit.
    fn nw_width(&self, u: Option<Ureg>, addr: u32, lw: bool) -> Width {
        if lw {
            Width::W64
        } else if u == Some(Ureg::PX) {
            // PX transfers on normal-word addresses are 48-bit (PGR 2-11)
            Width::W48
        } else if u.is_some_and(|r| r.is_dreg() || r.is_cdreg()) && self.imdw(addr) {
            Width::W48
        } else {
            Width::W32
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// SYSCTL.IMDWx for the block of a normal-word address (PGR A-45, PRM table 30-8). Both
    /// maps place block `b` in the 0x20000 normal words from 0x80000 + 0x20000*b: the
    /// ADSP-2156x L1 blocks start at 0x90000, 0xB0000, 0xC0000 and 0xE0000 (DS-2156x table 2).
    pub fn imdw(&self, addr: u32) -> bool {
        let b = ((addr - 0x8_0000) >> 17) & 3;
        self.eff(SYSCTL_LAT, self.sysctl) & (SC::IMDW0 << b) != 0
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Raw memory read through the core's view (internal, core IOP, peripheral IOP, external).
    pub fn mem_read(
        &mut self,
        x: Xfer,
        side: &mut CoreSide,
        bus: &mut dyn SharcBus,
    ) -> Result<u64, MemErr> {
        let Xfer { addr, w } = x;
        match mem::space(addr) {
            Space::Iop => {
                self.check_iop_access();
                self.iop_read(addr, side, bus)
            }
            Space::Ext => {
                check_ext_width(addr, w, side)?;
                side.ext_accesses += 1;
                let at = side.now() + side.ext_ps;
                let k = ExtAccess::Read;
                Ok(side.ext_load(ExtTiming { addr, k, w, at }, bus))
            }
            _ => {
                if bus.block_conflict(addr, side.now()) {
                    side.blk_conflicts += 1;
                }
                side.mem.read(addr, w).map_err(MemErr::Fault)
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Illegal IOP access detection (PGR 7-28): with MODE2.IIRAE an IOP access sets
    /// STKY.IIRA and raises the illegal access interrupt.
    fn check_iop_access(&mut self) {
        if self.eff_mode2() & M2::IIRAE != 0 {
            self.pe[0].stky |= S::IIRA;
            self.raise(ivt::IICDI);
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A core register (from 0x30000) or peripheral register read; a stall when the
    /// peripheral would hang the core.
    fn iop_read(
        &mut self,
        addr: u32,
        side: &mut CoreSide,
        bus: &mut dyn SharcBus,
    ) -> Result<u64, MemErr> {
        if addr >= 0x3_0000 {
            return Ok(self.core_iop_read(addr) as u64);
        }
        if bus.iop_stall(addr, false) {
            return Err(MemErr::Stall);
        }
        side.iop_reads += 1;
        side.last_iop_read = addr;
        Ok(bus.iop_read(addr, side) as u64)
    }

    // TRLC-LINKS: REQ-SIM-002
    pub fn mem_write(
        &mut self,
        wr: MemWrite,
        side: &mut CoreSide,
        bus: &mut dyn SharcBus,
    ) -> Result<(), MemErr> {
        let MemWrite { addr, w, v } = wr;
        match mem::space(addr) {
            Space::Iop => {
                side.mem_writes += 1;
                self.check_iop_access();
                self.iop_write(wr, side, bus)
            }
            Space::Ext => {
                check_ext_width(addr, w, side)?;
                side.mem_writes += 1;
                let at = side.now() + side.ext_ps;
                let k = ExtAccess::Write;
                side.ext_store(ExtTiming { addr, k, w, at }, v, bus);
                Ok(())
            }
            _ => {
                if bus.block_conflict(addr, side.now()) {
                    side.blk_conflicts += 1;
                }
                internal_write(wr, side)
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A core register (from 0x30000) or peripheral register write; a stall when the
    /// peripheral would hang the core.
    fn iop_write(
        &mut self,
        wr: MemWrite,
        side: &mut CoreSide,
        bus: &mut dyn SharcBus,
    ) -> Result<(), MemErr> {
        let (addr, v) = (wr.addr, wr.v as u32);
        if addr >= 0x3_0000 {
            self.core_iop_write(addr, v, side);
            return Ok(());
        }
        if bus.iop_stall(addr, true) {
            return Err(MemErr::Stall);
        }
        side.iop_writes += 1;
        bus.iop_write(addr, v, side);
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Core IOP registers (PGR table A-19).
    pub fn core_iop_read(&self, addr: u32) -> u32 {
        match addr {
            0x3_0024 => self.sysctl,
            0x3_0025 => self.brkctl,
            // REVPID: processor ID and silicon revision are not published per part (HWR 24-31);
            // reads 0 (open question #revpid)
            0x3_0026 => 0,
            0x3_0020..=0x3_00BF => self.iop_core[(addr - 0x3_0020) as usize],
            _ => 0,
        }
    }
    // TRLC-LINKS: REQ-SIM-002
    /// SYSCTL takes `v`, with one instruction of effect latency on the data width bits (PGR
    /// A-45, PRM 6-21).
    pub(crate) fn set_sysctl(&mut self, v: u32, side: &mut CoreSide) {
        let old = std::mem::replace(&mut self.sysctl, v);
        side.sysctl = v;
        self.note_latent(SYSCTL_LAT, old);
    }
    // TRLC-LINKS: REQ-SIM-002
    pub fn core_iop_write(&mut self, addr: u32, v: u32, side: &mut CoreSide) {
        match addr {
            0x3_0024 => {
                self.set_sysctl(v, side);
                if v & SC::SRST != 0 {
                    side.report("SYSCTL.SRST software reset requested".into());
                }
            }
            0x3_0025 => self.brkctl = v,
            0x3_0026 => {}
            0x3_0020..=0x3_00BF => self.iop_core[(addr - 0x3_0020) as usize] = v,
            _ => side.report(format!("core IOP write {addr:#x} unassigned")),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-002
    /// The mode bits that the interrupt recognition reads: none, each alone, both.
    const RECOGNIZE_MODES: [u32; 4] = [0, M1::IRPTEN, M1::NESTM, M1::IRPTEN | M1::NESTM];

    // TRLC-LINKS: REQ-SIM-002
    /// The register limits of the recognition: every combination of the latch, mask and
    /// in-service registers with no bit and with all bits set, in every mode.
    fn recognize_register_limits() -> impl Iterator<Item = Core> {
        (0..128usize).map(|k| {
            let limit = |bit: usize| if k >> bit & 1 != 0 { u32::MAX } else { 0 };
            Core {
                irptl: limit(0),
                lirptl: limit(1),
                imask: limit(2),
                imaskp: limit(3),
                boot: k >> 4 & 1 != 0,
                mode1: RECOGNIZE_MODES[k >> 5],
                ..Core::default()
            }
        })
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Each latch bit alone, unmasked, with no interrupt and with every interrupt in service.
    fn recognize_single_latches() -> impl Iterator<Item = Core> {
        (0..256u32).map(|k| {
            let bit = 1 << (k & 31);
            let lirptl = k & 32 != 0;
            Core {
                irptl: if lirptl { 0 } else { bit },
                lirptl: if lirptl { bit } else { 0 } | 0x3FF << 10,
                imask: u32::MAX,
                imaskp: if k & 64 != 0 { u32::MAX } else { 0 },
                mode1: RECOGNIZE_MODES[if k & 128 != 0 { 3 } else { 1 }],
                ..Core::default()
            }
        })
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A delayed write of each register with an effect latency, on both sides of the latency's
    /// limit, from no bit and from all bits set to the opposite, in every mode.
    fn recognize_latency_limits() -> impl Iterator<Item = Core> {
        (0..48usize).map(|k| {
            let old = if k & 1 != 0 { u32::MAX } else { 0 };
            let reg = [Ureg::IMASK, Ureg::MODE1, Ureg::LIRPTL][k / 16];
            let mut c = Core {
                irptl: u32::MAX,
                lirptl: !old,
                imask: !old,
                mode1: RECOGNIZE_MODES[k >> 2 & 3],
                insns: 100,
                ..Core::default()
            };
            let at = 99 + (k as u64 >> 1 & 1);
            c.latent.push(Latent { reg, old, at });
            c
        })
    }

    // TRLC-LINKS: REQ-SIM-002
    /// A random state with few bits set, as in a running program.
    fn recognize_random_state(next: &mut impl FnMut() -> u64) -> Core {
        let mut c = Core::default();
        let mut sparse = |n: u32| (next() & next() & next()) as u32 & n;
        c.irptl = sparse(u32::MAX);
        c.lirptl = sparse(u32::MAX);
        c.imask = sparse(u32::MAX) | sparse(u32::MAX);
        c.imaskp = sparse(u32::MAX);
        c.mode1 = sparse(M1::IRPTEN | M1::NESTM) | (next() as u32 & M1::IRPTEN);
        c.boot = next().is_multiple_of(16);
        c.insns = 100;
        if next().is_multiple_of(4) {
            let reg = [Ureg::IMASK, Ureg::MODE1, Ureg::LIRPTL][(next() % 3) as usize];
            c.latent.push(Latent {
                reg,
                old: next() as u32,
                at: 99 + next() % 2,
            });
        }
        c
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Check the mask search against the walk of the priority order; whether one was taken.
    fn check_recognize(c: &Core) -> bool {
        let r = c.recognize();
        assert_eq!(r, c.recognize_in_order(), "{:?}", (c.irptl, c.lirptl));
        r.is_some()
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The 2146x mask search picks the same interrupt as the walk of the priority order at the
    /// limits of the latch, mask, in-service, mode and effect-latency states.
    #[test]
    fn recognize_masks_match_the_priority_walk_at_the_limits() {
        let edges = recognize_register_limits()
            .chain(recognize_single_latches())
            .chain(recognize_latency_limits());
        let taken = edges.filter(check_recognize).count();
        assert!(taken > 0 && taken < 128 + 256 + 48, "{taken}");
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The same for random states: 200000 of them, and 2000 under Miri, which is about 100 times
    /// slower and looks for undefined behaviour, not for wrong values. The limits are not left to
    /// chance: the test above always checks all of them.
    #[test]
    fn recognize_masks_match_the_priority_walk() {
        const CASES: usize = if cfg!(miri) { 2_000 } else { 200_000 };
        let mut x = 0x9E37_79B9_7F4A_7C15u64;
        let mut next = move || {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            x
        };
        let taken = (0..CASES)
            .filter(|_| check_recognize(&recognize_random_state(&mut next)))
            .count();
        assert!(taken > CASES / 20, "{taken}");
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn circular_buffer_equations() {
        // PGR fig. 6-6: B=0, L=11, M=4 visits 0,4,8,1,5,9,2,6,10,3,7,0
        let mut i = 0u32;
        let mut seq = vec![];
        for _ in 0..12 {
            seq.push(i);
            i = Core::circ(i, 4, CircBuf { b: 0, l: 11 }).0;
        }
        assert_eq!(seq, [0, 4, 8, 1, 5, 9, 2, 6, 10, 3, 7, 0]);
        // negative modifier (fig. 6-7): M = -4 from 0
        let mut i = 0u32;
        let mut seq = vec![];
        for _ in 0..4 {
            seq.push(i);
            i = Core::circ(i, (-4i32) as u32, CircBuf { b: 0, l: 11 }).0;
        }
        assert_eq!(seq, [0, 7, 3, 10]);
        // PGR 6-13: I1 = MODIFY(I0, 2) with B0=0x40000 L0=0x10000 I0=0x4FFFF -> 0x40001
        assert_eq!(
            Core::circ(
                0x4_FFFF,
                2,
                CircBuf {
                    b: 0x4_0000,
                    l: 0x1_0000
                }
            )
            .0,
            0x4_0001
        );
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn bitrev_example() {
        // PGR listing 6-7: I0 = 0x83000 outputs DM(0xC1000)
        assert_eq!(Core::bitrev(0x8_3000), 0xC_1000);
    }

    // TRLC-LINKS: REQ-SIM-002
    #[test]
    fn px_alignment() {
        // PGR fig. 2-2: R3 = PX takes PX bits 63-24
        assert_eq!(Uv::Px(0x5555_5555_9A00_0000).to_d40(), 0x55_5555_559A);
        assert_eq!(Uv::D40(0x55_5555_559A).to_px(), 0x5555_5555_9A00_0000);
        assert_eq!(Uv::W32(7).to_px(), 0x7_0000_0007);
    }
}
