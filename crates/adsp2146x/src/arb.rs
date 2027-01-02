// ENGMODEL-OWNER-UNIT: FU-ADSP2146X
//! DMA bus arbitration and occupancy (HWR 3-37..3-43, 3-49, table 3-29, 3-30, 3-32; PGR 7-20).
//!
//! The model is transaction level. Data still moves when the peripheral asks for it, but every
//! word gets a slot on the bus it uses, granted in priority order, and the slot's end time is
//! what the peripheral sees as "the word is there":
//!
//! - IOD0, the peripheral DMA bus (stage 2, table 3-29): groups A (SPORT1/0) ... N (ACC out).
//!   Fixed priority by group letter, or rotating with SYSCTL.DCPR (bit 7, PGR A-46; HWR 3-38).
//!   Within a group the fixed stage-1 order of table 3-29 applies (the rotating MLB and link
//!   port groups are kept fixed: open question 50).
//!   Costs (HWR 3-49): a write 1 PCLK, an isolated read 3 PCLK, a back-to-back read 2 PCLK.
//! - IOD1, the external port DMA bus: EP DMA channel 0/1, fixed (DMAPR = 10) or rotating
//!   (DMAPR = 11, the default). 1 PCLK per word for writes and reads (HWR 3-49).
//! - The external port bus (stage 3, table 3-30): SPORT DMA (over SPEP), EP DMA and the core,
//!   ordered by EPCTL.EPBR. A word costs the AMI/DDR2 time of its bank.
//! - A TCB load is atomic: it reserves its bus for the table 3-32 core cycles (HWR 3-37).
//! - Block conflicts (PGR 7-20): IO0 wins over IO1 (the EP DMA access moves one PCLK), and IO
//!   wins over the core: [`Adsp2146x::core_block_conflict`] tells the core model that a DMA
//!   access holds the block in that core cycle. A core instruction then takes "two or three"
//!   cycles: here one more for each of its data accesses that meets a DMA word.
//! - The accelerators (groups M and N, the lowest) compute a job at once; its words get their
//!   places in time afterwards ([`Work`]). They wait for every other group: an upper bound, see
//!   [`Adsp2146x::set_accelerator_waits`].
//!
//! Every grant is kept as a reserved interval. A request takes the first gap at or after its
//! request time that no request of equal or higher priority holds. A lower priority transfer
//! that was granted first is not moved afterwards (its data was already delivered); the higher
//! priority request is simply placed over it. Freezing (FRZDMA/FRZCR/FRZSP)
//! is not modelled (open question 50).

use crate::{Adsp2146x, CoreLink};
use sim_core::Ps;

/// A DMA requester: stage-2 group (table 3-29 letter, A = 0 ... N = 13) and stage-1 index.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct Req {
    pub grp: u8,
    pub sub: u8,
}

/// Group indices of table 3-29, plus EP DMA and the core on the external port.
pub mod grp {
    pub const A: u8 = 0; // SPORT1/0
    pub const B: u8 = 1; // SPORT3/2
    pub const C: u8 = 2; // SPORT5/4
    pub const D: u8 = 3; // IDP
    pub const E: u8 = 4; // SPI
    pub const F: u8 = 5; // MLB (not on the 21469)
    pub const G: u8 = 6; // SPIB
    pub const H: u8 = 7; // MTM write
    pub const I: u8 = 8; // MTM read
    pub const J: u8 = 9; // UART0
    pub const K: u8 = 10; // link ports
    pub const L: u8 = 11; // SPORT7/6
    pub const M: u8 = 12; // ACC in
    pub const N: u8 = 13; // ACC out
    pub const EP0: u8 = 14;
    pub const EP1: u8 = 15;
    pub const CORE: u8 = 16;
    pub const COUNT: usize = 17;
}

impl Req {
    // TRLC-LINKS: REQ-SIM-011
    pub const fn new(grp: u8, sub: u8) -> Self {
        Req { grp, sub }
    }
    // TRLC-LINKS: REQ-SIM-011
    /// SPORTn channel c (0 = A, 1 = B): odd SPORT first, A before B (table 3-29).
    pub fn sport(n: usize, c: usize) -> Self {
        let g = [grp::A, grp::B, grp::C, grp::L][n / 2];
        Req::new(g, (if n % 2 == 1 { 0 } else { 2 }) + c as u8)
    }
    // TRLC-LINKS: REQ-SIM-011
    fn iod0(self) -> bool {
        self.grp <= grp::N
    }
}

/// Occupancy statistics of one bus or requester.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct BusStats {
    /// granted transfers (a TCB load counts once)
    pub grants: u64,
    /// time the bus was held
    pub busy_ps: u128,
    /// summed time from request to grant
    pub wait_ps: u128,
    /// longest time from request to grant
    pub max_wait_ps: Ps,
}

impl BusStats {
    // TRLC-LINKS: REQ-SIM-011
    fn add(&mut self, wait: Ps, cost: Ps) {
        self.grants += 1;
        self.busy_ps += cost as u128;
        self.wait_ps += wait as u128;
        self.max_wait_ps = self.max_wait_ps.max(wait);
    }
}

/// DMA arbitration statistics, see [`Adsp2146x::dma_stats`].
#[derive(Clone, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub struct DmaStats {
    pub iod0: BusStats,
    pub iod1: BusStats,
    pub ext: BusStats,
    /// per requester group, indexed by [`grp`]
    pub group: [BusStats; grp::COUNT],
    /// SPORT transmit words not delivered by the bus in time (underflow)
    pub sport_tx_late: u64,
    /// SPORT receive words that found the FIFO full of words not yet written (overflow)
    pub sport_rx_late: u64,
    /// core cycles lost to IO block conflicts reported through `core_block_conflict`
    pub core_block_stalls: u64,
    /// those of them that met a word of an accelerator
    pub core_accelerator_stalls: u64,
    /// time that the accelerators waited for other peripheral DMA
    pub accelerator_wait_ps: u128,
}

#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct Bus {
    /// granted transfers not yet over, by start time: (start, end, rank)
    res: std::collections::VecDeque<(Ps, Ps, u32)>,
    /// the longest of them so far
    longest: Ps,
    last_read_end: Ps,
    /// rotating priority: the group served last
    last: Option<u8>,
}

#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct Arb {
    iod0: Bus,
    iod1: Bus,
    ext: Bus,
    /// recent IO accesses per internal block: (start, end, from IOD0)
    blk: [[(Ps, Ps, bool); 8]; 4],
    blk_i: [usize; 4],
    /// addresses read through `mem_rd32` while an accelerator computes a job
    reads: Option<Vec<u32>>,
    /// the words of the accelerator's job that hold an internal block
    words: std::collections::VecDeque<JobWord>,
    /// time that IOD0 was held by the groups that go before the accelerators
    others: Ps,
    /// `others` up to which the running job has waited
    waited: Ps,
    /// end of the last of those transfers
    others_until: Ps,
    /// neither the accelerators nor the core wait for each other's DMA words
    no_waits: bool,
    pub stats: DmaStats,
}

/// Place of the accelerators' words within their groups, which have no other: marks them in a rank.
const JOB: u8 = 0xFF;

/// Core cycles that one word can cost: it holds its block for one PCLK (PGR 7-21).
const JOB_WORD_CYCLES: u8 = 2;

/// A word of an accelerator's job in internal memory. All take the same time, so the words that start
/// first end first.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(feature = "snapshot", derive(serde::Serialize, serde::Deserialize))]
struct JobWord {
    start: Ps,
    end: Ps,
    block: usize,
    /// core cycles that it has cost
    cost: u8,
}

/// How long an accelerator's job takes (PCLK), and which of the words it reads come in one burst at
/// its start: (words, PCLK).
#[derive(Clone, Copy)]
pub(crate) struct Work {
    pub cycles: u64,
    pub burst: (usize, u64),
}

impl Arb {
    // TRLC-LINKS: REQ-SIM-011
    pub(crate) fn note_read(&mut self, addr: u32) {
        if let Some(r) = &mut self.reads {
            r.push(addr);
        }
    }
}

// TRLC-LINKS: REQ-SIM-011
/// Internal memory block of an address in long, normal, or short word space (DS table 3).
pub fn mem_block(a: u32) -> Option<usize> {
    match a {
        0x4_0000..=0x7_FFFF => Some(((a - 0x4_0000) >> 16) as usize),
        0x8_0000..=0xF_FFFF => Some(((a - 0x8_0000) >> 17) as usize),
        0x10_0000..=0x1F_FFFF => Some(((a - 0x10_0000) >> 18) as usize),
        _ => None,
    }
}

impl Bus {
    // TRLC-LINKS: REQ-SIM-011
    /// Grants `cost` at the earliest time >= `at` that no transfer of equal or higher priority
    /// (rank <= `rank`) holds. Transfers of lower priority are preempted: they keep their
    /// recorded slot (their data has moved) and the new transfer is placed over them.
    fn grant(&mut self, now: Ps, (at, cost): (Ps, Ps), rank: u32) -> Ps {
        while self.res.front().is_some_and(|f| f.1 <= now && f.0 <= now) {
            self.res.pop_front();
        }
        self.longest = self.longest.max(cost);
        // sorted by start, t only grows: one pass finds the first fitting gap, from the first
        // transfer on that may last until `at`
        let mut t = at;
        let near = self
            .res
            .partition_point(|x| x.0.saturating_add(self.longest) <= at);
        for &(s, e, r) in self.res.range(near..) {
            if r <= rank && s < t + cost && t < e {
                t = e;
            }
        }
        let i = self.res.partition_point(|x| x.0 <= t);
        self.res.insert(i, (t, t + cost, rank));
        t
    }
}

// TRLC-LINKS: REQ-SIM-011
/// Stage 3 order key of requester `class` (0 SPORT, 1 EP DMA, 2 core) per EPBR, `last` the
/// class served last (rotating orders).
fn ext_key(epbr: u32, class: u8, last: Option<u8>) -> u32 {
    let rank = Adsp2146x::rank;
    match epbr {
        0 => class as u32,
        1 => [1, 0, 2][class as usize],
        2 if class == 2 => 0,
        2 => 1 + (rank((2, last.filter(|&l| l < 2)), (class, 0), true) >> 8),
        _ => rank((3, last), (class, 0), true) >> 8,
    }
}

// TRLC-LINKS: REQ-SIM-011
/// Order below the stage 3 key: SPEP stage 2 among the SPORT groups (DCPR) and the EP
/// channel order.
fn ext_sub(class: u8, req: Req) -> u32 {
    match class {
        0 => {
            (match req.grp {
                grp::A => 0,
                grp::B => 1,
                grp::C => 2,
                _ => 3,
            }) << 2
                | req.sub as u32
        }
        1 => (req.grp - grp::EP0) as u32,
        _ => 0,
    }
}

/// External accesses one core instruction can make (see `max_core_ext_stall_ps`).
pub const CORE_EXT_ACCESSES: u64 = 5;

impl Adsp2146x {
    // TRLC-LINKS: REQ-SIM-011
    pub(crate) fn arb_reset(&mut self) {
        let stats = std::mem::take(&mut self.arb.stats);
        self.arb = Arb {
            stats,
            no_waits: self.arb.no_waits,
            ..Default::default()
        };
    }

    // TRLC-LINKS: REQ-SIM-011
    /// Whether the FIR, IIR and FFT accelerators wait for other peripheral DMA, and the core for
    /// their words (default: yes). The wait of an accelerator is an upper bound: the whole time that
    /// other groups hold IOD0 during its job, although it could go on with what it has fetched. Off:
    /// a job takes the time of its formula, and costs the core nothing.
    pub fn set_accelerator_waits(&mut self, on: bool) {
        self.arb.no_waits = !on;
    }

    // TRLC-LINKS: REQ-SIM-011
    /// DMA arbitration statistics since the last [`Adsp2146x::dma_stats_clear`].
    pub fn dma_stats(&self) -> &DmaStats {
        &self.arb.stats
    }

    // TRLC-LINKS: REQ-SIM-011
    pub fn dma_stats_clear(&mut self) {
        self.arb.stats = DmaStats::default();
    }

    // TRLC-LINKS: REQ-SIM-011
    fn rank((n, last): (usize, Option<u8>), (g, sub): (u8, u8), rotating: bool) -> u32 {
        let gi = if rotating {
            // the group served last goes to the end of the order
            let l = last.map_or(n - 1, |l| l as usize);
            (g as usize + n - l - 1) % n
        } else {
            g as usize
        };
        (gi as u32) << 8 | sub as u32
    }

    // TRLC-LINKS: REQ-SIM-011
    fn blk_note(&mut self, addr: u32, (start, end): (Ps, Ps), io0: bool) {
        if let Some(b) = mem_block(addr) {
            let i = self.arb.blk_i[b];
            self.arb.blk[b][i] = (start, end, io0);
            self.arb.blk_i[b] = (i + 1) % 8;
        }
    }

    // TRLC-LINKS: REQ-SIM-011
    fn blk_busy(&self, addr: u32, (from, to): (Ps, Ps), io0_only: bool) -> bool {
        let Some(b) = mem_block(addr) else {
            return false;
        };
        let overlaps = |s: Ps, e: Ps| e > s && s < to && from < e;
        self.arb.blk[b]
            .iter()
            .any(|&(s, e, io0)| overlaps(s, e) && (io0 || !io0_only))
    }

    // TRLC-LINKS: REQ-SIM-011
    /// One peripheral DMA transfer of `req` touching internal or external `addr` at `at`.
    /// `cost` overrides the bus time (TCB loads); returns the time the transfer completes.
    pub(crate) fn arb_xfer(
        &mut self,
        (req, addr, write): (Req, u32, bool),
        (at, cost): (Ps, Option<Ps>),
        link: &mut dyn CoreLink,
    ) -> Ps {
        let external = addr >= 0x20_0000;
        if external {
            return self.arb_ext(req, (addr, crate::ep::ExtKind::Dma), (at, cost));
        }
        if req.iod0() {
            let rot = link.sysctl() >> 7 & 1 != 0;
            self.arb_iod0((req, addr, write), (at, cost), rot)
        } else {
            self.arb_iod1((req, addr), (at, cost))
        }
    }

    // TRLC-LINKS: REQ-SIM-011
    /// IOD0: the peripheral DMA groups (fixed or rotating per SYSCTL, HWR 3-41).
    fn arb_iod0(
        &mut self,
        (req, addr, write): (Req, u32, bool),
        (at, cost): (Ps, Option<Ps>),
        rot: bool,
    ) -> Ps {
        let p1 = self.pclk_ps(1);
        let rank = Self::rank((14, self.arb.iod0.last), (req.grp, req.sub), rot);
        // back-to-back read 2 PCLK, isolated read 3 PCLK (HWR 3-49)
        let b2b = self.arb.iod0.last_read_end >= at;
        let read_cost = if b2b { 2 * p1 } else { 3 * p1 };
        let c = cost.unwrap_or(if write { p1 } else { read_cost });
        let start = self.arb.iod0.grant(self.now, (at, c), rank);
        if !write && cost.is_none() {
            self.arb.iod0.last_read_end = start + c;
        }
        self.arb.iod0.last = Some(req.grp);
        self.arb.stats.iod0.add(start - at, c);
        self.arb.stats.group[req.grp as usize].add(start - at, c);
        if req.grp < grp::M {
            self.arb.others += c;
            self.arb.others_until = self.arb.others_until.max(start + c);
        }
        self.blk_note(addr, (start, start + c.min(p1)), true);
        start + c
    }

    // TRLC-LINKS: REQ-SIM-011
    /// IOD1: EP DMA channels (DMAPR, HWR 3-41).
    fn arb_iod1(&mut self, (req, addr): (Req, u32), (at, cost): (Ps, Option<Ps>)) -> Ps {
        let p1 = self.pclk_ps(1);
        let rot = self.ep_epctl() >> 6 & 3 != 2;
        let last = self.arb.iod1.last.map(|g| g - grp::EP0);
        let rank = Self::rank((2, last), (req.grp - grp::EP0, 0), rot);
        let c = cost.unwrap_or(p1);
        let mut start = self.arb.iod1.grant(self.now, (at, c), rank);
        // the peripheral DMA wins a block conflict (HWR 3-43, PGR 7-20)
        if cost.is_none() && self.blk_busy(addr, (start, start + p1), true) {
            start += p1;
            if let Some(r) = self.arb.iod1.res.iter_mut().find(|r| r.0 == start - p1) {
                r.0 += p1;
                r.1 += p1;
            }
        }
        self.arb.iod1.last = Some(req.grp);
        self.arb.stats.iod1.add(start - at, c);
        self.arb.stats.group[req.grp as usize].add(start - at, c);
        self.blk_note(addr, (start, start + c.min(p1)), false);
        start + c
    }

    // TRLC-LINKS: REQ-SIM-011
    /// An accelerator begins to compute a job: from now on its reads are noted.
    pub(crate) fn arb_job_begin(&mut self) {
        self.arb.reads = Some(Vec::new());
    }

    // TRLC-LINKS: REQ-SIM-011
    /// The job that began last takes `work` and writes the words at `writes`: its words get their
    /// places in time (the engine's own timing formula already includes its bus time; this makes
    /// them compete with the other requesters). Returns when the job ends.
    pub(crate) fn arb_job(&mut self, work: Work, writes: &[u32], link: &mut dyn CoreLink) -> Ps {
        let reads = self.arb.reads.take().unwrap_or_default();
        let (first, rest) = reads.split_at(work.burst.0.min(reads.len()));
        let from = self.now;
        let (mid, to) = (
            from + self.pclk_ps(work.burst.1),
            from + self.pclk_ps(work.cycles),
        );
        let (input, output) = (Req::new(grp::M, JOB), Req::new(grp::N, JOB));
        self.arb.words.clear();
        // what is granted already and still to come counts as well
        let held = self.arb.others_until.saturating_sub(from);
        self.arb.waited = self.arb.others.saturating_sub(held);
        self.arb_spread((input, false, first), (from, mid), link);
        self.arb_spread((input, false, rest), (mid, to), link);
        self.arb_spread((output, true, writes), (mid, to), link);
        self.arb.words.make_contiguous().sort_unstable();
        to
    }

    // TRLC-LINKS: REQ-SIM-011
    /// Transfers of the words at `addrs`, placed evenly over `from..to`.
    fn arb_spread(
        &mut self,
        (req, write, addrs): (Req, bool, &[u32]),
        (from, to): (Ps, Ps),
        link: &mut dyn CoreLink,
    ) {
        let p1 = self.pclk_ps(1);
        // span * k / n in parts, so that the product stays small
        let (span, n) = (to.saturating_sub(from), addrs.len() as Ps);
        for (k, &a) in addrs.iter().enumerate() {
            let k = k as Ps;
            let at = from + span / n * k + span % n * k / n;
            let end = self.arb_xfer((req, 0, write), (at, None), link);
            if let Some(b) = mem_block(a).filter(|_| !self.arb.no_waits) {
                self.arb.words.push_back(JobWord {
                    start: end.saturating_sub(p1),
                    end,
                    block: b,
                    cost: 0,
                });
            }
        }
    }

    // TRLC-LINKS: REQ-SIM-011
    /// How much longer the accelerator's job takes, asked when it would end: the time that the other
    /// groups held IOD0 since it began or was asked last. 0: it ends.
    pub(crate) fn arb_job_wait(&mut self) -> Ps {
        let wait = self.arb.others - self.arb.waited;
        self.arb.waited = self.arb.others;
        if self.arb.no_waits {
            return 0;
        }
        self.arb.stats.accelerator_wait_ps += wait as u128;
        wait
    }

    // TRLC-LINKS: REQ-SIM-011
    /// The accelerator was stopped: its words do not come any more.
    pub(crate) fn arb_job_stop(&mut self) {
        self.arb.words.clear();
        self.arb.iod0.res.retain(|r| r.2 & 0xFF != u32::from(JOB));
    }

    // TRLC-LINKS: REQ-SIM-011
    /// The words of the accelerator's job that end after `t`.
    fn job_words(&self, t: Ps) -> impl Iterator<Item = &JobWord> {
        let first = self.arb.words.partition_point(|w| w.end <= t);
        self.arb.words.range(first..)
    }

    // TRLC-LINKS: REQ-SIM-011
    /// Whether a word of the accelerator's job holds the block of `addr` within `from..to`; it then
    /// costs the core a cycle.
    fn job_busy(&mut self, addr: u32, (from, to): (Ps, Ps)) -> bool {
        let Some(b) = mem_block(addr) else {
            return false;
        };
        let words = &mut self.arb.words;
        let first = words.partition_point(|w| w.end <= from);
        let mut near = words.range_mut(first..).take_while(|w| w.start < to);
        let hit = near.find(|w| w.block == b && w.cost < JOB_WORD_CYCLES);
        hit.map(|w| w.cost += 1).is_some()
    }

    // TRLC-LINKS: REQ-SIM-011
    /// The external port bus, stage 3 (EPCTL.EPBR, table 3-30).
    fn arb_ext(
        &mut self,
        req: Req,
        (addr, kind): (u32, crate::ep::ExtKind),
        (at, cost): (Ps, Option<Ps>),
    ) -> Ps {
        let class: u8 = match req.grp {
            grp::EP0 | grp::EP1 => 1,
            grp::CORE => 2,
            _ => 0, // SPORT over SPEP
        };
        let epbr = self.ep_epctl() >> 4 & 3;
        let key = ext_key(epbr, class, self.arb.ext.last);
        let sub = ext_sub(class, req);
        let c = match cost {
            Some(c) => c,
            None => self.ext_access_ps(addr, kind, at),
        };
        let start = self.arb.ext.grant(self.now, (at, c), key << 8 | sub);
        self.arb.ext.last = Some(class);
        self.arb.stats.ext.add(start - at, c);
        self.arb.stats.group[req.grp as usize].add(start - at, c);
        start + c
    }

    // TRLC-LINKS: REQ-SIM-011
    /// A core access to external memory at `at`, for the core or the board: returns how long the
    /// core waits for the external port bus before its access starts, per EPCTL.EPBR, and
    /// reserves the bus for the access.
    pub fn ext_core_wait(&mut self, addr: u32, at: Ps, link: &mut dyn CoreLink) -> Ps {
        // the core's time: reservations before it can be dropped (keeps grants O(1))
        self.now = self.now.max(link.now());
        let c = self.ext_access_ps(addr, crate::ep::ExtKind::Read, at);
        let end = self.arb_ext(
            Req::new(grp::CORE, 0),
            (addr, crate::ep::ExtKind::Read),
            (at, Some(c)),
        );
        end - at - c
    }

    // TRLC-LINKS: REQ-SIM-011
    /// A core access to external memory at `at`: the time the core is held, i.e. the
    /// external port bus wait (EPBR order against SPORT and EP DMA) plus the access itself
    /// (DDR2 row, refresh and CAS timing, or the AMI wait states). For the core's
    /// `SharcBus::ext_wait`, which charges this on top of the instruction's own cycle.
    ///
    /// A DDR2 access overlaps that cycle ([`Self::ddr2_core_overlap`]). The bus stays reserved
    /// for the whole access.
    pub fn ext_core_time(
        &mut self,
        (addr, kind): (u32, crate::ep::ExtKind),
        at: Ps,
        link: &mut dyn CoreLink,
    ) -> Ps {
        self.now = self.now.max(link.now());
        let c = self.ext_access_ps(addr, kind, at);
        let end = self.arb_ext(Req::new(grp::CORE, 0), (addr, kind), (at, Some(c)));
        let overlap = match self.ext_bank(addr) {
            Some(crate::ep::ExtBank::Ddr2(_)) => self.ddr2_core_overlap(at, end - at, c),
            _ => 0,
        };
        end - at - overlap
    }

    // TRLC-LINKS: REQ-SIM-011
    /// An upper bound on how long one core instruction can be held by the external port under
    /// the current EPCTL/DDR2/AMI settings: the board's allowed overrun past a step end.
    ///
    /// Per access the worst case of [`Self::ext_core_time`]: on DDR2 a row conflict (tRP, +1
    /// with 8 banks, + tRCD) and a non-sequential fetch (CL + AL + 8 clocks, the longest access
    /// kind); on an enabled AMI bank its word time (wait states, hold, 8-to-32 packing). One refresh (tRFC) at most, as refreshes are RDIV
    /// clocks apart. An instruction makes up to [`CORE_EXT_ACCESSES`] accesses (a fetch and a
    /// DM and a PM access, each up to two words for long-word or SIMD transfers). Ahead of the
    /// core on the bus, unless EPCTL.EPBR gives the core the highest priority (EPBR = 10,
    /// table 3-30): the EP DMA words one step reserves (16 per channel) and one word per SPORT
    /// DMA channel, each at its worst DMA-word cost.
    pub fn max_core_ext_stall_ps(&self) -> Ps {
        let ck = (sim_core::PS_PER_S / self.ep_clk_hz().max(1)).max(1);
        let bases = crate::ep::BANK_BASE;
        let (mut acc, mut word, mut refresh): (Ps, Ps, Ps) = (0, 0, 0);
        for &b in &bases {
            match self.ext_bank(b) {
                Some(crate::ep::ExtBank::Ddr2(_)) => {
                    let (act, cas, dma, rfc) = self.ddr2_worst_clocks();
                    acc = acc.max((act + cas) * ck);
                    word = word.max((act + dma) * ck);
                    refresh = refresh.max(rfc * ck);
                }
                Some(crate::ep::ExtBank::Sdram(_)) => {
                    let w = self.ext_word_ps(b);
                    acc = acc.max(w);
                    word = word.max(w);
                }
                // a disabled AMI bank is not accessed (the access is reported, not timed)
                Some(crate::ep::ExtBank::Ami(n)) if self.ami_config(n).enabled => {
                    let w = self.ext_word_ps(b);
                    acc = acc.max(w);
                    word = word.max(w);
                }
                _ => {}
            }
        }
        let epbr = self.ep_epctl() >> 4 & 3;
        let ahead: u64 = if epbr == 2 { 0 } else { 2 * 16 + 16 };
        refresh + CORE_EXT_ACCESSES * acc + ahead * word
    }

    // TRLC-LINKS: REQ-SIM-011
    /// The earliest time a DMA may touch internal memory: the next pending peripheral event
    /// (every DMA word moves at an event or at a core register write). None: nothing pending.
    pub fn internal_dma_from(&mut self, now: Ps) -> Option<Ps> {
        // `SharcBus::internal_dma_from`: the earliest time at or after `now` at which a DMA
        // may access internal memory. Besides the next scheduled transfer, an access already
        // granted may still hold a block at or after `now` (its slot ends later); a core
        // access in that window takes an extra cycle (PGR 7-20, `core_block_conflict`), so the
        // core's fast tiers must not run into it.
        let held = self
            .arb
            .blk
            .iter()
            .flatten()
            .filter(|&&(s, e, _)| e > s && e > now)
            .map(|&(s, _, _)| s.max(now))
            .chain(self.job_words(now).next().map(|w| w.start.max(now)))
            .min();
        match (self.sched.next_time(), held) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    // TRLC-LINKS: REQ-SIM-011
    /// True if an I/O (DMA) access holds the internal memory block of `addr` during the core
    /// cycle starting at `at`; the core access then takes an extra cycle (PGR 7-20 rule 3).
    pub fn core_block_conflict(&mut self, addr: u32, at: Ps) -> bool {
        let c = self.cclk_ps(1);
        let job = self.job_busy(addr, (at, at + c));
        let hit = job || self.blk_busy(addr, (at, at + c), false);
        self.arb.stats.core_block_stalls += u64::from(hit);
        self.arb.stats.core_accelerator_stalls += u64::from(job);
        hit
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TRLC-LINKS: REQ-SIM-011
    #[test]
    fn fixed_priority_and_preemption() {
        let mut b = Bus::default();
        // a low priority word at 0, a high priority word at 0: the high one is not delayed
        // then a second low priority word waits for both; a high priority word waits only for
        // high priority traffic; equal priority is first come, first served
        let req = [
            (0, 0x0D00),
            (0, 0x0000),
            (0, 0x0D00),
            (5, 0x0000),
            (0, 0x0000),
        ];
        let got = req.map(|(at, rank)| b.grant(0, (at, 10), rank));
        assert_eq!(got, [0, 0, 10, 10, 20]);
    }

    // TRLC-LINKS: REQ-SIM-011
    #[test]
    fn rotating_rank() {
        // after group 3 was served, group 4 is first and group 3 last
        assert_eq!(Adsp2146x::rank((14, Some(3)), (4, 0), true) >> 8, 0);
        assert_eq!(Adsp2146x::rank((14, Some(3)), (3, 0), true) >> 8, 13);
        assert_eq!(Adsp2146x::rank((14, Some(3)), (3, 1), false), 3 << 8 | 1);
    }

    // TRLC-LINKS: REQ-SIM-011
    #[test]
    fn internal_dma_window_includes_a_granted_access() {
        // a DMA access granted for [1000, 3000) ps holds block 1: the window the core's fast
        // tiers may run in ends at its start, and while it lasts it starts now
        let mut p = Adsp2146x::new(crate::Config::default());
        let base = p.internal_dma_from(0);
        p.blk_note(0xB_2000, (1_000, 3_000), true);
        let first = |t: Option<Ps>, held: Ps| Some(t.map_or(held, |t| t.min(held)));
        assert_eq!(p.internal_dma_from(500), first(base, 1_000));
        assert_eq!(p.internal_dma_from(2_000), first(base, 2_000));
        // after its end only the schedule counts
        assert_eq!(p.internal_dma_from(3_000), p.sched.next_time());
    }

    // TRLC-LINKS: REQ-SIM-011
    #[test]
    fn blocks() {
        let addrs = [
            0x9_2000, 0xB_2000, 0xC_0000, 0xE_0000, 0x4_9000, 0x18_0000, 0x20_0000,
        ];
        let want = [Some(0), Some(1), Some(2), Some(3), Some(0), Some(2), None];
        assert_eq!(addrs.map(mem_block), want);
    }
}
