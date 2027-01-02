// ENGMODEL-OWNER-UNIT: FU-TOOLS
//! Generic classic-SHARC board adapter outside the core crates.
//!
//! Couples a `Sharc` core (ADSP-21371, ADSP-21469 or ADSP-21489) to its on-chip
//! peripherals (`adsp2146x::Adsp2146x`) and board-level crystal clock and peers,
//! so debugging, peripheral DMA and CPU accesses share one address space.
use adsp2146x::{Adsp2146x, AudioPeer, Config, CoreLink, DmaWidth, ExtKind, ResetKind};
use sharc::mem::{CoreSide, ExtAccess, ExtTiming, SharcBus, Width};
use sharc::{Sharc, Stop};
use sim_core::Ps;

/// Default reference crystal frequency (25 MHz, ADI HWR examples) when a board
/// description does not specify one.
pub const DEFAULT_CLKIN_HZ: u64 = 25_000_000;

/// Board-level parameters kept outside the core crates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BoardConfig {
    /// Reference clock on the board's `CLKIN` pin in Hz.
    pub clkin_hz: u64,
    /// `CLK_CFG[1:0]` strapping pins sampled at reset.
    pub clk_cfg: u8,
    /// `BOOT_CFG` strapping pins sampled at reset (3 = no boot; DS table 8).
    pub boot_cfg: u8,
}

impl Default for BoardConfig {
    // TRLC-LINKS: REQ-SIM-090
    fn default() -> Self {
        Self {
            clkin_hz: DEFAULT_CLKIN_HZ,
            clk_cfg: 0,
            boot_cfg: 3,
        }
    }
}

/// Board-side connections. Supply an `AudioPeer` for frame input and capture.
#[derive(Default)]
pub struct Peers {
    pub audio: Option<Box<dyn AudioPeer>>,
}

impl std::fmt::Debug for Peers {
    // TRLC-LINKS: REQ-SIM-090
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Peers")
            .field("audio", &self.audio.as_ref().map(|_| "AudioPeer"))
            .finish()
    }
}

/// Adapter implementing `adsp2146x::CoreLink` against a core's `CoreSide` and board `Peers`.
pub struct Link<'a>(pub &'a mut CoreSide, pub &'a mut Peers);

impl std::fmt::Debug for Link<'_> {
    // TRLC-LINKS: REQ-SIM-090
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Link")
            .field("now", &self.0.now())
            .field("peers", &self.1)
            .finish_non_exhaustive()
    }
}

// TRLC-LINKS: REQ-SIM-090
fn width(w: DmaWidth) -> Width {
    match w {
        DmaWidth::W16 => Width::W16,
        DmaWidth::W32 => Width::W32,
        DmaWidth::W48 => Width::W48,
        DmaWidth::W64 => Width::W64,
    }
}

impl CoreLink for Link<'_> {
    // TRLC-LINKS: REQ-SIM-021
    fn now(&self) -> Ps {
        self.0.now()
    }
    // TRLC-LINKS: REQ-SIM-008
    fn dma_read(&mut self, addr: u32, w: DmaWidth) -> Option<u64> {
        self.0.dma_read(addr, width(w))
    }
    // TRLC-LINKS: REQ-SIM-008
    fn dma_write(&mut self, addr: u32, w: DmaWidth, v: u64) -> bool {
        self.0.dma_write(addr, width(w), v)
    }
    // TRLC-LINKS: REQ-SIM-008
    fn irq_line(&mut self, p: u8, level: bool) {
        self.0.irq_line(p, level)
    }
    // TRLC-LINKS: REQ-SIM-008
    fn irq_latch(&mut self, p: u8) {
        self.0.irq_latch(p)
    }
    // TRLC-LINKS: REQ-SIM-008
    fn irq_pin(&mut self, irq: u8, level: bool) {
        self.0.irq_pin(irq, level)
    }
    // TRLC-LINKS: REQ-SIM-008
    fn sysctl(&self) -> u32 {
        self.0.sysctl
    }
    // TRLC-LINKS: REQ-SIM-012
    fn clock_changed(&mut self, hz: u64) {
        self.0.clock_changed(hz)
    }
    // TRLC-LINKS: REQ-SIM-015
    fn boot_idle(&mut self) {
        self.0.boot_idle()
    }
    // TRLC-LINKS: REQ-SIM-008
    fn sperri(&mut self, level: bool) {
        self.0.sperri(level)
    }
    // TRLC-LINKS: REQ-SIM-008
    fn flag_pins(&mut self, levels: u16) {
        self.0.flag_pins(levels)
    }
    // TRLC-LINKS: REQ-SIM-050
    fn audio_peer(&mut self, _: u8) -> Option<&mut dyn AudioPeer> {
        match self.1.audio.as_mut() {
            Some(peer) => Some(peer.as_mut()),
            None => None,
        }
    }
}

/// Peripheral bus and board environment attached to a classic SHARC core.
pub struct Board {
    pub chip: Adsp2146x,
    pub peers: Peers,
}

impl std::fmt::Debug for Board {
    // TRLC-LINKS: REQ-SIM-090
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Board")
            .field("config", &self.chip.config())
            .field("peers", &self.peers)
            .finish_non_exhaustive()
    }
}

// TRLC-LINKS: REQ-SIM-015
/// Schedule SPI host words LSB-first at one 32-bit word per `32 / hz` seconds.
fn schedule_spi_words(origin: Ps, bytes: &[u8], hz: u64) -> Result<Vec<(Ps, u32)>, String> {
    let mut words = Vec::with_capacity(bytes.len() / 4);
    for (i, chunk) in bytes.chunks_exact(4).enumerate() {
        let elapsed = (i as u128 + 1) * 32 * u128::from(sim_core::PS_PER_S) / u128::from(hz);
        let at = u64::try_from(u128::from(origin) + elapsed).map_err(|_| "SPI time overflow")?;
        let word = u32::from_le_bytes(chunk.try_into().unwrap());
        words.push((at, word.reverse_bits()));
    }
    Ok(words)
}

impl Board {
    // TRLC-LINKS: REQ-SIM-090
    /// Attach peripherals for `core.chip()` with `clkin_hz` and no boot DMA,
    /// preserving the core's initial CCLK until software writes `PMCTL`.
    pub fn new(core: &mut Sharc, clkin_hz: u64) -> Self {
        Self::with_config(
            core,
            BoardConfig {
                clkin_hz,
                ..BoardConfig::default()
            },
        )
    }

    // TRLC-LINKS: REQ-SIM-090
    /// Attach peripherals for `core.chip()` using an explicit [`BoardConfig`].
    pub fn with_config(core: &mut Sharc, bcfg: BoardConfig) -> Self {
        let chip = core.chip();
        assert!(
            !chip.is_plus(),
            "Board peripheral bus applies to classic SHARC chips, not {chip}"
        );
        let mut board = Self {
            chip: Adsp2146x::for_chip(
                chip,
                Config {
                    clkin_hz: bcfg.clkin_hz,
                    clk_cfg: bcfg.clk_cfg,
                    boot_cfg: bcfg.boot_cfg,
                },
            ),
            peers: Peers::default(),
        };
        let hz = core.side.clock.hz;
        board.chip.reset(
            ResetKind::PowerOn,
            &mut Link(&mut core.side, &mut board.peers),
        );
        core.side.clock_changed(hz);
        board
    }

    // TRLC-LINKS: REQ-SIM-015
    /// Feed a binary SPI slave boot stream LSB first, one word per 32 serial clocks
    /// (ADSP-2137x HWR ch. 17; ADSP-214xx HWR ch. 24). The boot kernel, not the
    /// host, interprets tags.
    pub fn boot_spi(&mut self, core: &mut Sharc, bytes: &[u8], hz: u64) -> Result<(), String> {
        let boot = core.chip().spec().boot;
        let min_bytes = usize::try_from(boot.kernel_words).unwrap_or(usize::MAX) * 4;
        if !boot.supports(0) {
            return Err(format!("{} does not support SPI slave boot", core.chip()));
        }
        if bytes.len() < min_bytes || !bytes.len().is_multiple_of(4) || hz == 0 {
            return Err(
                "expected a 256-instruction boot kernel and whole SPI words at nonzero frequency"
                    .into(),
            );
        }
        self.reset_for_spi_boot(core);
        let words = schedule_spi_words(core.side.now(), bytes, hz)?;
        // Queue the whole burst so frames arrive even while the core is idle or stalled.
        self.chip.spi_slave_xfer_block(0, &words, 32);
        self.drive_spi_boot(core, &words)?;
        self.chip
            .spi_set_ds(0, true, &mut Link(&mut core.side, &mut self.peers));
        Ok(())
    }

    // TRLC-LINKS: REQ-SIM-015
    fn reset_for_spi_boot(&mut self, core: &mut Sharc) {
        let mut cfg = self.chip.config();
        cfg.boot_cfg = 0;
        self.chip.set_config(cfg);
        core.reset(sharc::ResetKind::Hard);
        let mut link = Link(&mut core.side, &mut self.peers);
        self.chip.reset(ResetKind::PowerOn, &mut link);
        self.chip.spi_set_ds(0, true, &mut link);
        self.chip.spi_set_ds(0, false, &mut link);
    }

    // TRLC-LINKS: REQ-SIM-015
    fn drive_spi_boot(&mut self, core: &mut Sharc, words: &[(Ps, u32)]) -> Result<(), String> {
        for (i, &(at, _)) in words.iter().enumerate() {
            let exit = core.run(self, 1 << 40, Some(at));
            if !matches!(exit.reason, Stop::Budget | Stop::Idle) || core.side.now() < at {
                return Err(format!(
                    "boot word {i}, PC {:#x}: {:?}",
                    core.core.pc, exit.reason
                ));
            }
            self.chip.spi_slave_take_miso(0);
            // SPISTAT.ROVF: host clocked faster than the receive DMA drained.
            if self.chip.peek(0x1002).is_some_and(|stat| stat & 0x10 != 0) {
                return Err(format!(
                    "SPI receive overrun at word {i}, PC {:#x}; lower --spi-hz",
                    core.core.pc
                ));
            }
        }
        Ok(())
    }
}

impl SharcBus for Board {
    // TRLC-LINKS: REQ-SIM-008
    fn iop_read(&mut self, addr: u32, side: &mut CoreSide) -> u32 {
        self.chip.iop_read(addr, &mut Link(side, &mut self.peers))
    }
    // TRLC-LINKS: REQ-SIM-008
    fn iop_write(&mut self, addr: u32, v: u32, side: &mut CoreSide) {
        self.chip
            .iop_write(addr, v, &mut Link(side, &mut self.peers))
    }
    // TRLC-LINKS: REQ-SIM-008
    fn iop_stall(&mut self, addr: u32, write: bool) -> bool {
        self.chip.iop_stall(addr, write)
    }
    // TRLC-LINKS: REQ-SIM-008
    fn read_is_pure(&mut self, addr: u32) -> bool {
        self.chip.read_is_pure(addr)
    }
    // TRLC-LINKS: REQ-SIM-008
    fn iop_stable_until(&mut self, addr: u32) -> Option<Ps> {
        self.chip.iop_stable_until(addr)
    }
    // TRLC-LINKS: REQ-SIM-011
    fn internal_dma_from(&mut self, now: Ps) -> Option<Ps> {
        self.chip.internal_dma_from(now)
    }
    // TRLC-LINKS: REQ-SIM-011
    fn block_conflict(&mut self, addr: u32, at: Ps) -> bool {
        self.chip.core_block_conflict(addr, at)
    }
    // TRLC-LINKS: REQ-SIM-008
    fn ext_enabled(&mut self, addr: u32, write: bool, side: &mut CoreSide) -> bool {
        self.chip
            .ext_access(addr, write, &mut Link(side, &mut self.peers))
    }
    // TRLC-LINKS: REQ-SIM-011
    fn ext_wait(&mut self, acc: ExtTiming, side: &mut CoreSide) -> Ps {
        let kind = match acc.k {
            ExtAccess::Read => ExtKind::Read,
            ExtAccess::Write => ExtKind::Write,
            ExtAccess::Fetch => ExtKind::Fetch,
        };
        self.chip
            .ext_core_time((acc.addr, kind), acc.at, &mut Link(side, &mut self.peers))
    }
    // TRLC-LINKS: REQ-SIM-008
    fn flag_out(&mut self, n: u8, level: Option<bool>, side: &mut CoreSide) {
        self.chip
            .flag_out(n, level, &mut Link(side, &mut self.peers));
    }
    // TRLC-LINKS: REQ-SIM-021
    fn next_event(&mut self) -> Option<Ps> {
        self.chip.next_event()
    }
    // TRLC-LINKS: REQ-SIM-021
    fn run_until(&mut self, t: Ps, side: &mut CoreSide) {
        self.chip.run_until(t, &mut Link(side, &mut self.peers));
    }
}
