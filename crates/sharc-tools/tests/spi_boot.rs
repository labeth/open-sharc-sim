// ENGMODEL-OWNER-UNIT: FU-TOOLS
use sharc::{Chip, Sharc, Stop};
use sharc_tools::board::Board;

const CLASSIC_CHIPS: [Chip; 3] = [Chip::Adsp21371, Chip::Adsp21469, Chip::Adsp21489];

// TRLC-LINKS: REQ-SIM-015
#[test]
fn boot_spi_respects_host_clock_and_finishes_dma() {
    for chip in CLASSIC_CHIPS {
        for hz in [1_000_000, 20_000_000] {
            let mut core = Sharc::new(chip.spec().clock.default_cclk_hz);
            core.set_chip(chip);
            let mut board = Board::new(&mut core, 24_576_000);
            board.boot_spi(&mut core, &[0; 1536], hz).unwrap();
            let end = 384 * 32 * sim_core::PS_PER_S / hz;
            assert!(
                core.side.now() >= end,
                "{chip} {hz} Hz: {} ps",
                core.side.now()
            );
            assert!(core.side.now() <= end + sim_core::PS_PER_S.div_ceil(core.side.clock.hz));
            assert_eq!(board.chip.peek(0x1002).unwrap() & 0x10, 0);
            // Allow any final receive DMA event to complete.
            let exit = core.run(&mut board, 1000, Some(end + 1_000_000));
            assert!(matches!(exit.reason, Stop::Budget | Stop::Idle));
            assert_eq!(board.chip.peek(0x1082), Some(0));
        }
    }
}

// TRLC-LINKS: REQ-SIM-015
#[test]
fn boot_spi_reports_receive_overrun() {
    for chip in CLASSIC_CHIPS {
        let mut core = Sharc::new(chip.spec().clock.default_cclk_hz);
        core.set_chip(chip);
        let mut board = Board::new(&mut core, 24_576_000);
        // The zero kernel never drains SPI after boot DMA ends. Fill the FIFO and
        // receive register, then send another word to exercise SPISTAT.ROVF.
        let error = board
            .boot_spi(&mut core, &[0; 1536 + 32], 20_000_000)
            .unwrap_err();
        assert!(error.contains("SPI receive overrun"), "{chip}: {error}");
        assert!(error.contains("lower --spi-hz"), "{chip}: {error}");
    }
}
