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

/// Pack 256 48-bit instructions into the 384-word (1536-byte) 3x32 -> 2x48 SPI boot image
/// (HWR 24-17, fig. 24-4: instruction `n` spans shorts `3n..3n+2`, lowest 16 bits first).
fn pack_boot_kernel(insns: &[u64]) -> Vec<u8> {
    assert!(insns.len() <= 256);
    let mut words = [0u64; 256];
    words[..insns.len()].copy_from_slice(insns);
    let mut out = Vec::with_capacity(384 * 4);
    for pair in words.chunks_exact(2) {
        let (a, b) = (pair[0], pair[1]);
        let shorts = [
            a as u16,
            (a >> 16) as u16,
            (a >> 32) as u16,
            b as u16,
            (b >> 16) as u16,
            (b >> 32) as u16,
        ];
        for s in shorts {
            out.extend_from_slice(&s.to_le_bytes());
        }
    }
    out
}

fn assemble_pm48(src: &str) -> Vec<u64> {
    let opts = sharc_as::Options::default();
    let (obj, diag) = sharc_as::assemble_str("boot.s", src, &opts);
    let obj = obj.unwrap_or_else(|| panic!("assemble failed: {:?}", diag.errors));
    obj.sections[obj.section_index(".text").expect(".text")]
        .data
        .clone()
}

// TRLC-LINKS: REQ-SIM-015, REQ-SIM-002
/// End-to-end SPI slave boot on every classic chip (ADSP-21371, ADSP-21469, ADSP-21489),
/// in both exact and fast tiers: the SPI DMA loads a 256-instruction kernel that runs the
/// `FINAL_INIT` self-rewriting loop at the reset vector, patches it to user code, jumps
/// back to the reset vector, and runs user code to `IDLE`.
#[test]
fn boot_spi_runs_final_init_and_user_code_in_both_tiers() {
    for chip in CLASSIC_CHIPS {
        let ivt = chip.spec().mem.ivt_ram_pm;
        let rsti = ivt + 4;
        // User instruction placed at `rsti` by FINAL_INIT (low 16 bits are 0 so 32-bit R9 holds it).
        let user_insn = assemble_pm48(".section .text\nR5 = 0x550000;\n")[0];
        assert_eq!(user_insn & 0xFFFF, 0);
        // Assemble each block at its exact slot in the 256-word kernel.
        // SPI slave boot wakes via P1I (vector index 8 -> offset 0x20, HWR 24-15).
        let mut kernel = [0u64; 256];
        let head = assemble_pm48(&format!(
            ".section .text
            NOP; NOP; NOP;
            DO (PC, 1) UNTIL EQ;
            NOP;
            JUMP {rsti:#x};
            "
        ));
        kernel[..head.len()].copy_from_slice(&head);
        kernel[4] = 0x3973_2D80_2000; // R0=R0-R0, DM(I4,M5)=R9, PM(I12,M13)=R11
        let isr = assemble_pm48(&format!(".section .text\nJUMP {:#x};\n", ivt + 0x40));
        kernel[0x20] = isr[0]; // P1I vector (offset 8 * 4 = 0x20)
        let init = assemble_pm48(&format!(
            ".section .text
            R1 = 0x100200;
            DM(0x30024) = R1;
            NOP;
            R9 = {:#x};
            I4 = {rsti:#x};
            M5 = 0;
            I12 = 0x30024;
            M13 = 0;
            R11 = 0x100000;
            JUMP {:#x};
            ",
            (user_insn >> 16) as u32,
            ivt + 3
        ));
        kernel[0x40..0x40 + init.len()].copy_from_slice(&init);
        let stream = pack_boot_kernel(&kernel);
        for slow in [true, false] {
            let mut core = Sharc::new(chip.spec().clock.default_cclk_hz);
            core.set_chip(chip);
            core.slow_only = slow;
            let mut board = Board::new(&mut core, 24_576_000);
            board.boot_spi(&mut core, &stream, 20_000_000).unwrap();
            // After SPI DMA completes, P1I fires -> init -> FINAL_INIT patches `rsti` ->
            // JUMP rsti executes `R5 = 0x550000` -> falls through to `rsti + 1`.
            core.breakpoints.insert(rsti + 1);
            let first = core.run(&mut board, 50_000, None);
            assert_eq!(
                first.reason,
                Stop::Breakpoint(rsti + 1),
                "{chip} slow={slow}"
            );
            assert_eq!(
                (core.core.pe[0].r[5] >> 8) as u32,
                0,
                "{chip} slow={slow}: patched insn must not run inside FINAL_INIT"
            );
            let second = core.run(&mut board, 50_000, None);
            assert_eq!(
                second.reason,
                Stop::Breakpoint(rsti + 1),
                "{chip} slow={slow}"
            );
            assert_eq!(
                (core.core.pe[0].r[5] >> 8) as u32,
                0x550000,
                "{chip} slow={slow}"
            );
        }
    }
}
