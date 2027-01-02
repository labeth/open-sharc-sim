# adsp2146x

On-chip peripherals of the ADSP-2146x SHARC (ADSP-21469): everything in the peripheral IOP
space 0x00000-0x2FFFF. The core (crate `sharc`) owns 0x30000+ and calls this crate through the
board; of this repository it uses `sim-core`, `sim-board` (driven pins) and `sharc-chip`.

Sources: ADSP-214xx SHARC Processor Hardware Reference rev 1.1 (HWR, 2146x variant), ADSP-21469
data sheet rev B (DS), SHARC Programming Reference rev 2.4 (PGR), loader manual, ITU-T G.711.
Every modelled behaviour cites its page; ambiguities: `docs/open-questions.md` (`adsp2146x`).

## Interface

- Core side: `iop_read/iop_write(addr, link)`, `iop_stall(addr, write)` (buffer hang),
  `next_event()` / `run_until(t, link)`, `reset(kind, link)`, `flag_out/flag_in`,
  `cclk_hz()`, `boot_cfg()`.
- `CoreLink` (implemented by the board over the core): `now`, `dma_read/dma_write`
  (`DmaWidth`, full processor map incl. external), `irq_line`/`irq_latch` (Pn),
  `irq_pin`, `sperri`, `flag_pins` (resolved FLAG0-15 levels for the core's FLAGS view of
  input pins), `sysctl`, `clock_changed`, `boot_idle`; peers supplied per call:
  `spi_peer`, `audio_peer` (per DAI pin), `twi_target`, `link_peer`.
- Board side: `set_pin/pin` (DAI 1-20, DPI 1-14), `set_flag_pin`, `take_outputs`
  (`Output::Flag/Pin/Uart`), `spi_slave_xfer/spi_set_ds`, `uart_rx`, `twi_slave_event`,
  `lp_receive/lp_ready`, `set_audio_clock` (external FS/SCLK on DAI pins),
  `set_pin_clock`, `pin_clock`, `ext_access/ext_bank/ami_config/ddr2_ready`.
- Diagnostics: `take_log` (unimplemented use flagged once), `trace_enabled` + `take_trace`,
  `peek`, `reg_addr/reg_name`. `mock::MockCore` is a stand-in core for tests.

## Coverage

Modelled: PICR, DAI/DPI SIC, PMCTL/PLL, SRU/SRU2 + pins + FLAGs, SPI/SPIB, boot (SPI slave, SPI
master with the 0xA5 header check, AMI, link port), generic DMA/TCB chaining, DMA arbitration
(IOD0 groups, IOD1, the external port bus, block conflicts), timers 0/1, PWM groups 0-3
(`pwm_on_times`), external port (EPCTL, AMI config, DDR2 power-up/status, EP DMA standard,
circular, chained, scatter/gather and delay line), MTM, SPORT0-7 (all protocols, DMA, companding,
errors), PCG A-D, ASRC (approximate transfer function, open question 43), IDP SIP and PDAP, S/PDIF
TX/RX (frame level), UART0, TWI, link ports, FIR, IIR and FFT accelerators (exact float).

Register-accurate stubs that report use (appendix B values): MLB, DLL/pad tuning, shared-memory
DDR2 (BMAX/BCOUNT/SYSTAT), FIR/IIR debug paths.
Not present on the 2146x (reported as such): SDRAM controller, RTC, watchdog, shift register.

Not modelled: EPCTL freezing, rotating priority inside the link-port and MLB groups, PWM pins and
emergency dead time, PDAP on the AMI address pins, the S/PDIF receiver's NOAUDIO and ERROR
interrupts and its PLL lock time (open questions 50 and 53-55), pin electrical behaviour (open
drain is treated as driven), S/PDIF line coding.
