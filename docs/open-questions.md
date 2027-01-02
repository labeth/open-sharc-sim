# Open questions

One section per crate; each item: question, source page, the choice the code makes.

## adsp2146x

Page numbers are HWR (ADSP-214xx Hardware Reference rev 1.1) unless noted. Each entry: the
question, then the model's choice.

1. **SPCTLN5 address** (B-6): listed at 0x819, which is also SPERRCTL5. The SPORT pattern
   (SPCTLN4 0x81A, SPCTLN6 0x481A, SPCTLN7 0x481B) gives 0x81B. Model: 0x81B.
2. **PICR selection code 0x2** (A-14, table A-6): named "GPTMR1I, GP Timer 0"; code 0xA is also
   "GPTMR1I, GP Timer 1". Model: 0x2 = timer 0, 0xA = timer 1.
3. **Number of general-purpose timers**: HWR ch. 17 ("Timer1-0"), app. B and DS p. 9 give two.
   Model: 2.
4. **DPI interrupt bit positions** (A-19 fig. A-9 vs table 2-2): the table says "DPI_INT2,0
   UARTRX/TX, DPI_INT4 TWI"; the figure lists UART0_TX, UART0_RX, TWI then DPI_05..07. Model:
   TX = bit 0, RX = bit 2, TWI = bit 4, MISCB0..8 = bits 5..13.
5. **DAI/DPI SIC latching when masked** (2-9): not stated whether an edge with its mask bit
   clear is latched. Model: only unmasked edges latch. The DAI rising-edge detector sees the
   masked input, so setting a DAI_IMASK_RE bit while that input is already high latches it.
   Without that, firmware that unmasks the S/PDIF receiver LOCK interrupt after the receiver
   has locked would never see it.
6. **TWII / UARTRXI in the DPI latch** (2-11: "acknowledge occurs in these peripheral's latch
   register"). Model: their DPI_IRPTL bits follow the masked request level and are not cleared
   by reading DPI_IRPTL.
7. **DAI_IRPTL_PRI changed while bits are latched**: not specified. Model: pending bits stay in
   the latch they were captured in.
8. **Internal DMA index register width** (3-4, 3-28): 19 bits with a 0x80000 offset; the boot
   tables (24-16) list IISPI = 0x92000. Model: stores bits 18-0, the address used is
   0x80000 | II, so IISPI reads 0x12000 after boot. Readback unverified.
9. **SPI SGN without PACKEN** (A-225): SGN is documented only with packing. Model: sign-extends
   a received 8/16-bit word to 32 bits.
10. **SPIFLG.ISSS (bit 7)** (A-233): "service selection" (reset 1 for SPI, 0 for SPIB) vs 16-31
    "reflects the state of the input pin". Model: RO, keeps the reset value.
11. **SPI master word-to-word gap**: A-225 (SMLS = 0) says 2.5 SPICLK; 16-18 gives
    T4 = 1.5 SPICLK + T3 with T3 = 0.5 SPICLK. Model: 2 SPICLK, or 1.5 + STDC SPICLK with
    WTWDEN; none with SMLS.
12. **SRU2_INPUT field positions** (A-210..A-212): SPI_DS_I printed as bits 14-11; FLAG4_I
    printed twice. The reset value 0x00021462 only fits 5-bit fields at 0/5/10/15/20/25.
    Model: 5-bit fields; SRU2_INPUT1 bits 19-15 and SRU2_INPUT2 bits 14-10 reserved (stored).
13. **SRU_CLK4 bits 14-10** (A-128): no signal named. Model: reserved, stored.
14. **Group D code 0x51** (A-141): printed "1011001 (0x51) PCG_CLKD_O" (and 0x52 as 1011010);
    binary and hex disagree. Model: hex (0x50..0x53 = CLKC, CLKD, FSC, FSD).
15. **Reserved SRU source codes**: behaviour not specified. Model: reported as unimplemented,
    read as LOW.
16. **PMCTL EPCKR reset value** (A-10): not given. Model: 000.
17. **ROMID** (B-1, 0x20FF): "hardware dependent". Model: reads 0.
18. **MLB on ADSP-21469**: DS table 7: automotive models only. Model: MLB registers are
    storage stubs that report use.
19. **SPI master boot** (24-13..24-14): the read command and 0xA5 check are a hardware
    sequence that the manual does not describe at register level. Model, at reset with the
    presets:
    - The device on SPI_FLG0 gets the wire word 0x03000000 (32 bits).
    - Then 8 bits are read. If they are not 0xA5, the boot is aborted.
    - Then the SPI DMA of 0x180 words is armed.
    - The header exchanges are stamped 32 and 40 bit times after reset, but the DMA's first
      word starts at reset itself. The words arrive at the peer in the right order, but the
      header's time is not added to the DMA timing.
20. **SPI word bit order towards board devices**: `sim_core::signal::SpiPeer::exchange` does
    not define the bit order of `mosi`. Model: wire order (bit `bits-1` is the first bit on
    the wire), `SpiMode::lsb_first` reports the SHARC's MSBF setting.
21. **8-to-16 packing byte order** (16-22: "0xXXLMXXJK sends 0xJK then 0xLM"): the second
    byte comes from bits 23-16 of the transmit word, the received pair is packed as
    (second << 16) | first. Model: as printed.
22. **Timer PWM_OUT invalid period/width** (17-8 "the timer sets both the TIMxOVF and the
    TIMIRQx bits" vs 17-15 "with the IRQEN bit cleared, the timer does not set its interrupt
    latch"). Model: TIMxOVF always, TIMxIRQ only with IRQEN.
23. **TMSTAT.TIMxOVF clearing** (table A-140 marks it RO; 17-12 "TIMxIRQ and TIMxOVF bits are
    sticky bits, and programs must explicitly clear them"). Model: W1C like TIMxIRQ.
24. **Timer counter rate and capture values** (17-11 "count register (= TMxCNT ÷ 2)", fig.
    17-6): Model: PWM_OUT TMxCNT counts at PCLK/2 (register units); WDTH_CAP counts PCLK from
    1 at the leading edge and stores count/2 in TMxW/TMxPRD (a 200-PCLK pulse reads 100).
25. **EP DMA WRBEN write-back target** (4-132: "writes ... the current index address + 1 into
    the TCB memory which is the start address for the next TCB"). Model: at the end of a
    chained block the post-modified EIEP is written into the EIEP slot (CP-3) of the next TCB
    before it is loaded.
26. **EP DMA transfer time** (DDR2 now per question 57): the manual gives bus bandwidths (3-49), not per-word timing.
    Model: DDR2 and internal-to-internal one 32-bit word per PCLK; AMI 4 byte accesses of
    (WS + 1 + HC) external-port clocks per word. Arbitration (EPCTL EPBR/DMAPR/FRZ*) not
    modelled.
27. **DDR2 power-up timing** (4-86 "around 1340 DDR2 cycles"): Model: DDR2STAT0.DDR2PUA for
    680 DDR2 clocks, then DDR2DLLCAL for 660 clocks per DDR2 bank assigned in EPCTL; the DLL
    locks immediately after reset (DLLxSTAT0.DLL_LOCKED reads 1, 9 CCLK after a RESETDLL).
28. **MTMCTL status bit positions** (fig. A-31 shows MTMDMA0ACT "memory write DMA status" and
    MTMDMA1ACT "memory read DMA status" in bits 31-16 without numbers). Model: MTMDMA1ACT =
    bit 16, MTMDMA0ACT = bit 17; MTM counts are in 32-bit words.
29. **SPORT default interrupt routing**: table 11-12 lists SP0I = P7I, SP2I = P8I, SP4I = P9I;
    table A-6 and the PICR reset values give SP0I = P6I, SP2I = P7I, SP4I = P8I (EPDM0I = P9I).
    Model: the register reset values (table A-6).
30. **SPCTL.LSBF in I2S/left-justified mode** (A-84: "internally set" vs appendix C "MSB
    first"). Model: I2S/left-justified data MSB first.
31. **SPORT frame-level timing**: a receive word enters the buffer at its last bit, a transmit
    word leaves the buffer at its slot start (shifter load); the HWR's "second PCLK after the
    last bit" interrupt delay (11-54) and the 2-cycle control effect latency are not added.
    The I2S master's first half frame is the high (right) segment (11-21); with L_FIRST
    selecting left, that first segment stays idle.
32. **SPMCTLx DMA status bits 26-27, 30-31** ("compatible to legacy programming model"):
    Model: they show the paired SPORT's (n xor 1) channel status, bits 24-25/28-29 the own.
33. **Slave SPORT enabled during a frame** (11-58 FSED, external FS): Model: the first frame
    processed starts at the first frame sync at least 3 SCLK after enabling. If the board declares the
    length of the frame sync ([`ClockForm`]) and FSED is 0, a multichannel SPORT that is enabled within
    an active frame sync starts at the next bit and every later frame stays shifted by that much. The
    manual says only that it then "behaves similar to previous SHARCs"; that the shift stays is the
    dearer reading, and it is meant for frames that their slots fill.
34. **PCG phase direction** (15-9: "if the phase shift is 1, the frame sync output transitions
    one input clock period ahead of the clock transition"; the I2S example uses phase =
    CLKDIV/2 to put FS edges on SCLK falling edges). Model: FS rising edges at
    t0 - phase + m x FSxDIV input clocks, t0 = enable + 3 input clocks (15-19).
35. **UART0MODE reset value** (app. B: 0x1 = UARTPACK set, UARTPST = 00 "TX low"; table
    A-122: UARTPST 01 "three-stated (default)"). Model: 0x20 (no packing, TX three-stated).
36. **UART0RBRSH address**: not listed in app. B (the IIR/LSR shadows are 0x3C09/0x3C0A).
    Model: 0x3C08.
37. **UART receive errors at frame level**: a character whose bit period differs from the
    receiver's by more than half a bit over the frame is a framing error; parity is checked
    against the sender's parity bit; a break is an all-zero character with framing error.
38. **FIR accelerator summation order** (7-35: four MACs on every fourth tap, then "adds the
    four MAC outputs together to the previous partial sum"). Model: MAC k accumulates taps
    k, k+4, ... in order, the first product initializing it; result ((MAC0 + MAC1) + (MAC2 +
    MAC3)) + partial, partial = +0 in the first iteration. Each operation is exact IEEE
    single precision rounded once; subnormals are kept (gradual underflow) and NaN results
    are the default quiet NaN 0x7FC00000.
39. **FIR_RND/IIR_RND modes 100 "round to nearest up" and 101 "round away from zero"**:
    Model: 100 = nearest with ties away from zero; 101 = directed, magnitude up.
40. **IIR biquad operation order** (fig. 7-10, one MAC): Model: y = A0 x + D2;
    D2' = (A1 x + B1 y) + D1; D1' = A2 x + B2 y. 40-bit mode uses the same rules with a
    31-bit fraction.
41. **FIR/IIR MACSTAT clearing** (7-48: "cleared only when the register is read and the
    previous set of MAC operations resulted in a non-zero/valid output"). Model: a read
    returns the sticky bits and leaves set those raised by the last channel's operations.
42. **FIR/IIR timing**: outputs and the TCB write back appear in memory at the end of the
    channel time given by the throughput formulas (7-50 with its decimation term, 7-74). The
    published errata of the HWR (NR003851E, DOC-1709) correct the IIR: the round of C channels
    is 7 PCLK shorter, and the coefficient pass takes 18 + 14 x biquads PCLK per channel for an
    odd and 17 + 14 x biquads for an even number of biquads. Not specified: at which channel the
    7 PCLK are saved (Model: the last) and the coefficient pass in 40-bit mode (Model: twice the
    14 per biquad, as each value is two words, 7-67).
    Specified but not modelled: the time of saving the biquad states with IIR_SS (7-68); here
    they are in memory at once.
    Specified but not modelled: a FIR of more than 1024 taps writes the sums of each pass into the
    output buffer and reads them back for the next (7-33, 7-45). Here the buffer changes once, at
    the end, so software that takes a changed output for a finished one passes here and is wrong.
    The words of the further passes do count for the bus and the blocks. That each pass fetches the
    inputs of the window again follows from figure 7-5; no count of words is printed.
    Not specified: the time of such a filter, as 7-50 gives it for up to 1024 taps. Model: the same
    formula.
    Clearing FIR_EN or IIR_EN during a run: the manual does not say whether the run ends at once,
    completes a write under way or goes on to its end. It says so only of the IIR's save state,
    which completes (7-68); that a DMA ends with its enable bit holds without chaining (3-31),
    and the accelerators are chained. Model: the run ends at once and its results are dropped.
    To measure on a unit: stop a run at different times, then look whether its output buffer,
    II and OI change afterwards. Until then software lets a run finish before it reuses the memory.
43. **ASRC transfer function**: the 64-tap, 2^20-phase coefficient ROM and servo loop are not
    published (13-5..13-8). Model: Blackman-windowed sinc interpolation (64 taps, cutoff
    0.45 x min(fsin, fsout)) at the output frame time minus 48 input periods (13-10 group
    delay), unity DC gain; outputs match silicon in rate, delay and level, not in low bits.
    MUTE_OUT clears 4096 input frames after enabling; SRCRATx.RATIO = fsout/fsin in 4.11.
44. **IDP DAI interrupt bits 9-8** (table 2-2: "IDP Buffer, 2 channels"): only
    IDP_FIFO_GTN_INT (bit 8) is named. Model: bit 9 = FIFO overflow (SRU_OVFx set), level,
    cleared by IDP_CLROVR. IDP words of a frame enter the FIFO at the frame end (left first).
45. **S/PDIF at frame level**: biphase-mark coding and the receiver's PLL are not simulated.
    Board frames carry two 32-bit subframes (audio 31-8, block start 3, V 2, U 1, C 0); the
    receiver locks as soon as a stream is declared on its pin; the DIR's DAI interrupts
    (DAI_INT_7-0) are not raised. DIR_CLK_O = 64 fs, DIR_TDMCLK_O = 512 fs (14-15).
46. **SPORT chain pointers to internal TCBs** (tables 3-10, 3-12): CPSPx bits 28-20 hold
    external address bits 27-19. Model: with that field zero the TCB is internal and the
    0x80000 offset of all IOP chain pointers applies (3-12), like the other DMA channels.
47. **SPEN with MCE** (table 11-8 vs 11-9): Model: SPEN_x is ignored when MCEx is set (bit 0
    and 24 are "reserved" in multichannel/packed mode).
48. **FFT butterfly arithmetic** (7-3: four multipliers, six adders; twiddles Re, Im, -Im,
    Re): Model: t = (br Re + bi Im, br (-Im) + bi Re), a' = a + t, b' = a - t, each operation
    IEEE single precision rounded to nearest; bit-reversed input, natural-order output;
    FFT_DENORM flags subnormal operands/results, FFT_OVR infinities, FFT_NAN invalid ones.
    The FFT DMA moves 32-bit words and steps the index by IM per word. In the large-FFT
    recipe (7-25, 7-26: modify 2H or 2V over a circular buffer of 2N - 1, plus a count-1 TCB),
    the vertical and horizontal streams are a block's reals followed by its imaginaries, and
    the special buffer holds Re/Im pairs. A-75 instead says packing is "always set" above 256
    points, which contradicts the recipe. Model: the recipe. A job starts once it is started
    (EN|START|DMAEN) and both chain pointers are non-zero, whichever comes last (7-22 sets
    START before the DMAs). A program that waits for an unchained coefficient DMA before
    writing CPOFFT would therefore wait forever. Results become visible in memory at the end
    of the frame time.
49. **AMI boot wake-up interrupt** (24-8..24-11 give the AMICTL1/EPCTL/DMAC0 presets but not
    which interrupt ends the boot DMA; the link boot maps P1I to LP0I, 24-21). Model: P1I is
    mapped to EPDM0I at an AMI-boot reset so the idling core wakes on the kernel DMA.
50. **DMA arbitration details** (3-37..3-43, 3-49). The manual gives the priority order and the
    per-bus bandwidths, but not cycle-level grant timing. Model:
    - Transfers are slots on IOD0, IOD1 and the external port bus.
    - A higher priority request is placed over lower priority slots that were already granted;
      those slots are not moved.
    - The rotating link-port and MLB groups are treated as fixed.
    - Freezing (FRZDMA/FRZCR/FRZSP) is not modelled.
    - ACC and FFT words: the TCB, the coefficients and the delay line of a FIR channel come in one
      burst at its start (7-42, 7-50), all others are spread evenly over the rest of the job.
    - Wait of an accelerator: it is the last in the order (table 3-29), and the manual gives its
      times without other DMA. Model, an upper bound: a job ends later by the whole time that other
      groups held IOD0 during it, although a FIR channel fetches only one input per output after its
      start and could go on computing.
    - Wait of the core: PGR 7-20 says that an instruction with a block conflict takes "two or three"
      cycles, and 7-21 that I/O wins and asks at most once in two core cycles. Model: a DMA word holds
      its block for both of these cycles, and each data access of the core that meets it costs one more
      cycle, two for a word at most: the I/O holds the block no longer than that. To measure on a unit: a
      loop of loads from one block, with and without a FIR run in that block.
    - Not modelled: a DMA word in the block that code is fetched from also delays the fetch (PGR 4-110).
    - `--no-accelerator-waits` turns both waits of the accelerators off, to compare the figures.
    - A SPORT RX word that finds two writes still pending sets DERR, but its data is still
      written; it is not dropped.
51. **SPIF after disabling the SPI**: reset value 0x01 (A-226). The manual does not say what SPIF
    reads after SPIEN is cleared in the middle of a word, for example right after an SPI boot.
    Model: clearing SPIEN sets SPIF again, so the port reads idle as it does at reset.
52. **EP tap-list addressing** (4-133..4-142). Table 4-28 and table 4-29 write the address of a
    tap's first word as EIEP + TL + EMEP x 1, but figure 4-28 puts that word at EIEP + TL.
    Model: the figure, so word j of a tap (counting from 0) is at EIEP + TL + EMEP x j.
    For delay-line reads, the text says reads index from the write pointer, and figure 4-33
    labels RIEP as the internal destination. Model: external reads at EIEP (after the writes)
    + TL + RMEP x j, stored at RIEP, which advances by IMEP.
    The manual does not say whether TPEP and TCEP advance per tap. Model: TPEP increments and
    TCEP decrements per tap, and ICEP reloads to the block size for each tap.
    The TCB word order follows tables 3-25..3-27, read in ascending order up to CP, where CP
    points at the top word (IIEP), as for the other EP TCBs (open question 25).
53. **PWM period and on-times** (8-5..8-16).
    - The period formulas on 8-5 contradict the surrounding text and the worked example.
      Model, from the example and 8-16: center-aligned Ts = 2 x PWMPERIOD x tPCLK,
      edge-aligned Ts = PWMPERIOD x tPCLK.
    - Center-aligned on-time per half period: P/2 + duty - DT for both outputs of a paired
      pair, with the low side using -duty. Dead time is not applied to non-paired outputs.
    - Edge-aligned: high side ceil(P/2) + duty; the paired low side is the rest of the period
      minus 2 DT.
    - The PWMGSTAT bit is set at the boundary itself, not 1 PCLK after it.
    - Not modelled: emergency dead time, PWMDBG (reads 0), the AMI address pins, and the
      polarity applied to pins.
54. **PDAP**: IDP_PDAP_EN takes over IDP channel 0. The model does not require IDP_EN0 in
    IDP_CTL1, only IDP_EN.
    - The clock comes from IDP0_CLK_I and the hold input from IDP0_FS_I (figure 12-2).
    - Words go to the FIFO as packed; table 12-8's channel bits do not apply.
    - With IDP_PP_SELECT (AMI_ADDR pins), no clock source is modelled, and this is reported.
    - PDAP_STRB_O (a 2 PCLK pulse per word) is not driven.
55. **S/PDIF receiver interrupts** (14-19, figure A-8). The interrupt bits are 0 VALID,
    1 LOCK, 2 NOSTREAM, 3 CRCERROR, 4 NOAUDIO, 5 EMPHASIS, 6 ERROR and 7 STATCNG. Figure A-8
    gives no bit numbers; its right column is read top-down as bits 0-7, like the DPI figure
    A-9 (UART0_TX_INT = bit 0), with the left column as bits 15-8 (the IDP sources).
    - VALID, LOCK, NOSTREAM and EMPHASIS are levels. STATCNG (bytes 0-4 changed since the
      previous block) and CRCERROR are pulses at the block start.
    - Lock comes after one channel-status block (192 frames, 4 ms at 48 kHz) of a declared
      stream on the receiver's current input pin. The real PLL lock time is not given.
    - CRCC is x^8+x^4+x^3+x^2+1, preset to ones, over bytes 0-22 in transmission order. The bit
      order in which byte 23 carries it is UNVERIFIED.
    - Emphasis is read from IEC 60958 byte 0: consumer bits 5-3 non-zero, or professional bits
      4-2 above 001.
    - NOAUDIO (SMPTE 337M detection) and ERROR (parity or biphase) never occur at frame level.
56. **Two SPI slave ports on one set of pins**: SRU2 can route SPIB's CLK, MOSI and DS inputs
    from the same DPI pins as SPI's (A-210).
    - Model: a board transfer on the SPI pins (`spi_slave_xfer`) reaches every port whose clock
      and MOSI inputs trace to the same sources. DS follows the SRU per port.
    - MISO is taken from the port whose MISO output drives a DPI pin buffer; if that cannot be
      decided, from the addressed port.
    - The manual does not discuss two ports driving one MISO line.
57. **DDR2 access timing**: the manual gives register fields and throughput measurements
    (tables 4-32, 4-34, 4-35, 4-37; read-optimisation examples 4-149..4-152), not a cycle
    model. Model, in DDR2 clocks per 32-bit word:
    - Core read issued back to back (in the instruction right after the previous read's data
      returned, no other DDR2 access in between, same row; "any cycle between consecutive
      reads ... results in non-sequential reads", 4-101): 1 when DDR2OPT predicts it (last
      address + DDR2MODIFY) or when it is the second word of the previous read's BL = 4 burst
      (aligned pair); otherwise CL + AL + 6, + 1 with DDR2OPT on (a wrong prediction).
    - Interrupted core read (any cycle in between): CL + AL + 6.5, + 0.5 with DDR2OPT on.
      The half clocks are fitted to Listings 4-9 and 4-12 (a NOP between the reads), not
      derived from a command-level timing; the manual's own figures for the CL = 3 case
      (4-101: 9220 non-sequential, 10262 interrupted with DDR2OPT, labelled core cycles but
      matching DDR2 clocks) differ from this rule by up to 5 %.
    - The core is held for a DDR2 data read or write less its instruction's own cycle (one
      instruction per access gives 1 DDR2 clock per sequential word: Listing 4-8, Listing
      4-4 "2088 core cycles", table 4-35), and so is an instruction fetch (1.5 clocks per
      sequential ISA instruction and CL + 8 per non-sequential one, table 4-37), once per
      instruction: a data access of an instruction fetched from DDR2 waits for the fetch to
      leave the port and gets no second overlap (no HWR figure for that case).
    - Listings 4-8..4-13 (1024 reads, CL 4, tRCD 4, tRP 4) run on the board model within
      5 % (adsp2146x `ddr2_read_optimisation_listings`, board
      `ddr2_read_optimisation_listings_on_the_core`); the residual is the row activations
      at the internal bank changes and a refresh, which the manual's "same page" runs may
      not have had.
    - Not modelled: the bank-boundary restriction of read optimisation (4-100) and SIMD
      reads filling a whole burst with DDR2MODIFY = 2 (4-152).
    - Posted write: 1. DMA word: 1. Any non-read access breaks a read sequence.
    - Instruction fetch: CL + AL + 8 when non-sequential, 1.5 when sequential.
    - Row opening: + tRCD; + tRP (+1 with 8 banks) when another row is open in that internal
      bank. Rows are mapped per DDR2ADDRMODE on 16-bit units.
    - Refresh: every RDIV clocks from the end of power-up. It blocks for tRFC and closes all
      rows.
    - Not modelled: tRAS, tWTR, tRTP, tRRD and tFAW.
58. **Link port service requests: LTRQ vs LRRQ** (HWR 5-9..5-10 vs table A-32, A-64). The two
    sources describe the request bits in opposite directions.
    - Chapter 5: a disabled port whose LACK is driven by an enabled receiver on the other side
      raises the transmit request (LTRQ). A disabled port whose LCLK is driven by an enabled
      transmitter raises the receive request (LRRQ).
    - Table A-32: LTRQ "indicates when another processor is attempting to send", and LRRQ the
      reverse.
    - Model: chapter 5, which describes the mechanism. A word offered to a disabled port sets
      LRRQ there; the other side's receiver becoming ready at a disabled port sets LTRQ.
    - The maker's DSP firmware, run in the simulator, does not depend on the choice. UNVERIFIED on
      hardware.
59. **FIR/IIR: DMAEN set in a later write than EN** (7-51 step 5, 7-59 step 6, 7-78, A-79): the
    programming models set both in one write, and 7-51 names "the enable bit" as the start.
    Whether a unit enabled without its DMA starts when the DMA is enabled is not stated. Model:
    it does not start, and the write is reported.
60. **#lckr-2148x Link port clock ratio on the ADSP-2148x**: `PMCTL.LCKR` (HWR A-10) divides the
    link port clock, and these parts have no link ports (DS-2148x table 2). Model: the field is
    not writable and reads 0. This is inferred; whether the silicon resets it to 10 as on the
    ADSP-2146x is not known.
61. **#ami-2148x AMI bus width on the ADSP-2148x**: the data sheet gives a 16-bit external port
    (tables 2 and 11). Model: `AMICTL.BW` = 01 selects 16 bits, the code of the ADSP-2137x (HWR
    A-22), and 10 is reserved; the code is not confirmed for the 2148x. Only the time of an access
    depends on it.
62. **#loop-rewrite Code rewritten while it is in the pipeline**: three instructions after the
    executing one are fetched already (PGR 4-58), which the boot kernel's `FINAL_INIT` loop relies
    on (loader manual 5-30..5-32, EE-345 listing 7). Model (classic SHARC): inside the innermost
    loop, an instruction rewritten up to three places ahead runs as it was fetched; in straight
    code, in an outer loop's body past the inner one and on the SHARC+ the new word acts at once.
63. **ADSP-21489 SDRAM reset/idle status polarity** (HWR rev 1.1, A-37 table A-15,
    4-158, appendix B). Table A-15 says SDRS=1 means a power-up sequence occurred,
    but appendix B resets SDSTAT0 to 8 and 4-158 says SDRS=1 means initialization
    has not been initiated. Model: the reset value and programming procedure;
    SDRS clears at the dummy access that starts initialization. SDCI follows the
    table's numeric descriptions (0=idle, 1=access), despite its "Idle" name;
    it is asserted during initialization and cleared at completion. Ordinary
    access/refresh SDCI timing and SDSTAT1 bank state are not implemented.
    Initialization timing counts precharge, eight tRFC=tRAS+tRP refreshes and
    two load-mode clocks (4-32..4-42, A-33); extra controller overhead is not
    specified or calibrated. These choices are unverified on silicon.

## sharc

PGR = SHARC Processor Programming Reference rev 2.4, HWR = ADSP-214xx Hardware Reference rev 1.1.
Each item: question, source, choice made.

1. **#rnd32** PGR 3-37 says "default mode (RND32 = 1) ... 40-bit"; table A-1 (A-5) says RND32 = 1
   rounds to 32 bits and MODE1 resets to 0. Model: table A-1.
2. **#abs-flags** ABS Rx: PGR 11-14 sets AN/AC from result/carry; table 3-2 shows AN = AC = 0.
   Model: 11-14 (differs only for 0x80000000 without ALUSAT).
3. **#avg-trunc** Fixed (Rx+Ry)/2 rounding (PGR 11-6) "nearest or truncation": direction for
   negative odd sums not stated. Model: TRUNC = 1 toward zero, TRUNC = 0 nearest even.
4. **#mv-bits** Multiplier MV for fractional results: PGR 11-50 says 33 (signed) / 32 (unsigned)
   upper bits; table A-6 (A-18) says 17 / 16 (the bits above MR1). Model: table A-6. Integer: 49/48.
5. **#mul-round** Multiplier rounding (R modifier, RND): ties go to the even value, for fixed-point
   products too (PGR 3-39). Not specified: MR0 of the rounded 80-bit result. Model: cleared.
6. **#mn** MN "result negative": model bit 79 of the 80-bit result, also for Rn destinations.
7. **#shift-y** LSHIFT/ASHIFT/ROT/BSET/... "by the 32-bit value in Ry" (PGR 11-56) versus the 8-bit
   SHF8 field (PGR 3-23 fig. 3-4). Model: SHF8 (low 8 bits of the fixed field, signed).
8. **#lshift-sv** SV of LSHIFT/ASHIFT: PGR 11-56 "shifted left by more than 0"; table A-6
   "significant bits shifted out". Model: 11-56 (SV = shift count > 0).
9. **#fpack-round** FPACK rounding mode not stated (PGR 11-77). Model: nearest even. The 16-bit
   result is sign-extended into the 32-bit field (#fpack-ext, PGR 3-29 "extends").
10. **#bffwrp-field** `BFFWRP = Rn` register form: which register field holds Rn is not drawn
    (PGR 11-89, table 12-11). Model (sharc-isa and core): the Rx field (bits 7-4).
11. **#recips** RECIPS/RSQRTS seed ROM tables not published (PGR 11-41, 11-43: "8-bit"/"4-bit
    accurate", the index bits and the seed exponent only). Exact hardware tables are unknown
    until probed on silicon. The simulator delegates both seeds to `sharc_isa::seed::{recips,
    rsqrts}` in `open-sharc-toolchain`, which satisfies PGR 11-41 and 11-43 (RECIPS entry =
    2/(a+b) to 23 fraction bits, |seed*x - 1| <= 1/257 < 2^-8; RSQRTS error < 2^-4 with
    exponents -e-1 and -floor(e/2)-1). `open-sharc-toolchain` v0.4.0 uses a 4-bit
    interval-midpoint RSQRTS table; a 7-bit lower-endpoint truncation formula was also
    observed to match the Analog Devices CCES 2.12.1 simulator on ADSP-21371 and ADSP-21489
    (observed with CCES 2.12.1, not in a public manual, not confirmed on hardware). Simulator
    tests assert only the public PGR 11-43 bound and pass with either table.
12. **#cond14** Condition code 14 is BM on ADSP-21368/2146x and SF on ADSP-214xx (PGR table 10-4
    footnote); the ADSP-21469 is both. Model: SF (bit FIFO).
13. **#loop-early** Counter loops: hardware decrements CURLCNTR and pops the loop stack when the
    last instruction is fetched (PGR 4-46, 4-68). Model: at the end of the last instruction;
    differs for reads of CURLCNTR/LADDR in the last four instructions and for NOT LCE branch
    latency (PGR 4-52). The example on PGR 4-52 is itself inconsistent with LCE = CURLCNTR==1.
14. **#arith-loop** Arithmetic DO UNTIL: terminate after the last instruction iff the condition
    holds on the status after the instruction executed three instructions earlier. Derived from
    PGR 4-53 (table 4-15 and example), 4-58 (1/2/3-instruction loops) and loader manual 5-32
    ("condition within the last three instructions -> one final pass"); matches all of them.
15. **#idle-db** PGR 4-22 says an IDLE in a delay slot stays idle until the branch completes;
    the loader manual FINAL_INIT (5-31) relies on IDLE waking, slot 2 (IMASK = 0) executing, and
    the interrupt then being serviced with the branch target pushed. Model: loader manual
    (an interrupt recognized during the slots is serviced after them regardless of later mask
    writes). The slot instruction executes from the pipeline as fetched before IDLE (table 4-12).
16. **#lw-odd** Forced LW at an odd normal-word address: listing 6-1 accesses the aligned pair,
    fig. 7-9 says "two successive rows". Model: aligned pair, U64MA if MODE2.U64MAE. In external
    memory the ADSP-214xx has no LW access (HWR 4-170); what it does there is not stated.
    Model: the ADSP-2146x halts. The SHARC+ manuals name no such restriction: LW works there.
17. **#px-imdw** PX transfers on normal-word addresses are 48-bit regardless of IMDW (PGR 2-11).
    Non-data registers in a 40-bit (IMDW) block: model uses 32-bit accesses.
18. **#imm-ext** VISA <data7> (15b) and <data16> (16b, 17b) extension not stated (PGR 9-56..9-62).
    Model: sign extension.
19. **#t6-nomove** Type 6 without data move: PGR 10-11 draws the move form twice. Model: opcode
    000 00010.
20. **#dual-same-reg** Dual add/subtract with Ra = Rs: which result is kept is not stated. Model:
    the subtraction.
21. **#simd-uncompl-store** SIMD store of a register without complement (PGR 2-13, 6-4, 4-104;
    PRM 7-4): DAG registers (`I`, `M`, `L`, `B`) are shared by PEx and PEy, so a SIMD store
    writes the pre-modify DAG value to both PEx's address and PEy's implicit slot (suppressed
    by long-word accesses and SHARC+ IMDW blocks). Other uncomplemented registers (sequencer,
    system) perform the explicit store only.
22. **#ustat-px** `PX = USTAT1` loads PX1 = USTAT1 and PX2 = USTAT2 (PGR 2-16, in the SIMD
    section). Model: not modelled; PX = USTAT1 duplicates USTAT1 into both halves.
23. **#stkyy-reset** STKYy reset value shown as 0x05400000 (stack empty bits) although the stack
    bits live only in STKYx (PGR A-23). Model: STKYx carries them; STKYy holds only PE flags.
24. **#inf-av** Float operations with an infinite operand and infinite result: AV (overflow) not
    stated. Model: AV only for overflow produced by rounding a finite result.
25. **#revpid** REVPID value of the part (PGR A-46, HWR 24-31): reads 0.
26. **#circ-l0** With CBUFEN set and L = 0 (the sharc-cc stack pointer I7), PGR 6-23 gives the
    circular update equations without saying whether a zero length wraps (which would also set
    CB7S/raise CB7I on every update). Model: L = 0 is a linear buffer, for post-modify and MODIFY.
27. **#fetch-block** (sharc-wcet item 1) A DM-bus data access to the internal block the sequencer
    fetches from: PGR 4-83 ("Block Conflicts": multiple accesses to the block from which the
    instructions are executed; "block conflicts are not cached") and 7-20 rule 1 (DM before PM,
    the PM access in the second cycle) imply one extra cycle; neither gives the cycle or which
    fetch. Model: one cycle when the DM access's block equals the block of the fetch of n+2 (the
    sequential fetch, as for the PM-bus conflict of 4-80), internal code only, whatever the cache
    holds. HWR rev 1.1 states only the DMA case (3-43).
28. **#dxe** [ADI EE-110](https://www.analog.com/media/en/technical-documentation/application-notes/EE-110.pdf)
    p. 1 and the [CCES Linker and Utilities Manual](https://www.analog.com/media/en/dsp-documentation/software-manuals/cces-linkerutilities-manual.pdf)
    rev 2.3 ch. 8 describe ELF executables and memory maps. Neither specifies the byte layout
    of `AnonADI` (`0x70000002`), `segmentInfo` (`0x70000003`) or big-endian word strides.
    Observed with Analog Devices CCES 2.12.1, not in a public manual, not confirmed on
    hardware. `crates/sharc/src/elf/dxe.rs` resolves the target processor and SRAM bounds via
    `sharc-chip`, rejects unknown tags, widths, strides or ambiguous NOBITS sections with clear
    errors, and holds no vendor code, tables or files.
29. **#clip-minimum** Rn = CLIP Rx BY Ry (PGR 11-22) speaks of the absolute value of an operand,
    which 32 bits do not hold for 0x80000000; it does not say what happens then. For ABS (11-14) the
    manual names an overflow there. Model: the magnitude is 2^31, so CLIP 0x80000000 BY y gives -|y|.
    If the magnitude wraps on the chip, the result is 0x80000000. Software should not depend on it.

## sharc: SHARC+ core (ADSP-2156x, `plus` module)

Sources: SHARC+ Core Programming Reference rev 1.5 ("PRM"), ADSP-2156x data sheet rev D
("DS-2156x"). The SHARC+ core is selected with `Sharc::set_cpu`; the ADSP-2146x is unchanged.

1. **#sp-dag-stall DAG load-to-use stalls**: PRM table 4-38 gives 4 cycles (5 with a
   condition set just before); table 4-44 lists ADSP-SC58x with the 5-stage parts (2 cycles,
   same register number in the same DAG). Model: table 4-38, as the shared machine model
   (sharc-isa `machine::SharcPlus`).
2. **Stall rules not modelled yet**: table 4-42 rows on returns into loop ends,
   loop-stack changes before branches and CALL/RTS targets; table 4-35 row 3 (conditional store
   to load) and the DMA block conflict beyond the 2146x model; SREG/SYSCTL effect latency
   (table 4-42 rows 6-7 are charged as instruction costs from the shared model, 5 per
   MODE1/MODE2/CMMR_SYSCTL write and 0 for PEYEN alone, not as a distance-dependent stall);
   the 0-4 stalls of a core MMR access (table 4-43); the "+1 with sign extension"
   notes of tables 4-38/4-40; ASTAT writes as condition source (+1); the
   restricted-sequence interrupt RINSEQI.
3. **Overlapping stalls**: the tables give each hazard alone. Model: an instruction waits for
   its latest operand (the stalls of different causes overlap, they do not add); flushes add.
4. **64-bit float, PRM silent**: the AF flag (model: set, as for 40-bit float ALU operations);
   multiply rounding and overflow (model: as additions, MODE1.TRUNC, +/-infinity or NORM.MAX);
   the payload of a NaN result of a multiply with a positive NaN input (model: all ones with
   the sign cleared, PRM 23-2 gives only the sign); the MR register after a 64-bit multiply
   ("not valid", PRM 23-2; model: unchanged); `-0` results of exact cancellation (model: +0).
5. **Byte space**: modelled for L1, L2 and DMC0 (DS-2156x tables 2, 3, 6: byte address = 4 x
   normal word address in L1/L2; DMC0 byte 0x80000000 + 4k = normal word 0x10000000 + k) and the
   system MMRs (figure 4, 0x30000000-0x3FFFFFFF: SEC0 and DMC0 registers, aligned 32-bit words;
   other SMMRs read 0, reported): byte, short, normal and long-word accesses at the alignments of
   PRM table 6-13 (unaligned SISD accesses span words), SIMD pairs at the next location (PRM 7-4
   item 5); 40-bit (PX or IMDW) normal-word accesses (table 6-3, read as: the 48-bit location of
   the byte address's normal word; the table's `3/2 x ... << 2 + wordoffset` formula only works
   with the word offset counted in shorts); bit-reversed accesses of I0/I8 (table 6-2: space
   test on the reversed index, modifier and length scaled down). Not modelled (reported): `(bw)`/`(sw)`
   accesses in byte space to a block with IMDW (table 6-3 rows 3-6 add "+ 2" bytes, unclear), 40-bit
   accesses off a normal-word boundary, DMC0 bytes 0xA0000000-0xBFFFFFFF (no word alias), the
   mapped I/O windows (table 5). Model choice for table 6-2's `MODIFY (nw)` bit-reverse row,
   which scales the modifier down but the length up (`Ln << 2`): not used (MODIFY scaling of a
   bit-reversed index follows the unscaled MODIFY path). ILAD (PRM table 6-12) is raised for
   `(bw)`/`(sw)` outside byte space (the access is then a normal-word access: "the access
   ignores the size information", 6-10), `(lw)` in short-word space, MODIFY `(sw)` outside byte
   space and `(nw)` in long/short-word space, B2W/W2B in long/short-word space and B2W of a byte
   address without a word equivalent. A word pointer's B2W and a byte pointer's W2B keep the
   value (table 6-4). The unaligned-access interrupt IICDI (table 6-13, MODE2.U64MAE) and the
   illegal-opcode interrupt are reported, not raised.
6. **#sp-ivt Vector table location**: PRM table 30-8 p. 30-12 prints the L1 IVT address as
   "0x900000"; model: ISA 0x90000, the start of L1 block 0 (as the toolchain's
   mem/adsp21569.mem). With EIVT alone it is in L3, ISA 0x400000 (table 30-8 p. 30-11); with
   both bits, which table 4-47 leaves out, L1 ("regardless of the booting mode", 4-73). Without
   either the table is in the L2 boot ROM (table 4-47), not modelled: the L1 address is used,
   and a program that writes such a value is reported. Interrupts the 2146x has and the 2156x does not (IRQ
   pins, peripheral P0I-P18I, SPERRI) are not latched on a SHARC+ core. The SEC behind SECI is
   modelled (#sp-sec).
7. **Exclusive accesses** on the ADSP-2156x: PRM 9-4 documents semaphores for the SC57x/SC58x/
   SC59x only, and 9-5 says a failed exclusive access sets AZ while table 4-20 says success
   sets it. Model: a plain access that succeeds (AZ set), reported.

8. **#sp-btb BTB details**: the set index (model: low 7 bits of the branch address), a new
   entry's counter (model: 2 after a taken branch, 1 after a not-taken one), RTS (model: the
   hardware return prediction is always right, 2/0), the masking rules of PRM 4-13 other than
   3b (branches in the last three loop instructions) and JUMP (CI). SHBTB_CFG resets to 0 (table
   31-1), and its DIS bit "disables BTB operation" (table 31-2), while PRM 4-12 says the BTB is
   "disabled by clearing the SHBTB_CFG.DIS bit"; model: enabled at reset, DIS disables it. Table 4-4 row 5 ("Conditional Taken Taken HIT 6/4") is read as a wrong predicted
   target (PRM 4-11: found at M1, F1-D2 flushed).
9. **#sp-l2-latency L2 access time**: not published. Searched: ADSP-2156x Hardware Reference
   L2 chapter ("Read/Write Latency and Throughput" p. 8-5: only +2 SYSCLK for a sub-word ECC
   access and the DMA rate under conflict), EE-447 (placement advice, no cycle counts), the
   DS-2156x timing tables. Model: `plus::ext::MemTiming`, every estimate in that one struct and
   marked ESTIMATE (REQ-SIM-107): uncached read 20 core cycles (data and instruction), posted
   write 4, line fill or write-back 40, system MMR read 20 / write 4. Core MMRs other than
   CMMR_SYSCTL (#sp-sysctl), SHBTB_CFG, SHL1C_CFG and SHDBG_SECI_ID read 0 (reported).
10. **#sp-caches L1 caches**: modelled (PRM chapter 8): I-cache and DM/PM caches, 2-way,
    64-byte lines, LRU, sizes from SHL1C_CFG, way locking, write-back data caches, cross-check
    hits (2 cycles), full invalidation and write-back invalidation by SHL1C_CFG (invalidation
    "about 32 cycles", PRM 8-12; write-back of each dirty line at the line write-back time). The
    I-cache keeps its own copy of each line (stale code until ICAINV). A fetch looks up the lines
    of six bytes (an ISA word or three VISA parcels; a VISA instruction shorter than three parcels
    at a line end may fill the next line early). Not modelled: range registers (range locking,
    non-cacheable and write-through ranges, range invalidation and the FLUSH instruction, which
    sharc-isa does not decode), the type-1 rule for both buses missing on one line (p. 8-8), the
    eight-cycle misaligned data hit (p. 8-8), the prefetch buffer (PFB, 8-13; its CMMR_SYSCTL bits
    are kept and reported), the
    cache fast ISR option (FISREN), the PFM counters other than the I-cache hit/miss counts kept
    in `ICache`, the twelve-instruction rule after an SHL1C_CFG write (8-9), the D-caches being
    allowed only together with the I-cache (enabling them alone is accepted), the L1 space the
    caches take (the toolchain's mem/adsp21569.mem leaves it out), 40-bit data in the D-caches
    ("D-cache does not support 40-bit floating point data", 8-7: cached like other data).
11. **#sp-dmc-latency DDR3 behind DMC0**: the DDR3 timing comes from DMC_TR0/TR1/MR/MR1 (CL,
    AL, tRCD, tRP, tREF, tRFC) once DMC_STAT.INITDONE is set; the crossbar round trip
    (`MemTiming::dmc_fabric`, ESTIMATE 30 core cycles), DCLK (`dclk_hz`, ESTIMATE 500 MHz) and the
    timing before initialisation (`ddr_default`, ESTIMATE DDR3-1066: CL 7, tRCD 7, tRP 7, tREF
    3900, tRFC 130 DCLK; reported) are estimates. Refresh is placed at the end of each tREF
    interval (estimate). A word costs one BL8 burst (4 DCLK), a line four; reads add CL + AL,
    posted writes cost `l2_write` and open their row. HWR conflicts: table 9-3's caption says
    bank interleaving is DMC_CTL.ADDRMODE = 1, the register description and 9-9 say 0; model: 0
    = bank interleaving (table 9-3), 1 = page interleaving (table 9-4). The 4 Gbit rows the
    tables leave out follow the neighbours (bank 28:26). DMC_CTL commands complete at once. Not
    modelled: the efficiency controller, read data buffer, priorities, postponed refresh,
    closed-page per bank, self-refresh and power-down. DMC size: `SysMem::with_dmc_bytes`
    (default 512 MByte).
12. **#sp-sec SEC0**: the interrupt part (HWR chapter 6) for the one SHARC+ core: SSI
    (SCTL/SSTAT), SCI 0 (CCTL, CSTAT, CPND, CACT, CPMSK, CGMSK, CPLVL, CSID), GCTL, RAISE, END;
    acknowledge through SEC_CSID0 or SHDBG_SECI_ID. Model choices: SEC_CPMSK blocks sources whose
    priority value is above the mask ("mask interrupts below the specified level"; reset 0xFF
    passes all); SEC_CGMSK masks a source whose GRP bits meet the mask; the request is a level
    re-latched into IRPTL.SECI while SECI is neither latched nor in service; a higher-priority
    source arriving before the acknowledge does not replace SEC_CSID. Not modelled: SECI
    self-nesting (MODE2.SNEN, PRM 4-74), the fault interface, locks, NMI/WFI options, CHID,
    edge/level source sensitivity (every assertion latches), the delay of the SEC path.
13. **#sp-pm-conflict PM-bus / instruction-fetch conflict** (REQ-SIM-108): the SHARC+ keeps the
    SHARC instruction-conflict cache: 32 entries, 16 sets by address bits 3-0, two entries, LRU,
    MODE2.CADIS/CAFRZ (PRM pp. 4-48..4-50, figure 4-9; table 1-1 "Conflict cache 32 entries:
    Yes" for ADSP-SC5xx/215xx; DS-2156x "Instruction Conflict Cache"), and a miss costs one stall
    (table 4-35 row 1). Only the distance changes with the 11-stage pipeline: the access
    conflicts with the fetch of n+5 (text p. 4-48), not n+2. Ambiguities: (a) table 4-19 labels
    the instruction after the PM access "n", which would make the fetch n+6; the text and the
    note under the table ("stores the fetched instruction (n+5)") are followed. (b) The table
    assumes sequential execution; F1 matches the fetch address against the cache (table 4-1), so
    the model takes n+5 on the fetched path: through pending delay slots and back to the top of
    the innermost loop while it goes back (counter loops by their count; arithmetic and FOREVER
    loops are taken to go back); branches not yet resolved and outer loops are looked through
    sequentially. (c) Table 1-1 "Conflict cache ext. instruction fetch: No": code outside L1
    has no conflict (as for the ADSP-2146x model, internal code only). (d) Under VISA the F1
    fetch is a 48-bit word of up to three parcels (table 4-1 note); the model counts five
    instructions. (e) The DM-bus fetch-block conflict (#fetch-block) uses the same n+5 fetch on
    the SHARC+ (PRM 7-13: core DM access priority 2 over instruction fetch priority 4; the PRM
    gives no cycle). The 1-cycle miss stall itself is not ambiguous, so the conflict stays
    (conservative); the biquad reference's 34 PM accesses per 40-instruction loop exceed the
    cache under every reading.
14. **#sp-xfer Register transfer of a fresh two-cycle result** (REQ-SIM-109): PRM table 4-43 row
    1 delays a floating-point compute or multiplier result moved to "any register outside the
    relevant PE" by one cycle. Model: a transfer to a data register of the same PE (R to R, S to
    S) is not delayed; to the other PE (R to S, S to R, the `Rd <-> Sc` swap) or out of the
    register file it is. The result tracking is shared by both PEs (PEx numbering), so in SISD
    a transfer from Sn after a compute wrote Rn is delayed too (conservative).
15. **#sp-sysctl CMMR_SYSCTL** (0x30024, reset 0; PRM table 30-8 pp. 30-10..30-12): modelled are
    IMDWBLK0-3 (bits 9-12: 40-bit data-register accesses to L1 block 0-3), IIVT and EIVT
    (#sp-ivt). SRST, the prefetch buffer bits (13-16), ACC_INT_EN, DIS_CCLKG, L1_SD_EN and
    SMCFIFO read back and are reported when set. Model choices where the PRM is silent or
    unclear: (a) reserved bits read 0 and setting one is reported. (b) Effect latency: the PRM
    states one cycle for SRST only and shows one NOP after an IMDW change (6-21); model: every
    IMDW bit acts from the second instruction after the write, and that instruction's five
    stalls (table 4-42, "SREG or SYSCTL update to N+2 instruction") are charged to the write.
    Whether they also hit an instruction that does not access memory is not stated. (c) "SIMD
    accesses to a bank with the IMDW bit set results in the explicit access occurring
    irrespective of the size of the access only" (6-22, 7-8 item 6): applied to normal-word and
    byte space, for every register; short-word space keeps its implicit access, as the text only
    names extended-precision accesses "in normal word space". A broadcast load still loads both
    registers. (d) Byte pointers in a 40-bit block: 7-7 item 1 scales modifiers by 6 ("6 bytes
    per word"), table 6-3 by 4 (`mod << 2`); model: 4, table 6-3. (e) The names "IMDWBLK0 and
    IMDWBLK3" on 7-4, 7-7 and 7-10 are read as the range 0 to 3 of table 30-8. (f) Registers
    outside the data register file move 32 bits in a 40-bit block, as #px-imdw.
