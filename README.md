# open-sharc-sim

A simulator of the **Analog Devices SHARC** family of digital signal processors (DSPs), written
in Rust from the public manuals. It runs SHARC programs on an ordinary PC, instruction for
instruction, and tells you what they computed and how many cycles they took.

Two chips are simulated:

| chip | what is simulated |
|---|---|
| ADSP-2146x (e.g. ADSP-21469) | the SHARC core and its on-chip peripherals: DMA, SPI, serial ports, the signal routing unit, timers, the external memory port, the FIR/IIR accelerators and more |
| ADSP-2156x (e.g. ADSP-21569) | the SHARC+ core |

## Why this exists

Writing software for a DSP usually means flashing a board and watching it from the outside.
A simulator lets you run the same program on your PC instead: step through it, look at every
register, measure every stall, and run thousands of tests in seconds without hardware.

It is the test bench of the open SHARC compiler,
[open-sharc-toolchain](https://github.com/labeth/open-sharc-toolchain): every program that
compiler produces is checked here. Both projects read the instruction set and the machine's
timing from one shared description, so the compiler's idea of a cycle and the simulator's
cannot drift apart.

**Instruction-exact** means every instruction produces exactly the result the chip would,
including its floating-point rounding, saturation and flags. **Cycle-approximate** means cycle
counts follow the manuals' pipeline and memory rules closely (stalls, bus conflicts, hardware
loops, branch costs), but they are a model, not a measurement of silicon.

## What you can do with it

- **Run and debug a program** with `sharc-dbg`, on both chips: breakpoints, stepping,
  registers, memory, disassembly, backtraces.
- **Debug from an editor**: `sharc-dbg --dap-stdio` speaks the Debug Adapter Protocol (VS Code
  and others), and the core has a GDB remote stub.
- **Measure**: `sharc-dbg --profile` prints cycles, where stalls come from, and the cost of each
  function and hardware loop; `--folded FILE` writes a flame-graph input.
- **Disassemble** an executable with `sharc-dis`.
- **Embed it** in a larger simulation: the core talks to memory and peripherals through Rust
  traits, so you can put it on a board model of your own.

## Getting started

You need [Rust](https://rustup.rs) (stable) and git. The instruction set and the object format
live in the toolchain repository and are used from there, so check both out side by side:

```sh
git clone https://github.com/labeth/open-sharc-toolchain
git clone https://github.com/labeth/open-sharc-sim
cd open-sharc-sim
cargo build --release          # sharc-dbg, sharc-dis land in target/release/
cargo test --workspace         # optional: the simulator's own tests
```

### Run a program

Build a program with the toolchain (its README has the full example):

```sh
../open-sharc-toolchain/target/release/sharc-build -o gain.ldr gain.c    # also writes gain.elf
```

Then run it, stop at `main`, run to its end and print a variable:

```text
$ target/release/sharc-dbg gain.elf
(sharc) b _main
(sharc) c
(sharc) finish
(sharc) p result
(sharc) result @ 0xb2035 = 0x41900000 (fix 1099956224, flt 18)
(sharc) q
```

The ELF file has no variable types, so a value comes with both readings: as an integer and as a
float. Type `help` for the full list of commands.

Or measure it:

```text
$ target/release/sharc-dbg --profile gain.elf
cycles: 427 executing (238 instructions), 0 interrupt entry, 0 idle
stalls: branch 131 dag 4 mode 4 loop 2 iop 1 hazard 47 memory 0 ...
functions (cycles, instructions, stalls):
  ...
```

### Which chip

The ELF file says which processor it was linked for, and `sharc-dbg` runs it on that one, in every
mode (command line, `--profile`, `--dap-stdio`, `--dap-port`). `-mcpu=adsp-2146x` or
`-mcpu=adsp-2156x`, the toolchain's option, overrides it. `sharc-dis` reads raw code, so it needs
the option for SHARC+ code (the default is the ADSP-2146x).

| | ADSP-2146x | ADSP-2156x |
|---|---|---|
| core clock (`--cclk HZ` changes it) | 450 MHz | 1 GHz |
| breakpoints, stepping, call stack, registers, profile, DAP | yes | yes |
| disassembly | ISA and VISA | ISA and VISA with the SHARC+ instructions |
| memory | internal | L1, L2 and DDR3, by word and by byte address; the SEC0 and DMC0 registers |
| native 40-bit data (`-fdouble=40`, `<sharc40.h>`) | yes | yes |
| peripherals | none: `sharc-dbg` runs the core alone | none |
| speed | fast path and JIT | reference interpreter only, so slower |

`sharc-dbg` has no external DDR2 for the ADSP-2146x: a program with data or code there does not
load. The 64-bit floating-point values of the ADSP-2156x are shown as their two 32-bit registers
or words.

### 40-bit data

`x` and `p` show native 40-bit data (`DOUBLE_DM`, `DOUBLE_PM`) as 40-bit values without being
asked, and a DAP client reads it as 6 bytes a value, the value in the upper 5. An ordinary
`double` of a `-fdouble=40` program takes two words; `p` adds its value when the variable's
size and contents fit one, and `x NAME N f40` shows N of them:

```text
(sharc) p x
(sharc) x @ 0xe0000 = 0x3f80000000 (fix 1065353216, flt 1), first of 3 words
(sharc) p tenth
(sharc) tenth @ 0xb0130 = 0xcd000000 (fix -855638016, flt -134217730), first of 2 words, as double 0.1
```

## Repository map

| crate | what |
|---|---|
| `crates/sharc` | the SHARC core: computation units, register files, address generators, sequencer, interrupts, internal memory, SHARC+ (`plus`), a reference interpreter, a fast path (predecoded blocks and a Cranelift loop JIT), the GDB and DAP debug servers and the profiler |
| `crates/adsp2146x` | the ADSP-2146x on-chip peripherals: DMA, SPI, serial ports, signal routing unit, PCG, ASRC, S/PDIF, UART, TWI, link ports, timers, external port (DDR2/AMI), FIR/IIR accelerators |
| `crates/sim-core` | time base, clocks, event scheduler and the signal types chips exchange (MIT) |
| `crates/sharc-tools` | `sharc-dbg` (run and debug), `sharc-dis` (disassembler), `sharc-runlog-diff` (compare the fast path against the reference interpreter, instruction by instruction; ADSP-2146x only, the SHARC+ core has no fast path) |
| `crates/repo-policy` | tests that check this repository against its own rules |

More detail: `docs/architecture.md`, the crate READMEs, and `docs/open-questions.md` for what is
not modelled yet.

## Corrected results

Until 25 December 2026 the simulator had two errors. Results of programs that they concern
should be run again.

- **One instruction loads and stores the same word, one over DM and the other over PM.** The simulator
  did the PM access first; by the manual the DM access comes first (ADSP-2146x: Programming Reference
  7-20; ADSP-2156x: 7-13 and 7-14). So such a load got the wrong one of the two words, and faults in a
  program or a compiler could stay hidden. `SHARC_SAME_WORD=1` reports every such instruction of a run.
- **An interrupt on the ADSP-2156x.** Every interrupt except EMUI and RSTI saves MODE1 and the
  arithmetic flags there (4-9 and 4-73). The simulator did so only for the IRQ pins and the core timer,
  which is right for the ADSP-2146x only. After another handler returned, the program could go on with changed
  flags, or without SIMD.

Neither point has been checked on a chip. `crates/sharc/tests/dual.s` asks a chip about the first.

## Status

Usable and tested, still young. The ADSP-2146x core and peripherals are the most complete;
the SHARC+ core runs the toolchain's programs and its timing model continues to be refined.
Contributions are welcome: please read `CONTRIBUTING.md` first, because everything here must come
from public documentation.

## Licence

GPL-3.0-or-later (`LICENSE`), except `crates/sim-core`, which is MIT (`LICENSES/MIT.txt`) so that
MIT code can link it. Nothing from the simulator ends up inside the programs you build.

SHARC, SHARC+ and Analog Devices are trademarks of Analog Devices, Inc. This project is not
affiliated with or endorsed by Analog Devices.
