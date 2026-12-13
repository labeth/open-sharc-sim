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

- **Run and debug a program** with `sharc-dbg`: breakpoints, stepping, registers, memory,
  disassembly, backtraces.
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
(sharc) result @ 0xb2035 = Some(41900000)
(sharc) q
```

`0x41900000` is 18.0 as a 32-bit float. Type `help` for the full list of commands.

Or measure it:

```text
$ target/release/sharc-dbg --profile gain.elf
cycles: 427 executing (238 instructions), 0 interrupt entry, 0 idle
stalls: branch 131 dag 4 mode 4 loop 2 iop 1 hazard 47 memory 0 ...
functions (cycles, instructions, stalls):
  ...
```

## Repository map

| crate | what |
|---|---|
| `crates/sharc` | the SHARC core: computation units, register files, address generators, sequencer, interrupts, internal memory, SHARC+ (`plus`), a reference interpreter, a fast path (predecoded blocks and a Cranelift loop JIT), the GDB and DAP debug servers and the profiler |
| `crates/adsp2146x` | the ADSP-2146x on-chip peripherals: DMA, SPI, serial ports, signal routing unit, PCG, ASRC, S/PDIF, UART, TWI, link ports, timers, external port (DDR2/AMI), FIR/IIR accelerators |
| `crates/sim-core` | time base, clocks, event scheduler and the signal types chips exchange (MIT) |
| `crates/sharc-tools` | `sharc-dbg` (run and debug), `sharc-dis` (disassembler), `sharc-runlog-diff` (compare the fast path against the reference interpreter, instruction by instruction) |
| `crates/repo-policy` | tests that check this repository against its own rules |

More detail: `docs/architecture.md`, the crate READMEs, and `docs/open-questions.md` for what is
not modelled yet.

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
