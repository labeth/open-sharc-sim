# open-sharc-sim

An instruction-exact, cycle-approximate simulator of the Analog Devices SHARC DSP family, written
in Rust from the public manuals: the ADSP-2146x (ADSP-21469) core and its on-chip peripherals,
and the SHARC+ core (ADSP-2156x). It is the simulator the open SHARC toolchain
(`open-sharc-toolchain`) tests its assembler, linker, compiler and loader against, and it can be
embedded in a larger board simulation through its bus traits.

| crate | what |
|---|---|
| `crates/sharc` | the SHARC core: computation units, register files, DAGs, sequencer, interrupts, internal memory, SHARC+ (`plus`), reference interpreter, predecoded blocks and a Cranelift loop JIT, GDB and DAP debug servers, profiler |
| `crates/adsp2146x` | ADSP-2146x on-chip peripherals (IOP space): DMA, SPI, SPORTs, SRU, PCG, ASRC, S/PDIF, UART, TWI, link ports, timers, the external port (DDR2/AMI), FIR/IIR accelerators |
| `crates/sim-core` | time base, clocks, event scheduler and the signal types chips exchange (MIT) |
| `crates/sharc-tools` | `sharc-dis` (disassembler), `sharc-dbg` (run and debug an executable), `sharc-runlog-diff` (lockstep log comparison) |
| `crates/repo-policy` | tests that check this repository against its own rules |

Status: early. See `docs/architecture.md`, the crate READMEs and `docs/open-questions.md`.

## Building

The instruction set (decode, encode, disassembly) and the object format live in the toolchain
and are used by path: check out `open-sharc-toolchain` next to this repository.

    git clone <url>/open-sharc-toolchain
    git clone <url>/open-sharc-sim
    cd open-sharc-sim && cargo test --workspace

Provenance rules: `CONTRIBUTING.md`. License: GPL-3.0-or-later (`LICENSE`), except
`crates/sim-core`, which is MIT (`LICENSES/MIT.txt`) so that MIT code can link it.
