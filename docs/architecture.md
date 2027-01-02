# Architecture

- `sim-core`: the time base (picoseconds, `Ps`), clocks, the event scheduler (`sched`) and the
  signal and port types chips use to talk to each other (`signal`, `usb`, `serial_flash`).
  It has no dependencies, so any chip model or board can use it. It is MIT.
- `sim-board`: what simulated boards share beyond time and signals: the pins that a chip has driven
  (`driven`), a state as text for comparisons (`snaptext`, feature `snapshot`) and the SD card on a
  bus (`sd`). It is GPL-3.0-or-later and thus apart from `sim-core`.
- `sharc-chip`: the single data-driven description (`Chip`, `ChipSpec`) of every simulated SHARC
  processor — internal SRAM/ROM blocks, IVT bases, ISA and condition-code differences, PLL/clock
  tables, external memory controller parameters, peripheral presence/masks and boot modes — each
  value citing its public manual, or the open question where the manual does not settle it. Adding a further ADSP-213xx or ADSP-214xx part requires one
  new `Chip` variant, one `ChipSpec` table entry in `crates/sharc-chip/src/specs.rs`, and tests.
- `sharc`: one SHARC core with its internal memory, driven by `ChipSpec`. The core reaches
  everything outside itself through the `SharcBus` trait (IOP space, external memory, DMA,
  interrupt lines); a board or a stand-alone harness implements it. Three execution tiers
  (reference interpreter, predecoded blocks, loop JIT) give the same architectural state and
  cycle count.
- `adsp2146x`: the classic SHARC on-chip peripherals (ADSP-21371, ADSP-21469, ADSP-21489),
  parameterized from `ChipSpec`, behind `CoreLink`. A board joins `sharc` and `adsp2146x` and
  wires their pins outside the core crates.
- `sharc-tools`: command-line front ends over the core (disassembler, debugger, generic classic
  board adapter, lockstep diff of the classic SHARC tiers).

The instruction set as data (`sharc-isa`) and the ELF object format (`sharc-obj`) come from
`open-sharc-toolchain` by path dependency; its assembler, linker and compiler build the test
programs (dev-dependencies). The toolchain in turn uses this simulator to run what it builds.

The engineering model is in `model/`: requirements, units, state machines and decisions. Code names the requirement
it realizes with `TRLC-LINKS`. open-helix-sim builds on these crates and its model on this one; a requirement that
both realize has the same identifier and text in both.
