# sharc: ADSP-2146x (ADSP-21469) SHARC core

Instruction-exact model of the SHARC core of the ADSP-21469: computation units, register files,
DAGs, program sequencer, interrupts, core timer and the internal memory, with a run API for the
board, a trace hook and breakpoints. The instruction set as data (decode/encode/disassembly)
lives in `open-sharc-toolchain/crates/sharc-isa` and is shared with the open toolchain.

Sources: SHARC Processor Programming Reference rev 2.4 (PGR), ADSP-214xx Hardware Reference
rev 1.1 (HWR), ADSP-21467/21469 data sheet rev B (DS), VisualDSP++ 4.5 Loader manual. Every
behaviour cites its page in the code. Ambiguities: `docs/open-questions.md` ("sharc").

## Modelled

| area | what | source |
|---|---|---|
| data registers | R/S 0-15, 40 bits, alternates (SRRFL/H), PX/PX1/PX2 alignment, neighbour pairs | PGR ch. 2 |
| ALU | all fixed/float ops, AZ AV AN AC AS AI AF CACC, sticky AUS AVS AOS AIS, ALUSAT | PGR 11-2..11-48, tables 3-2/3-3 |
| float | 40-bit and RND32 32-bit, nearest-even/TRUNC, denormal flush, NaN all ones, Inf/NORM.MAX | PGR 3-37..3-39 |
| multiplier | 80-bit MRF/MRB (SRCU), mod1/2/3, SAT, RND, MR moves, float multiply, MN MV MU MI | PGR 3-13..3-20, 11-49..11-67, A-18 |
| shifter | shifts, rotate, bit ops, FDEP/FEXT, EXP, LEFTZ/O, FPACK/FUNPACK, bit FIFO | PGR 3-21..3-32, 11-56..11-91 |
| multifunction | MUL+ALU, dual add/subtract, MUL+dual, register constraints, ORed flags | PGR 3-33, 11-92, 12-13..12-18 |
| SIMD | PEYEN, per-PE conditions, implicit transfers (+1 NW, +2 SW), complement registers, broadcast (BDCST1/9), AND for branches/loops, OR for post-modify | PGR 3-40, 4-94..4-108, 6-25..6-28 |
| DAGs | I/M/L/B and alternates, pre/post modify, circular buffers (CBUFEN, CB7/CB15), bit reverse (BR0/BR8, BITREV), MODIFY/enhanced forms, LW neighbour pairs | PGR ch. 6 |
| memory | 21469 map (4 blocks, ROM/reserved faults), LW/NW/48-bit/SW aliasing with column rotation, IMDW 40-bit, SSE, forced LW (aligned pair, U64MA) | PGR ch. 7, DS table 3 |
| sequencer | ISA/VISA fetch, delayed branches (2 slots, atomic), CALL/RTS/RTI, indirect and PC-relative, PC/loop/status stacks with flags and SOVFI, PUSH/POP, LA/CI/LR, CJUMP/RFRAME, IDLE, EMUIDLE | PGR ch. 4, ch. 9 |
| loops | counter loops (LCNTR/CURLCNTR, 2^32 for 0), arithmetic loops (3-back rule), FOREVER, nesting | PGR 4-44..4-78 |
| latency | one-instruction effect latency of MODE1/2, MMASK, IRPTL, IMASK, IMASKP, LIRPTL, ASTAT, STKY, FLAGS, SYSCTL; PCSTKP | PGR tables A-10, A-11 |
| interrupts | IRPTL/LIRPTL/IMASK/IMASKP, IRPTEN, NESTM, IVT RAM/ROM (IIVT), status push with MMASK (for IRQ/timer; for every interrupt of a SHARC+ but EMUI and RSTI, PRM 4-9, 4-73), latch clearing in service, level and one-shot requests, IRQ0-2 edge/level (MODE2, SYSCTL IRQxEN), interrupts recognized in delay slots served after them, boot idle | PGR 4-26..4-43, app. B, HWR 24-25 |
| timer | TCOUNT/TPERIOD, TMZHI+TMZLI | PGR ch. 5 |
| core IOP | SYSCTL, BRKCTL, breakpoint/emulation register storage; SHARC+: CMMR_SYSCTL (IMDWBLK0-3, IIVT, EIVT; the other bits are kept and reported, open question #sp-sysctl) | PGR table A-19, PRM table 30-8 |

## Cycle model and accuracy per instruction class

Every instruction costs one cycle plus stalls, reported per cause (`exec::Cost`: branch, dag,
mode, loops, iop, hazard) through the `TraceEvent::Retired` trace event and the profiler. Rules
and their basis (PGR 4-109..4-120, 7-9, table 7-2):

| class | modelled cycles | accuracy statement |
|---|---|---|
| compute (ALU, multiplier, shifter, multifunction), register moves, immediate loads | 1 | exact for internal memory; +1 when both multiplier operands come from the previous ALU/multiplier result, +1 for a fixed-point operand after a float multiply (4-111, 4-118) |
| internal memory access (types 1, 3, 4, 6, 14-16) | 1; +1 DM and PM to the same block; +2/+1 after a DAG register load used for addressing | exact per the documented rules; DMA/core block conflicts not modelled (bound: +1 per conflicting cycle) |
| IOP access | core register read 2, peripheral read 8, write 1, back-to-back peripheral writes +1 | PGR table 7-2 best case; positive/negative PCLK edge (+1) and buffer hangs (via `iop_stall`) |
| external memory access, external instruction fetch | 1 | not modelled: DDR2/AMI latencies belong to the external port (bound: tens of cycles per access) |
| branches, calls, returns | +3 (non-delayed), +1 (DB); conditional branch after a compute +1, multiplier flag after a multiply +2; return into a loop end +1; JUMP (LA) +1 | exact per tables 4-5..4-8, 4-55 |
| DO UNTIL, loops | counter loops of 1, 2, 4 instructions +1 at set-up; arithmetic loop exit +2 | short counter loops with fewer than the minimum iterations (table 4-16) lose up to 3 more cycles: not modelled |
| MODE1/MODE2 writes, PUSH/POP STS | +1 | exact (A-34) |
| interrupt entry | 4 (+1 for IRQ0-2 pins); IDLE wake per the same entry | the 5-cycle IDLE release and the delayed-processing windows (4-39) are approximated by the entry cost |
| instruction cache for external fetches (PGR 4-82) | hit: no external access; miss: the fetch wait from `ext_wait` | modelled: 16 sets x 2 entries, LRU, MODE2 CADIS/EXTCADIS/CAFRZ, FLUSH CACHE |
| PM-bus data access from internal code (conflict with fetch n+2, PGR 4-80) | miss: +1 and n+2 loaded into the cache; hit: 0 | modelled with the same 32-entry cache (CADIS: always +1; CAFRZ: no loads); n+2 is taken as the sequential address (also after a loop end or branch). SHARC+ (PRM 4-48): the same cache, fetch n+5 on the fetched path (delay slots, innermost loop back), open question #sp-pm-conflict |

The run loop co-simulates at instruction granularity: peripheral events are processed between
instructions, never more than one instruction late.

## Execution tiers and speed

Three tiers give the same results:
- the reference interpreter (`Sharc::slow_only`);
- predecoded blocks (`exec/fast.rs`, on by default);
- a Cranelift JIT for hardware-loop bodies (`jit.rs`, `Sharc::jit = true`, cargo feature `jit`, on by default).

"The same results" means the same architectural state, the same cycle count, and the same instruction boundary at which a `run` stops.

**Blocks.**
- A block is a straight run of simple instructions in internal memory, cached by start PC. The shapes covered are:
  - unconditional computes;
  - DAG data moves of data registers;
  - immediate loads of data, I, M, L and B registers;
  - register transfers;
  - MODIFY.
- A block stays valid while internal memory's code generation is unchanged. Any write to a 256-short page that holds predecoded code starts a new generation, and the block then rechecks its words.
- Stalls from the block's own instructions are precomputed (PGR 4-110..4-118).
- Single ALU operations, float multiplies and multifunction operations write the PE directly.
- RND32 round-to-nearest float add and multiply use host floats for normal results. Anything else takes the exact path; `float::tests::fast_path_agrees_with_exact_path` checks this.

**JIT.**
- Counter (LCE) and FOREVER loop bodies that form one block are compiled after a few entries in the steady state.
- Registers are kept in SSA variables.
- Inline code covers:
  - fixed-point add and subtract with all flags and ALUSAT;
  - RND32 float add, subtract and multiply, including multifunction;
  - DAG moves and circular-buffer updates;
  - loop counting;
  - the condition history.
- Circular buffers that provably stay inside one RAM block skip their address checks.
- Other computes call the interpreter.
- Each instruction checks its preconditions before it changes anything. These are: RAM normal-word access, no store into code, no I7/I15 wrap, and the budget. If a check fails, the interpreter continues from exactly that instruction.
- The interpreter runs the last iteration and pops the loop.

**Not done.** Lazy flags: arithmetic-loop termination reads ASTAT three instructions back, so the core computes flags every instruction. The JIT computes them inline, which is cheaper. Instructions fetched from external memory (VISA in DDR2) always use the general path.

**Testing.**
- `tests/differential.rs` runs about 900 random programs against the reference interpreter:
  - random instruction words with counter and arithmetic loops;
  - random DSP loops for the JIT.
- Each program runs in random-length `run` chunks. The full core state, the cycle count and data memory are compared at every chunk boundary.
- Mutation checks confirmed that the harness catches injected errors. It also found two bugs in the reference interpreter:
  - CB7S lost when a compute and an I7 wrap occur in the same instruction;
  - a status bit lost on commit.

**Since the first measurements**:
- Blocks cover internal VISA and external (DDR2) code too; every external fetch is timed through `ext_wait` exactly as in the interpreter.
- The fast tiers stay on while breakpoints are set: blocks end before breakpoint addresses.
- After each general instruction and each external fetch, the fast tiers re-read the bus events, so events are processed at the same instruction boundary as with `step`.
- Poll loops are fast-forwarded (`SharcBus::iop_stable_until`, by default the `read_is_pure` registers up to the next event): a loop pass whose peripheral reads (up to four) are all stable, that writes no peripheral register and changes no memory, with an unchanged core state, is skipped in whole iterations up to the next event or the earliest stable limit of its reads, whichever comes first.
  - Stores of the value already in memory do not count as changes, so a loop that calls a function with the ABI's call sequence (its stack pushes) is skipped too. Tests: `tests/poll_skip.rs` (a receive DMA in progress; the first read of each new index value comes at the same cycle as in the reference interpreter).
  - A pass that reads EMUCLK, EMUCLK2 or TCOUNT is never skipped (a wait with a timeout repeats its core state but not its clock).
  - The two visits that measure the period must lie in one epoch: bus events processed, memory waits, block conflicts and IOP stalls start a new one, since they can make one pass longer than the next without changing the core state. At each `run` start the stable limits of earlier reads are dropped (the board may have called inputs in between).
- JIT:
  - linear (L = 0) buffers in counter loops are guarded like circular ones;
  - the budget is checked once per iteration;
  - dead flag groups and unread history entries are not computed in iterations that cannot exit early.

**Speed.** Measured with `examples/bench.rs` in release mode, under `nice`, in MIPS of CPU time, over 100M cycles. The loops:
- "full": a float MAC with dual circular DM/PM moves;
- "fir": a one-instruction MAC tap loop with dual linear moves (`examples/common/kernels.rs`).

The machine was shared with other simulations (8 cores, load 12-28), so the figures vary by about 2x between runs.

| loop | blocks only | JIT |
|---|---|---|
| NOP | 56-94 | 1100-1670 |
| fixed ALU chain | 26-44 | 167-312 |
| float MAC + dual circular moves ("full") | 7.6-14 | 29-58 |
| FIR tap loop ("fir") | 5.4-6.2 | 24-27 |

The reference interpreter (`SHARC_SLOW=1`) runs "full" at 4-6 MIPS; it ran at 0.9 MIPS before this work.

**Against the targets:**
- 100 MIPS interpreted: not reached; blocks give 26-94 MIPS.
- 450 MIPS (real time): reached only for simple loops. MAC loops with dual moves run at 1/8 to 1/16 of real time.
  - The remaining per-instruction cost: the float fast-path checks, flags, and the condition history.
  - One-instruction loops (n < 5) cannot drop flags or history.
  - SIMD code (PEYEN) is not in the fast tiers yet.

**Application workloads.** Measured on DSP application kernels and whole-application runs (not part of this repository), the cycle results are identical in all three modes.

- **SIMD:** the kernels run mostly in the block tier, which now handles SIMD (PEYEN) and conditional computes and moves. The JIT now handles SIMD too.
- **Where the JIT can't help:** the JIT gains little in these workloads. Their loops are short-lived, so a loop body is compiled only after it has run 50 000 instructions in the block tier (`jit_promote_work`). The only compute the JIT still hands to the interpreter in them is FPASS (`SHARC_JIT_PROF=1`).
- **Spin loops:** for whole-board runs, spin loops on peripheral registers (`read_is_pure`) and on internal memory are fast-forwarded to the next event.

**Block JIT: tried and reverted.** Compiling hot blocks outside loop ends was tried: straight-line code, inline ASTAT conditions, and exits on direct jumps. It matched the interpreter exactly (differential tests and mutation checks), but made short-block code slower, so it was reverted.

**General-path instructions in blocks.** Profiles of application runs pointed at the general path and single steps. The block tier now also runs:
- delayed branches (JUMP (DB), CJUMP, JUMP (Mm, Ii) (DB)) together with their two delay slots;
- register moves between data, I and M registers;
- DM moves of I, M and L registers with any addressing, and data-register moves at absolute addresses.
- the delay slots of C calls and returns: the store of the PC, RFRAME, and a read of EMUCLK into a data register (SISD); data-register moves may be conditional. Test: `tests/differential.rs` `c_calls_run_in_blocks`.
- External (DDR2) data moves (SISD, 32-bit): each access is timed through `SharcBus::ext_wait` after the instruction's fetch wait, and the waits of one instruction are charged together, as on the general path; the block stops where a bus event an access scheduled is due. Test: `tests/ext_timing.rs` `external_data_moves_in_blocks` (internal and external code, reference interpreter vs blocks vs blocks with the loop JIT: same waits, access order, cycles, state and memory).

**Three counters are of the simulator, not of the chip.** The number of skipped poll passes (`stats.polled`) and of executed peripheral reads (`CoreSide::iop_reads`, which a snapshot holds) depend on how early a polling loop is recognised. Since the core is copied only when a pass may repeat, a loop may be skipped one pass later than before, and both can differ by a few from an earlier version. Registers, memory, cycle counts and results do not. `CoreSide::mem_writes`, which helps to recognise such loops, leaves out the stores of compiled code: a pass with any compiled instruction is never skipped. A comparison of snapshot files of two versions, or with and without the JIT, should leave both fields out.

**Lockstep comparison.** `SHARC_RUNLOG=prefix` makes every core write a binary state log (`prefix.N` for the N-th core): cycles, instruction count, PC and a hash of the architectural state (`exec::state_hash`) at each `run` return. Inside the cycle window `SHARC_RUNLOG_FINE=from-to` it also logs per instruction (reference) or per block and general-path instruction (fast tiers). `SHARC_RUNLOG_FULL=cycles` adds a record with the hash of every core field and the internal memory (`exec::full_hash`) about every so many cycles; with it, byte-identical logs of an old and a new build show that a speed change left the result as it was. `sharc-runlog-diff REF FAST` (crates/sharc-tools) matches the records by instruction count and reports the first divergence with the window to narrow down next. `crates/sharc-tools/scripts/runlog-lockstep.sh OUTDIR -- COMMAND` runs any harness both ways and compares every core. In CI, `tests/lockstep.rs` runs the benchmark kernels this way in-process, and `tests/dma_window.rs` covers the DMA limit. Before merging a change to the core or the chip crates, run `runlog-lockstep.sh` on a long application run as well and require byte-identical run logs.

**Loop rules (PGR chapter 4).** The core models loop ends atomically, so code that breaks the PGR's loop restrictions would otherwise run as if the hardware behaved plausibly. The core checks these rules at run time (`exec::LoopRule`):
- a JUMP or CALL among the last three instructions (4-55). An immediate CALL is allowed except in one-instruction and one-pass two-instruction loops, and it must return with RTS (LR); otherwise the counter decrements twice (4-74, not modelled);
- nested loops sharing an end, an arithmetic outer loop ending less than two addresses after the inner loop, and JUMP (LA) to the end of an arithmetic outer loop (4-70);
- IDLE/EMUIDLE placement, a CURLCNTR load at e-4, and IF NOT LCE right after a CURLCNTR write (4-56);
- VISA loops whose last four instructions are not all 48-bit (4-54);
- a DAG register (I, M, L, B) moved through an index register of its own DAG (PGR 9-13, 9-56, 6-17): a store, or a load into the index register the move post-modifies, is an error; other such loads are warnings, counted in `Sharc::same_dag_loads`;
- warnings only: leaving a loop without (LA), (LA) outside a loop or to inside it, RTS inside a loop body, and PUSH/POP or PCSTK/LADDR writes inside a loop.

Each distinct violation is recorded in `Sharc::violations`, reported once (`CoreSide::report`) and printed to stderr. With `Sharc::strict` (`sharc-dbg --exact`), a rule with undefined hardware behaviour stops the run with `Stop::Halt` after the instruction.

**Environment switches (opt-in):**
- `SHARC_JIT=1` enables the JIT in new cores.
- `SHARC_SLOW=1` forces the reference interpreter, for bisecting.
- `SHARC_STATS=1` prints each core's instruction count, host time in `run` and tier statistics when it is dropped, and its fetch-block conflict stalls (DM access to the code's block, open question #fetch-block) by instruction address, top 30.
- `SHARC_SAME_WORD=1` reports, once per place, each instruction whose DM and PM accesses met in one word and of which at least one stored (`Sharc::watch_same_word`), and says at the end how many places there were and how many instructions were judged. DM is complete before PM (PGR 7-20). In SIMD each bus moves two words, and one of them is enough. A load and a store to one word give another result with the other order, so such a place deserves a look.
- `SHARC_NO_SKIP=1` turns off the poll and delay-loop fast-forward (bisecting).
- `SHARC_RUNLOG=prefix` and `SHARC_RUNLOG_FINE=from-to` write the lockstep state logs (see above).
- `SHARC_JIT_PROF=1` lists, when the core is dropped, the computes compiled code hands to the interpreter and the instructions that take the general path.

## Not modelled

- Counter-loop CURLCNTR decrement and loop-stack pop happen at the end of the loop's last
  instruction rather than when it is fetched: reads of CURLCNTR/LADDR in the last four
  instructions and NOT LCE branch latency differ (PGR 4-52, open question #loop-early).
- RECIPS/RSQRTS ROM seed tables (unpublished): seeds are computed approximations.
- ROM contents (blocks 0/1): reads fault and are reported.
- Emulation (EMUI, single step via JTAG), breakpoint registers' function (BRKCTL is storage).
- Instructions are always executed from memory, also on a cache hit (a stale cached word after a code change without FLUSH CACHE is not reproduced for internal code; for external code it is).

## Debugging and profiling

- `elf::load_elf`: run programs built by the open toolchain directly (sections placed per
  width, IIVT set, entry point), with `DebugInfo` (symbols, DWARF lines).
- `debug::Debugger`: breakpoints by file:line, function, address; step instruction/line/over/
  out; call stack of the sharc-cc ABI; registers (PEx, PEy, MR, DAG, sequencer, status);
  memory by view and width; disassembly with symbols. `load_program` runs an executable on the
  processor its ELF `e_flags` name (or `setup.cpu`); `load_elf` uses the core as it is.
- `memview`: memory by address view on both processors: native 40-bit data (sections of that
  width, blocks with IMDW), ADSP-2156x byte addresses, L2/L3 instruction views, SEC0 and DMC0
  registers.
- `dap`: Debug Adapter Protocol server (VS Code etc.), one session per core (`DapTarget`).
- `gdb`: GDB remote protocol stub (custom target description, see module docs); its memory
  packets know the ADSP-2146x views only (no byte addresses, no 40-bit data).
- `profile::Profiler`: cycles per function, source line, hardware loop, stall breakdown,
  folded stacks (flame graphs), DSP load per audio block. Calls: CALL, CJUMP, and a delayed
  JUMP whose delay slots store PC (the ABI's indirect call).
- With a trace hook attached the core steps every instruction (the fast tiers stand aside),
  but poll loops are still fast-forwarded, with the same checks and limits as on the fast
  tiers, if a second hook takes the skipped passes (`Sharc::trace_skipped`: the events of one
  pass, repeated `passes` times; without it nothing is skipped while tracing). The profiler
  sets both and folds them into its per-address, per-loop and
  folded-stack counts in one go (replaying the pass once; every pass if its call stack would
  drift). A pass with an interrupt or idle time, or longer than the kept events (4096
  instructions), is not skipped while tracing. Test: `tests/poll_skip.rs`
  `traced_poll_loop_skips_with_the_same_profile` (identical profile to `SHARC_NO_SKIP`).
- `sharc-dbg` (crates/sharc-tools): CLI debugger for both processors (`-mcpu=`), `--dap-stdio`, `--dap-port N`, `--profile --folded FILE`.

## API

`Sharc::new(cclk)`, `reset`, `run(bus, max_cycles, until)`, `step`, `snapshot/restore`
(or `clone`), `trace`, `breakpoints`, `reg/set_reg`; `CoreSide` for peripherals (DMA, interrupt
lines, pins, time); `SharcBus` for IOP peripherals and external memory; `ExtMem` device.
