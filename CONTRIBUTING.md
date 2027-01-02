# Contributing

## Provenance (non-negotiable)

This simulator is written only from public documentation:

- Analog Devices: SHARC Processor Programming Reference rev 2.4, ADSP-214xx Hardware Reference
  rev 1.1, ADSP-21467/21469 data sheet, loader manual; SHARC+ Core Programming Reference
  rev 1.5, ADSP-2156x data sheet.
- Standards the peripherals implement (ITU-T G.711, IEC 60958 S/PDIF, I2C, JEDEC DDR2).

Never in this repository: vendor firmware or any part of it (code, data, tables, strings),
vendor symbol or function names, addresses or behaviour that only the vendor firmware defines
(its threads, loops, polls, mailbox layouts), and test data derived from vendor images. The
simulator models **hardware**. It runs whatever firmware the user supplies (a program
they own, or their own build), the way QEMU or MAME do; it never ships or requires vendor files.

Tests use only manual examples, synthetic programs and code we write ourselves. Checks that
run vendor firmware live outside this repository.

Facts learnt by observing how the vendor's tools behave (results of their simulator, or the
layout of files they write) may be implemented, provided no vendor code, headers, libraries,
linker files, disassembly or copied tables enter this repository. Every such fact must be
marked in code and documentation as observed, naming the tool and version, and stating that it
is not in a public manual and not confirmed on hardware.

One thing may also be learnt from running a maker's firmware in the simulator: how the **chip** behaves
where its manual is silent or unclear. Such a behaviour may be implemented when it is marked in
code and documentation as observed in the simulator with the maker's firmware, not in a public
manual and not confirmed on hardware. Never code, data, names or addresses of a firmware, nor how
the firmware itself works.

Every behaviour cites its source document and section in a comment (e.g. `// PGR 9-12`,
`// HWR 7-63`). Unknown behaviour is reported loudly (`unimpl!`) rather than guessed;
ambiguities go to `docs/open-questions.md` with the page.

## Dependencies and licences

- This repository is GPL-3.0-or-later (`LICENSE`): the simulator is a development tool, never
  part of a product. Exception: `crates/sim-core` stays MIT, so that MIT code can link it.
- Any dependency under a licence compatible with GPL-3.0-or-later may be used when it gives a
  clear advantage: MIT, BSD, Apache-2.0 (with or without LLVM exception), ISC, zlib, Unicode, CC0,
  GPL-3.0, GPL-2.0-or-later, LGPL, MPL-2.0 (the allow-list is `deny.toml`). Record it in
  `docs/third-party.md` (name, version, licence, why). Third-party code keeps its own licence
  and SPDX header. GPL-2.0-only, AGPL (without a decision) and non-free code stay out.
- Where a source file carries an SPDX licence header, it names GPL-3.0-or-later.

## Conventions

- Rust stable, `cargo fmt`, `cargo clippy -D warnings`, `cargo test` green at every step.
- No `unsafe` outside clearly marked hot paths with a safety comment.
- Comments hold durable reasons, not progress notes or dates.
