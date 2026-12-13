# repo-policy

Tests that check this repository against its own rules (`CONTRIBUTING.md`), run by `cargo test`
in CI.

| test | rule |
|---|---|
| `licence_fields` | the workspace licence is GPL-3.0-or-later and every crate, `fuzz/` included, inherits or declares it |
| `licence_text_and_spdx` | `LICENSE` holds the GPL-3.0 text and no SPDX header in a tracked file names another licence than GPL-3.0-or-later (third-party files listed in the test excepted) |
| `dependencies_recorded` | every registry crate in `Cargo.lock` is listed in `docs/third-party.md` here or, when a sibling repository's path dependency brings it in, in that sibling's |
| `no_vendor_names` | no tracked text file contains a vendor or vendor-product name (checked by hash, so the names do not appear here either) |
| `no_firmware_or_content_files` | no tracked firmware images, vendor tool output, captures, impulse responses or build directories |
| `behaviour_files_cite_sources` | every source file of the modelling crates cites its source document (exempt list in the test, each with its reason) |

A failure names the file and the rule. Fix the file; change the rule only with the
maintainers.
