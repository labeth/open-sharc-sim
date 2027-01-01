# Continuous integration

`.github/workflows/ci.yml` runs on every push to `main` and on pull requests, with
`permissions: contents: read`. Jobs:

| job | what |
|---|---|
| `rust` | `cargo fmt --check` on this workspace's own packages (not the sibling's path dependencies), `cargo clippy --workspace --all-targets -- -D warnings` (also without the JIT and with all features), `cargo test --workspace` on Rust 1.94.0 |
| `lint` | the remaining `scripts/lint.sh` steps: lint ratchet, unused dependencies, spelling, shell, Python and workflow checks |
| `deny` | `cargo deny check` against `deny.toml` (advisories, licences, bans, sources) |
| `miri`, `coverage`, `kani` | weekly and on manual dispatch: Miri on the SHARC interpreter, line coverage, Kani proofs (`scripts/kani.sh`) |

## Sibling repository

The workspace depends on `open-sharc-toolchain` by path (`../open-sharc-toolchain`). Jobs that need it
check out `labeth/open-sharc-toolchain` at the pinned commit (`fa9f9a79205797201d1329e492f877865f2f2b30`,
`v0.4.0`) next to this repository with `actions/checkout`. Credentials are not persisted in
the checkouts (`persist-credentials: false`). Cargo builds are cached with `Swatinem/rust-cache`.

`scripts/ci-local.sh` runs every job of the workflows on this machine, one at a time under a
memory cap, with the sibling checked out next to this one. The policy test
`workflow_files_parse` fails if a workflow file is not valid YAML, because GitHub then runs nothing.
