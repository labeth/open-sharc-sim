# Continuous integration

`.github/workflows/ci.yml` runs on every push to `main` and on pull requests, with
`permissions: contents: read`. Jobs:

| job | what |
|---|---|
| `rust` | `cargo fmt --check` on this workspace's own packages (not the sibling's path dependencies), `cargo clippy --workspace --all-targets -- -D warnings` (also without the JIT and with all features), `cargo test --workspace` on Rust 1.94.0 |
| `lint` | the remaining `scripts/lint.sh` steps: lint ratchet, unused dependencies, spelling, shell, Python and workflow checks |
| `deny` | `cargo deny check` against `deny.toml` (advisories, licences, bans, sources) |
| `model` | builds the engineering-model-go CLIs at a pinned commit (`EMG_COMMIT`), checks the behavior machines (`scripts/quint.sh check`), runs `model/generate.sh` (validation at the model's tier), the code health scan at tier product against `model/health-baseline.json` and `enghealth check` of the changed files against the base revision, and uploads the rendered documentation as the artifact `model-docs` |
| `miri`, `coverage`, `kani` | weekly and on manual dispatch: Miri on the SHARC interpreter, line coverage, Kani proofs (`scripts/kani.sh --check`, which also fails when the committed `model/generated/kani/results.json` is not the record of the run) |

## The model waits for its owner

`model/` came from open-helix-sim with the crates. Its tier decision (ADR-SIM-MODEL-TIER) and the risk of decisions made
by AI agents (RISK-SIM-AI-DECIDES) can be accepted only by the project owner, in this model. Until both are accepted the
job `model` fails with `lifecycle.tier_decision_mismatch` and `acceptance.actor_not_person`, and with nothing else.

## Known debt

`model/health-baseline.json` lists 12 findings on code health in 4 files below the floor of 10.0. They moved here with
their files from the list of open-helix-sim, where the project owner accepted them as debt on 28 December 2026
(ADR-SIM-HEALTH-DEBT-RELEASE). A new or worse finding fails the job `model`, and the list may only get shorter.

## Sibling repository

The workspace depends on `open-sharc-toolchain` by path (`../open-sharc-toolchain`). Jobs that need it
check out `labeth/open-sharc-toolchain` at the pinned commit (`fa9f9a79205797201d1329e492f877865f2f2b30`,
`v0.4.0`) next to this repository with `actions/checkout`. Credentials are not persisted in
the checkouts (`persist-credentials: false`). Cargo builds are cached with `Swatinem/rust-cache`.

`scripts/ci-local.sh` runs every job of the workflows on this machine, one at a time under a
memory cap, with the sibling checked out next to this one. The policy test
`workflow_files_parse` fails if a workflow file is not valid YAML, because GitHub then runs nothing.
