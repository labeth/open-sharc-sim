#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Kani proofs: runs the harnesses of each crate that has them (src/proofs.rs, cfg(kani)), one
# crate and one harness at a time, and records each run in model/generated/kani/results.json
# with engkani record (engineering-model-go), the evidence the trace matrix reads.
# Usage: scripts/kani.sh [--check]
#   --check  fail when the record differs from the committed one (CI)
# Needs cargo-kani (cargo install --locked kani-verifier; cargo kani setup) and engkani on PATH.
# Outside CI each run holds the lock $KANI_LOCK (one Kani run at a time on the machine) and runs in
# a user scope capped at $KANI_MEM without swap; a harness that needs more is too big.
set -eu
cd "$(dirname "$0")/.."
check=${1:-}
logs=$(mktemp -d)
trap 'rm -rf "$logs"' EXIT
status=0
wrap=""
if [ -z "${CI:-}" ] && command -v systemd-run >/dev/null && command -v flock >/dev/null; then
    lock=${KANI_LOCK:-${XDG_RUNTIME_DIR:-/tmp}/kani.lock}
    wrap="flock $lock systemd-run --user --scope -q -p MemoryMax=${KANI_MEM:-4G} -p MemorySwapMax=0"
fi
# crate directory, then the cargo kani options of its run (no JIT: Cranelift is outside the proofs);
# one list entry per crate
set -- "crates/sharc --no-default-features"
for spec in "$@"; do
    dir=${spec%% *}
    opts=""
    [ "$dir" = "$spec" ] || opts=${spec#* }
    name=$(basename "$dir")
    echo "==> kani $name $opts"
    # shellcheck disable=SC2086 # wrap and opts are word lists
    (cd "$dir" && $wrap nice -n 10 cargo kani $opts) >"$logs/$name.log" 2>&1 || status=1
    grep -E '^(Checking harness|VERIFICATION|Complete)' "$logs/$name.log" || tail -n 20 "$logs/$name.log"
    engkani record --model model/engmod.yml --crate "$dir" --log "$logs/$name.log" || status=1
done
if [ "$check" = "--check" ]; then
    git diff --exit-code -- model/generated/kani/results.json || status=1
fi
exit $status
