#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Kani proofs: runs the harnesses of each crate that has them (src/proofs.rs, cfg(kani)), one
# crate at a time. Exit status 1 if any harness fails.
# Usage: scripts/kani.sh
# Needs cargo-kani (cargo install --locked kani-verifier; cargo kani setup).
# Outside CI each run holds the lock $KANI_LOCK (one Kani run at a time on the machine, if set) and
# runs in a user scope capped at $KANI_MEM without swap; a harness that needs more is too big.
set -eu
cd "$(dirname "$0")/.."
logs=$(mktemp -d)
trap 'rm -rf "$logs"' EXIT
status=0
wrap=""
if [ -z "${CI:-}" ] && command -v systemd-run >/dev/null; then
    wrap="systemd-run --user --scope -q -p MemoryMax=${KANI_MEM:-4G} -p MemorySwapMax=0"
    if [ -n "${KANI_LOCK:-}" ] && command -v flock >/dev/null; then
        wrap="flock $KANI_LOCK $wrap"
    fi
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
done
exit $status
