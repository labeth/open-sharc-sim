#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Quint checks of the engineering model's state machines (model/behavior.yml, behavior.machines):
# engineering-model-go's engquint projects each machine to a Quint module and checks its invariants.
#
#   scripts/quint.sh generate          rewrite model/generated/quint/*.qnt from the machines
#   scripts/quint.sh check [MODE]      MODE run (default, every push), verify or both (weekly):
#                                      fails on a stale module, a violated invariant or a tool error;
#                                      rewrites model/generated/quint/results.json and the evidence
#                                      model/test-results/quint-formal.json (read by engtrace)
#   scripts/quint.sh check MODE --record-check
#                                      as check, then fail when the committed record differs
#
# Needs engquint (engineering-model-go cmd/engquint, the version of EMG_COMMIT in ci.yml) on PATH, the
# pinned Quint in ENGMOD_QUINT and, for verify, Apalache in QUINT_HOME with Java 21
# (engineering-model-go scripts/install-quint-toolchain.sh: Quint 0.33.1, Apalache 0.62.4).
# engquint validates the model without composing its sibling models, so it reads the same copy without
# cross-model references that model/generate.sh gives engtrace; the copy sits next to model/ (its dot name
# keeps it out of the code scan) and the outputs are copied back.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT"
cmd=${1:-}
mode=${2:-run}
record_check=${3:-}
case "$cmd" in generate|check) ;; *) echo "usage: scripts/quint.sh generate | check [run|verify|both] [--record-check]" >&2; exit 2 ;; esac
out=model/generated/quint
evidence=model/test-results/quint-formal.json
tmp=$(mktemp -d .model-quint.XXXXXX); trap 'rm -rf "$tmp"' EXIT
cp -R model/*.yml model/*.json model/cue.mod "$tmp/"
mkdir -p "$tmp/generated"
if [ -d "$out" ]; then cp -R "$out" "$tmp/generated/"; fi
if [ -d model/generated/kani ]; then cp -R model/generated/kani "$tmp/generated/"; fi
python3 scripts/local_model.py "$tmp"
if [ "$cmd" = generate ]; then
    engquint generate --model "$tmp/engmod.yml"
    rm -rf "$out"; mkdir -p "$out"
    cp "$tmp"/generated/quint/*.qnt "$out/"
    exit 0
fi
rc=0
# QUINT_CHECK_ARGS: extra engquint check flags (bounds such as --max-samples N, --timeout D), recorded in results.json
# shellcheck disable=SC2086
engquint check --model "$tmp/engmod.yml" --mode "$mode" ${QUINT_CHECK_ARGS:-} || rc=$?
if [ "$record_check" = --record-check ]; then
    diff -u "$out/results.json" "$tmp/generated/quint/results.json" || { echo "quint: $out/results.json is not the record of this run; run scripts/quint.sh check $mode and commit it" >&2; rc=1; }
    diff -u "$evidence" "$tmp/test-results/quint-formal.json" || { echo "quint: $evidence is not the evidence of this run" >&2; rc=1; }
else
    cp "$tmp/generated/quint/results.json" "$out/results.json" 2>/dev/null || true
    mkdir -p "$(dirname "$evidence")"
    cp "$tmp/test-results/quint-formal.json" "$evidence" 2>/dev/null || true
fi
exit $rc
