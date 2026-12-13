#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Run a simulation command twice, with the SHARC reference interpreter and with the fast tiers,
# each core writing a run log (SHARC_RUNLOG, sharc::exec::RunLog), and compare the logs of every
# core with sharc-runlog-diff. Exit 0 if all agree, 1 at the first divergence.
#
#   runlog-lockstep.sh OUTDIR -- COMMAND [ARGS...]
#
# The command must be deterministic (same inputs, same core creation order). Environment:
# SHARC_DIFF (path to sharc-runlog-diff, default: on PATH), FAST_ENV (extra environment for the
# fast run, default "SHARC_JIT=1"), SHARC_RUNLOG_FINE (passed through: finer records in a cycle
# window, to narrow down a divergence).
set -eu
out=${1:?outdir}
shift
[ "${1:-}" = "--" ] && shift
[ $# -gt 0 ] || { echo "usage: $0 OUTDIR -- COMMAND [ARGS...]" >&2; exit 2; }
diff_tool=${SHARC_DIFF:-sharc-runlog-diff}
mkdir -p "$out"
rm -f "$out"/ref.* "$out"/fast.*
SHARC_SLOW=1 SHARC_RUNLOG="$out/ref" "$@" > "$out/ref.out" 2>&1
# shellcheck disable=SC2086 # FAST_ENV is a list of assignments
env ${FAST_ENV:-SHARC_JIT=1} SHARC_RUNLOG="$out/fast" "$@" > "$out/fast.out" 2>&1
status=0
for r in "$out"/ref.[0-9]*; do
    n=${r##*.}
    echo "== core $n"
    "$diff_tool" "$r" "$out/fast.$n" || status=1
done
exit $status
