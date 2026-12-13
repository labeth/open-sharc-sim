#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Miri (undefined-behaviour checker) on the code Miri can run: the SHARC interpreter. The
# Cranelift tier (feature jit) generates native code, which Miri cannot run. Miri is ~100x slower
# than native: numeric sweeps are skipped.
# Usage: scripts/miri.sh   (toolchain: $MIRI_TOOLCHAIN, default nightly)
set -eu
cd "$(dirname "$0")/.."
TC=${MIRI_TOOLCHAIN:-nightly}
export MIRIFLAGS="${MIRIFLAGS:-} -Zmiri-strict-provenance"
nice cargo "+$TC" miri test -p sharc --no-default-features --lib -- --skip fast_path_agrees_with_exact_path
