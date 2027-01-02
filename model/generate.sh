#!/usr/bin/env bash
# Validate the engineering model and regenerate model/generated/ (AsciiDoc, decisions, views, trace matrix).
# Needs the engineering-model-go CLIs (engdoc, engview, engtrace) of the EMG_COMMIT in .github/workflows/ci.yml on PATH (or in ~/.local/bin).
set -euo pipefail
cd "$(dirname "$0")/.."
PATH="$PATH:$HOME/.local/bin"
# Model workspace: the nearest engmod.work.yml above the checkout (or ENGMOD_WORK) maps the sibling models
# (open-sharc-toolchain) to their checkouts.
out=model/generated
mkdir -p "$out"
# The code root is absolute: with --code-root . the engine (v0.14.2) skips the code coverage checks
# (code.owner_unresolved, code.interface_unlinked, ...), so the gate would pass what it must refuse.
engdoc --model model/engmod.yml --code-root "$PWD" --out "$out/ARCHITECTURE.adoc" --decisions-out "$out/DECISIONS.adoc"
# engview does not resolve model dependencies: render the views from a copy without cross-model and code references
# (ARCHITECTURE.adoc, rendered by engdoc, has the composed views).
tmp=$(mktemp -d); trap 'rm -rf "$tmp"' EXIT
cp -R model/*.yml model/health-baseline.json model/cue.mod "$tmp/"
python3 scripts/local_model.py "$tmp"
python3 - "$tmp/requirements.yml" <<'PY'
# engview does not read the code, so it does not know the files that sourceRefs name
import sys, yaml
with open(sys.argv[1]) as f: q = yaml.safe_load(f)
for r in q["requirements"]: r.pop("sourceRefs", None)
with open(sys.argv[1], "w") as f: yaml.safe_dump(q, f, sort_keys=False)
PY
rm -rf "$out/views"
engview --model "$tmp/engmod.yml" --out-dir "$out/views"
# engdoc above is the gate (it composes the dependency models). engtrace v0.14.2 validates without
# the composition, so it refuses the references to the toolchain's published elements (tc::...)
# that engdoc accepts; until the engine is fixed its failure is reported, not fatal.
if ! engtrace --model model/engmod.yml --code-root "$PWD" --out "$out/TRACE-MATRIX.json"; then
  echo "warning: engtrace failed (engine issue: no composition in engtrace); TRACE-MATRIX.json not written" >&2
fi
echo "model OK; generated into $out"
