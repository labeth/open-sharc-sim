#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# ENGMODEL-OWNER-UNIT: FU-SIM-POLICY
"""Clippy lint ratchet.

Lints we want enforced but that main is not yet clean for live in `lint-ratchet.toml` with a
per-crate count of findings. This script runs clippy with those lints as warnings, counts the
findings per crate, and fails when a count rises above its baseline or a crate without a
baseline gets findings. When counts drop, `--update` lowers the baselines (never raises them).
A lint whose baselines are all zero is ready to move into `[workspace.lints]` (or the crate's
own lint table) and out of the ratchet.

Usage: scripts/lint-ratchet.py [--update | --init LINT] [--config lint-ratchet.toml]
"""

import argparse
import collections
import itertools
import json
import os
import subprocess
import sys
import tomllib


def clippy_cmd(lints, extra_args):
    """The clippy command line that reports `lints` as warnings."""
    cmd = ["cargo", "clippy", "--quiet", "--workspace", "--all-targets", "--message-format=json"]
    cmd += extra_args
    cmd += ["--"]
    for lint in lints:
        cmd += ["-W", lint]
    return cmd


def parse_json(line):
    """The JSON value of one output line, None if it is not JSON."""
    try:
        return json.loads(line)
    except json.JSONDecodeError:
        return None


def primary_span(diag):
    """The primary span of a compiler diagnostic, None if it has none."""
    return next((s for s in diag.get("spans", []) if s.get("is_primary")), None)


def finding_key(msg, lints, ids):
    """(lint, crate, file, line, column) of a clippy message reporting one of `lints` in a
    workspace crate, else None."""
    if msg is None or msg.get("reason") != "compiler-message":
        return None
    diag = msg["message"]
    code = (diag.get("code") or {}).get("code")
    if code not in lints:
        return None
    span = primary_span(diag)
    if span is None:
        return None
    crate = ids.get(msg["package_id"])
    if crate is None:  # a path dependency outside this workspace
        return None
    return (code, crate, span["file_name"], span["line_start"], span["column_start"])


def run_clippy(workspace, ws, ids):
    """Counts per (lint, crate) of the findings of the ratcheted lints of `ws`."""
    lints = {lint["name"] for lint in ws["lint"]}
    cmd = clippy_cmd(lints, ws.get("args", []))
    proc = subprocess.run(cmd, cwd=workspace, stdout=subprocess.PIPE, text=True, check=False)
    if proc.returncode != 0:
        sys.exit(f"lint-ratchet: clippy failed in {workspace} (exit {proc.returncode})")
    seen = set()
    counts = collections.Counter()
    for line in proc.stdout.splitlines():
        key = finding_key(parse_json(line), lints, ids)
        if key is None or key in seen:  # seen: the same finding in the lib and its test target
            continue
        seen.add(key)
        counts[key[:2]] += 1
    return counts


def members(workspace):
    out = subprocess.run(
        ["cargo", "metadata", "--no-deps", "--format-version", "1"],
        cwd=workspace,
        stdout=subprocess.PIPE,
        text=True,
        check=True,
    ).stdout
    meta = json.loads(out)
    ids = set(meta["workspace_members"])
    return {p["id"]: p["name"] for p in meta["packages"] if p["id"] in ids}


def toml_str(s):
    return json.dumps(s)


def lint_lines(lint):
    """The TOML lines of one ratcheted lint."""
    lines = [
        "",
        "[[workspace.lint]]",
        f"name = {toml_str(lint['name'])}",
        f"added = {toml_str(lint['added'])}",
        f"reason = {toml_str(lint['reason'])}",
        "crates = [" + ", ".join(toml_str(c) for c in lint["crates"]) + "]",
        "[workspace.lint.baseline]",
    ]
    for crate, n in sorted(lint.get("baseline", {}).items()):
        lines.append(f"{toml_str(crate)} = {n}")
    return lines


def workspace_lines(ws):
    """The TOML lines of one workspace and its lints."""
    lines = ["", "[[workspace]]", f"path = {toml_str(ws['path'])}"]
    if ws.get("args"):
        lines.append("args = [" + ", ".join(toml_str(a) for a in ws["args"]) + "]")
    for lint in ws.get("lint", []):
        lines += lint_lines(lint)
    return lines


def write_config(path, cfg):
    lines = list(cfg.get("_header", []))
    for ws in cfg["workspace"]:
        lines += workspace_lines(ws)
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")


def read_header(path):
    """The non-empty lines of the leading comment block of the config file."""
    with open(path, encoding="utf-8") as f:
        lead = itertools.takewhile(lambda line: line.startswith("#") or not line.strip(), f)
        header = [line.rstrip("\n") for line in lead]
    return [h for h in header if h.strip()]


class Ratchet:
    """One run over the configured workspaces: the options and the outcome so far."""

    def __init__(self, args):
        self.args = args
        self.failed = False
        self.lowered = False
        self.where = ""
        self.counts = collections.Counter()

    def workspace(self, root, ws):
        """Count the findings of the lints of one workspace and compare them."""
        lints = ws.get("lint", [])
        if not lints:
            return
        wpath = os.path.join(root, ws["path"])
        ids = members(wpath)
        self.where = ws["path"]
        self.counts = run_clippy(wpath, ws, ids)
        for lint in lints:
            scope = set(ids.values()) if lint["crates"] == ["*"] else set(lint["crates"])
            self.lint(lint, scope)

    def lint(self, lint, scope):
        """Compare one lint per crate of its scope, then drop its zero and out-of-scope
        baselines and print what is left."""
        base = lint.setdefault("baseline", {})
        for crate in sorted(scope):
            self.crate(lint, crate)
        for crate in [c for c, n in base.items() if n == 0 or c not in scope]:
            del base[crate]
        total = sum(base.values())
        state = "clean: move it to [workspace.lints]" if total == 0 else f"{total} left"
        print(f"     {self.where}: {lint['name']}: {state}")

    def crate(self, lint, crate):
        """Compare the count of one lint in one crate with its baseline (or record it)."""
        base = lint["baseline"]
        name = lint["name"]
        n = self.counts.get((name, crate), 0)
        b = base.get(crate, 0)
        if self.args.init in (name, "all"):
            base[crate] = n
        elif n > b:
            print(f"FAIL {self.where}: {name} in {crate}: {n} (baseline {b})")
            self.failed = True
        elif n < b:
            print(f"down {self.where}: {name} in {crate}: {n} (baseline {b})")
            self.lowered = True
            if self.args.update:
                base[crate] = n


def parse_args():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="lint-ratchet.toml")
    ap.add_argument("--update", action="store_true", help="lower baselines to the current counts")
    ap.add_argument(
        "--init",
        metavar="LINT",
        help="record the current counts of LINT (or of every lint: all) as its baseline",
    )
    return ap.parse_args()


def main():
    args = parse_args()
    root = os.path.dirname(os.path.abspath(args.config))
    with open(args.config, "rb") as f:
        cfg = tomllib.load(f)
    cfg["_header"] = read_header(args.config)
    run = Ratchet(args)
    for ws in cfg.get("workspace", []):
        run.workspace(root, ws)
    if args.update or args.init:
        write_config(args.config, cfg)
    elif run.lowered:
        print("Counts went down: run scripts/lint-ratchet.py --update and commit lint-ratchet.toml")
    if run.failed:
        print("A ratcheted lint has new findings: fix them (or allow one locally with a reason).")
        sys.exit(1)


if __name__ == "__main__":
    main()
