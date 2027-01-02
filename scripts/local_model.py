# SPDX-License-Identifier: GPL-3.0-or-later
# ENGMODEL-OWNER-UNIT: FU-SIM-POLICY
"""Take the references to other models out of a copy of the model, for the tools that read one model alone.

local_model.py DIR changes the files in DIR. model/generate.sh (engview) and scripts/quint.sh (engquint) use it;
engdoc reads the model itself, with the models it depends on.
"""

import re
import sys
from pathlib import Path

import yaml

BOOL = "tag:yaml.org,2002:bool"


class Loader(yaml.SafeLoader):
    """YAML 1.2 booleans only: by PyYAML's rules of 1.1 the key "on" of a transition would be true."""


Loader.yaml_implicit_resolvers = {
    k: [r for r in v if r[0] != BOOL] for k, v in yaml.SafeLoader.yaml_implicit_resolvers.items()
}
Loader.add_implicit_resolver(BOOL, re.compile(r"^(?:true|false)$"), list("tf"))


# TRLC-LINKS: REQ-SIM-070
def is_foreign(element):
    """Whether a relationship or a flow step names an element of another model (`alias::ID`)."""
    return any("::" in v for v in element.values() if isinstance(v, str) and re.fullmatch(r"[\w:-]+", v))


# TRLC-LINKS: REQ-SIM-070
def bridged(targets, gone):
    """The steps `targets`, each of `gone` ({id: its next steps}) replaced by the steps after it."""
    out, todo, seen = [], list(targets), set()
    while todo:
        step = todo.pop(0)
        if step in seen:
            continue
        seen.add(step)
        if step in gone:
            todo = gone[step] + todo
        else:
            out.append(step)
    return out


# TRLC-LINKS: REQ-SIM-070
def without_foreign_steps(flow):
    """The flow without the steps that name another model; the steps around them are joined."""
    gone = {s["id"]: s.get("next", []) for s in flow["steps"] if is_foreign(s)}
    steps = [s for s in flow["steps"] if s["id"] not in gone]
    for step in steps:
        if "next" in step:
            step["next"] = bridged(step["next"], gone)
    return {**flow, "steps": steps, "entry": bridged(flow["entry"], gone)}


# TRLC-LINKS: REQ-SIM-070
def local_behavior(part):
    """The behavior without the relationships and flow steps that name another model."""
    relationships = [r for r in part["relationships"] if not is_foreign(r)]
    return {**part, "relationships": relationships, "flows": [without_foreign_steps(f) for f in part["flows"]]}


# TRLC-LINKS: REQ-SIM-070
def make_local(directory):
    """Rewrite the three files that can name another model."""
    files = {n: Path(directory) / f"{n}.yml" for n in ("engmod", "architecture", "behavior")}
    models = {n: yaml.load(p.read_text(), Loader=Loader) for n, p in files.items()}  # noqa: S506  Loader is a SafeLoader
    models["engmod"]["dependencies"] = []
    models["architecture"]["architecture"].pop("composition", None)
    models["behavior"]["behavior"] = local_behavior(models["behavior"]["behavior"])
    for name, path in files.items():
        path.write_text(yaml.safe_dump(models[name], sort_keys=False))


if __name__ == "__main__":
    make_local(sys.argv[1])
