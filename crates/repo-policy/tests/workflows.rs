//! Every GitHub Actions workflow file must parse as YAML and have `on` and `jobs`: GitHub
//! silently runs nothing for a workflow it cannot load, so a parse error turns CI off unseen.

use std::fs;
use std::path::{Path, PathBuf};
use yaml_rust2::{Yaml, YamlLoader};

fn repo_root() -> PathBuf {
    let mut d = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    while !d.join(".git").exists() {
        assert!(d.pop(), "no repository root above the policy crate");
    }
    d
}

/// The load problems of one workflow file `p`: a YAML parse error or a missing `on`/`jobs`.
fn workflow_problems(p: &Path, bad: &mut Vec<String>) {
    let text = fs::read_to_string(p).expect("read workflow");
    let docs = match YamlLoader::load_from_str(&text) {
        Err(err) => return bad.push(format!("{}: {err}", p.display())),
        Ok(docs) => docs,
    };
    let doc = docs.first().cloned().unwrap_or(Yaml::Null);
    for key in ["on", "jobs"] {
        if doc[key].is_badvalue() {
            bad.push(format!("{}: no top-level `{key}`", p.display()));
        }
    }
}

// TRLC-LINKS: REQ-SIM-070
#[test]
fn workflow_files_parse() {
    let dir = repo_root().join(".github/workflows");
    let mut seen = 0;
    let mut bad = Vec::new();
    for e in fs::read_dir(&dir).expect("read .github/workflows") {
        let p = e.expect("directory entry").path();
        let ext = p.extension().and_then(|x| x.to_str()).unwrap_or("");
        if ext == "yml" || ext == "yaml" {
            seen += 1;
            workflow_problems(&p, &mut bad);
        }
    }
    assert!(seen > 0, "no workflow files in {}", dir.display());
    assert!(
        bad.is_empty(),
        "workflow files GitHub cannot load: {bad:#?}"
    );
}
