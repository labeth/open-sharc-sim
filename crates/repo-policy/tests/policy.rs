// ENGMODEL-OWNER-UNIT: FU-SIM-POLICY
//! Repository policy tests (see the crate README).

use repo_policy::{fnv1a, repo_root, tracked_files};
use std::fs;

const LICENCE: &str = "GPL-3.0-or-later";

/// Sibling repositories checked out next to this one (CI and the local workspace).
const SIBLINGS: &[&str] = &["open-sharc-toolchain"];

/// Hashes of vendor and vendor-product names, exact case (FNV-1a 64 of the name).
const VENDOR_HASHES: &[u64] = &[
    0xe881f8063fb32e49,
    0x695e3e6014116e69,
    0x787c15b5462dcb23,
    0x8c9476c0a9893a43,
    0x7999fc7a8c006fb6,
    0xf5df852869b720d6,
    0x28b8e4eece31a676,
    0x8113b1128068068c,
    0x478e087bf59703ac,
    0x0b7bc596b2df93ff,
    0xfda1bca6851457fb,
    0x397df863b4bb579b,
    0xd314bb9a83a5971b,
    0xca93255d13dd08eb,
    0xead17086492da759,
    0x6d36b717fe4d62f9,
    0xe57ff0846630b2b4,
    0x030ce9044a2b14d4,
];

/// Crates whose source files model documented behaviour and must cite their sources.
const CITING_CRATES: &[&str] = &["sharc", "sharc-chip", "adsp2146x"];

/// Source files of those crates that model no documented behaviour (glue, CLI, test support).
const CITATION_EXEMPT: &[&str] = &[
    "crates/adsp2146x/src/mock.rs",       // test support (mock CPU port)
    "crates/adsp2146x/src/tests_lp.rs",   // tests
    "crates/adsp2146x/src/tests_twi.rs",  // tests
    "crates/adsp2146x/src/tests_uart.rs", // tests
];

/// A citation: a spec, a manual, a standard or one of our own format documents.
const CITATION_MARKERS: &[&str] = &[
    "spec 0",
    "spec 1",
    "§",
    "UM10",
    "Table ",
    "PGR",
    "HWR",
    "data sheet",
    "datasheet",
    "loader manual",
    "JEDEC",
    "USB 2",
    "UAC2",
    "USB MIDI",
    "gABI",
    "DWARF",
    "ISO",
    "RFC",
    "IEEE",
    "docs/",
    "SVD",
    "usbip_protocol",
    "ARM",
    "Armv7",
    "Armv6",
    "TRM",
    "chapter",
    "ch. ",
    "USB/IP",
    "remote serial protocol",
    "Debug Adapter Protocol",
];

/// Whether a member crate's Cargo.toml text declares an allowed licence.
fn crate_licence_ok(f: &str, t: &str) -> bool {
    let mit_ok = MIT_CRATES.contains(&f) && t.contains("license = \"MIT\"");
    mit_ok
        || t.contains("license.workspace = true")
        || t.contains(&format!("license = \"{LICENCE}\""))
}

/// Whether a tracked path is a member crate's Cargo.toml (`crates/<name>/Cargo.toml`).
fn is_member_manifest(f: &str) -> bool {
    f.starts_with("crates/") && f.ends_with("/Cargo.toml") && f.matches('/').count() == 2
}

// TRLC-LINKS: REQ-SIM-070
#[test]
fn licence_fields() {
    let root = repo_root();
    let ws = fs::read_to_string(root.join("Cargo.toml")).unwrap();
    assert!(
        ws.contains(&format!("license = \"{LICENCE}\"")),
        "workspace Cargo.toml must declare license = \"{LICENCE}\""
    );
    let mut bad: Vec<String> = tracked_files()
        .into_iter()
        .filter(|f| is_member_manifest(f))
        .filter(|f| !crate_licence_ok(f, &fs::read_to_string(root.join(f)).unwrap()))
        .collect();
    let fuzz = fs::read_to_string(root.join("fuzz/Cargo.toml"));
    if fuzz.is_ok_and(|t| !t.contains(&format!("license = \"{LICENCE}\""))) {
        bad.push("fuzz/Cargo.toml".into());
    }
    assert!(bad.is_empty(), "crates not under {LICENCE}: {bad:?}");
}

/// Crates that stay MIT so that MIT code can link them.
const MIT_CRATES: &[&str] = &["crates/sim-core/Cargo.toml"];

/// Tracked files written by others that keep their own SPDX licence (none at present).
const THIRD_PARTY_SPDX: &[&str] = &[];

/// SPDX identifiers in a file's text that are not ours, as `file: id`.
fn foreign_spdx(f: &str, t: &str) -> Vec<String> {
    let marker = concat!("SPDX-License", "-Identifier:");
    t.lines()
        .filter(|l| l.contains(marker))
        .map(|l| l.split(marker).nth(1).unwrap_or("").trim())
        .filter(|id| *id != LICENCE)
        .map(|id| format!("{f}: {id}"))
        .collect()
}

// TRLC-LINKS: REQ-SIM-070
#[test]
fn licence_text_and_spdx() {
    let root = repo_root();
    let text = fs::read_to_string(root.join("LICENSE")).unwrap();
    assert!(
        text.contains("GNU GENERAL PUBLIC LICENSE") && text.contains("Version 3, 29 June 2007"),
        "LICENSE must hold the GPL-3.0 text"
    );
    let bad: Vec<String> = tracked_files()
        .into_iter()
        .filter(|f| !THIRD_PARTY_SPDX.contains(&f.as_str()))
        .filter_map(|f| {
            fs::read_to_string(root.join(&f))
                .ok()
                .map(|t| foreign_spdx(&f, &t))
        })
        .flatten()
        .collect();
    assert!(bad.is_empty(), "SPDX headers other than {LICENCE}: {bad:?}");
}

/// The registry crate a `[[package]]` block of Cargo.lock names, if it comes from a registry.
fn registry_crate(pkg: &str) -> Option<&str> {
    let name = pkg
        .lines()
        .find_map(|l| l.strip_prefix("name = \""))
        .map(|s| s.trim_end_matches('"'))?;
    pkg.contains("source = \"registry+").then_some(name)
}

/// The text of a file that a check needs: without it nothing would be compared.
// TRLC-LINKS: REQ-SIM-070
fn needed_text(path: &std::path::Path) -> String {
    fs::read_to_string(path).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
}

// TRLC-LINKS: REQ-SIM-070
#[test]
fn dependencies_recorded() {
    let root = repo_root();
    // A crate pulled in through a sibling repository's path dependency is recorded by that sibling.
    let mut listed = needed_text(&root.join("docs/third-party.md"));
    for sib in SIBLINGS {
        listed += &needed_text(&root.join("..").join(sib).join("docs/third-party.md"));
    }
    let files = tracked_files();
    let locks: Vec<_> = files.iter().filter(|f| f.ends_with("Cargo.lock")).collect();
    assert!(!locks.is_empty(), "no Cargo.lock is tracked");
    let mut missing = Vec::new();
    for f in locks {
        let lock = needed_text(&root.join(f));
        let crates: Vec<&str> = lock
            .split("[[package]]")
            .filter_map(registry_crate)
            .collect();
        assert!(!crates.is_empty(), "{f}: no registry crate found");
        let unlisted = crates
            .iter()
            .filter(|c| !listed.contains(&format!("`{c}`")));
        missing.extend(unlisted.map(|c| format!("{f}: {c}")));
    }
    assert!(
        missing.is_empty(),
        "registry crates missing from docs/third-party.md: {missing:?}"
    );
}

/// Whether a line holds a vendor name: a word, or two adjacent words with or without a space.
fn line_has_vendor_name(line: &str) -> bool {
    let words: Vec<&str> = line
        .split(|c: char| !(c.is_alphanumeric() || c == '-'))
        .filter(|w| !w.is_empty())
        .collect();
    let hit = |c: &str| VENDOR_HASHES.contains(&fnv1a(c));
    let single = words.iter().any(|w| hit(w));
    single
        || words
            .windows(2)
            .any(|p| hit(&format!("{} {}", p[0], p[1])) || hit(&format!("{}{}", p[0], p[1])))
}

/// `file:line` of every vendor name in a tracked text file (binary and huge files are skipped).
fn vendor_hits(f: &str, bytes: &[u8]) -> Vec<String> {
    if bytes.len() > 8 << 20 || bytes.contains(&0) {
        return Vec::new();
    }
    String::from_utf8_lossy(bytes)
        .lines()
        .enumerate()
        .filter(|(_, line)| line_has_vendor_name(line))
        .map(|(n, _)| format!("{f}:{}", n + 1))
        .collect()
}

// TRLC-LINKS: REQ-SIM-072
#[test]
fn no_vendor_names() {
    let root = repo_root();
    let hits: Vec<String> = tracked_files()
        .into_iter()
        .filter_map(|f| fs::read(root.join(&f)).ok().map(|b| vendor_hits(&f, &b)))
        .flatten()
        .collect();
    assert!(hits.is_empty(), "vendor names found: {hits:?}");
}

/// Content this project made itself, allowed despite the ban (prefix, suffix); each with its reason.
/// Every allowed file must have its sha256 listed in `<prefix>README.md` (its provenance record),
/// so a file without a recorded provenance cannot use the exception.
const CONTENT_ALLOWED: &[(&str, &str)] = &[];

/// The complaint for an allowed content file under prefix `p` whose sha256 its README lacks.
fn unrecorded_content(f: &str, p: &str) -> Option<String> {
    let readme = fs::read_to_string(repo_root().join(p).join("README.md")).unwrap_or_default();
    let out = std::process::Command::new("sha256sum")
        .arg(repo_root().join(f))
        .output()
        .expect("sha256sum");
    let sum = String::from_utf8_lossy(&out.stdout)
        .split_whitespace()
        .next()
        .unwrap_or("")
        .to_string();
    (sum.len() != 64 || !readme.contains(&sum))
        .then(|| format!("{f} (sha256 {sum} not recorded in {p}README.md)"))
}

/// The complaint for a tracked file that is firmware, content or a build output, if it is one.
fn banned_file(f: String) -> Option<String> {
    const BANNED_EXT: &[&str] = &[
        ".hxf", ".bin", ".img", ".ldr", ".dxe", ".doj", ".dlb", ".nam", ".wav", ".aif", ".aiff",
        ".flac", ".pcap", ".pcapng", ".sal", ".elf", ".hex",
    ];
    let allowed = CONTENT_ALLOWED
        .iter()
        .find(|(p, x)| f.starts_with(p) && f.ends_with(x));
    if let Some((p, _)) = allowed {
        return unrecorded_content(&f, p);
    }
    let low = f.to_lowercase();
    let in_build_dir = low.split('/').any(|p| p == "target");
    (in_build_dir || BANNED_EXT.iter().any(|e| low.ends_with(e))).then_some(f)
}

// TRLC-LINKS: REQ-SIM-073, REQ-SIM-032
#[test]
fn no_firmware_or_content_files() {
    let mut bad: Vec<String> = tracked_files()
        .into_iter()
        .filter_map(banned_file)
        .collect();
    bad.truncate(20);
    assert!(
        bad.is_empty(),
        "firmware, content or build files are tracked: {bad:?}"
    );
}

// TRLC-LINKS: REQ-SIM-071
#[test]
fn behaviour_files_cite_sources() {
    let root = repo_root();
    let mut bad = Vec::new();
    for f in tracked_files() {
        let Some(rest) = f.strip_prefix("crates/") else {
            continue;
        };
        let krate = rest.split('/').next().unwrap_or("");
        if !CITING_CRATES.contains(&krate) || !f.contains("/src/") || !f.ends_with(".rs") {
            continue;
        }
        if CITATION_EXEMPT.contains(&f.as_str()) {
            continue;
        }
        let text = fs::read_to_string(root.join(&f)).unwrap_or_default();
        if !CITATION_MARKERS.iter().any(|m| text.contains(m)) {
            bad.push(f);
        }
    }
    assert!(
        bad.is_empty(),
        "source files without a source citation: {bad:?}"
    );
}
