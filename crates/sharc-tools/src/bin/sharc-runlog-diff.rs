// ENGMODEL-OWNER-UNIT: FU-TOOLS
//! sharc-runlog-diff: compare two core run logs (`SHARC_RUNLOG`, see `sharc::exec::RunLog`) of
//! the same program, the reference interpreter's and the fast tiers', and report the first
//! point where they disagree.
//!
//! ```text
//! SHARC_SLOW=1 SHARC_RUNLOG=/tmp/ref  <harness ...>
//!              SHARC_RUNLOG=/tmp/fast <harness ...>
//! sharc-runlog-diff /tmp/ref.0 /tmp/fast.0
//! ```
//!
//! For the ADSP-2146x: a SHARC+ core runs on the reference interpreter only (`Sharc::set_cpu`).
//!
//! Records are matched by instruction count: every record of the fast log needs a record of
//! the reference log with the same instruction count, cycle count, PC and state hash. The fast
//! tiers record less often (per block, not per instruction), so the reference log is the
//! superset. Exit status 0: no divergence, 1: divergence, 2: usage or I/O error.
use std::collections::HashMap;

const RECORD: usize = 29;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Rec {
    cycles: u64,
    insns: u64,
    pc: u32,
    kind: u8,
    hash: u64,
}

// TRLC-LINKS: REQ-SIM-002
fn kind(k: u8) -> &'static str {
    match k {
        0 => "run",
        1 => "step",
        2 => "block",
        3 => "general",
        4 => "full",
        _ => "?",
    }
}

// TRLC-LINKS: REQ-SIM-002
fn read(path: &str) -> Vec<Rec> {
    let b = std::fs::read(path).unwrap_or_else(|e| {
        eprintln!("{path}: {e}");
        std::process::exit(2)
    });
    let u64at = |c: &[u8], o: usize| u64::from_le_bytes(c[o..o + 8].try_into().expect("8 bytes"));
    b.chunks_exact(RECORD)
        .map(|c| Rec {
            cycles: u64at(c, 0),
            insns: u64at(c, 8),
            pc: u32::from_le_bytes(c[16..20].try_into().expect("4 bytes")),
            kind: c[20],
            hash: u64at(c, 21),
        })
        .collect()
}

// TRLC-LINKS: REQ-SIM-002
fn show(r: &Rec) -> String {
    format!(
        "insns {:>12} cycles {:>12} pc {:#08x} {:<7} hash {:016x}",
        r.insns,
        r.cycles,
        r.pc,
        kind(r.kind),
        r.hash
    )
}

// TRLC-LINKS: REQ-SIM-002
/// Whether the reference log has a record matching fast record `f` among `cands`.
fn agrees(reference: &[Rec], cands: &[usize], f: &Rec) -> bool {
    cands.iter().any(|&i| {
        let r = &reference[i];
        r.cycles == f.cycles && r.pc == f.pc && r.hash == f.hash
    })
}

/// The reference log, indexed by instruction count.
struct Reference {
    recs: Vec<Rec>,
    at: HashMap<u64, Vec<usize>>,
}

impl Reference {
    // TRLC-LINKS: REQ-SIM-002
    fn new(recs: Vec<Rec>) -> Reference {
        let mut at: HashMap<u64, Vec<usize>> = HashMap::new();
        for (k, r) in recs.iter().enumerate() {
            at.entry(r.insns).or_default().push(k);
        }
        Reference { recs, at }
    }

    // TRLC-LINKS: REQ-SIM-002
    /// The indices of the records at instruction count `insns`.
    fn cands(&self, insns: u64) -> &[usize] {
        self.at.get(&insns).map(Vec::as_slice).unwrap_or(&[])
    }

    // TRLC-LINKS: REQ-SIM-002
    /// Report the divergence at fast record `k` of `fast` (after the agreement `last_ok`).
    fn report(&self, fast: &[Rec], k: usize, last_ok: Option<&Rec>) {
        let f = &fast[k];
        let cands = self.cands(f.insns);
        println!("first divergence at fast record {k} of {}:", fast.len());
        println!("  fast      {}", show(f));
        if cands.is_empty() {
            println!("  reference has no record at this instruction count");
        }
        for &i in cands.iter().take(4) {
            println!("  reference {}", show(&self.recs[i]));
        }
        // the reference records around the cycle of the divergence
        let near = self.recs.partition_point(|r| r.cycles < f.cycles);
        for r in &self.recs[near.saturating_sub(2)..(near + 2).min(self.recs.len())] {
            println!("  ref near  {}", show(r));
        }
        match last_ok {
            Some(p) => println!(
                "last agreement: {} (narrow the window with SHARC_RUNLOG_FINE={}-{})",
                show(p),
                p.cycles,
                f.cycles + 1
            ),
            None => println!("no agreement before it"),
        }
    }
}

// TRLC-LINKS: REQ-SIM-002
// ENGMODEL-LINKS: IF-TOOLS-CLI
fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [a, b] = &args[..] else {
        eprintln!("usage: sharc-runlog-diff REFERENCE.log FAST.log");
        std::process::exit(2)
    };
    let (reference, fast) = (read(a), read(b));
    let reference = Reference::new(reference);
    let mut last_ok: Option<&Rec> = None;
    for (k, f) in fast.iter().enumerate() {
        if !agrees(&reference.recs, reference.cands(f.insns), f) {
            reference.report(&fast, k, last_ok);
            std::process::exit(1);
        }
        last_ok = Some(f);
    }
    println!(
        "no divergence: {} fast records all match ({} reference records)",
        fast.len(),
        reference.recs.len()
    );
}
