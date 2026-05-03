//! Diff two benchmark runs.

use std::collections::{BTreeMap, BTreeSet};
use std::io::Write;
use std::path::{Path, PathBuf};

#[derive(serde::Deserialize)]
struct FailuresFile {
    failed_nets: Vec<String>,
    #[serde(default)]
    counts_by_kind: BTreeMap<String, usize>,
    records: Vec<EventRecordIo>,
}

#[derive(serde::Deserialize)]
struct EventRecordIo {
    net_name: String,
    kind: String,
    blockers: Vec<String>,
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.len() < 2 {
        eprintln!("usage: bench-diff <run-a> <run-b>");
        std::process::exit(2);
    }
    let path_a = resolve_failures_json(&PathBuf::from(&args[0]))?;
    let path_b = resolve_failures_json(&PathBuf::from(&args[1]))?;

    let raw_a = std::fs::read_to_string(&path_a)?;
    let raw_b = std::fs::read_to_string(&path_b)?;
    let file_a: FailuresFile = serde_json::from_str(&raw_a)?;
    let file_b: FailuresFile = serde_json::from_str(&raw_b)?;

    print_diff(&file_a, &file_b, &path_a, &path_b, &mut std::io::stdout())?;
    Ok(())
}

fn resolve_failures_json(p: &Path) -> Result<PathBuf, String> {
    if p.is_file() {
        return Ok(p.to_path_buf());
    }
    let candidate = p.join("board.router_failures.json");
    if candidate.is_file() {
        return Ok(candidate);
    }
    Err(format!(
        "no failures JSON at {} or {}",
        p.display(),
        candidate.display()
    ))
}

fn aggregate_blockers_by_net(file: &FailuresFile) -> BTreeMap<String, BTreeSet<String>> {
    let mut out: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    for r in &file.records {
        let is_recovery = matches!(
            r.kind.as_str(),
            "recovered_by_ripup"
                | "recovered_by_rescue"
                | "recovered_by_recursive_shove"
                | "recovered_by_final_shove"
        );
        if is_recovery {
            continue;
        }
        let entry = out.entry(r.net_name.clone()).or_default();
        for blocker in &r.blockers {
            // Strip our "@x.y,L" suffix to compare across runs.
            let net = blocker.split('@').next().unwrap_or(blocker).to_string();
            entry.insert(net);
        }
    }
    out
}

fn print_diff(
    a: &FailuresFile,
    b: &FailuresFile,
    path_a: &Path,
    path_b: &Path,
    out: &mut impl Write,
) -> std::io::Result<()> {
    writeln!(out, "=== Bench diff ===")?;
    writeln!(
        out,
        "A: {}  failed_nets={}",
        path_a.display(),
        a.failed_nets.len()
    )?;
    writeln!(
        out,
        "B: {}  failed_nets={}",
        path_b.display(),
        b.failed_nets.len()
    )?;
    writeln!(out)?;

    let set_a: BTreeSet<&String> = a.failed_nets.iter().collect();
    let set_b: BTreeSet<&String> = b.failed_nets.iter().collect();
    let stable: Vec<_> = set_a.intersection(&set_b).cloned().collect();
    let regressed: Vec<_> = set_b.difference(&set_a).cloned().collect();
    let recovered: Vec<_> = set_a.difference(&set_b).cloned().collect();

    writeln!(out, "Failed nets:")?;
    writeln!(
        out,
        "  Stable failed ({}):  {}",
        stable.len(),
        stable
            .iter()
            .map(|s| s.as_str())
            .collect::<Vec<_>>()
            .join(", ")
    )?;
    writeln!(
        out,
        "  Regressed ({}):       {}",
        regressed.len(),
        regressed
            .iter()
            .map(|s| s.as_str())
            .collect::<Vec<_>>()
            .join(", ")
    )?;
    writeln!(
        out,
        "  Recovered ({}):       {}",
        recovered.len(),
        recovered
            .iter()
            .map(|s| s.as_str())
            .collect::<Vec<_>>()
            .join(", ")
    )?;
    writeln!(out)?;

    writeln!(out, "Counts by kind delta (B − A):")?;
    let all_kinds: BTreeSet<&String> = a
        .counts_by_kind
        .keys()
        .chain(b.counts_by_kind.keys())
        .collect();
    for kind in all_kinds {
        let av = a.counts_by_kind.get(kind).copied().unwrap_or(0) as i64;
        let bv = b.counts_by_kind.get(kind).copied().unwrap_or(0) as i64;
        let delta = bv - av;
        writeln!(out, "  {:<30}: {} ← {}  ({:+})", kind, bv, av, delta)?;
    }
    writeln!(out)?;

    writeln!(out, "Stable-failed blocker delta:")?;
    let blockers_a = aggregate_blockers_by_net(a);
    let blockers_b = aggregate_blockers_by_net(b);
    for net in &stable {
        let empty = BTreeSet::new();
        let ba = blockers_a.get(*net).unwrap_or(&empty);
        let bb = blockers_b.get(*net).unwrap_or(&empty);
        let added: Vec<_> = bb.difference(ba).collect();
        let removed: Vec<_> = ba.difference(bb).collect();
        writeln!(out, "  {}", net)?;
        if !added.is_empty() {
            writeln!(
                out,
                "    + {}",
                added
                    .iter()
                    .map(|s| s.as_str())
                    .collect::<Vec<_>>()
                    .join(", ")
            )?;
        }
        if !removed.is_empty() {
            writeln!(
                out,
                "    − {}",
                removed
                    .iter()
                    .map(|s| s.as_str())
                    .collect::<Vec<_>>()
                    .join(", ")
            )?;
        }
        if added.is_empty() && removed.is_empty() {
            writeln!(out, "    (no blocker change)")?;
        }
    }

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;

    fn synth(failed_nets: &[&str], records: &[(&str, &str, &[&str])]) -> FailuresFile {
        FailuresFile {
            failed_nets: failed_nets.iter().map(|s| s.to_string()).collect(),
            counts_by_kind: BTreeMap::new(),
            records: records
                .iter()
                .map(|(net, kind, blockers)| EventRecordIo {
                    net_name: net.to_string(),
                    kind: kind.to_string(),
                    blockers: blockers.iter().map(|s| s.to_string()).collect(),
                })
                .collect(),
        }
    }

    #[test]
    fn diff_classifies_regressed_recovered_stable() {
        let a = synth(
            &["X", "Y"],
            &[
                ("X", "main_route_failed", &["A", "B"]),
                ("Y", "rescue_failed", &["A"]),
            ],
        );
        let b = synth(
            &["X", "Z"],
            &[
                ("X", "main_route_failed", &["B", "C"]),
                ("Z", "main_route_failed", &["D"]),
            ],
        );
        let mut out = Vec::<u8>::new();
        print_diff(&a, &b, Path::new("a"), Path::new("b"), &mut out).unwrap();
        let text = String::from_utf8(out).unwrap();
        assert!(text.contains("Stable failed (1):"));
        assert!(text.contains("X"));
        assert!(text.contains("Regressed (1):"));
        assert!(text.contains("Z"));
        assert!(text.contains("Recovered (1):"));
        assert!(text.contains("Y"));
        assert!(text.contains("+ C"));
        assert!(text.contains("− A"));
    }
}
