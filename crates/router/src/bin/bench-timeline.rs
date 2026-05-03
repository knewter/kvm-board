//! Print per-net failure/recovery timeline for a benchmark run.

use std::collections::BTreeMap;
use std::io::Write;
use std::path::PathBuf;

use pcb_router::routing_types::RoutingEventKind;

#[derive(serde::Deserialize)]
struct FailuresFile {
    #[serde(default)]
    failed_nets: Vec<String>,
    #[serde(default)]
    #[allow(dead_code)]
    counts_by_kind: BTreeMap<String, usize>,
    #[serde(default)]
    event_record_count: usize,
    #[serde(default)]
    records: Vec<EventRecordIo>,
}

#[derive(serde::Deserialize)]
struct EventRecordIo {
    net_name: String,
    kind: String,
    stage: String,
    detail: String,
    location: Option<LocationIo>,
    blockers: Vec<String>,
}

#[derive(serde::Deserialize)]
struct LocationIo {
    x: f64,
    y: f64,
    layer: u8,
}

fn parse_kind(s: &str) -> Option<RoutingEventKind> {
    match s {
        "main_route_failed" => Some(RoutingEventKind::MainRouteFailed),
        "partial_route_failed" => Some(RoutingEventKind::PartialRouteFailed),
        "ripup_exhausted" => Some(RoutingEventKind::RipupExhausted),
        "rescue_failed" => Some(RoutingEventKind::RescueFailed),
        "via_track_collision_drop" => Some(RoutingEventKind::ViaTrackCollisionDrop),
        "via_via_collision_drop" => Some(RoutingEventKind::ViaViaCollisionDrop),
        "via_pad_collision_drop" => Some(RoutingEventKind::ViaPadCollisionDrop),
        "trace_pad_collision_drop" => Some(RoutingEventKind::TracePadCollisionDrop),
        "trace_via_collision_drop" => Some(RoutingEventKind::TraceViaCollisionDrop),
        "trace_trace_collision_drop" => Some(RoutingEventKind::TraceTraceCollisionDrop),
        "recovered_by_ripup" => Some(RoutingEventKind::RecoveredByRipup),
        "recovered_by_rescue" => Some(RoutingEventKind::RecoveredByRescue),
        "recovered_by_recursive_shove" => Some(RoutingEventKind::RecoveredByRecursiveShove),
        "recovered_by_final_shove" => Some(RoutingEventKind::RecoveredByFinalShove),
        _ => None,
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() {
        eprintln!("usage: bench-timeline <run-dir-or-failures-json> [--net <NAME>]");
        std::process::exit(2);
    }

    let mut filter_net: Option<String> = None;
    let mut path_str: Option<String> = None;
    let mut iter = args.into_iter();
    while let Some(arg) = iter.next() {
        match arg.as_str() {
            "--net" => filter_net = iter.next(),
            other => path_str = Some(other.to_string()),
        }
    }
    let path_str = path_str.ok_or("missing run-dir or failures-json path")?;

    let path = resolve_failures_json(&PathBuf::from(&path_str))?;
    let raw = std::fs::read_to_string(&path)?;
    let file: FailuresFile = serde_json::from_str(&raw)?;

    print_timeline_to(&file, filter_net.as_deref(), &mut std::io::stdout())?;
    Ok(())
}

fn resolve_failures_json(p: &std::path::Path) -> Result<PathBuf, String> {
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

fn print_timeline_to(
    file: &FailuresFile,
    filter_net: Option<&str>,
    out: &mut impl Write,
) -> std::io::Result<()> {
    writeln!(out, "=== Per-net timeline ===")?;
    writeln!(out, "Failed nets: {}", file.failed_nets.len())?;
    writeln!(out, "Total event records: {}", file.event_record_count)?;
    writeln!(out)?;

    // Group by net.
    let mut by_net: BTreeMap<String, Vec<&EventRecordIo>> = BTreeMap::new();
    for r in &file.records {
        if let Some(filt) = filter_net {
            if r.net_name != filt {
                continue;
            }
        }
        by_net.entry(r.net_name.clone()).or_default().push(r);
    }

    let failed: std::collections::BTreeSet<&String> = file.failed_nets.iter().collect();

    for (net, mut events) in by_net {
        events.sort_by(|a, b| a.stage.cmp(&b.stage));
        let final_state = if failed.contains(&net) {
            "failed"
        } else if events
            .iter()
            .any(|e| parse_kind(&e.kind).map_or(false, |k| !k.is_failure()))
        {
            "recovered"
        } else {
            "routed cleanly"
        };
        writeln!(out, "{} ({})", net, final_state)?;
        for e in events {
            let loc = e
                .location
                .as_ref()
                .map(|l| format!("({:.3}, {:.3}, L{})", l.x, l.y, l.layer))
                .unwrap_or_else(|| "-".to_string());
            let blockers = if e.blockers.is_empty() {
                "(none)".to_string()
            } else {
                e.blockers.join(", ")
            };
            writeln!(
                out,
                "  {:<32} {:<26} blockers: {}\n    detail: {}\n    loc: {}",
                e.stage, e.kind, blockers, e.detail, loc
            )?;
        }
        writeln!(out)?;
    }

    // Aggregate top blockers across failure-kind records.
    let mut blocker_counts: BTreeMap<String, usize> = BTreeMap::new();
    let mut blocker_nets: BTreeMap<String, std::collections::BTreeSet<String>> = BTreeMap::new();
    for r in &file.records {
        let Some(kind) = parse_kind(&r.kind) else {
            continue;
        };
        if !kind.is_failure() {
            continue;
        }
        for blocker in &r.blockers {
            // Strip our "@x.y,L" suffix if present to get the net name only.
            let net = blocker.split('@').next().unwrap_or(blocker).to_string();
            *blocker_counts.entry(net.clone()).or_insert(0) += 1;
            blocker_nets
                .entry(net)
                .or_default()
                .insert(r.net_name.clone());
        }
    }
    let mut top: Vec<(String, usize, usize)> = blocker_counts
        .into_iter()
        .map(|(name, count)| {
            let n_distinct = blocker_nets.get(&name).map(|s| s.len()).unwrap_or(0);
            (name, count, n_distinct)
        })
        .collect();
    top.sort_by(|a, b| b.1.cmp(&a.1));
    top.truncate(10);

    writeln!(out, "=== Aggregate blockers ===")?;
    for (name, count, n_distinct) in top {
        writeln!(
            out,
            "  {:<30} ({} mentions across {} failed nets)",
            name, count, n_distinct
        )?;
    }

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn timeline_groups_events_per_net() {
        let file = FailuresFile {
            failed_nets: vec!["A".to_string()],
            counts_by_kind: BTreeMap::new(),
            event_record_count: 2,
            records: vec![
                EventRecordIo {
                    net_name: "A".to_string(),
                    kind: "main_route_failed".to_string(),
                    stage: "pathfinder.order00.pass00".to_string(),
                    detail: "test".to_string(),
                    location: None,
                    blockers: vec!["B".to_string()],
                },
                EventRecordIo {
                    net_name: "C".to_string(),
                    kind: "recovered_by_ripup".to_string(),
                    stage: "ripup.iter.00".to_string(),
                    detail: "ripped D".to_string(),
                    location: None,
                    blockers: vec!["D".to_string()],
                },
            ],
        };
        let mut out = Vec::<u8>::new();
        print_timeline_to(&file, None, &mut out).unwrap();
        let text = String::from_utf8(out).unwrap();
        assert!(text.contains("A (failed)"));
        assert!(text.contains("C (recovered)"));
        assert!(text.contains("B"));
        assert!(text.contains("D"));
    }
}
