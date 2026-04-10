//! DRC feedback: parse kicad-cli DRC JSON output and compute per-net weight adjustments.

use std::path::Path;
use std::process::Command;

/// DRC results parsed from kicad-cli output.
#[derive(Debug, Clone)]
pub struct DrcResult {
    pub shorts: usize,
    pub unconnected: usize,
    /// Net names involved in violations.
    pub failed_nets: Vec<String>,
}

/// Run kicad-cli DRC on a PCB file and parse the JSON report.
///
/// Returns `None` if kicad-cli is not available or the command fails.
pub fn run_drc(pcb_path: &Path) -> Option<DrcResult> {
    let report_path = pcb_path.with_extension("drc.json");

    let output = Command::new("kicad-cli")
        .args([
            "pcb",
            "drc",
            "--format",
            "json",
            "--refill-zones",
            "--output",
            report_path.to_str()?,
            pcb_path.to_str()?,
        ])
        .output();

    let output = match output {
        Ok(o) => o,
        Err(e) => {
            eprintln!("pipeline: kicad-cli not available: {e}");
            return None;
        }
    };

    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        // kicad-cli returns non-zero even when DRC runs but finds violations.
        // The JSON report may still be written.
        if !report_path.exists() {
            eprintln!("pipeline: kicad-cli drc failed: {stderr}");
            return None;
        }
    }

    parse_drc_json(&report_path)
}

/// Parse a kicad-cli DRC JSON report file.
fn parse_drc_json(path: &Path) -> Option<DrcResult> {
    let text = std::fs::read_to_string(path).ok()?;
    let doc: serde_json::Value = serde_json::from_str(&text).ok()?;

    let mut shorts = 0usize;
    let mut unconnected = 0usize;
    let mut failed_nets = Vec::new();

    if let Some(violations) = doc.get("violations").and_then(|v| v.as_array()) {
        for v in violations {
            let _severity = v.get("severity").and_then(|s| s.as_str()).unwrap_or("");
            let type_name = v.get("type").and_then(|s| s.as_str()).unwrap_or("");
            let desc = v.get("description").and_then(|s| s.as_str()).unwrap_or("");

            if type_name.contains("short") || desc.to_lowercase().contains("short") {
                shorts += 1;
            }
            if type_name.contains("unconnected") || desc.to_lowercase().contains("unconnected") {
                unconnected += 1;
            }

            // Extract net names from items
            if let Some(items) = v.get("items").and_then(|i| i.as_array()) {
                for item in items {
                    if let Some(net) = item.get("net").and_then(|n| n.as_str()) {
                        if !net.is_empty() && !failed_nets.contains(&net.to_string()) {
                            failed_nets.push(net.to_string());
                        }
                    }
                }
            }
        }
    }

    // Also check "unconnected_items" array (kicad-cli outputs these separately)
    if let Some(items) = doc.get("unconnected_items").and_then(|v| v.as_array()) {
        unconnected += items.len();
        for item in items {
            if let Some(desc) = item.get("description").and_then(|s| s.as_str()) {
                // Try to extract net name from description
                if let Some(net_start) = desc.find("Net: ") {
                    let rest = &desc[net_start + 5..];
                    if let Some(end) = rest.find(|c: char| c == ')' || c == ';' || c == ',') {
                        let net = rest[..end].trim().to_string();
                        if !net.is_empty() && !failed_nets.contains(&net) {
                            failed_nets.push(net);
                        }
                    }
                }
            }
        }
    }

    Some(DrcResult {
        shorts,
        unconnected,
        failed_nets,
    })
}

/// Compute per-net weight vector from DRC failures.
///
/// Nets that appear in the failed list get higher weight for the next placement
/// round. Returns a weight vector indexed by net index in the placer input.
pub fn compute_net_weights(
    net_names: &[String],
    failed_nets: &[String],
    base_weight: f64,
    failure_boost: f64,
) -> Vec<f64> {
    net_names
        .iter()
        .map(|name| {
            if failed_nets.contains(name) {
                base_weight + failure_boost
            } else {
                base_weight
            }
        })
        .collect()
}

/// Score a DRC result: lower is better. Shorts are penalized 10x vs unconnected.
pub fn score_drc(drc: &DrcResult) -> f64 {
    (drc.shorts as f64) * 10.0 + (drc.unconnected as f64)
}
