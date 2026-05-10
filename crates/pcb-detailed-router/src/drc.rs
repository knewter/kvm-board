//! DRC runner and minimal KiCad PCB exporter for Phase 4.8 multi-round loop.
//!
//! The minimal exporter here produces just enough of a KiCad PCB file for
//! kicad-cli DRC to evaluate connectivity — net declarations, pads with net IDs,
//! segments, and vias. It mirrors pcb-engine's kicad_export.rs but lives here
//! to avoid a circular dependency (pcb-engine depends on pcb-detailed-router).

use std::collections::BTreeMap;
use std::path::Path;

use pcb_pipeline::feedback::DrcResult;
use pcb_world::{SpatialWorld, Stage, WorldObject};

// ─── FilteredDrcResult ───────────────────────────────────────────────────────

/// Wraps `pcb_pipeline::feedback::DrcResult` with a list of violations
/// dropped by the noise filter. Phase 4.9.4 keeps the legacy DrcResult
/// untouched (no second legacy-router change beyond RescueBudget) and
/// instead carries the filter outcome alongside it.
#[derive(Debug, Clone)]
pub struct FilteredDrcResult {
    pub raw: pcb_pipeline::feedback::DrcResult,
    /// Reason strings for each dropped violation, kept for transparency.
    pub filtered_reasons: Vec<String>,
}

impl FilteredDrcResult {
    /// Other-violation count after filtering noise. Hint-generation
    /// callers should use this for severity gating.
    pub fn other_filtered(&self) -> usize {
        self.raw.other_violations.saturating_sub(self.filtered_reasons.len())
    }

    /// Returns a `DrcResult` clone with `other_violations` reduced by the
    /// filtered count. Used by hint builders that read `other_violations`
    /// to decide whether to skip generation.
    pub fn for_hint_generation(&self) -> pcb_pipeline::feedback::DrcResult {
        let mut filtered = self.raw.clone();
        filtered.other_violations = filtered
            .other_violations
            .saturating_sub(self.filtered_reasons.len());
        filtered
    }
}

/// Applies the Phase 4.9.4 noise filter, removing violations that are
/// rounding-noise disagreements between the router's clearance math and
/// kicad-cli's. Returns the wrapped result with dropped reasons listed.
///
/// Filters:
/// 1. `annular_width` violations on router-emitted vias (description starts
///    with "Via [") where actual width is within 0.02mm of the rule.
/// 2. `clearance` violations where actual is within 0.01mm of min.
///
/// Does NOT modify the raw DrcResult counts; only marks violations as
/// "filtered" so hint generation skips them.
///
/// Bypassable for debugging: `PCB_ENGINE_DRC_FILTER_NOISE=0`.
pub fn apply_drc_filter(
    raw: pcb_pipeline::feedback::DrcResult,
    drc_json_path: &std::path::Path,
) -> FilteredDrcResult {
    if std::env::var("PCB_ENGINE_DRC_FILTER_NOISE")
        .map(|v| v == "0")
        .unwrap_or(false)
    {
        return FilteredDrcResult { raw, filtered_reasons: Vec::new() };
    }

    let mut filtered_reasons: Vec<String> = Vec::new();
    let text = match std::fs::read_to_string(drc_json_path) {
        Ok(t) => t,
        Err(_) => return FilteredDrcResult { raw, filtered_reasons },
    };
    let doc: serde_json::Value = match serde_json::from_str(&text) {
        Ok(d) => d,
        Err(_) => return FilteredDrcResult { raw, filtered_reasons },
    };

    if let Some(violations) = doc.get("violations").and_then(|v| v.as_array()) {
        for v in violations {
            let type_name = v.get("type").and_then(|s| s.as_str()).unwrap_or("");
            let description = v.get("description").and_then(|s| s.as_str()).unwrap_or("");

            if type_name == "annular_width" {
                // Only filter annular_width violations on router-emitted vias
                // (KiCad's "Via [NET]" item description). Footprint pad annular
                // violations are real bugs and shouldn't be silently dropped.
                let on_router_via = v.get("items").and_then(|a| a.as_array()).map_or(false, |items| {
                    items.iter().any(|it| {
                        it.get("description")
                            .and_then(|s| s.as_str())
                            .map_or(false, |desc| desc.trim_start().starts_with("Via ["))
                    })
                });
                if on_router_via {
                    if let Some((rule_min, actual)) = parse_min_actual_from_description(description) {
                        if actual >= rule_min - 0.02 {
                            filtered_reasons.push(format!("annular_width within 0.02mm: {description}"));
                        }
                    }
                }
            } else if type_name == "clearance" {
                if let Some((rule_min, actual)) = parse_min_actual_from_description(description) {
                    if actual >= rule_min - 0.01 {
                        filtered_reasons.push(format!("clearance within 0.01mm: {description}"));
                    }
                }
            }
        }
    }

    FilteredDrcResult { raw, filtered_reasons }
}

/// Parse "min X mm; actual Y mm" pattern from a DRC violation description.
/// Format: "(board setup constraints min annular width 0.1000 mm; actual 0.0650 mm)"
fn parse_min_actual_from_description(desc: &str) -> Option<(f64, f64)> {
    let min_idx = desc.find("min")?;
    let actual_idx = desc.find("actual")?;
    if min_idx >= actual_idx { return None; }
    let min_part = &desc[min_idx..actual_idx];
    let actual_part = &desc[actual_idx..];
    let min = parse_first_mm(min_part)?;
    let actual = parse_first_mm(actual_part)?;
    Some((min, actual))
}

fn parse_first_mm(s: &str) -> Option<f64> {
    let pattern = " mm";
    let mm_idx = s.find(pattern)?;
    let before = &s[..mm_idx];
    let last_space = before.rfind(|c: char| c == ' ' || c == '(')?;
    before[last_space + 1..].trim().parse().ok()
}

// ─── DRC runner ──────────────────────────────────────────────────────────────

/// Run kicad-cli DRC on a PCB file and return the parsed result.
///
/// Returns `None` if kicad-cli is not available or the run fails.
///
/// Looks for kicad-cli in order:
/// 1. `KICAD_CLI_CMD` env var (e.g. `flatpak run --command=kicad-cli org.kicad.KiCad`)
/// 2. `kicad-cli` on PATH (delegates to pcb_pipeline::feedback::run_drc)
///
/// If the system kicad-cli has missing shared libraries (common on Manjaro),
/// set `KICAD_CLI_CMD=flatpak run --command=kicad-cli org.kicad.KiCad` to use
/// the flatpak build instead.
pub fn run_drc(pcb_path: &Path) -> Option<FilteredDrcResult> {
    // Check if user has overridden the kicad-cli command.
    if let Ok(cmd_str) = std::env::var("KICAD_CLI_CMD") {
        return run_drc_with_cmd(pcb_path, &cmd_str);
    }

    // Default: use pcb_pipeline's run_drc which calls `kicad-cli` directly.
    let report_path = pcb_path.with_extension("drc.json");
    let raw_opt = pcb_pipeline::feedback::run_drc(pcb_path);

    // If that fails (e.g. missing shared libs), try flatpak as fallback.
    if raw_opt.is_none() {
        eprintln!("phase4: kicad-cli failed; trying flatpak fallback...");
        return run_drc_with_cmd(
            pcb_path,
            "flatpak run --command=kicad-cli org.kicad.KiCad",
        );
    }

    raw_opt.map(|raw| apply_drc_filter(raw, &report_path))
}

/// Run DRC using an explicit command string (may include arguments like flatpak wrapper).
fn run_drc_with_cmd(pcb_path: &Path, cmd_str: &str) -> Option<FilteredDrcResult> {
    use std::process::Command;

    let mut parts = cmd_str.split_whitespace();
    let bin = parts.next()?;
    let prefix_args: Vec<&str> = parts.collect();

    let report_path = pcb_path.with_extension("drc.json");

    let output = Command::new(bin)
        .args(&prefix_args)
        .args([
            "pcb",
            "drc",
            "--format",
            "json",
            "--output",
            report_path.to_str()?,
            pcb_path.to_str()?,
        ])
        .output();

    let output = match output {
        Ok(o) => o,
        Err(e) => {
            eprintln!("phase4: kicad-cli ({bin}) not available: {e}");
            return None;
        }
    };

    if !output.status.success() && !report_path.exists() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        eprintln!("phase4: kicad-cli DRC failed: {stderr}");
        return None;
    }

    // Parse the JSON report using the same parser pcb_pipeline uses.
    // We re-implement a minimal call here since we can't call the private parse_drc_json.
    // Instead, call pcb_pipeline::feedback::run_drc on an already-written JSON file
    // by using a trick: write a minimal wrapper that just reads the file.
    // Actually pcb_pipeline::feedback has parse_drc_json as private, so we'll
    // just have the DRC run write the JSON and then call the public run_drc
    // which will see the already-written JSON and return it.
    //
    // Since pcb_pipeline::feedback::run_drc re-runs kicad-cli from scratch,
    // we instead parse the JSON ourselves using serde_json.
    let raw = parse_drc_json_from_file(&report_path)?;
    let filtered = apply_drc_filter(raw, &report_path);
    Some(filtered)
}

/// Parse a kicad-cli DRC JSON output file.
///
/// This is a simplified version of pcb_pipeline::feedback's parse_drc_json
/// that we need here to avoid re-running kicad-cli.
fn parse_drc_json_from_file(path: &Path) -> Option<DrcResult> {
    use pcb_pipeline::feedback::{
        DrcResult, FailedConnection, FailedConnectionEndpoint,
        FailedRefPair, ShortingItem,
    };

    let text = std::fs::read_to_string(path).ok()?;
    let doc: serde_json::Value = serde_json::from_str(&text).ok()?;

    let mut shorts = 0usize;
    let mut unconnected_from_violations = 0usize;
    let mut failed_nets: Vec<String> = Vec::new();
    let mut failed_ref_pairs: Vec<FailedRefPair> = Vec::new();
    let mut failed_connections: Vec<FailedConnection> = Vec::new();
    let mut shorting_items: Vec<ShortingItem> = Vec::new();
    let mut other_violations = 0usize;
    let mut violation_points: Vec<(f64, f64)> = Vec::new();

    if let Some(violations) = doc.get("violations").and_then(|v| v.as_array()) {
        for v in violations {
            let type_name = v.get("type").and_then(|s| s.as_str()).unwrap_or("");
            if type_name == "shorting_items" {
                shorts += 1;
            }
            if type_name == "unconnected_items" {
                unconnected_from_violations += 1;
            }
            let is_connectivity = type_name == "shorting_items" || type_name == "unconnected_items";
            if !type_name.is_empty() && !is_connectivity {
                other_violations += 1;
            }

            if let Some(items) = v.get("items").and_then(|i| i.as_array()) {
                for item in items {
                    if let Some(net) = item.get("net").and_then(|n| n.as_str()) {
                        if !net.is_empty() && !failed_nets.contains(&net.to_string()) {
                            failed_nets.push(net.to_string());
                        }
                    }
                    if !is_connectivity {
                        if let Some((x, y)) = item.get("pos").and_then(|pos| {
                            Some((pos.get("x")?.as_f64()?, pos.get("y")?.as_f64()?))
                        }) {
                            violation_points.push((x, y));
                        }
                    }
                }
            }

            if type_name == "shorting_items" {
                let mut net_names: Vec<String> = Vec::new();
                let mut endpoints: Vec<FailedConnectionEndpoint> = Vec::new();
                if let Some(items) = v.get("items").and_then(|i| i.as_array()) {
                    for item in items {
                        let ep = parse_endpoint(item);
                        if let Some(net) = ep.net_name.clone() {
                            if !net_names.contains(&net) {
                                net_names.push(net.clone());
                            }
                            if !failed_nets.contains(&net) {
                                failed_nets.push(net);
                            }
                        }
                        endpoints.push(ep);
                    }
                }
                net_names.sort();
                net_names.dedup();
                if !endpoints.is_empty() {
                    shorting_items.push(ShortingItem { net_names, endpoints });
                }
            }
        }
    }

    let unconnected = if let Some(items) = doc.get("unconnected_items").and_then(|v| v.as_array()) {
        for item in items {
            if let Some(entries) = item.get("items").and_then(|v| v.as_array()) {
                let mut refs: Vec<String> = Vec::new();
                let mut endpoints: Vec<FailedConnectionEndpoint> = Vec::new();
                for entry in entries {
                    let ep = parse_endpoint(entry);
                    if let Some(net) = ep.net_name.clone() {
                        if !failed_nets.contains(&net) {
                            failed_nets.push(net);
                        }
                    }
                    if let Some(reference) = ep.ref_name.clone() {
                        refs.push(reference);
                    }
                    endpoints.push(ep);
                }
                refs.sort();
                refs.dedup();
                if refs.len() == 2 {
                    let pair = FailedRefPair {
                        a_ref: refs[0].clone(),
                        b_ref: refs[1].clone(),
                    };
                    if !failed_ref_pairs.contains(&pair) {
                        failed_ref_pairs.push(pair);
                    }
                }
                let item_net = endpoints.iter().find_map(|ep| ep.net_name.clone());
                if !endpoints.is_empty() {
                    failed_connections.push(FailedConnection {
                        net_name: item_net,
                        endpoints,
                    });
                }
            }
        }
        items.len()
    } else {
        unconnected_from_violations
    };

    Some(DrcResult {
        shorts,
        unconnected,
        other_violations,
        failed_nets,
        failed_ref_pairs,
        failed_connections,
        shorting_items,
        violation_points,
    })
}

fn parse_endpoint(item: &serde_json::Value) -> pcb_pipeline::feedback::FailedConnectionEndpoint {
    use pcb_pipeline::feedback::{FailedConnectionEndpoint, FailedEndpointKind};

    let desc = item.get("description").and_then(|s| s.as_str()).unwrap_or("");

    // Detect kind from description prefix.
    let kind = if desc.starts_with("Via") {
        FailedEndpointKind::Via
    } else if desc.starts_with("Track") || desc.starts_with("Segment") {
        FailedEndpointKind::Track
    } else if desc.starts_with("Pad") {
        FailedEndpointKind::Pad
    } else if desc.starts_with("Zone") || desc.contains("Zone") {
        FailedEndpointKind::Zone
    } else {
        FailedEndpointKind::Unknown
    };

    // KiCad 10's drc.v1 schema embeds the net name inside the description:
    //   Track [+1V2] on F.Cu, length 1.0000 mm
    //   Via   [PWR_BTN_L] on F.Cu - B.Cu
    //   Pad 2 [+1V2] of pwr.U3 on F.Cu
    // The first `[…]` group is always the net. Older schemas used a separate
    // `item.net` field, which we still honor as a fallback.
    let net_from_brackets: Option<String> = {
        if let (Some(start), Some(end)) = (desc.find('['), desc.find(']')) {
            if start < end {
                Some(desc[start + 1..end].to_string())
            } else {
                None
            }
        } else {
            None
        }
    };
    let net_name = item
        .get("net")
        .and_then(|n| n.as_str())
        .filter(|s| !s.is_empty())
        .map(|s| s.to_string())
        .or(net_from_brackets);

    // For pads, KiCad 10 emits "Pad <pad_name> [<net>] of <ref> on <layer>".
    // Extract pad_name (token before `[`) and ref_name (token after `of`).
    let (ref_name, pad_name) = if kind == FailedEndpointKind::Pad {
        let pad = desc.strip_prefix("Pad ").and_then(|rest| {
            rest.split_whitespace()
                .next()
                .map(|s| s.trim_end_matches('[').to_string())
        });
        let r = desc
            .split(" of ")
            .nth(1)
            .and_then(|rest| rest.split_whitespace().next())
            .map(|s| s.to_string());
        (r, pad)
    } else {
        (None, None)
    };

    let pos = item.get("pos").and_then(|pos| {
        Some((pos.get("x")?.as_f64()?, pos.get("y")?.as_f64()?))
    });

    let layers = item.get("layers")
        .and_then(|l| l.as_array())
        .map(|arr| arr.iter().filter_map(|v| v.as_str().map(|s| s.to_string())).collect())
        .unwrap_or_default();

    FailedConnectionEndpoint {
        kind,
        net_name,
        ref_name,
        pad_name,
        pos,
        layers,
    }
}

#[cfg(test)]
mod parse_endpoint_tests {
    use super::*;
    use pcb_pipeline::feedback::FailedEndpointKind;

    fn endpoint(desc: &str) -> pcb_pipeline::feedback::FailedConnectionEndpoint {
        let v = serde_json::json!({"description": desc, "pos": {"x": 0, "y": 0}});
        parse_endpoint(&v)
    }

    #[test]
    fn extracts_net_from_track_description() {
        let ep = endpoint("Track [+1V2] on F.Cu, length 1.0000 mm");
        assert_eq!(ep.kind, FailedEndpointKind::Track);
        assert_eq!(ep.net_name.as_deref(), Some("+1V2"));
    }

    #[test]
    fn extracts_net_from_via_description() {
        let ep = endpoint("Via [PWR_BTN_L] on F.Cu - B.Cu");
        assert_eq!(ep.kind, FailedEndpointKind::Via);
        assert_eq!(ep.net_name.as_deref(), Some("PWR_BTN_L"));
    }

    #[test]
    fn extracts_net_ref_pad_from_pad_description() {
        let ep = endpoint("Pad 2 [+1V2] of pwr.U3 on F.Cu");
        assert_eq!(ep.kind, FailedEndpointKind::Pad);
        assert_eq!(ep.net_name.as_deref(), Some("+1V2"));
        assert_eq!(ep.ref_name.as_deref(), Some("pwr.U3"));
        assert_eq!(ep.pad_name.as_deref(), Some("2"));
    }

    #[test]
    fn falls_back_to_item_net_field_when_no_brackets() {
        let v = serde_json::json!({
            "description": "Some legacy short",
            "net": "/SLASH_NET",
            "pos": {"x": 0, "y": 0},
        });
        let ep = parse_endpoint(&v);
        assert_eq!(ep.net_name.as_deref(), Some("/SLASH_NET"));
    }
}

// ─── Minimal KiCad PCB exporter ──────────────────────────────────────────────

/// Export a SpatialWorld to a minimal KiCad PCB string for DRC purposes.
///
/// Emits:
/// - Net declarations (net 0 "", net 1 "/A", ...)
/// - Board outline (Edge.Cuts)
/// - Footprints with SMD pads carrying (net N "name") references
/// - Segment tracks with (net N)
/// - Vias with (net N)
///
/// This is sufficient for kicad-cli to compute connectivity and report
/// shorts and unconnected items.
pub fn export_world_for_drc(world: &SpatialWorld, dg: &designgraph::DesignGraph) -> String {
    let net_table = build_net_table(world);

    let mut s = String::new();
    s.push_str("(kicad_pcb (version 20240108) (generator pcb_engine_drc_export)\n");
    s.push_str("  (general (thickness 1.6))\n");
    write_layers(&mut s);
    write_setup(&mut s, dg);
    write_net_declarations(&mut s, &net_table);
    write_net_classes(&mut s, dg);
    write_board_outline(&mut s, world);
    write_components(&mut s, world, &net_table);
    write_tracks(&mut s, world, &net_table);
    write_vias(&mut s, world, &net_table);
    s.push_str(")\n");
    s
}

/// Emit a minimal `(setup …)` block. Most DRC rule values live in the
/// companion `.kicad_pro` file (see `export_kicad_pro_for_drc`), not in
/// the `.kicad_pcb`. KiCad rejects `(rules …)` inside this block.
fn write_setup(s: &mut String, _dg: &designgraph::DesignGraph) {
    s.push_str("  (setup\n");
    s.push_str("    (pad_to_mask_clearance 0)\n");
    s.push_str("    (allow_soldermask_bridges_in_footprints no)\n");
    s.push_str("  )\n");
}

/// Emit a `.kicad_pro` companion JSON file carrying router-targeted DRC
/// minimums. kicad-cli reads `<basename>.kicad_pro` alongside the
/// `<basename>.kicad_pcb` it's checking; without it, KiCad falls back to
/// its built-in defaults (`min_via_diameter` 0.5 mm, `min_track_width` 0.2
/// mm, etc.) and flags every microvia, every fine trace, and every PCB-edge
/// clearance as a false-positive violation.
///
/// Values are derived from `dg.board.stackup_vias` (smallest catalog entry
/// → microvia minimums) and `dg.board.net_classes` (smallest trace_width
/// → min_track_width).
pub fn export_kicad_pro_for_drc(dg: &designgraph::DesignGraph) -> String {
    let mut min_via_dia = f64::MAX;
    let mut min_via_drill = f64::MAX;
    let mut min_uvia_dia = f64::MAX;
    let mut min_uvia_drill = f64::MAX;
    let mut min_clearance = f64::MAX;
    for v in &dg.board.stackup_vias {
        let is_micro = (v.from == "F.Cu" && v.to == "In1.Cu")
            || (v.from == "In1.Cu" && v.to == "F.Cu");
        if is_micro {
            min_uvia_dia = min_uvia_dia.min(v.pad_diameter);
            min_uvia_drill = min_uvia_drill.min(v.drill);
        } else {
            min_via_dia = min_via_dia.min(v.pad_diameter);
            min_via_drill = min_via_drill.min(v.drill);
        }
        min_clearance = min_clearance.min(v.clearance);
    }
    let mut min_track_width: f64 = f64::MAX;
    for nc in &dg.board.net_classes {
        min_track_width = min_track_width.min(nc.trace_width);
        min_clearance = min_clearance.min(nc.clearance);
    }
    if !min_via_dia.is_finite() { min_via_dia = 0.20; }
    if !min_via_drill.is_finite() { min_via_drill = 0.08; }
    if !min_uvia_dia.is_finite() { min_uvia_dia = 0.20; }
    if !min_uvia_drill.is_finite() { min_uvia_drill = 0.08; }
    // KiCad checks blind/microvia geometry against `min_via_diameter` (not
    // `min_microvia_diameter`) when the via is tagged `via blind`. Pull the
    // umbrella min_via_diameter down to match microvia minimums so 0.23 mm
    // BGA microvias don't trigger false-positive `via_diameter` violations.
    min_via_dia = min_via_dia.min(min_uvia_dia);
    min_via_drill = min_via_drill.min(min_uvia_drill);
    if !min_track_width.is_finite() { min_track_width = 0.10; }
    if !min_clearance.is_finite() { min_clearance = 0.05; }
    let min_hole_to_hole = 0.20_f64.min(min_via_drill);

    // Emit the JSON manually to avoid pulling in serde_json schema. KiCad
    // reads the rules nested under board.design_settings.rules. Other
    // fields are required for a valid project file but minimal here.
    format!(
r#"{{
  "board": {{
    "design_settings": {{
      "rules": {{
        "min_clearance": {min_clearance},
        "min_track_width": {min_track_width},
        "min_via_diameter": {min_via_dia},
        "min_via_drill": {min_via_drill},
        "min_microvia_diameter": {min_uvia_dia},
        "min_microvia_drill": {min_uvia_drill},
        "min_through_hole_diameter": {min_via_drill},
        "min_hole_to_hole": {min_hole_to_hole},
        "min_copper_edge_clearance": 0.30,
        "min_via_annular_width": 0.05,
        "min_resolved_spokes": 2,
        "min_silk_clearance": 0.0,
        "min_text_height": 0.8,
        "min_text_thickness": 0.08,
        "max_error": 0.005,
        "min_connection": 0.0,
        "min_groove_width": 0.0,
        "min_hole_clearance": 0.15,
        "use_height_for_length_calcs": true,
        "solder_mask_to_copper_clearance": 0.0
      }},
      "rule_severities": {{
        "annular_width": "error",
        "clearance": "error",
        "copper_edge_clearance": "error",
        "courtyards_overlap": "error",
        "duplicate_footprints": "error",
        "footprint": "error",
        "footprint_symbol_mismatch": "ignore",
        "footprint_type_mismatch": "ignore",
        "hole_clearance": "error",
        "hole_to_hole": "error",
        "holes_co_located": "error",
        "isolated_copper": "warning",
        "library_footprint_issues": "ignore",
        "library_footprint_mismatch": "ignore",
        "malformed_courtyard": "error",
        "missing_courtyard": "ignore",
        "missing_footprint": "warning",
        "net_conflict": "warning",
        "padstack": "warning",
        "shorting_items": "error",
        "silk_edge_clearance": "warning",
        "silk_overlap": "warning",
        "skew_out_of_range": "warning",
        "solder_mask_bridge": "error",
        "starved_thermal": "error",
        "text_height": "warning",
        "text_thickness": "warning",
        "track_dangling": "warning",
        "track_width": "error",
        "tracks_crossing": "error",
        "unconnected_items": "error",
        "unresolved_variable": "error",
        "via_dangling": "warning",
        "zone_has_empty_net": "error",
        "zones_intersect": "error"
      }}
    }}
  }},
  "meta": {{ "version": 3 }},
  "net_settings": {{ "classes": [] }},
  "schematic": {{}},
  "sheets": [],
  "text_variables": {{}}
}}"#
    )
}

/// Emit `(net_class …)` blocks from `dg.board.net_classes` so kicad-cli DRC
/// uses the same clearance / trace_width / via_dia rules the router targeted.
/// Without this, KiCad falls back to board defaults (typically 0.20mm
/// clearance) and floods the report with thousands of false-positive
/// "annular_width" / "clearance" violations on routes the router placed
/// correctly per its own (tighter) per-class rules.
fn write_net_classes(s: &mut String, dg: &designgraph::DesignGraph) {
    for nc in &dg.board.net_classes {
        // KiCad format: (net_class "NAME" "optional description"
        let desc = nc.description.as_deref().unwrap_or("");
        s.push_str(&format!("  (net_class \"{}\" \"{}\"\n", nc.name, desc));
        s.push_str(&format!("    (clearance {})\n", nc.clearance));
        s.push_str(&format!("    (trace_width {})\n", nc.trace_width));
        s.push_str(&format!("    (via_dia {})\n", nc.via_dia));
        s.push_str(&format!("    (via_drill {})\n", nc.via_drill));
        if let Some(uvia_dia) = nc.uvia_dia {
            s.push_str(&format!("    (uvia_dia {})\n", uvia_dia));
        }
        if let Some(uvia_drill) = nc.uvia_drill {
            s.push_str(&format!("    (uvia_drill {})\n", uvia_drill));
        }
        for net in &nc.nets {
            s.push_str(&format!("    (add_net \"{}\")\n", net));
        }
        s.push_str("  )\n");
    }
}

fn build_net_table(world: &SpatialWorld) -> BTreeMap<String, usize> {
    use std::collections::BTreeSet;
    let mut net_names: BTreeSet<String> = BTreeSet::new();

    for (_, entry) in world.iter() {
        match &entry.object {
            WorldObject::Pad { net: Some(n), .. } => {
                net_names.insert(n.as_str().to_string());
            }
            WorldObject::Track { net, .. } => {
                net_names.insert(net.as_str().to_string());
            }
            WorldObject::Via { net, .. } => {
                net_names.insert(net.as_str().to_string());
            }
            _ => {}
        }
    }

    let mut table: BTreeMap<String, usize> = BTreeMap::new();
    table.insert(String::new(), 0);
    let mut id = 1usize;
    for name in net_names {
        if !name.is_empty() {
            table.insert(name, id);
            id += 1;
        }
    }
    table
}

fn write_layers(s: &mut String) {
    s.push_str("  (layers\n");
    s.push_str("    (0 \"F.Cu\" signal)\n");
    s.push_str("    (1 \"In1.Cu\" signal)\n");
    s.push_str("    (2 \"In2.Cu\" power)\n");
    s.push_str("    (3 \"In3.Cu\" power)\n");
    s.push_str("    (4 \"In4.Cu\" power)\n");
    s.push_str("    (31 \"B.Cu\" signal)\n");
    s.push_str("    (44 \"Edge.Cuts\" user)\n");
    s.push_str("    (49 \"F.Fab\" user)\n");
    s.push_str("  )\n");
}

fn write_net_declarations(s: &mut String, net_table: &BTreeMap<String, usize>) {
    let mut pairs: Vec<(usize, &str)> = net_table.iter().map(|(n, &id)| (id, n.as_str())).collect();
    pairs.sort_by_key(|&(id, _)| id);
    for (id, name) in pairs {
        s.push_str(&format!("  (net {} \"{}\")\n", id, name));
    }
}

fn write_board_outline(s: &mut String, world: &SpatialWorld) {
    use geo_types::Polygon;
    let Some(poly): &Option<Polygon<f64>> = &world.board_edge().polygon else {
        return;
    };
    let pts: Vec<(f64, f64)> = poly.exterior().points().map(|p| (p.x(), p.y())).collect();
    for w in pts.windows(2) {
        s.push_str(&format!(
            "  (gr_line (start {} {}) (end {} {}) (width 0.05) (layer \"Edge.Cuts\"))\n",
            w[0].0, w[0].1, w[1].0, w[1].1
        ));
    }
}

fn write_components(s: &mut String, world: &SpatialWorld, net_table: &BTreeMap<String, usize>) {
    use pcb_world::RefDes;
    use std::collections::HashMap;

    // Build map: ref_des -> [(pad_name, net_name_opt, offset_x, offset_y, layer, size)]
    type PadInfo = (String, Option<String>, f64, f64, String, f64);
    let mut comp_pads: HashMap<RefDes, Vec<PadInfo>> = HashMap::new();

    for (_, entry) in world.iter() {
        if let WorldObject::Pad {
            component, name, net, offset, shape, layer_set, ..
        } = &entry.object
        {
            let layer = layer_set.first().cloned().unwrap_or_else(|| "F.Cu".to_string());
            let size = match shape {
                pcb_world::PadShape::Rect { w, h } => (w + h) / 2.0,
                pcb_world::PadShape::Round { d } => *d,
                pcb_world::PadShape::Oval { w, h } => (w + h) / 2.0,
            };
            comp_pads.entry(component.clone()).or_default().push((
                name.clone(),
                net.as_ref().map(|n| n.as_str().to_string()),
                offset.0,
                offset.1,
                layer,
                size,
            ));
        }
    }

    for (_, entry) in world.iter() {
        if let WorldObject::Component {
            ref_des, footprint_id, pos, rotation_rad, layer, ..
        } = &entry.object
        {
            let rotation_deg = rotation_rad.to_degrees();
            s.push_str(&format!(
                "  (footprint \"{footprint_id}\" (layer \"{layer}\")\n    (at {} {} {})\n",
                pos.0, pos.1, rotation_deg,
            ));
            // Reference designators MUST live on F.SilkS / B.SilkS, not on
            // a copper layer. Putting them on F.Cu (the prior bug here)
            // makes kicad-cli flag every overlap with a routed trace as a
            // clearance violation, contributing ~500 false positives on
            // kvm round 0.
            let silk_layer = if layer == "B.Cu" { "B.SilkS" } else { "F.SilkS" };
            s.push_str(&format!(
                "    (fp_text reference \"{ref}\" (at 0 0) (layer \"{silk_layer}\") (effects (font (size 1 1) (thickness 0.15))))\n",
                ref = ref_des.as_str(), silk_layer = silk_layer,
            ));

            if let Some(pads) = comp_pads.get(ref_des) {
                let mut sorted_pads = pads.clone();
                sorted_pads.sort_by(|a, b| a.0.cmp(&b.0));
                for (pad_name, pad_net, ox, oy, pad_layer, size) in &sorted_pads {
                    let net_id = pad_net
                        .as_deref()
                        .and_then(|n| net_table.get(n))
                        .copied()
                        .unwrap_or(0);
                    let net_clause = if net_id > 0 {
                        format!(" (net {} \"{}\")", net_id, pad_net.as_deref().unwrap_or(""))
                    } else {
                        String::new()
                    };
                    s.push_str(&format!(
                        "    (pad \"{pad_name}\" smd rect (at {ox} {oy}) (size {size} {size}) (layers \"{pad_layer}\"){net_clause})\n",
                    ));
                }
            }
            s.push_str("  )\n");
        }
    }
}

fn write_tracks(s: &mut String, world: &SpatialWorld, net_table: &BTreeMap<String, usize>) {
    for (_, entry) in world.iter() {
        // Phase 3 GlobalRoute writes 1mm-gcell tracks as routing INTENT,
        // not physical copper. Emitting them produces ~1500 false-positive
        // `tracks_crossing` violations because power-net global routes
        // share gcells (Phase 4 resolves them via vias to plane layers,
        // but kicad-cli sees raw overlap on F.Cu).
        // See docs/superpowers/specs/2026-05-10-tracks-crossing-rootcause.md
        if !matches!(entry.source, Stage::Escape | Stage::DetailedRoute) {
            continue;
        }
        if let WorldObject::Track { net, layer, polyline, width } = &entry.object {
            let net_id = net_table.get(net.as_str()).copied().unwrap_or(0);
            for w in polyline.windows(2) {
                s.push_str(&format!(
                    "  (segment (start {} {}) (end {} {}) (width {}) (layer \"{}\") (net {}))\n",
                    w[0].0, w[0].1, w[1].0, w[1].1, width, layer, net_id
                ));
            }
        }
    }
}

fn write_vias(s: &mut String, world: &SpatialWorld, net_table: &BTreeMap<String, usize>) {
    for (_, entry) in world.iter() {
        if let WorldObject::Via { span, pos, padstack_id, net, .. } = &entry.object {
            let (size, drill) = via_size_drill(padstack_id);
            let net_id = net_table.get(net.as_str()).copied().unwrap_or(0);
            let kind = via_kind_keyword(&span.0, &span.1, drill);
            s.push_str(&format!(
                "  (via {}(at {} {}) (size {}) (drill {}) (layers \"{}\" \"{}\") (net {}))\n",
                kind, pos.0, pos.1, size, drill, span.0, span.1, net_id,
            ));
        }
    }
}

/// Pick the right via kind keyword for the KiCad PCB sexpr based on layer
/// span. We use a hybrid scheme empirically verified against kicad-cli 10:
///
/// - F.Cu ↔ B.Cu, drill ≥ 0.18 mm     → bare `(via …)` (thru-via)
/// - F.Cu ↔ In1.Cu (or In1↔F), drill ≤ 0.15 mm → `(via micro …)`
/// - else                              → `(via blind …)`
///
/// Why both micro and blind: `via micro` tells KiCad to allow co-located
/// stacking with a sibling micro at the same XY (otherwise we'd see
/// `holes_co_located` violations on every BGA microvia stack). `via blind`
/// is for the deeper In1↔B span where KiCad applies its blind/buried rules.
/// The reference `kvm-carrier_r3.kicad_pcb` happens to use `via blind` for
/// everything, but kicad-cli 10's holes_co_located check fires on co-located
/// `via blind`s and is silent on `via micro`s — so we deviate from the
/// reference here intentionally.
fn via_kind_keyword(layer_a: &str, layer_b: &str, drill: f64) -> &'static str {
    let is_full_thru = (layer_a == "F.Cu" && layer_b == "B.Cu")
        || (layer_a == "B.Cu" && layer_b == "F.Cu");
    if is_full_thru && drill >= 0.18 {
        return "";
    }
    let is_outer_to_first_inner = (layer_a == "F.Cu" && layer_b == "In1.Cu")
        || (layer_a == "In1.Cu" && layer_b == "F.Cu");
    if is_outer_to_first_inner && drill <= 0.15 {
        return "micro ";
    }
    "blind "
}

fn via_size_drill(padstack_id: &str) -> (f64, f64) {
    // Padstack ids encoded by the escape stage are `v{pad}_d{drill}`. Parse
    // back instead of pattern-matching substrings so DRC export matches the
    // actual catalog padstack that produced the via.
    designgraph::model::board::parse_padstack_id(padstack_id).unwrap_or((0.45, 0.20))
}
