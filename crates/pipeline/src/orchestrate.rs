//! Orchestration loop: place → export → finalize → extract pads → route → export → finalize → DRC.
//!
//! The key insight: the router needs **real pad positions** from embedded footprints,
//! not component centers. So we finalize (embed footprints) BEFORE routing to extract
//! actual pad coordinates, then route with those, then export+finalize again with routes.

use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use designgraph::DesignGraph;
use pcb_placer::config::PlacerConfig;
use pcb_placer::constraints::apply_constraints;
use pcb_placer::legalize::{clearance_nudge, legalize, sa_refine};
use pcb_placer::optimizer::place_with_inflation;
use pcb_router::router::{
    apply_direct_patch_hints_exact_gated_with_physical_layers_and_ignored_failures,
    apply_guided_patch_hints, apply_net_component_patch_hints_excluding_with_physical_layers,
    drop_orphan_via_hints, drop_short_hint_tracks, drop_short_hint_vias, is_power_net,
    route_design_v2_with_debug, BlockerOracle, DirectPatchHint, EscapeSiteAvoidHint,
    GuidedRescueHint, GuidedRescueTargetKind, NetComponentPatchCandidateKey, NetComponentPatchHint,
    OrphanCleanupHint, RoutingConfig, RoutingEventKind, RoutingEventRecord, RoutingResult,
    ShortRepairHint,
};

use crate::feedback::{
    compute_drc_violation_heatmap, compute_dynamic_near_pairs, compute_net_weights, merge_heatmaps,
    run_drc, score_drc, suggest_rotation_by_congestion, suggest_rotation_delta, DrcResult,
    FailedEndpointKind, FailedNetEndpoint,
};
use crate::finalize::finalize_pcb;
use crate::pcb_io::{apply_placement, build_placer_input, extract_footprint_extents};

fn repo_relative(rel: &str) -> PathBuf {
    let manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    manifest
        .parent()
        .and_then(|p| p.parent())
        .unwrap_or(&manifest)
        .join(rel)
}

fn physical_copper_layers_for_design(
    design: &DesignGraph,
    routing_config: &RoutingConfig,
) -> Vec<String> {
    design
        .board
        .stackup
        .as_ref()
        .map(|entries| {
            entries
                .iter()
                .map(|entry| entry.split(':').next().unwrap_or(entry).to_string())
                .collect()
        })
        .unwrap_or_else(|| routing_config.stackup.layer_names.clone())
}

fn plane_nets_for_design(design: &DesignGraph) -> HashSet<String> {
    design
        .board
        .stackup
        .as_ref()
        .map(|entries| {
            entries
                .iter()
                .filter_map(|entry| entry.split_once(':').map(|(_, net)| net.to_string()))
                .collect()
        })
        .unwrap_or_default()
}

// Per-round stage-time accumulators. We use a thread-local because the
// pipeline runs single-threaded inside one process, and the alternative
// (threading a `&mut StageTimings` through every helper that calls run_drc /
// finalize_pcb) would touch dozens of call sites for no analytic benefit.
// The sweep harness spawns separate processes for each pipeline run so
// thread-locals are safe.
thread_local! {
    static STAGE_PLACEMENT_NS: std::cell::Cell<u128> = const { std::cell::Cell::new(0) };
    static STAGE_ROUTING_NS:   std::cell::Cell<u128> = const { std::cell::Cell::new(0) };
    static STAGE_DRC_NS:       std::cell::Cell<u128> = const { std::cell::Cell::new(0) };
    static STAGE_FINALIZE_NS:  std::cell::Cell<u128> = const { std::cell::Cell::new(0) };
    static STAGE_EXTRACT_NS:   std::cell::Cell<u128> = const { std::cell::Cell::new(0) };
}

fn stage_reset() {
    STAGE_PLACEMENT_NS.with(|c| c.set(0));
    STAGE_ROUTING_NS.with(|c| c.set(0));
    STAGE_DRC_NS.with(|c| c.set(0));
    STAGE_FINALIZE_NS.with(|c| c.set(0));
    STAGE_EXTRACT_NS.with(|c| c.set(0));
}

fn stage_snapshot() -> StageTimings {
    StageTimings {
        placement_ms: STAGE_PLACEMENT_NS.with(|c| c.get()) / 1_000_000,
        routing_ms: STAGE_ROUTING_NS.with(|c| c.get()) / 1_000_000,
        drc_ms: STAGE_DRC_NS.with(|c| c.get()) / 1_000_000,
        finalize_ms: STAGE_FINALIZE_NS.with(|c| c.get()) / 1_000_000,
        extract_pads_ms: STAGE_EXTRACT_NS.with(|c| c.get()) / 1_000_000,
    }
}

#[inline]
fn time_stage_ns<R, F: FnOnce() -> R>(
    bucket: &'static std::thread::LocalKey<std::cell::Cell<u128>>,
    f: F,
) -> R {
    let start = Instant::now();
    let r = f();
    let dt = start.elapsed().as_nanos();
    bucket.with(|c| c.set(c.get() + dt));
    r
}

fn timed_run_drc(pcb_path: &Path) -> Option<DrcResult> {
    time_stage_ns(&STAGE_DRC_NS, || run_drc(pcb_path))
}

fn timed_finalize_pcb(pcb_path: &Path, design_path: &Path) {
    time_stage_ns(&STAGE_FINALIZE_NS, || finalize_pcb(pcb_path, design_path));
}

fn with_kicad_model_env(command: &mut Command) -> &mut Command {
    command.env("KVM_LOCAL_3DMODEL_DIR", repo_relative("hardware/3dmodels"));
    if std::env::var_os("KICAD9_3DMODEL_DIR").is_none() {
        command.env("KICAD9_3DMODEL_DIR", "/usr/share/kicad/3dmodels");
    }
    command
}

fn prepare_pcb_for_viewer_exports(pcb_path: &Path, board_name: &str) {
    let pcb = pcb_path.to_string_lossy().to_string();

    let patch_script = repo_relative("scripts/kicad/patch_local_3d_models.py");
    if patch_script.exists() {
        let _ = Command::new("uv")
            .args(["run", patch_script.to_str().unwrap_or_default(), &pcb])
            .status();
    }

    let cartouche_script = repo_relative("scripts/kicad/add_cartouche.py");
    if cartouche_script.exists() {
        let _ = Command::new("uv")
            .args([
                "run",
                cartouche_script.to_str().unwrap_or_default(),
                &pcb,
                board_name,
            ])
            .status();
    }
}

/// Pipeline configuration.
#[derive(Debug, Clone)]
pub struct PipelineConfig {
    pub rounds: usize,
    pub max_iters: usize,
    pub seed: u64,
    pub board_area_pressure: f64,
    pub output_path: PathBuf,
    pub debug_dir: Option<PathBuf>,
    /// Path to the design TOML (needed for PCB finalization).
    pub design_path: PathBuf,
}

impl Default for PipelineConfig {
    fn default() -> Self {
        PipelineConfig {
            // 5 rounds lets the revert-on-regress + tabu feedback
            // accumulate enough tried-and-failed rotations to find
            // placements the heuristic wouldn't otherwise discover.
            // Empirical 5×5-round: min 48 vs min 65 at 3 rounds.
            rounds: 5,
            max_iters: 2000,
            seed: 42,
            board_area_pressure: 0.0,
            output_path: PathBuf::from("output.kicad_pcb"),
            debug_dir: None,
            design_path: PathBuf::from("design.toml"),
        }
    }
}

/// Per-round breakdown of where wall time was spent.
///
/// Populated by the `StageTimer` accumulators inside `run_pipeline` so the
/// sweep harness / dev-site can show "where the 665s goes" without parsing
/// stderr. All values are summed across the round (a round may invoke DRC
/// many times for short-repair / orphan-cleanup / final-rescue passes).
#[derive(Debug, Default, Clone)]
pub struct StageTimings {
    pub placement_ms: u128,
    pub routing_ms: u128,
    pub drc_ms: u128,
    pub finalize_ms: u128,
    /// Time spent inside the Python `extract_pads.py` subprocess.
    pub extract_pads_ms: u128,
}

/// Result of a single pipeline round.
#[derive(Debug)]
pub struct RoundResult {
    pub round: usize,
    pub routes_ok: usize,
    pub routes_failed: usize,
    pub vias: usize,
    pub drc: Option<DrcResult>,
    pub score: f64,
    pub elapsed_ms: u128,
    pub stages: StageTimings,
    pub legalization_ok: bool,
    pub legalization_issues: Vec<String>,
}

/// Result of the full pipeline run.
#[derive(Debug)]
pub struct PipelineResult {
    pub rounds: Vec<RoundResult>,
    pub best_round: usize,
    pub best_score: f64,
    pub output_path: PathBuf,
}

/// Locate the extract_pads.py script relative to the design TOML.
fn find_extract_pads_script(design_path: &Path) -> Option<PathBuf> {
    // design_path is typically: <workspace>/hardware/design/kehvm.toml
    // script is at: <workspace>/scripts/kicad/extract_pads.py
    if let Some(parent) = design_path.parent() {
        let workspace = parent.parent().and_then(|p| p.parent());
        if let Some(ws) = workspace {
            let script = ws.join("scripts/kicad/extract_pads.py");
            if script.exists() {
                return Some(script);
            }
        }
    }

    // Fallback: relative to cwd
    let cwd_script = Path::new("scripts/kicad/extract_pads.py");
    if cwd_script.exists() {
        return Some(cwd_script.to_path_buf());
    }

    None
}

/// Extract pad positions from a finalized PCB by calling the Python helper.
/// Returns the parsed pad position map, or None on failure.
fn extract_pad_positions(
    pcb_path: &Path,
    design_path: &Path,
) -> Option<HashMap<String, serde_json::Value>> {
    let script = find_extract_pads_script(design_path)?;

    let json_path = pcb_path.with_extension("pad_positions.json");
    let mut args = vec![
        "run".to_string(),
        script.to_str().unwrap_or_default().to_string(),
    ];

    args.push(pcb_path.to_str().unwrap_or_default().to_string());
    args.push(json_path.to_str().unwrap_or_default().to_string());

    // Pass design TOML so extract_pads.py can derive plane nets from stackup
    args.push(design_path.to_str().unwrap_or_default().to_string());

    // Pass constraints TOML for power nets, diff pairs, BGA escape clearance
    // Prefer per-board <design_dir>/constraints.toml, fall back to <design_dir>/../constraints.toml
    let local_constraints = design_path
        .parent()
        .map(|p| p.join("constraints.toml"))
        .unwrap_or_else(|| PathBuf::from("constraints.toml"));
    let parent_constraints = design_path
        .parent()
        .and_then(|p| p.parent())
        .map(|hw| hw.join("constraints.toml"))
        .unwrap_or_else(|| PathBuf::from("constraints.toml"));
    let constraints_toml = if local_constraints.exists() {
        local_constraints
    } else {
        parent_constraints
    };
    args.push(constraints_toml.to_str().unwrap_or_default().to_string());

    let output = Command::new("uv").args(&args).output();

    match output {
        Ok(o) => {
            let stderr = String::from_utf8_lossy(&o.stderr);
            if !stderr.is_empty() {
                for line in stderr.lines() {
                    eprintln!("  {}", line);
                }
            }
            if !o.status.success() {
                eprintln!("  warning: extract_pads.py failed (exit {})", o.status);
                return None;
            }
        }
        Err(e) => {
            eprintln!("  warning: failed to run extract_pads.py: {e}");
            return None;
        }
    }

    // Parse the JSON output
    match std::fs::read_to_string(&json_path) {
        Ok(json_str) => match serde_json::from_str(&json_str) {
            Ok(parsed) => Some(parsed),
            Err(e) => {
                eprintln!("  warning: failed to parse pad positions JSON: {e}");
                None
            }
        },
        Err(e) => {
            eprintln!("  warning: failed to read pad positions file: {e}");
            None
        }
    }
}

/// Parse the raw JSON pad positions map into the typed structures the router expects.
fn parse_pad_positions(
    parsed: &HashMap<String, serde_json::Value>,
) -> (
    HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    HashMap<String, Vec<String>>,
    Vec<(String, String, f64)>,
    std::collections::HashSet<String>,
) {
    let mut pad_map: HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>> = HashMap::new();
    let mut sibling_nets: HashMap<String, Vec<String>> = HashMap::new();
    let mut diff_pairs: Vec<(String, String, f64)> = Vec::new();
    // Deprecated diff-pair groups opted in to TMDS-style P↔N pad swap retry.
    // The retry is disabled by default and should be rebuilt before canonical use.
    // Encoded in the JSON as a 4-element tuple `[p, n, gap, allow_swap]`.
    // 3-element tuples (legacy) imply `allow_swap = false`.
    let mut pad_swap_allowed: std::collections::HashSet<String> = std::collections::HashSet::new();

    for (net, value) in parsed {
        // Diff pair constraints
        if net == "__diff_pairs__" {
            if let Some(arr) = value.as_array() {
                for entry in arr {
                    if let Some(tuple) = entry.as_array() {
                        if tuple.len() >= 3 {
                            let p = tuple[0].as_str().map(String::from);
                            let n = tuple[1].as_str().map(String::from);
                            let gap = tuple[2].as_f64();
                            let allow_swap =
                                tuple.get(3).and_then(|v| v.as_bool()).unwrap_or(false);
                            if let (Some(p), Some(n), Some(gap)) = (p, n, gap) {
                                if allow_swap {
                                    pad_swap_allowed.insert(p.clone());
                                }
                                diff_pairs.push((p, n, gap));
                            }
                        }
                    }
                }
            }
            continue;
        }

        if net == "__bga_escape_clearance__" || net == "__layer_prefs__" {
            continue;
        }
        if net == "__pad_refs__" {
            continue;
        }

        if net == "__sibling_nets__" {
            if let Some(obj) = value.as_object() {
                for (snet, siblings) in obj {
                    if let Some(arr) = siblings.as_array() {
                        let sibs: Vec<String> = arr
                            .iter()
                            .filter_map(|v| v.as_str().map(String::from))
                            .collect();
                        if !sibs.is_empty() {
                            sibling_nets.insert(snet.clone(), sibs);
                        }
                    }
                }
            }
            continue;
        }

        // Parse pad positions: [[x, y, half_w, half_h, layer, shape, rratio], ...]
        let positions: Vec<Vec<f64>> = match serde_json::from_value(value.clone()) {
            Ok(v) => v,
            Err(_) => continue,
        };
        let pts: Vec<(f64, f64, f64, f64, u8, u8, f64)> = positions
            .iter()
            .filter(|p| p.len() >= 2)
            .map(|p| {
                let hw = if p.len() >= 4 {
                    p[2]
                } else if p.len() >= 3 {
                    p[2]
                } else {
                    0.15
                };
                let hh = if p.len() >= 4 { p[3] } else { hw };
                let layer = if p.len() >= 5 { p[4] as u8 } else { 255u8 };
                let shape = if p.len() >= 6 { p[5] as u8 } else { 0u8 };
                let rratio = if p.len() >= 7 { p[6] } else { 0.0 };
                (p[0], p[1], hw, hh, layer, shape, rratio)
            })
            .collect();

        if pts.len() >= 2 || net.starts_with("__") {
            pad_map.insert(net.clone(), pts);
        }
    }

    (pad_map, sibling_nets, diff_pairs, pad_swap_allowed)
}

#[derive(Debug, Clone)]
struct PadRefPosition {
    net_name: String,
    ref_name: String,
    pad_name: String,
    x: f64,
    y: f64,
    layer: u8,
}

fn bare_ref_name(reference: &str) -> &str {
    reference.rsplit('.').next().unwrap_or(reference)
}

fn parse_pad_ref_positions(parsed: &HashMap<String, serde_json::Value>) -> Vec<PadRefPosition> {
    let Some(entries) = parsed
        .get("__pad_refs__")
        .and_then(|value| value.as_array())
    else {
        return Vec::new();
    };

    let mut out = Vec::new();
    for entry in entries {
        let Some(fields) = entry.as_array() else {
            continue;
        };
        if fields.len() < 8 {
            continue;
        }
        let (Some(net_name), Some(ref_name), Some(pad_name)) = (
            fields.first().and_then(|value| value.as_str()),
            fields.get(1).and_then(|value| value.as_str()),
            fields.get(2).and_then(|value| value.as_str()),
        ) else {
            continue;
        };
        let (Some(x), Some(y)) = (
            fields.get(3).and_then(|value| value.as_f64()),
            fields.get(4).and_then(|value| value.as_f64()),
        ) else {
            continue;
        };
        let layer = fields
            .get(7)
            .and_then(|value| value.as_u64())
            .map(|value| value as u8)
            .unwrap_or(255);
        out.push(PadRefPosition {
            net_name: net_name.to_string(),
            ref_name: ref_name.to_string(),
            pad_name: pad_name.to_string(),
            x,
            y,
            layer,
        });
    }
    out
}

#[derive(Debug, Clone)]
struct GuidedAnchorPoint {
    anchor_ref: String,
    anchor_pad: String,
    anchor: (f64, f64, u8),
}

fn guided_endpoint_signal_layers(
    endpoint: &crate::feedback::FailedConnectionEndpoint,
    stackup: &pcb_router::geometry::Stackup,
) -> Vec<u8> {
    let mut layers: Vec<u8> = endpoint
        .layers
        .iter()
        .filter_map(|layer_name| stackup.index_of(layer_name))
        .collect();
    layers.sort_unstable();
    layers.dedup();
    layers
}

fn guided_anchor_points(
    net_name: &str,
    endpoint: &crate::feedback::FailedConnectionEndpoint,
    pad_lookup: &HashMap<(String, String, String), &PadRefPosition>,
    stackup: &pcb_router::geometry::Stackup,
) -> Vec<GuidedAnchorPoint> {
    match endpoint.kind {
        FailedEndpointKind::Pad => {
            let (Some(ref_name), Some(pad_name)) =
                (endpoint.ref_name.as_deref(), endpoint.pad_name.as_deref())
            else {
                return Vec::new();
            };
            let bare_ref = bare_ref_name(ref_name).to_string();
            if let Some(pad) =
                pad_lookup.get(&(net_name.to_string(), bare_ref.clone(), pad_name.to_string()))
            {
                return vec![GuidedAnchorPoint {
                    anchor_ref: pad.ref_name.clone(),
                    anchor_pad: pad.pad_name.clone(),
                    anchor: (pad.x, pad.y, pad.layer),
                }];
            }

            let Some((x, y)) = endpoint.pos else {
                return Vec::new();
            };
            guided_endpoint_signal_layers(endpoint, stackup)
                .into_iter()
                .map(|layer| GuidedAnchorPoint {
                    anchor_ref: ref_name.to_string(),
                    anchor_pad: pad_name.to_string(),
                    anchor: (x, y, layer),
                })
                .collect()
        }
        FailedEndpointKind::Track | FailedEndpointKind::Via => {
            let Some((x, y)) = endpoint.pos else {
                return Vec::new();
            };
            let kind = match endpoint.kind {
                FailedEndpointKind::Track => "track",
                FailedEndpointKind::Via => "via",
                _ => unreachable!(),
            };
            guided_endpoint_signal_layers(endpoint, stackup)
                .into_iter()
                .filter_map(|layer| {
                    let layer_name = stackup.layer_name_at(layer)?;
                    Some(GuidedAnchorPoint {
                        anchor_ref: format!("{kind}@{x:.4},{y:.4}"),
                        anchor_pad: layer_name.to_string(),
                        anchor: (x, y, layer),
                    })
                })
                .collect()
        }
        _ => Vec::new(),
    }
}

fn build_guided_rescue_hints(
    drc: &DrcResult,
    pad_refs: &[PadRefPosition],
    stackup: &pcb_router::geometry::Stackup,
) -> Vec<GuidedRescueHint> {
    const MAX_GUIDED_VIA_BRIDGE_MM: f64 = 4.0;
    const MAX_GUIDED_TRACK_BRIDGE_MM: f64 = 6.0;
    const TARGET_QUANT: f64 = 10_000.0;

    let mut pad_lookup: HashMap<(String, String, String), &PadRefPosition> = HashMap::new();
    for pad in pad_refs {
        pad_lookup
            .entry((
                pad.net_name.clone(),
                bare_ref_name(&pad.ref_name).to_string(),
                pad.pad_name.clone(),
            ))
            .or_insert(pad);
    }

    let mut seen = HashSet::<(String, String, String, GuidedRescueTargetKind, i64, i64)>::new();
    let mut hints = Vec::new();
    for connection in &drc.failed_connections {
        let net_name = connection.net_name.clone().or_else(|| {
            connection
                .endpoints
                .iter()
                .find_map(|endpoint| endpoint.net_name.clone())
        });
        let Some(net_name) = net_name else {
            continue;
        };

        for target_endpoint in &connection.endpoints {
            let target_kind = match target_endpoint.kind {
                FailedEndpointKind::Via => GuidedRescueTargetKind::Via,
                FailedEndpointKind::Track => GuidedRescueTargetKind::Track,
                _ => continue,
            };
            let Some(target) = target_endpoint.pos else {
                continue;
            };
            let target_qx = (target.0 * TARGET_QUANT).round() as i64;
            let target_qy = (target.1 * TARGET_QUANT).round() as i64;

            for endpoint in &connection.endpoints {
                for anchor in guided_anchor_points(&net_name, endpoint, &pad_lookup, stackup) {
                    if anchor.anchor.0 == target.0
                        && anchor.anchor.1 == target.1
                        && matches!(
                            endpoint.kind,
                            FailedEndpointKind::Track | FailedEndpointKind::Via
                        )
                    {
                        continue;
                    }
                    if !seen.insert((
                        net_name.clone(),
                        anchor.anchor_ref.clone(),
                        anchor.anchor_pad.clone(),
                        target_kind,
                        target_qx,
                        target_qy,
                    )) {
                        continue;
                    }
                    hints.push(GuidedRescueHint {
                        net_name: net_name.clone(),
                        anchor_ref: anchor.anchor_ref,
                        anchor_pad: anchor.anchor_pad,
                        anchor: anchor.anchor,
                        target_kind,
                        target: Some(target),
                        max_distance_mm: match target_kind {
                            GuidedRescueTargetKind::Via => MAX_GUIDED_VIA_BRIDGE_MM,
                            GuidedRescueTargetKind::Track => MAX_GUIDED_TRACK_BRIDGE_MM,
                        },
                    });
                }
            }
        }
    }
    hints.sort_by(|a, b| {
        a.net_name
            .cmp(&b.net_name)
            .then(a.anchor_ref.cmp(&b.anchor_ref))
            .then(a.anchor_pad.cmp(&b.anchor_pad))
            .then(match (a.target_kind, b.target_kind) {
                (GuidedRescueTargetKind::Via, GuidedRescueTargetKind::Track) => {
                    std::cmp::Ordering::Less
                }
                (GuidedRescueTargetKind::Track, GuidedRescueTargetKind::Via) => {
                    std::cmp::Ordering::Greater
                }
                _ => std::cmp::Ordering::Equal,
            })
    });
    hints
}

fn build_direct_unconnected_patch_hints(
    drc: &DrcResult,
    pad_refs: &[PadRefPosition],
    stackup: &pcb_router::geometry::Stackup,
) -> Vec<DirectPatchHint> {
    const MAX_DIRECT_HINTS_TOTAL: usize = 48;
    const MAX_DIRECT_HINTS_PER_NET: usize = 4;
    const MAX_DIRECT_HINTS_PER_RAIL_NET: usize = 12;
    const MAX_DIRECT_ENDPOINT_BRIDGE_MM: f64 = 8.0;
    const MAX_DIRECT_ENDPOINT_BRIDGE_CAP_MM: f64 = 70.0;
    const TARGET_QUANT: f64 = 10_000.0;

    let mut pad_lookup: HashMap<(String, String, String), &PadRefPosition> = HashMap::new();
    for pad in pad_refs {
        pad_lookup
            .entry((
                pad.net_name.clone(),
                bare_ref_name(&pad.ref_name).to_string(),
                pad.pad_name.clone(),
            ))
            .or_insert(pad);
    }

    let mut hints = Vec::new();
    let mut seen = HashSet::<(String, i64, i64, u8, i64, i64, u8)>::new();
    let mut per_net = HashMap::<String, usize>::new();
    for connection in &drc.failed_connections {
        let net_name = connection.net_name.clone().or_else(|| {
            connection
                .endpoints
                .iter()
                .find_map(|endpoint| endpoint.net_name.clone())
        });
        let Some(net_name) = net_name else {
            continue;
        };

        for i in 0..connection.endpoints.len() {
            for j in (i + 1)..connection.endpoints.len() {
                let left =
                    guided_anchor_points(&net_name, &connection.endpoints[i], &pad_lookup, stackup);
                let right =
                    guided_anchor_points(&net_name, &connection.endpoints[j], &pad_lookup, stackup);
                for a in &left {
                    for b in &right {
                        let distance = ((a.anchor.0 - b.anchor.0).powi(2)
                            + (a.anchor.1 - b.anchor.1).powi(2))
                        .sqrt();
                        let is_exact_pad_to_pad = matches!(
                            (connection.endpoints[i].kind, connection.endpoints[j].kind),
                            (FailedEndpointKind::Pad, FailedEndpointKind::Pad)
                        );
                        let max_distance_mm = if is_exact_pad_to_pad {
                            MAX_DIRECT_ENDPOINT_BRIDGE_MM.max(distance * 1.10)
                        } else {
                            MAX_DIRECT_ENDPOINT_BRIDGE_MM
                                .max((distance * 1.10).min(MAX_DIRECT_ENDPOINT_BRIDGE_CAP_MM))
                        };
                        if distance > max_distance_mm
                            || (distance < 1e-6 && a.anchor.2 == b.anchor.2)
                        {
                            continue;
                        }
                        let a_key = (
                            (a.anchor.0 * TARGET_QUANT).round() as i64,
                            (a.anchor.1 * TARGET_QUANT).round() as i64,
                            a.anchor.2,
                        );
                        let b_key = (
                            (b.anchor.0 * TARGET_QUANT).round() as i64,
                            (b.anchor.1 * TARGET_QUANT).round() as i64,
                            b.anchor.2,
                        );
                        let key = if a_key <= b_key {
                            (
                                net_name.clone(),
                                a_key.0,
                                a_key.1,
                                a_key.2,
                                b_key.0,
                                b_key.1,
                                b_key.2,
                            )
                        } else {
                            (
                                net_name.clone(),
                                b_key.0,
                                b_key.1,
                                b_key.2,
                                a_key.0,
                                a_key.1,
                                a_key.2,
                            )
                        };
                        if !seen.insert(key) {
                            continue;
                        }
                        let count = per_net.entry(net_name.clone()).or_insert(0);
                        let max_hints_for_net = if is_power_net(&net_name) {
                            MAX_DIRECT_HINTS_PER_RAIL_NET
                        } else {
                            MAX_DIRECT_HINTS_PER_NET
                        };
                        if *count >= max_hints_for_net {
                            continue;
                        }
                        *count += 1;
                        hints.push(DirectPatchHint {
                            net_name: net_name.clone(),
                            a_ref: a.anchor_ref.clone(),
                            a_pad: a.anchor_pad.clone(),
                            a: a.anchor,
                            b_ref: b.anchor_ref.clone(),
                            b_pad: b.anchor_pad.clone(),
                            b: b.anchor,
                            max_distance_mm,
                        });
                        if hints.len() >= MAX_DIRECT_HINTS_TOTAL {
                            break;
                        }
                    }
                    if hints.len() >= MAX_DIRECT_HINTS_TOTAL {
                        break;
                    }
                }
                if hints.len() >= MAX_DIRECT_HINTS_TOTAL {
                    break;
                }
            }
            if hints.len() >= MAX_DIRECT_HINTS_TOTAL {
                break;
            }
        }
        if hints.len() >= MAX_DIRECT_HINTS_TOTAL {
            break;
        }
    }

    hints.sort_by(|a, b| {
        a.net_name
            .cmp(&b.net_name)
            .then_with(|| {
                let da = ((a.a.0 - a.b.0).powi(2) + (a.a.1 - a.b.1).powi(2)).sqrt();
                let db = ((b.a.0 - b.b.0).powi(2) + (b.a.1 - b.b.1).powi(2)).sqrt();
                da.total_cmp(&db)
            })
            .then(a.a_ref.cmp(&b.a_ref))
            .then(a.a_pad.cmp(&b.a_pad))
    });
    hints
}

fn build_net_component_patch_hints(
    drc: &DrcResult,
    pad_refs: &[PadRefPosition],
    stackup: &pcb_router::geometry::Stackup,
) -> Vec<NetComponentPatchHint> {
    const MAX_COMPONENT_HINTS_TOTAL: usize = 16;
    const MAX_EVIDENCE_PER_NET: usize = 12;
    const MAX_EVIDENCE_PER_RAIL_NET: usize = 24;
    const MAX_COMPONENT_BRIDGE_MM: f64 = 24.0;
    const MAX_COMPONENT_BRIDGE_CAP_MM: f64 = 70.0;
    const EVIDENCE_QUANT: f64 = 10_000.0;

    let mut pad_lookup: HashMap<(String, String, String), &PadRefPosition> = HashMap::new();
    for pad in pad_refs {
        pad_lookup
            .entry((
                pad.net_name.clone(),
                bare_ref_name(&pad.ref_name).to_string(),
                pad.pad_name.clone(),
            ))
            .or_insert(pad);
    }

    let mut by_net = HashMap::<String, Vec<(f64, f64, u8)>>::new();
    let mut seen = HashSet::<(String, i64, i64, u8)>::new();
    for connection in &drc.failed_connections {
        let net_name = connection.net_name.clone().or_else(|| {
            connection
                .endpoints
                .iter()
                .find_map(|endpoint| endpoint.net_name.clone())
        });
        let Some(net_name) = net_name else {
            continue;
        };

        for endpoint in &connection.endpoints {
            for anchor in guided_anchor_points(&net_name, endpoint, &pad_lookup, stackup) {
                let key = (
                    net_name.clone(),
                    (anchor.anchor.0 * EVIDENCE_QUANT).round() as i64,
                    (anchor.anchor.1 * EVIDENCE_QUANT).round() as i64,
                    anchor.anchor.2,
                );
                if !seen.insert(key) {
                    continue;
                }
                let evidence = by_net.entry(net_name.clone()).or_default();
                let max_evidence = if is_power_net(&net_name) {
                    MAX_EVIDENCE_PER_RAIL_NET
                } else {
                    MAX_EVIDENCE_PER_NET
                };
                if evidence.len() < max_evidence {
                    evidence.push(anchor.anchor);
                }
            }
        }
    }

    let mut hints: Vec<_> = by_net
        .into_iter()
        .map(|(net_name, mut evidence)| {
            evidence.sort_by(|a, b| {
                a.0.total_cmp(&b.0)
                    .then_with(|| a.1.total_cmp(&b.1))
                    .then(a.2.cmp(&b.2))
            });
            let evidence_span = evidence
                .iter()
                .enumerate()
                .flat_map(|(idx, a)| {
                    evidence
                        .iter()
                        .skip(idx + 1)
                        .map(move |b| ((a.0 - b.0).powi(2) + (a.1 - b.1).powi(2)).sqrt())
                })
                .fold(0.0, f64::max);
            let max_distance_mm = MAX_COMPONENT_BRIDGE_MM
                .max((evidence_span * 1.10).min(MAX_COMPONENT_BRIDGE_CAP_MM));
            NetComponentPatchHint {
                net_name,
                evidence,
                max_distance_mm,
            }
        })
        .collect();
    hints.sort_by(|a, b| a.net_name.cmp(&b.net_name));
    hints.truncate(MAX_COMPONENT_HINTS_TOTAL);
    hints
}

fn build_orphan_cleanup_hints(drc: &DrcResult) -> Vec<OrphanCleanupHint> {
    const MAX_ORPHAN_HINTS_TOTAL: usize = 16;
    const ORPHAN_SITE_RADIUS_MM: f64 = 0.025;
    const SITE_QUANT: f64 = 10_000.0;

    let mut hints = Vec::new();
    let mut seen = HashSet::<(String, i64, i64)>::new();
    for connection in &drc.failed_connections {
        for endpoint in &connection.endpoints {
            if endpoint.kind != FailedEndpointKind::Via {
                continue;
            }
            let Some(net_name) = endpoint
                .net_name
                .clone()
                .or_else(|| connection.net_name.clone())
            else {
                continue;
            };
            let Some((x, y)) = endpoint.pos else {
                continue;
            };
            let key = (
                net_name.clone(),
                (x * SITE_QUANT).round() as i64,
                (y * SITE_QUANT).round() as i64,
            );
            if !seen.insert(key) {
                continue;
            }
            hints.push(OrphanCleanupHint {
                net_name,
                location: (x, y, pcb_router::obstacles::LAYER_ALL),
                radius_mm: ORPHAN_SITE_RADIUS_MM,
            });
            if hints.len() >= MAX_ORPHAN_HINTS_TOTAL {
                break;
            }
        }
        if hints.len() >= MAX_ORPHAN_HINTS_TOTAL {
            break;
        }
    }

    hints.sort_by(|a, b| {
        a.net_name
            .cmp(&b.net_name)
            .then_with(|| a.location.0.total_cmp(&b.location.0))
            .then_with(|| a.location.1.total_cmp(&b.location.1))
    });
    hints
}

fn build_short_repair_hints(drc: &DrcResult) -> Vec<ShortRepairHint> {
    const MAX_HINTS_TOTAL: usize = 16;
    const MAX_HINTS_PER_NET: usize = 2;
    const SITE_QUANT: f64 = 10_000.0;
    const DEFAULT_SHORT_SITE_RADIUS_MM: f64 = 0.10;

    let mut hints = Vec::new();
    let mut seen = HashSet::<(String, i64, i64, u8)>::new();
    let mut per_net = HashMap::<String, usize>::new();

    for short in &drc.shorting_items {
        let Some(via_endpoint) = short
            .endpoints
            .iter()
            .find(|endpoint| endpoint.kind == FailedEndpointKind::Via)
        else {
            continue;
        };
        let Some(net_name) = via_endpoint.net_name.clone() else {
            continue;
        };
        let Some((x, y)) = via_endpoint.pos else {
            continue;
        };

        let layer = pcb_router::obstacles::LAYER_ALL;
        let key = (
            net_name.clone(),
            (x * SITE_QUANT).round() as i64,
            (y * SITE_QUANT).round() as i64,
            layer,
        );
        if !seen.insert(key) {
            continue;
        }
        let count = per_net.entry(net_name.clone()).or_insert(0);
        if *count >= MAX_HINTS_PER_NET {
            continue;
        }
        *count += 1;

        let mut blockers: Vec<String> = short
            .net_names
            .iter()
            .filter(|name| *name != &net_name)
            .cloned()
            .collect();
        for endpoint in &short.endpoints {
            if let Some(endpoint_net) = &endpoint.net_name {
                if endpoint_net != &net_name && !blockers.contains(endpoint_net) {
                    blockers.push(endpoint_net.clone());
                }
            }
        }
        blockers.sort();
        blockers.dedup();

        hints.push(ShortRepairHint {
            net_name,
            location: (x, y, layer),
            radius_mm: DEFAULT_SHORT_SITE_RADIUS_MM,
            blockers,
        });
        if hints.len() >= MAX_HINTS_TOTAL {
            break;
        }
    }

    hints.sort_by(|a, b| {
        a.net_name
            .cmp(&b.net_name)
            .then_with(|| a.location.0.total_cmp(&b.location.0))
            .then_with(|| a.location.1.total_cmp(&b.location.1))
    });
    hints
}

fn build_short_track_drop_hints(
    drc: &DrcResult,
    stackup_entries: Option<&Vec<String>>,
    router_stackup: &pcb_router::geometry::Stackup,
) -> Vec<ShortRepairHint> {
    const MAX_HINTS_TOTAL: usize = 16;
    const MAX_HINTS_PER_NET: usize = 3;
    const SITE_QUANT: f64 = 10_000.0;
    const DEFAULT_SHORT_TRACK_RADIUS_MM: f64 = 0.08;

    let mut hints = Vec::new();
    let mut seen = HashSet::<(String, i64, i64, u8)>::new();
    let mut per_net = HashMap::<String, usize>::new();

    for short in &drc.shorting_items {
        let mut candidates: Vec<_> = short
            .endpoints
            .iter()
            .filter(|endpoint| endpoint.kind == FailedEndpointKind::Track)
            .filter_map(|endpoint| {
                let net_name = endpoint.net_name.clone()?;
                let (x, y) = endpoint.pos?;
                let layer = endpoint
                    .layers
                    .iter()
                    .find_map(|layer_name| router_stackup.index_of(layer_name))
                    .unwrap_or(pcb_router::obstacles::LAYER_ALL);
                let has_plane = plane_layer_for_net(stackup_entries, &net_name).is_some();
                Some((has_plane, net_name, x, y, layer))
            })
            .collect();
        if candidates.is_empty() {
            continue;
        }

        candidates.sort_by(|a, b| {
            a.0.cmp(&b.0)
                .then_with(|| a.1.cmp(&b.1))
                .then_with(|| a.2.total_cmp(&b.2))
                .then_with(|| a.3.total_cmp(&b.3))
        });
        let (_, net_name, x, y, layer) = candidates[0].clone();
        let key = (
            net_name.clone(),
            (x * SITE_QUANT).round() as i64,
            (y * SITE_QUANT).round() as i64,
            layer,
        );
        if !seen.insert(key) {
            continue;
        }
        let count = per_net.entry(net_name.clone()).or_insert(0);
        if *count >= MAX_HINTS_PER_NET {
            continue;
        }
        *count += 1;

        let mut blockers: Vec<String> = short
            .net_names
            .iter()
            .filter(|name| *name != &net_name)
            .cloned()
            .collect();
        for endpoint in &short.endpoints {
            if let Some(endpoint_net) = &endpoint.net_name {
                if endpoint_net != &net_name && !blockers.contains(endpoint_net) {
                    blockers.push(endpoint_net.clone());
                }
            }
        }
        blockers.sort();
        blockers.dedup();

        hints.push(ShortRepairHint {
            net_name,
            location: (x, y, layer),
            radius_mm: DEFAULT_SHORT_TRACK_RADIUS_MM,
            blockers,
        });
        if hints.len() >= MAX_HINTS_TOTAL {
            break;
        }
    }

    hints.sort_by(|a, b| {
        a.net_name
            .cmp(&b.net_name)
            .then_with(|| a.location.0.total_cmp(&b.location.0))
            .then_with(|| a.location.1.total_cmp(&b.location.1))
    });
    hints
}

fn apply_routing_result_to_design(design: &mut DesignGraph, routing_result: &RoutingResult) {
    design.routing = Some(designgraph::model::routing::Routing {
        traces: routing_result
            .routes
            .iter()
            .map(|r| designgraph::model::routing::Trace {
                net: r.net_name.clone(),
                layer: r.layer.clone(),
                width: r.width,
                points: r.points.clone(),
            })
            .collect(),
        vias: routing_result
            .vias
            .iter()
            .filter(|v| v.layers.0 != v.layers.1)
            .map(|v| designgraph::model::routing::Via {
                net: v.net_name.clone(),
                x: v.x,
                y: v.y,
                diameter: v.diameter,
                drill: v.drill,
                layers: v.layers.clone(),
            })
            .collect(),
    });
}

fn write_finalized_routed_pcb(design: &DesignGraph, round_pcb: &Path, design_path: &Path) {
    eprintln!("  exporting routed PCB to {}...", round_pcb.display());
    let pcb_text = design.to_kicad_pcb();
    if let Err(e) = std::fs::write(round_pcb, &pcb_text) {
        eprintln!("  ERROR writing routed PCB: {e}");
    }

    eprintln!("  finalizing routed PCB...");
    timed_finalize_pcb(round_pcb, design_path);

    let cleanup_script = repo_relative("scripts/kicad/pcb_drc_cleanup.py");
    if cleanup_script.exists() {
        let status = Command::new("uv")
            .args([
                "run",
                cleanup_script.to_str().unwrap_or_default(),
                round_pcb.to_str().unwrap_or_default(),
                "--no-cartouche",
            ])
            .status();
        if let Ok(status) = status {
            if !status.success() {
                eprintln!("  warning: DRC cleanup exited with status {status}");
            }
        }
    }
}

fn score_drc_or_proxy(drc: &Option<DrcResult>, routes_failed: usize) -> f64 {
    match drc {
        Some(d) => {
            let s = score_drc(d);
            eprintln!(
                "  DRC: {} shorts, {} unconnected, {} other, score={:.1}",
                d.shorts, d.unconnected, d.other_violations, s
            );
            s
        }
        None => {
            // No kicad-cli: use routing failures as proxy.
            let s = (routes_failed as f64) * 1.0;
            eprintln!(
                "  DRC: kicad-cli unavailable, proxy score={:.1} ({} unrouted)",
                s, routes_failed
            );
            s
        }
    }
}

fn routing_stats(routing_result: &RoutingResult) -> (usize, usize, usize, usize, usize) {
    (
        routing_result.routes.len(),
        routing_result.failed.len(),
        routing_result.vias.len(),
        routing_result.fragment_index.by_net.len(),
        routing_result.event_records.len(),
    )
}

fn cleanup_candidate_shorts_exact(
    label: &str,
    design: &mut DesignGraph,
    round_pcb: &Path,
    design_path: &Path,
    routing_result: &mut RoutingResult,
    drc: &Option<DrcResult>,
    routing_config: &RoutingConfig,
    stackup_entries: Option<&Vec<String>>,
) -> Option<DrcResult> {
    let current_drc = drc.as_ref().filter(|d| d.shorts > 0)?;
    let via_hints = build_short_repair_hints(current_drc);
    let track_hints =
        build_short_track_drop_hints(current_drc, stackup_entries, &routing_config.stackup);
    if via_hints.is_empty() && track_hints.is_empty() {
        return None;
    }

    let dropped_vias = drop_short_hint_vias(routing_result, &via_hints, routing_config);
    let dropped_tracks = drop_short_hint_tracks(routing_result, &track_hints, routing_config);
    if dropped_vias == 0 && dropped_tracks == 0 {
        eprintln!("  {label} short cleanup: no exact short geometry matched");
        return None;
    }

    let (routes_ok, routes_failed, vias_count, _, _) = routing_stats(routing_result);
    eprintln!(
        "  {label} short cleanup routing: {} traces, {} vias, {} failed ({} vias, {} tracks dropped)",
        routes_ok, vias_count, routes_failed, dropped_vias, dropped_tracks
    );

    apply_routing_result_to_design(design, routing_result);
    write_finalized_routed_pcb(design, round_pcb, design_path);
    eprintln!("  running DRC after {label} short cleanup...");
    timed_run_drc(round_pcb)
}

fn run_iterative_direct_unconnected_patch(
    label: &str,
    design: &mut DesignGraph,
    round_pcb: &Path,
    design_path: &Path,
    routing_config: &RoutingConfig,
    pad_ref_positions: &[PadRefPosition],
    pad_positions: &HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    routing_result: &mut RoutingResult,
    drc: &mut Option<DrcResult>,
    score: &mut f64,
    routes_ok: &mut usize,
    routes_failed: &mut usize,
    vias_count: &mut usize,
    fragment_nets: &mut usize,
    failure_record_count: &mut usize,
) {
    let max_passes = std::env::var("PIPELINE_DIRECT_UNCONNECTED_PATCH_PASSES")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(8usize)
        .max(1);
    let physical_copper_layers = physical_copper_layers_for_design(design, routing_config);
    let ignored_failure_nets = plane_nets_for_design(design);

    for pass in 0..max_passes {
        let current_direct_hints = drc
            .as_ref()
            .filter(|d| d.unconnected > 0)
            .map(|d| {
                build_direct_unconnected_patch_hints(d, pad_ref_positions, &routing_config.stackup)
            })
            .unwrap_or_default();
        if current_direct_hints.is_empty() {
            break;
        }

        eprintln!(
            "  {label} direct unconnected patch pass {}: {} endpoint-pair hint(s)",
            pass + 1,
            current_direct_hints.len()
        );
        let pre_direct_result = routing_result.clone();
        let mut direct_result = routing_result.clone();
        let applied =
            apply_direct_patch_hints_exact_gated_with_physical_layers_and_ignored_failures(
                &mut direct_result,
                &current_direct_hints,
                pad_positions,
                routing_config,
                Some(&physical_copper_layers),
                &ignored_failure_nets,
            );
        if applied == 0 {
            eprintln!("  {label} direct unconnected patch: no bridges produced");
            break;
        }

        let (
            mut direct_routes_ok,
            mut direct_routes_failed,
            mut direct_vias_count,
            mut direct_fragment_nets,
            mut direct_failure_record_count,
        ) = routing_stats(&direct_result);
        eprintln!(
            "  {label} direct patch routing: {} traces, {} vias, {} failed ({} endpoint bridge(s))",
            direct_routes_ok, direct_vias_count, direct_routes_failed, applied
        );

        apply_routing_result_to_design(design, &direct_result);
        write_finalized_routed_pcb(design, round_pcb, design_path);
        eprintln!("  running DRC after {label} direct unconnected patch...");
        let mut direct_drc = timed_run_drc(round_pcb);
        let mut direct_score = score_drc_or_proxy(&direct_drc, direct_routes_failed);
        if direct_score >= *score && direct_drc.as_ref().is_some_and(|d| d.shorts > 0) {
            let board_stackup = design.board.stackup.clone();
            if let Some(cleanup_drc) = cleanup_candidate_shorts_exact(
                &format!("{label} direct unconnected patch"),
                design,
                round_pcb,
                design_path,
                &mut direct_result,
                &direct_drc,
                routing_config,
                board_stackup.as_ref(),
            ) {
                (
                    direct_routes_ok,
                    direct_routes_failed,
                    direct_vias_count,
                    direct_fragment_nets,
                    direct_failure_record_count,
                ) = routing_stats(&direct_result);
                direct_drc = Some(cleanup_drc);
                direct_score = score_drc_or_proxy(&direct_drc, direct_routes_failed);
            }
        }

        if direct_score < *score {
            eprintln!(
                "  {label} direct unconnected patch accepted: score {:.1} -> {:.1}",
                *score, direct_score
            );
            *routing_result = direct_result;
            *routes_ok = direct_routes_ok;
            *routes_failed = direct_routes_failed;
            *vias_count = direct_vias_count;
            *fragment_nets = direct_fragment_nets;
            *failure_record_count = direct_failure_record_count;
            *drc = direct_drc;
            *score = direct_score;
            if *score <= 0.0 || !drc.as_ref().is_some_and(|d| d.unconnected > 0) {
                break;
            }
        } else {
            eprintln!(
                "  {label} direct unconnected patch rejected: score {:.1} >= {:.1}",
                direct_score, *score
            );
            *routing_result = pre_direct_result;
            apply_routing_result_to_design(design, routing_result);
            write_finalized_routed_pcb(design, round_pcb, design_path);
            eprintln!("  rerunning DRC after restoring original route...");
            *drc = timed_run_drc(round_pcb);
            *score = score_drc_or_proxy(drc, *routes_failed);
            break;
        }
    }
}

fn now_unix() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_secs_f64()
}

fn routing_event_kind_name(kind: RoutingEventKind) -> &'static str {
    match kind {
        RoutingEventKind::MainRouteFailed => "main_route_failed",
        RoutingEventKind::PartialRouteFailed => "partial_route_failed",
        RoutingEventKind::RipupExhausted => "ripup_exhausted",
        RoutingEventKind::RescueFailed => "rescue_failed",
        RoutingEventKind::ViaTrackCollisionDrop => "via_track_collision_drop",
        RoutingEventKind::ViaPadCollisionDrop => "via_pad_collision_drop",
        RoutingEventKind::TracePadCollisionDrop => "trace_pad_collision_drop",
        RoutingEventKind::TraceViaCollisionDrop => "trace_via_collision_drop",
        RoutingEventKind::TraceTraceCollisionDrop => "trace_trace_collision_drop",
        RoutingEventKind::ViaViaCollisionDrop => "via_via_collision_drop",
        RoutingEventKind::RecoveredByRipup => "recovered_by_ripup",
        RoutingEventKind::RecoveredByRescue => "recovered_by_rescue",
        RoutingEventKind::RecoveredByRecursiveShove => "recovered_by_recursive_shove",
        RoutingEventKind::RecoveredByFinalShove => "recovered_by_final_shove",
    }
}

fn routing_failures_json(
    failed_nets: &[String],
    fragment_nets: usize,
    failure_records: &[RoutingEventRecord],
    blocker_oracle: &BlockerOracle,
) -> serde_json::Value {
    let mut counts: serde_json::Map<String, serde_json::Value> = serde_json::Map::new();
    for record in failure_records {
        let key = routing_event_kind_name(record.kind).to_string();
        let next = counts.get(&key).and_then(|v| v.as_u64()).unwrap_or(0) + 1;
        counts.insert(key, serde_json::json!(next));
    }

    serde_json::json!({
        "failed_nets": failed_nets,
        "fragment_nets": fragment_nets,
        "event_record_count": failure_records.len(),
        "blocker_oracle": blocker_oracle.to_json(),
        "counts_by_kind": counts,
        "records": failure_records.iter().map(|record| {
            serde_json::json!({
                "net_name": record.net_name,
                "kind": routing_event_kind_name(record.kind),
                "stage": record.stage,
                "detail": record.detail,
                "location": record.location.map(|(x, y, layer)| serde_json::json!({
                    "x": x,
                    "y": y,
                    "layer": layer,
                })),
                "blockers": record.blockers,
            })
        }).collect::<Vec<_>>(),
    })
}

fn build_escape_site_avoid_hints(
    failure_records: &[RoutingEventRecord],
    stackup: &pcb_router::geometry::Stackup,
) -> Vec<EscapeSiteAvoidHint> {
    const MAX_HINTS_TOTAL: usize = 64;
    const MAX_HINTS_PER_NET: usize = 4;
    const SITE_QUANT: f64 = 10_000.0;
    const DEFAULT_ESCAPE_SITE_RADIUS_MM: f64 = 0.07;

    let mut hints = Vec::new();
    let mut seen = HashSet::<(String, i64, i64, u8)>::new();
    let mut per_net = HashMap::<String, usize>::new();

    for record in failure_records.iter().rev() {
        if !matches!(
            record.kind,
            RoutingEventKind::ViaTrackCollisionDrop | RoutingEventKind::ViaPadCollisionDrop
        ) {
            continue;
        }
        let Some((x, y, layer)) = record.location else {
            continue;
        };
        if (layer as usize) >= stackup.num_layers {
            continue;
        }
        let key = (
            record.net_name.clone(),
            (x * SITE_QUANT).round() as i64,
            (y * SITE_QUANT).round() as i64,
            layer,
        );
        if !seen.insert(key) {
            continue;
        }
        let count = per_net.entry(record.net_name.clone()).or_insert(0);
        if *count >= MAX_HINTS_PER_NET {
            continue;
        }
        *count += 1;
        hints.push(EscapeSiteAvoidHint {
            net_name: record.net_name.clone(),
            location: (x, y, layer),
            radius_mm: DEFAULT_ESCAPE_SITE_RADIUS_MM,
            blockers: record.blockers.clone(),
        });
        if hints.len() >= MAX_HINTS_TOTAL {
            break;
        }
    }

    hints.sort_by(|a, b| {
        a.net_name
            .cmp(&b.net_name)
            .then_with(|| a.location.2.cmp(&b.location.2))
            .then_with(|| a.location.0.total_cmp(&b.location.0))
            .then_with(|| a.location.1.total_cmp(&b.location.1))
    });
    hints
}

fn write_progress(
    site_pcb_dir: &Path,
    steps: &[serde_json::Value],
    status: &str,
    drc: Option<&serde_json::Value>,
    best_round: Option<usize>,
    best_score: Option<f64>,
) {
    let mut obj = serde_json::json!({
        "started_at": steps.first().and_then(|s| s["started_at"].as_f64()).unwrap_or(0.0),
        "status": status,
        "steps": steps,
    });
    if let Some(d) = drc {
        obj["drc"] = d.clone();
    }
    if let Some(r) = best_round {
        obj["best_round"] = serde_json::json!(r);
    }
    if let Some(s) = best_score {
        obj["best_score"] = serde_json::json!(s);
    }
    let path = site_pcb_dir.join("pipeline-progress.json");
    if let Err(e) = std::fs::create_dir_all(site_pcb_dir) {
        eprintln!("  warn: failed to create site pcb dir: {e}");
    }
    if let Err(e) = std::fs::write(&path, serde_json::to_string_pretty(&obj).unwrap()) {
        eprintln!("  warn: failed to write progress: {e}");
    }
}

/// Resolve the site/public/<slug> directory relative to the workspace root.
///
/// kvm-board (`hardware/design/kehvm.toml`) → `<workspace>/site/public/pcb`
/// Sub-projects (`hardware/design/<slug>/main.toml`) → `<workspace>/site/public/<slug>`
fn resolve_site_pcb_dir(design_path: &Path) -> PathBuf {
    let project_dir = design_path.parent().unwrap_or(Path::new("."));
    if design_path
        .components()
        .any(|component| component.as_os_str().to_string_lossy() == ".board-builder")
    {
        return project_dir.join("renders");
    }

    let main_toml = project_dir.join("main.toml");
    let is_subproject = main_toml.exists()
        && project_dir
            .parent()
            .and_then(|p| p.file_name())
            .map(|n| n == "design")
            .unwrap_or(false);
    if is_subproject {
        let workspace = project_dir
            .parent()
            .and_then(|p| p.parent())
            .and_then(|p| p.parent())
            .unwrap_or(Path::new("."));
        let slug = project_dir
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("project");
        return workspace.join("site/public").join(slug);
    }
    // Legacy kvm-board layout: `hardware/design/kehvm.toml` (no per-project dir).
    design_path
        .parent()
        .and_then(|p| p.parent())
        .and_then(|p| p.parent())
        .unwrap_or(Path::new("."))
        .join("site/public/pcb")
}

/// Look up the copper layer name that carries a given plane net in the board stackup.
/// Stackup entries are formatted as `"LayerName"` (signal) or `"LayerName:NET"` (plane).
/// Returns `None` if the net has no dedicated plane layer.
fn plane_layer_for_net(stackup: Option<&Vec<String>>, net: &str) -> Option<String> {
    stackup?
        .iter()
        .find(|e| e.ends_with(&format!(":{}", net)))
        .and_then(|e| e.split(':').next())
        .map(|s| s.to_string())
}

/// Generate board render SVGs for the dev site dashboard.
fn generate_renders(pcb_path: &Path, site_pcb_dir: &Path, stackup: Option<&Vec<String>>) {
    let pcb = pcb_path.to_str().unwrap_or_default();

    // Derive all copper layer names from the stackup (strip plane annotations).
    // Fallback: just F.Cu and B.Cu for 2-layer boards.
    let all_copper_layers: Vec<String> = stackup
        .map(|entries| {
            entries
                .iter()
                .map(|e| e.split(':').next().unwrap_or(e).to_string())
                .collect()
        })
        .unwrap_or_else(|| vec!["F.Cu".to_string(), "B.Cu".to_string()]);

    // "all-layers" render: all copper + Edge.Cuts
    let all_layers_str = format!("{},Edge.Cuts", all_copper_layers.join(","));

    // Render configs: (layers, output_name, extra_args)
    let renders: Vec<(String, &str, &[&str])> = vec![
        (
            "F.Cu,B.Cu,Edge.Cuts".to_string(),
            "pipeline-render.svg",
            [
                "--mode-single",
                "--exclude-drawing-sheet",
                "--page-size-mode",
                "2",
            ]
            .as_slice(),
        ),
        (
            "F.Cu,F.SilkS,Edge.Cuts".to_string(),
            "pcb-top.svg",
            [
                "--mode-single",
                "--exclude-drawing-sheet",
                "--page-size-mode",
                "2",
            ]
            .as_slice(),
        ),
        (
            "B.Cu,B.SilkS,Edge.Cuts".to_string(),
            "pcb-bottom.svg",
            [
                "--mode-single",
                "--exclude-drawing-sheet",
                "--page-size-mode",
                "2",
                "--mirror",
            ]
            .as_slice(),
        ),
        (
            all_layers_str,
            "pcb-all-layers.svg",
            [
                "--mode-single",
                "--exclude-drawing-sheet",
                "--page-size-mode",
                "2",
            ]
            .as_slice(),
        ),
    ];

    for (layers, name, extra) in &renders {
        let out = site_pcb_dir.join(name);
        let mut args = vec![
            "pcb",
            "export",
            "svg",
            "--layers",
            layers.as_str(),
            "--output",
            out.to_str().unwrap_or_default(),
        ];
        args.extend_from_slice(extra);
        args.push(pcb);

        let mut command = Command::new("kicad-cli");
        match with_kicad_model_env(&mut command).args(&args).output() {
            Ok(o) if o.status.success() => {
                eprintln!("  render: {} written", name);
            }
            _ => {
                eprintln!("  warn: failed to export {}", name);
            }
        }
    }

    // Individual layer SVGs for interactive layer viewer.
    // Always render F.Cu, B.Cu, silkscreen, and Edge.Cuts.
    // For inner layers, render each plane layer using a filename derived from
    // the stackup position (layer-in1.svg, layer-in2.svg, ...) so the viewer
    // can index them without knowing the exact names in advance.
    let mut individual_layers: Vec<(String, String)> =
        vec![("F.Cu".to_string(), "layer-fcu.svg".to_string())];
    // Add inner copper layers derived from stackup
    for name in &all_copper_layers {
        if name != "F.Cu" && name != "B.Cu" {
            // Extract numeric index from "InN.Cu"
            let filename =
                if let Some(num) = name.strip_prefix("In").and_then(|s| s.strip_suffix(".Cu")) {
                    format!("layer-in{}.svg", num)
                } else {
                    format!("layer-{}.svg", name.replace('.', "-").to_lowercase())
                };
            individual_layers.push((name.clone(), filename));
        }
    }
    individual_layers.push(("B.Cu".to_string(), "layer-bcu.svg".to_string()));
    individual_layers.push(("F.SilkS".to_string(), "layer-fsilk.svg".to_string()));
    individual_layers.push(("B.SilkS".to_string(), "layer-bsilk.svg".to_string()));
    individual_layers.push(("Edge.Cuts".to_string(), "layer-edge.svg".to_string()));

    for (layer, filename) in &individual_layers {
        let out = site_pcb_dir.join(filename.as_str());
        let mut command = Command::new("kicad-cli");
        match with_kicad_model_env(&mut command)
            .args([
                "pcb",
                "export",
                "svg",
                "--layers",
                layer.as_str(),
                "--mode-single",
                "--exclude-drawing-sheet",
                "--page-size-mode",
                "2",
                "--output",
                out.to_str().unwrap_or_default(),
                pcb,
            ])
            .output()
        {
            Ok(o) if o.status.success() => {
                eprintln!("  render: {} written", filename);
            }
            _ => {
                eprintln!("  warn: failed to export layer {}", layer);
            }
        }
    }

    // 3D renders: top + bottom PNG via kicad-cli pcb render
    for (side_name, output_name) in &[("top", "pcb-3d-top.png"), ("bottom", "pcb-3d-bottom.png")] {
        let out = site_pcb_dir.join(output_name);
        let mut command = Command::new("kicad-cli");
        match with_kicad_model_env(&mut command)
            .args([
                "pcb",
                "render",
                "--side",
                side_name,
                "--width",
                "1600",
                "--height",
                "900",
                "--quality",
                "basic",
                "--background",
                "opaque",
                "--output",
                out.to_str().unwrap_or_default(),
                pcb_path.to_str().unwrap_or_default(),
            ])
            .output()
        {
            Ok(o) if o.status.success() => {
                eprintln!("  render: {} written", output_name);
            }
            _ => {
                eprintln!("  warn: failed to render 3D {}", output_name);
            }
        }
    }

    // GLB export for the interactive 3D viewer.  Sub-project pages load
    // /<slug>/<slug>.glb, while the legacy KVM board page still loads
    // /pcb/kvm-board.glb.
    let is_builder_session = site_pcb_dir
        .components()
        .any(|component| component.as_os_str().to_string_lossy() == ".board-builder");
    let glb_filename = if is_builder_session {
        pcb_path
            .file_stem()
            .and_then(|name| name.to_str())
            .map(|slug| format!("{slug}.glb"))
            .unwrap_or_else(|| "board.glb".to_string())
    } else {
        site_pcb_dir
            .file_name()
            .and_then(|name| name.to_str())
            .filter(|name| *name != "pcb")
            .map(|slug| format!("{slug}.glb"))
            .unwrap_or_else(|| "kvm-board.glb".to_string())
    };
    let glb_out = site_pcb_dir.join(&glb_filename);
    let mut command = Command::new("kicad-cli");
    match with_kicad_model_env(&mut command)
        .args([
            "pcb",
            "export",
            "glb",
            "--output",
            glb_out.to_str().unwrap_or_default(),
            "--include-tracks",
            "--include-pads",
            "--include-zones",
            "--include-silkscreen",
            "--include-soldermask",
            "--include-inner-copper",
            "--subst-models",
            "--cut-vias-in-body",
            pcb_path.to_str().unwrap_or_default(),
        ])
        .output()
    {
        Ok(o) if o.status.success() => {
            eprintln!("  render: {} written", glb_filename);
        }
        _ => {
            eprintln!("  warn: failed to export GLB");
        }
    }

    generate_enclosure_artifacts(pcb_path, site_pcb_dir);
}

fn find_generate_enclosure_script(pcb_path: &Path) -> Option<PathBuf> {
    let cwd_script = Path::new("scripts/kicad/generate_enclosure.py");
    if cwd_script.exists() {
        return Some(cwd_script.to_path_buf());
    }

    let canonical = pcb_path.canonicalize().ok()?;
    for ancestor in canonical.ancestors() {
        let candidate = ancestor.join("scripts/kicad/generate_enclosure.py");
        if candidate.exists() {
            return Some(candidate);
        }
    }
    None
}

fn generate_enclosure_artifacts(pcb_path: &Path, site_pcb_dir: &Path) {
    let Some(script) = find_generate_enclosure_script(pcb_path) else {
        eprintln!("  warn: generate_enclosure.py not found, skipping enclosure");
        return;
    };

    let root = script
        .parent()
        .and_then(|p| p.parent())
        .and_then(|p| p.parent())
        .unwrap_or_else(|| Path::new("."));
    let stem = pcb_path
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("board");
    let is_builder_session = site_pcb_dir
        .components()
        .any(|component| component.as_os_str().to_string_lossy() == ".board-builder");
    let output = if is_builder_session {
        site_pcb_dir.join(format!("{stem}.scad"))
    } else {
        root.join("enclosure").join(format!("{stem}.scad"))
    };

    match Command::new("uv")
        .args([
            "run",
            script.to_str().unwrap_or_default(),
            pcb_path.to_str().unwrap_or_default(),
            "--output",
            output.to_str().unwrap_or_default(),
            "--site-dir",
            site_pcb_dir.to_str().unwrap_or_default(),
        ])
        .output()
    {
        Ok(o) if o.status.success() => {
            eprintln!("  enclosure: enclosure.scad written");
            let stdout = String::from_utf8_lossy(&o.stdout);
            for line in stdout.lines().filter(|line| !line.trim().is_empty()) {
                eprintln!("    {line}");
            }
        }
        Ok(o) => {
            eprintln!(
                "  warn: TurboCase enclosure generation failed (exit {})",
                o.status
            );
            let stderr = String::from_utf8_lossy(&o.stderr);
            for line in stderr.lines().take(20) {
                eprintln!("    {line}");
            }
        }
        Err(e) => {
            eprintln!("  warn: failed to run TurboCase enclosure generation: {e}");
        }
    }
}

/// Export schematic SVGs for the dev site dashboard.
fn export_schematics(design_path: &Path, site_pcb_dir: &Path) {
    // design_path is typically: <workspace>/hardware/design/kehvm.toml
    let hw_dir = design_path
        .parent()
        .and_then(|p| p.parent())
        .unwrap_or(Path::new("."));

    let sch_out = site_pcb_dir.join("schematics");
    if let Err(e) = std::fs::create_dir_all(&sch_out) {
        eprintln!("  warn: failed to create schematics dir: {e}");
        return;
    }

    // For sub-projects (design.toml lives in `hardware/design/<slug>/`), run
    // gen_kicad_schematic.py to refresh the .kicad_sch from the designgraph
    // before exporting SVGs. The kvm-board's main schematic is hand-authored
    // (with hierarchical sheets) and lives in `hardware/`, so we skip the
    // generator there.
    let project_dir = design_path.parent().unwrap_or(Path::new("."));
    let main_toml = project_dir.join("main.toml");
    let project_sch_dir = project_dir.join("sch");
    let is_builder_session = design_path
        .components()
        .any(|component| component.as_os_str().to_string_lossy() == ".board-builder");
    let is_subproject = main_toml.exists()
        && (is_builder_session
            || project_dir
                .parent()
                .and_then(|p| p.file_name())
                .map(|n| n == "design")
                .unwrap_or(false));
    if is_subproject {
        // Find scripts dir relative to workspace root
        let workspace = if is_builder_session {
            std::env::current_dir().unwrap_or_else(|_| PathBuf::from("."))
        } else {
            design_path
                .parent()
                .and_then(|p| p.parent())
                .and_then(|p| p.parent())
                .unwrap_or(Path::new("."))
                .to_path_buf()
        };
        let gen_script = workspace.join("scripts/kicad/gen_kicad_schematic.py");
        if gen_script.exists() {
            let _ = std::fs::create_dir_all(&project_sch_dir);
            let r = Command::new("uv")
                .args([
                    "run",
                    gen_script.to_str().unwrap_or_default(),
                    main_toml.to_str().unwrap_or_default(),
                    project_sch_dir.to_str().unwrap_or_default(),
                ])
                .current_dir(&workspace)
                .output();
            match r {
                Ok(o) if o.status.success() => {
                    eprintln!("  schematics: regenerated from {}", main_toml.display());
                }
                Ok(o) => eprintln!(
                    "  warn: schematic regen failed: {}",
                    String::from_utf8_lossy(&o.stderr)
                        .lines()
                        .next()
                        .unwrap_or("?")
                ),
                Err(e) => eprintln!("  warn: failed to run gen_kicad_schematic.py: {e}"),
            }
        }
        // Export each .kicad_sch under <project>/sch/ and copy bbox sidecars
        // into the site dir so the annotation script can find them.
        if let Ok(entries) = std::fs::read_dir(&project_sch_dir) {
            for entry in entries.flatten() {
                let path = entry.path();
                if path.extension().map(|e| e == "kicad_sch").unwrap_or(false) {
                    let _ = Command::new("kicad-cli")
                        .args([
                            "sch",
                            "export",
                            "svg",
                            "--exclude-drawing-sheet",
                            "--no-background-color",
                            "--output",
                            sch_out.to_str().unwrap_or_default(),
                            path.to_str().unwrap_or_default(),
                        ])
                        .output();
                } else if path
                    .file_name()
                    .and_then(|n| n.to_str())
                    .map(|n| n.ends_with(".bboxes.json"))
                    .unwrap_or(false)
                {
                    if let Some(name) = path.file_name() {
                        let dst = sch_out.join(name);
                        let _ = std::fs::copy(&path, &dst);
                    }
                }
            }
        }
        // Annotate refdes click targets
        let annotate = workspace.join("scripts/kicad/annotate_schematic_svg.py");
        if annotate.exists() {
            let _ = Command::new("uv")
                .args([
                    "run",
                    annotate.to_str().unwrap_or_default(),
                    "--force",
                    sch_out.to_str().unwrap_or_default(),
                ])
                .current_dir(&workspace)
                .output();
        }
        return;
    }

    // Look for the main project schematic (kvm-carrier.kicad_sch) which has sub-sheets
    let main_sch = hw_dir.join("kvm-carrier.kicad_sch");
    if main_sch.exists() {
        match Command::new("kicad-cli")
            .args([
                "sch",
                "export",
                "svg",
                "--exclude-drawing-sheet",
                "--no-background-color",
                "--output",
                sch_out.to_str().unwrap_or_default(),
                main_sch.to_str().unwrap_or_default(),
            ])
            .output()
        {
            Ok(o) if o.status.success() => {
                eprintln!("  schematics: exported from {}", main_sch.display());
            }
            Ok(o) => {
                let stderr = String::from_utf8_lossy(&o.stderr);
                eprintln!(
                    "  warn: schematic export failed: {}",
                    stderr.lines().next().unwrap_or("unknown")
                );
            }
            Err(e) => {
                eprintln!("  warn: failed to run kicad-cli for schematics: {e}");
            }
        }
    }

    // Also export individual subcircuit schematics
    if let Ok(entries) = std::fs::read_dir(hw_dir) {
        for entry in entries.flatten() {
            let path = entry.path();
            if path.extension().map(|e| e == "kicad_sch").unwrap_or(false) {
                let fname = path
                    .file_name()
                    .unwrap_or_default()
                    .to_str()
                    .unwrap_or_default();
                // Skip the main project schematic (already exported above) and backup files
                if fname == "kvm-carrier.kicad_sch" || fname.contains("backup") {
                    continue;
                }
                let _ = Command::new("kicad-cli")
                    .args([
                        "sch",
                        "export",
                        "svg",
                        "--exclude-drawing-sheet",
                        "--no-background-color",
                        "--output",
                        sch_out.to_str().unwrap_or_default(),
                        path.to_str().unwrap_or_default(),
                    ])
                    .output();
            }
        }
    }
}

/// Run the full pipeline loop.
pub fn run_pipeline(design: &mut DesignGraph, config: &PipelineConfig) -> PipelineResult {
    // Pre-placement pass: embed footprints to learn real dimensions.
    // 1. Build placer input with estimated sizes (just for grid export)
    // 2. Export PCB + finalize → embeds real footprints
    // 3. Extract real footprint extents from finalized PCB
    // 4. Rebuild placer input with real dimensions
    eprintln!("  pre-placement: extracting real footprint extents...");
    let pre_pcb = config.output_path.with_extension("pre.kicad_pcb");
    {
        // Quick export with estimated sizes for finalization
        let pcb_text = design.to_kicad_pcb();
        if let Err(e) = std::fs::write(&pre_pcb, &pcb_text) {
            eprintln!("  warning: failed to write pre-placement PCB: {e}");
        }
        timed_finalize_pcb(&pre_pcb, &config.design_path);
    }
    let real_extents = extract_footprint_extents(&pre_pcb, &config.design_path);
    let extents_ref = if real_extents.is_empty() {
        eprintln!("  warning: no real extents extracted, using estimates");
        None
    } else {
        Some(&real_extents)
    };
    // Clean up pre-placement PCB
    let _ = std::fs::remove_file(&pre_pcb);

    let (mut placer_input, constraint_set) = build_placer_input(design, extents_ref);
    let base_near_pairs = placer_input.near_pairs.clone();
    // Build fixed_rotations from per-component constraints. This is kept
    // as a HashMap for the round-feedback path that overlays per-round
    // rotation suggestions on top of constraint-pinned values. Edge-
    // connector rotation pinning now lives on Component.rotation_constraint
    // as RotationConstraint::Fixed(angle); see pcb_io::build_placer_input.
    let mut fixed_rotations: std::collections::HashMap<usize, f64> = placer_input
        .components
        .iter()
        .enumerate()
        .filter_map(|(idx, comp)| {
            if let pcb_placer::types::RotationConstraint::Fixed(angle) = comp.rotation_constraint {
                Some((idx, angle))
            } else {
                None
            }
        })
        .collect();
    let mut best_score = f64::MAX;
    let mut best_round = 0;
    let mut best_drc: Option<DrcResult> = None;
    let mut best_failure_records: Option<Vec<RoutingEventRecord>> = None;
    // Best-so-far rotation state from the best-scoring round. Used to
    // revert rotation_hints when a round regresses — rotation hints are
    // predictions; the feedback loop must not compound bad predictions.
    let mut best_rotations: std::collections::HashMap<usize, f64> = fixed_rotations.clone();
    let mut best_rotation_hints = placer_input.rotation_hints.clone();
    // Tabu set: (component_idx, rotation_deg_rounded) pairs that have been
    // tried and DID NOT improve score. Prevents the feedback from re-
    // suggesting the same rotation every round after revert.
    let mut tabu_rotations: std::collections::HashMap<usize, std::collections::HashSet<i32>> =
        std::collections::HashMap::new();
    // Rotations currently staged for THIS round — moved to tabu if round regresses.
    let mut pending_rotations: std::collections::HashMap<usize, f64> =
        std::collections::HashMap::new();
    let mut round_results = Vec::new();
    let site_pcb = resolve_site_pcb_dir(&config.design_path);
    let mut progress_steps: Vec<serde_json::Value> = Vec::new();

    // Detect BGA component refs for routing config
    let bga_refs: HashSet<String> = design
        .components
        .iter()
        .filter(|c| c.footprint.to_lowercase().contains("bga"))
        .map(|c| c.ref_.clone())
        .collect();
    let mut bga_pad_nets = HashSet::<String>::new();
    if !bga_refs.is_empty() {
        for net in &design.nets {
            for pin_ref in &net.pins {
                if let Some(last_dot) = pin_ref.rfind('.') {
                    let comp_ref = &pin_ref[..last_dot];
                    if bga_refs.contains(comp_ref) {
                        bga_pad_nets.insert(net.name.clone());
                        break;
                    }
                }
            }
        }
    }

    eprintln!(
        "pipeline: {} components, {} nets, board {}x{}mm, {} rounds, {} BGA nets",
        placer_input.components.len(),
        placer_input.netlist.nets.len(),
        placer_input.board_width,
        placer_input.board_height,
        config.rounds,
        bga_pad_nets.len(),
    );

    for round in 0..config.rounds {
        let round_start = Instant::now();
        stage_reset();
        eprintln!("\n=== Round {}/{} ===", round + 1, config.rounds);

        // 1. Place
        let placer_config = PlacerConfig {
            max_iterations: config.max_iters,
            seed: config.seed + round as u64,
            board_area_pressure: config.board_area_pressure,
            ..PlacerConfig::default()
        };

        let place_start = now_unix();
        eprintln!("  placing ({} iterations)...", config.max_iters);
        let mut placer_output = time_stage_ns(&STAGE_PLACEMENT_NS, || {
            place_with_inflation(&placer_input, &placer_config)
        });
        let place_end = now_unix();
        eprintln!(
            "  placement done: WL={:.1}, overflow={:.3}",
            placer_output.diagnostics.final_wl, placer_output.diagnostics.final_overflow
        );

        progress_steps.push(serde_json::json!({
            "name": format!("R{} Placement", round),
            "tool": "placer",
            "status": "done",
            "started_at": place_start,
            "completed_at": place_end,
            "details": { "components": placer_input.components.len() }
        }));
        write_progress(&site_pcb, &progress_steps, "running", None, None, None);

        // 1b. Apply post-placement constraints (edge snapping, module pairs)
        if !constraint_set.edge_constraints.is_empty() || !constraint_set.module_pairs.is_empty() {
            eprintln!(
                "  applying constraints ({} edge, {} module-pair)...",
                constraint_set.edge_constraints.len(),
                constraint_set.module_pairs.len()
            );
            apply_constraints(&mut placer_output, &placer_input, &constraint_set);
        }

        // 2. Legalize
        let legal_start = now_unix();
        eprintln!("  legalizing...");
        let legal_result = legalize(&mut placer_output, &placer_input, 500);
        let legal_end = now_unix();
        eprintln!(
            "  legalization: ok={}, displacement={:.2}mm",
            legal_result.ok, legal_result.total_displacement
        );
        if !legal_result.ok {
            eprintln!(
                "  legalization failed with {} unresolved issue(s):",
                legal_result.issues.len()
            );
            for issue in legal_result.issues.iter().take(12) {
                eprintln!("    - {issue}");
            }
        }

        progress_steps.push(serde_json::json!({
            "name": format!("R{} Legalization", round),
            "tool": "legalize",
            "status": "done",
            "started_at": legal_start,
            "completed_at": legal_end,
            "details": { "displacement_mm": legal_result.total_displacement }
        }));
        write_progress(&site_pcb, &progress_steps, "running", None, None, None);

        if !legal_result.ok {
            let elapsed = round_start.elapsed().as_millis();
            let score = 1_000_000.0 + legal_result.issues.len() as f64;
            round_results.push(RoundResult {
                round,
                routes_ok: 0,
                routes_failed: placer_input.netlist.nets.len(),
                vias: 0,
                drc: None,
                score,
                elapsed_ms: elapsed,
                stages: stage_snapshot(),
                legalization_ok: false,
                legalization_issues: legal_result.issues.clone(),
            });
            best_round = round;
            best_score = score;
            eprintln!(
                "  round {} aborted before routing: illegal placement (score {:.1})",
                round + 1,
                score,
            );
            return PipelineResult {
                rounds: round_results,
                best_round,
                best_score,
                output_path: config.output_path.clone(),
            };
        }

        // 2b. SA refinement: swap-based annealing to reduce HPWL
        eprintln!("  SA refinement (5000 swap iterations)...");
        sa_refine(&mut placer_output, &placer_input, 5000);

        // 2c. Targeted clearance nudge: push apart any pairs within
        // 0.12mm AABB edge distance so downstream DRC doesn't flag
        // 0.1mm clearance violations. Only nudges pairs that need it.
        let nudge_d = clearance_nudge(&mut placer_output, &placer_input, 0.12, 20);
        if nudge_d > 0.01 {
            eprintln!("  clearance nudge: {:.2}mm displacement", nudge_d);
        }

        // SA and local nudging can move non-fixed edge-constrained components.
        // Re-snap after refinement so shrink-relaxed edge parts keep their side
        // while retaining the optimized along-edge coordinate.
        if !constraint_set.edge_constraints.is_empty() || !constraint_set.module_pairs.is_empty() {
            apply_constraints(&mut placer_output, &placer_input, &constraint_set);
            let edge_nudge_d = clearance_nudge(&mut placer_output, &placer_input, 0.25, 20);
            if edge_nudge_d > 0.01 {
                eprintln!(
                    "  post-edge clearance nudge: {:.2}mm displacement",
                    edge_nudge_d
                );
                apply_constraints(&mut placer_output, &placer_input, &constraint_set);
            }
        }

        // 3. Apply fixed rotations from edge constraints, then apply placement
        let mut rotations = placer_output.rotations.clone();
        for (&idx, &rot) in &fixed_rotations {
            if idx < rotations.len() {
                rotations[idx] = rot;
            }
        }
        apply_placement(design, &placer_input, &placer_output.positions, &rotations);

        // 4. Export .kicad_pcb (placement only, NO routes yet)
        let round_pcb = if config.rounds == 1 {
            config.output_path.clone()
        } else {
            let stem = config
                .output_path
                .file_stem()
                .unwrap_or_default()
                .to_str()
                .unwrap_or("output");
            let parent = config.output_path.parent().unwrap_or(Path::new("."));
            parent.join(format!("{}_r{}.kicad_pcb", stem, round))
        };

        // Clean-slate: drop any routing left over from a prior round so the
        // placement-only export is truly placement-only. Without this, round
        // N inherits round N-1's traces+vias in the exported PCB (even though
        // the router itself computes from scratch), which can bias downstream
        // extraction and finalization.
        design.routing = None;
        // Also remove any pre-existing routed file so a stale routed PCB
        // from a prior invocation cannot influence finalize/extract steps.
        if round_pcb.exists() {
            let _ = std::fs::remove_file(&round_pcb);
        }

        eprintln!("  exporting placement to {}...", round_pcb.display());
        let pcb_text = design.to_kicad_pcb();
        if let Err(e) = std::fs::write(&round_pcb, &pcb_text) {
            eprintln!("  ERROR writing PCB: {e}");
        }
        // Write .kicad_dru alongside the PCB so DRC respects our design rules
        let dru_path = round_pcb.with_extension("kicad_dru");
        let dru_text = design.to_kicad_dru();
        if let Err(e) = std::fs::write(&dru_path, &dru_text) {
            eprintln!("  warning: failed to write DRU: {e}");
        }

        // 5. Finalize: embed footprints + sync nets + add zones (BEFORE routing)
        eprintln!("  finalizing PCB (embed footprints + net sync + zones)...");
        timed_finalize_pcb(&round_pcb, &config.design_path);

        // 6. Extract real pad positions from the finalized PCB
        eprintln!("  extracting pad positions from finalized PCB...");
        let pad_positions_raw = time_stage_ns(&STAGE_EXTRACT_NS, || {
            extract_pad_positions(&round_pcb, &config.design_path)
        });
        let pad_ref_positions = pad_positions_raw
            .as_ref()
            .map(parse_pad_ref_positions)
            .unwrap_or_default();

        // 7. Route using real pad positions
        let route_start = now_unix();
        eprintln!("  routing (with real pad positions)...");
        let mut routing_config = RoutingConfig {
            board_width: design.board.width,
            board_height: design.board.height,
            multilayer: true,
            ..RoutingConfig::default()
        };
        routing_config.constraints = design
            .routing_constraints
            .clone()
            .unwrap_or_default()
            .apply_env_overrides();

        // Configure multilayer routing from design stackup
        let total_layers = design.board.layers;
        let _plane_count = design
            .board
            .stackup
            .as_ref()
            .map(|st| st.iter().filter(|s| s.contains(':')).count())
            .unwrap_or(if total_layers > 2 { 2 } else { 0 });
        // Build the router stackup + cost model directly from the TOML design.
        // Layer names,
        // layer count, and padstack catalog all come from the TOML.
        routing_config.stackup = pcb_router::geometry::Stackup::from_design(design);
        routing_config.signal_layers = routing_config.stackup.layer_names.clone();
        routing_config.num_signal_layers = routing_config.stackup.num_layers;

        // CostModel sized to the new stackup (per-layer and per-via-pair costs
        // default to uniform values; tuning will come from TOML in a later phase).
        routing_config.cost_model =
            pcb_router::geometry::CostModel::from_stackup(&routing_config.stackup);

        routing_config.via_cost = 10.0;
        routing_config.bga_pad_nets = bga_pad_nets.clone();

        // Inject real pad positions if extraction succeeded
        if let Some(ref raw) = pad_positions_raw {
            let (pad_map, sibling_nets, diff_pairs, pad_swap_allowed) = parse_pad_positions(raw);
            let routable = pad_map.keys().filter(|k| !k.starts_with("__")).count();
            eprintln!(
                "  loaded {} routable nets, {} obstacle entries from pad positions",
                routable,
                pad_map.len() - routable,
            );
            routing_config.pad_positions = Some(pad_map);
            if !sibling_nets.is_empty() {
                eprintln!("  sibling net groups: {}", sibling_nets.len());
                routing_config.sibling_nets = Some(sibling_nets);
            }
            if !diff_pairs.is_empty() {
                eprintln!("  diff pair constraints: {}", diff_pairs.len());
                routing_config.diff_pairs = diff_pairs;
            }
            if !pad_swap_allowed.is_empty() {
                eprintln!(
                    "  deprecated pad-swap configured groups: {} (P-net keys; requires KVM_PAD_SWAP_RETRY=1)",
                    pad_swap_allowed.len()
                );
                routing_config.pad_swap_allowed_pairs = pad_swap_allowed;
            }
            if let Some(feedback_drc) = &best_drc {
                let guided_hints = build_guided_rescue_hints(
                    feedback_drc,
                    &pad_ref_positions,
                    &routing_config.stackup,
                );
                if !guided_hints.is_empty() {
                    eprintln!("  guided rescue hints: {}", guided_hints.len());
                    routing_config.guided_rescue_hints = guided_hints;
                }
                let short_hints = build_short_repair_hints(feedback_drc);
                if !short_hints.is_empty() {
                    eprintln!("  short repair hints: {}", short_hints.len());
                    routing_config.short_repair_hints = short_hints;
                }
            }
            if let Some(feedback_failures) = &best_failure_records {
                let avoid_hints =
                    build_escape_site_avoid_hints(feedback_failures, &routing_config.stackup);
                if !avoid_hints.is_empty() {
                    eprintln!("  escape-site avoid hints: {}", avoid_hints.len());
                    routing_config.escape_site_avoid_hints = avoid_hints;
                }
            }
        } else {
            eprintln!("  warning: no pad positions extracted, routing with component centers");
        }

        // Seed Pathfinder congestion history from L-shape global router
        // demand. Each 1mm L-shape bin's demand is distributed across 25
        // 0.2mm Pathfinder cells. This gives A* a placement-aware prior:
        // BGA escape zone, long diagonal runs, and cross-board buses all
        // show up as high-demand bins — A* prefers corridors that
        // L-shape predicts as less-contested, avoiding them from pass 0.
        // Previously: `initial_l_shape_demand` was defined in RoutingConfig
        // but never set by the pipeline (dead code).
        let l_shape_grid =
            pcb_placer::global_route::compute_l_shape_congestion(&placer_output, &placer_input);
        if l_shape_grid.bins_x > 0 {
            let mut demand_list: Vec<((i16, i16), f64)> = Vec::new();
            for (by, row) in l_shape_grid.demand.iter().enumerate() {
                for (bx, &d) in row.iter().enumerate() {
                    if d > 0.0 {
                        demand_list.push(((bx as i16, by as i16), d));
                    }
                }
            }
            eprintln!(
                "  L-shape demand seeded: {} bins, max={:.1}",
                demand_list.len(),
                l_shape_grid.max_demand()
            );
            routing_config.initial_l_shape_demand = Some(demand_list);
        }

        let debug_dir = config.debug_dir.as_ref().map(|d| {
            let rd = d.join(format!("round_{}", round));
            let _ = std::fs::create_dir_all(&rd);
            rd
        });

        let mut routing_result = time_stage_ns(&STAGE_ROUTING_NS, || {
            route_design_v2_with_debug(design, &routing_config, debug_dir.as_deref())
        });

        let (
            mut routes_ok,
            mut routes_failed,
            mut vias_count,
            mut fragment_nets,
            mut failure_record_count,
        ) = routing_stats(&routing_result);

        eprintln!(
            "  routing: {} traces, {} vias, {} failed",
            routes_ok, vias_count, routes_failed,
        );

        // 7b. Apply routing result to DesignGraph so to_kicad_pcb() includes traces+vias
        apply_routing_result_to_design(design, &routing_result);

        // 8. Export .kicad_pcb again (now WITH routes) and finalize footprints
        write_finalized_routed_pcb(design, &round_pcb, &config.design_path);

        // 10. DRC
        eprintln!("  running DRC...");
        let mut drc = timed_run_drc(&round_pcb);
        let mut score = score_drc_or_proxy(&drc, routes_failed);

        let mut current_short_hints = drc
            .as_ref()
            .filter(|d| d.shorts > 0)
            .map(build_short_repair_hints)
            .unwrap_or_default();

        // If exact DRC says a via is the shorting endpoint, first try the
        // cheapest ECO: remove that exact via/stack. This converts a hard short
        // into an unconnected gap that the local patcher can repair, and avoids
        // spending minutes on a full same-placement reroute when a single via is
        // objectively illegal.
        let same_round_short_via_drop = std::env::var("PIPELINE_SAME_ROUND_SHORT_VIA_DROP")
            .map(|v| v != "0")
            .unwrap_or(true);
        if same_round_short_via_drop && !current_short_hints.is_empty() {
            let mut drop_result = routing_result.clone();
            let dropped =
                drop_short_hint_vias(&mut drop_result, &current_short_hints, &routing_config);
            if dropped == 0 {
                eprintln!("  same-round short via drop: no exact via endpoints matched");
            } else {
                let (
                    drop_routes_ok,
                    drop_routes_failed,
                    drop_vias_count,
                    drop_fragment_nets,
                    drop_failure_record_count,
                ) = routing_stats(&drop_result);
                eprintln!(
                    "  short-via-drop routing: {} traces, {} vias, {} failed ({} via drops)",
                    drop_routes_ok, drop_vias_count, drop_routes_failed, dropped
                );

                apply_routing_result_to_design(design, &drop_result);
                write_finalized_routed_pcb(design, &round_pcb, &config.design_path);
                eprintln!("  running DRC after short via drop...");
                let drop_drc = timed_run_drc(&round_pcb);
                let drop_score = score_drc_or_proxy(&drop_drc, drop_routes_failed);

                if drop_score < score {
                    eprintln!(
                        "  same-round short via drop accepted: score {:.1} -> {:.1}",
                        score, drop_score
                    );
                    routing_result = drop_result;
                    routes_ok = drop_routes_ok;
                    routes_failed = drop_routes_failed;
                    vias_count = drop_vias_count;
                    fragment_nets = drop_fragment_nets;
                    failure_record_count = drop_failure_record_count;
                    drc = drop_drc;
                    score = drop_score;
                    current_short_hints = drc
                        .as_ref()
                        .filter(|d| d.shorts > 0)
                        .map(build_short_repair_hints)
                        .unwrap_or_default();
                } else {
                    eprintln!(
                        "  same-round short via drop rejected: score {:.1} >= {:.1}",
                        drop_score, score
                    );
                    apply_routing_result_to_design(design, &routing_result);
                    write_finalized_routed_pcb(design, &round_pcb, &config.design_path);
                    eprintln!("  rerunning DRC after restoring original route...");
                    drc = timed_run_drc(&round_pcb);
                    score = score_drc_or_proxy(&drc, routes_failed);
                }
            }
        }

        let current_track_drop_hints = drc
            .as_ref()
            .filter(|d| d.shorts > 0)
            .map(|d| {
                build_short_track_drop_hints(
                    d,
                    design.board.stackup.as_ref(),
                    &routing_config.stackup,
                )
            })
            .unwrap_or_default();
        let same_round_short_track_drop = std::env::var("PIPELINE_SAME_ROUND_SHORT_TRACK_DROP")
            .map(|v| v != "0")
            .unwrap_or(true);
        if same_round_short_track_drop && !current_track_drop_hints.is_empty() {
            let mut track_drop_result = routing_result.clone();
            let dropped = drop_short_hint_tracks(
                &mut track_drop_result,
                &current_track_drop_hints,
                &routing_config,
            );
            if dropped == 0 {
                eprintln!("  same-round short track drop: no exact track endpoints matched");
            } else {
                let (
                    track_routes_ok,
                    track_routes_failed,
                    track_vias_count,
                    track_fragment_nets,
                    track_failure_record_count,
                ) = routing_stats(&track_drop_result);
                eprintln!(
                    "  short-track-drop routing: {} traces, {} vias, {} failed ({} track drops)",
                    track_routes_ok, track_vias_count, track_routes_failed, dropped
                );

                apply_routing_result_to_design(design, &track_drop_result);
                write_finalized_routed_pcb(design, &round_pcb, &config.design_path);
                eprintln!("  running DRC after short track drop...");
                let track_drop_drc = timed_run_drc(&round_pcb);
                let track_drop_score = score_drc_or_proxy(&track_drop_drc, track_routes_failed);

                if track_drop_score < score {
                    eprintln!(
                        "  same-round short track drop accepted: score {:.1} -> {:.1}",
                        score, track_drop_score
                    );
                    routing_result = track_drop_result;
                    routes_ok = track_routes_ok;
                    routes_failed = track_routes_failed;
                    vias_count = track_vias_count;
                    fragment_nets = track_fragment_nets;
                    failure_record_count = track_failure_record_count;
                    drc = track_drop_drc;
                    score = track_drop_score;
                    current_short_hints = drc
                        .as_ref()
                        .filter(|d| d.shorts > 0)
                        .map(build_short_repair_hints)
                        .unwrap_or_default();
                } else {
                    eprintln!(
                        "  same-round short track drop rejected: score {:.1} >= {:.1}",
                        track_drop_score, score
                    );
                    apply_routing_result_to_design(design, &routing_result);
                    write_finalized_routed_pcb(design, &round_pcb, &config.design_path);
                    eprintln!("  rerunning DRC after restoring original route...");
                    drc = timed_run_drc(&round_pcb);
                    score = score_drc_or_proxy(&drc, routes_failed);
                }
            }
        }

        // KiCad DRC has exact physical short locations that the router only sees after
        // export/finalize. Use them immediately for one generic repair retry on the
        // same placement, and keep it only when it beats the first route.
        let same_round_short_repair = std::env::var("PIPELINE_SAME_ROUND_SHORT_REPAIR")
            .map(|v| v != "0")
            .unwrap_or(false);
        if same_round_short_repair && !current_short_hints.is_empty() {
            let mut retry_config = routing_config.clone();
            let hint_count = current_short_hints.len();
            retry_config.short_repair_hints.extend(current_short_hints);
            eprintln!(
                "  same-round short repair retry: {} current DRC hints ({} total)",
                hint_count,
                retry_config.short_repair_hints.len()
            );

            let retry_debug_dir = debug_dir.as_ref().map(|d| {
                let rd = d.join("same_round_short_repair");
                let _ = std::fs::create_dir_all(&rd);
                rd
            });
            let retry_result = time_stage_ns(&STAGE_ROUTING_NS, || {
                route_design_v2_with_debug(design, &retry_config, retry_debug_dir.as_deref())
            });
            let (
                retry_routes_ok,
                retry_routes_failed,
                retry_vias_count,
                retry_fragment_nets,
                retry_failure_record_count,
            ) = routing_stats(&retry_result);
            eprintln!(
                "  short-repair retry routing: {} traces, {} vias, {} failed",
                retry_routes_ok, retry_vias_count, retry_routes_failed,
            );

            apply_routing_result_to_design(design, &retry_result);
            write_finalized_routed_pcb(design, &round_pcb, &config.design_path);
            eprintln!("  running DRC after short-repair retry...");
            let retry_drc = timed_run_drc(&round_pcb);
            let retry_score = score_drc_or_proxy(&retry_drc, retry_routes_failed);

            if retry_score < score {
                eprintln!(
                    "  same-round short repair accepted: score {:.1} -> {:.1}",
                    score, retry_score
                );
                routing_result = retry_result;
                routes_ok = retry_routes_ok;
                routes_failed = retry_routes_failed;
                vias_count = retry_vias_count;
                fragment_nets = retry_fragment_nets;
                failure_record_count = retry_failure_record_count;
                drc = retry_drc;
                score = retry_score;
            } else {
                eprintln!(
                    "  same-round short repair rejected: score {:.1} >= {:.1}",
                    retry_score, score
                );
                apply_routing_result_to_design(design, &routing_result);
                write_finalized_routed_pcb(design, &round_pcb, &config.design_path);
                eprintln!("  rerunning DRC after restoring original route...");
                drc = timed_run_drc(&round_pcb);
                score = score_drc_or_proxy(&drc, routes_failed);
            }
        }

        // Directly connect the exact endpoint pairs reported by KiCad DRC.
        // This complements fragment-guided rescue: pad↔pad gaps do not have a
        // target route fragment yet, but they still have precise same-net
        // endpoints that can be patched locally and exact-DRC gated.
        let same_round_direct_unconnected_patch =
            std::env::var("PIPELINE_SAME_ROUND_DIRECT_UNCONNECTED_PATCH")
                .map(|v| v != "0")
                .unwrap_or(true);
        if same_round_direct_unconnected_patch && drc.as_ref().is_some_and(|d| d.unconnected > 0) {
            if let Some(pad_positions) = routing_config.pad_positions.as_ref() {
                run_iterative_direct_unconnected_patch(
                    "same-round",
                    design,
                    &round_pcb,
                    &config.design_path,
                    &routing_config,
                    &pad_ref_positions,
                    pad_positions,
                    &mut routing_result,
                    &mut drc,
                    &mut score,
                    &mut routes_ok,
                    &mut routes_failed,
                    &mut vias_count,
                    &mut fragment_nets,
                    &mut failure_record_count,
                );
            }
        }

        // Treat DRC endpoint pairs as evidence for a failed net, not as the
        // whole objective. This pass builds same-net copper components in the
        // current routed result and tries to join disconnected components near
        // the DRC evidence, exact-DRC gating each net-level repair.
        let same_round_net_component_patch =
            std::env::var("PIPELINE_SAME_ROUND_NET_COMPONENT_PATCH")
                .map(|v| v != "0")
                .unwrap_or(true);
        if same_round_net_component_patch && drc.as_ref().is_some_and(|d| d.unconnected > 0) {
            if let Some(pad_positions) = routing_config.pad_positions.as_ref() {
                const MAX_COMPONENT_PATCH_EXACT_ATTEMPTS: usize = 8;
                const MAX_COMPONENT_PATCH_PASSES: usize = 4;
                let physical_copper_layers =
                    physical_copper_layers_for_design(design, &routing_config);
                for patch_pass in 0..MAX_COMPONENT_PATCH_PASSES {
                    let current_component_hints = drc
                        .as_ref()
                        .filter(|d| d.unconnected > 0)
                        .map(|d| {
                            build_net_component_patch_hints(
                                d,
                                &pad_ref_positions,
                                &routing_config.stackup,
                            )
                        })
                        .unwrap_or_default();
                    if current_component_hints.is_empty() {
                        break;
                    }
                    eprintln!(
                        "  same-round net-component patch pass {}: {} net-level hint(s)",
                        patch_pass + 1,
                        current_component_hints.len()
                    );
                    let mut accepted_in_pass = false;
                    for hint in current_component_hints {
                        let mut rejected_component_candidates =
                            HashSet::<NetComponentPatchCandidateKey>::new();
                        for attempt_idx in 0..MAX_COMPONENT_PATCH_EXACT_ATTEMPTS {
                            let pre_component_result = routing_result.clone();
                            let mut component_result = routing_result.clone();
                            let outcome =
                                apply_net_component_patch_hints_excluding_with_physical_layers(
                                    &mut component_result,
                                    std::slice::from_ref(&hint),
                                    pad_positions,
                                    &routing_config,
                                    &rejected_component_candidates,
                                    Some(&physical_copper_layers),
                                );
                            if outcome.applied == 0 {
                                if attempt_idx == 0 {
                                    eprintln!(
                                        "  same-round net-component patch: {} produced no bridge",
                                        hint.net_name
                                    );
                                } else {
                                    eprintln!(
                                        "  same-round net-component patch: {} exhausted after {} exact rejection(s)",
                                        hint.net_name,
                                        rejected_component_candidates.len()
                                    );
                                }
                                break;
                            }

                            let (
                                mut component_routes_ok,
                                mut component_routes_failed,
                                mut component_vias_count,
                                mut component_fragment_nets,
                                mut component_failure_record_count,
                            ) = routing_stats(&component_result);
                            eprintln!(
                                "  net-component patch routing: {} traces, {} vias, {} failed ({} bridge)",
                                component_routes_ok,
                                component_vias_count,
                                component_routes_failed,
                                outcome.applied
                            );

                            apply_routing_result_to_design(design, &component_result);
                            write_finalized_routed_pcb(design, &round_pcb, &config.design_path);
                            eprintln!(
                                "  running DRC after net-component patch for {}...",
                                hint.net_name
                            );
                            let mut component_drc = timed_run_drc(&round_pcb);
                            let mut component_score =
                                score_drc_or_proxy(&component_drc, component_routes_failed);
                            if component_score >= score
                                && component_drc.as_ref().is_some_and(|d| d.shorts > 0)
                            {
                                let board_stackup = design.board.stackup.clone();
                                if let Some(cleanup_drc) = cleanup_candidate_shorts_exact(
                                    "same-round net-component patch",
                                    design,
                                    &round_pcb,
                                    &config.design_path,
                                    &mut component_result,
                                    &component_drc,
                                    &routing_config,
                                    board_stackup.as_ref(),
                                ) {
                                    (
                                        component_routes_ok,
                                        component_routes_failed,
                                        component_vias_count,
                                        component_fragment_nets,
                                        component_failure_record_count,
                                    ) = routing_stats(&component_result);
                                    component_drc = Some(cleanup_drc);
                                    component_score =
                                        score_drc_or_proxy(&component_drc, component_routes_failed);
                                }
                            }

                            if component_score < score {
                                eprintln!(
                                    "  same-round net-component patch accepted for {}: score {:.1} -> {:.1}",
                                    hint.net_name, score, component_score
                                );
                                routing_result = component_result;
                                routes_ok = component_routes_ok;
                                routes_failed = component_routes_failed;
                                vias_count = component_vias_count;
                                fragment_nets = component_fragment_nets;
                                failure_record_count = component_failure_record_count;
                                drc = component_drc;
                                score = component_score;
                                accepted_in_pass = true;
                                break;
                            } else {
                                eprintln!(
                                    "  same-round net-component patch rejected for {} candidate {}: score {:.1} >= {:.1}",
                                    hint.net_name,
                                    attempt_idx + 1,
                                    component_score,
                                    score
                                );
                                let rejected_this_attempt = outcome.accepted_candidates.len();
                                rejected_component_candidates.extend(outcome.accepted_candidates);
                                routing_result = pre_component_result;
                                apply_routing_result_to_design(design, &routing_result);
                                write_finalized_routed_pcb(design, &round_pcb, &config.design_path);
                                eprintln!("  rerunning DRC after restoring original route...");
                                drc = timed_run_drc(&round_pcb);
                                score = score_drc_or_proxy(&drc, routes_failed);
                                if rejected_this_attempt == 0 {
                                    break;
                                }
                            }
                        }
                        if accepted_in_pass {
                            break;
                        }
                    }
                    if !accepted_in_pass {
                        break;
                    }
                }
            }
        }

        // Exact DRC unconnected items often identify tiny same-net gaps that the
        // proxy repair scorer cannot see until after KiCad export. Apply a local
        // ECO-style patch against the current route, then keep it only when exact
        // DRC score improves.
        let same_round_unconnected_patch = std::env::var("PIPELINE_SAME_ROUND_UNCONNECTED_PATCH")
            .map(|v| v != "0")
            .unwrap_or(true);
        let current_guided_hints = drc
            .as_ref()
            .filter(|d| d.unconnected > 0)
            .map(|d| build_guided_rescue_hints(d, &pad_ref_positions, &routing_config.stackup))
            .unwrap_or_default();
        if same_round_unconnected_patch && !current_guided_hints.is_empty() {
            let mut patch_config = routing_config.clone();
            let hint_count = current_guided_hints.len();
            patch_config
                .guided_rescue_hints
                .extend(current_guided_hints);
            if let Some(pad_positions) = patch_config.pad_positions.as_ref() {
                eprintln!(
                    "  same-round unconnected patch: {} current DRC hints ({} total)",
                    hint_count,
                    patch_config.guided_rescue_hints.len()
                );
                let pre_patch_result = routing_result.clone();
                let mut patch_result = routing_result.clone();
                let applied =
                    apply_guided_patch_hints(&mut patch_result, pad_positions, &patch_config);
                if applied == 0 {
                    eprintln!("  same-round unconnected patch: no local bridges produced");
                } else {
                    let (
                        patch_routes_ok,
                        patch_routes_failed,
                        patch_vias_count,
                        patch_fragment_nets,
                        patch_failure_record_count,
                    ) = routing_stats(&patch_result);
                    eprintln!(
                        "  unconnected patch routing: {} traces, {} vias, {} failed ({} bridge patches)",
                        patch_routes_ok, patch_vias_count, patch_routes_failed, applied
                    );

                    apply_routing_result_to_design(design, &patch_result);
                    write_finalized_routed_pcb(design, &round_pcb, &config.design_path);
                    eprintln!("  running DRC after unconnected patch...");
                    let patch_drc = timed_run_drc(&round_pcb);
                    let patch_score = score_drc_or_proxy(&patch_drc, patch_routes_failed);

                    if patch_score < score {
                        eprintln!(
                            "  same-round unconnected patch accepted: score {:.1} -> {:.1}",
                            score, patch_score
                        );
                        routing_result = patch_result;
                        routes_ok = patch_routes_ok;
                        routes_failed = patch_routes_failed;
                        vias_count = patch_vias_count;
                        fragment_nets = patch_fragment_nets;
                        failure_record_count = patch_failure_record_count;
                        drc = patch_drc;
                        score = patch_score;
                    } else {
                        eprintln!(
                            "  same-round unconnected patch rejected: score {:.1} >= {:.1}",
                            patch_score, score
                        );
                        routing_result = pre_patch_result;
                        apply_routing_result_to_design(design, &routing_result);
                        write_finalized_routed_pcb(design, &round_pcb, &config.design_path);
                        eprintln!("  rerunning DRC after restoring original route...");
                        drc = timed_run_drc(&round_pcb);
                        score = score_drc_or_proxy(&drc, routes_failed);
                    }
                }
            }
        }

        let same_round_orphan_cleanup = std::env::var("PIPELINE_SAME_ROUND_ORPHAN_CLEANUP")
            .map(|v| v != "0")
            .unwrap_or(true);
        let current_orphan_hints = drc
            .as_ref()
            .filter(|d| d.unconnected > 0)
            .map(build_orphan_cleanup_hints)
            .unwrap_or_default();
        if same_round_orphan_cleanup && !current_orphan_hints.is_empty() {
            if let Some(pad_positions) = routing_config.pad_positions.as_ref() {
                let pre_orphan_result = routing_result.clone();
                let mut orphan_result = routing_result.clone();
                let dropped = drop_orphan_via_hints(
                    &mut orphan_result,
                    &current_orphan_hints,
                    pad_positions,
                    &routing_config,
                );
                if dropped == 0 {
                    eprintln!("  same-round orphan cleanup: no isolated via components matched");
                } else {
                    let (
                        orphan_routes_ok,
                        orphan_routes_failed,
                        orphan_vias_count,
                        orphan_fragment_nets,
                        orphan_failure_record_count,
                    ) = routing_stats(&orphan_result);
                    eprintln!(
                        "  orphan cleanup routing: {} traces, {} vias, {} failed ({} via drops)",
                        orphan_routes_ok, orphan_vias_count, orphan_routes_failed, dropped
                    );

                    apply_routing_result_to_design(design, &orphan_result);
                    write_finalized_routed_pcb(design, &round_pcb, &config.design_path);
                    eprintln!("  running DRC after orphan cleanup...");
                    let orphan_drc = timed_run_drc(&round_pcb);
                    let orphan_score = score_drc_or_proxy(&orphan_drc, orphan_routes_failed);

                    if orphan_score < score {
                        eprintln!(
                            "  same-round orphan cleanup accepted: score {:.1} -> {:.1}",
                            score, orphan_score
                        );
                        routing_result = orphan_result;
                        routes_ok = orphan_routes_ok;
                        routes_failed = orphan_routes_failed;
                        vias_count = orphan_vias_count;
                        fragment_nets = orphan_fragment_nets;
                        failure_record_count = orphan_failure_record_count;
                        drc = orphan_drc;
                        score = orphan_score;
                    } else {
                        eprintln!(
                            "  same-round orphan cleanup rejected: score {:.1} >= {:.1}",
                            orphan_score, score
                        );
                        routing_result = pre_orphan_result;
                        apply_routing_result_to_design(design, &routing_result);
                        write_finalized_routed_pcb(design, &round_pcb, &config.design_path);
                        eprintln!("  rerunning DRC after restoring original route...");
                        drc = timed_run_drc(&round_pcb);
                        score = score_drc_or_proxy(&drc, routes_failed);
                    }
                }
            }
        }

        let final_direct_unconnected_patch =
            std::env::var("PIPELINE_FINAL_DIRECT_UNCONNECTED_PATCH")
                .map(|v| v != "0")
                .unwrap_or(true);
        if final_direct_unconnected_patch && drc.as_ref().is_some_and(|d| d.unconnected > 0) {
            if let Some(pad_positions) = routing_config.pad_positions.as_ref() {
                run_iterative_direct_unconnected_patch(
                    "final",
                    design,
                    &round_pcb,
                    &config.design_path,
                    &routing_config,
                    &pad_ref_positions,
                    pad_positions,
                    &mut routing_result,
                    &mut drc,
                    &mut score,
                    &mut routes_ok,
                    &mut routes_failed,
                    &mut vias_count,
                    &mut fragment_nets,
                    &mut failure_record_count,
                );
            }
        }

        // Unconnected ECO patches can expose a short that was not worth fixing
        // earlier in the round. Make one final exact-location cleanup pass and
        // keep it only if full KiCad DRC score improves.
        let post_patch_short_drop = std::env::var("PIPELINE_POST_PATCH_SHORT_DROP")
            .map(|v| v != "0")
            .unwrap_or(true);
        let post_patch_via_drop_hints = drc
            .as_ref()
            .filter(|d| d.shorts > 0)
            .map(build_short_repair_hints)
            .unwrap_or_default();
        let post_patch_track_drop_hints = drc
            .as_ref()
            .filter(|d| d.shorts > 0)
            .map(|d| {
                build_short_track_drop_hints(
                    d,
                    design.board.stackup.as_ref(),
                    &routing_config.stackup,
                )
            })
            .unwrap_or_default();
        if post_patch_short_drop
            && (!post_patch_via_drop_hints.is_empty() || !post_patch_track_drop_hints.is_empty())
        {
            let pre_cleanup_result = routing_result.clone();
            let mut cleanup_result = routing_result.clone();
            let dropped_vias = drop_short_hint_vias(
                &mut cleanup_result,
                &post_patch_via_drop_hints,
                &routing_config,
            );
            let dropped_tracks = drop_short_hint_tracks(
                &mut cleanup_result,
                &post_patch_track_drop_hints,
                &routing_config,
            );
            if dropped_vias == 0 && dropped_tracks == 0 {
                eprintln!("  post-patch short cleanup: no exact short geometry matched");
            } else {
                let (
                    cleanup_routes_ok,
                    cleanup_routes_failed,
                    cleanup_vias_count,
                    cleanup_fragment_nets,
                    cleanup_failure_record_count,
                ) = routing_stats(&cleanup_result);
                eprintln!(
                    "  post-patch short cleanup routing: {} traces, {} vias, {} failed ({} vias, {} tracks dropped)",
                    cleanup_routes_ok,
                    cleanup_vias_count,
                    cleanup_routes_failed,
                    dropped_vias,
                    dropped_tracks
                );

                apply_routing_result_to_design(design, &cleanup_result);
                write_finalized_routed_pcb(design, &round_pcb, &config.design_path);
                eprintln!("  running DRC after post-patch short cleanup...");
                let cleanup_drc = timed_run_drc(&round_pcb);
                let cleanup_score = score_drc_or_proxy(&cleanup_drc, cleanup_routes_failed);

                if cleanup_score < score {
                    eprintln!(
                        "  post-patch short cleanup accepted: score {:.1} -> {:.1}",
                        score, cleanup_score
                    );
                    routing_result = cleanup_result;
                    routes_ok = cleanup_routes_ok;
                    routes_failed = cleanup_routes_failed;
                    vias_count = cleanup_vias_count;
                    fragment_nets = cleanup_fragment_nets;
                    failure_record_count = cleanup_failure_record_count;
                    drc = cleanup_drc;
                    score = cleanup_score;
                } else {
                    eprintln!(
                        "  post-patch short cleanup rejected: score {:.1} >= {:.1}",
                        cleanup_score, score
                    );
                    routing_result = pre_cleanup_result;
                    apply_routing_result_to_design(design, &routing_result);
                    write_finalized_routed_pcb(design, &round_pcb, &config.design_path);
                    eprintln!("  rerunning DRC after restoring original route...");
                    drc = timed_run_drc(&round_pcb);
                    score = score_drc_or_proxy(&drc, routes_failed);
                }
            }
        }

        let route_end = now_unix();
        progress_steps.push(serde_json::json!({
            "name": format!("R{} Routing", round),
            "tool": "router",
            "status": "done",
            "started_at": route_start,
            "completed_at": route_end,
            "details": {
                "traces": routes_ok,
                "vias": vias_count,
                "failed": routes_failed,
                "fragment_nets": fragment_nets,
                "failure_records": failure_record_count
            }
        }));
        write_progress(&site_pcb, &progress_steps, "running", None, None, None);

        let router_failures = routing_failures_json(
            &routing_result.failed,
            fragment_nets,
            &routing_result.event_records,
            &routing_result.blocker_oracle,
        );
        let router_failures_src = round_pcb.with_extension("router_failures.json");
        if let Err(e) = std::fs::write(
            &router_failures_src,
            serde_json::to_string_pretty(&router_failures).unwrap(),
        ) {
            eprintln!("  warning: failed to write router failure JSON: {e}");
        }

        // 10b. Write DRC progress + copy DRC results to site
        {
            let drc_val = match &drc {
                Some(d) => serde_json::json!({
                    "shorts": d.shorts,
                    "unconnected": d.unconnected,
                    "other": d.other_violations,
                    "violations": d.total_violations()
                }),
                None => serde_json::json!({
                    "shorts": 0,
                    "unconnected": routes_failed,
                    "violations": routes_failed
                }),
            };
            progress_steps.push(serde_json::json!({
                "name": format!("R{} DRC", round),
                "tool": "drc",
                "status": "done",
                "started_at": now_unix(),
                "completed_at": now_unix(),
                "details": drc_val.clone()
            }));
            let final_status = if round + 1 >= config.rounds {
                "done"
            } else {
                "running"
            };
            write_progress(
                &site_pcb,
                &progress_steps,
                final_status,
                Some(&drc_val),
                Some(best_round),
                Some(if best_score < f64::MAX {
                    best_score
                } else {
                    score
                }),
            );

            // Copy DRC JSON to site
            let drc_src = round_pcb.with_extension("drc.json");
            let drc_dst = site_pcb.join("drc-results.json");
            if drc_src.exists() {
                if let Err(e) = std::fs::copy(&drc_src, &drc_dst) {
                    eprintln!("  warn: failed to copy DRC results: {e}");
                }
            }
            let router_failures_dst = site_pcb.join("router-failures.json");
            if let Err(e) = std::fs::write(
                &router_failures_dst,
                serde_json::to_string_pretty(&router_failures).unwrap(),
            ) {
                eprintln!("  warn: failed to write router failures: {e}");
            }

            // Generate board renders for the dev site. The viewer exports
            // need the same post-pipeline artifacts as the final PCB file.
            prepare_pcb_for_viewer_exports(&round_pcb, &design.board.name);
            generate_renders(&round_pcb, &site_pcb, design.board.stackup.as_ref());

            // Export schematics on the first round only
            if round == 0 {
                export_schematics(&config.design_path, &site_pcb);
            }
        }

        // 11. Best tracking
        if score < best_score {
            best_score = score;
            best_round = round;
            best_drc = drc.clone();
            best_failure_records = Some(routing_result.event_records.clone());

            // Save the current rotation state as best-so-far. Future
            // rounds that regress will revert to this state before
            // computing new hints (so bad rotation predictions don't
            // compound with subsequent ones).
            best_rotations = fixed_rotations.clone();
            best_rotation_hints = placer_input.rotation_hints.clone();

            // Copy best to final output
            if config.rounds > 1 {
                if let Err(e) = std::fs::copy(&round_pcb, &config.output_path) {
                    eprintln!("  warning: failed to copy best PCB: {e}");
                }
            }
        } else if round > 0 {
            // This round did NOT improve — revert rotation state to the
            // best-so-far so the NEXT round's feedback computation starts
            // from the best placement we've seen, not from this regressed
            // one. Prevents the compounding-rotation bug where each
            // round's hint is added on top of a worse-than-best base.
            //
            // Also mark the just-tried rotations as TABU — this rotation
            // from the best state didn't improve score; don't re-suggest
            // it next round. Without tabu tracking, the heuristic keeps
            // proposing the same failed rotation every round.
            for (comp_idx, rot) in &pending_rotations {
                let tabu_deg = (*rot as i32).rem_euclid(360);
                tabu_rotations
                    .entry(*comp_idx)
                    .or_insert_with(std::collections::HashSet::new)
                    .insert(tabu_deg);
            }
            eprintln!(
                "  round {} regressed ({:.1} > best {:.1}) — reverting rotations to best state; tabu +{} entries",
                round + 1, score, best_score,
                pending_rotations.len(),
            );
            fixed_rotations = best_rotations.clone();
            placer_input.rotation_hints = best_rotation_hints.clone();
        }
        pending_rotations.clear();

        let elapsed = round_start.elapsed().as_millis();
        eprintln!("  round {} done in {}ms", round + 1, elapsed);

        // 12. Feedback: adjust net weights AND component rotations for next round
        if round + 1 < config.rounds {
            // Merge router-reported failures with DRC-reported failures.
            // The DRC JSON parser sometimes misses net names (descriptions
            // use "[NET]" rather than "Net: NET" syntax), so the router's
            // own failure list is the authoritative source for "this net
            // didn't route".
            let mut failed_nets: Vec<String> = routing_result.failed.clone();
            if let Some(d) = &drc {
                for n in &d.failed_nets {
                    if !failed_nets.contains(n) {
                        failed_nets.push(n.clone());
                    }
                }
            }

            let net_names: Vec<String> = placer_input
                .netlist
                .nets
                .iter()
                .map(|n| n.name.clone())
                .collect();

            // Failed nets get 6× placer weight (vs 3× previously).
            // Stronger signal → placer prioritizes clustering components
            // along failed-net paths. Empirical: experiment to see if
            // higher boost translates to better routing outcomes.
            let weights = compute_net_weights(&net_names, &failed_nets, 1.0, 5.0);
            placer_input.net_weights = Some(weights);

            let mut feedback_drc = drc.clone();
            if let Some(d) = feedback_drc.as_mut() {
                for net in &failed_nets {
                    if !d.failed_nets.contains(net) {
                        d.failed_nets.push(net.clone());
                    }
                }
            }
            placer_input.near_pairs = base_near_pairs.clone();
            if let Some(d) = feedback_drc.as_ref() {
                let dynamic_near_pairs =
                    compute_dynamic_near_pairs(d, &placer_input, &placer_output);
                if !dynamic_near_pairs.is_empty() {
                    eprintln!(
                        "  dynamic DRC near-pairs: {} generic failed-connection constraints",
                        dynamic_near_pairs.len()
                    );
                    placer_input.near_pairs.extend(dynamic_near_pairs);
                }
            }

            // Routing-failure heatmap: deposits weight at each failure
            // event's location, Gaussian-smoothed. Fed into the placer's
            // RUDY congestion in `place_with_inflation`, causing
            // components in failure hotspots to be inflated and repelled
            // away on the next placement pass. Repulsive pressure
            // (rather than attractive net weights) is what unsticks
            // unrelated components like AVDD12_FILT decoupling caps from
            // sitting on top of the BGA escape stacking columns.
            let routing_heatmap = crate::feedback::compute_routing_failure_heatmap(
                &routing_result.event_records,
                placer_input.board_width,
                placer_input.board_height,
            );
            let drc_heatmap = drc.as_ref().and_then(|d| {
                compute_drc_violation_heatmap(
                    d,
                    placer_input.board_width,
                    placer_input.board_height,
                )
            });
            let heatmap = merge_heatmaps(routing_heatmap, drc_heatmap);
            if let Some(ref hm) = heatmap {
                let cells = hm.iter().flatten().filter(|v| **v > 0.0).count();
                let max_v = hm.iter().flatten().cloned().fold(0.0f64, f64::max);
                eprintln!(
                    "  routing-failure heatmap: {} non-zero bins, peak={:.2}",
                    cells, max_v
                );
            }
            placer_input.routing_failure_heatmap = heatmap;

            // Rotation feedback: for each component with ≥2 failed-net pins,
            // see if rotating it would put those pins on the side facing
            // their targets. Only apply hints to BGA components — small
            // SMD parts have too few pins for meaningful rotation signal,
            // and edge connectors already have constrained rotations.
            // Rotation feedback: compute and apply rotation hints from
            // failed routing. The placer's HPWL gradient and SA refine
            // now read rotated pin offsets via PlacerInput.rotation_hints
            // (pcb_placer::types::pin_world), so applying hints triggers
            // a real re-placement that clusters surrounding components
            // around the rotated pin layout.
            //
            // Disable with ROTATION_HINTS_APPLY=0.
            if !failed_nets.is_empty() {
                let pad_map_for_hints: HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>> =
                    if let Some(ref raw) = pad_positions_raw {
                        parse_pad_positions(raw).0
                    } else {
                        HashMap::new()
                    };
                let rotation_hints = compute_component_rotation_hints(
                    &failed_nets,
                    &placer_input,
                    &placer_output,
                    &bga_refs,
                    &pad_map_for_hints,
                );
                // Rotation hints default ON. The corridor-aware metric
                // (L-shape global router congestion scoring) correctly
                // declines to rotate when no rotation improves
                // routability — so applying hints is now safe.
                // Verified on the kvm-board: metric scored 0°
                // (overuse=38) as best vs +90°(50)/180°(56)/-90°(62),
                // matching the empirical 4-rotation DRC sweep where
                // only 0° improved.
                //
                // Override with ROTATION_HINTS_APPLY=0 to disable, or
                // ROTATION_HINT_METRIC=angular to use the older
                // angular-misalignment metric.
                let apply = std::env::var("ROTATION_HINTS_APPLY")
                    .map(|v| v != "0")
                    .unwrap_or(true);
                // Optional override for empirical testing: FORCE_BGA_ROTATION=N
                // (degrees, snapped to 0/90/180/-90) replaces the algorithm's
                // suggestion for the BGA component.
                let forced: Option<f64> = std::env::var("FORCE_BGA_ROTATION")
                    .ok()
                    .and_then(|s| s.parse::<f64>().ok());
                for (comp_idx, delta_deg) in &rotation_hints {
                    let current = fixed_rotations.get(comp_idx).copied().unwrap_or(0.0);
                    let effective_delta = forced.unwrap_or(*delta_deg);
                    let new_rot = (current + effective_delta).rem_euclid(360.0);
                    let new_rot_deg = (new_rot as i32).rem_euclid(360);
                    // Tabu check: skip rotations already tried and failed
                    // from the best state. Prevents the heuristic from
                    // infinitely re-suggesting a rotation that didn't work.
                    let is_tabu = tabu_rotations
                        .get(comp_idx)
                        .map(|s| s.contains(&new_rot_deg))
                        .unwrap_or(false);
                    let suffix = if is_tabu {
                        " — SKIPPED (tabu)".to_string()
                    } else if let Some(f) = forced {
                        format!(" — FORCED to {:+.0}°", f)
                    } else if apply {
                        " — APPLIED".to_string()
                    } else {
                        " — info only".to_string()
                    };
                    eprintln!(
                        "  rotation hint: {} {:+.0}° (was {:.0}°, → {:.0}°){}",
                        placer_input.components[*comp_idx].ref_name,
                        delta_deg,
                        current,
                        new_rot,
                        suffix,
                    );
                    if !is_tabu && (apply || forced.is_some()) {
                        fixed_rotations.insert(*comp_idx, new_rot);
                        // Also push into the placer's input so HPWL
                        // gradient + SA refine + RUDY all see the
                        // rotated pin world positions.
                        placer_input.rotation_hints.insert(*comp_idx, new_rot);
                        // Stage this rotation for tabu-tracking if round regresses.
                        pending_rotations.insert(*comp_idx, new_rot);
                    }
                }
            }
        }

        round_results.push(RoundResult {
            round,
            routes_ok,
            routes_failed,
            vias: vias_count,
            drc,
            score,
            elapsed_ms: elapsed,
            stages: stage_snapshot(),
            legalization_ok: true,
            legalization_issues: Vec::new(),
        });
    }

    eprintln!(
        "\npipeline: best round {} with score {:.1}",
        best_round + 1,
        best_score
    );

    PipelineResult {
        rounds: round_results,
        best_round,
        best_score,
        output_path: config.output_path.clone(),
    }
}

/// For each component with ≥2 failed-net pins, suggest a 90°-snapped
/// rotation. Default scoring is corridor-aware: temporarily mutate the
/// rotation, recompute L-shape global-router congestion, pick the
/// rotation with lowest predicted over-utilisation. Falls back to the
/// angular-misalignment metric (`suggest_rotation_delta`) when the env
/// var ROTATION_HINT_METRIC=angular is set.
///
/// Why corridor-aware: angular misalignment minimises the angle
/// between failed pins and their targets, but this can pick rotations
/// that simultaneously misalign other pins on the same component. The
/// L-shape congestion metric directly estimates "how full are the
/// routing corridors" — rotations that spread demand across more
/// layers/regions score better, and rotations that concentrate demand
/// (or worsen it) score worse.
///
/// Only emits hints for BGA components — small SMD parts have too few
/// pins for the signal to be meaningful, and edge connectors already
/// have constrained rotations.
fn compute_component_rotation_hints(
    failed_nets: &[String],
    placer_input: &pcb_placer::types::PlacerInput,
    placer_output: &pcb_placer::types::PlacerOutput,
    bga_refs: &HashSet<String>,
    pad_map: &HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
) -> std::collections::HashMap<usize, f64> {
    let positions = &placer_output.positions;
    use std::collections::HashMap as StdMap;

    let mut by_component: StdMap<usize, Vec<FailedNetEndpoint>> = StdMap::new();

    for net_name in failed_nets {
        // Find the placer's view of this net (gives candidate components).
        let net_pins = match placer_input
            .netlist
            .nets
            .iter()
            .find(|n| &n.name == net_name)
        {
            Some(n) => &n.pins,
            None => continue,
        };
        if net_pins.len() < 2 {
            continue;
        }
        // Real pad world positions for this net.
        let pads = match pad_map.get(net_name) {
            Some(p) if p.len() >= 2 => p,
            _ => continue,
        };

        // For each pad, assign it to the closest component on this net's
        // pin list. (One pad per net pin, but not necessarily in the
        // same order — match by proximity.)
        let mut assignments: Vec<(usize, (f64, f64))> = Vec::with_capacity(pads.len());
        for &(px, py, _, _, _, _, _) in pads {
            let mut best_idx = net_pins[0].comp_idx;
            let mut best_d = f64::INFINITY;
            for pin in net_pins {
                let (cx, cy) = positions[pin.comp_idx];
                let d = (cx - px).powi(2) + (cy - py).powi(2);
                if d < best_d {
                    best_d = d;
                    best_idx = pin.comp_idx;
                }
            }
            assignments.push((best_idx, (px, py)));
        }

        // For each (component, pad), the target is the mean of all OTHER
        // pads on this net. The pin offset is pad_world - comp_world
        // (this captures the current rotation since pad positions come
        // from the finalized, post-rotation PCB).
        for (i, &(comp_idx, (px, py))) in assignments.iter().enumerate() {
            let mut tx_sum = 0.0;
            let mut ty_sum = 0.0;
            let mut tn = 0.0;
            for (j, &(_, (qx, qy))) in assignments.iter().enumerate() {
                if i == j {
                    continue;
                }
                tx_sum += qx;
                ty_sum += qy;
                tn += 1.0;
            }
            if tn < 1.0 {
                continue;
            }
            let target_world = (tx_sum / tn, ty_sum / tn);
            let (cx, cy) = positions[comp_idx];
            let endpoint = FailedNetEndpoint {
                pin_offset: (px - cx, py - cy),
                target_world,
            };
            by_component
                .entry(comp_idx)
                .or_insert_with(Vec::new)
                .push(endpoint);
        }
    }

    let mut hints = HashMap::new();
    let use_angular = std::env::var("ROTATION_HINT_METRIC")
        .map(|v| v == "angular")
        .unwrap_or(false);
    for (comp_idx, endpoints) in by_component {
        let comp = &placer_input.components[comp_idx];
        if comp.fixed {
            continue;
        }
        let bare_ref = comp
            .ref_name
            .rsplit('.')
            .next()
            .unwrap_or(&comp.ref_name)
            .to_string();
        if !bga_refs.contains(&bare_ref) && !bga_refs.contains(&comp.ref_name) {
            continue;
        }
        let suggestion = if use_angular {
            let pos = positions[comp_idx];
            suggest_rotation_delta(pos, &endpoints)
        } else {
            // Default: corridor-aware metric using L-shape global router
            suggest_rotation_by_congestion(comp_idx, placer_input, placer_output)
        };
        if let Some(delta) = suggestion {
            hints.insert(comp_idx, delta);
        }
    }
    hints
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::feedback::{FailedConnection, FailedConnectionEndpoint};

    #[test]
    fn guided_rescue_hints_preserve_exact_target_positions() {
        let drc = DrcResult {
            shorts: 0,
            unconnected: 1,
            other_violations: 0,
            failed_nets: vec!["HDMID1N".to_string()],
            failed_ref_pairs: vec![],
            failed_connections: vec![FailedConnection {
                net_name: Some("HDMID1N".to_string()),
                endpoints: vec![
                    FailedConnectionEndpoint {
                        kind: FailedEndpointKind::Pad,
                        net_name: Some("HDMID1N".to_string()),
                        ref_name: Some("J6".to_string()),
                        pad_name: Some("6".to_string()),
                        pos: Some((21.75, 10.795)),
                        layers: vec!["F.Cu".to_string()],
                    },
                    FailedConnectionEndpoint {
                        kind: FailedEndpointKind::Via,
                        net_name: Some("HDMID1N".to_string()),
                        ref_name: None,
                        pad_name: None,
                        pos: Some((38.4885, 48.3197)),
                        layers: vec!["F.Cu".to_string(), "In1.Cu".to_string()],
                    },
                ],
            }],
            shorting_items: vec![],
            violation_points: vec![],
        };
        let pad_refs = vec![PadRefPosition {
            net_name: "HDMID1N".to_string(),
            ref_name: "io.J6".to_string(),
            pad_name: "6".to_string(),
            x: 21.75,
            y: 10.795,
            layer: 0,
        }];
        let stackup = pcb_router::geometry::Stackup::synthetic_4layer();

        let hints = build_guided_rescue_hints(&drc, &pad_refs, &stackup);
        assert_eq!(hints.len(), 1);
        assert_eq!(hints[0].net_name, "HDMID1N");
        assert_eq!(hints[0].anchor_ref, "io.J6");
        assert_eq!(hints[0].anchor_pad, "6");
        assert_eq!(hints[0].target_kind, GuidedRescueTargetKind::Via);
        assert_eq!(hints[0].target, Some((38.4885, 48.3197)));
    }

    #[test]
    fn guided_rescue_hints_do_not_dedupe_distinct_targets() {
        let drc = DrcResult {
            shorts: 0,
            unconnected: 2,
            other_violations: 0,
            failed_nets: vec!["HDMID1N".to_string()],
            failed_ref_pairs: vec![],
            failed_connections: vec![
                FailedConnection {
                    net_name: Some("HDMID1N".to_string()),
                    endpoints: vec![
                        FailedConnectionEndpoint {
                            kind: FailedEndpointKind::Pad,
                            net_name: Some("HDMID1N".to_string()),
                            ref_name: Some("J6".to_string()),
                            pad_name: Some("6".to_string()),
                            pos: Some((21.75, 10.795)),
                            layers: vec!["F.Cu".to_string()],
                        },
                        FailedConnectionEndpoint {
                            kind: FailedEndpointKind::Via,
                            net_name: Some("HDMID1N".to_string()),
                            ref_name: None,
                            pad_name: None,
                            pos: Some((38.4885, 48.3197)),
                            layers: vec!["F.Cu".to_string(), "In1.Cu".to_string()],
                        },
                    ],
                },
                FailedConnection {
                    net_name: Some("HDMID1N".to_string()),
                    endpoints: vec![
                        FailedConnectionEndpoint {
                            kind: FailedEndpointKind::Pad,
                            net_name: Some("HDMID1N".to_string()),
                            ref_name: Some("J6".to_string()),
                            pad_name: Some("6".to_string()),
                            pos: Some((21.75, 10.795)),
                            layers: vec!["F.Cu".to_string()],
                        },
                        FailedConnectionEndpoint {
                            kind: FailedEndpointKind::Via,
                            net_name: Some("HDMID1N".to_string()),
                            ref_name: None,
                            pad_name: None,
                            pos: Some((38.9885, 48.3197)),
                            layers: vec!["F.Cu".to_string(), "In1.Cu".to_string()],
                        },
                    ],
                },
            ],
            shorting_items: vec![],
            violation_points: vec![],
        };
        let pad_refs = vec![PadRefPosition {
            net_name: "HDMID1N".to_string(),
            ref_name: "io.J6".to_string(),
            pad_name: "6".to_string(),
            x: 21.75,
            y: 10.795,
            layer: 0,
        }];
        let stackup = pcb_router::geometry::Stackup::synthetic_4layer();

        let hints = build_guided_rescue_hints(&drc, &pad_refs, &stackup);
        assert_eq!(hints.len(), 2);
        assert_eq!(hints[0].target_kind, GuidedRescueTargetKind::Via);
        assert_eq!(hints[1].target_kind, GuidedRescueTargetKind::Via);
        assert_ne!(hints[0].target, hints[1].target);
    }

    #[test]
    fn direct_unconnected_patch_hints_include_pad_pad_pairs() {
        let drc = DrcResult {
            shorts: 0,
            unconnected: 1,
            other_violations: 0,
            failed_nets: vec!["N1".to_string()],
            failed_ref_pairs: vec![],
            failed_connections: vec![FailedConnection {
                net_name: Some("N1".to_string()),
                endpoints: vec![
                    FailedConnectionEndpoint {
                        kind: FailedEndpointKind::Pad,
                        net_name: Some("N1".to_string()),
                        ref_name: Some("J1".to_string()),
                        pad_name: Some("1".to_string()),
                        pos: Some((0.0, 0.0)),
                        layers: vec!["F.Cu".to_string()],
                    },
                    FailedConnectionEndpoint {
                        kind: FailedEndpointKind::Pad,
                        net_name: Some("N1".to_string()),
                        ref_name: Some("U1".to_string()),
                        pad_name: Some("1".to_string()),
                        pos: Some((3.0, 0.0)),
                        layers: vec!["F.Cu".to_string()],
                    },
                ],
            }],
            shorting_items: vec![],
            violation_points: vec![],
        };
        let pad_refs = vec![
            PadRefPosition {
                net_name: "N1".to_string(),
                ref_name: "conn.J1".to_string(),
                pad_name: "1".to_string(),
                x: 0.0,
                y: 0.0,
                layer: 0,
            },
            PadRefPosition {
                net_name: "N1".to_string(),
                ref_name: "ic.U1".to_string(),
                pad_name: "1".to_string(),
                x: 3.0,
                y: 0.0,
                layer: 0,
            },
        ];
        let stackup = pcb_router::geometry::Stackup::synthetic_4layer();

        let hints = build_direct_unconnected_patch_hints(&drc, &pad_refs, &stackup);

        assert_eq!(hints.len(), 1);
        assert_eq!(hints[0].net_name, "N1");
        assert_eq!(hints[0].a_ref, "conn.J1");
        assert_eq!(hints[0].b_ref, "ic.U1");
        assert_eq!(hints[0].a, (0.0, 0.0, 0));
        assert_eq!(hints[0].b, (3.0, 0.0, 0));
    }

    #[test]
    fn direct_unconnected_patch_hints_adapt_to_long_exact_drc_gaps() {
        let drc = DrcResult {
            shorts: 0,
            unconnected: 1,
            other_violations: 0,
            failed_nets: vec!["N_LONG".to_string()],
            failed_ref_pairs: vec![],
            failed_connections: vec![FailedConnection {
                net_name: Some("N_LONG".to_string()),
                endpoints: vec![
                    FailedConnectionEndpoint {
                        kind: FailedEndpointKind::Pad,
                        net_name: Some("N_LONG".to_string()),
                        ref_name: Some("J1".to_string()),
                        pad_name: Some("1".to_string()),
                        pos: Some((0.0, 0.0)),
                        layers: vec!["F.Cu".to_string()],
                    },
                    FailedConnectionEndpoint {
                        kind: FailedEndpointKind::Pad,
                        net_name: Some("N_LONG".to_string()),
                        ref_name: Some("U1".to_string()),
                        pad_name: Some("1".to_string()),
                        pos: Some((40.0, 0.0)),
                        layers: vec!["F.Cu".to_string()],
                    },
                ],
            }],
            shorting_items: vec![],
            violation_points: vec![],
        };
        let pad_refs = vec![
            PadRefPosition {
                net_name: "N_LONG".to_string(),
                ref_name: "conn.J1".to_string(),
                pad_name: "1".to_string(),
                x: 0.0,
                y: 0.0,
                layer: 0,
            },
            PadRefPosition {
                net_name: "N_LONG".to_string(),
                ref_name: "ic.U1".to_string(),
                pad_name: "1".to_string(),
                x: 40.0,
                y: 0.0,
                layer: 0,
            },
        ];
        let stackup = pcb_router::geometry::Stackup::synthetic_4layer();

        let hints = build_direct_unconnected_patch_hints(&drc, &pad_refs, &stackup);

        assert_eq!(hints.len(), 1);
        assert!(hints[0].max_distance_mm > 40.0);
        assert!(hints[0].max_distance_mm < 45.0);
    }

    #[test]
    fn direct_unconnected_patch_hints_allow_board_scale_pad_pad_gaps() {
        let drc = DrcResult {
            shorts: 0,
            unconnected: 1,
            other_violations: 0,
            failed_nets: vec!["N_LONG".to_string()],
            failed_ref_pairs: vec![],
            failed_connections: vec![FailedConnection {
                net_name: Some("N_LONG".to_string()),
                endpoints: vec![
                    FailedConnectionEndpoint {
                        kind: FailedEndpointKind::Pad,
                        net_name: Some("N_LONG".to_string()),
                        ref_name: Some("J1".to_string()),
                        pad_name: Some("1".to_string()),
                        pos: Some((0.0, 0.0)),
                        layers: vec!["F.Cu".to_string()],
                    },
                    FailedConnectionEndpoint {
                        kind: FailedEndpointKind::Pad,
                        net_name: Some("N_LONG".to_string()),
                        ref_name: Some("D1".to_string()),
                        pad_name: Some("1".to_string()),
                        pos: Some((72.0, 0.0)),
                        layers: vec!["F.Cu".to_string()],
                    },
                ],
            }],
            shorting_items: vec![],
            violation_points: vec![],
        };
        let pad_refs = vec![
            PadRefPosition {
                net_name: "N_LONG".to_string(),
                ref_name: "conn.J1".to_string(),
                pad_name: "1".to_string(),
                x: 0.0,
                y: 0.0,
                layer: 0,
            },
            PadRefPosition {
                net_name: "N_LONG".to_string(),
                ref_name: "led.D1".to_string(),
                pad_name: "1".to_string(),
                x: 72.0,
                y: 0.0,
                layer: 0,
            },
        ];
        let stackup = pcb_router::geometry::Stackup::synthetic_4layer();

        let hints = build_direct_unconnected_patch_hints(&drc, &pad_refs, &stackup);

        assert_eq!(hints.len(), 1);
        assert!(hints[0].max_distance_mm > 72.0);
    }

    #[test]
    fn direct_unconnected_patch_hints_include_colocated_layer_stitches() {
        let drc = DrcResult {
            shorts: 0,
            unconnected: 1,
            other_violations: 0,
            failed_nets: vec!["N0".to_string()],
            failed_ref_pairs: vec![],
            failed_connections: vec![FailedConnection {
                net_name: Some("N0".to_string()),
                endpoints: vec![
                    FailedConnectionEndpoint {
                        kind: FailedEndpointKind::Pad,
                        net_name: Some("N0".to_string()),
                        ref_name: Some("U1".to_string()),
                        pad_name: Some("1".to_string()),
                        pos: Some((5.0, 6.0)),
                        layers: vec!["F.Cu".to_string()],
                    },
                    FailedConnectionEndpoint {
                        kind: FailedEndpointKind::Track,
                        net_name: Some("N0".to_string()),
                        ref_name: None,
                        pad_name: None,
                        pos: Some((5.0, 6.0)),
                        layers: vec!["B.Cu".to_string()],
                    },
                ],
            }],
            shorting_items: vec![],
            violation_points: vec![],
        };
        let pad_refs = vec![PadRefPosition {
            net_name: "N0".to_string(),
            ref_name: "ic.U1".to_string(),
            pad_name: "1".to_string(),
            x: 5.0,
            y: 6.0,
            layer: 0,
        }];
        let stackup = pcb_router::geometry::Stackup::synthetic_4layer();

        let hints = build_direct_unconnected_patch_hints(&drc, &pad_refs, &stackup);

        assert_eq!(hints.len(), 1);
        assert_eq!(hints[0].a, (5.0, 6.0, 0));
        assert_eq!(hints[0].b, (5.0, 6.0, 3));
    }

    #[test]
    fn component_patch_hints_adapt_to_long_exact_drc_gaps() {
        let drc = DrcResult {
            shorts: 0,
            unconnected: 1,
            other_violations: 0,
            failed_nets: vec!["N_LONG".to_string()],
            failed_ref_pairs: vec![],
            failed_connections: vec![FailedConnection {
                net_name: Some("N_LONG".to_string()),
                endpoints: vec![
                    FailedConnectionEndpoint {
                        kind: FailedEndpointKind::Pad,
                        net_name: Some("N_LONG".to_string()),
                        ref_name: Some("J1".to_string()),
                        pad_name: Some("1".to_string()),
                        pos: Some((0.0, 0.0)),
                        layers: vec!["F.Cu".to_string()],
                    },
                    FailedConnectionEndpoint {
                        kind: FailedEndpointKind::Via,
                        net_name: Some("N_LONG".to_string()),
                        ref_name: None,
                        pad_name: None,
                        pos: Some((40.0, 0.0)),
                        layers: vec!["F.Cu".to_string(), "In1.Cu".to_string()],
                    },
                ],
            }],
            shorting_items: vec![],
            violation_points: vec![],
        };
        let pad_refs = vec![PadRefPosition {
            net_name: "N_LONG".to_string(),
            ref_name: "conn.J1".to_string(),
            pad_name: "1".to_string(),
            x: 0.0,
            y: 0.0,
            layer: 0,
        }];
        let stackup = pcb_router::geometry::Stackup::synthetic_4layer();

        let hints = build_net_component_patch_hints(&drc, &pad_refs, &stackup);

        assert_eq!(hints.len(), 1);
        assert!(hints[0].max_distance_mm > 40.0);
        assert!(hints[0].max_distance_mm < 45.0);
    }

    #[test]
    fn guided_rescue_hints_include_track_via_and_track_track_anchors() {
        let drc = DrcResult {
            shorts: 0,
            unconnected: 2,
            other_violations: 0,
            failed_nets: vec!["N1".to_string(), "N2".to_string()],
            failed_ref_pairs: vec![],
            failed_connections: vec![
                FailedConnection {
                    net_name: Some("N1".to_string()),
                    endpoints: vec![
                        FailedConnectionEndpoint {
                            kind: FailedEndpointKind::Track,
                            net_name: Some("N1".to_string()),
                            ref_name: None,
                            pad_name: None,
                            pos: Some((10.0, 20.0)),
                            layers: vec!["In1.Cu".to_string()],
                        },
                        FailedConnectionEndpoint {
                            kind: FailedEndpointKind::Via,
                            net_name: Some("N1".to_string()),
                            ref_name: None,
                            pad_name: None,
                            pos: Some((11.0, 20.5)),
                            layers: vec!["F.Cu".to_string(), "In1.Cu".to_string()],
                        },
                    ],
                },
                FailedConnection {
                    net_name: Some("N2".to_string()),
                    endpoints: vec![
                        FailedConnectionEndpoint {
                            kind: FailedEndpointKind::Track,
                            net_name: Some("N2".to_string()),
                            ref_name: None,
                            pad_name: None,
                            pos: Some((30.0, 40.0)),
                            layers: vec!["B.Cu".to_string()],
                        },
                        FailedConnectionEndpoint {
                            kind: FailedEndpointKind::Track,
                            net_name: Some("N2".to_string()),
                            ref_name: None,
                            pad_name: None,
                            pos: Some((31.0, 40.5)),
                            layers: vec!["In1.Cu".to_string()],
                        },
                    ],
                },
            ],
            shorting_items: vec![],
            violation_points: vec![],
        };
        let stackup = pcb_router::geometry::Stackup::synthetic_4layer();

        let hints = build_guided_rescue_hints(&drc, &[], &stackup);
        assert_eq!(hints.len(), 5);
        assert!(hints.iter().any(|hint| {
            hint.net_name == "N1"
                && hint.anchor_ref == "track@10.0000,20.0000"
                && hint.anchor_pad == "In1.Cu"
                && hint.target_kind == GuidedRescueTargetKind::Via
                && hint.target == Some((11.0, 20.5))
        }));
        assert!(hints.iter().any(|hint| {
            hint.net_name == "N1"
                && hint.anchor_ref == "via@11.0000,20.5000"
                && hint.anchor_pad == "F.Cu"
                && hint.target_kind == GuidedRescueTargetKind::Track
                && hint.target == Some((10.0, 20.0))
        }));
        assert!(hints.iter().any(|hint| {
            hint.net_name == "N1"
                && hint.anchor_ref == "via@11.0000,20.5000"
                && hint.anchor_pad == "In1.Cu"
                && hint.target_kind == GuidedRescueTargetKind::Track
                && hint.target == Some((10.0, 20.0))
        }));
        assert!(hints.iter().any(|hint| {
            hint.net_name == "N2"
                && hint.anchor_ref == "track@30.0000,40.0000"
                && hint.anchor_pad == "B.Cu"
                && hint.target_kind == GuidedRescueTargetKind::Track
                && hint.target == Some((31.0, 40.5))
        }));
        assert!(hints.iter().any(|hint| {
            hint.net_name == "N2"
                && hint.anchor_ref == "track@31.0000,40.5000"
                && hint.anchor_pad == "In1.Cu"
                && hint.target_kind == GuidedRescueTargetKind::Track
                && hint.target == Some((30.0, 40.0))
        }));
    }

    #[test]
    fn short_repair_hints_select_via_owning_net_and_blockers() {
        let drc = DrcResult {
            shorts: 1,
            unconnected: 0,
            other_violations: 0,
            failed_nets: vec!["I2C_SCL".to_string(), "/hdmi/REXT_PIN".to_string()],
            failed_ref_pairs: vec![],
            failed_connections: vec![],
            shorting_items: vec![crate::feedback::ShortingItem {
                net_names: vec!["/hdmi/REXT_PIN".to_string(), "I2C_SCL".to_string()],
                endpoints: vec![
                    crate::feedback::FailedConnectionEndpoint {
                        kind: FailedEndpointKind::Via,
                        net_name: Some("I2C_SCL".to_string()),
                        ref_name: None,
                        pad_name: None,
                        pos: Some((60.2317, 46.7376)),
                        layers: vec!["F.Cu".to_string(), "B.Cu".to_string()],
                    },
                    crate::feedback::FailedConnectionEndpoint {
                        kind: FailedEndpointKind::Track,
                        net_name: Some("/hdmi/REXT_PIN".to_string()),
                        ref_name: None,
                        pad_name: None,
                        pos: Some((60.4317, 46.5376)),
                        layers: vec!["F.Cu".to_string()],
                    },
                ],
            }],
            violation_points: vec![],
        };

        let hints = build_short_repair_hints(&drc);

        assert_eq!(hints.len(), 1);
        assert_eq!(hints[0].net_name, "I2C_SCL");
        assert_eq!(
            hints[0].location,
            (60.2317, 46.7376, pcb_router::obstacles::LAYER_ALL)
        );
        assert!((hints[0].radius_mm - 0.10).abs() < 1e-9);
        assert_eq!(hints[0].blockers, vec!["/hdmi/REXT_PIN".to_string()]);
    }

    #[test]
    fn escape_site_avoid_hints_dedupe_and_cap_per_net() {
        let stackup = pcb_router::geometry::Stackup::synthetic_4layer();
        let records = vec![
            RoutingEventRecord {
                net_name: "N1".to_string(),
                kind: RoutingEventKind::ViaTrackCollisionDrop,
                stage: "via-sweep[post-pv]".to_string(),
                detail: "d1".to_string(),
                location: Some((10.0, 20.0, 1)),
                blockers: vec!["B1".to_string()],
            },
            RoutingEventRecord {
                net_name: "N1".to_string(),
                kind: RoutingEventKind::ViaTrackCollisionDrop,
                stage: "via-sweep[post-pv]".to_string(),
                detail: "duplicate".to_string(),
                location: Some((10.0, 20.0, 1)),
                blockers: vec!["B2".to_string()],
            },
            RoutingEventRecord {
                net_name: "N1".to_string(),
                kind: RoutingEventKind::ViaTrackCollisionDrop,
                stage: "via-sweep[post-pv]".to_string(),
                detail: "d2".to_string(),
                location: Some((11.0, 20.0, 1)),
                blockers: vec!["B3".to_string()],
            },
            RoutingEventRecord {
                net_name: "N1".to_string(),
                kind: RoutingEventKind::ViaTrackCollisionDrop,
                stage: "via-sweep[post-pv]".to_string(),
                detail: "d3".to_string(),
                location: Some((12.0, 20.0, 1)),
                blockers: vec!["B4".to_string()],
            },
            RoutingEventRecord {
                net_name: "N1".to_string(),
                kind: RoutingEventKind::ViaTrackCollisionDrop,
                stage: "via-sweep[post-pv]".to_string(),
                detail: "d4".to_string(),
                location: Some((13.0, 20.0, 1)),
                blockers: vec!["B5".to_string()],
            },
            RoutingEventRecord {
                net_name: "N1".to_string(),
                kind: RoutingEventKind::ViaTrackCollisionDrop,
                stage: "via-sweep[post-pv]".to_string(),
                detail: "d5".to_string(),
                location: Some((14.0, 20.0, 1)),
                blockers: vec!["B6".to_string()],
            },
            RoutingEventRecord {
                net_name: "N2".to_string(),
                kind: RoutingEventKind::MainRouteFailed,
                stage: "pathfinder".to_string(),
                detail: "ignored".to_string(),
                location: Some((30.0, 40.0, 0)),
                blockers: vec!["B7".to_string()],
            },
            RoutingEventRecord {
                net_name: "N2".to_string(),
                kind: RoutingEventKind::ViaTrackCollisionDrop,
                stage: "via-sweep[post-pv]".to_string(),
                detail: "keep".to_string(),
                location: Some((31.0, 41.0, 2)),
                blockers: vec!["B8".to_string()],
            },
        ];

        let hints = build_escape_site_avoid_hints(&records, &stackup);

        assert_eq!(hints.iter().filter(|hint| hint.net_name == "N1").count(), 4);
        assert_eq!(hints.iter().filter(|hint| hint.net_name == "N2").count(), 1);
        assert!(!hints
            .iter()
            .any(|hint| hint.net_name == "N1" && hint.location == (10.0, 20.0, 1)));
        assert!(hints
            .iter()
            .any(|hint| hint.net_name == "N1" && hint.location == (14.0, 20.0, 1)));
        assert!(hints
            .iter()
            .all(|hint| (hint.radius_mm - 0.07).abs() < 1e-9));
    }
}
