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
use pcb_placer::legalize::{legalize, sa_refine};
use pcb_placer::optimizer::place_with_inflation;
use pcb_router::router::{route_design_v2_with_debug, RoutingConfig};

use crate::feedback::{compute_net_weights, run_drc, score_drc, DrcResult};
use crate::finalize::finalize_pcb;
use crate::pcb_io::{apply_placement, build_placer_input, extract_footprint_extents};

/// Pipeline configuration.
#[derive(Debug, Clone)]
pub struct PipelineConfig {
    pub rounds: usize,
    pub max_iters: usize,
    pub seed: u64,
    pub output_path: PathBuf,
    pub debug_dir: Option<PathBuf>,
    /// Path to the design TOML (needed for PCB finalization).
    pub design_path: PathBuf,
}

impl Default for PipelineConfig {
    fn default() -> Self {
        PipelineConfig {
            rounds: 3,
            max_iters: 2000,
            seed: 42,
            output_path: PathBuf::from("output.kicad_pcb"),
            debug_dir: None,
            design_path: PathBuf::from("design.toml"),
        }
    }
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

fn which_exists(name: &str) -> bool {
    Command::new("which")
        .arg(name)
        .output()
        .map(|o| o.status.success())
        .unwrap_or(false)
}

/// Extract pad positions from a finalized PCB by calling the Python helper.
/// Returns the parsed pad position map, or None on failure.
fn extract_pad_positions(
    pcb_path: &Path,
    design_path: &Path,
) -> Option<HashMap<String, serde_json::Value>> {
    let script = find_extract_pads_script(design_path)?;

    let json_path = pcb_path.with_extension("pad_positions.json");

    let (program, mut args) = if which_exists("uv") {
        ("uv", vec!["run".to_string(), script.to_str().unwrap_or_default().to_string()])
    } else {
        ("python3", vec![script.to_str().unwrap_or_default().to_string()])
    };

    args.push(pcb_path.to_str().unwrap_or_default().to_string());
    args.push(json_path.to_str().unwrap_or_default().to_string());

    // Pass design TOML so extract_pads.py can derive plane nets from stackup
    args.push(design_path.to_str().unwrap_or_default().to_string());

    // Pass constraints TOML for power nets, diff pairs, BGA escape clearance
    let constraints_toml = design_path
        .parent()
        .and_then(|p| p.parent())
        .map(|hw| hw.join("constraints.toml"))
        .unwrap_or_else(|| PathBuf::from("constraints.toml"));
    args.push(constraints_toml.to_str().unwrap_or_default().to_string());

    let output = Command::new(program).args(&args).output();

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
) {
    let mut pad_map: HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>> = HashMap::new();
    let mut sibling_nets: HashMap<String, Vec<String>> = HashMap::new();
    let mut diff_pairs: Vec<(String, String, f64)> = Vec::new();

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
                            if let (Some(p), Some(n), Some(gap)) = (p, n, gap) {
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

    (pad_map, sibling_nets, diff_pairs)
}

fn now_unix() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_secs_f64()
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

/// Resolve the site/public/pcb directory relative to the workspace root.
fn resolve_site_pcb_dir(design_path: &Path) -> PathBuf {
    // design_path is typically: <workspace>/hardware/design/kehvm.toml
    design_path
        .parent()
        .and_then(|p| p.parent())
        .and_then(|p| p.parent())
        .unwrap_or(Path::new("."))
        .join("site/public/pcb")
}

/// Generate board render SVGs for the dev site dashboard.
fn generate_renders(pcb_path: &Path, site_pcb_dir: &Path) {
    let pcb = pcb_path.to_str().unwrap_or_default();

    // Render configs: (layers, output_name, extra_args)
    let renders: &[(&str, &str, &[&str])] = &[
        ("F.Cu,B.Cu,Edge.Cuts", "pipeline-render.svg", &["--mode-single", "--exclude-drawing-sheet", "--page-size-mode", "2"]),
        ("F.Cu,F.SilkS,Edge.Cuts", "pcb-top.svg", &["--mode-single", "--exclude-drawing-sheet", "--page-size-mode", "2"]),
        ("B.Cu,B.SilkS,Edge.Cuts", "pcb-bottom.svg", &["--mode-single", "--exclude-drawing-sheet", "--page-size-mode", "2", "--mirror"]),
        ("F.Cu,B.Cu,In1.Cu,In2.Cu,Edge.Cuts", "pcb-all-layers.svg", &["--mode-single", "--exclude-drawing-sheet", "--page-size-mode", "2"]),
    ];

    for (layers, name, extra) in renders {
        let out = site_pcb_dir.join(name);
        let mut args = vec![
            "pcb", "export", "svg",
            "--layers", layers,
            "--output", out.to_str().unwrap_or_default(),
        ];
        args.extend_from_slice(extra);
        args.push(pcb);

        match Command::new("kicad-cli").args(&args).output() {
            Ok(o) if o.status.success() => {
                eprintln!("  render: {} written", name);
            }
            _ => {
                eprintln!("  warn: failed to export {}", name);
            }
        }
    }

    // Individual layer SVGs for interactive layer viewer
    let individual_layers: &[(&str, &str)] = &[
        ("F.Cu", "layer-fcu.svg"),
        ("In1.Cu", "layer-in1.svg"),
        ("In4.Cu", "layer-in4.svg"),
        ("B.Cu", "layer-bcu.svg"),
        ("F.SilkS", "layer-fsilk.svg"),
        ("B.SilkS", "layer-bsilk.svg"),
        ("Edge.Cuts", "layer-edge.svg"),
    ];

    for (layer, filename) in individual_layers {
        let out = site_pcb_dir.join(filename);
        match Command::new("kicad-cli")
            .args([
                "pcb", "export", "svg",
                "--layers", layer,
                "--mode-single",
                "--exclude-drawing-sheet",
                "--page-size-mode", "2",
                "--output", out.to_str().unwrap_or_default(),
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
        match Command::new("kicad-cli")
            .args([
                "pcb", "render",
                "--side", side_name,
                "--width", "1600",
                "--height", "900",
                "--quality", "basic",
                "--background", "opaque",
                "--output", out.to_str().unwrap_or_default(),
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

    // GLB export for interactive 3D viewer
    let glb_out = site_pcb_dir.join("kvm-board.glb");
    match Command::new("kicad-cli")
        .args([
            "pcb", "export", "glb",
            "--output", glb_out.to_str().unwrap_or_default(),
            pcb_path.to_str().unwrap_or_default(),
        ])
        .output()
    {
        Ok(o) if o.status.success() => {
            eprintln!("  render: kvm-board.glb written");
        }
        _ => {
            eprintln!("  warn: failed to export GLB");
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

    // Look for the main project schematic (kvm-carrier.kicad_sch) which has sub-sheets
    let main_sch = hw_dir.join("kvm-carrier.kicad_sch");
    if main_sch.exists() {
        match Command::new("kicad-cli")
            .args([
                "sch", "export", "svg",
                "--exclude-drawing-sheet",
                "--no-background-color",
                "--output", sch_out.to_str().unwrap_or_default(),
                main_sch.to_str().unwrap_or_default(),
            ])
            .output()
        {
            Ok(o) if o.status.success() => {
                eprintln!("  schematics: exported from {}", main_sch.display());
            }
            Ok(o) => {
                let stderr = String::from_utf8_lossy(&o.stderr);
                eprintln!("  warn: schematic export failed: {}", stderr.lines().next().unwrap_or("unknown"));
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
                let fname = path.file_name().unwrap_or_default().to_str().unwrap_or_default();
                // Skip the main project schematic (already exported above) and backup files
                if fname == "kvm-carrier.kicad_sch" || fname.contains("backup") {
                    continue;
                }
                let _ = Command::new("kicad-cli")
                    .args([
                        "sch", "export", "svg",
                        "--exclude-drawing-sheet",
                        "--no-background-color",
                        "--output", sch_out.to_str().unwrap_or_default(),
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
        finalize_pcb(&pre_pcb, &config.design_path);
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

    let (mut placer_input, constraint_set, fixed_rotations) =
        build_placer_input(design, extents_ref);
    let mut best_score = f64::MAX;
    let mut best_round = 0;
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
        eprintln!("\n=== Round {}/{} ===", round + 1, config.rounds);

        // 1. Place
        let placer_config = PlacerConfig {
            max_iterations: config.max_iters,
            seed: config.seed + round as u64,
            ..PlacerConfig::default()
        };

        let place_start = now_unix();
        eprintln!("  placing ({} iterations)...", config.max_iters);
        let mut placer_output = place_with_inflation(&placer_input, &placer_config);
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
        if !constraint_set.edge_constraints.is_empty()
            || !constraint_set.module_pairs.is_empty()
        {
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

        progress_steps.push(serde_json::json!({
            "name": format!("R{} Legalization", round),
            "tool": "legalize",
            "status": "done",
            "started_at": legal_start,
            "completed_at": legal_end,
            "details": { "displacement_mm": legal_result.total_displacement }
        }));
        write_progress(&site_pcb, &progress_steps, "running", None, None, None);

        // 2b. SA refinement: swap-based annealing to reduce HPWL
        eprintln!("  SA refinement (5000 swap iterations)...");
        sa_refine(&mut placer_output, &placer_input, 5000);

        // 3. Apply fixed rotations from edge constraints, then apply placement
        let mut rotations = placer_output.rotations.clone();
        for (&idx, &rot) in &fixed_rotations {
            if idx < rotations.len() {
                rotations[idx] = rot;
            }
        }
        apply_placement(
            design,
            &placer_input,
            &placer_output.positions,
            &rotations,
        );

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
        finalize_pcb(&round_pcb, &config.design_path);

        // 6. Extract real pad positions from the finalized PCB
        eprintln!("  extracting pad positions from finalized PCB...");
        let pad_positions_raw = extract_pad_positions(&round_pcb, &config.design_path);

        // 7. Route using real pad positions
        let route_start = now_unix();
        eprintln!("  routing (with real pad positions)...");
        let mut routing_config = RoutingConfig {
            multilayer: true,
            ..RoutingConfig::default()
        };

        // Configure multilayer routing from design stackup
        let total_layers = design.board.layers;
        let plane_count = design
            .board
            .stackup
            .as_ref()
            .map(|st| st.iter().filter(|s| s.contains(':')).count())
            .unwrap_or(if total_layers > 2 { 2 } else { 0 });
        routing_config.num_signal_layers =
            (total_layers as usize).saturating_sub(plane_count).max(2);

        if let Some(ref stackup) = design.board.stackup {
            routing_config.signal_layers = stackup
                .iter()
                .filter(|s| !s.contains(':'))
                .cloned()
                .collect();
            if routing_config.signal_layers.is_empty() {
                routing_config.signal_layers =
                    vec!["F.Cu".to_string(), "B.Cu".to_string()];
            }
            if !routing_config.signal_layers.is_empty() {
                routing_config.stackup.layer_names = routing_config.signal_layers.clone();
                routing_config.stackup.num_layers = routing_config.signal_layers.len();
            }
        }

        routing_config.via_cost = 10.0;
        routing_config.bga_pad_nets = bga_pad_nets.clone();

        // Inject real pad positions if extraction succeeded
        if let Some(ref raw) = pad_positions_raw {
            let (pad_map, sibling_nets, diff_pairs) = parse_pad_positions(raw);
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
        } else {
            eprintln!("  warning: no pad positions extracted, routing with component centers");
        }

        let debug_dir = config.debug_dir.as_ref().map(|d| {
            let rd = d.join(format!("round_{}", round));
            let _ = std::fs::create_dir_all(&rd);
            rd
        });

        let routing_result =
            route_design_v2_with_debug(design, &routing_config, debug_dir.as_deref());

        let routes_ok = routing_result.routes.len();
        let routes_failed = routing_result.failed.len();
        let vias_count = routing_result.vias.len();

        let route_end = now_unix();
        eprintln!(
            "  routing: {} traces, {} vias, {} failed",
            routes_ok, vias_count, routes_failed,
        );

        progress_steps.push(serde_json::json!({
            "name": format!("R{} Routing", round),
            "tool": "router",
            "status": "done",
            "started_at": route_start,
            "completed_at": route_end,
            "details": { "traces": routes_ok, "vias": vias_count, "failed": routes_failed }
        }));
        write_progress(&site_pcb, &progress_steps, "running", None, None, None);

        // 7b. Apply routing result to DesignGraph so to_kicad_pcb() includes traces+vias
        design.routing = Some(designgraph::model::routing::Routing {
            traces: routing_result.routes.iter().map(|r| {
                designgraph::model::routing::Trace {
                    net: r.net_name.clone(),
                    layer: r.layer.clone(),
                    width: r.width,
                    points: r.points.clone(),
                }
            }).collect(),
            vias: routing_result.vias.iter().map(|v| {
                designgraph::model::routing::Via {
                    net: v.net_name.clone(),
                    x: v.x,
                    y: v.y,
                    diameter: v.diameter,
                    drill: v.drill,
                    layers: v.layers.clone(),
                }
            }).collect(),
        });

        // 8. Export .kicad_pcb again (now WITH routes)
        eprintln!("  exporting routed PCB to {}...", round_pcb.display());
        let pcb_text = design.to_kicad_pcb();
        if let Err(e) = std::fs::write(&round_pcb, &pcb_text) {
            eprintln!("  ERROR writing routed PCB: {e}");
        }

        // 9. Finalize again: embed footprints on the routed PCB
        eprintln!("  finalizing routed PCB...");
        finalize_pcb(&round_pcb, &config.design_path);

        // 10. DRC
        eprintln!("  running DRC...");
        let drc = run_drc(&round_pcb);
        let score = match &drc {
            Some(d) => {
                let s = score_drc(d);
                eprintln!(
                    "  DRC: {} shorts, {} unconnected, score={:.1}",
                    d.shorts, d.unconnected, s
                );
                s
            }
            None => {
                // No kicad-cli: use routing failures as proxy
                let s = (routes_failed as f64) * 1.0;
                eprintln!(
                    "  DRC: kicad-cli unavailable, proxy score={:.1} ({} unrouted)",
                    s, routes_failed
                );
                s
            }
        };

        // 10b. Write DRC progress + copy DRC results to site
        {
            let drc_val = match &drc {
                Some(d) => serde_json::json!({
                    "shorts": d.shorts,
                    "unconnected": d.unconnected,
                    "violations": d.shorts + d.unconnected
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
            let final_status = if round + 1 >= config.rounds { "done" } else { "running" };
            write_progress(
                &site_pcb,
                &progress_steps,
                final_status,
                Some(&drc_val),
                Some(best_round),
                Some(if best_score < f64::MAX { best_score } else { score }),
            );

            // Copy DRC JSON to site
            let drc_src = round_pcb.with_extension("drc.json");
            let drc_dst = site_pcb.join("drc-results.json");
            if drc_src.exists() {
                if let Err(e) = std::fs::copy(&drc_src, &drc_dst) {
                    eprintln!("  warn: failed to copy DRC results: {e}");
                }
            }

            // Generate board renders for the dev site
            generate_renders(&round_pcb, &site_pcb);

            // Export schematics on the first round only
            if round == 0 {
                export_schematics(&config.design_path, &site_pcb);
            }
        }

        // 11. Best tracking
        if score < best_score {
            best_score = score;
            best_round = round;

            // Copy best to final output
            if config.rounds > 1 {
                if let Err(e) = std::fs::copy(&round_pcb, &config.output_path) {
                    eprintln!("  warning: failed to copy best PCB: {e}");
                }
            }
        }

        let elapsed = round_start.elapsed().as_millis();
        eprintln!("  round {} done in {}ms", round + 1, elapsed);

        // 12. Feedback: adjust net weights for next round
        if round + 1 < config.rounds {
            let failed_nets = match &drc {
                Some(d) => d.failed_nets.clone(),
                None => routing_result.failed.clone(),
            };

            let net_names: Vec<String> = placer_input
                .netlist
                .nets
                .iter()
                .map(|n| n.name.clone())
                .collect();

            let weights = compute_net_weights(&net_names, &failed_nets, 1.0, 2.0);
            placer_input.net_weights = Some(weights);
        }

        round_results.push(RoundResult {
            round,
            routes_ok,
            routes_failed,
            vias: vias_count,
            drc,
            score,
            elapsed_ms: elapsed,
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
