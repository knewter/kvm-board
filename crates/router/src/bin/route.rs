use std::path::Path;
use std::process;

use designgraph::model::routing::{Routing, Trace, Via};
use designgraph::toml_parser::load_design;
use pcb_router::geometry::{CostModel, Stackup};
use pcb_router::router::{
    route_design_v2_with_debug, DirectPatchHint, NetComponentPatchHint, RoutingConfig,
};

fn json_string(value: &serde_json::Value) -> Option<String> {
    value.as_str().map(String::from)
}

fn json_f64(value: &serde_json::Value) -> Option<f64> {
    value.as_f64()
}

fn json_u8(value: &serde_json::Value) -> Option<u8> {
    value.as_u64().and_then(|v| u8::try_from(v).ok())
}

fn main() {
    let args: Vec<String> = std::env::args().collect();

    if args.len() < 2 {
        eprintln!("Usage: route <design.toml> [output.kicad_pcb]");
        process::exit(1);
    }

    let design_path = Path::new(&args[1]);
    let output_path = args.get(2).map(|s| s.as_str());

    // Optional: --positions <pcb_file> to seed component positions
    let positions_path = args
        .iter()
        .position(|a| a == "--positions")
        .and_then(|i| args.get(i + 1))
        .map(|s| Path::new(s.as_str()));

    // Optional: --pad-positions <json_file> for actual pad coordinates
    let pad_positions_path = args
        .iter()
        .position(|a| a == "--pad-positions")
        .and_then(|i| args.get(i + 1))
        .map(|s| s.as_str());

    // Optional: --debug-dir <path> for debug SVG output
    let debug_dir = args
        .iter()
        .position(|a| a == "--debug-dir")
        .and_then(|i| args.get(i + 1))
        .map(|s| std::path::PathBuf::from(s));

    // Load design
    eprintln!("Loading design from {:?}...", design_path);
    let mut design = match load_design(design_path) {
        Ok(d) => d,
        Err(e) => {
            eprintln!("Error loading design: {e}");
            process::exit(1);
        }
    };

    // Load positions from existing PCB if provided
    if let Some(pos_path) = positions_path {
        match design.load_kicad_pcb_positions(pos_path) {
            Ok(count) => eprintln!("  Loaded {count} positions from {:?}", pos_path),
            Err(e) => eprintln!("  Warning: could not load positions: {e}"),
        }
    }

    eprintln!(
        "  Board: {} ({}x{} mm, {} layers)",
        design.board.name, design.board.width, design.board.height, design.board.layers
    );
    eprintln!("  Components: {}", design.components.len());
    eprintln!("  Nets: {}", design.nets.len());

    // Route
    let multilayer = args.iter().any(|a| a == "--multilayer");
    let mut config = RoutingConfig::default();
    config.board_width = design.board.width;
    config.board_height = design.board.height;

    // Populate typed routing constraints from the DesignGraph (or use
    // defaults if the TOML doesn't have a [routing_constraints] table) and
    // apply env-var overrides on top so legacy benchmark sweeps still work.
    config.constraints = design
        .routing_constraints
        .clone()
        .unwrap_or_default()
        .apply_env_overrides();

    // Use the TOML-declared stackup and padstack catalog as one coherent
    // runtime model. Mutating only the layer names on the synthetic default
    // leaves stale padstack indices behind and can export vias to missing
    // KiCad layers.
    if design.board.stackup.is_some() {
        let design_stackup = Stackup::from_design(&design);
        if !design_stackup.layer_names.is_empty() {
            config.signal_layers = design_stackup.layer_names.clone();
            config.num_signal_layers = design_stackup.num_layers;
            config.stackup = design_stackup;
            config.cost_model = CostModel::from_stackup(&config.stackup);
        }
    }

    config.multilayer = multilayer;
    if multilayer {
        config.via_cost = 10.0;
        // Determine signal layer count from design stackup.
        // Signal layers = total layers - plane layers.
        let total_layers = design.board.layers;
        let plane_count = design
            .board
            .stackup
            .as_ref()
            .map(|st| st.iter().filter(|s| s.contains(':')).count())
            .unwrap_or(if total_layers > 2 { 2 } else { 0 });
        config.num_signal_layers = (total_layers as usize).saturating_sub(plane_count).max(2);
        // Extract signal layer names from stackup (layers without ":" are signal layers).
        if let Some(ref stackup) = design.board.stackup {
            config.signal_layers = stackup
                .iter()
                .filter(|s| !s.contains(':'))
                .cloned()
                .collect();
            if config.signal_layers.is_empty() {
                config.signal_layers = vec!["F.Cu".to_string(), "B.Cu".to_string()];
            }
        }
        eprintln!(
            "  {} layers, {} signal, {} planes, signal: {:?}",
            total_layers, config.num_signal_layers, plane_count, config.signal_layers
        );
    }

    // Optional CLI overrides for routing parameters
    let parse_arg = |name: &str| -> Option<f64> {
        args.iter()
            .position(|a| a == name)
            .and_then(|i| args.get(i + 1))
            .and_then(|s| s.parse::<f64>().ok())
    };
    if let Some(v) = parse_arg("--grid-step") {
        config.grid_step = v;
    }
    if let Some(v) = parse_arg("--via-size") {
        config.via_diameter = v;
        config.via_drill = (v / 2.0).max(0.1);
    }
    if let Some(v) = parse_arg("--via-drill") {
        config.via_drill = v;
    }
    if let Some(v) = parse_arg("--clearance") {
        config.clearance = v;
    }
    if let Some(v) = parse_arg("--trace-width") {
        config.trace_width = v;
    }
    if let Some(v) = parse_arg("--power-trace-width") {
        config.power_trace_width = v;
    }
    if let Some(v) = parse_arg("--bga-vip-size") {
        config.bga_vip_diameter = v;
    }
    if let Some(v) = parse_arg("--bga-vip-drill") {
        config.bga_vip_drill = v;
    }

    // Load pad positions if provided
    if let Some(pad_path) = pad_positions_path {
        match std::fs::read_to_string(pad_path) {
            Ok(json_str) => {
                // Parse JSON with flexible value types:
                // - Most entries: {"net": [[x,y,radius], ...]}
                // - __sibling_nets__: {"net": ["sibling1", "sibling2", ...]}
                let parsed: std::collections::HashMap<String, serde_json::Value> =
                    serde_json::from_str(&json_str).unwrap_or_default();
                let mut pad_map: std::collections::HashMap<
                    String,
                    Vec<(f64, f64, f64, f64, u8, u8, f64)>,
                > = std::collections::HashMap::new();
                let mut pad_ref_positions =
                    std::collections::HashMap::<(String, String, String), (f64, f64, u8)>::new();
                let mut sibling_nets = std::collections::HashMap::new();
                let mut diff_pairs: Vec<(String, String, f64)> = Vec::new();
                let mut pad_swap_allowed: std::collections::HashSet<String> =
                    std::collections::HashSet::new();

                if let Some(value) = parsed.get("__pad_refs__") {
                    if let Some(arr) = value.as_array() {
                        for entry in arr {
                            let Some(tuple) = entry.as_array() else {
                                continue;
                            };
                            if tuple.len() < 8 {
                                continue;
                            }
                            let parsed = (
                                json_string(&tuple[0]),
                                json_string(&tuple[1]),
                                json_string(&tuple[2]),
                                json_f64(&tuple[3]),
                                json_f64(&tuple[4]),
                                json_u8(&tuple[7]),
                            );
                            if let (
                                Some(net_name),
                                Some(ref_name),
                                Some(pad_name),
                                Some(x),
                                Some(y),
                                Some(layer),
                            ) = parsed
                            {
                                pad_ref_positions
                                    .insert((net_name, ref_name, pad_name), (x, y, layer));
                            }
                        }
                    }
                }

                for (net, value) in &parsed {
                    // Parse diff pair constraints: [[p_net, n_net, gap_mm], ...]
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
                    // Phase 1 Task 1.2: BGA escape clearance override
                    if net == "__bga_escape_clearance__" {
                        if let Some(arr) = value.as_array() {
                            if let Some(first) = arr.first().and_then(|v| v.as_array()) {
                                if let Some(clearance) = first.first().and_then(|v| v.as_f64()) {
                                    config.bga_escape_clearance = Some(clearance);
                                }
                            }
                        }
                        continue;
                    }
                    // DRC feedback from a previous placement/routing round:
                    // exact endpoint bridges and net-fragment evidence.
                    if net == "__direct_patch_hints__" {
                        if let Some(arr) = value.as_array() {
                            for entry in arr {
                                let Some(tuple) = entry.as_array() else {
                                    continue;
                                };
                                if tuple.len() < 12 {
                                    continue;
                                }
                                let parsed = (
                                    json_string(&tuple[0]),
                                    json_string(&tuple[1]),
                                    json_string(&tuple[2]),
                                    json_f64(&tuple[3]),
                                    json_f64(&tuple[4]),
                                    json_u8(&tuple[5]),
                                    json_string(&tuple[6]),
                                    json_string(&tuple[7]),
                                    json_f64(&tuple[8]),
                                    json_f64(&tuple[9]),
                                    json_u8(&tuple[10]),
                                    json_f64(&tuple[11]),
                                );
                                if let (
                                    Some(net_name),
                                    Some(a_ref),
                                    Some(a_pad),
                                    Some(ax),
                                    Some(ay),
                                    Some(alayer),
                                    Some(b_ref),
                                    Some(b_pad),
                                    Some(bx),
                                    Some(by),
                                    Some(blayer),
                                    Some(max_distance_mm),
                                ) = parsed
                                {
                                    let a = pad_ref_positions
                                        .get(&(net_name.clone(), a_ref.clone(), a_pad.clone()))
                                        .copied()
                                        .unwrap_or((ax, ay, alayer));
                                    let b = pad_ref_positions
                                        .get(&(net_name.clone(), b_ref.clone(), b_pad.clone()))
                                        .copied()
                                        .unwrap_or((bx, by, blayer));
                                    config.direct_patch_hints.push(DirectPatchHint {
                                        net_name,
                                        a_ref,
                                        a_pad,
                                        a,
                                        b_ref,
                                        b_pad,
                                        b,
                                        max_distance_mm,
                                    });
                                }
                            }
                        }
                        continue;
                    }
                    if net == "__net_component_patch_hints__" {
                        if let Some(arr) = value.as_array() {
                            for entry in arr {
                                let Some(tuple) = entry.as_array() else {
                                    continue;
                                };
                                if tuple.len() < 3 {
                                    continue;
                                }
                                let Some(net_name) = json_string(&tuple[0]) else {
                                    continue;
                                };
                                let Some(max_distance_mm) = json_f64(&tuple[1]) else {
                                    continue;
                                };
                                let Some(points) = tuple[2].as_array() else {
                                    continue;
                                };
                                let mut evidence = Vec::new();
                                for point in points {
                                    let Some(point_tuple) = point.as_array() else {
                                        continue;
                                    };
                                    if point_tuple.len() < 3 {
                                        continue;
                                    }
                                    if let (Some(x), Some(y), Some(layer)) = (
                                        json_f64(&point_tuple[0]),
                                        json_f64(&point_tuple[1]),
                                        json_u8(&point_tuple[2]),
                                    ) {
                                        evidence.push((x, y, layer));
                                    }
                                }
                                if evidence.len() >= 2 {
                                    config
                                        .net_component_patch_hints
                                        .push(NetComponentPatchHint {
                                            net_name,
                                            evidence,
                                            max_distance_mm,
                                        });
                                }
                            }
                        }
                        continue;
                    }
                    // Legacy __layer_prefs__ key is intentionally ignored —
                    // layer selection is the 3D router's job (cost-based).
                    if net == "__layer_prefs__" {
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
                    // Parse pad positions: [[x, y, half_w, half_h, layer], ...]
                    // Each pad carries rectangular dimensions + copper layer.
                    // layer: router signal-layer index, 255=all (PTH). Missing = 255.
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
                            let hh = if p.len() >= 4 {
                                p[3]
                            } else if p.len() >= 3 {
                                p[2]
                            } else {
                                0.15
                            };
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
                if !sibling_nets.is_empty() {
                    eprintln!("  Sibling net groups: {}", sibling_nets.len());
                    config.sibling_nets = Some(sibling_nets);
                }
                if !diff_pairs.is_empty() {
                    eprintln!("  Loaded {} diff pair constraints", diff_pairs.len());
                    config.diff_pairs = diff_pairs;
                }
                if !pad_swap_allowed.is_empty() {
                    eprintln!(
                        "  deprecated pad-swap configured groups: {} (P-net keys; requires KVM_PAD_SWAP_RETRY=1)",
                        pad_swap_allowed.len()
                    );
                    config.pad_swap_allowed_pairs = pad_swap_allowed;
                }
                if !config.direct_patch_hints.is_empty() {
                    eprintln!(
                        "  Loaded {} direct DRC patch hints",
                        config.direct_patch_hints.len()
                    );
                }
                if !config.net_component_patch_hints.is_empty() {
                    eprintln!(
                        "  Loaded {} component DRC patch hints",
                        config.net_component_patch_hints.len()
                    );
                }
                eprintln!(
                    "  Loaded {} nets with pad positions from {:?}",
                    pad_map.len(),
                    pad_path
                );
                config.pad_positions = Some(pad_map);
            }
            Err(e) => eprintln!("  Warning: could not read pad positions: {e}"),
        }
    }

    // Phase 7.2 / Phase 1 Task 1.5: populate bga_pad_nets by scanning
    // net pin references and checking if the referenced component has a
    // BGA footprint. The hierarchical TOML loader populates nets[].pins
    // (Vec<String> of "comp.pin" refs) rather than component.pins, so we
    // must walk nets instead of components.
    let bga_refs: std::collections::HashSet<String> = design
        .components
        .iter()
        .filter(|c| c.footprint.to_lowercase().contains("bga"))
        .map(|c| c.ref_.clone())
        .collect();
    let mut bga_pad_nets = std::collections::HashSet::<String>::new();
    if !bga_refs.is_empty() {
        for net in &design.nets {
            for pin_ref in &net.pins {
                // pin_ref looks like "hdmi.U5.D1" or "R4.1" — strip the
                // trailing ".<pin>" to get the component ref, then match
                // against bga_refs.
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
        "  Detected {} BGA pad nets (from {} BGA components)",
        bga_pad_nets.len(),
        bga_refs.len()
    );
    config.bga_pad_nets = bga_pad_nets;

    eprintln!("Routing with clearance={} mm, trace_width={} mm, max_iterations={}, multilayer={}, grid_step={}...",
        config.clearance, config.trace_width, config.max_iterations, config.multilayer, config.grid_step);

    let result = route_design_v2_with_debug(&design, &config, debug_dir.as_deref());

    // Summary
    eprintln!("\n--- Routing Summary ---");
    eprintln!("  Iterations: {}", result.iterations);
    eprintln!("  Routed: {} trace segments", result.routes.len());
    eprintln!("  Vias: {}", result.vias.len());
    eprintln!("  Failed: {} nets", result.failed.len());

    if !result.failed.is_empty() {
        eprintln!("  Failed nets:");
        for name in &result.failed {
            eprintln!("    - {name}");
        }
    }

    if let Some(debug_dir) = debug_dir.as_deref() {
        if let Err(err) = std::fs::create_dir_all(debug_dir) {
            eprintln!(
                "  Warning: could not create debug dir {:?}: {err}",
                debug_dir
            );
        } else {
            let summary = serde_json::json!({
                "iterations": result.iterations,
                "trace_segments": result.routes.len(),
                "vias": result.vias.len(),
                "failed": result.failed.len(),
                "failed_nets": &result.failed,
                "blocker_oracle": result.blocker_oracle.to_json(),
                "event_records": result.event_records.iter().map(|record| {
                    serde_json::json!({
                        "net": &record.net_name,
                        "kind": format!("{:?}", record.kind),
                        "stage": &record.stage,
                        "detail": &record.detail,
                        "location": record.location.map(|(x, y, layer)| {
                            serde_json::json!({"x": x, "y": y, "layer": layer})
                        }),
                        "blockers": &record.blockers,
                    })
                }).collect::<Vec<_>>(),
            });
            let path = debug_dir.join("route-summary.json");
            match serde_json::to_string_pretty(&summary) {
                Ok(json) => {
                    if let Err(err) = std::fs::write(&path, json) {
                        eprintln!("  Warning: could not write {:?}: {err}", path);
                    }
                }
                Err(err) => eprintln!("  Warning: could not serialize route summary: {err}"),
            }
        }
    }

    // Write routes back to the design graph
    let traces: Vec<Trace> = result
        .routes
        .iter()
        .map(|r| Trace {
            net: r.net_name.clone(),
            layer: r.layer.clone(),
            width: r.width,
            points: r.points.clone(),
        })
        .collect();

    let vias: Vec<Via> = result
        .vias
        .iter()
        .map(|v| Via {
            net: v.net_name.clone(),
            x: v.x,
            y: v.y,
            diameter: v.diameter,
            drill: v.drill,
            layers: (v.layers.0.clone(), v.layers.1.clone()),
        })
        .collect();

    design.routing = Some(Routing { traces, vias });

    // F2: Emit a BGA_ESCAPE net class so KiCad DRC respects the tight
    // microvia clearance used by the router's BGA fanout. Without this,
    // KiCad applies the board-default 0.15 mm and flags every microvia as
    // a clearance violation even though the router placed them legally.
    if !config.bga_pad_nets.is_empty() {
        let mut bga_nets: Vec<String> = config.bga_pad_nets.iter().cloned().collect();
        bga_nets.sort();
        design.board.net_classes.push(designgraph::model::NetClass {
            name: "BGA_ESCAPE".to_string(),
            description: Some("Tight-clearance class for BGA microvia escape".to_string()),
            clearance: config.bga_escape_clearance.unwrap_or(0.09),
            trace_width: 0.1,
            via_dia: 0.25,
            via_drill: 0.15,
            uvia_dia: Some(0.25),
            uvia_drill: Some(0.15),
            nets: bga_nets,
        });
        eprintln!(
            "  Emitting BGA_ESCAPE net class with {} nets (clearance {} mm)",
            config.bga_pad_nets.len(),
            config.bga_escape_clearance.unwrap_or(0.09)
        );
    }

    // Export
    if let Some(out_path) = output_path {
        let pcb = design.to_kicad_pcb();
        match std::fs::write(out_path, &pcb) {
            Ok(()) => eprintln!("Wrote {out_path} ({} bytes)", pcb.len()),
            Err(e) => {
                eprintln!("Error writing output: {e}");
                process::exit(1);
            }
        }
    } else {
        // Write to stdout
        print!("{}", design.to_kicad_pcb());
    }
}
