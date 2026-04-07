use std::path::Path;
use std::process;

use designgraph::toml_parser::load_design;
use designgraph::model::routing::{Routing, Trace, Via};
use pcb_router::router::{route_design, RoutingConfig};

fn main() {
    let args: Vec<String> = std::env::args().collect();

    if args.len() < 2 {
        eprintln!("Usage: route <design.toml> [output.kicad_pcb]");
        process::exit(1);
    }

    let design_path = Path::new(&args[1]);
    let output_path = args.get(2).map(|s| s.as_str());

    // Optional: --positions <pcb_file> to seed component positions
    let positions_path = args.iter()
        .position(|a| a == "--positions")
        .and_then(|i| args.get(i + 1))
        .map(|s| Path::new(s.as_str()));

    // Optional: --pad-positions <json_file> for actual pad coordinates
    let pad_positions_path = args.iter()
        .position(|a| a == "--pad-positions")
        .and_then(|i| args.get(i + 1))
        .map(|s| s.as_str());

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
    config.multilayer = multilayer;
    if multilayer {
        config.via_cost = 10.0; // moderate — use vias when needed but don't overuse
    }

    // Optional: --grid-step <mm>
    if let Some(gs) = args.iter()
        .position(|a| a == "--grid-step")
        .and_then(|i| args.get(i + 1))
        .and_then(|s| s.parse::<f64>().ok())
    {
        config.grid_step = gs;
    }

    // Load pad positions if provided
    if let Some(pad_path) = pad_positions_path {
        match std::fs::read_to_string(pad_path) {
            Ok(json_str) => {
                // Parse JSON: {"net_name": [[x1,y1,radius], [x2,y2,radius], ...], ...}
                // radius (3rd element) is optional — defaults to 0.0 if absent.
                let parsed: std::collections::HashMap<String, Vec<Vec<f64>>> =
                    serde_json::from_str(&json_str).unwrap_or_default();
                let mut pad_map = std::collections::HashMap::new();
                let mut pad_radii = std::collections::HashMap::new();
                for (net, positions) in parsed {
                    let pts: Vec<(f64, f64)> = positions.iter()
                        .filter(|p| p.len() >= 2)
                        .map(|p| (p[0], p[1]))
                        .collect();
                    // Extract max pad radius for this net (used for blocking zone calc).
                    let max_radius: f64 = positions.iter()
                        .filter_map(|p| if p.len() >= 3 { Some(p[2]) } else { None })
                        .fold(0.0f64, f64::max);
                    if max_radius > 0.0 {
                        pad_radii.insert(net.clone(), max_radius);
                    }
                    // Signal nets need 2+ pads for routing endpoints.
                    // Obstacle entries (__pth_obstacle__, __pad_obstacle__) may have 1 pad.
                    if pts.len() >= 2 || net.starts_with("__") {
                        pad_map.insert(net, pts);
                    }
                }
                // Store pad radii in config for the grid router to use.
                config.pad_radii = Some(pad_radii);
                eprintln!("  Loaded {} nets with pad positions from {:?}", pad_map.len(), pad_path);
                config.pad_positions = Some(pad_map);
            }
            Err(e) => eprintln!("  Warning: could not read pad positions: {e}"),
        }
    }

    eprintln!("Routing with clearance={} mm, trace_width={} mm, max_iterations={}, multilayer={}, grid_step={}...",
        config.clearance, config.trace_width, config.max_iterations, config.multilayer, config.grid_step);

    let result = route_design(&design, &config);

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

    // Write routes back to the design graph
    let traces: Vec<Trace> = result.routes.iter().map(|r| Trace {
        net: r.net_name.clone(),
        layer: r.layer.clone(),
        width: r.width,
        points: r.points.clone(),
    }).collect();

    let vias: Vec<Via> = result.vias.iter().map(|v| Via {
        net: v.net_name.clone(),
        x: v.x,
        y: v.y,
        diameter: v.diameter,
        drill: v.drill,
        layers: (v.layers.0.clone(), v.layers.1.clone()),
    }).collect();

    design.routing = Some(Routing {
        traces,
        vias,
    });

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
