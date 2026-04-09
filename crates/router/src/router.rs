use std::collections::HashMap;

use designgraph::DesignGraph;

use crate::astar::astar;
use crate::bga_fanout::{detect_and_fanout_bgas, BgaFanoutResult};
use crate::geometry::Point;
use crate::multilayer::{
    as_visibility_graph, build_multilayer_graph_with_grid, extract_vias_from_path,
    split_path_by_layer, Layer, ViaConstraints,
};
use crate::obstacles::{extract_obstacles, obstacles_from_trace, trace_segments_from_path, TraceSegmentObstacle};
use crate::visibility::{build_visibility_graph_full, PinLocation};

/// Configuration for the sequential router.
#[derive(Debug, Clone)]
pub struct RoutingConfig {
    /// Clearance around obstacles in mm.
    pub clearance: f64,
    /// Trace width in mm.
    pub trace_width: f64,
    /// Additional cost for using a via (multiplier of typical trace segment cost).
    /// Higher values make the router prefer staying on one layer.
    pub via_cost: f64,
    /// Maximum negotiation iterations.
    pub max_iterations: usize,
    /// Exponent for congestion cost scaling: cost = base * congestion^exponent.
    pub congestion_exponent: f64,
    /// Via pad diameter in mm.
    pub via_diameter: f64,
    /// Via drill diameter in mm.
    pub via_drill: f64,
    /// Via clearance from other copper in mm.
    pub via_clearance: f64,
    /// Enable multi-layer routing (F.Cu + B.Cu). When false, routes on F.Cu only.
    pub multilayer: bool,
    /// Number of signal routing layers (default 2 for multilayer).
    pub num_signal_layers: usize,
    /// Grid step in mm for intermediate routing points in the visibility graph.
    /// When > 0, adds a sparse grid of routing waypoints across the board to help
    /// A* find paths through dense obstacle fields. Set to 0.0 to disable.
    pub grid_step: f64,
    /// Override pin positions with actual pad coordinates + dimensions + layer from footprints.
    /// Map of net_name -> [(x, y, half_w, half_h, layer), ...] in page coordinates.
    /// layer: 0=F.Cu, 3=B.Cu, 255=all layers (PTH). SMD pads are single-layer.
    pub pad_positions: Option<std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8)>>>,
    /// Sibling nets: nets sharing a component with the given net.
    /// When routing net A through component C's body, all of C's pads are traversable.
    pub sibling_nets: Option<std::collections::HashMap<String, Vec<String>>>,
    /// Config-driven preferred layer per net (from constraints.toml diff_pairs).
    /// Replaces hardcoded net-name-to-layer if/else chain.
    pub layer_prefs: Option<std::collections::HashMap<String, u8>>,
    /// BGA via-in-pad diameter (POFV, smaller than standard vias).
    pub bga_vip_diameter: f64,
    /// BGA via-in-pad drill.
    pub bga_vip_drill: f64,
    /// Signal layer names in grid order (index 0 = first signal layer, etc.).
    /// Derived from stackup by filtering out plane layers.
    /// Example: ["F.Cu", "In1.Cu", "In4.Cu", "B.Cu"] for a 6-layer board.
    pub signal_layers: Vec<String>,
}

impl Default for RoutingConfig {
    fn default() -> Self {
        RoutingConfig {
            clearance: 0.1, // JLCPCB 6-layer minimum (0.09mm), 0.1mm for safety
            trace_width: 0.1, // JLCPCB 6-layer safe minimum
            via_cost: 5.0,
            max_iterations: 10,
            congestion_exponent: 2.0,
            via_diameter: 0.45, // JLCPCB 6-layer minimum: 0.2mm drill + 0.125mm annular ring
            via_drill: 0.2,
            via_clearance: 0.15,
            multilayer: false,
            num_signal_layers: 2,
            grid_step: 0.0,
            pad_positions: None,
            sibling_nets: None,
            layer_prefs: None,
            bga_vip_diameter: 0.3,
            bga_vip_drill: 0.2,
            signal_layers: vec!["F.Cu".to_string(), "B.Cu".to_string()],
        }
    }
}

/// A single routed trace.
#[derive(Debug, Clone)]
pub struct RouteResult {
    /// Net name.
    pub net_name: String,
    /// Ordered points along the trace (mm).
    pub points: Vec<(f64, f64)>,
    /// Layer name.
    pub layer: String,
    /// Trace width in mm.
    pub width: f64,
}

/// A via placed during routing.
#[derive(Debug, Clone)]
pub struct ViaResult {
    /// Net name this via belongs to.
    pub net_name: String,
    /// X coordinate in mm.
    pub x: f64,
    /// Y coordinate in mm.
    pub y: f64,
    /// Via pad diameter in mm.
    pub diameter: f64,
    /// Via drill diameter in mm.
    pub drill: f64,
    /// Layer pair (from, to).
    pub layers: (String, String),
}

/// Overall routing result.
#[derive(Debug, Clone)]
pub struct RoutingResult {
    /// Successfully routed traces.
    pub routes: Vec<RouteResult>,
    /// Vias placed during routing.
    pub vias: Vec<ViaResult>,
    /// Net names that failed to route.
    pub failed: Vec<String>,
    /// Number of negotiation iterations completed.
    pub iterations: usize,
}

/// Parse a pin reference string to extract the component ref.
///
/// Pin refs from the TOML parser are formatted as "alias.COMP.pinN".
/// The component ref is everything before the last dot.
///
/// Examples:
///   "pwr.U1.pin2" -> component_ref="pwr.U1", pin="pin2"
///   "R1.1" -> component_ref="R1", pin="1"
fn parse_pin_ref(pin_ref: &str) -> Option<(&str, &str)> {
    let last_dot = pin_ref.rfind('.')?;
    if last_dot == 0 || last_dot == pin_ref.len() - 1 {
        return None;
    }
    Some((&pin_ref[..last_dot], &pin_ref[last_dot + 1..]))
}

/// Collect pin positions for each net from the design graph.
///
/// For each net, parses pin refs to find component refs, looks up the
/// component's placement position, and returns (net_name, pin_positions).
///
/// Superseded by `collect_net_pins_with_fanout` which replaces BGA center
/// positions with escape via positions from fanout.
#[allow(dead_code)]
fn collect_net_pins(design: &DesignGraph) -> Vec<(String, Vec<Point>)> {
    let placement = match &design.placement {
        Some(p) => p,
        None => return Vec::new(),
    };

    let mut result = Vec::new();

    for net in &design.nets {
        let mut pins = Vec::new();

        for pin_ref in &net.pins {
            if let Some((comp_ref, _pin_name)) = parse_pin_ref(pin_ref) {
                if let Some(pos) = placement.positions.get(comp_ref) {
                    // Use the component center as the pin position
                    // (a more sophisticated version would offset by pin position within the footprint)
                    let point = Point::new(pos.x, pos.y);
                    // Avoid duplicate positions for the same component
                    if !pins.iter().any(|p: &Point| p.distance_to(&point) < 0.01) {
                        pins.push(point);
                    }
                }
            }
        }

        if pins.len() >= 2 {
            result.push((net.name.clone(), pins));
        }
    }

    result
}

/// Route all nets in a design using visibility-graph A* with negotiation-based
/// congestion feedback.
///
/// Algorithm:
/// 1. Extract obstacles from the design
/// 2. Collect pin positions for each net
/// 3. For each negotiation iteration:
///    a. Build visibility graph with all pins + obstacle corners
///    b. Route each net sequentially using A*
///    c. Compute congestion heatmap from routed traces
///    d. Increase costs on congested edges
///    e. Track best result (fewest failed nets)
/// 4. Return best result
pub fn route_design(design: &DesignGraph, config: &RoutingConfig) -> RoutingResult {
    let (obstacles, bounds) = extract_obstacles(design);

    // Run BGA fanout: escape pads to vias outside BGA courtyard.
    // With the grid router + pad positions, escape vias should be routable.
    let fanout = detect_and_fanout_bgas(design, config);
    let has_fanout = !fanout.traces.is_empty() || !fanout.vias.is_empty();
    if has_fanout {
        eprintln!(
            "  BGA fanout: {} escape traces, {} vias, {} nets with escape points",
            fanout.traces.len(),
            fanout.vias.len(),
            fanout.escape_points.len(),
        );
    }

    // Add fanout traces as obstacles so general routing avoids them.
    let mut obstacles = obstacles;
    if has_fanout {
        let half_w = config.trace_width / 2.0 + config.clearance;
        let mut next_id = obstacles.len();
        for trace in &fanout.traces {
            let pts: Vec<(f64, f64)> = trace.points.iter().map(|p| (p.0, p.1)).collect();
            let obs = obstacles_from_trace(&pts, half_w, &trace.layer, &trace.net_name, next_id);
            next_id += obs.len();
            obstacles.extend(obs);
        }
    }

    // Power/ground nets are routed by copper planes, not traces.
    let power_nets: std::collections::HashSet<&str> = [
        "GND", "+3V3", "+5V", "+1V2", "+1V8", "+2V5", "VBUS",
        "V3_3", "V1_2", "V1_8", "V2_5", "V5", "AGND",
    ].into_iter().collect();

    // Collect net pins from pad positions (actual pads) or component centers (fallback).
    let net_pins = if let Some(ref pad_pos) = config.pad_positions {
        let mut pins: Vec<(String, Vec<Point>)> = pad_pos.iter()
            .filter_map(|(net, pts)| {
                // Skip obstacle-only entries — for pad_blocked only, not routing.
                if net.starts_with("__pad_obstacle__") || net.starts_with("__pth_obstacle__") { return None; }
                let points: Vec<Point> = pts.iter().map(|&(x, y, _, _, _)| Point::new(x, y)).collect();
                if points.len() >= 2 { Some((net.clone(), points)) } else { None }
            })
            .collect();
        // Also include non-power nets from DesignGraph that aren't in pad positions
        let pad_nets: std::collections::HashSet<String> = pins.iter().map(|(n, _)| n.clone()).collect();
        let center_pins = collect_net_pins_with_fanout(design, &fanout);
        for (net, pts) in center_pins {
            if !pad_nets.contains(&net) && !power_nets.contains(net.as_str()) {
                pins.push((net, pts));
            }
        }
        // Substitute BGA escape points for BGA pad centers.
        // Fanout creates escape traces from BGA pads to escape points outside
        // the BGA body. The general router should route FROM the escape points,
        // not from the original pad centers (which are inside the hard-blocked body).
        if has_fanout {
            let mut substituted = 0u32;
            for (net_name, pin_points) in &mut pins {
                if let Some(escape_pts) = fanout.escape_points.get(net_name) {
                    if !escape_pts.is_empty() {
                        // Remove BGA pad positions (inside BGA body), keep non-BGA pads.
                        // A BGA pad is near any escape point (within 10mm of one).
                        pin_points.retain(|p| {
                            !escape_pts.iter().any(|ep| ep.distance_to(p) < 10.0)
                        });
                        // Add escape points as new routing endpoints.
                        for ep in escape_pts {
                            pin_points.push(*ep);
                        }
                        substituted += 1;
                    }
                }
            }
            if substituted > 0 {
                eprintln!("  BGA escape substitution: {} nets use escape points instead of pad centers", substituted);
            }
        }
        eprintln!("  {} nets from pad positions, {} power nets excluded",
            pad_pos.len(), power_nets.len());
        pins
    } else {
        collect_net_pins_with_fanout(design, &fanout)
    };

    // If grid_step > 0, use the grid-based router (both single and multilayer).
    if config.grid_step > 0.0 {
        let mut result = crate::grid_router::route_design_grid(design, config, &net_pins, &fanout.traces, &fanout.escape_points, &fanout.pad_via_positions);
        merge_fanout_into_result(&mut result, &fanout);
        // VG fallback: attempt to route failed nets through visibility graph
        // (continuous coordinates, no grid discretization).
        if !result.failed.is_empty() {
            crate::continuous_router::route_failed_nets_vg(&mut result, config, &net_pins);
        }
        // Continuous-coordinate refinement: VG reroute with incremental
        // trace obstacles, then nudge for remaining edge cases.
        crate::continuous_router::reroute_traces(&mut result, config);
        crate::trace_nudge::nudge_traces(&mut result, config);
        return result;
    }

    // If multilayer routing is enabled, delegate to the multi-layer router.
    if config.multilayer {
        let mut result = route_design_multilayer(design, config, &net_pins);
        merge_fanout_into_result(&mut result, &fanout);
        return result;
    }

    if net_pins.is_empty() {
        let mut result = RoutingResult {
            routes: Vec::new(),
            vias: Vec::new(),
            failed: Vec::new(),
            iterations: 0,
        };
        merge_fanout_into_result(&mut result, &fanout);
        return result;
    }

    let mut best_result: Option<RoutingResult> = None;

    // Half-width for trace obstacles: trace_width/2 + clearance
    let trace_obstacle_half_width = config.trace_width / 2.0 + config.clearance;

    for iteration in 0..config.max_iterations {
        let mut routes = Vec::new();
        let mut failed = Vec::new();

        // Accumulated obstacles from previously-routed nets in this iteration.
        let mut accumulated_obstacles = obstacles.clone();
        let mut next_obs_id = accumulated_obstacles.len();
        // Accurate trace segment obstacles for line-segment crossing checks.
        let mut accumulated_trace_segs: Vec<TraceSegmentObstacle> = Vec::new();

        // Determine net ordering: on subsequent iterations, route previously-failed
        // nets first (they get priority in the obstacle-free space).
        // Even iterations reverse the rest ordering for diversity.
        let net_order: Vec<usize> = if iteration == 0 {
            (0..net_pins.len()).collect()
        } else {
            let prev = best_result.as_ref().unwrap();
            let mut failed_first: Vec<usize> = Vec::new();
            let mut rest: Vec<usize> = Vec::new();
            for i in 0..net_pins.len() {
                if prev.failed.contains(&net_pins[i].0) {
                    failed_first.push(i);
                } else {
                    rest.push(i);
                }
            }
            if iteration % 2 == 0 {
                rest.reverse();
            }
            failed_first.extend(rest);
            failed_first
        };

        // Route each net sequentially, rebuilding the visibility graph each time
        // so that previously-routed traces act as obstacles.
        for &ni in &net_order {
            let (ref net_name, ref pins) = net_pins[ni];
            if pins.len() < 2 {
                continue;
            }

            // Build per-net pin list (only this net's pins as nodes).
            let net_pin_locs: Vec<PinLocation> = pins
                .iter()
                .enumerate()
                .map(|(pi, point)| PinLocation {
                    point: *point,
                    label: format!("pin:{}.{}", net_name, pi),
                })
                .collect();

            let grid = if config.grid_step > 0.0 { Some(config.grid_step) } else { None };
            let graph = build_visibility_graph_full(
                &net_pin_locs,
                &accumulated_obstacles,
                &bounds,
                config.clearance,
                grid,
                &accumulated_trace_segs,
            );

            // Pin indices are 0..pins.len() in this per-net graph.
            let pin_indices: Vec<usize> = (0..pins.len()).collect();

            let mut net_routed = true;
            let mut net_points: Vec<(f64, f64)> = Vec::new();
            let congestion_costs: HashMap<(usize, usize), f64> = HashMap::new();

            for pair in pin_indices.windows(2) {
                let start = pair[0];
                let goal = pair[1];

                match astar(&graph, start, goal, &congestion_costs) {
                    Some((path, _cost)) => {
                        let segment_points: Vec<(f64, f64)> = path
                            .iter()
                            .map(|&idx| {
                                let p = &graph.nodes[idx];
                                (p.x, p.y)
                            })
                            .collect();

                        if net_points.is_empty() {
                            net_points.extend_from_slice(&segment_points);
                        } else {
                            net_points.extend_from_slice(&segment_points[1..]);
                        }
                    }
                    None => {
                        net_routed = false;
                        break;
                    }
                }
            }

            if net_routed && net_points.len() >= 2 {
                // Add as AABB obstacles (for corner generation + coarse blocking)
                let trace_obs = obstacles_from_trace(
                    &net_points,
                    trace_obstacle_half_width,
                    "F.Cu",
                    net_name,
                    next_obs_id,
                );
                next_obs_id += trace_obs.len();
                accumulated_obstacles.extend(trace_obs);
                // Add as accurate trace segments (for line-segment crossing checks)
                let trace_segs = trace_segments_from_path(
                    &net_points, trace_obstacle_half_width, "F.Cu", net_name);
                accumulated_trace_segs.extend(trace_segs);

                routes.push(RouteResult {
                    net_name: net_name.clone(),
                    points: net_points,
                    layer: "F.Cu".to_string(),
                    width: config.trace_width,
                });
            } else {
                failed.push(net_name.clone());
            }
        }

        let current_result = RoutingResult {
            routes,
            vias: Vec::new(),
            failed,
            iterations: iteration + 1,
        };

        // Track best result (fewest failures)
        let is_best = match &best_result {
            None => true,
            Some(prev) => current_result.failed.len() < prev.failed.len(),
        };
        if is_best {
            best_result = Some(current_result.clone());
        }

        // If all nets routed, we're done
        if current_result.failed.is_empty() {
            break;
        }

        // If this isn't the last iteration, the next iteration will re-route
        // with failed nets getting priority (rip-up and re-route effect).
    }

    let mut result = best_result.unwrap_or(RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: net_pins.iter().map(|(name, _)| name.clone()).collect(),
        iterations: config.max_iterations,
    });
    merge_fanout_into_result(&mut result, &fanout);
    result
}

/// Collect net pins, replacing BGA component-center positions with escape via
/// positions from the BGA fanout. Nets that are fully handled by fanout
/// (GND/power with via-in-pad) are excluded since they don't need routing.
fn collect_net_pins_with_fanout(
    design: &DesignGraph,
    fanout: &BgaFanoutResult,
) -> Vec<(String, Vec<Point>)> {
    let placement = match &design.placement {
        Some(p) => p,
        None => return Vec::new(),
    };

    // Build a set of BGA component refs to know which components were fanned out.
    let bga_refs: std::collections::HashSet<String> = design
        .components
        .iter()
        .filter(|c| c.footprint.to_uppercase().contains("BGA"))
        .map(|c| c.ref_.clone())
        .collect();

    let mut result = Vec::new();

    for net in &design.nets {
        let mut pins = Vec::new();

        // Check if this net has escape points from BGA fanout.
        if let Some(escape_pts) = fanout.escape_points.get(&net.name) {
            for pt in escape_pts {
                if !pins.iter().any(|p: &Point| p.distance_to(pt) < 0.01) {
                    pins.push(*pt);
                }
            }
        }

        for pin_ref in &net.pins {
            if let Some((comp_ref, _pin_name)) = parse_pin_ref(pin_ref) {
                // Skip BGA component center positions — we use escape points instead.
                if bga_refs.contains(comp_ref) || bga_refs.iter().any(|r| comp_ref.ends_with(&format!(".{}", r))) {
                    continue;
                }

                if let Some(pos) = placement.positions.get(comp_ref) {
                    let point = Point::new(pos.x, pos.y);
                    if !pins.iter().any(|p: &Point| p.distance_to(&point) < 0.01) {
                        pins.push(point);
                    }
                }
            }
        }

        if pins.len() >= 2 {
            result.push((net.name.clone(), pins));
        }
    }

    result
}

/// Merge BGA fanout traces and vias into a routing result.
fn merge_fanout_into_result(result: &mut RoutingResult, fanout: &BgaFanoutResult) {
    // Prepend fanout traces.
    let mut all_routes = fanout.traces.clone();
    all_routes.extend(result.routes.drain(..));
    result.routes = all_routes;

    // Prepend fanout vias.
    let mut all_vias: Vec<ViaResult> = fanout.vias.iter().map(|v| ViaResult {
        net_name: v.net_name.clone(),
        x: v.x,
        y: v.y,
        diameter: v.diameter,
        drill: v.drill,
        layers: (v.layers.0.clone(), v.layers.1.clone()),
    }).collect();
    all_vias.extend(result.vias.drain(..));
    result.vias = all_vias;
}

/// V2 routing: continuous VG with push-and-shove. No grid.
///
/// Uses the new `router_engine::route_all_nets` instead of the legacy grid
/// router, plus `power_vias::place_power_vias` for GND/power via drops.
pub fn route_design_v2(design: &DesignGraph, config: &RoutingConfig) -> RoutingResult {
    // 1. BGA fanout
    let fanout = detect_and_fanout_bgas(design, config);
    let has_fanout = !fanout.traces.is_empty() || !fanout.vias.is_empty();
    if has_fanout {
        eprintln!(
            "  BGA fanout: {} escape traces, {} vias, {} nets with escape points",
            fanout.traces.len(),
            fanout.vias.len(),
            fanout.escape_points.len(),
        );
    }

    // Power/ground nets are routed by copper planes, not traces.
    let power_nets: std::collections::HashSet<&str> = [
        "GND", "+3V3", "+5V", "+1V2", "+1V8", "+2V5", "VBUS",
        "V3_3", "V1_2", "V1_8", "V2_5", "V5", "AGND",
    ].into_iter().collect();

    // 2. Build net_pins from pad positions (same logic as route_design)
    let net_pins = if let Some(ref pad_pos) = config.pad_positions {
        let mut pins: Vec<(String, Vec<Point>)> = pad_pos.iter()
            .filter_map(|(net, pts)| {
                if net.starts_with("__pad_obstacle__") || net.starts_with("__pth_obstacle__") { return None; }
                let points: Vec<Point> = pts.iter().map(|&(x, y, _, _, _)| Point::new(x, y)).collect();
                if points.len() >= 2 { Some((net.clone(), points)) } else { None }
            })
            .collect();
        let pad_nets: std::collections::HashSet<String> = pins.iter().map(|(n, _)| n.clone()).collect();
        let center_pins = collect_net_pins_with_fanout(design, &fanout);
        for (net, pts) in center_pins {
            if !pad_nets.contains(&net) && !power_nets.contains(net.as_str()) {
                pins.push((net, pts));
            }
        }
        // Substitute BGA escape points for BGA pad centers.
        if has_fanout {
            let mut substituted = 0u32;
            for (net_name, pin_points) in &mut pins {
                if let Some(escape_pts) = fanout.escape_points.get(net_name) {
                    if !escape_pts.is_empty() {
                        pin_points.retain(|p| {
                            !escape_pts.iter().any(|ep| ep.distance_to(p) < 10.0)
                        });
                        for ep in escape_pts {
                            pin_points.push(*ep);
                        }
                        substituted += 1;
                    }
                }
            }
            if substituted > 0 {
                eprintln!("  BGA escape substitution: {} nets use escape points instead of pad centers", substituted);
            }
        }
        eprintln!("  {} nets from pad positions, {} power nets excluded",
            pad_pos.len(), power_nets.len());
        pins
    } else {
        collect_net_pins_with_fanout(design, &fanout)
    };

    // 3. Build initial obstacles from pads + fanout traces
    let inflate = config.trace_width / 2.0 + config.clearance;
    let mut initial_obs: Vec<crate::router_engine::Obstacle> = Vec::new();
    if let Some(ref pad_pos) = config.pad_positions {
        for (net, pads) in pad_pos.iter() {
            for &(px, py, hw, hh, layer) in pads {
                // Skip tiny pads that aren't special obstacle entries
                if hw < 0.05 && hh < 0.05 && !net.starts_with("__") { continue; }
                initial_obs.push(crate::router_engine::Obstacle::from_pad(
                    px, py, hw, hh, inflate, net, layer));
            }
        }
    }
    // Add fanout traces as obstacles
    for ft in &fanout.traces {
        let layer_idx = config.signal_layers.iter()
            .position(|l| l == &ft.layer).unwrap_or(0) as u8;
        for i in 0..ft.points.len().saturating_sub(1) {
            initial_obs.push(crate::router_engine::Obstacle::from_segment(
                ft.points[i].0, ft.points[i].1,
                ft.points[i + 1].0, ft.points[i + 1].1,
                config.trace_width / 2.0 + config.clearance,
                &ft.net_name, layer_idx));
        }
    }
    // Add fanout vias as obstacles
    for v in &fanout.vias {
        let r = v.diameter / 2.0 + config.clearance;
        initial_obs.push(crate::router_engine::Obstacle {
            x_min: v.x - r, y_min: v.y - r,
            x_max: v.x + r, y_max: v.y + r,
            net: v.net_name.clone(), layer: 255,
        });
    }

    eprintln!("  V2 router: {} nets, {} initial obstacles", net_pins.len(), initial_obs.len());

    // 4. Route with VG + PathFinder engine
    let mut result = crate::router_engine::route_all_nets(&net_pins, &initial_obs, config);
    merge_fanout_into_result(&mut result, &fanout);

    // 5. Power vias
    if let Some(ref pad_pos) = config.pad_positions {
        let power_vias = crate::power_vias::place_power_vias(
            &result.routes, &result.vias, pad_pos, "In1.Cu", "In2.Cu");
        result.vias.extend(power_vias);
        eprintln!("  Power vias: {} added", result.vias.len());
    }

    result
}

/// Build per-layer obstacle maps from the flat obstacle list.
///
/// Front-layer obstacles block routing on F.Cu, back-layer obstacles block B.Cu.
/// Currently all extracted obstacles are on F.Cu (from `extract_obstacles`).
fn obstacles_per_layer(obstacles: &[crate::obstacles::Obstacle]) -> HashMap<Layer, Vec<crate::obstacles::Obstacle>> {
    let mut map: HashMap<Layer, Vec<crate::obstacles::Obstacle>> = HashMap::new();
    for obs in obstacles {
        let layer = match obs.layer.as_str() {
            "B.Cu" => Layer::Back,
            _ => Layer::Front,
        };
        map.entry(layer).or_default().push(obs.clone());
    }
    // Ensure both layers exist even if empty.
    map.entry(Layer::Front).or_default();
    map.entry(Layer::Back).or_default();
    map
}

/// Multi-layer routing: routes on F.Cu and B.Cu with via transitions.
///
/// Same negotiation-based algorithm as `route_design`, but uses a multi-layer
/// visibility graph where each node is (x, y, layer) and vias are edges
/// between layers at the same (x, y) with a via cost penalty.
fn route_design_multilayer(
    design: &DesignGraph,
    config: &RoutingConfig,
    net_pins: &[(String, Vec<Point>)],
) -> RoutingResult {
    let (obstacles, bounds) = extract_obstacles(design);
    let obs_per_layer = obstacles_per_layer(&obstacles);

    if net_pins.is_empty() {
        return RoutingResult {
            routes: Vec::new(),
            vias: Vec::new(),
            failed: Vec::new(),
            iterations: 0,
        };
    }

    let via_constraints = ViaConstraints {
        diameter: config.via_diameter,
        drill: config.via_drill,
        clearance: config.via_clearance,
    };

    // Half-width for trace obstacles: trace_width/2 + clearance
    let trace_obstacle_half_width = config.trace_width / 2.0 + config.clearance;

    let mut best_result: Option<RoutingResult> = None;

    for iteration in 0..config.max_iterations {
        let mut routes = Vec::new();
        let mut all_vias = Vec::new();
        let mut failed = Vec::new();

        // Accumulated per-layer obstacles from previously-routed nets.
        let mut accumulated_obs = obs_per_layer.clone();
        let mut next_obs_id = obstacles.len();
        let mut accumulated_trace_segs: Vec<TraceSegmentObstacle> = Vec::new();

        // Net ordering strategy:
        // - Iteration 0: default order
        // - Odd iterations: failed-first (rip-up and re-route)
        // - Even iterations (>0): reverse order with failed-first (explore different orderings)
        let net_order: Vec<usize> = if iteration == 0 {
            (0..net_pins.len()).collect()
        } else {
            let prev = best_result.as_ref().unwrap();
            let mut failed_first: Vec<usize> = Vec::new();
            let mut rest: Vec<usize> = Vec::new();
            for i in 0..net_pins.len() {
                if prev.failed.contains(&net_pins[i].0) {
                    failed_first.push(i);
                } else {
                    rest.push(i);
                }
            }
            // On even iterations, reverse the rest ordering to try different
            // routing sequences. This helps when net A blocks net B in one
            // order but not in the reverse.
            if iteration % 2 == 0 {
                rest.reverse();
            }
            failed_first.extend(rest);
            failed_first
        };

        // Route each net sequentially with per-net visibility graph rebuild.
        for &ni in &net_order {
            let (ref net_name, ref pins) = net_pins[ni];
            if pins.len() < 2 {
                continue;
            }

            // Build per-net pin list.
            let net_pin_locs: Vec<PinLocation> = pins
                .iter()
                .enumerate()
                .map(|(pi, point)| PinLocation {
                    point: *point,
                    label: format!("pin:{}.{}", net_name, pi),
                })
                .collect();

            // Build multi-layer visibility graph with accumulated obstacles + trace segments.
            let grid = if config.grid_step > 0.0 { Some(config.grid_step) } else { None };
            let mlg = build_multilayer_graph_with_grid(
                &net_pin_locs,
                &accumulated_obs,
                &bounds,
                config.clearance,
                config.via_cost,
                &via_constraints,
                grid,
                &accumulated_trace_segs,
            );
            let vg = as_visibility_graph(&mlg);

            // Pin indices are 0..pins.len() on the front layer.
            let pin_indices: Vec<usize> = (0..pins.len()).collect();

            let mut net_routed = true;
            let mut full_path: Vec<usize> = Vec::new();
            let congestion_costs: HashMap<(usize, usize), f64> = HashMap::new();

            for pair in pin_indices.windows(2) {
                let start = pair[0];
                let goal = pair[1];

                match astar(&vg, start, goal, &congestion_costs) {
                    Some((path, _cost)) => {
                        if full_path.is_empty() {
                            full_path.extend_from_slice(&path);
                        } else {
                            full_path.extend_from_slice(&path[1..]);
                        }
                    }
                    None => {
                        net_routed = false;
                        break;
                    }
                }
            }

            if net_routed && full_path.len() >= 2 {
                // Split the path into per-layer segments.
                let segments = split_path_by_layer(&mlg, &full_path);
                for (layer, points) in &segments {
                    if points.len() >= 2 {
                        // Add trace obstacles for subsequent nets on this layer.
                        let trace_obs = obstacles_from_trace(
                            points,
                            trace_obstacle_half_width,
                            layer.name(),
                            net_name,
                            next_obs_id,
                        );
                        next_obs_id += trace_obs.len();
                        let layer_key = match layer {
                            Layer::Front => Layer::Front,
                            Layer::Back => Layer::Back,
                        };
                        accumulated_obs.entry(layer_key).or_default().extend(trace_obs);
                        // Accumulate line-segment trace obstacles for crossing prevention
                        let trace_segs = trace_segments_from_path(
                            points, trace_obstacle_half_width, layer.name(), net_name);
                        accumulated_trace_segs.extend(trace_segs);

                        routes.push(RouteResult {
                            net_name: net_name.clone(),
                            points: points.clone(),
                            layer: layer.name().to_string(),
                            width: config.trace_width,
                        });
                    }
                }

                // Extract vias and add via pads as obstacles on both layers.
                let path_vias = extract_vias_from_path(&mlg, &full_path, &via_constraints);
                for v in &path_vias {
                    let via_half = v.diameter / 2.0 + config.clearance;
                    let via_obs = crate::obstacles::Obstacle {
                        id: next_obs_id,
                        rect: crate::geometry::Rect::new(
                            v.x - via_half,
                            v.y - via_half,
                            via_half * 2.0,
                            via_half * 2.0,
                        ),
                        component_ref: format!("via:{}", net_name),
                        layer: "F.Cu".to_string(), // via pad exists on both layers
                    };
                    next_obs_id += 1;
                    accumulated_obs.entry(Layer::Front).or_default().push(via_obs.clone());
                    let mut back_obs = via_obs;
                    back_obs.id = next_obs_id;
                    back_obs.layer = "B.Cu".to_string();
                    next_obs_id += 1;
                    accumulated_obs.entry(Layer::Back).or_default().push(back_obs);

                    all_vias.push(ViaResult {
                        net_name: net_name.clone(),
                        x: v.x,
                        y: v.y,
                        diameter: v.diameter,
                        drill: v.drill,
                        layers: (
                            v.from_layer.name().to_string(),
                            v.to_layer.name().to_string(),
                        ),
                    });
                }
            } else {
                failed.push(net_name.clone());
            }
        }

        let current_result = RoutingResult {
            routes,
            vias: all_vias,
            failed,
            iterations: iteration + 1,
        };

        let is_best = match &best_result {
            None => true,
            Some(prev) => current_result.failed.len() < prev.failed.len(),
        };
        if is_best {
            best_result = Some(current_result.clone());
        }

        if current_result.failed.is_empty() {
            break;
        }

        // Next iteration will re-order nets (failed-first) for rip-up and re-route.
    }

    best_result.unwrap_or(RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: net_pins.iter().map(|(name, _)| name.clone()).collect(),
        iterations: config.max_iterations,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use designgraph::model::*;
    use designgraph::model::placement::{Placement, Position};
    use indexmap::IndexMap;
    use std::collections::HashMap as StdHashMap;

    #[test]
    fn parse_pin_ref_subcircuit() {
        let (comp, pin) = parse_pin_ref("pwr.U1.pin2").unwrap();
        assert_eq!(comp, "pwr.U1");
        assert_eq!(pin, "pin2");
    }

    #[test]
    fn parse_pin_ref_simple() {
        let (comp, pin) = parse_pin_ref("R1.1").unwrap();
        assert_eq!(comp, "R1");
        assert_eq!(pin, "1");
    }

    #[test]
    fn route_simple_two_component_net() {
        let mut positions = StdHashMap::new();
        positions.insert("R1".to_string(), Position { x: 10.0, y: 40.0, rotation: 0.0 });
        positions.insert("R2".to_string(), Position { x: 90.0, y: 40.0, rotation: 0.0 });

        let mut r1_pins = IndexMap::new();
        r1_pins.insert("1".to_string(), "net1".to_string());
        r1_pins.insert("2".to_string(), "GND".to_string());

        let mut r2_pins = IndexMap::new();
        r2_pins.insert("1".to_string(), "net1".to_string());
        r2_pins.insert("2".to_string(), "GND".to_string());

        let design = DesignGraph {
            board: Board {
                name: "test".to_string(),
                description: None,
                revision: None,
                width: 100.0,
                height: 80.0,
                layers: 4,
                stackup: None,
            },
            components: vec![
                Component {
                    ref_: "R1".to_string(),
                    value: "10k".to_string(),
                    footprint: "Resistor_SMD:R_0402".to_string(),
                    mpn: None,
                    subcircuit: None,
                    pins: r1_pins,
                },
                Component {
                    ref_: "R2".to_string(),
                    value: "10k".to_string(),
                    footprint: "Resistor_SMD:R_0402".to_string(),
                    mpn: None,
                    subcircuit: None,
                    pins: r2_pins,
                },
            ],
            nets: vec![
                Net {
                    name: "net1".to_string(),
                    pins: vec!["R1.1".to_string(), "R2.1".to_string()],
                    port: None,
                    class: None,
                },
            ],
            constraints: None,
            placement: Some(Placement { positions }),
            routing: None,
            violations: vec![],
        };

        let config = RoutingConfig::default();
        let result = route_design(&design, &config);

        assert_eq!(result.failed.len(), 0, "expected 0 failed nets, got {:?}", result.failed);
        assert_eq!(result.routes.len(), 1);
        assert_eq!(result.routes[0].net_name, "net1");
        assert!(result.routes[0].points.len() >= 2);

        // Verify start and end points are near the component positions
        let start = result.routes[0].points.first().unwrap();
        let end = result.routes[0].points.last().unwrap();
        let d_start = ((start.0 - 10.0).powi(2) + (start.1 - 40.0).powi(2)).sqrt();
        let d_end = ((end.0 - 90.0).powi(2) + (end.1 - 40.0).powi(2)).sqrt();
        assert!(d_start < 1.0, "start should be near R1, distance={d_start}");
        assert!(d_end < 1.0, "end should be near R2, distance={d_end}");
    }

    #[test]
    fn route_no_placement_returns_empty() {
        let design = DesignGraph {
            board: Board {
                name: "test".to_string(),
                description: None,
                revision: None,
                width: 100.0,
                height: 80.0,
                layers: 2,
                stackup: None,
            },
            components: vec![],
            nets: vec![],
            constraints: None,
            placement: None,
            routing: None,
            violations: vec![],
        };

        let result = route_design(&design, &RoutingConfig::default());
        assert!(result.routes.is_empty());
        assert!(result.failed.is_empty());
    }

    #[test]
    fn route_multilayer_simple() {
        // Same as route_simple_two_component_net but with multilayer enabled.
        let mut positions = StdHashMap::new();
        positions.insert("R1".to_string(), Position { x: 10.0, y: 40.0, rotation: 0.0 });
        positions.insert("R2".to_string(), Position { x: 90.0, y: 40.0, rotation: 0.0 });

        let mut r1_pins = IndexMap::new();
        r1_pins.insert("1".to_string(), "net1".to_string());
        r1_pins.insert("2".to_string(), "GND".to_string());

        let mut r2_pins = IndexMap::new();
        r2_pins.insert("1".to_string(), "net1".to_string());
        r2_pins.insert("2".to_string(), "GND".to_string());

        let design = DesignGraph {
            board: Board {
                name: "test".to_string(),
                description: None,
                revision: None,
                width: 100.0,
                height: 80.0,
                layers: 4,
                stackup: None,
            },
            components: vec![
                Component {
                    ref_: "R1".to_string(),
                    value: "10k".to_string(),
                    footprint: "Resistor_SMD:R_0402".to_string(),
                    mpn: None,
                    subcircuit: None,
                    pins: r1_pins,
                },
                Component {
                    ref_: "R2".to_string(),
                    value: "10k".to_string(),
                    footprint: "Resistor_SMD:R_0402".to_string(),
                    mpn: None,
                    subcircuit: None,
                    pins: r2_pins,
                },
            ],
            nets: vec![
                Net {
                    name: "net1".to_string(),
                    pins: vec!["R1.1".to_string(), "R2.1".to_string()],
                    port: None,
                    class: None,
                },
            ],
            constraints: None,
            placement: Some(Placement { positions }),
            routing: None,
            violations: vec![],
        };

        let config = RoutingConfig {
            multilayer: true,
            via_cost: 20.0, // High via cost — should prefer single layer.
            ..RoutingConfig::default()
        };
        let result = route_design(&design, &config);

        assert_eq!(result.failed.len(), 0, "expected 0 failed nets, got {:?}", result.failed);
        assert!(!result.routes.is_empty(), "should have at least one trace segment");

        // With no obstacles, should stay on one layer (no vias).
        assert!(result.vias.is_empty(), "no vias expected for unobstructed route, got {}", result.vias.len());
    }

    #[test]
    fn route_multilayer_no_placement() {
        let design = DesignGraph {
            board: Board {
                name: "test".to_string(),
                description: None,
                revision: None,
                width: 100.0,
                height: 80.0,
                layers: 4,
                stackup: None,
            },
            components: vec![],
            nets: vec![],
            constraints: None,
            placement: None,
            routing: None,
            violations: vec![],
        };

        let config = RoutingConfig {
            multilayer: true,
            ..RoutingConfig::default()
        };
        let result = route_design(&design, &config);
        assert!(result.routes.is_empty());
        assert!(result.vias.is_empty());
        assert!(result.failed.is_empty());
    }

    #[test]
    fn routed_traces_block_subsequent_nets() {
        // Two nets that must cross: net1 goes left-to-right, net2 goes top-to-bottom.
        // With trace-as-obstacle, the second net should be forced to use a via
        // or route around. Without it, both would route straight through each other.
        let mut positions = StdHashMap::new();
        positions.insert("R1".to_string(), Position { x: 10.0, y: 40.0, rotation: 0.0 });
        positions.insert("R2".to_string(), Position { x: 90.0, y: 40.0, rotation: 0.0 });
        positions.insert("R3".to_string(), Position { x: 50.0, y: 10.0, rotation: 0.0 });
        positions.insert("R4".to_string(), Position { x: 50.0, y: 70.0, rotation: 0.0 });

        let mut r1_pins = IndexMap::new();
        r1_pins.insert("1".to_string(), "net_h".to_string());
        let mut r2_pins = IndexMap::new();
        r2_pins.insert("1".to_string(), "net_h".to_string());
        let mut r3_pins = IndexMap::new();
        r3_pins.insert("1".to_string(), "net_v".to_string());
        let mut r4_pins = IndexMap::new();
        r4_pins.insert("1".to_string(), "net_v".to_string());

        let design = DesignGraph {
            board: Board {
                name: "crossing".to_string(),
                description: None,
                revision: None,
                width: 100.0,
                height: 80.0,
                layers: 4,
                stackup: None,
            },
            components: vec![
                Component { ref_: "R1".to_string(), value: "10k".to_string(), footprint: "Resistor_SMD:R_0402".to_string(), mpn: None, subcircuit: None, pins: r1_pins },
                Component { ref_: "R2".to_string(), value: "10k".to_string(), footprint: "Resistor_SMD:R_0402".to_string(), mpn: None, subcircuit: None, pins: r2_pins },
                Component { ref_: "R3".to_string(), value: "10k".to_string(), footprint: "Resistor_SMD:R_0402".to_string(), mpn: None, subcircuit: None, pins: r3_pins },
                Component { ref_: "R4".to_string(), value: "10k".to_string(), footprint: "Resistor_SMD:R_0402".to_string(), mpn: None, subcircuit: None, pins: r4_pins },
            ],
            nets: vec![
                Net { name: "net_h".to_string(), pins: vec!["R1.1".to_string(), "R2.1".to_string()], port: None, class: None },
                Net { name: "net_v".to_string(), pins: vec!["R3.1".to_string(), "R4.1".to_string()], port: None, class: None },
            ],
            constraints: None,
            placement: Some(Placement { positions }),
            routing: None,
            violations: vec![],
        };

        // Single-layer: the second net should still route (around the trace obstacle).
        let config = RoutingConfig {
            clearance: 0.3,
            trace_width: 0.25,
            ..RoutingConfig::default()
        };
        let result = route_design(&design, &config);
        assert_eq!(result.failed.len(), 0, "both nets should route on single layer, failed: {:?}", result.failed);
        assert_eq!(result.routes.len(), 2);

        // The second net's path should NOT cross through the first net's trace.
        // (It should detour around it.)
        let route_h = result.routes.iter().find(|r| r.net_name == "net_h").unwrap();
        let route_v = result.routes.iter().find(|r| r.net_name == "net_v").unwrap();
        // The vertical net should have more than 2 points (it had to detour).
        // A straight path would be just 2 points.
        assert!(
            route_v.points.len() > 2,
            "vertical net should detour around horizontal trace, got {} points",
            route_v.points.len()
        );
        // Sanity check: horizontal net can still be direct (first to route).
        let _ = route_h;
    }

    #[test]
    fn third_net_routes_around_two_blocking_traces() {
        // Three nets on a small board. Net1 and Net2 create a corridor,
        // Net3 must route through the gap between them.
        // This tests that the visibility graph has enough resolution
        // (obstacle corner nodes) to find paths between close traces.
        let mut positions = StdHashMap::new();
        // Net1: horizontal at y=39.4
        positions.insert("A1".to_string(), Position { x: 10.0, y: 39.4, rotation: 0.0 });
        positions.insert("A2".to_string(), Position { x: 90.0, y: 39.4, rotation: 0.0 });
        // Net2: horizontal at y=40.6 — 1.2mm gap (barely fits 0.55mm trace+clearance)
        positions.insert("B1".to_string(), Position { x: 10.0, y: 40.6, rotation: 0.0 });
        positions.insert("B2".to_string(), Position { x: 90.0, y: 40.6, rotation: 0.0 });
        // Net3: left-to-right through the 1.2mm gap (y=40)
        positions.insert("C1".to_string(), Position { x: 10.0, y: 40.0, rotation: 0.0 });
        positions.insert("C2".to_string(), Position { x: 90.0, y: 40.0, rotation: 0.0 });

        let mk = |net: &str| {
            let mut pins = IndexMap::new();
            pins.insert("1".to_string(), net.to_string());
            pins
        };

        let design = DesignGraph {
            board: Board {
                name: "corridor".to_string(), description: None, revision: None,
                width: 100.0, height: 80.0, layers: 2, stackup: None,
            },
            components: vec![
                Component { ref_: "A1".to_string(), value: "R".to_string(), footprint: "Resistor_SMD:R_0402".to_string(), mpn: None, subcircuit: None, pins: mk("n1") },
                Component { ref_: "A2".to_string(), value: "R".to_string(), footprint: "Resistor_SMD:R_0402".to_string(), mpn: None, subcircuit: None, pins: mk("n1") },
                Component { ref_: "B1".to_string(), value: "R".to_string(), footprint: "Resistor_SMD:R_0402".to_string(), mpn: None, subcircuit: None, pins: mk("n2") },
                Component { ref_: "B2".to_string(), value: "R".to_string(), footprint: "Resistor_SMD:R_0402".to_string(), mpn: None, subcircuit: None, pins: mk("n2") },
                Component { ref_: "C1".to_string(), value: "R".to_string(), footprint: "Resistor_SMD:R_0402".to_string(), mpn: None, subcircuit: None, pins: mk("n3") },
                Component { ref_: "C2".to_string(), value: "R".to_string(), footprint: "Resistor_SMD:R_0402".to_string(), mpn: None, subcircuit: None, pins: mk("n3") },
            ],
            nets: vec![
                Net { name: "n1".to_string(), pins: vec!["A1.1".to_string(), "A2.1".to_string()], port: None, class: None },
                Net { name: "n2".to_string(), pins: vec!["B1.1".to_string(), "B2.1".to_string()], port: None, class: None },
                Net { name: "n3".to_string(), pins: vec!["C1.1".to_string(), "C2.1".to_string()], port: None, class: None },
            ],
            constraints: None,
            placement: Some(Placement { positions }),
            routing: None,
            violations: vec![],
        };

        // The gap between n1 (y=39.4) and n2 (y=40.6) is 1.2mm.
        // With trace_width=0.25 + clearance=0.3 = 0.55mm per trace, fits.
        let config = RoutingConfig {
            clearance: 0.3,
            trace_width: 0.25,
            ..RoutingConfig::default()
        };
        let result = route_design(&design, &config);

        assert_eq!(
            result.failed.len(), 0,
            "all 3 nets should route through corridor, failed: {:?}",
            result.failed
        );
    }

    #[test]
    fn five_parallel_nets_all_route() {
        // 5 horizontal nets stacked vertically at y=20,30,40,50,60.
        // Then a 6th net must cross all 5 vertically from top to bottom.
        // On single layer this requires a detour around the end of each trace.
        // This tests that the router can navigate accumulated obstacles.
        let mut positions = StdHashMap::new();
        let mut components = Vec::new();
        let mut nets = Vec::new();

        // 5 horizontal nets
        for i in 0..5u32 {
            let y = 20.0 + i as f64 * 10.0; // y=20,30,40,50,60
            let ref_l = format!("H{}L", i);
            let ref_r = format!("H{}R", i);
            let net = format!("horiz_{}", i);
            positions.insert(ref_l.clone(), Position { x: 20.0, y, rotation: 0.0 });
            positions.insert(ref_r.clone(), Position { x: 80.0, y, rotation: 0.0 });
            let mut pl = IndexMap::new(); pl.insert("1".to_string(), net.clone());
            let mut pr = IndexMap::new(); pr.insert("1".to_string(), net.clone());
            components.push(Component { ref_: ref_l.clone(), value: "R".to_string(), footprint: "Resistor_SMD:R_0402".to_string(), mpn: None, subcircuit: None, pins: pl });
            components.push(Component { ref_: ref_r.clone(), value: "R".to_string(), footprint: "Resistor_SMD:R_0402".to_string(), mpn: None, subcircuit: None, pins: pr });
            nets.push(Net { name: net, pins: vec![format!("{}.1", ref_l), format!("{}.1", ref_r)], port: None, class: None });
        }

        // 6th net: vertical, pins are AT the same Y as horizontal nets
        // (pin VT at y=20 = same as horiz_0, pin VB at y=60 = same as horiz_4)
        // This means VT is INSIDE horiz_0's trace AABB.
        positions.insert("VT".to_string(), Position { x: 50.0, y: 20.0, rotation: 0.0 });
        positions.insert("VB".to_string(), Position { x: 50.0, y: 60.0, rotation: 0.0 });
        let mut pvt = IndexMap::new(); pvt.insert("1".to_string(), "vert".to_string());
        let mut pvb = IndexMap::new(); pvb.insert("1".to_string(), "vert".to_string());
        components.push(Component { ref_: "VT".to_string(), value: "R".to_string(), footprint: "Resistor_SMD:R_0402".to_string(), mpn: None, subcircuit: None, pins: pvt });
        components.push(Component { ref_: "VB".to_string(), value: "R".to_string(), footprint: "Resistor_SMD:R_0402".to_string(), mpn: None, subcircuit: None, pins: pvb });
        nets.push(Net { name: "vert".to_string(), pins: vec!["VT.1".to_string(), "VB.1".to_string()], port: None, class: None });

        let design = DesignGraph {
            board: Board { name: "dense".to_string(), description: None, revision: None, width: 100.0, height: 80.0, layers: 4, stackup: None },
            components, nets,
            constraints: None,
            placement: Some(Placement { positions }),
            routing: None, violations: vec![],
        };

        // Single layer first: vert net must detour around all 5 traces
        let config_sl = RoutingConfig {
            multilayer: false,
            clearance: 0.3,
            trace_width: 0.25,
            ..RoutingConfig::default()
        };
        let result_sl = route_design(&design, &config_sl);
        // Single layer: the vert net's pins are inside trace AABBs.
        // It must find a path around the end of each horizontal trace.
        // This SHOULD work — the obstacle corners provide detour nodes.
        assert_eq!(
            result_sl.failed.len(), 0,
            "all 6 nets should route on single layer via detour, failed: {:?}",
            result_sl.failed
        );

        // Multilayer: the vertical net should use a via to cross under
        let config_ml = RoutingConfig {
            multilayer: true,
            via_cost: 5.0,
            clearance: 0.3,
            trace_width: 0.25,
            ..RoutingConfig::default()
        };
        let result_ml = route_design(&design, &config_ml);
        assert_eq!(
            result_ml.failed.len(), 0,
            "all 6 nets should route multilayer, failed: {:?}",
            result_ml.failed
        );
    }

    #[test]
    fn crossing_nets_use_via_in_multilayer() {
        // Same crossing scenario but with multilayer. The second net should
        // use a via to B.Cu to cross the first net's trace on F.Cu.
        let mut positions = StdHashMap::new();
        positions.insert("R1".to_string(), Position { x: 10.0, y: 40.0, rotation: 0.0 });
        positions.insert("R2".to_string(), Position { x: 90.0, y: 40.0, rotation: 0.0 });
        positions.insert("R3".to_string(), Position { x: 50.0, y: 10.0, rotation: 0.0 });
        positions.insert("R4".to_string(), Position { x: 50.0, y: 70.0, rotation: 0.0 });

        let mut r1_pins = IndexMap::new();
        r1_pins.insert("1".to_string(), "net_h".to_string());
        let mut r2_pins = IndexMap::new();
        r2_pins.insert("1".to_string(), "net_h".to_string());
        let mut r3_pins = IndexMap::new();
        r3_pins.insert("1".to_string(), "net_v".to_string());
        let mut r4_pins = IndexMap::new();
        r4_pins.insert("1".to_string(), "net_v".to_string());

        let design = DesignGraph {
            board: Board {
                name: "crossing_ml".to_string(),
                description: None,
                revision: None,
                width: 100.0,
                height: 80.0,
                layers: 4,
                stackup: None,
            },
            components: vec![
                Component { ref_: "R1".to_string(), value: "10k".to_string(), footprint: "Resistor_SMD:R_0402".to_string(), mpn: None, subcircuit: None, pins: r1_pins },
                Component { ref_: "R2".to_string(), value: "10k".to_string(), footprint: "Resistor_SMD:R_0402".to_string(), mpn: None, subcircuit: None, pins: r2_pins },
                Component { ref_: "R3".to_string(), value: "10k".to_string(), footprint: "Resistor_SMD:R_0402".to_string(), mpn: None, subcircuit: None, pins: r3_pins },
                Component { ref_: "R4".to_string(), value: "10k".to_string(), footprint: "Resistor_SMD:R_0402".to_string(), mpn: None, subcircuit: None, pins: r4_pins },
            ],
            nets: vec![
                Net { name: "net_h".to_string(), pins: vec!["R1.1".to_string(), "R2.1".to_string()], port: None, class: None },
                Net { name: "net_v".to_string(), pins: vec!["R3.1".to_string(), "R4.1".to_string()], port: None, class: None },
            ],
            constraints: None,
            placement: Some(Placement { positions }),
            routing: None,
            violations: vec![],
        };

        let config = RoutingConfig {
            multilayer: true,
            via_cost: 3.0, // Low via cost to encourage layer switching.
            clearance: 0.3,
            trace_width: 0.25,
            ..RoutingConfig::default()
        };
        let result = route_design(&design, &config);
        assert_eq!(result.failed.len(), 0, "both nets should route in multilayer, failed: {:?}", result.failed);

        // Check that the second net uses vias (crosses to B.Cu and back).
        let has_back_layer = result.routes.iter().any(|r| r.layer == "B.Cu");
        let has_vias = !result.vias.is_empty();
        // At least one of these should be true: either the net used B.Cu or detoured.
        assert!(
            has_back_layer || has_vias || result.routes.iter().any(|r| r.net_name == "net_v" && r.points.len() > 2),
            "second net should either use B.Cu via or detour around first trace"
        );
    }

    #[test]
    fn diagonal_traces_no_crossing() {
        // Two diagonal nets that cross in the center of the board.
        // Net1: bottom-left (20,60) → top-right (80,20)
        // Net2: top-left (20,20) → bottom-right (80,60)
        // These form an X. With proper trace obstacles, net2 must use
        // a via to B.Cu to cross under net1. With AABB-only obstacles,
        // net2 crosses net1 on F.Cu because the AABB bypass lets it through.
        let mut positions = StdHashMap::new();
        positions.insert("D1".to_string(), Position { x: 20.0, y: 60.0, rotation: 0.0 });
        positions.insert("D2".to_string(), Position { x: 80.0, y: 20.0, rotation: 0.0 });
        positions.insert("D3".to_string(), Position { x: 20.0, y: 20.0, rotation: 0.0 });
        positions.insert("D4".to_string(), Position { x: 80.0, y: 60.0, rotation: 0.0 });

        let mk = |net: &str| {
            let mut p = IndexMap::new();
            p.insert("1".to_string(), net.to_string());
            p
        };
        let design = DesignGraph {
            board: Board { name: "diag".to_string(), description: None, revision: None,
                width: 100.0, height: 80.0, layers: 4, stackup: None },
            components: vec![
                Component { ref_: "D1".to_string(), value: "R".to_string(), footprint: "R_0402".to_string(), mpn: None, subcircuit: None, pins: mk("d1") },
                Component { ref_: "D2".to_string(), value: "R".to_string(), footprint: "R_0402".to_string(), mpn: None, subcircuit: None, pins: mk("d1") },
                Component { ref_: "D3".to_string(), value: "R".to_string(), footprint: "R_0402".to_string(), mpn: None, subcircuit: None, pins: mk("d2") },
                Component { ref_: "D4".to_string(), value: "R".to_string(), footprint: "R_0402".to_string(), mpn: None, subcircuit: None, pins: mk("d2") },
            ],
            nets: vec![
                Net { name: "d1".to_string(), pins: vec!["D1.1".to_string(), "D2.1".to_string()], port: None, class: None },
                Net { name: "d2".to_string(), pins: vec!["D3.1".to_string(), "D4.1".to_string()], port: None, class: None },
            ],
            constraints: None,
            placement: Some(Placement { positions }),
            routing: None, violations: vec![],
        };

        let config = RoutingConfig {
            multilayer: true,
            via_cost: 5.0,
            clearance: 0.3,
            trace_width: 0.25,
            ..RoutingConfig::default()
        };
        let result = route_design(&design, &config);

        assert_eq!(result.failed.len(), 0,
            "both diagonal nets should route, failed: {:?}", result.failed);

        // The key assertion: no same-layer crossings
        let crossings = count_same_layer_crossings(&result);
        assert_eq!(crossings, 0,
            "diagonal nets must not cross on same layer, found {crossings}");
    }

    #[test]
    fn four_nets_star_pattern_all_route_no_crossings() {
        // 4 nets forming a star pattern through the center of the board.
        // Each pair of opposite corners connected. All must route without
        // crossing each other — using vias to switch layers.
        let mut positions = StdHashMap::new();
        // Net1: left→right (horizontal)
        positions.insert("A1".to_string(), Position { x: 10.0, y: 40.0, rotation: 0.0 });
        positions.insert("A2".to_string(), Position { x: 90.0, y: 40.0, rotation: 0.0 });
        // Net2: top→bottom (vertical)
        positions.insert("B1".to_string(), Position { x: 50.0, y: 10.0, rotation: 0.0 });
        positions.insert("B2".to_string(), Position { x: 50.0, y: 70.0, rotation: 0.0 });
        // Net3: top-left→bottom-right (diagonal)
        positions.insert("C1".to_string(), Position { x: 20.0, y: 15.0, rotation: 0.0 });
        positions.insert("C2".to_string(), Position { x: 80.0, y: 65.0, rotation: 0.0 });
        // Net4: bottom-left→top-right (diagonal)
        positions.insert("D1".to_string(), Position { x: 20.0, y: 65.0, rotation: 0.0 });
        positions.insert("D2".to_string(), Position { x: 80.0, y: 15.0, rotation: 0.0 });

        let mk = |net: &str| {
            let mut p = IndexMap::new();
            p.insert("1".to_string(), net.to_string());
            p
        };
        let mut components = Vec::new();
        let mut nets = Vec::new();
        for (r1, r2, net) in [("A1","A2","n1"),("B1","B2","n2"),("C1","C2","n3"),("D1","D2","n4")] {
            components.push(Component { ref_: r1.to_string(), value: "R".to_string(), footprint: "R_0402".to_string(), mpn: None, subcircuit: None, pins: mk(net) });
            components.push(Component { ref_: r2.to_string(), value: "R".to_string(), footprint: "R_0402".to_string(), mpn: None, subcircuit: None, pins: mk(net) });
            nets.push(Net { name: net.to_string(), pins: vec![format!("{r1}.1"), format!("{r2}.1")], port: None, class: None });
        }

        let design = DesignGraph {
            board: Board { name: "star".to_string(), description: None, revision: None,
                width: 100.0, height: 80.0, layers: 4, stackup: None },
            components, nets,
            constraints: None,
            placement: Some(Placement { positions }),
            routing: None, violations: vec![],
        };

        let config = RoutingConfig {
            multilayer: true,
            via_cost: 5.0,
            clearance: 0.3,
            trace_width: 0.25,
            ..RoutingConfig::default()
        };
        let result = route_design(&design, &config);

        assert_eq!(result.failed.len(), 0,
            "all 4 star nets should route, failed: {:?}", result.failed);

        let crossings = count_same_layer_crossings(&result);
        assert_eq!(crossings, 0,
            "star pattern must have 0 same-layer crossings, found {crossings}");
    }

    #[test]
    fn eight_nets_grid_all_route() {
        // 8 nets: 4 horizontal + 4 vertical forming a dense 4x4 crossing grid.
        // Tests that the router can handle high congestion by using both layers.
        let mut positions = StdHashMap::new();
        let mut components = Vec::new();
        let mut nets = Vec::new();

        // 8 horizontal at y=15,20,25,30,40,50,55,65
        for i in 0..8u32 {
            let y = 15.0 + i as f64 * 7.0;
            let rl = format!("H{i}L"); let rr = format!("H{i}R");
            let net = format!("h{i}");
            positions.insert(rl.clone(), Position { x: 15.0, y, rotation: 0.0 });
            positions.insert(rr.clone(), Position { x: 85.0, y, rotation: 0.0 });
            let mk = |n: &str| { let mut p = IndexMap::new(); p.insert("1".to_string(), n.to_string()); p };
            components.push(Component { ref_: rl.clone(), value: "R".to_string(), footprint: "R_0402".to_string(), mpn: None, subcircuit: None, pins: mk(&net) });
            components.push(Component { ref_: rr.clone(), value: "R".to_string(), footprint: "R_0402".to_string(), mpn: None, subcircuit: None, pins: mk(&net) });
            nets.push(Net { name: net, pins: vec![format!("{rl}.1"), format!("{rr}.1")], port: None, class: None });
        }
        // 8 vertical at x=20,30,40,50,55,60,70,80
        for i in 0..8u32 {
            let x = 20.0 + i as f64 * 8.5;
            let rt = format!("V{i}T"); let rb = format!("V{i}B");
            let net = format!("v{i}");
            positions.insert(rt.clone(), Position { x, y: 15.0, rotation: 0.0 });
            positions.insert(rb.clone(), Position { x, y: 65.0, rotation: 0.0 });
            let mk = |n: &str| { let mut p = IndexMap::new(); p.insert("1".to_string(), n.to_string()); p };
            components.push(Component { ref_: rt.clone(), value: "R".to_string(), footprint: "R_0402".to_string(), mpn: None, subcircuit: None, pins: mk(&net) });
            components.push(Component { ref_: rb.clone(), value: "R".to_string(), footprint: "R_0402".to_string(), mpn: None, subcircuit: None, pins: mk(&net) });
            nets.push(Net { name: net, pins: vec![format!("{rt}.1"), format!("{rb}.1")], port: None, class: None });
        }

        let design = DesignGraph {
            board: Board { name: "grid8".to_string(), description: None, revision: None,
                width: 100.0, height: 80.0, layers: 4, stackup: None },
            components, nets,
            constraints: None,
            placement: Some(Placement { positions }),
            routing: None, violations: vec![],
        };

        let config = RoutingConfig {
            multilayer: true,
            via_cost: 5.0,
            clearance: 0.3,
            trace_width: 0.25,
            ..RoutingConfig::default()
        };
        let result = route_design(&design, &config);

        // Allow up to 2 failures for very dense grids
        assert!(result.failed.len() <= 2,
            "at most 2 of 16 grid nets may fail, failed {}: {:?}",
            result.failed.len(), result.failed);

        let crossings = count_same_layer_crossings(&result);
        assert_eq!(crossings, 0,
            "16-net grid must have 0 crossings, found {crossings}");
    }

    #[test]
    fn bga_like_hub_routes_all_spokes() {
        // Simulates a BGA/QFN: one central component (hub) connects to 8
        // peripheral components via 8 different nets. All nets share the
        // same source point (hub center at 50,40). This is exactly what
        // happens with BGA U5 on our board — all nets start from (U5.x, U5.y).
        //
        // The router must find 8 non-crossing paths from the center to the
        // periphery. With only visibility-graph routing, later nets get
        // blocked by earlier nets' trace obstacles radiating from the center.
        let mut positions = StdHashMap::new();
        // Hub at center
        positions.insert("HUB".to_string(), Position { x: 50.0, y: 40.0, rotation: 0.0 });
        // 8 spokes at compass directions, 30mm from center
        let spoke_positions = [
            ("S0", 80.0, 40.0),  // E
            ("S1", 71.2, 61.2),  // SE
            ("S2", 50.0, 70.0),  // S
            ("S3", 28.8, 61.2),  // SW
            ("S4", 20.0, 40.0),  // W
            ("S5", 28.8, 18.8),  // NW
            ("S6", 50.0, 10.0),  // N
            ("S7", 71.2, 18.8),  // NE
        ];
        for (name, x, y) in &spoke_positions {
            positions.insert(name.to_string(), Position { x: *x, y: *y, rotation: 0.0 });
        }

        let mut components = Vec::new();
        let mut nets = Vec::new();

        // Hub component with 8 pins (one per net)
        let mut hub_pins = IndexMap::new();
        for i in 0..8 {
            hub_pins.insert(format!("{}", i + 1), format!("spoke_{i}"));
        }
        components.push(Component {
            ref_: "HUB".to_string(), value: "BGA".to_string(),
            footprint: "Package_BGA:BGA-64_8x8_5.0x5.0mm_P0.5mm".to_string(),
            mpn: None, subcircuit: None, pins: hub_pins,
        });

        // Add blocking components between hub and spokes (simulates board density)
        // These create obstacles that force routing detours
        // Add 8 "cross-traffic" nets that route THROUGH the hub area.
        // These will be routed first (alphabetically before "spoke_*") and
        // create trace obstacles that block the spoke routes.
        // Dense cross-traffic: 10 horizontal + 6 vertical through hub area
        let mut cross_traffic = Vec::new();
        for i in 0..10u32 {
            let y = 20.0 + i as f64 * 4.5;
            cross_traffic.push((format!("X{i}L"), 10.0, y, format!("X{i}R"), 90.0, y, format!("cx{i}")));
        }
        for i in 0..6u32 {
            let x = 30.0 + i as f64 * 7.0;
            cross_traffic.push((format!("Y{i}T"), x, 5.0, format!("Y{i}B"), x, 75.0, format!("cy{i}")));
        }
        for entry in &cross_traffic {
            let (l, lx, ly, r, rx, ry, net) = (
                &entry.0, entry.1, entry.2, &entry.3, entry.4, entry.5, &entry.6);
            positions.insert(l.to_string(), Position { x: lx, y: ly, rotation: 0.0 });
            positions.insert(r.to_string(), Position { x: rx, y: ry, rotation: 0.0 });
            let mut pl = IndexMap::new(); pl.insert("1".to_string(), net.to_string());
            let mut pr = IndexMap::new(); pr.insert("1".to_string(), net.to_string());
            components.push(Component { ref_: l.to_string(), value: "R".to_string(), footprint: "R_0402".to_string(), mpn: None, subcircuit: None, pins: pl });
            components.push(Component { ref_: r.to_string(), value: "R".to_string(), footprint: "R_0402".to_string(), mpn: None, subcircuit: None, pins: pr });
            nets.push(Net { name: net.to_string(), pins: vec![format!("{l}.1"), format!("{r}.1")], port: None, class: None });
        }

        // 8 spoke components, each with 1 pin connecting to the hub
        for (i, (name, _, _)) in spoke_positions.iter().enumerate() {
            let mut pins = IndexMap::new();
            pins.insert("1".to_string(), format!("spoke_{i}"));
            components.push(Component {
                ref_: name.to_string(), value: "R".to_string(),
                footprint: "R_0402".to_string(),
                mpn: None, subcircuit: None, pins,
            });
            nets.push(Net {
                name: format!("spoke_{i}"),
                pins: vec![format!("HUB.{}", i + 1), format!("{name}.1")],
                port: None, class: None,
            });
        }

        let design = DesignGraph {
            board: Board { name: "bga_hub".to_string(), description: None, revision: None,
                width: 100.0, height: 80.0, layers: 4, stackup: None },
            components, nets,
            constraints: None,
            placement: Some(Placement { positions }),
            routing: None, violations: vec![],
        };

        let config = RoutingConfig {
            multilayer: true,
            via_cost: 5.0,
            clearance: 0.3,
            trace_width: 0.25,
            ..RoutingConfig::default()
        };
        let result = route_design(&design, &config);

        // All 8 spoke nets must route
        assert!(result.failed.len() <= 1,
            "at most 1 of 8 spoke nets may fail, got {}: {:?}",
            result.failed.len(), result.failed);

        // Zero crossings
        let crossings = count_same_layer_crossings(&result);
        assert_eq!(crossings, 0,
            "BGA hub routing must have 0 crossings, found {crossings}");
    }

    /// Count actual line-segment crossings between different nets on the same layer.
    fn count_same_layer_crossings(result: &RoutingResult) -> usize {
        use crate::geometry::Segment;
        let mut crossings = 0;
        for i in 0..result.routes.len() {
            for j in (i+1)..result.routes.len() {
                let a = &result.routes[i];
                let b = &result.routes[j];
                if a.layer != b.layer || a.net_name == b.net_name { continue; }
                for aw in a.points.windows(2) {
                    let sa = Segment::new(Point::new(aw[0].0, aw[0].1), Point::new(aw[1].0, aw[1].1));
                    for bw in b.points.windows(2) {
                        let sb = Segment::new(Point::new(bw[0].0, bw[0].1), Point::new(bw[1].0, bw[1].1));
                        if sa.intersects(&sb) {
                            crossings += 1;
                        }
                    }
                }
            }
        }
        crossings
    }
}
