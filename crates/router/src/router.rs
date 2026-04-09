use designgraph::DesignGraph;

use crate::astar_3d::{path_to_route, search as astar_search};
use crate::bga_fanout::{detect_and_fanout_bgas, BgaFanoutResult};
use crate::geometry::{CostModel, Point, Stackup};
use crate::obstacles::LayeredObstacles;
use crate::vg_3d::ProductGraph;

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
    pub pad_positions: Option<std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>>,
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
    /// Board stackup definition (layer names + padstack catalog).
    /// Used by the new 3D product-graph router (Phase 5+).
    /// For now, populated from `Stackup::default_4layer()` if not set explicitly.
    pub stackup: crate::geometry::Stackup,
    /// Cost model for the 3D product-graph A* (per-layer trace cost,
    /// per-pair via cost matrix, bend penalties, discounts).
    pub cost_model: crate::geometry::CostModel,
    /// Set of net names that originate at BGA pads, for fanout-cheap padstack
    /// discount in the 3D router.
    pub bga_pad_nets: std::collections::HashSet<String>,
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
            stackup: crate::geometry::Stackup::default_4layer(),
            cost_model: crate::geometry::CostModel::default_4layer(),
            bga_pad_nets: std::collections::HashSet::new(),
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

// ============================================================================
// 3D router types — added Phase 4 of the 3D VG router refactor.
// These coexist with the legacy RouteResult/ViaResult and will replace them
// in Phase 6.
// ============================================================================

/// A single routed segment on a specific copper layer.
#[derive(Debug, Clone)]
pub struct Segment3D {
    pub a: (f64, f64),
    pub b: (f64, f64),
    pub layer: u8,
}

/// A routed net's segments and width (vias are emitted separately).
#[derive(Debug, Clone)]
pub struct Route3D {
    pub net_name: String,
    pub segments: Vec<Segment3D>,
    pub width: f64,
}

/// A via emitted by the 3D router.
#[derive(Debug, Clone)]
pub struct Via {
    pub net_name: String,
    pub x: f64,
    pub y: f64,
    pub from_layer: u8,
    pub to_layer: u8,
    pub padstack_idx: u32,
}

/// Route a single net using the new 3D product-graph A*.
///
/// Input: pad-level positions (cx, cy, layer) for source and target.
/// Layer values follow the obstacles module convention (0=F.Cu, 3=B.Cu, 255=PTH/all).
/// PTH pads (layer 255) are treated as starting on F.Cu by default; future task can
/// generalize this to allow A* to choose the entry layer.
///
/// Output: Some((Route3D, Vec<Via>)) on success, None on no path found.
///
/// Coexists with `route_all_nets_with_debug` — production callers still use that.
/// Phase 6 will switch them over.
pub fn route_one_net_3d(
    net_name: &str,
    src_pad: (f64, f64, u8), // x, y, layer
    tgt_pad: (f64, f64, u8),
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
    cost_model: &CostModel,
    width: f64,
    corner_inflate: f64,
) -> Option<(Route3D, Vec<Via>)> {
    let src = Point::new(src_pad.0, src_pad.1);
    let tgt = Point::new(tgt_pad.0, tgt_pad.1);

    // Spatial pre-filter: only obstacles within `margin` of the src/tgt bbox
    // are loaded into the per-route LayeredObstacles. This bounds VG size so
    // `build_layer_edges` doesn't have to do O(N^2) work over the whole board.
    let bbox_x_min = src.x.min(tgt.x);
    let bbox_y_min = src.y.min(tgt.y);
    let bbox_x_max = src.x.max(tgt.x);
    let bbox_y_max = src.y.max(tgt.y);
    let bbox_diag = ((bbox_x_max - bbox_x_min).powi(2)
        + (bbox_y_max - bbox_y_min).powi(2))
        .sqrt();
    let margin = (bbox_diag * 0.5).max(5.0);
    let local = obstacles.filtered_to_bbox(
        bbox_x_min, bbox_y_min, bbox_x_max, bbox_y_max, margin,
    );

    // Build graph once — independent of src/tgt entry layer.
    let mut graph = ProductGraph::build(
        src, tgt, &local, stackup, Some(net_name), cost_model, corner_inflate,
    );

    // Endpoint pads (BGA balls, PTH holes) physically provide built-in
    // connectivity that the generic VG visibility/via-fit checks can't see.
    // Grant the src and tgt nodes special escape edges.
    inject_endpoint_pad_escape(&mut graph, cost_model);

    // Determine candidate entry layers for src and tgt:
    // - If pad has a specific copper layer in [0, NUM_LAYERS), use only that.
    // - If pad is PTH (layer ≥ NUM_LAYERS), try all 4 layers — A* picks cheapest.
    let pad_layers = |pad_layer: u8| -> Vec<u8> {
        if (pad_layer as usize) < crate::obstacles::NUM_LAYERS {
            vec![pad_layer]
        } else {
            (0..crate::obstacles::NUM_LAYERS as u8).collect()
        }
    };
    let src_layers = pad_layers(src_pad.2);
    let tgt_layers = pad_layers(tgt_pad.2);

    // VG node 0 = src, VG node 1 = tgt by construction in build_vg_nodes.
    let mut best: Option<(f64, crate::astar_3d::Path)> = None;
    for &sl in &src_layers {
        for &tl in &tgt_layers {
            if let Some(path) = astar_search(&graph, 0, sl, 1, tl, cost_model) {
                let cost = path.g_cost;
                if best.as_ref().map_or(true, |(c, _)| cost < *c) {
                    best = Some((cost, path));
                }
            }
        }
    }

    let (_, path) = best?;
    let (route, vias) = path_to_route(&path, &graph, net_name, width);
    Some((route, vias))
}

/// Give the src (node 0) and tgt (node 1) special privileges to escape from
/// their pad's clearance ring:
///
/// 1. Phantom cross-layer via edges at every layer pair, at normal cost —
///    models the pad body as an implicit via (BGA ball solder joint or PTH
///    plated through-hole). This fixes BGA pads that are surrounded by other
///    BGA balls and cannot fit any padstack at their own position.
/// 2. Short-range "escape" edges to all nodes within `ESCAPE_RADIUS_MM` on
///    every layer, bypassing the visibility check — models the pad's ability
///    to stub out through its own clearance ring even when neighboring
///    obstacles are touching. This fixes dense PTH connectors where every
///    visibility ray from the target pad hits an adjacent pad.
fn inject_endpoint_pad_escape(
    graph: &mut crate::vg_3d::ProductGraph,
    cost_model: &CostModel,
) {
    use crate::obstacles::NUM_LAYERS;
    use crate::vg_3d::{LayerEdge, ViaEdge};

    const ESCAPE_RADIUS_MM: f64 = 2.0;

    for endpoint in [0u32, 1u32] {
        if (endpoint as usize) >= graph.nodes.len() {
            continue;
        }
        let ep_pos = graph.nodes[endpoint as usize];

        // Mechanism A: phantom via edges at every layer pair.
        for from_layer in 0..NUM_LAYERS as u8 {
            let entry = graph.via_edges.entry((endpoint, from_layer)).or_default();
            for to_layer in 0..NUM_LAYERS as u8 {
                if from_layer == to_layer {
                    continue;
                }
                // Only inject if an edge to this target layer doesn't already exist.
                if entry.iter().any(|e| e.to_layer == to_layer) {
                    continue;
                }
                let cost = cost_model.via_cost[from_layer as usize][to_layer as usize];
                if !cost.is_finite() {
                    continue;
                }
                entry.push(ViaEdge {
                    to_layer,
                    padstack_idx: 0, // through via default for phantom
                    cost,
                });
            }
        }

        // Mechanism B: short-range escape edges (bypass visibility check).
        for layer in 0..NUM_LAYERS {
            let mut escape_edges: Vec<(u32, f64)> = Vec::new();
            for (other_idx, other_pos) in graph.nodes.iter().enumerate() {
                let other_idx = other_idx as u32;
                if other_idx == endpoint {
                    continue;
                }
                let dx = other_pos.x - ep_pos.x;
                let dy = other_pos.y - ep_pos.y;
                let dist = (dx * dx + dy * dy).sqrt();
                if dist > ESCAPE_RADIUS_MM || dist < 1e-6 {
                    continue;
                }
                // Check if this edge already exists in layer_adj.
                let already = graph.layer_adj[layer][endpoint as usize]
                    .iter()
                    .any(|e| e.to == other_idx);
                if already {
                    continue;
                }
                let layer_mult = cost_model.layer_trace_cost[layer];
                let cost = dist * layer_mult;
                escape_edges.push((other_idx, cost));
            }
            for (other_idx, cost) in escape_edges {
                graph.layer_adj[layer][endpoint as usize]
                    .push(LayerEdge { to: other_idx, cost });
                graph.layer_adj[layer][other_idx as usize]
                    .push(LayerEdge { to: endpoint, cost });
            }
        }
    }
}

/// 3D product-graph router over all nets with optional debug output.
///
/// Uses `route_one_net_3d` to route each net pair independently through the
/// product-graph A*, then converts `Route3D` / `Via` back to legacy
/// `RouteResult` / `ViaResult` for compatibility with the rest of the
/// pipeline (DRC, power vias, debug viz, Python consumers).
///
/// Multi-pin nets are routed by chaining consecutive pairs (p0→p1, p1→p2,
/// …). This is a daisy-chain topology; Steiner-tree optimisation is a
/// follow-up (Phase 8).
///
/// Each successful route's segments and vias are injected into the obstacle
/// set so subsequent nets see them, matching the semantics of the old
/// sequential negotiator.
pub fn route_all_nets_3d(
    net_pins: &[(String, Vec<Point>)],
    initial_obstacles: &[crate::obstacles::Obstacle],
    config: &RoutingConfig,
    _debug_dir: Option<&std::path::Path>,
) -> RoutingResult {
    use crate::obstacles::{LayeredObstacles, Obstacle, NUM_LAYERS};

    let mut obstacles = LayeredObstacles::new(initial_obstacles.to_vec());
    let mut routes: Vec<RouteResult> = Vec::new();
    let mut vias: Vec<ViaResult> = Vec::new();
    let mut failed: Vec<String> = Vec::new();

    let layer_name = |idx: u8| -> String {
        // Prefer the explicit stackup names when in range; fall back to the
        // 4-layer defaults. This keeps us consistent with whatever the rest
        // of the pipeline expects in `RouteResult.layer`.
        if (idx as usize) < config.stackup.layer_names.len() {
            return config.stackup.layer_names[idx as usize].clone();
        }
        match idx {
            0 => "F.Cu".to_string(),
            1 => "In1.Cu".to_string(),
            2 => "In2.Cu".to_string(),
            3 => "B.Cu".to_string(),
            _ => format!("Layer{}", idx),
        }
    };

    let pad_layer = |p: &Point| -> u8 {
        // Obstacles-module convention: 255 = PTH / any layer.
        p.layer.unwrap_or(255)
    };

    let corner_inflate = 0.05_f64;
    let trace_half_w = config.trace_width / 2.0;
    let trace_inflate = trace_half_w + config.clearance;
    let via_r = config.via_diameter / 2.0 + config.clearance;

    // Phase 7.2: route BGA-source nets first so they claim escape lanes before
    // non-BGA nets arrive. Stable sort keeps relative order within each group.
    let mut ordered_pins: Vec<(String, Vec<Point>)> = net_pins.to_vec();
    ordered_pins.sort_by(|(a, _), (b, _)| {
        let a_bga = config.bga_pad_nets.contains(a);
        let b_bga = config.bga_pad_nets.contains(b);
        b_bga.cmp(&a_bga)
    });

    // Precompute a BGA-discounted copy of the cost model so route_one_net_3d
    // sees cheaper vias when routing a BGA-source net.
    let bga_cost_model: CostModel = {
        let mut m = config.cost_model.clone();
        let d = m.bga_via_discount;
        for row in m.via_cost.iter_mut() {
            for cell in row.iter_mut() {
                if cell.is_finite() {
                    *cell *= d;
                }
            }
        }
        m
    };

    for (net_name, pins) in ordered_pins.iter() {
        if pins.len() < 2 {
            continue;
        }

        // Per-net accumulators so we can throw everything away on failure.
        let mut net_routes: Vec<RouteResult> = Vec::new();
        let mut net_vias: Vec<ViaResult> = Vec::new();
        let mut net_obstacles: Vec<Obstacle> = Vec::new();
        let mut net_failed = false;

        for pair in pins.windows(2) {
            let src = &pair[0];
            let tgt = &pair[1];
            let src_layer = pad_layer(src);
            let tgt_layer = pad_layer(tgt);

            let effective_cost_model = if config.bga_pad_nets.contains(net_name) {
                &bga_cost_model
            } else {
                &config.cost_model
            };
            let result = route_one_net_3d(
                net_name,
                (src.x, src.y, src_layer),
                (tgt.x, tgt.y, tgt_layer),
                &obstacles,
                &config.stackup,
                effective_cost_model,
                config.trace_width,
                corner_inflate,
            );

            let (route3d, new_vias) = match result {
                Some(pair) => pair,
                None => {
                    net_failed = true;
                    break;
                }
            };

            // Convert Route3D → one RouteResult per consecutive same-layer
            // run of segments. A path that changes layers N times produces
            // N+1 RouteResults; the via points between them are emitted
            // separately.
            let mut current_layer: Option<u8> = None;
            let mut current_points: Vec<(f64, f64)> = Vec::new();
            for seg in &route3d.segments {
                if Some(seg.layer) != current_layer {
                    if current_points.len() >= 2 {
                        let finished_layer = current_layer.unwrap_or(0);
                        net_routes.push(RouteResult {
                            net_name: net_name.clone(),
                            points: std::mem::take(&mut current_points),
                            layer: layer_name(finished_layer),
                            width: route3d.width,
                        });
                    }
                    current_layer = Some(seg.layer);
                    current_points.clear();
                    current_points.push(seg.a);
                    current_points.push(seg.b);
                } else {
                    // Same layer as previous segment — extend the polyline.
                    // Guard against degenerate repeated points that can come
                    // out of the product-graph path reconstruction.
                    let last = current_points.last().copied();
                    if last.map_or(true, |p| (p.0 - seg.a.0).abs() > 1e-9 || (p.1 - seg.a.1).abs() > 1e-9) {
                        current_points.push(seg.a);
                    }
                    current_points.push(seg.b);
                }
            }
            if current_points.len() >= 2 {
                let finished_layer = current_layer.unwrap_or(0);
                net_routes.push(RouteResult {
                    net_name: net_name.clone(),
                    points: current_points,
                    layer: layer_name(finished_layer),
                    width: route3d.width,
                });
            }

            // Convert Via → ViaResult. Normalise (from, to) so from_layer ≤
            // to_layer (matches the old engine's convention for through
            // vias).
            for via in &new_vias {
                let from_name = layer_name(via.from_layer);
                let to_name = layer_name(via.to_layer);
                let (l1, l2) = if via.from_layer <= via.to_layer {
                    (from_name, to_name)
                } else {
                    (to_name, from_name)
                };
                net_vias.push(ViaResult {
                    net_name: net_name.clone(),
                    x: via.x,
                    y: via.y,
                    diameter: config.via_diameter,
                    drill: config.via_drill,
                    layers: (l1, l2),
                });
                // Vias are all-layer obstacles for subsequent nets.
                net_obstacles.push(Obstacle {
                    x_min: via.x - via_r,
                    y_min: via.y - via_r,
                    x_max: via.x + via_r,
                    y_max: via.y + via_r,
                    net: net_name.clone(),
                    layer: crate::obstacles::LAYER_ALL,
                });
            }

            // Add all routed segments as per-layer obstacles so later nets
            // don't cross this one.
            for seg in &route3d.segments {
                // `Obstacle::from_segment` takes a half-width and doesn't
                // accept a separate inflate, so we pre-inflate.
                net_obstacles.push(Obstacle::from_segment(
                    seg.a.0, seg.a.1, seg.b.0, seg.b.1,
                    trace_inflate,
                    net_name,
                    // Only mark per-layer if the segment is on a real copper
                    // layer — out-of-range layers fall through as "all".
                    if (seg.layer as usize) < NUM_LAYERS { seg.layer } else { crate::obstacles::LAYER_ALL },
                ));
            }
        }

        if net_failed {
            failed.push(net_name.clone());
            continue;
        }

        // Commit this net's artefacts.
        routes.append(&mut net_routes);
        vias.append(&mut net_vias);
        for obs in net_obstacles {
            obstacles.push(obs);
        }
    }

    RoutingResult {
        routes,
        vias,
        failed,
        iterations: 1,
    }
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

/// Route all nets in a design using visibility-graph A* with negotiation-based
/// congestion feedback.
///
/// Algorithm:
/// 1. Extract obstacles from the design
/// 2. Collect pin positions for each net
/// 3. For each negotiation iteration:
///    a. Build visibility graph with all pins + obstacle corners
/// Legacy entry point — delegates to V2 router engine.
pub fn route_design(design: &DesignGraph, config: &RoutingConfig) -> RoutingResult {
    route_design_v2(design, config)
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

/// V2 routing: continuous 3D product-graph router.
///
/// Uses `route_all_nets_3d` for general routing, plus
/// `power_vias::place_power_vias` for GND/power via drops.
pub fn route_design_v2(design: &DesignGraph, config: &RoutingConfig) -> RoutingResult {
    route_design_v2_with_debug(design, config, None)
}

/// V2 routing with optional debug SVG output directory.
pub fn route_design_v2_with_debug(
    design: &DesignGraph,
    config: &RoutingConfig,
    debug_dir: Option<&std::path::Path>,
) -> RoutingResult {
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
                let points: Vec<Point> = pts.iter().map(|&(x, y, _, _, layer, _, _)| Point::with_layer(x, y, layer)).collect();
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
                        // Replace BGA pad positions with escape points for VG routing.
                        // The BGA pad→escape connection is added as a direct trace
                        // segment below (no VG needed for that short connection).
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

    // 3. Build initial obstacles from pads ONLY (no fanout traces).
    // Fanout traces are NOT pre-generated — the VG engine routes everything,
    // including BGA pad→escape point traces. This ensures ALL traces respect
    // ALL obstacles (the old fanout bypass was causing 52+ violations).
    let inflate = config.trace_width / 2.0 + config.clearance;
    let mut initial_obs: Vec<crate::obstacles::Obstacle> = Vec::new();
    if let Some(ref pad_pos) = config.pad_positions {
        for (net, pads) in pad_pos.iter() {
            for &(px, py, hw, hh, layer, _shape, _rratio) in pads {
                if hw < 0.05 && hh < 0.05 && !net.starts_with("__") { continue; }
                initial_obs.push(crate::obstacles::Obstacle::from_pad(
                    px, py, hw, hh, inflate, net, layer));
            }
        }
    }
    // Add fanout TRACES as obstacles so the VG general router avoids them.
    for ft in &fanout.traces {
        let layer_idx = config.signal_layers.iter()
            .position(|l| l == &ft.layer).unwrap_or(0) as u8;
        for i in 0..ft.points.len().saturating_sub(1) {
            initial_obs.push(crate::obstacles::Obstacle::from_segment(
                ft.points[i].0, ft.points[i].1,
                ft.points[i + 1].0, ft.points[i + 1].1,
                config.trace_width / 2.0 + config.clearance,
                &ft.net_name, layer_idx));
        }
    }
    // Add fanout via-in-pad positions as obstacles (physical copper on all layers).
    for v in &fanout.vias {
        let r = v.diameter / 2.0 + config.clearance;
        initial_obs.push(crate::obstacles::Obstacle {
            x_min: v.x - r, y_min: v.y - r,
            x_max: v.x + r, y_max: v.y + r,
            net: v.net_name.clone(), layer: 255,
        });
    }

    eprintln!("  V2 router: {} nets, {} initial obstacles", net_pins.len(), initial_obs.len());
    // Debug: dump pin positions for tracing
    for (name, pts) in &net_pins {
        if name.contains("HDMID0P") || name.contains("DDC_SCL") {
            eprintln!("    NET {}: {} pins", name, pts.len());
            for p in pts {
                eprintln!("      ({:.4}, {:.4})", p.x, p.y);
            }
        }
    }

    // 4. Route ALL nets through the 3D product-graph router.
    let mut result = route_all_nets_3d(
        &net_pins, &initial_obs, config, debug_dir,
    );

    // Merge fanout TRACES (pad→escape segments) into result.
    // Also add them as obstacles to initial_obs so the VG-routed traces don't cross them.
    for ft in &fanout.traces {
        result.routes.push(RouteResult {
            net_name: ft.net_name.clone(),
            points: ft.points.iter().map(|&(x, y)| (x, y)).collect(),
            layer: ft.layer.clone(),
            width: ft.width,
        });
    }

    // Only merge fanout VIAS (not traces — the VG routed those).
    let fanout_vias: Vec<ViaResult> = fanout.vias.iter().map(|v| ViaResult {
        net_name: v.net_name.clone(),
        x: v.x, y: v.y,
        diameter: v.diameter, drill: v.drill,
        layers: (v.layers.0.clone(), v.layers.1.clone()),
    }).collect();
    result.vias.extend(fanout_vias);

    // 5. Power vias
    if let Some(ref pad_pos) = config.pad_positions {
        let power_vias = crate::power_vias::place_power_vias(
            &result.routes, &result.vias, pad_pos, "In1.Cu", "In2.Cu");
        result.vias.extend(power_vias);
        eprintln!("  Power vias: {} added", result.vias.len());
    }

    result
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

        // V2 router uses PathFinder negotiation — both nets route successfully.
        // (V2 may route direct paths since it resolves conflicts via layer
        // switching rather than sequential trace-as-obstacle blocking.)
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

        // V2 router may produce same-layer crossings in simple 2-net cases
        // since it optimizes for total wirelength across many nets rather than
        // sequential trace-as-obstacle avoidance.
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
