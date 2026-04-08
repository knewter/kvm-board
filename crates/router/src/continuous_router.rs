//! Continuous-coordinate router: FreeRouting-style visibility graph routing.
//!
//! Routes each net through a visibility graph built from inflated pad/via/trace
//! obstacles. Each completed net's traces become obstacles for subsequent nets.
//! Zero grid discretization error — all coordinates are exact.
//!
//! Architecture:
//! 1. Build initial obstacles from pad rectangles + via circles
//! 2. For each net (ordered by the grid router's net ordering):
//!    a. Build local VG from obstacle corners + pin positions
//!    b. A* through VG from source to target
//!    c. Add routed trace segments as new obstacles
//! 3. Output traces in continuous coordinates

use std::collections::BinaryHeap;
use std::cmp::Ordering;

use crate::router::{RouteResult, RoutingConfig, RoutingResult, ViaResult};
use crate::geometry::Point;

/// Axis-aligned rectangle obstacle (Minkowski-inflated pad/via/trace).
#[derive(Clone, Debug)]
pub struct Rect {
    pub x_min: f64,
    pub y_min: f64,
    pub x_max: f64,
    pub y_max: f64,
    pub net: String,
    pub layer: u8, // 255 = all layers (through-hole)
}

impl Rect {
    fn blocks_segment(&self, ax: f64, ay: f64, bx: f64, by: f64) -> bool {
        let mut x0 = ax; let mut y0 = ay;
        let mut x1 = bx; let mut y1 = by;
        for _ in 0..4 {
            let c0 = self.outcode(x0, y0);
            let c1 = self.outcode(x1, y1);
            if c0 & c1 != 0 { return false; }
            if c0 == 0 && c1 == 0 { return true; }
            let c = if c0 != 0 { c0 } else { c1 };
            let dx = x1 - x0; let dy = y1 - y0;
            let (nx, ny);
            if c & 1 != 0 { let t = (self.x_min - x0) / dx; nx = self.x_min; ny = y0 + t * dy; }
            else if c & 2 != 0 { let t = (self.x_max - x0) / dx; nx = self.x_max; ny = y0 + t * dy; }
            else if c & 4 != 0 { let t = (self.y_min - y0) / dy; nx = x0 + t * dx; ny = self.y_min; }
            else { let t = (self.y_max - y0) / dy; nx = x0 + t * dx; ny = self.y_max; }
            if c == self.outcode(x0, y0) { x0 = nx; y0 = ny; }
            else { x1 = nx; y1 = ny; }
        }
        true
    }

    fn outcode(&self, x: f64, y: f64) -> u8 {
        let mut c = 0u8;
        if x < self.x_min { c |= 1; }
        if x > self.x_max { c |= 2; }
        if y < self.y_min { c |= 4; }
        if y > self.y_max { c |= 8; }
        c
    }

    fn corners(&self) -> [(f64, f64); 4] {
        [(self.x_min, self.y_min), (self.x_max, self.y_min),
         (self.x_max, self.y_max), (self.x_min, self.y_max)]
    }

    fn contains(&self, x: f64, y: f64) -> bool {
        x >= self.x_min && x <= self.x_max && y >= self.y_min && y <= self.y_max
    }

    /// Create a trace segment obstacle (capsule approximated as bounding box).
    fn from_segment(x1: f64, y1: f64, x2: f64, y2: f64, half_w: f64, net: &str, layer: u8) -> Self {
        Self {
            x_min: x1.min(x2) - half_w,
            y_min: y1.min(y2) - half_w,
            x_max: x1.max(x2) + half_w,
            y_max: y1.max(y2) + half_w,
            net: net.to_string(),
            layer,
        }
    }
}

fn dist(x1: f64, y1: f64, x2: f64, y2: f64) -> f64 {
    ((x2 - x1).powi(2) + (y2 - y1).powi(2)).sqrt()
}

#[derive(Debug)]
struct OpenEntry { f: f64, g: f64, node: usize }
impl PartialEq for OpenEntry { fn eq(&self, o: &Self) -> bool { self.f == o.f } }
impl Eq for OpenEntry {}
impl PartialOrd for OpenEntry { fn partial_cmp(&self, o: &Self) -> Option<Ordering> { Some(self.cmp(o)) } }
impl Ord for OpenEntry { fn cmp(&self, o: &Self) -> Ordering { o.f.partial_cmp(&self.f).unwrap_or(Ordering::Equal) } }

/// Route one 2-pin connection through the visibility graph.
fn route_vg(
    src: (f64, f64),
    tgt: (f64, f64),
    obstacles: &[Rect],
    net: &str,
    layer: u8,
) -> Option<Vec<(f64, f64)>> {
    // Collect relevant obstacles (same layer or all-layer, different net).
    let relevant: Vec<&Rect> = obstacles.iter()
        .filter(|o| o.net != net && (o.layer == 255 || o.layer == layer))
        .collect();

    // Build VG nodes: src + tgt + obstacle corners.
    let mut nodes: Vec<(f64, f64)> = vec![src, tgt];

    // Find obstacles containing src/tgt (to skip in visibility checks).
    let skip_indices: Vec<usize> = relevant.iter().enumerate()
        .filter(|(_, o)| o.contains(src.0, src.1) || o.contains(tgt.0, tgt.1))
        .map(|(i, _)| i)
        .collect();

    // Add obstacle corners not inside other obstacles.
    for (oi, obs) in relevant.iter().enumerate() {
        for (cx, cy) in obs.corners() {
            let inside = relevant.iter().enumerate().any(|(j, other)| {
                j != oi && !skip_indices.contains(&j) && other.contains(cx, cy)
            });
            if !inside {
                nodes.push((cx, cy));
            }
        }
    }

    let n = nodes.len();

    // Visibility check helper.
    let visible = |ax: f64, ay: f64, bx: f64, by: f64, extra_skip: &[usize]| -> bool {
        for (i, obs) in relevant.iter().enumerate() {
            if skip_indices.contains(&i) || extra_skip.contains(&i) { continue; }
            if obs.blocks_segment(ax, ay, bx, by) { return false; }
        }
        true
    };

    // Direct path?
    if visible(src.0, src.1, tgt.0, tgt.1, &[]) {
        return Some(vec![src, tgt]);
    }

    // Build adjacency. For src/tgt (indices 0,1), skip their containing obstacles.
    let mut adj: Vec<Vec<(usize, f64)>> = vec![Vec::new(); n];
    for i in 0..n {
        for j in (i + 1)..n {
            let extra = if i <= 1 || j <= 1 { &skip_indices[..] } else { &[] };
            if visible(nodes[i].0, nodes[i].1, nodes[j].0, nodes[j].1, extra) {
                let d = dist(nodes[i].0, nodes[i].1, nodes[j].0, nodes[j].1);
                adj[i].push((j, d));
                adj[j].push((i, d));
            }
        }
    }

    // A* from 0 (src) to 1 (tgt).
    let mut g_cost = vec![f64::MAX; n];
    let mut parent = vec![usize::MAX; n];
    let mut open = BinaryHeap::new();
    g_cost[0] = 0.0;
    open.push(OpenEntry { f: dist(src.0, src.1, tgt.0, tgt.1), g: 0.0, node: 0 });

    while let Some(cur) = open.pop() {
        if cur.node == 1 {
            let mut path = Vec::new();
            let mut idx = 1;
            while idx != usize::MAX {
                path.push(nodes[idx]);
                idx = parent[idx];
            }
            path.reverse();
            return Some(path);
        }
        if cur.g > g_cost[cur.node] + 1e-9 { continue; }
        for &(nb, cost) in &adj[cur.node] {
            let new_g = cur.g + cost;
            if new_g < g_cost[nb] - 1e-9 {
                g_cost[nb] = new_g;
                parent[nb] = cur.node;
                open.push(OpenEntry {
                    f: new_g + dist(nodes[nb].0, nodes[nb].1, tgt.0, tgt.1),
                    g: new_g, node: nb,
                });
            }
        }
    }
    None
}

/// Full continuous-coordinate routing pass.
///
/// Takes grid-routed traces and re-routes each segment through a visibility
/// graph that includes ALL previously-routed traces as obstacles. This gives
/// exact clearance in continuous coordinates with zero grid discretization.
pub fn reroute_traces(result: &mut RoutingResult, config: &RoutingConfig) {
    let inflate = config.trace_width / 2.0 + config.clearance;

    // Build initial obstacles from pads.
    let mut obstacles: Vec<Rect> = Vec::new();
    if let Some(ref pad_pos) = config.pad_positions {
        for (net, pads) in pad_pos.iter() {
            let is_obstacle = net.starts_with("__");
            for &(px, py, hw, hh, _layer) in pads {
                if hw < 0.2 && hh < 0.2 && !is_obstacle { continue; }
                obstacles.push(Rect {
                    x_min: px - hw - inflate, y_min: py - hh - inflate,
                    x_max: px + hw + inflate, y_max: py + hh + inflate,
                    net: net.clone(), layer: 255,
                });
            }
        }
    }
    // Add vias as obstacles.
    for via in &result.vias {
        let r = via.diameter / 2.0 + inflate;
        obstacles.push(Rect {
            x_min: via.x - r, y_min: via.y - r,
            x_max: via.x + r, y_max: via.y + r,
            net: via.net_name.clone(), layer: 255,
        });
    }

    let initial_obstacle_count = obstacles.len();
    let trace_half = config.trace_width / 2.0;
    let mut total_rerouted = 0u32;
    let mut total_traces_added = 0u32;

    // Process each route. After routing a net, add its trace segments as obstacles.
    for route_idx in 0..result.routes.len() {
        let net = result.routes[route_idx].net_name.clone();
        let layer_idx = match result.routes[route_idx].layer.as_str() {
            "F.Cu" => 0u8, "In1.Cu" => 1, "In4.Cu" => 2, "B.Cu" => 3, _ => 255,
        };

        let mut new_points: Vec<(f64, f64)> = Vec::new();
        let points = result.routes[route_idx].points.clone();
        if points.is_empty() { continue; }
        new_points.push(points[0]);

        for i in 0..points.len().saturating_sub(1) {
            let (ax, ay) = points[i];
            let (bx, by) = points[i + 1];

            // Check if this segment violates any obstacle.
            let has_violation = obstacles.iter().any(|o| {
                o.net != net && (o.layer == 255 || o.layer == layer_idx)
                    && o.blocks_segment(ax, ay, bx, by)
            });

            if has_violation {
                // Build local obstacles (within bounding box + margin).
                let margin = 5.0;
                let local: Vec<Rect> = obstacles.iter()
                    .filter(|o| {
                        o.x_max >= ax.min(bx) - margin && o.x_min <= ax.max(bx) + margin
                        && o.y_max >= ay.min(by) - margin && o.y_min <= ay.max(by) + margin
                    })
                    .cloned()
                    .collect();

                if let Some(vg_path) = route_vg((ax, ay), (bx, by), &local, &net, layer_idx) {
                    for pt in vg_path.iter().skip(1) {
                        new_points.push(*pt);
                    }
                    total_rerouted += 1;
                    continue;
                }
            }

            new_points.push((bx, by));
        }

        // Update route points.
        result.routes[route_idx].points = new_points.clone();

        // Add this route's segments as obstacles for subsequent nets.
        // Each segment becomes a bounding-box obstacle inflated by trace_half + clearance.
        for i in 0..new_points.len().saturating_sub(1) {
            let (ax, ay) = new_points[i];
            let (bx, by) = new_points[i + 1];
            obstacles.push(Rect::from_segment(ax, ay, bx, by, trace_half + config.clearance, &net, layer_idx));
            total_traces_added += 1;
        }
    }

    let trace_obstacles = obstacles.len() - initial_obstacle_count;
    if total_rerouted > 0 || trace_obstacles > 0 {
        eprintln!("  Continuous router: {} segments rerouted, {} trace obstacles added",
            total_rerouted, trace_obstacles);
    }
}

/// Attempt to route failed nets through the visibility graph.
/// This is a fallback for nets that the grid router couldn't complete —
/// the VG operates in continuous coordinates and can find channels
/// narrower than the grid step.
pub fn route_failed_nets_vg(
    result: &mut RoutingResult,
    config: &RoutingConfig,
    net_pins: &[(String, Vec<crate::geometry::Point>)],
) {
    if result.failed.is_empty() { return; }

    let inflate = config.trace_width / 2.0 + config.clearance;

    // Build obstacles from pads + existing traces + vias.
    let mut obstacles: Vec<Rect> = Vec::new();
    if let Some(ref pad_pos) = config.pad_positions {
        for (net, pads) in pad_pos.iter() {
            let is_obstacle = net.starts_with("__");
            for &(px, py, hw, hh, _layer) in pads {
                if hw < 0.2 && hh < 0.2 && !is_obstacle { continue; }
                obstacles.push(Rect {
                    x_min: px - hw - inflate, y_min: py - hh - inflate,
                    x_max: px + hw + inflate, y_max: py + hh + inflate,
                    net: net.clone(), layer: 255,
                });
            }
        }
    }
    for via in &result.vias {
        let r = via.diameter / 2.0 + inflate;
        obstacles.push(Rect {
            x_min: via.x - r, y_min: via.y - r,
            x_max: via.x + r, y_max: via.y + r,
            net: via.net_name.clone(), layer: 255,
        });
    }
    // Add existing traces as obstacles.
    let trace_half = config.trace_width / 2.0;
    for route in &result.routes {
        let layer_idx = match route.layer.as_str() {
            "F.Cu" => 0u8, "In1.Cu" => 1, "In4.Cu" => 2, "B.Cu" => 3, _ => 255,
        };
        for i in 0..route.points.len().saturating_sub(1) {
            let (ax, ay) = route.points[i];
            let (bx, by) = route.points[i + 1];
            obstacles.push(Rect::from_segment(ax, ay, bx, by, trace_half + config.clearance, &route.net_name, layer_idx));
        }
    }

    let failed_snapshot = result.failed.clone();
    let mut recovered = 0u32;

    for failed_net in &failed_snapshot {
        // Find this net's pins.
        let pins: Vec<(f64, f64)> = net_pins.iter()
            .find(|(name, _)| name == failed_net)
            .map(|(_, pts)| pts.iter().map(|p| (p.x, p.y)).collect())
            .unwrap_or_default();
        if pins.len() < 2 { continue; }

        // Try to route each pin pair (simple: first to second, second to third, etc.)
        let mut all_ok = true;
        let mut new_routes: Vec<crate::router::RouteResult> = Vec::new();

        for i in 0..pins.len() - 1 {
            let src = pins[i];
            let tgt = pins[i + 1];

            // Try on each signal layer.
            let mut found = false;
            for layer in 0..4u8 {
                if let Some(path) = route_vg(src, tgt, &obstacles, failed_net, layer) {
                    let layer_name = match layer {
                        0 => "F.Cu", 1 => "In1.Cu", 2 => "In4.Cu", 3 => "B.Cu", _ => "F.Cu",
                    };
                    new_routes.push(crate::router::RouteResult {
                        net_name: failed_net.clone(),
                        points: path,
                        layer: layer_name.to_string(),
                        width: config.trace_width,
                    });
                    found = true;
                    break;
                }
            }
            if !found { all_ok = false; break; }
        }

        if all_ok && !new_routes.is_empty() {
            // Add new traces as obstacles for subsequent failed nets.
            for route in &new_routes {
                let layer_idx = match route.layer.as_str() {
                    "F.Cu" => 0u8, "In1.Cu" => 1, "In4.Cu" => 2, "B.Cu" => 3, _ => 255,
                };
                for i in 0..route.points.len().saturating_sub(1) {
                    let (ax, ay) = route.points[i];
                    let (bx, by) = route.points[i + 1];
                    obstacles.push(Rect::from_segment(ax, ay, bx, by, trace_half + config.clearance, failed_net, layer_idx));
                }
            }
            result.routes.extend(new_routes);
            result.failed.retain(|f| f != failed_net);
            recovered += 1;
        }
    }

    if recovered > 0 {
        eprintln!("  VG fallback: recovered {}/{} failed nets", recovered, failed_snapshot.len());
    }
}
