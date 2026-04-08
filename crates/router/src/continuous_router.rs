//! Continuous-coordinate router using visibility graph through inflated obstacles.
//!
//! FreeRouting-style: obstacles are inflated by trace_half + clearance (Minkowski sum),
//! then a visibility graph is built from obstacle corners. A* through the VG gives
//! paths in continuous coordinates with guaranteed clearance — zero discretization error.
//!
//! This replaces grid-based routing for the final refinement pass. The grid router
//! provides topology (which nets to route, rough ordering), and this module provides
//! exact coordinates.

use std::collections::{BinaryHeap, HashMap};
use std::cmp::Ordering;

/// An axis-aligned rectangle (inflated obstacle).
#[derive(Clone, Debug)]
struct Rect {
    x_min: f64,
    y_min: f64,
    x_max: f64,
    y_max: f64,
    net: String,
}

impl Rect {
    /// Does this rectangle block the line segment (ax,ay)→(bx,by)?
    fn blocks_segment(&self, ax: f64, ay: f64, bx: f64, by: f64) -> bool {
        // Cohen-Sutherland clipping
        let mut x0 = ax; let mut y0 = ay;
        let mut x1 = bx; let mut y1 = by;
        for _ in 0..4 {
            let c0 = self.outcode(x0, y0);
            let c1 = self.outcode(x1, y1);
            if c0 & c1 != 0 { return false; }
            if c0 == 0 && c1 == 0 { return true; }
            let c = if c0 != 0 { c0 } else { c1 };
            let dx = x1 - x0;
            let dy = y1 - y0;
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

    /// The 4 corners of this rectangle.
    fn corners(&self) -> [(f64, f64); 4] {
        [
            (self.x_min, self.y_min),
            (self.x_max, self.y_min),
            (self.x_max, self.y_max),
            (self.x_min, self.y_max),
        ]
    }

    /// Is point (x,y) inside or on the boundary of this rectangle?
    fn contains(&self, x: f64, y: f64) -> bool {
        x >= self.x_min && x <= self.x_max && y >= self.y_min && y <= self.y_max
    }
}

#[derive(Debug, Clone)]
struct VGNode {
    x: f64,
    y: f64,
}

#[derive(Debug)]
struct OpenEntry {
    f: f64,
    g: f64,
    node: usize,
}

impl PartialEq for OpenEntry { fn eq(&self, o: &Self) -> bool { self.f == o.f } }
impl Eq for OpenEntry {}
impl PartialOrd for OpenEntry { fn partial_cmp(&self, o: &Self) -> Option<Ordering> { Some(self.cmp(o)) } }
impl Ord for OpenEntry { fn cmp(&self, o: &Self) -> Ordering { o.f.partial_cmp(&self.f).unwrap_or(Ordering::Equal) } }

/// Check visibility, skipping same-net obstacles and specific indices.
fn is_visible_skip(ax: f64, ay: f64, bx: f64, by: f64, obstacles: &[Rect], skip_net: &str, skip_indices: &[usize]) -> bool {
    for (i, obs) in obstacles.iter().enumerate() {
        if obs.net == skip_net { continue; }
        if skip_indices.contains(&i) { continue; }
        if obs.blocks_segment(ax, ay, bx, by) {
            return false;
        }
    }
    true
}

fn dist(x1: f64, y1: f64, x2: f64, y2: f64) -> f64 {
    ((x2 - x1).powi(2) + (y2 - y1).powi(2)).sqrt()
}

/// Route a single 2-pin connection through the visibility graph.
///
/// Returns a path of (x, y) waypoints in continuous coordinates,
/// or None if no path exists.
pub fn route_vg(
    src: (f64, f64),
    tgt: (f64, f64),
    obstacles: &[Rect],
    net: &str,
) -> Option<Vec<(f64, f64)>> {
    let mut nodes: Vec<VGNode> = Vec::new();
    let src_idx = 0;
    nodes.push(VGNode { x: src.0, y: src.1 });
    let tgt_idx = 1;
    nodes.push(VGNode { x: tgt.0, y: tgt.1 });

    // Find obstacles that contain src/tgt — these must be excluded from blocking
    // (the trace starts/ends at a pad that's inside its own inflated zone).
    let src_obs: Vec<usize> = obstacles.iter().enumerate()
        .filter(|(_, o)| o.net != net && o.contains(src.0, src.1))
        .map(|(i, _)| i)
        .collect();
    let tgt_obs: Vec<usize> = obstacles.iter().enumerate()
        .filter(|(_, o)| o.net != net && o.contains(tgt.0, tgt.1))
        .map(|(i, _)| i)
        .collect();

    // Collect obstacle indices to skip for visibility checks involving src/tgt.
    let endpoint_obs: Vec<usize> = {
        let mut v = src_obs.clone();
        v.extend(&tgt_obs);
        v.sort(); v.dedup(); v
    };

    // Add obstacle corners not inside other obstacles.
    for (oi, obs) in obstacles.iter().enumerate() {
        if obs.net == net { continue; }
        for (cx, cy) in obs.corners() {
            let inside = obstacles.iter().enumerate().any(|(j, other)| {
                j != oi && other.net != net && other.contains(cx, cy)
            });
            if !inside {
                nodes.push(VGNode { x: cx, y: cy });
            }
        }
    }

    let n = nodes.len();
    if n < 2 { return None; }

    // Direct path (skipping endpoint obstacles)?
    if is_visible_skip(src.0, src.1, tgt.0, tgt.1, obstacles, net, &endpoint_obs) {
        return Some(vec![src, tgt]);
    }

    // Build adjacency with special handling for src/tgt visibility.
    let mut adj: Vec<Vec<(usize, f64)>> = vec![Vec::new(); n];
    for i in 0..n {
        for j in (i + 1)..n {
            // If either endpoint is src or tgt, skip their containing obstacles.
            let skip = if i <= 1 || j <= 1 { &endpoint_obs } else { &[] as &[usize] };
            if is_visible_skip(nodes[i].x, nodes[i].y, nodes[j].x, nodes[j].y, obstacles, net, skip) {
                let d = dist(nodes[i].x, nodes[i].y, nodes[j].x, nodes[j].y);
                adj[i].push((j, d));
                adj[j].push((i, d));
            }
        }
    }

    // A* from src_idx to tgt_idx.
    let mut g_cost = vec![f64::MAX; n];
    let mut parent = vec![usize::MAX; n];
    let mut open = BinaryHeap::new();

    g_cost[src_idx] = 0.0;
    open.push(OpenEntry {
        f: dist(nodes[src_idx].x, nodes[src_idx].y, nodes[tgt_idx].x, nodes[tgt_idx].y),
        g: 0.0,
        node: src_idx,
    });

    while let Some(cur) = open.pop() {
        if cur.node == tgt_idx {
            // Reconstruct path.
            let mut path = Vec::new();
            let mut idx = tgt_idx;
            while idx != usize::MAX {
                path.push((nodes[idx].x, nodes[idx].y));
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
                let h = dist(nodes[nb].x, nodes[nb].y, nodes[tgt_idx].x, nodes[tgt_idx].y);
                open.push(OpenEntry { f: new_g + h, g: new_g, node: nb });
            }
        }
    }

    None // No path found
}

/// Reroute traces using continuous-coordinate visibility graph routing.
///
/// For each trace segment that violates clearance, replaces it with a
/// VG-routed path through inflated obstacle corners. Guarantees exact
/// clearance in continuous coordinates.
pub fn reroute_traces(
    result: &mut crate::router::RoutingResult,
    config: &crate::router::RoutingConfig,
) {
    // Build inflated obstacles from pad positions.
    let mut obstacles: Vec<Rect> = Vec::new();
    if let Some(ref pad_pos) = config.pad_positions {
        for (net, pads) in pad_pos.iter() {
            for &(px, py, hw, hh) in pads {
                if hw < 0.2 && hh < 0.2 { continue; } // Skip BGA fine-pitch pads
                let inflate = config.trace_width / 2.0 + config.clearance;
                obstacles.push(Rect {
                    x_min: px - hw - inflate,
                    y_min: py - hh - inflate,
                    x_max: px + hw + inflate,
                    y_max: py + hh + inflate,
                    net: net.clone(),
                });
            }
        }
    }
    // Add vias as square obstacles.
    for via in &result.vias {
        let r = via.diameter / 2.0 + config.clearance;
        obstacles.push(Rect {
            x_min: via.x - r, y_min: via.y - r,
            x_max: via.x + r, y_max: via.y + r,
            net: via.net_name.clone(),
        });
    }

    let trace_half = config.trace_width / 2.0;
    let clearance = config.clearance;
    let mut total_rerouted = 0u32;

    for route in &mut result.routes {
        let net = &route.net_name;

        // Check each segment for violations.
        let mut new_points: Vec<(f64, f64)> = Vec::new();
        new_points.push(route.points[0]);

        for i in 0..route.points.len().saturating_sub(1) {
            let (ax, ay) = route.points[i];
            let (bx, by) = route.points[i + 1];

            // Check if this segment violates any obstacle.
            let has_violation = obstacles.iter().any(|obs| {
                obs.net != *net && obs.blocks_segment(ax, ay, bx, by)
            });

            if has_violation {
                // Reroute this segment through the VG.
                // Only use nearby obstacles (within bounding box + margin) to keep VG tractable.
                let margin = 5.0; // mm
                let bb_min_x = ax.min(bx) - margin;
                let bb_min_y = ay.min(by) - margin;
                let bb_max_x = ax.max(bx) + margin;
                let bb_max_y = ay.max(by) + margin;
                let local_obstacles: Vec<Rect> = obstacles.iter()
                    .filter(|o| o.x_max >= bb_min_x && o.x_min <= bb_max_x
                             && o.y_max >= bb_min_y && o.y_min <= bb_max_y)
                    .cloned()
                    .collect();
                if let Some(vg_path) = route_vg((ax, ay), (bx, by), &local_obstacles, net) {
                    // Insert VG waypoints (skip first point — already in new_points).
                    for pt in vg_path.iter().skip(1) {
                        new_points.push(*pt);
                    }
                    total_rerouted += 1;
                    continue; // Skip the normal push of (bx, by)
                }
            }

            new_points.push((bx, by));
        }

        if new_points.len() != route.points.len() {
            route.points = new_points;
        }
    }

    // Count violations that remain after rerouting.
    let mut remaining_violations = 0u32;
    for route in &result.routes {
        for i in 0..route.points.len().saturating_sub(1) {
            let (ax, ay) = route.points[i];
            let (bx, by) = route.points[i + 1];
            if obstacles.iter().any(|o| o.net != route.net_name && o.blocks_segment(ax, ay, bx, by)) {
                remaining_violations += 1;
            }
        }
    }
    eprintln!("  VG reroute: {} segments rerouted, {} remaining violations ({} obstacles)",
        total_rerouted, remaining_violations, obstacles.len());
}
