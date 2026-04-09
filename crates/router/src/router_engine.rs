//! Continuous-coordinate visibility-graph router with push-and-shove.

use crate::router::{RoutingConfig, RoutingResult, RouteResult, ViaResult};
use crate::geometry::Point;
use std::collections::BinaryHeap;
use std::cmp::Ordering;

/// Axis-aligned rectangle obstacle with net and layer.
#[derive(Clone, Debug)]
pub struct Obstacle {
    pub x_min: f64,
    pub y_min: f64,
    pub x_max: f64,
    pub y_max: f64,
    pub net: String,
    pub layer: u8,
}

impl Obstacle {
    pub fn from_pad(x: f64, y: f64, hw: f64, hh: f64, inflate: f64, net: &str, layer: u8) -> Self {
        Self {
            x_min: x - hw - inflate, y_min: y - hh - inflate,
            x_max: x + hw + inflate, y_max: y + hh + inflate,
            net: net.to_string(), layer,
        }
    }

    pub fn from_segment(x1: f64, y1: f64, x2: f64, y2: f64, half_w: f64, net: &str, layer: u8) -> Self {
        Self {
            x_min: x1.min(x2) - half_w, y_min: y1.min(y2) - half_w,
            x_max: x1.max(x2) + half_w, y_max: y1.max(y2) + half_w,
            net: net.to_string(), layer,
        }
    }

    pub fn corners(&self) -> [(f64, f64); 4] {
        [(self.x_min, self.y_min), (self.x_max, self.y_min),
         (self.x_max, self.y_max), (self.x_min, self.y_max)]
    }

    pub fn contains(&self, x: f64, y: f64) -> bool {
        x >= self.x_min && x <= self.x_max && y >= self.y_min && y <= self.y_max
    }

    /// Strict containment (point must be INSIDE, not on boundary).
    pub fn contains_strict(&self, x: f64, y: f64) -> bool {
        x > self.x_min && x < self.x_max && y > self.y_min && y < self.y_max
    }
}

use rstar::{RTree, RTreeObject, AABB};

impl RTreeObject for Obstacle {
    type Envelope = AABB<[f64; 2]>;
    fn envelope(&self) -> Self::Envelope {
        AABB::from_corners([self.x_min, self.y_min], [self.x_max, self.y_max])
    }
}

impl Obstacle {
    /// Cohen-Sutherland segment-vs-rectangle intersection test.
    pub fn blocks_segment(&self, ax: f64, ay: f64, bx: f64, by: f64) -> bool {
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

    /// Check if a trace segment (with half-width) violates clearance from this obstacle.
    /// This is the capsule-vs-rectangle check: does any point on the segment come
    /// within `half_width` of the obstacle boundary?
    pub fn blocks_capsule(&self, ax: f64, ay: f64, bx: f64, by: f64, half_width: f64) -> bool {
        // Expand obstacle by half_width and check zero-width line intersection
        let expanded = Obstacle {
            x_min: self.x_min - half_width,
            y_min: self.y_min - half_width,
            x_max: self.x_max + half_width,
            y_max: self.y_max + half_width,
            net: self.net.clone(),
            layer: self.layer,
        };
        expanded.blocks_segment(ax, ay, bx, by)
    }
}

/// Build an R-tree from obstacles.
pub fn build_rtree(obstacles: &[Obstacle]) -> RTree<Obstacle> {
    RTree::bulk_load(obstacles.to_vec())
}

/// Query obstacles whose bounding boxes overlap a square region around (x, y).
pub fn query_nearby<'a>(tree: &'a RTree<Obstacle>, x: f64, y: f64, radius: f64) -> Vec<&'a Obstacle> {
    let envelope = AABB::from_corners([x - radius, y - radius], [x + radius, y + radius]);
    tree.locate_in_envelope(&envelope).collect()
}

fn dist(x1: f64, y1: f64, x2: f64, y2: f64) -> f64 {
    ((x2 - x1).powi(2) + (y2 - y1).powi(2)).sqrt()
}

#[derive(Debug)]
struct VgEntry { f: f64, g: f64, node: usize }
impl PartialEq for VgEntry { fn eq(&self, o: &Self) -> bool { self.f == o.f } }
impl Eq for VgEntry {}
impl PartialOrd for VgEntry { fn partial_cmp(&self, o: &Self) -> Option<Ordering> { Some(self.cmp(o)) } }
impl Ord for VgEntry { fn cmp(&self, o: &Self) -> Ordering { o.f.partial_cmp(&self.f).unwrap_or(Ordering::Equal) } }

/// Simplify a VG path by removing unnecessary waypoints.
/// For each point, check if it can be skipped (direct visibility from prev to next).
/// Then snap remaining segments to 45/90 degree angles where possible.
fn simplify_path(
    path: &[(f64, f64)],
    _all_obstacles: &[Obstacle],
    relevant: &[&Obstacle],
    _net: &str,
    _layer: u8,
    _skip_indices: &[usize],
) -> Vec<(f64, f64)> {
    if path.len() <= 2 { return path.to_vec(); }

    // NO skip_indices during simplification — check ALL obstacles.
    // During VG search, skipping src/tgt-containing obstacles is needed for escape.
    // During simplification, removing waypoints must respect ALL obstacles.
    let visible = |ax: f64, ay: f64, bx: f64, by: f64| -> bool {
        for obs in relevant.iter() {
            if obs.blocks_segment(ax, ay, bx, by) { return false; }
        }
        true
    };

    // Greedy simplification: keep points only when they're needed
    let mut simplified = vec![path[0]];
    let mut i = 0;
    while i < path.len() - 1 {
        // Find the farthest point directly visible from current
        let mut farthest = i + 1;
        for j in (i + 2)..path.len() {
            if visible(path[i].0, path[i].1, path[j].0, path[j].1) {
                farthest = j;
            }
        }
        simplified.push(path[farthest]);
        i = farthest;
    }

    simplified
}

/// Compute an escape point for a pin inside a foreign obstacle.
/// Returns the nearest point just outside all foreign obstacles, or the
/// pin itself if it's already in free space.
fn escape_from_obstacles(
    pin: (f64, f64),
    obstacles: &[Obstacle],
    net: &str,
    layer: u8,
) -> (f64, f64) {
    let foreign: Vec<&Obstacle> = obstacles.iter()
        .filter(|o| o.net != net && (o.layer == 255 || o.layer == layer))
        .filter(|o| o.contains(pin.0, pin.1))
        .collect();

    if foreign.is_empty() { return pin; }

    // Find nearest boundary point in 8 directions
    let margin = 0.02;
    let mut best: Option<(f64, f64, f64)> = None; // (x, y, dist)

    for obs in &foreign {
        let candidates = [
            (obs.x_min - margin, pin.1),
            (obs.x_max + margin, pin.1),
            (pin.0, obs.y_min - margin),
            (pin.0, obs.y_max + margin),
            (obs.x_min - margin, obs.y_min - margin),
            (obs.x_max + margin, obs.y_min - margin),
            (obs.x_min - margin, obs.y_max + margin),
            (obs.x_max + margin, obs.y_max + margin),
        ];

        for &(cx, cy) in &candidates {
            // Must be outside ALL foreign obstacles
            let clear = !foreign.iter().any(|o| o.contains_strict(cx, cy));
            if clear {
                let d = dist(pin.0, pin.1, cx, cy);
                if best.as_ref().map_or(true, |(_, _, bd)| d < *bd) {
                    best = Some((cx, cy, d));
                }
            }
        }
    }

    best.map(|(x, y, _)| (x, y)).unwrap_or(pin)
}

/// Route one 2-pin connection through the visibility graph.
/// Returns None if no path exists.
pub fn route_vg(
    src: (f64, f64),
    tgt: (f64, f64),
    obstacles: &[Obstacle],
    net: &str,
    layer: u8,
) -> Option<Vec<(f64, f64)>> {
    route_vg_perturbed(src, tgt, obstacles, net, layer, 0.0)
}

/// Route with perturbation for DRC-aware rerouting.
/// `perturbation` adds randomness to corner offsets so each iteration finds different paths.
pub fn route_vg_perturbed(
    src: (f64, f64),
    tgt: (f64, f64),
    obstacles: &[Obstacle],
    net: &str,
    layer: u8,
    perturbation: f64,
) -> Option<Vec<(f64, f64)>> {
    route_vg_inner(src, tgt, obstacles, net, layer, false, perturbation).map(|(path, _)| path)
}

/// Route with VG node collection for debug visualization.
pub fn route_vg_with_nodes(
    src: (f64, f64),
    tgt: (f64, f64),
    obstacles: &[Obstacle],
    net: &str,
    layer: u8,
) -> Option<(Vec<(f64, f64)>, Vec<(f64, f64)>)> {
    route_vg_inner(src, tgt, obstacles, net, layer, true, 0.0)
}

/// Convert arbitrary-angle path to octilinear (0/45/90 degree segments).
/// For each segment not at a legal angle, insert an L-bend:
/// go along the dominant axis, then 45-degree diagonal for the remainder.
fn to_octilinear(path: &[(f64, f64)], obstacles: &[Obstacle], net: &str, layer: u8) -> Vec<(f64, f64)> {
    if path.len() <= 1 { return path.to_vec(); }

    let relevant: Vec<&Obstacle> = obstacles.iter()
        .filter(|o| o.net != net && (o.layer == 255 || o.layer == layer))
        .collect();

    // Use capsule check (trace has width) for L-bend clearance
    let trace_hw = 0.05; // half of 0.1mm trace width
    let is_clear = |ax: f64, ay: f64, bx: f64, by: f64| -> bool {
        relevant.iter().all(|o| !o.blocks_capsule(ax, ay, bx, by, trace_hw))
    };

    let mut result = vec![path[0]];

    for i in 0..path.len() - 1 {
        let (ax, ay) = path[i];
        let (bx, by) = path[i + 1];
        let dx = bx - ax;
        let dy = by - ay;

        // Check if already at a legal angle (0, 45, 90, etc.)
        let adx = dx.abs();
        let ady = dy.abs();
        let is_legal = adx < 0.01 || ady < 0.01 || (adx - ady).abs() < 0.01;

        if is_legal {
            result.push((bx, by));
            continue;
        }

        // Not at legal angle — insert L-bend
        // Strategy: go diagonal first (45°) then axis-aligned for the rest
        let diag = adx.min(ady);
        let diag_dx = diag * dx.signum();
        let diag_dy = diag * dy.signum();

        // Try diagonal-first: A → mid (diagonal) → B (axis-aligned)
        let mid1 = (ax + diag_dx, ay + diag_dy);
        if is_clear(ax, ay, mid1.0, mid1.1) && is_clear(mid1.0, mid1.1, bx, by) {
            result.push(mid1);
            result.push((bx, by));
            continue;
        }

        // Try axis-first: A → mid (axis-aligned) → B (diagonal)
        let mid2 = (bx - diag_dx, by - diag_dy);
        if is_clear(ax, ay, mid2.0, mid2.1) && is_clear(mid2.0, mid2.1, bx, by) {
            result.push(mid2);
            result.push((bx, by));
            continue;
        }

        // Neither L-bend works — keep the original segment (arbitrary angle)
        result.push((bx, by));
    }

    result
}

fn route_vg_inner(
    src: (f64, f64),
    tgt: (f64, f64),
    obstacles: &[Obstacle],
    net: &str,
    layer: u8,
    collect_vg_nodes: bool,
    perturbation: f64,
) -> Option<(Vec<(f64, f64)>, Vec<(f64, f64)>)> {
    // Escape from foreign obstacles: if src/tgt is inside another net's
    // inflated pad, compute the nearest point outside it. This replaces
    // the skip_indices mechanism which allowed paths through foreign obstacles.
    let escaped_src = escape_from_obstacles(src, obstacles, net, layer);
    let escaped_tgt = escape_from_obstacles(tgt, obstacles, net, layer);
    let use_src = escaped_src;
    let use_tgt = escaped_tgt;
    let src_escaped = (escaped_src.0 - src.0).abs() > 0.001 || (escaped_src.1 - src.1).abs() > 0.001;
    let tgt_escaped = (escaped_tgt.0 - tgt.0).abs() > 0.001 || (escaped_tgt.1 - tgt.1).abs() > 0.001;

    let relevant: Vec<&Obstacle> = obstacles.iter()
        .filter(|o| o.net != net && (o.layer == 255 || o.layer == layer))
        .collect();

    let mut nodes: Vec<(f64, f64)> = vec![use_src, use_tgt];
    // For each node, track which obstacle index it belongs to (usize::MAX = none)
    let mut node_owner: Vec<usize> = vec![usize::MAX, usize::MAX];

    // Find obstacles containing src and tgt SEPARATELY.
    // Only skip the specific obstacle containing each pin, not all of them.
    // Skip indices: obstacles containing the escaped src/tgt.
    // After escape, these should be empty (escaped points are in free space).
    // But if escape failed (no clear point found), we still need to skip.
    let src_container: Option<usize> = relevant.iter().enumerate()
        .filter(|(_, o)| o.contains(use_src.0, use_src.1))
        .min_by(|(_, a), (_, b)| {
            let area_a = (a.x_max - a.x_min) * (a.y_max - a.y_min);
            let area_b = (b.x_max - b.x_min) * (b.y_max - b.y_min);
            area_a.partial_cmp(&area_b).unwrap_or(std::cmp::Ordering::Equal)
        })
        .map(|(i, _)| i);
    let tgt_container: Option<usize> = relevant.iter().enumerate()
        .filter(|(_, o)| o.contains(use_tgt.0, use_tgt.1))
        .min_by(|(_, a), (_, b)| {
            let area_a = (a.x_max - a.x_min) * (a.y_max - a.y_min);
            let area_b = (b.x_max - b.x_min) * (b.y_max - b.y_min);
            area_a.partial_cmp(&area_b).unwrap_or(std::cmp::Ordering::Equal)
        })
        .map(|(i, _)| i);
    let skip_indices: Vec<usize> = [src_container, tgt_container].iter()
        .filter_map(|&x| x).collect();

    // Add obstacle corners as VG nodes, offset slightly outward so
    // routes to/from corners don't touch the obstacle boundary.
    // Offset corners outward from obstacle boundary. Must be > trace_half_width
    // to ensure the trace copper doesn't overlap the obstacle edge.
    let base_offset = 0.05;
    for (oi, obs) in relevant.iter().enumerate() {
        let cx_center = (obs.x_min + obs.x_max) / 2.0;
        let cy_center = (obs.y_min + obs.y_max) / 2.0;
        for (ci, (cx, cy)) in obs.corners().iter().enumerate() {
            // Per-corner perturbation: deterministic hash from obstacle + corner index
            let hash_val = ((oi * 4 + ci) as f64 * 0.618033988) % 1.0; // golden ratio hash
            let corner_offset = base_offset + perturbation * (hash_val - 0.5);
            let corner_offset = corner_offset.max(0.02); // never less than 20µm
            // Offset corner away from obstacle center
            let dx = if *cx < cx_center { -corner_offset } else { corner_offset };
            let dy = if *cy < cy_center { -corner_offset } else { corner_offset };
            let ox = cx + dx;
            let oy = cy + dy;
            let inside = relevant.iter().enumerate().any(|(j, other)| {
                j != oi && !skip_indices.contains(&j) && other.contains_strict(ox, oy)
            });
            if !inside {
                nodes.push((ox, oy));
                node_owner.push(oi);
            }
        }
    }

    let n = nodes.len();

    let visible = |ax: f64, ay: f64, bx: f64, by: f64, extra_skip: &[usize]| -> bool {
        for (i, obs) in relevant.iter().enumerate() {
            if skip_indices.contains(&i) || extra_skip.contains(&i) { continue; }
            if obs.blocks_segment(ax, ay, bx, by) { return false; }
        }
        true
    };

    // Direct path check
    if visible(use_src.0, use_src.1, use_tgt.0, use_tgt.1, &skip_indices) {
        let mut path = Vec::new();
        if src_escaped { path.push(src); }
        path.push(use_src);
        path.push(use_tgt);
        if tgt_escaped { path.push(tgt); }
        let vg = if collect_vg_nodes { nodes.clone() } else { Vec::new() };
        return Some((path, vg));
    }

    let mut adj: Vec<Vec<(usize, f64)>> = vec![Vec::new(); n];
    for i in 0..n {
        for j in (i + 1)..n {
            // Skip ONLY src/tgt container obstacles (for escape from component body).
            // NEVER skip corner owners — the corner offset ensures adjacent-corner
            // edges clear the obstacle boundary, and cross-corner edges correctly block.
            let mut extra: Vec<usize> = Vec::new();
            if i == 0 { if let Some(sc) = src_container { extra.push(sc); } }
            if i == 1 { if let Some(tc) = tgt_container { extra.push(tc); } }
            if j == 0 { if let Some(sc) = src_container { extra.push(sc); } }
            if j == 1 { if let Some(tc) = tgt_container { extra.push(tc); } }
            if visible(nodes[i].0, nodes[i].1, nodes[j].0, nodes[j].1, &extra) {
                let d = dist(nodes[i].0, nodes[i].1, nodes[j].0, nodes[j].1);
                adj[i].push((j, d));
                adj[j].push((i, d));
            }
        }
    }

    let mut g_cost = vec![f64::MAX; n];
    let mut parent = vec![usize::MAX; n];
    let mut open = BinaryHeap::new();
    g_cost[0] = 0.0;
    // Weighted A*: h_weight > 1.0 makes search greedier (shorter paths, faster)
    let h_weight = 1.5;
    open.push(VgEntry { f: dist(src.0, src.1, tgt.0, tgt.1) * h_weight, g: 0.0, node: 0 });

    while let Some(cur) = open.pop() {
        if cur.node == 1 {
            let mut path = Vec::new();
            let mut idx = 1;
            while idx != usize::MAX {
                path.push(nodes[idx]);
                idx = parent[idx];
            }
            path.reverse();
            // Prepend/append escape segments for pins inside foreign obstacles
            if src_escaped { path.insert(0, src); }
            if tgt_escaped { path.push(tgt); }
            // Convert to octilinear: snap each segment to 0/45/90 degree angles
            let path = to_octilinear(&path, obstacles, net, layer);
            let vg = if collect_vg_nodes { nodes.clone() } else { Vec::new() };
            return Some((path, vg));
        }
        if cur.g > g_cost[cur.node] + 1e-9 { continue; }
        for &(nb, cost) in &adj[cur.node] {
            // Penalize direction changes (prefer straighter paths)
            let dir_penalty = if parent[cur.node] != usize::MAX {
                let prev = nodes[parent[cur.node]];
                let curr = nodes[cur.node];
                let next = nodes[nb];
                let dx1 = curr.0 - prev.0;
                let dy1 = curr.1 - prev.1;
                let dx2 = next.0 - curr.0;
                let dy2 = next.1 - curr.1;
                let len1 = (dx1*dx1 + dy1*dy1).sqrt();
                let len2 = (dx2*dx2 + dy2*dy2).sqrt();
                if len1 > 1e-9 && len2 > 1e-9 {
                    let dot = (dx1*dx2 + dy1*dy2) / (len1 * len2);
                    // dot=1.0 means same direction (no penalty), dot=-1.0 means reversal (max penalty)
                    (1.0 - dot) * 0.5 * cost // up to 100% penalty for sharp turns
                } else { 0.0 }
            } else { 0.0 };
            let new_g = cur.g + cost + dir_penalty;
            if new_g < g_cost[nb] - 1e-9 {
                g_cost[nb] = new_g;
                parent[nb] = cur.node;
                open.push(VgEntry {
                    f: new_g + dist(nodes[nb].0, nodes[nb].1, tgt.0, tgt.1) * h_weight,
                    g: new_g, node: nb,
                });
            }
        }
    }
    None
}

/// Try to displace an existing trace laterally to make room for a new route.
/// Returns the displaced trace's new points, or None if impossible.
fn try_shove_trace(
    existing: &RouteResult,
    proposed_src: (f64, f64),
    proposed_tgt: (f64, f64),
    all_obstacles: &[Obstacle],
    config: &RoutingConfig,
    depth: u32,
) -> Option<Vec<(f64, f64)>> {
    if depth > 5 { return None; }
    let inflate = config.trace_width / 2.0 + config.clearance;

    // Build proposed corridor as obstacle
    let proposed_obs = Obstacle::from_segment(
        proposed_src.0, proposed_src.1, proposed_tgt.0, proposed_tgt.1,
        inflate, "", 255,
    );

    // Find which segments of the existing trace conflict
    for i in 0..existing.points.len().saturating_sub(1) {
        let (ax, ay) = existing.points[i];
        let (bx, by) = existing.points[i + 1];

        if !proposed_obs.blocks_segment(ax, ay, bx, by) { continue; }

        // Compute perpendicular direction to the existing segment
        let seg_dx = bx - ax;
        let seg_dy = by - ay;
        let seg_len = (seg_dx * seg_dx + seg_dy * seg_dy).sqrt();
        if seg_len < 1e-9 { continue; }
        let perp_x = -seg_dy / seg_len;
        let perp_y = seg_dx / seg_len;

        // Try displacing by increasing amounts in both directions
        for &displacement in &[0.3, 0.5, 0.8, 1.0, 1.5, 2.0] {
            for &sign in &[1.0f64, -1.0] {
                let dx = perp_x * displacement * sign;
                let dy = perp_y * displacement * sign;

                let mut new_points = existing.points.clone();
                // Displace the conflicting segment endpoints
                new_points[i] = (ax + dx, ay + dy);
                if i + 1 < new_points.len() {
                    new_points[i + 1] = (bx + dx, by + dy);
                }

                // Check displaced trace clears all obstacles (except own net)
                let layer_idx = config.signal_layers.iter()
                    .position(|l| l == &existing.layer).unwrap_or(0) as u8;

                let mut clear = true;
                for j in 0..new_points.len().saturating_sub(1) {
                    let (nx0, ny0) = new_points[j];
                    let (nx1, ny1) = new_points[j + 1];
                    for obs in all_obstacles {
                        if obs.net == existing.net_name { continue; }
                        if obs.layer != 255 && obs.layer != layer_idx { continue; }
                        if obs.blocks_segment(nx0, ny0, nx1, ny1) {
                            clear = false;
                            break;
                        }
                    }
                    if !clear { break; }
                }

                if clear { return Some(new_points); }
            }
        }
    }
    None
}

/// Route all nets using VG with incremental trace obstacles.
/// Each successfully routed trace becomes an obstacle for subsequent nets.
/// PathFinder-style: multiple iterations with failed-first rip-up ordering.
pub fn route_all_nets(
    net_pins: &[(String, Vec<Point>)],
    initial_obstacles: &[Obstacle],
    config: &RoutingConfig,
) -> RoutingResult {
    route_all_nets_with_debug(net_pins, initial_obstacles, config, None)
}

/// Route all nets, optionally dumping debug SVGs to `debug_dir`.
pub fn route_all_nets_with_debug(
    net_pins: &[(String, Vec<Point>)],
    initial_obstacles: &[Obstacle],
    config: &RoutingConfig,
    debug_dir: Option<&std::path::Path>,
) -> RoutingResult {
    let _inflate = config.trace_width / 2.0 + config.clearance;
    let trace_half = config.trace_width / 2.0;
    let collecting_debug = debug_dir.is_some();

    let mut best_result: Option<RoutingResult> = None;
    let mut best_vg_nodes: std::collections::HashMap<String, Vec<(f64, f64)>> =
        std::collections::HashMap::new();

    // Net ordering: shortest first initially
    let mut net_order: Vec<usize> = (0..net_pins.len())
        .filter(|&i| net_pins[i].1.len() >= 2)
        .collect();
    net_order.sort_by(|&a, &b| {
        let len = |i: usize| {
            let pins = &net_pins[i].1;
            dist(pins[0].x, pins[0].y, pins.last().unwrap().x, pins.last().unwrap().y)
        };
        len(a).partial_cmp(&len(b)).unwrap_or(Ordering::Equal)
    });

    for iteration in 0..config.max_iterations {
        let mut obstacles: Vec<Obstacle> = initial_obstacles.to_vec();
        let mut routes = Vec::new();
        let mut vias = Vec::new();
        let mut failed = Vec::new();
        let mut vg_nodes_map: std::collections::HashMap<String, Vec<(f64, f64)>> =
            std::collections::HashMap::new();

        // Failed-first ordering on subsequent iterations
        if iteration > 0 {
            if let Some(ref prev) = best_result {
                let mut ff: Vec<usize> = Vec::new();
                let mut rest: Vec<usize> = Vec::new();
                for &i in &net_order {
                    if prev.failed.contains(&net_pins[i].0) {
                        ff.push(i);
                    } else {
                        rest.push(i);
                    }
                }
                if iteration % 2 == 0 { rest.reverse(); }
                ff.extend(rest);
                net_order = ff;
            }
        }

        for &ni in &net_order {
            let (ref net_name, ref pins) = net_pins[ni];
            if pins.len() < 2 { continue; }

            // Determine preferred layer
            let layer_pref = config.layer_prefs.as_ref()
                .and_then(|prefs| prefs.get(net_name).copied());
            let layer_order: Vec<u8> = if let Some(pref) = layer_pref {
                let mut order = vec![pref];
                for l in 0..config.num_signal_layers as u8 {
                    if l != pref { order.push(l); }
                }
                order
            } else {
                (0..config.num_signal_layers as u8).collect()
            };

            // Route each consecutive pin pair
            let mut net_ok = true;
            for pi in 0..pins.len() - 1 {
                let src = (pins[pi].x, pins[pi].y);
                let tgt = (pins[pi + 1].x, pins[pi + 1].y);
                let src_pad_layer = pins[pi].layer;
                let tgt_pad_layer = pins[pi + 1].layer;

                // Layer-aware ordering: prioritize layers that match pad copper.
                // - If both pads on same layer: try that layer first
                // - If pads on different layers: via_search will handle it
                // - PTH pads (None): any layer ok
                let layer_aware_order: Vec<u8> = {
                    let mut order = Vec::new();
                    // Add pad layers first (highest priority)
                    if let Some(sl) = src_pad_layer {
                        if !order.contains(&sl) { order.push(sl); }
                    }
                    if let Some(tl) = tgt_pad_layer {
                        if !order.contains(&tl) { order.push(tl); }
                    }
                    // Then the rest from layer_order
                    for &l in &layer_order {
                        if !order.contains(&l) { order.push(l); }
                    }
                    order
                };

                let mut found = false;
                for &layer in &layer_aware_order {
                    let vg_result = if collecting_debug {
                        route_vg_with_nodes(src, tgt, &obstacles, net_name, layer)
                    } else {
                        route_vg_perturbed(src, tgt, &obstacles, net_name, layer, iteration as f64 * 0.02)
                            .map(|p| (p, Vec::new()))
                    };
                    if let Some((path, vg_nodes)) = vg_result {
                        if collecting_debug && !vg_nodes.is_empty() {
                            vg_nodes_map.entry(net_name.clone())
                                .or_default()
                                .extend(vg_nodes);
                        }
                        let layer_name = config.signal_layers.get(layer as usize)
                            .cloned().unwrap_or_else(|| "F.Cu".to_string());
                        // Add trace segments as obstacles for subsequent nets
                        for j in 0..path.len().saturating_sub(1) {
                            obstacles.push(Obstacle::from_segment(
                                path[j].0, path[j].1, path[j+1].0, path[j+1].1,
                                trace_half + config.clearance, net_name, layer,
                            ));
                        }
                        routes.push(RouteResult {
                            net_name: net_name.clone(),
                            points: path.clone(),
                            layer: layer_name.clone(),
                            width: config.trace_width,
                        });
                        // Add endpoint vias + stubs if route layer != pad layer.
                        // Via goes at the route endpoint (first/last path point),
                        // then a stub on the pad layer connects pad to via.
                        if let Some(sl) = src_pad_layer {
                            if sl != layer {
                                let sl_name = config.signal_layers.get(sl as usize)
                                    .cloned().unwrap_or_else(|| "F.Cu".to_string());
                                // Via at route start (first path point)
                                let via_pos = path[0];
                                // Layer pair: lower index first (top-to-bottom stack order)
                                let via_layers = if sl < layer {
                                    (sl_name.clone(), layer_name.clone())
                                } else {
                                    (layer_name.clone(), sl_name.clone())
                                };
                                vias.push(ViaResult {
                                    net_name: net_name.clone(),
                                    x: via_pos.0, y: via_pos.1,
                                    diameter: config.via_diameter,
                                    drill: config.via_drill,
                                    layers: via_layers,
                                });
                                // Route stub on pad layer from pad to via through VG
                                let stub_dx = via_pos.0 - src.0;
                                let stub_dy = via_pos.1 - src.1;
                                if stub_dx * stub_dx + stub_dy * stub_dy > 0.001 {
                                    let stub_path = route_vg_perturbed(
                                        src, via_pos, &obstacles, net_name, sl,
                                        iteration as f64 * 0.02,
                                    ).unwrap_or_else(|| vec![src, via_pos]); // fallback to direct
                                    let stub_path = to_octilinear(&stub_path, &obstacles, net_name, sl);
                                    for j in 0..stub_path.len().saturating_sub(1) {
                                        obstacles.push(Obstacle::from_segment(
                                            stub_path[j].0, stub_path[j].1,
                                            stub_path[j+1].0, stub_path[j+1].1,
                                            trace_half + config.clearance, net_name, sl,
                                        ));
                                    }
                                    routes.push(RouteResult {
                                        net_name: net_name.clone(),
                                        points: stub_path,
                                        layer: sl_name.clone(),
                                        width: config.trace_width,
                                    });
                                }
                                // Add via as obstacle
                                let vr = config.via_diameter / 2.0 + config.clearance;
                                obstacles.push(Obstacle::from_pad(via_pos.0, via_pos.1, vr, vr, 0.0, net_name, 255));
                            }
                        }
                        if let Some(tl) = tgt_pad_layer {
                            if tl != layer {
                                let tl_name = config.signal_layers.get(tl as usize)
                                    .cloned().unwrap_or_else(|| "F.Cu".to_string());
                                // Via at route end (last path point)
                                let via_pos = path[path.len() - 1];
                                // Layer pair: lower index first (top-to-bottom stack order)
                                let via_layers = if layer < tl {
                                    (layer_name.clone(), tl_name.clone())
                                } else {
                                    (tl_name.clone(), layer_name.clone())
                                };
                                vias.push(ViaResult {
                                    net_name: net_name.clone(),
                                    x: via_pos.0, y: via_pos.1,
                                    diameter: config.via_diameter,
                                    drill: config.via_drill,
                                    layers: via_layers,
                                });
                                // Route stub on pad layer from via to pad through VG
                                let stub_dx = tgt.0 - via_pos.0;
                                let stub_dy = tgt.1 - via_pos.1;
                                if stub_dx * stub_dx + stub_dy * stub_dy > 0.001 {
                                    let stub_path = route_vg_perturbed(
                                        via_pos, tgt, &obstacles, net_name, tl,
                                        iteration as f64 * 0.02,
                                    ).unwrap_or_else(|| vec![via_pos, tgt]);
                                    let stub_path = to_octilinear(&stub_path, &obstacles, net_name, tl);
                                    for j in 0..stub_path.len().saturating_sub(1) {
                                        obstacles.push(Obstacle::from_segment(
                                            stub_path[j].0, stub_path[j].1,
                                            stub_path[j+1].0, stub_path[j+1].1,
                                            trace_half + config.clearance, net_name, tl,
                                        ));
                                    }
                                    routes.push(RouteResult {
                                        net_name: net_name.clone(),
                                        points: stub_path,
                                        layer: tl_name.clone(),
                                        width: config.trace_width,
                                    });
                                }
                                let vr = config.via_diameter / 2.0 + config.clearance;
                                obstacles.push(Obstacle::from_pad(via_pos.0, via_pos.1, vr, vr, 0.0, net_name, 255));
                            }
                        }
                        found = true;
                        break;
                    }
                }
                // Multi-layer via transition: route src→via on src pad's layer,
                // via→tgt on tgt pad's layer. Respects pad copper layers.
                if !found && config.num_signal_layers > 1 {
                    // Constrain src/tgt layers to pad copper
                    let via_src_layers: Vec<u8> = match src_pad_layer {
                        Some(l) => vec![l],
                        None => layer_aware_order.clone(),
                    };
                    let via_tgt_layers: Vec<u8> = match tgt_pad_layer {
                        Some(l) => vec![l],
                        None => layer_aware_order.clone(),
                    };
                    'via_search: for &src_layer in &via_src_layers {
                        for &tgt_layer in &via_tgt_layers {
                            if src_layer == tgt_layer { continue; }
                            // Try via at midpoint and several positions along the line
                            let mx = (src.0 + tgt.0) / 2.0;
                            let my = (src.1 + tgt.1) / 2.0;
                            let dx = tgt.0 - src.0;
                            let dy = tgt.1 - src.1;
                            let len = (dx * dx + dy * dy).sqrt();
                            let via_r = config.via_diameter / 2.0 + config.clearance;

                            for &t in &[0.5, 0.3, 0.7, 0.2, 0.8, 0.4, 0.6] {
                                let vx = src.0 + dx * t;
                                let vy = src.1 + dy * t;

                                // Check via position is clear on all layers
                                let via_obs = Obstacle::from_pad(vx, vy, via_r, via_r, 0.0, "", 255);
                                let via_blocked = obstacles.iter().any(|o| {
                                    o.net != *net_name && o.contains(vx, vy)
                                });
                                if via_blocked { continue; }

                                // Try routing src→via on src_layer, via→tgt on tgt_layer
                                let path_a = route_vg_perturbed(src, (vx, vy), &obstacles, net_name, src_layer, iteration as f64 * 0.02);
                                let path_b = route_vg_perturbed((vx, vy), tgt, &obstacles, net_name, tgt_layer, iteration as f64 * 0.02);

                                if let (Some(pa), Some(pb)) = (path_a, path_b) {
                                    let src_layer_name = config.signal_layers.get(src_layer as usize)
                                        .cloned().unwrap_or_else(|| "F.Cu".to_string());
                                    let tgt_layer_name = config.signal_layers.get(tgt_layer as usize)
                                        .cloned().unwrap_or_else(|| "B.Cu".to_string());

                                    // Add src-side trace
                                    for j in 0..pa.len().saturating_sub(1) {
                                        obstacles.push(Obstacle::from_segment(
                                            pa[j].0, pa[j].1, pa[j+1].0, pa[j+1].1,
                                            trace_half + config.clearance, net_name, src_layer,
                                        ));
                                    }
                                    routes.push(RouteResult {
                                        net_name: net_name.clone(),
                                        points: pa,
                                        layer: src_layer_name.clone(),
                                        width: config.trace_width,
                                    });

                                    // Add via
                                    obstacles.push(Obstacle::from_pad(vx, vy, via_r, via_r, 0.0, net_name, 255));
                                    vias.push(ViaResult {
                                        net_name: net_name.clone(),
                                        x: vx, y: vy,
                                        diameter: config.via_diameter,
                                        drill: config.via_drill,
                                        layers: (src_layer_name, tgt_layer_name.clone()),
                                    });

                                    // Add tgt-side trace
                                    for j in 0..pb.len().saturating_sub(1) {
                                        obstacles.push(Obstacle::from_segment(
                                            pb[j].0, pb[j].1, pb[j+1].0, pb[j+1].1,
                                            trace_half + config.clearance, net_name, tgt_layer,
                                        ));
                                    }
                                    routes.push(RouteResult {
                                        net_name: net_name.clone(),
                                        points: pb,
                                        layer: tgt_layer_name,
                                        width: config.trace_width,
                                    });

                                    found = true;
                                    break 'via_search;
                                }
                            }
                        }
                    }
                }
                // Push-and-shove: try displacing blocking traces
                if !found {
                    let layer_order_copy = layer_order.clone();
                    for ri in (0..routes.len()).rev() {
                        if let Some(new_pts) = try_shove_trace(
                            &routes[ri], src, tgt, &obstacles, config, 0,
                        ) {
                            // Remove old trace obstacles
                            let old_net = routes[ri].net_name.clone();
                            let old_layer = config.signal_layers.iter()
                                .position(|l| l == &routes[ri].layer).unwrap_or(0) as u8;
                            obstacles.retain(|o| !(o.net == old_net && o.layer == old_layer));

                            // Update route and re-add obstacles
                            routes[ri].points = new_pts.clone();
                            for j in 0..new_pts.len().saturating_sub(1) {
                                obstacles.push(Obstacle::from_segment(
                                    new_pts[j].0, new_pts[j].1,
                                    new_pts[j+1].0, new_pts[j+1].1,
                                    trace_half + config.clearance,
                                    &old_net, old_layer,
                                ));
                            }

                            // Retry VG for current net
                            for &layer in &layer_order_copy {
                                if let Some(path) = route_vg_perturbed(src, tgt, &obstacles, net_name, layer, iteration as f64 * 0.02) {
                                    let layer_name = config.signal_layers.get(layer as usize)
                                        .cloned().unwrap_or_else(|| "F.Cu".to_string());
                                    for j in 0..path.len().saturating_sub(1) {
                                        obstacles.push(Obstacle::from_segment(
                                            path[j].0, path[j].1, path[j+1].0, path[j+1].1,
                                            trace_half + config.clearance, net_name, layer,
                                        ));
                                    }
                                    routes.push(RouteResult {
                                        net_name: net_name.clone(),
                                        points: path,
                                        layer: layer_name,
                                        width: config.trace_width,
                                    });
                                    found = true;
                                    break;
                                }
                            }
                            if found { break; }
                        }
                    }
                }
                if !found { net_ok = false; break; }
            }
            if !net_ok { failed.push(net_name.clone()); }
        }

        let result = RoutingResult {
            routes, vias, failed,
            iterations: iteration + 1,
        };

        eprintln!("  VG iter {}: {} routed, {} failed",
            iteration, result.routes.len(), result.failed.len());

        // Post-routing verification: check each trace against initial pad obstacles.
        // Log any trace segment that intersects a pad obstacle from a different net.
        let mut violations = 0u32;
        for route in &result.routes {
            let layer_idx = config.signal_layers.iter()
                .position(|l| l == &route.layer).unwrap_or(0) as u8;
            for i in 0..route.points.len().saturating_sub(1) {
                let (ax, ay) = route.points[i];
                let (bx, by) = route.points[i + 1];
                for obs in initial_obstacles.iter() {
                    if obs.net == route.net_name { continue; }
                    if obs.layer != 255 && obs.layer != layer_idx { continue; }
                    if obs.blocks_segment(ax, ay, bx, by) {
                        // Skip false positives: trace endpoint IS the pin center
                        // of a PTH obstacle with a pseudo-name (__pth_obstacle__*)
                        let obs_cx = (obs.x_min + obs.x_max) / 2.0;
                        let obs_cy = (obs.y_min + obs.y_max) / 2.0;
                        let eps = 0.2;
                        let a_is_pin = (ax - obs_cx).abs() < eps && (ay - obs_cy).abs() < eps;
                        let b_is_pin = (bx - obs_cx).abs() < eps && (by - obs_cy).abs() < eps;
                        if a_is_pin || b_is_pin { continue; }

                        if violations < 5 {
                            eprintln!("    VIOLATION: {} on {} seg ({:.1},{:.1})->({:.1},{:.1}) crosses obstacle {} [{:.1},{:.1}]-[{:.1},{:.1}]",
                                route.net_name, route.layer, ax, ay, bx, by,
                                obs.net, obs.x_min, obs.y_min, obs.x_max, obs.y_max);
                        }
                        violations += 1;
                    }
                }
            }
        }
        if violations > 0 {
            eprintln!("    {} total trace-obstacle violations (from {} initial obstacles)", violations, initial_obstacles.len());
        }

        let is_best = best_result.as_ref().map_or(true, |prev| {
            result.failed.len() < prev.failed.len()
        });
        if is_best {
            best_result = Some(result.clone());
            if collecting_debug {
                best_vg_nodes = vg_nodes_map.clone();
            }
        }
        if result.failed.is_empty() { break; }
    }

    let final_result = best_result.unwrap_or(RoutingResult {
        routes: Vec::new(), vias: Vec::new(),
        failed: net_pins.iter().map(|(n, _)| n.clone()).collect(),
        iterations: config.max_iterations,
    });

    // Write debug SVGs if requested
    if let Some(dir) = debug_dir {
        let (bx, by, bw, bh) = if initial_obstacles.is_empty() {
            (0.0, 0.0, 120.0, 92.0)
        } else {
            let min_x = initial_obstacles.iter().map(|o| o.x_min).fold(f64::MAX, f64::min);
            let min_y = initial_obstacles.iter().map(|o| o.y_min).fold(f64::MAX, f64::min);
            let max_x = initial_obstacles.iter().map(|o| o.x_max).fold(f64::MIN, f64::max);
            let max_y = initial_obstacles.iter().map(|o| o.y_max).fold(f64::MIN, f64::max);
            (min_x, min_y, max_x - min_x, max_y - min_y)
        };
        let via_results: Vec<crate::router::ViaResult> = final_result.vias.iter().map(|v| {
            crate::router::ViaResult {
                net_name: v.net_name.clone(),
                x: v.x, y: v.y,
                diameter: v.diameter, drill: v.drill,
                layers: (v.layers.0.clone(), v.layers.1.clone()),
            }
        }).collect();
        crate::debug_viz::write_debug_svgs(
            dir,
            &final_result.routes,
            &via_results,
            &final_result.failed,
            initial_obstacles,
            &config.signal_layers,
            bw, bh, bx, by,
            &best_vg_nodes,
        );
    }

    final_result
}

/// Route all nets using VG + push-and-shove.
pub fn route_all(
    net_pins: &[(String, Vec<Point>)],
    config: &RoutingConfig,
) -> RoutingResult {
    route_all_nets(net_pins, &[], config)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rtree_finds_nearby_obstacles() {
        let obs = vec![
            Obstacle::from_pad(10.0, 10.0, 0.5, 0.5, 0.1, "net_a", 0),
            Obstacle::from_pad(20.0, 20.0, 0.5, 0.5, 0.1, "net_b", 0),
            Obstacle::from_pad(10.5, 10.5, 0.3, 0.3, 0.1, "net_c", 0),
        ];
        let tree = build_rtree(&obs);
        let nearby = query_nearby(&tree, 10.0, 10.0, 2.0);
        assert_eq!(nearby.len(), 2);
    }

    #[test]
    fn segment_blocks_visibility() {
        let obs = Obstacle::from_segment(5.0, 0.0, 5.0, 10.0, 0.15, "blocker", 0);
        assert!(obs.blocks_segment(0.0, 5.0, 10.0, 5.0));
        assert!(!obs.blocks_segment(0.0, 0.0, 4.0, 0.0));
    }

    #[test]
    fn contains_point_inside() {
        let obs = Obstacle::from_pad(5.0, 5.0, 1.0, 1.0, 0.0, "test", 0);
        assert!(obs.contains(5.0, 5.0));
        assert!(obs.contains(4.5, 4.5));
        assert!(!obs.contains(3.0, 3.0));
    }

    #[test]
    fn vg_routes_around_single_obstacle() {
        let obstacles = vec![
            Obstacle::from_pad(5.0, 5.0, 1.0, 1.0, 0.1, "blocker", 0),
        ];
        let path = route_vg((0.0, 5.0), (10.0, 5.0), &obstacles, "test_net", 0);
        assert!(path.is_some(), "should find path around obstacle");
        let pts = path.unwrap();
        assert!(pts.len() >= 3, "path needs at least one detour point");
        assert!((pts[0].0 - 0.0).abs() < 0.01);
        assert!((pts.last().unwrap().0 - 10.0).abs() < 0.01);
    }

    #[test]
    fn vg_direct_path_when_clear() {
        let obstacles = vec![
            Obstacle::from_pad(5.0, 20.0, 1.0, 1.0, 0.1, "far_away", 0),
        ];
        let path = route_vg((0.0, 5.0), (10.0, 5.0), &obstacles, "test_net", 0);
        assert!(path.is_some());
        let pts = path.unwrap();
        assert_eq!(pts.len(), 2, "direct path should be just src + tgt");
    }

    #[test]
    fn vg_respects_same_net_passthrough() {
        let obstacles = vec![
            Obstacle::from_pad(5.0, 5.0, 1.0, 1.0, 0.1, "my_net", 0),
        ];
        let path = route_vg((0.0, 5.0), (10.0, 5.0), &obstacles, "my_net", 0);
        assert!(path.is_some());
        assert_eq!(path.unwrap().len(), 2, "same-net obstacle should not block");
    }

    #[test]
    fn vg_returns_none_when_blocked() {
        // Enclose the source inside a box of obstacles with no gaps
        // Four walls forming a sealed box around (-10, 5)
        let obstacles = vec![
            Obstacle::from_segment(-15.0, 0.0, -5.0, 0.0, 0.5, "wall", 0),  // bottom
            Obstacle::from_segment(-15.0, 10.0, -5.0, 10.0, 0.5, "wall", 0), // top
            Obstacle::from_segment(-15.0, 0.0, -15.0, 10.0, 0.5, "wall", 0), // left
            Obstacle::from_segment(-5.0, 0.0, -5.0, 10.0, 0.5, "wall", 0),  // right
        ];
        let path = route_vg((-10.0, 5.0), (10.0, 5.0), &obstacles, "test", 0);
        assert!(path.is_none(), "should not find path out of sealed box");
    }

    #[test]
    fn vg_layer_filtering() {
        // Obstacle on layer 1 should not block routing on layer 0
        let obstacles = vec![
            Obstacle::from_pad(5.0, 5.0, 1.0, 1.0, 0.1, "blocker", 1),
        ];
        let path = route_vg((0.0, 5.0), (10.0, 5.0), &obstacles, "test_net", 0);
        assert!(path.is_some());
        assert_eq!(path.unwrap().len(), 2, "different-layer obstacle should not block");
    }

    #[test]
    fn routes_two_non_crossing_nets() {
        use crate::router::RoutingConfig;
        let config = RoutingConfig {
            num_signal_layers: 1,
            signal_layers: vec!["F.Cu".to_string()],
            max_iterations: 3,
            ..Default::default()
        };
        let net_pins = vec![
            ("net_a".to_string(), vec![Point::new(0.0, 2.0), Point::new(20.0, 2.0)]),
            ("net_b".to_string(), vec![Point::new(0.0, 8.0), Point::new(20.0, 8.0)]),
        ];
        let result = route_all_nets(&net_pins, &[], &config);
        assert!(result.failed.is_empty(), "both non-crossing nets should route, failed: {:?}", result.failed);
        assert_eq!(result.routes.len(), 2);
    }

    #[test]
    fn shove_displaces_blocking_trace() {
        use crate::router::RoutingConfig;
        let config = RoutingConfig {
            num_signal_layers: 1,
            signal_layers: vec!["F.Cu".to_string()],
            max_iterations: 5,
            clearance: 0.3,
            trace_width: 0.3,
            ..Default::default()
        };
        // net_a blocks the direct path of net_b
        let net_pins = vec![
            ("net_a".to_string(), vec![Point::new(0.0, 5.0), Point::new(20.0, 5.0)]),
            ("net_b".to_string(), vec![Point::new(10.0, 0.0), Point::new(10.0, 10.0)]),
        ];
        let result = route_all_nets(&net_pins, &[], &config);
        // With push-and-shove + PathFinder, at most 1 net should fail
        // (PathFinder retries with different ordering)
        assert!(result.failed.len() <= 1,
            "push-and-shove + rip-up should resolve crossing, failed: {:?}", result.failed);
    }

    #[test]
    fn routed_trace_blocks_subsequent_nets() {
        use crate::router::RoutingConfig;
        let config = RoutingConfig {
            num_signal_layers: 1,
            signal_layers: vec!["F.Cu".to_string()],
            max_iterations: 3,
            clearance: 0.5,
            trace_width: 0.5,
            ..Default::default()
        };
        // net_a routes horizontally through (5,5). net_b must detour around it.
        let net_pins = vec![
            ("net_a".to_string(), vec![Point::new(0.0, 5.0), Point::new(10.0, 5.0)]),
            ("net_b".to_string(), vec![Point::new(5.0, 0.0), Point::new(5.0, 10.0)]),
        ];
        let result = route_all_nets(&net_pins, &[], &config);
        // net_b should route but with a detour (more than 2 points)
        let net_b_route = result.routes.iter().find(|r| r.net_name == "net_b");
        if let Some(route) = net_b_route {
            assert!(route.points.len() > 2, "net_b should detour around net_a's trace");
        }
        // At least net_a should always succeed
        assert!(result.routes.iter().any(|r| r.net_name == "net_a"), "net_a should route");
    }

    #[test]
    fn vg_diagonal_avoids_multiple_obstacles() {
        // Simulate the browser demo: diagonal route through scattered obstacles
        let obstacles = vec![
            Obstacle { x_min: 30.0, y_min: 25.0, x_max: 50.0, y_max: 45.0, net: "obs_0".into(), layer: 0 },
            Obstacle { x_min: 55.0, y_min: 50.0, x_max: 75.0, y_max: 70.0, net: "obs_1".into(), layer: 0 },
            Obstacle { x_min: 35.0, y_min: 65.0, x_max: 55.0, y_max: 85.0, net: "obs_2".into(), layer: 0 },
        ];
        let path = route_vg((10.0, 10.0), (90.0, 90.0), &obstacles, "route", 0);
        assert!(path.is_some(), "should find path through obstacle field");
        let pts = path.unwrap();
        // Verify NO segment crosses any obstacle
        for i in 0..pts.len() - 1 {
            let (ax, ay) = pts[i];
            let (bx, by) = pts[i + 1];
            for obs in &obstacles {
                assert!(!obs.blocks_segment(ax, ay, bx, by),
                    "segment ({:.1},{:.1})->({:.1},{:.1}) crosses {} [{:.0},{:.0}]-[{:.0},{:.0}]",
                    ax, ay, bx, by, obs.net, obs.x_min, obs.y_min, obs.x_max, obs.y_max);
            }
        }
        eprintln!("Path: {} waypoints", pts.len());
        for (i, (x, y)) in pts.iter().enumerate() {
            eprintln!("  [{i}] ({x:.1}, {y:.1})");
        }
    }


    #[test]
    fn vg_real_board_avoids_all_obstacles() {
        let obstacles = vec![
            Obstacle { x_min: 450.9, y_min: 371.4, x_max: 466.2, y_max: 386.4, net: "obs_0".into(), layer: 0 },
            Obstacle { x_min: 118.7, y_min: 336.7, x_max: 123.7, y_max: 341.6, net: "obs_1".into(), layer: 0 },
            Obstacle { x_min: 742.2, y_min: 333.2, x_max: 757.5, y_max: 348.2, net: "obs_2".into(), layer: 0 },
            Obstacle { x_min: 122.6, y_min: 321.6, x_max: 127.6, y_max: 326.5, net: "obs_3".into(), layer: 0 },
            Obstacle { x_min: 62.5, y_min: 625.1, x_max: 67.1, y_max: 637.1, net: "obs_4".into(), layer: 0 },
            Obstacle { x_min: 206.9, y_min: 486.6, x_max: 221.6, y_max: 493.4, net: "obs_5".into(), layer: 0 },
            Obstacle { x_min: 230.6, y_min: 458.4, x_max: 237.0, y_max: 465.5, net: "obs_6".into(), layer: 0 },
            Obstacle { x_min: 742.2, y_min: 275.9, x_max: 757.5, y_max: 290.9, net: "obs_7".into(), layer: 0 },
            Obstacle { x_min: 518.2, y_min: 496.8, x_max: 532.9, y_max: 503.6, net: "obs_8".into(), layer: 0 },
            Obstacle { x_min: 310.1, y_min: 610.9, x_max: 325.4, y_max: 625.9, net: "obs_9".into(), layer: 0 },
            Obstacle { x_min: 470.4, y_min: 333.2, x_max: 485.7, y_max: 348.2, net: "obs_10".into(), layer: 0 },
            Obstacle { x_min: 242.0, y_min: 149.6, x_max: 259.6, y_max: 163.1, net: "obs_11".into(), layer: 0 },
            Obstacle { x_min: 290.3, y_min: 140.9, x_max: 307.9, y_max: 171.7, net: "obs_12".into(), layer: 0 },
            Obstacle { x_min: 300.1, y_min: 260.0, x_max: 310.1, y_max: 273.2, net: "obs_13".into(), layer: 0 },
            Obstacle { x_min: 194.3, y_min: 209.4, x_max: 200.9, y_max: 216.3, net: "obs_14".into(), layer: 0 },
            Obstacle { x_min: 107.2, y_min: 321.6, x_max: 112.2, y_max: 326.5, net: "obs_15".into(), layer: 0 },
            Obstacle { x_min: 118.7, y_min: 321.6, x_max: 123.7, y_max: 326.5, net: "obs_16".into(), layer: 0 },
            Obstacle { x_min: 114.9, y_min: 332.9, x_max: 119.9, y_max: 337.8, net: "obs_17".into(), layer: 0 },
            Obstacle { x_min: 118.7, y_min: 332.9, x_max: 123.7, y_max: 337.8, net: "obs_18".into(), layer: 0 },
            Obstacle { x_min: 103.4, y_min: 336.7, x_max: 108.4, y_max: 341.6, net: "obs_19".into(), layer: 0 },
            Obstacle { x_min: 405.1, y_min: 349.9, x_max: 414.1, y_max: 359.3, net: "obs_20".into(), layer: 0 },
            Obstacle { x_min: 159.8, y_min: 346.7, x_max: 166.4, y_max: 353.6, net: "obs_21".into(), layer: 0 },
            Obstacle { x_min: 177.0, y_min: 258.0, x_max: 183.6, y_max: 264.9, net: "obs_22".into(), layer: 0 },
            Obstacle { x_min: 470.4, y_min: 256.8, x_max: 485.7, y_max: 271.8, net: "obs_23".into(), layer: 0 },
            Obstacle { x_min: 470.4, y_min: 428.7, x_max: 485.7, y_max: 443.7, net: "obs_24".into(), layer: 0 },
            Obstacle { x_min: 111.1, y_min: 336.7, x_max: 116.1, y_max: 341.6, net: "obs_25".into(), layer: 0 },
            Obstacle { x_min: 143.6, y_min: 429.7, x_max: 150.0, y_max: 436.8, net: "obs_26".into(), layer: 0 },
            Obstacle { x_min: 450.9, y_min: 256.8, x_max: 466.2, y_max: 271.8, net: "obs_27".into(), layer: 0 },
            Obstacle { x_min: 126.4, y_min: 321.6, x_max: 131.4, y_max: 326.5, net: "obs_28".into(), layer: 0 },
            Obstacle { x_min: 58.7, y_min: 625.1, x_max: 63.3, y_max: 637.1, net: "obs_29".into(), layer: 0 },
            Obstacle { x_min: 742.2, y_min: 352.3, x_max: 757.5, y_max: 367.3, net: "obs_30".into(), layer: 0 },
            Obstacle { x_min: 111.1, y_min: 340.4, x_max: 116.1, y_max: 345.3, net: "obs_31".into(), layer: 0 },
            Obstacle { x_min: 114.0, y_min: 429.5, x_max: 120.4, y_max: 436.6, net: "obs_32".into(), layer: 0 },
            Obstacle { x_min: 450.9, y_min: 237.7, x_max: 466.2, y_max: 252.7, net: "obs_33".into(), layer: 0 },
            Obstacle { x_min: 567.0, y_min: 496.8, x_max: 581.7, y_max: 503.6, net: "obs_34".into(), layer: 0 },
            Obstacle { x_min: 414.5, y_min: 500.0, x_max: 420.9, y_max: 507.1, net: "obs_35".into(), layer: 0 },
            Obstacle { x_min: 470.4, y_min: 390.5, x_max: 485.7, y_max: 405.5, net: "obs_36".into(), layer: 0 },
            Obstacle { x_min: 761.7, y_min: 447.8, x_max: 777.0, y_max: 462.8, net: "obs_37".into(), layer: 0 },
            Obstacle { x_min: 518.2, y_min: 487.2, x_max: 532.9, y_max: 494.0, net: "obs_38".into(), layer: 0 },
            Obstacle { x_min: 290.7, y_min: 610.9, x_max: 306.0, y_max: 625.9, net: "obs_39".into(), layer: 0 },
            Obstacle { x_min: 742.2, y_min: 428.7, x_max: 757.5, y_max: 443.7, net: "obs_40".into(), layer: 0 },
            Obstacle { x_min: 290.7, y_min: 591.8, x_max: 306.0, y_max: 606.8, net: "obs_41".into(), layer: 0 },
            Obstacle { x_min: 742.2, y_min: 390.5, x_max: 757.5, y_max: 405.5, net: "obs_42".into(), layer: 0 },
            Obstacle { x_min: 198.1, y_min: 77.9, x_max: 204.5, y_max: 85.0, net: "obs_43".into(), layer: 0 },
            Obstacle { x_min: 335.3, y_min: 23.8, x_max: 341.7, y_max: 30.9, net: "obs_44".into(), layer: 0 },
            Obstacle { x_min: 197.9, y_min: 121.6, x_max: 207.6, y_max: 134.4, net: "obs_45".into(), layer: 0 },
            Obstacle { x_min: 383.0, y_min: 22.6, x_max: 394.1, y_max: 38.4, net: "obs_46".into(), layer: 0 },
            Obstacle { x_min: 422.5, y_min: 63.2, x_max: 440.1, y_max: 76.7, net: "obs_47".into(), layer: 0 },
            Obstacle { x_min: 532.3, y_min: 97.1, x_max: 542.3, y_max: 110.3, net: "obs_48".into(), layer: 0 },
            Obstacle { x_min: 575.4, y_min: 95.2, x_max: 585.4, y_max: 108.4, net: "obs_49".into(), layer: 0 },
            Obstacle { x_min: 514.6, y_min: 67.0, x_max: 521.2, y_max: 73.9, net: "obs_50".into(), layer: 0 },
            Obstacle { x_min: 211.2, y_min: 236.0, x_max: 228.8, y_max: 249.5, net: "obs_51".into(), layer: 0 },
            Obstacle { x_min: 292.0, y_min: 304.7, x_max: 302.0, y_max: 317.9, net: "obs_52".into(), layer: 0 },
            Obstacle { x_min: 332.1, y_min: 222.5, x_max: 342.1, y_max: 235.7, net: "obs_53".into(), layer: 0 },
            Obstacle { x_min: 345.3, y_min: 289.4, x_max: 351.9, y_max: 296.3, net: "obs_54".into(), layer: 0 },
            Obstacle { x_min: 242.0, y_min: 132.3, x_max: 259.6, y_max: 145.8, net: "obs_55".into(), layer: 0 },
            Obstacle { x_min: 281.8, y_min: 200.1, x_max: 291.8, y_max: 213.3, net: "obs_56".into(), layer: 0 },
            Obstacle { x_min: 314.6, y_min: 260.0, x_max: 324.6, y_max: 273.2, net: "obs_57".into(), layer: 0 },
            Obstacle { x_min: 201.7, y_min: 209.4, x_max: 208.3, y_max: 216.3, net: "obs_58".into(), layer: 0 },
            Obstacle { x_min: 335.5, y_min: 154.1, x_max: 353.1, y_max: 167.6, net: "obs_59".into(), layer: 0 },
            Obstacle { x_min: 360.0, y_min: 253.5, x_max: 370.0, y_max: 266.7, net: "obs_60".into(), layer: 0 },
            Obstacle { x_min: 376.4, y_min: 223.2, x_max: 386.4, y_max: 236.4, net: "obs_61".into(), layer: 0 },
            Obstacle { x_min: 394.2, y_min: 252.8, x_max: 400.8, y_max: 259.7, net: "obs_62".into(), layer: 0 },
            Obstacle { x_min: 103.4, y_min: 314.1, x_max: 108.4, y_max: 319.0, net: "obs_63".into(), layer: 0 },
            Obstacle { x_min: 107.2, y_min: 314.1, x_max: 112.2, y_max: 319.0, net: "obs_64".into(), layer: 0 },
            Obstacle { x_min: 111.1, y_min: 314.1, x_max: 116.1, y_max: 319.0, net: "obs_65".into(), layer: 0 },
            Obstacle { x_min: 114.9, y_min: 314.1, x_max: 119.9, y_max: 319.0, net: "obs_66".into(), layer: 0 },
            Obstacle { x_min: 118.7, y_min: 314.1, x_max: 123.7, y_max: 319.0, net: "obs_67".into(), layer: 0 },
            Obstacle { x_min: 111.1, y_min: 321.6, x_max: 116.1, y_max: 326.5, net: "obs_68".into(), layer: 0 },
            Obstacle { x_min: 114.9, y_min: 321.6, x_max: 119.9, y_max: 326.5, net: "obs_69".into(), layer: 0 },
            Obstacle { x_min: 111.1, y_min: 325.4, x_max: 116.1, y_max: 330.3, net: "obs_70".into(), layer: 0 },
            Obstacle { x_min: 114.9, y_min: 325.4, x_max: 119.9, y_max: 330.3, net: "obs_71".into(), layer: 0 },
            Obstacle { x_min: 118.7, y_min: 325.4, x_max: 123.7, y_max: 330.3, net: "obs_72".into(), layer: 0 },
            Obstacle { x_min: 107.2, y_min: 329.2, x_max: 112.2, y_max: 334.1, net: "obs_73".into(), layer: 0 },
            Obstacle { x_min: 111.1, y_min: 329.2, x_max: 116.1, y_max: 334.1, net: "obs_74".into(), layer: 0 },
            Obstacle { x_min: 114.9, y_min: 329.2, x_max: 119.9, y_max: 334.1, net: "obs_75".into(), layer: 0 },
            Obstacle { x_min: 118.7, y_min: 329.2, x_max: 123.7, y_max: 334.1, net: "obs_76".into(), layer: 0 },
            Obstacle { x_min: 126.4, y_min: 340.4, x_max: 131.4, y_max: 345.3, net: "obs_77".into(), layer: 0 },
            Obstacle { x_min: 334.3, y_min: 337.9, x_max: 347.3, y_max: 349.2, net: "obs_78".into(), layer: 0 },
            Obstacle { x_min: 317.4, y_min: 337.9, x_max: 330.4, y_max: 349.2, net: "obs_79".into(), layer: 0 },
            Obstacle { x_min: 380.0, y_min: 324.7, x_max: 386.6, y_max: 331.6, net: "obs_80".into(), layer: 0 },
            Obstacle { x_min: 413.0, y_min: 319.1, x_max: 419.6, y_max: 326.0, net: "obs_81".into(), layer: 0 },
            Obstacle { x_min: 96.0, y_min: 377.5, x_max: 102.4, y_max: 384.6, net: "obs_82".into(), layer: 0 },
            Obstacle { x_min: 310.5, y_min: 379.0, x_max: 317.1, y_max: 385.9, net: "obs_83".into(), layer: 0 },
            Obstacle { x_min: 233.0, y_min: 330.0, x_max: 239.6, y_max: 336.9, net: "obs_84".into(), layer: 0 },
            Obstacle { x_min: 199.2, y_min: 341.1, x_max: 205.8, y_max: 348.0, net: "obs_85".into(), layer: 0 },
            Obstacle { x_min: 190.6, y_min: 315.8, x_max: 197.2, y_max: 322.7, net: "obs_86".into(), layer: 0 },
            Obstacle { x_min: 167.2, y_min: 346.7, x_max: 173.8, y_max: 353.6, net: "obs_87".into(), layer: 0 },
            Obstacle { x_min: 184.3, y_min: 258.0, x_max: 190.9, y_max: 264.9, net: "obs_88".into(), layer: 0 },
            Obstacle { x_min: 147.0, y_min: 376.5, x_max: 153.6, y_max: 383.4, net: "obs_89".into(), layer: 0 },
            Obstacle { x_min: 149.4, y_min: 401.1, x_max: 156.0, y_max: 408.0, net: "obs_90".into(), layer: 0 },
            Obstacle { x_min: 470.4, y_min: 256.8, x_max: 485.7, y_max: 271.8, net: "obs_91".into(), layer: 0 },
            Obstacle { x_min: 450.9, y_min: 275.9, x_max: 466.2, y_max: 290.9, net: "obs_92".into(), layer: 0 },
            Obstacle { x_min: 470.4, y_min: 275.9, x_max: 485.7, y_max: 290.9, net: "obs_93".into(), layer: 0 },
            Obstacle { x_min: 450.9, y_min: 295.0, x_max: 466.2, y_max: 310.0, net: "obs_94".into(), layer: 0 },
            Obstacle { x_min: 470.4, y_min: 314.1, x_max: 485.7, y_max: 329.1, net: "obs_95".into(), layer: 0 },
            Obstacle { x_min: 450.9, y_min: 333.2, x_max: 466.2, y_max: 348.2, net: "obs_96".into(), layer: 0 },
            Obstacle { x_min: 470.4, y_min: 333.2, x_max: 485.7, y_max: 348.2, net: "obs_97".into(), layer: 0 },
            Obstacle { x_min: 470.4, y_min: 371.4, x_max: 485.7, y_max: 386.4, net: "obs_98".into(), layer: 0 },
            Obstacle { x_min: 450.9, y_min: 390.5, x_max: 466.2, y_max: 405.5, net: "obs_99".into(), layer: 0 },
            Obstacle { x_min: 470.4, y_min: 390.5, x_max: 485.7, y_max: 405.5, net: "obs_100".into(), layer: 0 },
            Obstacle { x_min: 450.9, y_min: 428.7, x_max: 466.2, y_max: 443.7, net: "obs_101".into(), layer: 0 },
            Obstacle { x_min: 470.4, y_min: 428.7, x_max: 485.7, y_max: 443.7, net: "obs_102".into(), layer: 0 },
            Obstacle { x_min: 450.9, y_min: 447.8, x_max: 466.2, y_max: 462.8, net: "obs_103".into(), layer: 0 },
            Obstacle { x_min: 761.7, y_min: 314.1, x_max: 777.0, y_max: 329.1, net: "obs_104".into(), layer: 0 },
            Obstacle { x_min: 742.2, y_min: 333.2, x_max: 757.5, y_max: 348.2, net: "obs_105".into(), layer: 0 },
            Obstacle { x_min: 761.7, y_min: 333.2, x_max: 777.0, y_max: 348.2, net: "obs_106".into(), layer: 0 },
            Obstacle { x_min: 742.2, y_min: 352.3, x_max: 757.5, y_max: 367.3, net: "obs_107".into(), layer: 0 },
            Obstacle { x_min: 761.7, y_min: 352.3, x_max: 777.0, y_max: 367.3, net: "obs_108".into(), layer: 0 },
            Obstacle { x_min: 742.2, y_min: 371.4, x_max: 757.5, y_max: 386.4, net: "obs_109".into(), layer: 0 },
            Obstacle { x_min: 761.7, y_min: 371.4, x_max: 777.0, y_max: 386.4, net: "obs_110".into(), layer: 0 },
            Obstacle { x_min: 742.2, y_min: 390.5, x_max: 757.5, y_max: 405.5, net: "obs_111".into(), layer: 0 },
            Obstacle { x_min: 761.7, y_min: 390.5, x_max: 777.0, y_max: 405.5, net: "obs_112".into(), layer: 0 },
            Obstacle { x_min: 742.2, y_min: 428.7, x_max: 757.5, y_max: 443.7, net: "obs_113".into(), layer: 0 },
            Obstacle { x_min: 761.7, y_min: 428.7, x_max: 777.0, y_max: 443.7, net: "obs_114".into(), layer: 0 },
            Obstacle { x_min: 742.2, y_min: 447.8, x_max: 757.5, y_max: 462.8, net: "obs_115".into(), layer: 0 },
            Obstacle { x_min: 761.7, y_min: 447.8, x_max: 777.0, y_max: 462.8, net: "obs_116".into(), layer: 0 },
            Obstacle { x_min: 206.9, y_min: 496.2, x_max: 221.6, y_max: 503.0, net: "obs_117".into(), layer: 0 },
            Obstacle { x_min: 255.7, y_min: 486.6, x_max: 270.4, y_max: 493.4, net: "obs_118".into(), layer: 0 },
            Obstacle { x_min: 307.4, y_min: 494.5, x_max: 322.1, y_max: 501.3, net: "obs_119".into(), layer: 0 },
            Obstacle { x_min: 356.3, y_min: 485.0, x_max: 371.0, y_max: 491.8, net: "obs_120".into(), layer: 0 },
            Obstacle { x_min: 391.9, y_min: 531.8, x_max: 406.6, y_max: 538.6, net: "obs_121".into(), layer: 0 },
            Obstacle { x_min: 567.0, y_min: 487.2, x_max: 581.7, y_max: 494.0, net: "obs_122".into(), layer: 0 },
            Obstacle { x_min: 310.1, y_min: 553.6, x_max: 325.4, y_max: 568.6, net: "obs_123".into(), layer: 0 },
            Obstacle { x_min: 310.1, y_min: 572.7, x_max: 325.4, y_max: 587.7, net: "obs_124".into(), layer: 0 },
            Obstacle { x_min: 290.7, y_min: 630.0, x_max: 306.0, y_max: 645.0, net: "obs_125".into(), layer: 0 },
            Obstacle { x_min: 56.3, y_min: 95.5, x_max: 60.9, y_max: 112.0, net: "obs_126".into(), layer: 0 },
            Obstacle { x_min: 67.8, y_min: 95.5, x_max: 72.4, y_max: 112.0, net: "obs_127".into(), layer: 0 },
            Obstacle { x_min: 79.3, y_min: 95.5, x_max: 83.9, y_max: 112.0, net: "obs_128".into(), layer: 0 },
            Obstacle { x_min: 90.8, y_min: 95.5, x_max: 95.4, y_max: 112.0, net: "obs_129".into(), layer: 0 },
            Obstacle { x_min: 113.8, y_min: 95.5, x_max: 118.4, y_max: 112.0, net: "obs_130".into(), layer: 0 },
            Obstacle { x_min: 143.3, y_min: 51.4, x_max: 159.4, y_max: 67.2, net: "obs_131".into(), layer: 0 },
            Obstacle { x_min: 138.7, y_min: 88.3, x_max: 154.8, y_max: 104.1, net: "obs_132".into(), layer: 0 },
            Obstacle { x_min: 27.6, y_min: 88.3, x_max: 43.7, y_max: 104.1, net: "obs_133".into(), layer: 0 },
            Obstacle { x_min: 23.0, y_min: 51.4, x_max: 39.1, y_max: 67.2, net: "obs_134".into(), layer: 0 },
            Obstacle { x_min: 284.4, y_min: 79.9, x_max: 291.3, y_max: 93.1, net: "obs_135".into(), layer: 0 },
            Obstacle { x_min: 234.6, y_min: 79.9, x_max: 241.5, y_max: 93.1, net: "obs_136".into(), layer: 0 },
            Obstacle { x_min: 291.1, y_min: 70.5, x_max: 301.1, y_max: 88.5, net: "obs_137".into(), layer: 0 },
            Obstacle { x_min: 291.1, y_min: 41.0, x_max: 301.1, y_max: 55.3, net: "obs_138".into(), layer: 0 },
            Obstacle { x_min: 224.9, y_min: 70.5, x_max: 234.9, y_max: 88.5, net: "obs_139".into(), layer: 0 },
            Obstacle { x_min: 224.9, y_min: 41.0, x_max: 234.9, y_max: 55.3, net: "obs_140".into(), layer: 0 },
            Obstacle { x_min: 31.9, y_min: 625.1, x_max: 36.5, y_max: 637.1, net: "obs_141".into(), layer: 0 },
            Obstacle { x_min: 43.4, y_min: 625.1, x_max: 48.0, y_max: 637.1, net: "obs_142".into(), layer: 0 },
            Obstacle { x_min: 54.9, y_min: 625.1, x_max: 59.5, y_max: 637.1, net: "obs_143".into(), layer: 0 },
            Obstacle { x_min: 66.4, y_min: 625.1, x_max: 71.0, y_max: 637.1, net: "obs_144".into(), layer: 0 },
            Obstacle { x_min: 70.2, y_min: 625.1, x_max: 74.8, y_max: 637.1, net: "obs_145".into(), layer: 0 },
            Obstacle { x_min: 74.0, y_min: 625.1, x_max: 78.6, y_max: 637.1, net: "obs_146".into(), layer: 0 },
            Obstacle { x_min: 77.9, y_min: 625.1, x_max: 82.5, y_max: 637.1, net: "obs_147".into(), layer: 0 },
            Obstacle { x_min: 81.7, y_min: 625.1, x_max: 86.3, y_max: 637.1, net: "obs_148".into(), layer: 0 },
            Obstacle { x_min: 85.5, y_min: 625.1, x_max: 90.1, y_max: 637.1, net: "obs_149".into(), layer: 0 },
            Obstacle { x_min: 99.6, y_min: 329.2, x_max: 104.6, y_max: 334.1, net: "obs_150".into(), layer: 0 },
            Obstacle { x_min: 64.0, y_min: 95.5, x_max: 68.6, y_max: 112.0, net: "obs_151".into(), layer: 0 },
            Obstacle { x_min: 761.7, y_min: 333.2, x_max: 777.0, y_max: 348.2, net: "obs_152".into(), layer: 0 },
            Obstacle { x_min: 107.2, y_min: 336.7, x_max: 112.2, y_max: 341.6, net: "obs_153".into(), layer: 0 },
            Obstacle { x_min: 110.0, y_min: 95.5, x_max: 114.6, y_max: 112.0, net: "obs_154".into(), layer: 0 },
            Obstacle { x_min: 470.4, y_min: 275.9, x_max: 485.7, y_max: 290.9, net: "obs_155".into(), layer: 0 },
            Obstacle { x_min: 262.6, y_min: 79.9, x_max: 267.2, y_max: 93.1, net: "obs_156".into(), layer: 0 },
            Obstacle { x_min: 761.7, y_min: 314.1, x_max: 777.0, y_max: 329.1, net: "obs_157".into(), layer: 0 },
            Obstacle { x_min: 103.4, y_min: 332.9, x_max: 108.4, y_max: 337.8, net: "obs_158".into(), layer: 0 },
            Obstacle { x_min: 60.2, y_min: 95.5, x_max: 64.8, y_max: 112.0, net: "obs_159".into(), layer: 0 },
            Obstacle { x_min: 122.6, y_min: 325.4, x_max: 127.6, y_max: 330.3, net: "obs_160".into(), layer: 0 },
            Obstacle { x_min: 51.0, y_min: 625.1, x_max: 55.6, y_max: 637.1, net: "obs_161".into(), layer: 0 },
            Obstacle { x_min: 122.6, y_min: 329.2, x_max: 127.6, y_max: 334.1, net: "obs_162".into(), layer: 0 },
            Obstacle { x_min: 39.6, y_min: 625.1, x_max: 44.2, y_max: 637.1, net: "obs_163".into(), layer: 0 },
            Obstacle { x_min: 122.6, y_min: 317.9, x_max: 127.6, y_max: 322.8, net: "obs_164".into(), layer: 0 },
            Obstacle { x_min: 126.4, y_min: 317.9, x_max: 131.4, y_max: 322.8, net: "obs_165".into(), layer: 0 },
            Obstacle { x_min: 99.6, y_min: 321.6, x_max: 104.6, y_max: 326.5, net: "obs_166".into(), layer: 0 },
            Obstacle { x_min: 87.0, y_min: 95.5, x_max: 91.6, y_max: 112.0, net: "obs_167".into(), layer: 0 },
            Obstacle { x_min: 122.6, y_min: 332.9, x_max: 127.6, y_max: 337.8, net: "obs_168".into(), layer: 0 },
            Obstacle { x_min: 126.4, y_min: 332.9, x_max: 131.4, y_max: 337.8, net: "obs_169".into(), layer: 0 },
            Obstacle { x_min: 99.6, y_min: 336.7, x_max: 104.6, y_max: 341.6, net: "obs_170".into(), layer: 0 },
            Obstacle { x_min: 98.5, y_min: 95.5, x_max: 103.1, y_max: 112.0, net: "obs_171".into(), layer: 0 },
            Obstacle { x_min: 126.4, y_min: 329.2, x_max: 131.4, y_max: 334.1, net: "obs_172".into(), layer: 0 },
            Obstacle { x_min: 35.7, y_min: 625.1, x_max: 40.3, y_max: 637.1, net: "obs_173".into(), layer: 0 },
            Obstacle { x_min: 290.7, y_min: 630.0, x_max: 306.0, y_max: 645.0, net: "obs_174".into(), layer: 0 },
            Obstacle { x_min: 742.2, y_min: 371.4, x_max: 757.5, y_max: 386.4, net: "obs_175".into(), layer: 0 },
            Obstacle { x_min: 761.7, y_min: 352.3, x_max: 777.0, y_max: 367.3, net: "obs_176".into(), layer: 0 },
            Obstacle { x_min: 190.3, y_min: 77.9, x_max: 196.7, y_max: 85.0, net: "obs_177".into(), layer: 0 },
            Obstacle { x_min: 270.3, y_min: 79.9, x_max: 274.9, y_max: 93.1, net: "obs_178".into(), layer: 0 },
            Obstacle { x_min: 310.1, y_min: 591.8, x_max: 325.4, y_max: 606.8, net: "obs_179".into(), layer: 0 },
            Obstacle { x_min: 450.9, y_min: 218.6, x_max: 466.2, y_max: 233.6, net: "obs_180".into(), layer: 0 },
            Obstacle { x_min: 470.4, y_min: 237.7, x_max: 485.7, y_max: 252.7, net: "obs_181".into(), layer: 0 },
            Obstacle { x_min: 122.6, y_min: 314.1, x_max: 127.6, y_max: 319.0, net: "obs_182".into(), layer: 0 },
            Obstacle { x_min: 126.4, y_min: 314.1, x_max: 131.4, y_max: 319.0, net: "obs_183".into(), layer: 0 },
            Obstacle { x_min: 99.6, y_min: 317.9, x_max: 104.6, y_max: 322.8, net: "obs_184".into(), layer: 0 },
            Obstacle { x_min: 107.2, y_min: 332.9, x_max: 112.2, y_max: 337.8, net: "obs_185".into(), layer: 0 },
            Obstacle { x_min: 383.6, y_min: 293.3, x_max: 392.6, y_max: 302.7, net: "obs_186".into(), layer: 0 },
            Obstacle { x_min: 303.2, y_min: 379.0, x_max: 309.8, y_max: 385.9, net: "obs_187".into(), layer: 0 },
            Obstacle { x_min: 225.7, y_min: 330.0, x_max: 232.3, y_max: 336.9, net: "obs_188".into(), layer: 0 },
            Obstacle { x_min: 470.4, y_min: 352.3, x_max: 485.7, y_max: 367.3, net: "obs_189".into(), layer: 0 },
            Obstacle { x_min: 470.4, y_min: 447.8, x_max: 485.7, y_max: 462.8, net: "obs_190".into(), layer: 0 },
            Obstacle { x_min: 761.7, y_min: 275.9, x_max: 777.0, y_max: 290.9, net: "obs_191".into(), layer: 0 },
            Obstacle { x_min: 310.1, y_min: 553.6, x_max: 325.4, y_max: 568.6, net: "obs_192".into(), layer: 0 },
            Obstacle { x_min: 114.9, y_min: 340.4, x_max: 119.9, y_max: 345.3, net: "obs_193".into(), layer: 0 },
            Obstacle { x_min: 317.4, y_min: 350.7, x_max: 330.4, y_max: 362.0, net: "obs_194".into(), layer: 0 },
            Obstacle { x_min: 372.6, y_min: 324.7, x_max: 379.2, y_max: 331.6, net: "obs_195".into(), layer: 0 },
            Obstacle { x_min: 470.4, y_min: 295.0, x_max: 485.7, y_max: 310.0, net: "obs_196".into(), layer: 0 },
            Obstacle { x_min: 356.3, y_min: 494.5, x_max: 371.0, y_max: 501.3, net: "obs_197".into(), layer: 0 },
            Obstacle { x_min: 290.7, y_min: 572.7, x_max: 306.0, y_max: 587.7, net: "obs_198".into(), layer: 0 },
            Obstacle { x_min: 450.9, y_min: 333.2, x_max: 466.2, y_max: 348.2, net: "obs_199".into(), layer: 0 },
            Obstacle { x_min: 742.2, y_min: 237.7, x_max: 757.5, y_max: 252.7, net: "obs_200".into(), layer: 0 },
            Obstacle { x_min: 391.9, y_min: 541.3, x_max: 406.6, y_max: 548.1, net: "obs_201".into(), layer: 0 },
            Obstacle { x_min: 399.4, y_min: 454.5, x_max: 405.8, y_max: 461.6, net: "obs_202".into(), layer: 0 },
            Obstacle { x_min: 470.4, y_min: 371.4, x_max: 485.7, y_max: 386.4, net: "obs_203".into(), layer: 0 },
            Obstacle { x_min: 231.2, y_min: 204.9, x_max: 237.6, y_max: 212.0, net: "obs_204".into(), layer: 0 },
            Obstacle { x_min: 360.4, y_min: 22.6, x_max: 371.5, y_max: 38.4, net: "obs_205".into(), layer: 0 },
            Obstacle { x_min: 422.5, y_min: 97.8, x_max: 440.1, y_max: 111.3, net: "obs_206".into(), layer: 0 },
            Obstacle { x_min: 517.7, y_min: 97.1, x_max: 527.7, y_max: 110.3, net: "obs_207".into(), layer: 0 },
            Obstacle { x_min: 470.4, y_min: 218.6, x_max: 485.7, y_max: 233.6, net: "obs_208".into(), layer: 0 },
            Obstacle { x_min: 470.4, y_min: 237.7, x_max: 485.7, y_max: 252.7, net: "obs_209".into(), layer: 0 },
            Obstacle { x_min: 117.7, y_min: 95.5, x_max: 122.3, y_max: 112.0, net: "obs_210".into(), layer: 0 },
            Obstacle { x_min: 278.3, y_min: 79.9, x_max: 285.2, y_max: 93.1, net: "obs_211".into(), layer: 0 },
            Obstacle { x_min: 258.8, y_min: 79.9, x_max: 263.4, y_max: 93.1, net: "obs_212".into(), layer: 0 },
            Obstacle { x_min: 251.1, y_min: 79.9, x_max: 255.7, y_max: 93.1, net: "obs_213".into(), layer: 0 },
            Obstacle { x_min: 240.8, y_min: 79.9, x_max: 247.7, y_max: 93.1, net: "obs_214".into(), layer: 0 },
            Obstacle { x_min: 266.4, y_min: 79.9, x_max: 271.0, y_max: 93.1, net: "obs_215".into(), layer: 0 },
            Obstacle { x_min: 274.1, y_min: 79.9, x_max: 278.7, y_max: 93.1, net: "obs_216".into(), layer: 0 },
            Obstacle { x_min: 761.7, y_min: 256.8, x_max: 777.0, y_max: 271.8, net: "obs_217".into(), layer: 0 },
            Obstacle { x_min: 450.9, y_min: 256.8, x_max: 466.2, y_max: 271.8, net: "obs_218".into(), layer: 0 },
            Obstacle { x_min: 103.4, y_min: 317.9, x_max: 108.4, y_max: 322.8, net: "obs_219".into(), layer: 0 },
            Obstacle { x_min: 107.2, y_min: 325.4, x_max: 112.2, y_max: 330.3, net: "obs_220".into(), layer: 0 },
            Obstacle { x_min: 417.1, y_min: 349.9, x_max: 426.1, y_max: 359.3, net: "obs_221".into(), layer: 0 },
            Obstacle { x_min: 191.9, y_min: 341.1, x_max: 198.5, y_max: 348.0, net: "obs_222".into(), layer: 0 },
            Obstacle { x_min: 183.2, y_min: 315.8, x_max: 189.8, y_max: 322.7, net: "obs_223".into(), layer: 0 },
            Obstacle { x_min: 99.6, y_min: 325.4, x_max: 104.6, y_max: 330.3, net: "obs_224".into(), layer: 0 },
            Obstacle { x_min: 75.5, y_min: 95.5, x_max: 80.1, y_max: 112.0, net: "obs_225".into(), layer: 0 },
            Obstacle { x_min: 103.4, y_min: 321.6, x_max: 108.4, y_max: 326.5, net: "obs_226".into(), layer: 0 },
            Obstacle { x_min: 94.7, y_min: 95.5, x_max: 99.3, y_max: 112.0, net: "obs_227".into(), layer: 0 },
            Obstacle { x_min: 470.4, y_min: 314.1, x_max: 485.7, y_max: 329.1, net: "obs_228".into(), layer: 0 },
            Obstacle { x_min: 742.2, y_min: 447.8, x_max: 757.5, y_max: 462.8, net: "obs_229".into(), layer: 0 },
            Obstacle { x_min: 761.7, y_min: 409.6, x_max: 777.0, y_max: 424.6, net: "obs_230".into(), layer: 0 },
            Obstacle { x_min: 450.9, y_min: 275.9, x_max: 466.2, y_max: 290.9, net: "obs_231".into(), layer: 0 },
            Obstacle { x_min: 307.4, y_min: 485.0, x_max: 322.1, y_max: 491.8, net: "obs_232".into(), layer: 0 },
            Obstacle { x_min: 389.8, y_min: 670.4, x_max: 396.2, y_max: 677.5, net: "obs_233".into(), layer: 0 },
            Obstacle { x_min: 143.3, y_min: 51.4, x_max: 159.4, y_max: 67.2, net: "obs_234".into(), layer: 0 },
            Obstacle { x_min: 138.7, y_min: 88.3, x_max: 154.8, y_max: 104.1, net: "obs_235".into(), layer: 0 },
            Obstacle { x_min: 27.6, y_min: 88.3, x_max: 43.7, y_max: 104.1, net: "obs_236".into(), layer: 0 },
            Obstacle { x_min: 23.0, y_min: 51.4, x_max: 39.1, y_max: 67.2, net: "obs_237".into(), layer: 0 },
            Obstacle { x_min: 254.9, y_min: 79.9, x_max: 259.5, y_max: 93.1, net: "obs_238".into(), layer: 0 },
            Obstacle { x_min: 94.4, y_min: 646.2, x_max: 110.5, y_max: 665.0, net: "obs_239".into(), layer: 0 },
            Obstacle { x_min: 761.7, y_min: 295.0, x_max: 777.0, y_max: 310.0, net: "obs_240".into(), layer: 0 },
            Obstacle { x_min: 118.7, y_min: 317.9, x_max: 123.7, y_max: 322.8, net: "obs_241".into(), layer: 0 },
            Obstacle { x_min: 142.0, y_min: 401.1, x_max: 148.6, y_max: 408.0, net: "obs_242".into(), layer: 0 },
            Obstacle { x_min: 99.6, y_min: 314.1, x_max: 104.6, y_max: 319.0, net: "obs_243".into(), layer: 0 },
            Obstacle { x_min: 88.1, y_min: 377.5, x_max: 94.5, y_max: 384.6, net: "obs_244".into(), layer: 0 },
            Obstacle { x_min: 99.6, y_min: 332.9, x_max: 104.6, y_max: 337.8, net: "obs_245".into(), layer: 0 },
            Obstacle { x_min: 52.5, y_min: 95.5, x_max: 57.1, y_max: 112.0, net: "obs_246".into(), layer: 0 },
            Obstacle { x_min: 761.7, y_min: 237.7, x_max: 777.0, y_max: 252.7, net: "obs_247".into(), layer: 0 },
            Obstacle { x_min: 450.9, y_min: 352.3, x_max: 466.2, y_max: 367.3, net: "obs_248".into(), layer: 0 },
            Obstacle { x_min: 334.3, y_min: 350.7, x_max: 347.3, y_max: 362.0, net: "obs_249".into(), layer: 0 },
            Obstacle { x_min: 405.6, y_min: 319.1, x_max: 412.2, y_max: 326.0, net: "obs_250".into(), layer: 0 },
            Obstacle { x_min: 761.7, y_min: 218.6, x_max: 777.0, y_max: 233.6, net: "obs_251".into(), layer: 0 },
            Obstacle { x_min: 761.7, y_min: 390.5, x_max: 777.0, y_max: 405.5, net: "obs_252".into(), layer: 0 },
            Obstacle { x_min: 470.4, y_min: 409.6, x_max: 485.7, y_max: 424.6, net: "obs_253".into(), layer: 0 },
            Obstacle { x_min: 450.9, y_min: 237.7, x_max: 466.2, y_max: 252.7, net: "obs_254".into(), layer: 0 },
            Obstacle { x_min: 742.2, y_min: 314.1, x_max: 757.5, y_max: 329.1, net: "obs_255".into(), layer: 0 },
            Obstacle { x_min: 450.9, y_min: 409.6, x_max: 466.2, y_max: 424.6, net: "obs_256".into(), layer: 0 },
            Obstacle { x_min: 335.5, y_min: 171.4, x_max: 353.1, y_max: 184.9, net: "obs_257".into(), layer: 0 },
            Obstacle { x_min: 383.8, y_min: 162.7, x_max: 401.4, y_max: 193.5, net: "obs_258".into(), layer: 0 },
            Obstacle { x_min: 361.9, y_min: 223.2, x_max: 371.9, y_max: 236.4, net: "obs_259".into(), layer: 0 },
            Obstacle { x_min: 386.9, y_min: 252.8, x_max: 393.5, y_max: 259.7, net: "obs_260".into(), layer: 0 },
            Obstacle { x_min: 107.2, y_min: 317.9, x_max: 112.2, y_max: 322.8, net: "obs_261".into(), layer: 0 },
            Obstacle { x_min: 111.1, y_min: 317.9, x_max: 116.1, y_max: 322.8, net: "obs_262".into(), layer: 0 },
            Obstacle { x_min: 114.9, y_min: 317.9, x_max: 119.9, y_max: 322.8, net: "obs_263".into(), layer: 0 },
            Obstacle { x_min: 310.1, y_min: 610.9, x_max: 325.4, y_max: 625.9, net: "obs_264".into(), layer: 0 },
            Obstacle { x_min: 126.4, y_min: 325.4, x_max: 131.4, y_max: 330.3, net: "obs_265".into(), layer: 0 },
            Obstacle { x_min: 47.2, y_min: 625.1, x_max: 51.8, y_max: 637.1, net: "obs_266".into(), layer: 0 },
            Obstacle { x_min: 122.6, y_min: 336.7, x_max: 127.6, y_max: 341.6, net: "obs_267".into(), layer: 0 },
            Obstacle { x_min: 126.4, y_min: 336.7, x_max: 131.4, y_max: 341.6, net: "obs_268".into(), layer: 0 },
            Obstacle { x_min: 99.6, y_min: 340.4, x_max: 104.6, y_max: 345.3, net: "obs_269".into(), layer: 0 },
            Obstacle { x_min: 121.5, y_min: 95.5, x_max: 126.1, y_max: 112.0, net: "obs_270".into(), layer: 0 },
            Obstacle { x_min: 450.9, y_min: 390.5, x_max: 466.2, y_max: 405.5, net: "obs_271".into(), layer: 0 },
            Obstacle { x_min: 450.9, y_min: 428.7, x_max: 466.2, y_max: 443.7, net: "obs_272".into(), layer: 0 },
            Obstacle { x_min: 290.7, y_min: 572.7, x_max: 306.0, y_max: 587.7, net: "obs_273".into(), layer: 0 },
            Obstacle { x_min: 343.0, y_min: 541.3, x_max: 357.7, y_max: 548.1, net: "obs_274".into(), layer: 0 },
            Obstacle { x_min: 310.1, y_min: 591.8, x_max: 325.4, y_max: 606.8, net: "obs_275".into(), layer: 0 },
            Obstacle { x_min: 450.9, y_min: 447.8, x_max: 466.2, y_max: 462.8, net: "obs_276".into(), layer: 0 },
            Obstacle { x_min: 761.7, y_min: 428.7, x_max: 777.0, y_max: 443.7, net: "obs_277".into(), layer: 0 },
            Obstacle { x_min: 114.9, y_min: 336.7, x_max: 119.9, y_max: 341.6, net: "obs_278".into(), layer: 0 },
            Obstacle { x_min: 111.3, y_min: 405.4, x_max: 117.7, y_max: 412.5, net: "obs_279".into(), layer: 0 },
            Obstacle { x_min: 255.7, y_min: 496.2, x_max: 270.4, y_max: 503.0, net: "obs_280".into(), layer: 0 },
            Obstacle { x_min: 290.7, y_min: 553.6, x_max: 306.0, y_max: 568.6, net: "obs_281".into(), layer: 0 },
            Obstacle { x_min: 742.2, y_min: 218.6, x_max: 757.5, y_max: 233.6, net: "obs_282".into(), layer: 0 },
            Obstacle { x_min: 103.4, y_min: 325.4, x_max: 108.4, y_max: 330.3, net: "obs_283".into(), layer: 0 },
            Obstacle { x_min: 83.2, y_min: 95.5, x_max: 87.8, y_max: 112.0, net: "obs_284".into(), layer: 0 },
            Obstacle { x_min: 422.5, y_min: 80.5, x_max: 440.1, y_max: 94.0, net: "obs_285".into(), layer: 0 },
            Obstacle { x_min: 470.8, y_min: 71.8, x_max: 488.4, y_max: 102.6, net: "obs_286".into(), layer: 0 },
            Obstacle { x_min: 560.9, y_min: 95.2, x_max: 570.9, y_max: 108.4, net: "obs_287".into(), layer: 0 },
            Obstacle { x_min: 507.3, y_min: 67.0, x_max: 513.9, y_max: 73.9, net: "obs_288".into(), layer: 0 },
            Obstacle { x_min: 211.2, y_min: 270.6, x_max: 228.8, y_max: 284.1, net: "obs_289".into(), layer: 0 },
            Obstacle { x_min: 277.4, y_min: 304.7, x_max: 287.4, y_max: 317.9, net: "obs_290".into(), layer: 0 },
            Obstacle { x_min: 242.0, y_min: 166.9, x_max: 259.6, y_max: 180.4, net: "obs_291".into(), layer: 0 },
            Obstacle { x_min: 267.3, y_min: 200.1, x_max: 277.3, y_max: 213.3, net: "obs_292".into(), layer: 0 },
            Obstacle { x_min: 335.5, y_min: 188.7, x_max: 353.1, y_max: 202.2, net: "obs_293".into(), layer: 0 },
            Obstacle { x_min: 345.5, y_min: 253.5, x_max: 355.5, y_max: 266.7, net: "obs_294".into(), layer: 0 },
            Obstacle { x_min: 111.1, y_min: 332.9, x_max: 116.1, y_max: 337.8, net: "obs_295".into(), layer: 0 },
            Obstacle { x_min: 118.7, y_min: 340.4, x_max: 123.7, y_max: 345.3, net: "obs_296".into(), layer: 0 },
            Obstacle { x_min: 122.6, y_min: 340.4, x_max: 127.6, y_max: 345.3, net: "obs_297".into(), layer: 0 },
            Obstacle { x_min: 371.5, y_min: 293.3, x_max: 380.5, y_max: 302.7, net: "obs_298".into(), layer: 0 },
            Obstacle { x_min: 121.8, y_min: 429.5, x_max: 128.2, y_max: 436.6, net: "obs_299".into(), layer: 0 },
            Obstacle { x_min: 151.5, y_min: 429.7, x_max: 157.9, y_max: 436.8, net: "obs_300".into(), layer: 0 },
            Obstacle { x_min: 119.1, y_min: 405.4, x_max: 125.5, y_max: 412.5, net: "obs_301".into(), layer: 0 },
            Obstacle { x_min: 139.7, y_min: 376.5, x_max: 146.3, y_max: 383.4, net: "obs_302".into(), layer: 0 },
            Obstacle { x_min: 450.9, y_min: 218.6, x_max: 466.2, y_max: 233.6, net: "obs_303".into(), layer: 0 },
            Obstacle { x_min: 450.9, y_min: 352.3, x_max: 466.2, y_max: 367.3, net: "obs_304".into(), layer: 0 },
            Obstacle { x_min: 470.4, y_min: 352.3, x_max: 485.7, y_max: 367.3, net: "obs_305".into(), layer: 0 },
            Obstacle { x_min: 450.9, y_min: 371.4, x_max: 466.2, y_max: 386.4, net: "obs_306".into(), layer: 0 },
            Obstacle { x_min: 222.7, y_min: 458.4, x_max: 229.1, y_max: 465.5, net: "obs_307".into(), layer: 0 },
            Obstacle { x_min: 381.9, y_min: 670.4, x_max: 388.3, y_max: 677.5, net: "obs_308".into(), layer: 0 },
            Obstacle { x_min: 407.2, y_min: 454.5, x_max: 413.6, y_max: 461.6, net: "obs_309".into(), layer: 0 },
            Obstacle { x_min: 422.3, y_min: 500.0, x_max: 428.7, y_max: 507.1, net: "obs_310".into(), layer: 0 },
            Obstacle { x_min: 343.0, y_min: 531.8, x_max: 357.7, y_max: 538.6, net: "obs_311".into(), layer: 0 },
            Obstacle { x_min: 290.7, y_min: 591.8, x_max: 306.0, y_max: 606.8, net: "obs_312".into(), layer: 0 },
            Obstacle { x_min: 450.9, y_min: 314.1, x_max: 466.2, y_max: 329.1, net: "obs_313".into(), layer: 0 },
            Obstacle { x_min: 310.1, y_min: 630.0, x_max: 325.4, y_max: 645.0, net: "obs_314".into(), layer: 0 },
            Obstacle { x_min: 239.0, y_min: 204.9, x_max: 245.4, y_max: 212.0, net: "obs_315".into(), layer: 0 },
            Obstacle { x_min: 212.2, y_min: 121.6, x_max: 221.9, y_max: 134.4, net: "obs_316".into(), layer: 0 },
            Obstacle { x_min: 742.2, y_min: 256.8, x_max: 757.5, y_max: 271.8, net: "obs_317".into(), layer: 0 },
            Obstacle { x_min: 761.7, y_min: 371.4, x_max: 777.0, y_max: 386.4, net: "obs_318".into(), layer: 0 },
            Obstacle { x_min: 310.1, y_min: 572.7, x_max: 325.4, y_max: 587.7, net: "obs_319".into(), layer: 0 },
            Obstacle { x_min: 327.5, y_min: 23.8, x_max: 333.9, y_max: 30.9, net: "obs_320".into(), layer: 0 },
            Obstacle { x_min: 247.3, y_min: 79.9, x_max: 251.9, y_max: 93.1, net: "obs_321".into(), layer: 0 },
            Obstacle { x_min: 290.7, y_min: 553.6, x_max: 306.0, y_max: 568.6, net: "obs_322".into(), layer: 0 },
            Obstacle { x_min: 742.2, y_min: 409.6, x_max: 757.5, y_max: 424.6, net: "obs_323".into(), layer: 0 },
            Obstacle { x_min: 103.4, y_min: 329.2, x_max: 108.4, y_max: 334.1, net: "obs_324".into(), layer: 0 },
            Obstacle { x_min: 71.7, y_min: 95.5, x_max: 76.3, y_max: 112.0, net: "obs_325".into(), layer: 0 },
            Obstacle { x_min: 291.1, y_min: 70.5, x_max: 301.1, y_max: 88.5, net: "obs_326".into(), layer: 0 },
            Obstacle { x_min: 291.1, y_min: 41.0, x_max: 301.1, y_max: 55.3, net: "obs_327".into(), layer: 0 },
            Obstacle { x_min: 224.9, y_min: 70.5, x_max: 234.9, y_max: 88.5, net: "obs_328".into(), layer: 0 },
            Obstacle { x_min: 224.9, y_min: 41.0, x_max: 234.9, y_max: 55.3, net: "obs_329".into(), layer: 0 },
            Obstacle { x_min: 450.9, y_min: 295.0, x_max: 466.2, y_max: 310.0, net: "obs_330".into(), layer: 0 },
            Obstacle { x_min: 470.4, y_min: 218.6, x_max: 485.7, y_max: 233.6, net: "obs_331".into(), layer: 0 },
            Obstacle { x_min: 290.7, y_min: 610.9, x_max: 306.0, y_max: 625.9, net: "obs_332".into(), layer: 0 },
            Obstacle { x_min: 742.2, y_min: 295.0, x_max: 757.5, y_max: 310.0, net: "obs_333".into(), layer: 0 },
            Obstacle { x_min: 211.2, y_min: 253.3, x_max: 228.8, y_max: 266.8, net: "obs_334".into(), layer: 0 },
            Obstacle { x_min: 259.5, y_min: 244.6, x_max: 277.1, y_max: 275.4, net: "obs_335".into(), layer: 0 },
            Obstacle { x_min: 317.6, y_min: 222.5, x_max: 327.6, y_max: 235.7, net: "obs_336".into(), layer: 0 },
            Obstacle { x_min: 338.0, y_min: 289.4, x_max: 344.6, y_max: 296.3, net: "obs_337".into(), layer: 0 },
            Obstacle { x_min: 103.4, y_min: 340.4, x_max: 108.4, y_max: 345.3, net: "obs_338".into(), layer: 0 },
            Obstacle { x_min: 107.2, y_min: 340.4, x_max: 112.2, y_max: 345.3, net: "obs_339".into(), layer: 0 },
            Obstacle { x_min: 102.3, y_min: 95.5, x_max: 106.9, y_max: 112.0, net: "obs_340".into(), layer: 0 },
            Obstacle { x_min: 106.2, y_min: 95.5, x_max: 110.8, y_max: 112.0, net: "obs_341".into(), layer: 0 },
            Obstacle { x_min: 111.7, y_min: 314.7, x_max: 115.5, y_max: 318.5, net: "obs_342".into(), layer: 0 },
            Obstacle { x_min: 119.3, y_min: 314.7, x_max: 123.1, y_max: 318.5, net: "obs_343".into(), layer: 0 },
            Obstacle { x_min: 107.8, y_min: 314.7, x_max: 111.6, y_max: 318.5, net: "obs_344".into(), layer: 0 },
            Obstacle { x_min: 104.0, y_min: 314.7, x_max: 107.8, y_max: 318.5, net: "obs_345".into(), layer: 0 },
            Obstacle { x_min: 111.7, y_min: 322.2, x_max: 115.5, y_max: 326.0, net: "obs_346".into(), layer: 0 },
            Obstacle { x_min: 115.5, y_min: 322.2, x_max: 119.3, y_max: 326.0, net: "obs_347".into(), layer: 0 },
            Obstacle { x_min: 111.7, y_min: 325.9, x_max: 115.5, y_max: 329.7, net: "obs_348".into(), layer: 0 },
            Obstacle { x_min: 115.5, y_min: 325.9, x_max: 119.3, y_max: 329.7, net: "obs_349".into(), layer: 0 },
            Obstacle { x_min: 119.3, y_min: 325.9, x_max: 123.1, y_max: 329.7, net: "obs_350".into(), layer: 0 },
            Obstacle { x_min: 107.8, y_min: 329.7, x_max: 111.6, y_max: 333.5, net: "obs_351".into(), layer: 0 },
            Obstacle { x_min: 111.7, y_min: 329.7, x_max: 115.5, y_max: 333.5, net: "obs_352".into(), layer: 0 },
            Obstacle { x_min: 115.5, y_min: 329.7, x_max: 119.3, y_max: 333.5, net: "obs_353".into(), layer: 0 },
            Obstacle { x_min: 119.3, y_min: 329.7, x_max: 123.1, y_max: 333.5, net: "obs_354".into(), layer: 0 },
            Obstacle { x_min: 127.0, y_min: 341.0, x_max: 130.8, y_max: 344.8, net: "obs_355".into(), layer: 0 },
            Obstacle { x_min: 111.7, y_min: 333.5, x_max: 115.5, y_max: 337.3, net: "obs_356".into(), layer: 0 },
            Obstacle { x_min: 123.2, y_min: 341.0, x_max: 127.0, y_max: 344.8, net: "obs_357".into(), layer: 0 },
            Obstacle { x_min: 104.0, y_min: 337.2, x_max: 107.8, y_max: 341.0, net: "obs_358".into(), layer: 0 },
            Obstacle { x_min: 107.8, y_min: 322.2, x_max: 111.6, y_max: 326.0, net: "obs_359".into(), layer: 0 },
            Obstacle { x_min: 115.5, y_min: 333.5, x_max: 119.3, y_max: 337.3, net: "obs_360".into(), layer: 0 },
            Obstacle { x_min: 119.3, y_min: 322.2, x_max: 123.1, y_max: 326.0, net: "obs_361".into(), layer: 0 },
            Obstacle { x_min: 119.3, y_min: 333.5, x_max: 123.1, y_max: 337.3, net: "obs_362".into(), layer: 0 },
            Obstacle { x_min: 115.5, y_min: 318.4, x_max: 119.3, y_max: 322.2, net: "obs_363".into(), layer: 0 },
            Obstacle { x_min: 100.2, y_min: 325.9, x_max: 104.0, y_max: 329.7, net: "obs_364".into(), layer: 0 },
            Obstacle { x_min: 104.0, y_min: 325.9, x_max: 107.8, y_max: 329.7, net: "obs_365".into(), layer: 0 },
            Obstacle { x_min: 100.2, y_min: 329.7, x_max: 104.0, y_max: 333.5, net: "obs_366".into(), layer: 0 },
            Obstacle { x_min: 104.0, y_min: 329.7, x_max: 107.8, y_max: 333.5, net: "obs_367".into(), layer: 0 },
            Obstacle { x_min: 100.2, y_min: 333.5, x_max: 104.0, y_max: 337.3, net: "obs_368".into(), layer: 0 },
            Obstacle { x_min: 104.0, y_min: 333.5, x_max: 107.8, y_max: 337.3, net: "obs_369".into(), layer: 0 },
            Obstacle { x_min: 100.2, y_min: 322.2, x_max: 104.0, y_max: 326.0, net: "obs_370".into(), layer: 0 },
            Obstacle { x_min: 104.0, y_min: 322.2, x_max: 107.8, y_max: 326.0, net: "obs_371".into(), layer: 0 },
            Obstacle { x_min: 127.0, y_min: 329.7, x_max: 130.8, y_max: 333.5, net: "obs_372".into(), layer: 0 },
            Obstacle { x_min: 123.2, y_min: 329.7, x_max: 127.0, y_max: 333.5, net: "obs_373".into(), layer: 0 },
            Obstacle { x_min: 127.0, y_min: 325.9, x_max: 130.8, y_max: 329.7, net: "obs_374".into(), layer: 0 },
            Obstacle { x_min: 123.2, y_min: 325.9, x_max: 127.0, y_max: 329.7, net: "obs_375".into(), layer: 0 },
            Obstacle { x_min: 127.0, y_min: 322.2, x_max: 130.8, y_max: 326.0, net: "obs_376".into(), layer: 0 },
            Obstacle { x_min: 123.2, y_min: 322.2, x_max: 127.0, y_max: 326.0, net: "obs_377".into(), layer: 0 },
            Obstacle { x_min: 111.7, y_min: 341.0, x_max: 115.5, y_max: 344.8, net: "obs_378".into(), layer: 0 },
            Obstacle { x_min: 111.7, y_min: 337.2, x_max: 115.5, y_max: 341.0, net: "obs_379".into(), layer: 0 },
            Obstacle { x_min: 107.8, y_min: 341.0, x_max: 111.6, y_max: 344.8, net: "obs_380".into(), layer: 0 },
            Obstacle { x_min: 107.8, y_min: 337.2, x_max: 111.6, y_max: 341.0, net: "obs_381".into(), layer: 0 },
            Obstacle { x_min: 100.2, y_min: 337.2, x_max: 104.0, y_max: 341.0, net: "obs_382".into(), layer: 0 },
            Obstacle { x_min: 100.2, y_min: 341.0, x_max: 104.0, y_max: 344.8, net: "obs_383".into(), layer: 0 },
            Obstacle { x_min: 115.5, y_min: 337.2, x_max: 119.3, y_max: 341.0, net: "obs_384".into(), layer: 0 },
            Obstacle { x_min: 100.2, y_min: 314.7, x_max: 104.0, y_max: 318.5, net: "obs_385".into(), layer: 0 },
            Obstacle { x_min: 115.5, y_min: 341.0, x_max: 119.3, y_max: 344.8, net: "obs_386".into(), layer: 0 },
            Obstacle { x_min: 119.3, y_min: 318.4, x_max: 123.1, y_max: 322.2, net: "obs_387".into(), layer: 0 },
            Obstacle { x_min: 100.2, y_min: 318.4, x_max: 104.0, y_max: 322.2, net: "obs_388".into(), layer: 0 },
            Obstacle { x_min: 107.8, y_min: 333.5, x_max: 111.6, y_max: 337.3, net: "obs_389".into(), layer: 0 },
            Obstacle { x_min: 104.0, y_min: 318.4, x_max: 107.8, y_max: 322.2, net: "obs_390".into(), layer: 0 },
            Obstacle { x_min: 107.8, y_min: 325.9, x_max: 111.6, y_max: 329.7, net: "obs_391".into(), layer: 0 },
        ];
        let path = route_vg((100.0, 350.0), (700.0, 350.0), &obstacles, "route", 0);
        assert!(path.is_some(), "should find path through board");
        let pts = path.unwrap();
        for i in 0..pts.len() - 1 {
            let (ax, ay) = pts[i];
            let (bx, by) = pts[i + 1];
            for obs in &obstacles {
                assert!(!obs.blocks_segment(ax, ay, bx, by),
                    "seg ({:.1},{:.1})->({:.1},{:.1}) crosses {} [{:.0},{:.0}]-[{:.0},{:.0}]",
                    ax, ay, bx, by, obs.net, obs.x_min, obs.y_min, obs.x_max, obs.y_max);
            }
        }
        eprintln!("Real board: {} waypoints, {} obstacles", pts.len(), obstacles.len());
    }
}
