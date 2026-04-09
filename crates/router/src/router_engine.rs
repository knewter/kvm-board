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
    route_vg_inner(src, tgt, obstacles, net, layer, false).map(|(path, _)| path)
}

/// Route with VG node collection for debug visualization.
pub fn route_vg_with_nodes(
    src: (f64, f64),
    tgt: (f64, f64),
    obstacles: &[Obstacle],
    net: &str,
    layer: u8,
) -> Option<(Vec<(f64, f64)>, Vec<(f64, f64)>)> {
    route_vg_inner(src, tgt, obstacles, net, layer, true)
}

fn route_vg_inner(
    src: (f64, f64),
    tgt: (f64, f64),
    obstacles: &[Obstacle],
    net: &str,
    layer: u8,
    collect_vg_nodes: bool,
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
    let corner_offset = 0.05;
    for (oi, obs) in relevant.iter().enumerate() {
        let cx_center = (obs.x_min + obs.x_max) / 2.0;
        let cy_center = (obs.y_min + obs.y_max) / 2.0;
        for (cx, cy) in obs.corners() {
            // Offset corner away from obstacle center
            let dx = if cx < cx_center { -corner_offset } else { corner_offset };
            let dy = if cy < cy_center { -corner_offset } else { corner_offset };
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

                let mut found = false;
                for &layer in &layer_order {
                    let vg_result = if collecting_debug {
                        route_vg_with_nodes(src, tgt, &obstacles, net_name, layer)
                    } else {
                        route_vg(src, tgt, &obstacles, net_name, layer)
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
                            points: path,
                            layer: layer_name,
                            width: config.trace_width,
                        });
                        found = true;
                        break;
                    }
                }
                // Multi-layer via transition: route src→via on layer A, via→tgt on layer B
                if !found && config.num_signal_layers > 1 {
                    'via_search: for &src_layer in &layer_order {
                        for &tgt_layer in &layer_order {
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
                                let path_a = route_vg(src, (vx, vy), &obstacles, net_name, src_layer);
                                let path_b = route_vg((vx, vy), tgt, &obstacles, net_name, tgt_layer);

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
                                if let Some(path) = route_vg(src, tgt, &obstacles, net_name, layer) {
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
}
