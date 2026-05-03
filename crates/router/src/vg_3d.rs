//! 3D product-graph construction for the new router.
//!
//! State = (node_idx, layer). Vertices = N × L. Edges:
//! - On-layer: (i, ℓ) ↔ (j, ℓ) iff segment unblocked on layer ℓ
//! - Via:      (i, ℓ₁) ↔ (i, ℓ₂) iff a padstack fits at pos(i)
//!
//! VG nodes = union of obstacle corners across all layers + src + tgt.
//! This guarantees a via can land on any node (FreeRouting trick).

use crate::geometry::{CostModel, Point, Stackup};
use crate::obstacles::LayeredObstacles;
use std::collections::HashMap;

/// One on-layer edge: neighbor node + cost.
#[derive(Debug, Clone, Copy)]
pub struct LayerEdge {
    pub to: u32,
    pub cost: f64,
}

/// One via edge: target layer + padstack index in stackup + cost.
#[derive(Debug, Clone, Copy)]
pub struct ViaEdge {
    pub to_layer: u8,
    pub padstack_idx: u32,
    pub cost: f64,
}

/// The product graph for routing one net: shared VG nodes plus per-layer
/// adjacency and via edges.
pub struct ProductGraph {
    /// Node positions (N entries). Indexed by node_idx (u32).
    pub nodes: Vec<Point>,
    /// Per-layer adjacency: layer_adj[layer][node] = list of LayerEdge.
    /// Outer Vec length == num layers in the active stackup.
    pub layer_adj: Vec<Vec<Vec<LayerEdge>>>,
    /// Via edges keyed by (node_idx, from_layer): list of (to_layer, padstack_idx, cost).
    pub via_edges: HashMap<(u32, u8), Vec<ViaEdge>>,
}

impl ProductGraph {
    /// Construct an empty product graph sized for `num_layers`.
    pub fn with_num_layers(num_layers: usize) -> Self {
        Self {
            nodes: Vec::new(),
            layer_adj: (0..num_layers).map(|_| Vec::new()).collect(),
            via_edges: HashMap::new(),
        }
    }

    pub fn num_nodes(&self) -> usize {
        self.nodes.len()
    }
    pub fn num_layers(&self) -> usize {
        self.layer_adj.len()
    }
}

/// Build the shared VG node set from the union of all-layer obstacle corners.
/// Includes src and tgt as the first two nodes (indices 0 and 1).
///
/// Corners are perturbed outward by `corner_inflate` (~50 µm) so they don't sit
/// exactly on the obstacle edge.
pub fn build_vg_nodes(
    src: Point,
    tgt: Point,
    obstacles: &LayeredObstacles,
    corner_inflate: f64,
) -> Vec<Point> {
    let mut nodes: Vec<Point> = Vec::with_capacity(256);
    nodes.push(src);
    nodes.push(tgt);

    let mut seen: std::collections::HashSet<(i64, i64)> = std::collections::HashSet::new();
    let q =
        |p: Point| -> (i64, i64) { ((p.x * 1000.0).round() as i64, (p.y * 1000.0).round() as i64) };
    seen.insert(q(src));
    seen.insert(q(tgt));

    // Endpoint escape nodes: radial samples around src and tgt at multiple radii.
    let escape_radii = [0.5_f64, 1.0, 2.0];
    let escape_angles_deg = [0.0_f64, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0];
    for &origin in &[src, tgt] {
        for &r in &escape_radii {
            for &deg in &escape_angles_deg {
                let rad = deg.to_radians();
                let p = Point::new(origin.x + r * rad.cos(), origin.y + r * rad.sin());
                let key = q(p);
                if seen.insert(key) {
                    nodes.push(p);
                }
            }
        }
    }

    // Halton-sequence sample points inside a local bbox around src/tgt.
    // These are stepping stones through dense obstacle clutter where no
    // corner nodes naturally exist between closely-packed pads.
    let sample_padding = 3.0_f64;
    let sx_min = src.x.min(tgt.x) - sample_padding;
    let sy_min = src.y.min(tgt.y) - sample_padding;
    let sx_max = src.x.max(tgt.x) + sample_padding;
    let sy_max = src.y.max(tgt.y) + sample_padding;
    let sw = sx_max - sx_min;
    let sh = sy_max - sy_min;
    const HALTON_SAMPLE_COUNT: usize = 80;
    for i in 1..=HALTON_SAMPLE_COUNT {
        let hx = halton(i, 2);
        let hy = halton(i, 3);
        let p = Point::new(sx_min + hx * sw, sy_min + hy * sh);
        // Drop samples that land inside any obstacle (useless and expensive).
        if point_inside_any_obstacle(p, obstacles) {
            continue;
        }
        let key = q(p);
        if seen.insert(key) {
            nodes.push(p);
        }
    }

    // Octilinear waypoint nodes: L-bend intermediates between src and tgt,
    // plus directional sample nodes from both endpoints. These ensure
    // connectivity is maintained when non-octilinear edges are filtered.

    // L-bend intermediates between src and tgt (horizontal-first and vertical-first).
    for &(bend_x, bend_y) in &[(tgt.x, src.y), (src.x, tgt.y)] {
        let p = Point::new(bend_x, bend_y);
        if !point_inside_any_obstacle(p, obstacles) {
            let key = q(p);
            if seen.insert(key) {
                nodes.push(p);
            }
        }
    }

    // Directional sample nodes along 8 octilinear directions from src, tgt,
    // and between each endpoint and every existing obstacle corner.
    // This creates stepping-stone nodes that are reachable via octilinear edges.
    let octi_dirs: [(f64, f64); 8] = [
        (1.0, 0.0),
        (
            std::f64::consts::FRAC_1_SQRT_2,
            std::f64::consts::FRAC_1_SQRT_2,
        ),
        (0.0, 1.0),
        (
            -std::f64::consts::FRAC_1_SQRT_2,
            std::f64::consts::FRAC_1_SQRT_2,
        ),
        (-1.0, 0.0),
        (
            -std::f64::consts::FRAC_1_SQRT_2,
            -std::f64::consts::FRAC_1_SQRT_2,
        ),
        (0.0, -1.0),
        (
            std::f64::consts::FRAC_1_SQRT_2,
            -std::f64::consts::FRAC_1_SQRT_2,
        ),
    ];
    let octi_step_sizes = [1.0_f64, 2.0, 5.0, 10.0, 20.0];
    for &origin in &[src, tgt] {
        for &(dx, dy) in &octi_dirs {
            for &step in &octi_step_sizes {
                let p = Point::new(origin.x + dx * step, origin.y + dy * step);
                // Stay within the local bbox.
                if p.x < sx_min || p.x > sx_max || p.y < sy_min || p.y > sy_max {
                    continue;
                }
                if point_inside_any_obstacle(p, obstacles) {
                    continue;
                }
                let key = q(p);
                if seen.insert(key) {
                    nodes.push(p);
                }
            }
        }
    }

    // For each obstacle corner (about to be added), add L-bend intermediates
    // from src and tgt. Collect corner candidates first, then add intermediates.
    let mut corner_candidates: Vec<Point> = Vec::new();
    for o in obstacles.all_obstacles().iter() {
        let corners = [
            Point::new(o.x_min - corner_inflate, o.y_min - corner_inflate),
            Point::new(o.x_max + corner_inflate, o.y_min - corner_inflate),
            Point::new(o.x_max + corner_inflate, o.y_max + corner_inflate),
            Point::new(o.x_min - corner_inflate, o.y_max + corner_inflate),
        ];
        for c in corners {
            corner_candidates.push(c);
        }
    }
    // Add L-bend intermediates between endpoints and corner candidates.
    for &origin in &[src, tgt] {
        for &c in &corner_candidates {
            // Horizontal-first: (c.x, origin.y) and vertical-first: (origin.x, c.y).
            for p in [Point::new(c.x, origin.y), Point::new(origin.x, c.y)] {
                if p.x < sx_min || p.x > sx_max || p.y < sy_min || p.y > sy_max {
                    continue;
                }
                if point_inside_any_obstacle(p, obstacles) {
                    continue;
                }
                let key = q(p);
                if seen.insert(key) {
                    nodes.push(p);
                }
            }
        }
    }

    // Obstacle corners (existing logic).
    for o in obstacles.all_obstacles().iter() {
        let corners = [
            Point::new(o.x_min - corner_inflate, o.y_min - corner_inflate),
            Point::new(o.x_max + corner_inflate, o.y_min - corner_inflate),
            Point::new(o.x_max + corner_inflate, o.y_max + corner_inflate),
            Point::new(o.x_min - corner_inflate, o.y_max + corner_inflate),
        ];
        for c in corners {
            let key = q(c);
            if !seen.insert(key) {
                continue;
            }
            // Phase 4: drop corners that fall inside any foreign obstacle.
            // At 0.5mm BGA pitch, corners at ±0.40mm intrude into neighbor pads
            // (neighbor extends 0.15mm from its center → 0.05mm overlap). These
            // are invalid anchors — any edge through them crosses neighbor copper.
            if point_inside_any_obstacle(c, obstacles) {
                continue;
            }
            nodes.push(c);
        }
    }
    nodes
}

/// Halton sequence element at index i with given base.
/// i must be >= 1. Returns value in [0, 1).
fn halton(i: usize, base: usize) -> f64 {
    let mut f = 1.0_f64;
    let mut result = 0.0_f64;
    let mut idx = i;
    while idx > 0 {
        f /= base as f64;
        result += f * ((idx % base) as f64);
        idx /= base;
    }
    result
}

/// Check whether the segment from `a` to `b` is octilinear (within `tolerance_deg`
/// of one of the 8 cardinal/diagonal directions: 0°, 45°, 90°, etc.).
pub fn is_octilinear(a: Point, b: Point, tolerance_deg: f64) -> bool {
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    if dx.abs() < 1e-6 && dy.abs() < 1e-6 {
        return true; // same point
    }
    let angle = dy.atan2(dx).to_degrees();
    // Normalize to [0, 360)
    let angle = ((angle % 360.0) + 360.0) % 360.0;
    for target in [0.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0] {
        let diff = (angle - target).abs();
        let diff = diff.min(360.0 - diff); // wrap-around
        if diff <= tolerance_deg {
            return true;
        }
    }
    false
}

/// True iff point (strictly or on boundary) lies inside any obstacle's AABB.
fn point_inside_any_obstacle(p: Point, obstacles: &LayeredObstacles) -> bool {
    for o in obstacles.all_obstacles().iter() {
        if p.x >= o.x_min && p.x <= o.x_max && p.y >= o.y_min && p.y <= o.y_max {
            return true;
        }
    }
    false
}

/// Octilinear distance (true minimum on a 45° / 90° grid).
fn octilinear_distance(a: Point, b: Point) -> f64 {
    let dx = (a.x - b.x).abs();
    let dy = (a.y - b.y).abs();
    let (lo, hi) = if dx < dy { (dx, dy) } else { (dy, dx) };
    lo * std::f64::consts::SQRT_2 + (hi - lo)
}

/// Build per-layer adjacency: for each pair (i, j), add edge iff segment
/// pos(i)→pos(j) is unblocked by any obstacle on `layer` (excluding own-net).
///
/// Cost = octilinear length × layer_trace_cost[layer]. Bend penalty is added
/// later by A* during expansion.
pub fn build_layer_edges(
    nodes: &[Point],
    obstacles: &LayeredObstacles,
    layer: u8,
    own_net: Option<&str>,
    cost_model: &CostModel,
) -> Vec<Vec<LayerEdge>> {
    let n = nodes.len();
    let mut adj: Vec<Vec<LayerEdge>> = vec![Vec::new(); n];
    let layer_mult = cost_model.layer_trace_cost[layer as usize];
    const OCTI_TOLERANCE_DEG: f64 = 0.5;
    for i in 0..n {
        for j in (i + 1)..n {
            // Only allow edges that follow octilinear directions (0°/45°/90°/135°/…).
            if !is_octilinear(nodes[i], nodes[j], OCTI_TOLERANCE_DEG) {
                continue;
            }
            if obstacles.blocks_segment_on_layer(
                nodes[i].x, nodes[i].y, nodes[j].x, nodes[j].y, layer, own_net,
            ) {
                continue;
            }
            let cost = octilinear_distance(nodes[i], nodes[j]) * layer_mult;
            adj[i].push(LayerEdge { to: j as u32, cost });
            adj[j].push(LayerEdge { to: i as u32, cost });
        }
    }
    adj
}

/// Build via edges: for each node × each padstack × each spanned layer pair,
/// add an edge iff `via_fits_at(node)` succeeds.
///
/// A padstack may physically span more layers than the logical transition
/// needs. Keep those edges as a fallback, but charge an overspan penalty so A*
/// prefers the least invasive blind/buried padstack when one exists. This
/// avoids "escaping" with a through via that unnecessarily collides on an
/// unrelated outer layer.
pub fn build_via_edges(
    nodes: &[Point],
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
    own_net: Option<&str>,
    cost_model: &CostModel,
) -> HashMap<(u32, u8), Vec<ViaEdge>> {
    let mut out: HashMap<(u32, u8), Vec<ViaEdge>> = HashMap::new();

    for (node_idx, p) in nodes.iter().enumerate() {
        let node_idx = node_idx as u32;
        for (ps_idx, padstack) in stackup.padstacks.iter().enumerate() {
            if !obstacles.via_fits_at(p.x, p.y, padstack, own_net) {
                continue;
            }
            let lo = padstack.from_layer.min(padstack.to_layer);
            let hi = padstack.from_layer.max(padstack.to_layer);
            // Clamp padstack span to the stackup's signal-layer range. Padstacks
            // from the default 4-layer preset may reference layer 3 (B.Cu) on
            // boards whose router-side stackup only has 2-3 signal layers; in
            // that case emitting via edges to layer 3 would push A* into a
            // nonexistent layer_adj index.
            let nl = stackup.num_layers as u8;
            if lo >= nl {
                continue;
            }
            let hi = hi.min(nl.saturating_sub(1));
            for from in lo..=hi {
                for to in lo..=hi {
                    if from == to {
                        continue;
                    }
                    let base_cost = cost_model.via_cost[from as usize][to as usize];
                    if !base_cost.is_finite() {
                        continue;
                    }
                    let physical_span = (hi - lo) as f64;
                    let transition_span = from.abs_diff(to) as f64;
                    let overspan_penalty = (physical_span - transition_span).max(0.0);
                    let geometry_tiebreaker = padstack.pad_diameter * 0.01;
                    let cost = base_cost + overspan_penalty + geometry_tiebreaker;
                    out.entry((node_idx, from)).or_default().push(ViaEdge {
                        to_layer: to,
                        padstack_idx: ps_idx as u32,
                        cost,
                    });
                }
            }
        }
    }
    for edges in out.values_mut() {
        edges.sort_by(|a, b| {
            a.cost
                .partial_cmp(&b.cost)
                .unwrap_or(std::cmp::Ordering::Equal)
                .then_with(|| a.to_layer.cmp(&b.to_layer))
                .then_with(|| a.padstack_idx.cmp(&b.padstack_idx))
        });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::obstacles::ViaPadstack;

    #[test]
    fn build_via_edges_suppresses_throughvia_at_fine_pitch_bga_neighbor() {
        // At a BGA pad with a 0.5mm-pitch neighbor that has its own via,
        // a 0.45mm through-via padstack should NOT fit at the BGA pad
        // (clearance violation: 0.225 + 0.115 + 0.15 = 0.49mm needed,
        // 0.5mm available means a tight pass — but with neighbor's
        // own clearance it tips over). The smaller microvia padstacks
        // (BGA microvia 0.23, stacked microvia 0.25) DO fit. So
        // build_via_edges should emit microvia edges and skip the
        // through-via edge for this node.
        //
        // This test fails if via_fits_at is too permissive — i.e., the
        // root cause of HDMID2N getting a 0.45mm F→B via at its BGA pad
        // despite an adjacent HDMID2P microvia.
        use crate::obstacles::Obstacle;
        let stackup = Stackup {
            num_layers: 6,
            layer_names: vec![
                "F.Cu".into(),
                "In1.Cu".into(),
                "In2.Cu".into(),
                "In3.Cu".into(),
                "In4.Cu".into(),
                "B.Cu".into(),
            ],
            padstacks: vec![
                // BGA microvia 0.23
                ViaPadstack {
                    from_layer: 0,
                    to_layer: 1,
                    pad_diameter: 0.23,
                    drill: 0.10,
                    clearance: 0.07,
                },
                // Stacked microvia 0.25 In1→B
                ViaPadstack {
                    from_layer: 1,
                    to_layer: 5,
                    pad_diameter: 0.25,
                    drill: 0.15,
                    clearance: 0.09,
                },
                // Through via 0.45 F→B
                ViaPadstack {
                    from_layer: 0,
                    to_layer: 5,
                    pad_diameter: 0.45,
                    drill: 0.20,
                    clearance: 0.15,
                },
            ],
        };

        // Place HDMID2P microvia pad obstacles on every layer at (-0.5, 0):
        // a 0.23mm pad with 0.07mm clearance.
        let mut obs_list: Vec<Obstacle> = Vec::new();
        for layer in 0..stackup.num_layers as u8 {
            obs_list.push(Obstacle::from_pad(
                -0.5, 0.0, 0.115, 0.115, 0.07, "HDMID2P", layer,
            ));
        }
        let obstacles = LayeredObstacles::with_num_layers(stackup.num_layers, obs_list);
        let cost_model = CostModel::from_stackup(&stackup);

        // HDMID2N's BGA pad at (0, 0).
        let edges = build_via_edges(
            &[Point::new(0.0, 0.0)],
            &obstacles,
            &stackup,
            Some("HDMID2N"),
            &cost_model,
        );

        let f_edges = edges.get(&(0, 0)).expect("F.Cu via edges");

        // Microvia (padstack 0) F→In1 should be present.
        assert!(
            f_edges
                .iter()
                .any(|e| e.padstack_idx == 0 && e.to_layer == 1),
            "BGA microvia F→In1 (small pad) must be available at fine-pitch BGA pad. \
             Edges at (0, F.Cu): {:?}",
            f_edges
        );

        // Through-via (padstack 2) F→B should NOT be present (clearance violation).
        let throughvia_edge = f_edges
            .iter()
            .find(|e| e.padstack_idx == 2 && e.to_layer == 5);
        assert!(
            throughvia_edge.is_none(),
            "Through-via 0.45mm F→B must NOT fit at a 0.5mm-pitch BGA pad with \
             a neighbor microvia at (-0.5, 0). via_fits_at is too permissive. \
             Found edge: {:?}",
            throughvia_edge
        );

        // Stacked microvia (padstack 1) In1→B should be present.
        let in1_edges = edges.get(&(0, 1)).expect("In1.Cu via edges");
        assert!(
            in1_edges
                .iter()
                .any(|e| e.padstack_idx == 1 && e.to_layer == 5),
            "Stacked microvia In1→B (small pad) must be available at fine-pitch BGA pad. \
             Edges at (0, In1.Cu): {:?}",
            in1_edges
        );
    }

    #[test]
    fn via_edges_prefer_narrow_padstack_for_same_transition() {
        let stackup = Stackup {
            num_layers: 3,
            layer_names: vec!["F.Cu".into(), "In1.Cu".into(), "B.Cu".into()],
            padstacks: vec![
                ViaPadstack {
                    from_layer: 0,
                    to_layer: 2,
                    pad_diameter: 0.45,
                    drill: 0.20,
                    clearance: 0.15,
                },
                ViaPadstack {
                    from_layer: 1,
                    to_layer: 2,
                    pad_diameter: 0.40,
                    drill: 0.20,
                    clearance: 0.15,
                },
            ],
        };
        let obstacles = LayeredObstacles::with_num_layers(stackup.num_layers, Vec::new());
        let cost_model = CostModel::from_stackup(&stackup);
        let edges = build_via_edges(
            &[Point::new(0.0, 0.0)],
            &obstacles,
            &stackup,
            Some("N"),
            &cost_model,
        );

        let in1_edges = edges.get(&(0, 1)).expect("In1 via edges");
        let through = in1_edges
            .iter()
            .find(|edge| edge.to_layer == 2 && edge.padstack_idx == 0)
            .expect("through padstack edge");
        let blind = in1_edges
            .iter()
            .find(|edge| edge.to_layer == 2 && edge.padstack_idx == 1)
            .expect("blind padstack edge");

        assert!(
            blind.cost < through.cost,
            "logical In1->B escape should prefer the narrower blind padstack"
        );
    }
}

impl ProductGraph {
    /// Build the full product graph for routing one net from src to tgt.
    pub fn build(
        src: Point,
        tgt: Point,
        obstacles: &LayeredObstacles,
        stackup: &Stackup,
        own_net: Option<&str>,
        cost_model: &CostModel,
        corner_inflate: f64,
    ) -> Self {
        let nodes = build_vg_nodes(src, tgt, obstacles, corner_inflate);
        let num_layers = stackup.num_layers;
        let layer_adj: Vec<Vec<Vec<LayerEdge>>> = (0..num_layers)
            .map(|layer| build_layer_edges(&nodes, obstacles, layer as u8, own_net, cost_model))
            .collect();
        let via_edges = build_via_edges(&nodes, obstacles, stackup, own_net, cost_model);
        ProductGraph {
            nodes,
            layer_adj,
            via_edges,
        }
    }
}
