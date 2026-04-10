//! 3D product-graph construction for the new router.
//!
//! State = (node_idx, layer). Vertices = N × L. Edges:
//! - On-layer: (i, ℓ) ↔ (j, ℓ) iff segment unblocked on layer ℓ
//! - Via:      (i, ℓ₁) ↔ (i, ℓ₂) iff a padstack fits at pos(i)
//!
//! VG nodes = union of obstacle corners across all layers + src + tgt.
//! This guarantees a via can land on any node (FreeRouting trick).

use crate::geometry::{Point, CostModel, Stackup};
use crate::obstacles::{LayeredObstacles, NUM_LAYERS};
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
    pub layer_adj: [Vec<Vec<LayerEdge>>; NUM_LAYERS],
    /// Via edges keyed by (node_idx, from_layer): list of (to_layer, padstack_idx, cost).
    pub via_edges: HashMap<(u32, u8), Vec<ViaEdge>>,
}

impl ProductGraph {
    pub fn num_nodes(&self) -> usize { self.nodes.len() }
    pub fn num_layers(&self) -> usize { NUM_LAYERS }
}

/// Build the shared VG node set from the union of all-layer obstacle corners.
/// Includes src and tgt as the first two nodes (indices 0 and 1).
///
/// Corners are perturbed outward by `corner_inflate` (~50 µm) so they don't sit
/// exactly on the obstacle edge.
pub fn build_vg_nodes(
    src: Point, tgt: Point,
    obstacles: &LayeredObstacles,
    corner_inflate: f64,
) -> Vec<Point> {
    let mut nodes: Vec<Point> = Vec::with_capacity(256);
    nodes.push(src);
    nodes.push(tgt);

    let mut seen: std::collections::HashSet<(i64, i64)> = std::collections::HashSet::new();
    let q = |p: Point| -> (i64, i64) {
        ((p.x * 1000.0).round() as i64, (p.y * 1000.0).round() as i64)
    };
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
            if !seen.insert(key) { continue; }
            // Phase 4: drop corners that fall inside any foreign obstacle.
            // At 0.5mm BGA pitch, corners at ±0.40mm intrude into neighbor pads
            // (neighbor extends 0.15mm from its center → 0.05mm overlap). These
            // are invalid anchors — any edge through them crosses neighbor copper.
            if point_inside_any_obstacle(c, obstacles) { continue; }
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
    for i in 0..n {
        for j in (i + 1)..n {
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
/// add an edge iff `via_fits_at(node)` succeeds. Cost = `cost_model.via_cost[from][to]`.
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
            for from in lo..=hi {
                for to in lo..=hi {
                    if from == to { continue; }
                    let cost = cost_model.via_cost[from as usize][to as usize];
                    if !cost.is_finite() { continue; }
                    out.entry((node_idx, from)).or_default().push(ViaEdge {
                        to_layer: to,
                        padstack_idx: ps_idx as u32,
                        cost,
                    });
                }
            }
        }
    }
    out
}

impl ProductGraph {
    /// Build the full product graph for routing one net from src to tgt.
    pub fn build(
        src: Point, tgt: Point,
        obstacles: &LayeredObstacles,
        stackup: &Stackup,
        own_net: Option<&str>,
        cost_model: &CostModel,
        corner_inflate: f64,
    ) -> Self {
        let nodes = build_vg_nodes(src, tgt, obstacles, corner_inflate);
        let layer_adj: [Vec<Vec<LayerEdge>>; NUM_LAYERS] = std::array::from_fn(|layer| {
            build_layer_edges(&nodes, obstacles, layer as u8, own_net, cost_model)
        });
        let via_edges = build_via_edges(&nodes, obstacles, stackup, own_net, cost_model);
        ProductGraph { nodes, layer_adj, via_edges }
    }
}
