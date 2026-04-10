//! A* search over the 3D product graph.
//!
//! State packing: node_idx (u29) << 3 | layer (u3). Up to 2^29 nodes per route
//! and up to 8 layers. Stored as u32 for cheap heap entries.

use crate::vg_3d::ProductGraph;
use crate::geometry::{Point, CostModel};
use crate::router::{Route3D, Segment3D, Via};
use std::collections::{BinaryHeap, HashMap};
use std::cmp::Reverse;

const LAYER_BITS: u32 = 3;
const LAYER_MASK: u32 = (1 << LAYER_BITS) - 1;

pub type State = u32;

#[inline]
pub fn pack(node: u32, layer: u8) -> State {
    debug_assert!((layer as u32) < (1 << LAYER_BITS));
    (node << LAYER_BITS) | (layer as u32)
}

#[inline]
pub fn unpack(s: State) -> (u32, u8) {
    (s >> LAYER_BITS, (s & LAYER_MASK) as u8)
}

#[inline]
pub fn state_node(s: State) -> u32 { s >> LAYER_BITS }

#[inline]
pub fn state_layer(s: State) -> u8 { (s & LAYER_MASK) as u8 }

/// Octilinear distance (true minimum on a 45° / 90° grid).
pub fn octilinear_distance(a: Point, b: Point) -> f64 {
    let dx = (a.x - b.x).abs();
    let dy = (a.y - b.y).abs();
    let (lo, hi) = if dx < dy { (dx, dy) } else { (dy, dx) };
    lo * std::f64::consts::SQRT_2 + (hi - lo)
}

/// Admissible heuristic for A* over ProductGraph.
/// h(state) = octilinear_distance × min layer multiplier + min via cost to goal layer.
pub fn heuristic(
    state: State,
    goal_node: u32,
    goal_layer: u8,
    nodes: &[Point],
    cost_model: &CostModel,
) -> f64 {
    let (node, layer) = unpack(state);
    let geo = octilinear_distance(nodes[node as usize], nodes[goal_node as usize]);
    let min_layer_mult = cost_model.layer_trace_cost
        .iter()
        .cloned()
        .fold(f64::INFINITY, f64::min);
    let layer_diff_cost = if layer != goal_layer {
        cost_model.via_cost[layer as usize][goal_layer as usize]
    } else {
        0.0
    };
    geo * min_layer_mult + layer_diff_cost
}

#[derive(Debug, Clone)]
pub struct Path {
    pub states: Vec<State>,
    pub g_cost: f64,
}

#[derive(Eq, PartialEq)]
struct HeapEntry {
    f: u64, // f-value scaled by 1000 for Ord
    state: State,
}

impl Ord for HeapEntry {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.f.cmp(&other.f)
    }
}

impl PartialOrd for HeapEntry {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

#[inline]
fn scale_cost(c: f64) -> u64 {
    (c * 1000.0).round() as u64
}

pub fn search(
    graph: &ProductGraph,
    start_node: u32,
    start_layer: u8,
    goal_node: u32,
    goal_layer: u8,
    cost_model: &CostModel,
    congestion: Option<&crate::congestion::Congestion>,
    p_fac: f64,
) -> Option<Path> {
    let start = pack(start_node, start_layer);
    let goal = pack(goal_node, goal_layer);
    if start == goal {
        return Some(Path { states: vec![start], g_cost: 0.0 });
    }

    let mut g_score: HashMap<State, f64> = HashMap::new();
    let mut came_from: HashMap<State, State> = HashMap::new();
    let mut prev_dir: HashMap<State, Option<(i8, i8)>> = HashMap::new();
    let mut open: BinaryHeap<Reverse<HeapEntry>> = BinaryHeap::new();

    g_score.insert(start, 0.0);
    prev_dir.insert(start, None);
    let h_start = heuristic(start, goal_node, goal_layer, &graph.nodes, cost_model);
    open.push(Reverse(HeapEntry { f: scale_cost(h_start), state: start }));

    while let Some(Reverse(HeapEntry { f: _, state: cur })) = open.pop() {
        if cur == goal {
            return Some(reconstruct_path(cur, &came_from, &g_score));
        }
        let cur_g = *g_score.get(&cur).unwrap_or(&f64::INFINITY);
        let cur_dir = *prev_dir.get(&cur).unwrap_or(&None);
        let (cur_node, cur_layer) = unpack(cur);
        let cur_pos = graph.nodes[cur_node as usize];

        // On-layer edges
        for edge in &graph.layer_adj[cur_layer as usize][cur_node as usize] {
            let nb_pos = graph.nodes[edge.to as usize];
            let new_dir = direction_octant(cur_pos, nb_pos);
            let bend = bend_penalty(cur_dir, new_dir, cost_model);

            // Pathfinder-style congestion soft penalty.
            let soft = if let Some(cong) = congestion {
                let mid_x = (cur_pos.x + nb_pos.x) * 0.5;
                let mid_y = (cur_pos.y + nb_pos.y) * 0.5;
                let edge_len = ((nb_pos.x - cur_pos.x).powi(2)
                    + (nb_pos.y - cur_pos.y).powi(2))
                .sqrt();
                cong.cost_at(mid_x, mid_y, cur_layer, p_fac) * edge_len
            } else {
                0.0
            };

            let nb_state = pack(edge.to, cur_layer);
            let tentative = cur_g + edge.cost + bend + soft;
            if tentative < *g_score.get(&nb_state).unwrap_or(&f64::INFINITY) {
                g_score.insert(nb_state, tentative);
                came_from.insert(nb_state, cur);
                prev_dir.insert(nb_state, Some(new_dir));
                let h = heuristic(nb_state, goal_node, goal_layer, &graph.nodes, cost_model);
                open.push(Reverse(HeapEntry { f: scale_cost(tentative + h), state: nb_state }));
            }
        }

        // Via edges (no bend penalty across layer change; direction unchanged).
        // Pathfinder-style congestion penalty is applied to via placement as
        // well: the soft cost sums per-cell history + overuse across every
        // layer the via spans, so a via landing on a cell already occupied
        // by a foreign track sees a higher cost after a rip-up pass.
        if let Some(via_edges) = graph.via_edges.get(&(cur_node, cur_layer)) {
            let via_soft = if let Some(cong) = congestion {
                cong.via_cost_at(cur_pos.x, cur_pos.y, p_fac)
            } else {
                0.0
            };
            for ve in via_edges {
                let nb_state = pack(cur_node, ve.to_layer);
                let tentative = cur_g + ve.cost + via_soft;
                if tentative < *g_score.get(&nb_state).unwrap_or(&f64::INFINITY) {
                    g_score.insert(nb_state, tentative);
                    came_from.insert(nb_state, cur);
                    prev_dir.insert(nb_state, cur_dir);
                    let h = heuristic(nb_state, goal_node, goal_layer, &graph.nodes, cost_model);
                    open.push(Reverse(HeapEntry { f: scale_cost(tentative + h), state: nb_state }));
                }
            }
        }
    }

    None
}

fn reconstruct_path(
    goal: State,
    came_from: &HashMap<State, State>,
    g_score: &HashMap<State, f64>,
) -> Path {
    let mut states = vec![goal];
    let mut cur = goal;
    while let Some(&prev) = came_from.get(&cur) {
        states.push(prev);
        cur = prev;
    }
    states.reverse();
    let g_cost = *g_score.get(&goal).unwrap_or(&0.0);
    Path { states, g_cost }
}

fn direction_octant(a: Point, b: Point) -> (i8, i8) {
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let sx = if dx.abs() < 1e-9 { 0 } else if dx > 0.0 { 1 } else { -1 };
    let sy = if dy.abs() < 1e-9 { 0 } else if dy > 0.0 { 1 } else { -1 };
    (sx, sy)
}

fn bend_penalty(prev: Option<(i8, i8)>, new: (i8, i8), cost_model: &CostModel) -> f64 {
    let Some(prev) = prev else { return 0.0 };
    if prev == new { return 0.0; }
    let dot = (prev.0 * new.0 + prev.1 * new.1) as f64;
    let mag_prev = ((prev.0.pow(2) + prev.1.pow(2)) as f64).sqrt();
    let mag_new = ((new.0.pow(2) + new.1.pow(2)) as f64).sqrt();
    if mag_prev < 1e-9 || mag_new < 1e-9 { return 0.0; }
    let cos = dot / (mag_prev * mag_new);
    if cos > 0.7 {
        cost_model.bend_cost_45
    } else if cos > -0.1 {
        cost_model.bend_cost_90
    } else {
        cost_model.bend_cost_90 * 2.0
    }
}

/// Convert an A* path into segments + vias.
pub fn path_to_route(
    path: &Path,
    graph: &ProductGraph,
    net_name: &str,
    width: f64,
) -> (Route3D, Vec<Via>) {
    let mut segments: Vec<Segment3D> = Vec::new();
    let mut vias: Vec<Via> = Vec::new();
    for w in path.states.windows(2) {
        let (n0, l0) = unpack(w[0]);
        let (n1, l1) = unpack(w[1]);
        if l0 == l1 {
            let p0 = graph.nodes[n0 as usize];
            let p1 = graph.nodes[n1 as usize];
            segments.push(Segment3D { a: (p0.x, p0.y), b: (p1.x, p1.y), layer: l0 });
        } else {
            debug_assert_eq!(n0, n1, "via edge must keep node fixed");
            let p = graph.nodes[n0 as usize];
            vias.push(Via {
                net_name: net_name.to_string(),
                x: p.x, y: p.y,
                from_layer: l0,
                to_layer: l1,
                padstack_idx: 0,
            });
        }
    }
    let route = Route3D {
        net_name: net_name.to_string(),
        segments,
        width,
    };
    (route, vias)
}

/// Compute the coupling reward for a candidate path against an already-routed
/// reference route (e.g., the P trace of a diff pair).
pub fn coupling_reservoir(
    path: &Path,
    graph: &ProductGraph,
    p_route: &Route3D,
    gap: f64,
    cost_model: &CostModel,
) -> f64 {
    let proximity = 2.0 * gap;
    let mut reservoir = 0.0;
    for w in path.states.windows(2) {
        let (n0, l0) = unpack(w[0]);
        let (n1, l1) = unpack(w[1]);
        if l0 != l1 { continue; }
        let a = graph.nodes[n0 as usize];
        let b = graph.nodes[n1 as usize];
        let seg_len = ((b.x - a.x).powi(2) + (b.y - a.y).powi(2)).sqrt();
        let midx = (a.x + b.x) * 0.5;
        let midy = (a.y + b.y) * 0.5;
        for ps in &p_route.segments {
            if ps.layer != l0 { continue; }
            if point_to_segment_distance(midx, midy, ps.a, ps.b) <= proximity {
                reservoir += seg_len * 0.5 * cost_model.layer_trace_cost[l0 as usize];
                break;
            }
        }
    }
    reservoir
}

fn point_to_segment_distance(px: f64, py: f64, a: (f64, f64), b: (f64, f64)) -> f64 {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let len_sq = dx * dx + dy * dy;
    if len_sq < 1e-12 {
        return ((px - a.0).powi(2) + (py - a.1).powi(2)).sqrt();
    }
    let t = ((px - a.0) * dx + (py - a.1) * dy) / len_sq;
    let t_clamped = t.max(0.0).min(1.0);
    let nx = a.0 + t_clamped * dx;
    let ny = a.1 + t_clamped * dy;
    ((px - nx).powi(2) + (py - ny).powi(2)).sqrt()
}
