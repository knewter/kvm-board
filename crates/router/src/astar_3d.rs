//! A* search over the 3D product graph.
//!
//! State packing: node_idx (u29) << 3 | layer (u3). Up to 2^29 nodes per route
//! and up to 8 layers. Stored as u32 for cheap heap entries.

use crate::geometry::{CostModel, Point};
use crate::router::{Route3D, Segment3D, Via};
use crate::vg_3d::ProductGraph;
use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};

const LAYER_BITS: u32 = 3;
const LAYER_MASK: u32 = (1 << LAYER_BITS) - 1;

/// One blocker observed at the failure-frontier of a failed A* search.
/// Aggregated across the top FRONTIER_TOP_K open-set states.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FrontierBlocker {
    /// Net that owns the blocking obstacle. None for unowned (board edge,
    /// fixed pad with no net assignment).
    pub blocker_net: Option<String>,
    /// (x, y, layer) of the rejected neighbor edge midpoint.
    pub location: (f64, f64, u8),
    /// How many top-K frontier states hit this blocker.
    pub count: usize,
}

/// Number of top-f-score frontier states examined when extracting
/// frontier blockers on A* failure.
pub const FRONTIER_TOP_K: usize = 8;

/// Maximum number of FrontierBlocker entries returned per failed A*.
pub const FRONTIER_REPORT_LIMIT: usize = 6;

/// Extract frontier blocker aggregations from a finished-but-failed
/// A* search's open set. The caller passes the unfinished open set
/// (already sorted by f_score, lowest first), the routing net's name
/// (to skip self-blockers), and a closure that, given a frontier
/// state, returns an iterable of `(blocker_net, (x, y, layer))` for
/// each rejected outgoing neighbor. `blocker_net = None` means the
/// blocker is unowned (board edge / fixed pad with no net).
pub fn extract_frontier_blockers<F, S, NeighborIter>(
    frontier: &[S],
    own_net: Option<&str>,
    neighbors_of: F,
) -> Vec<FrontierBlocker>
where
    F: Fn(&S) -> NeighborIter,
    NeighborIter: IntoIterator<Item = (Option<String>, (f64, f64, u8))>,
{
    use std::collections::BTreeMap;
    let mut counts: BTreeMap<(Option<String>, i64, i64, u8), usize> = BTreeMap::new();
    for state in frontier.iter().take(FRONTIER_TOP_K) {
        for (blocker_net, (x, y, layer)) in neighbors_of(state) {
            // Skip if the blocker is the own net (we don't block ourselves).
            if let Some(own) = own_net {
                if blocker_net.as_deref() == Some(own) {
                    continue;
                }
            }
            // Quantize location to 0.001mm for stable aggregation.
            let qx = (x * 1000.0).round() as i64;
            let qy = (y * 1000.0).round() as i64;
            *counts.entry((blocker_net, qx, qy, layer)).or_insert(0) += 1;
        }
    }
    let mut out: Vec<FrontierBlocker> = counts
        .into_iter()
        .map(|((blocker_net, qx, qy, layer), count)| FrontierBlocker {
            blocker_net,
            location: ((qx as f64) / 1000.0, (qy as f64) / 1000.0, layer),
            count,
        })
        .collect();
    out.sort_by(|a, b| b.count.cmp(&a.count));
    out.truncate(FRONTIER_REPORT_LIMIT);
    out
}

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
pub fn state_node(s: State) -> u32 {
    s >> LAYER_BITS
}

#[inline]
pub fn state_layer(s: State) -> u8 {
    (s & LAYER_MASK) as u8
}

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
    let min_layer_mult = cost_model
        .layer_trace_cost
        .iter()
        .cloned()
        .fold(f64::INFINITY, f64::min);
    let layer_diff_cost = min_layer_transition_cost(layer, goal_layer, cost_model);
    geo * min_layer_mult + layer_diff_cost
}

fn min_layer_transition_cost(from: u8, to: u8, cost_model: &CostModel) -> f64 {
    if from == to {
        return 0.0;
    }
    let n = cost_model.via_cost.len();
    let from = from as usize;
    let to = to as usize;
    if from >= n || to >= n {
        return 0.0;
    }

    let mut dist = vec![f64::INFINITY; n];
    let mut used = vec![false; n];
    dist[from] = 0.0;
    for _ in 0..n {
        let Some(cur) = (0..n)
            .filter(|&i| !used[i])
            .min_by(|&a, &b| dist[a].total_cmp(&dist[b]))
        else {
            break;
        };
        if !dist[cur].is_finite() {
            break;
        }
        if cur == to {
            return dist[cur];
        }
        used[cur] = true;
        for (next, edge_cost) in cost_model.via_cost[cur].iter().enumerate() {
            if !edge_cost.is_finite() || used[next] {
                continue;
            }
            let candidate = dist[cur] + edge_cost;
            if candidate < dist[next] {
                dist[next] = candidate;
            }
        }
    }
    dist[to].min(0.0)
}

#[derive(Debug, Clone)]
pub struct Path {
    pub states: Vec<State>,
    /// Per-transition via padstack. `via_padstacks[i]` describes the edge from
    /// `states[i]` to `states[i + 1]`; `None` means an on-layer trace edge.
    pub via_padstacks: Vec<Option<u32>>,
    pub g_cost: f64,
}

#[derive(Eq, PartialEq)]
struct HeapEntry {
    f: u64, // f-value scaled by 1000 for Ord
    h: u64, // heuristic scaled by 1000; lower means closer to the target
    state: State,
}

impl Ord for HeapEntry {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.f
            .cmp(&other.f)
            .then_with(|| self.h.cmp(&other.h))
            .then_with(|| self.state.cmp(&other.state))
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
    search_biased(
        graph,
        start_node,
        start_layer,
        goal_node,
        goal_layer,
        cost_model,
        congestion,
        p_fac,
        None,
    )
}

#[derive(Debug, Clone, Copy)]
pub struct ReferenceBias<'a> {
    pub route: &'a Route3D,
    pub gap: f64,
    pub strength: f64,
}

/// Per-edge query passed to a `LegalityPredicate`. Trace edges describe an
/// on-layer segment; via edges describe a layer transition at a fixed XY.
/// Coupled diff-pair routing uses this hook to reject any P-edge whose
/// corresponding N twin would collide with the obstacle set.
#[derive(Debug, Clone, Copy)]
pub enum EdgeQuery {
    Trace {
        ax: f64,
        ay: f64,
        bx: f64,
        by: f64,
        layer: u8,
    },
    Via {
        x: f64,
        y: f64,
        padstack_idx: u32,
    },
}

/// Optional callable that returns `true` when an A* edge is legal under
/// caller-defined constraints (e.g., twin-legality for diff-pair routing).
/// Edges that fail the predicate are skipped during edge relaxation.
pub type LegalityPredicate<'a> = &'a dyn Fn(&EdgeQuery) -> bool;

pub fn search_biased(
    graph: &ProductGraph,
    start_node: u32,
    start_layer: u8,
    goal_node: u32,
    goal_layer: u8,
    cost_model: &CostModel,
    congestion: Option<&crate::congestion::Congestion>,
    p_fac: f64,
    reference: Option<ReferenceBias<'_>>,
) -> Option<Path> {
    search_with_legality(
        graph,
        start_node,
        start_layer,
        goal_node,
        goal_layer,
        cost_model,
        congestion,
        p_fac,
        reference,
        None,
    )
}

/// Legality-predicate-aware variant of `search_biased`. Identical to
/// `search_biased` except that each on-layer edge and via edge is filtered
/// through `legality` before relaxation. `legality = None` is exactly
/// equivalent to `search_biased`.
#[allow(clippy::too_many_arguments)]
pub fn search_with_legality(
    graph: &ProductGraph,
    start_node: u32,
    start_layer: u8,
    goal_node: u32,
    goal_layer: u8,
    cost_model: &CostModel,
    congestion: Option<&crate::congestion::Congestion>,
    p_fac: f64,
    reference: Option<ReferenceBias<'_>>,
    legality: Option<LegalityPredicate<'_>>,
) -> Option<Path> {
    let start = pack(start_node, start_layer);
    let goal = pack(goal_node, goal_layer);
    if start == goal {
        return Some(Path {
            states: vec![start],
            via_padstacks: Vec::new(),
            g_cost: 0.0,
        });
    }

    let mut g_score: HashMap<State, f64> = HashMap::new();
    let mut came_from: HashMap<State, (State, Option<u32>)> = HashMap::new();
    let mut prev_dir: HashMap<State, Option<(i8, i8)>> = HashMap::new();
    let mut open: BinaryHeap<Reverse<HeapEntry>> = BinaryHeap::new();

    g_score.insert(start, 0.0);
    prev_dir.insert(start, None);
    let h_start = heuristic(start, goal_node, goal_layer, &graph.nodes, cost_model);
    open.push(Reverse(HeapEntry {
        f: scale_cost(h_start),
        h: scale_cost(h_start),
        state: start,
    }));

    while let Some(Reverse(HeapEntry { state: cur, .. })) = open.pop() {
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

            // Twin-legality gate (coupled diff-pair routing). Trace edges
            // whose corresponding twin segment would collide are pruned
            // before any relaxation work.
            if let Some(pred) = legality {
                let q = EdgeQuery::Trace {
                    ax: cur_pos.x,
                    ay: cur_pos.y,
                    bx: nb_pos.x,
                    by: nb_pos.y,
                    layer: cur_layer,
                };
                if !pred(&q) {
                    continue;
                }
            }

            let new_dir = direction_octant(cur_pos, nb_pos);
            let bend = bend_penalty(cur_dir, new_dir, cost_model);

            // Pathfinder-style congestion soft penalty.
            let soft = if let Some(cong) = congestion {
                let mid_x = (cur_pos.x + nb_pos.x) * 0.5;
                let mid_y = (cur_pos.y + nb_pos.y) * 0.5;
                let edge_len =
                    ((nb_pos.x - cur_pos.x).powi(2) + (nb_pos.y - cur_pos.y).powi(2)).sqrt();
                cong.cost_at(mid_x, mid_y, cur_layer, p_fac) * edge_len
            } else {
                0.0
            };

            let nb_state = pack(edge.to, cur_layer);
            let base_edge_cost = edge.cost + bend + soft;
            let reward = reference
                .as_ref()
                .map(|bias| reference_edge_reward(cur_pos, nb_pos, cur_layer, bias, cost_model))
                .unwrap_or(0.0);
            let tentative = cur_g + (base_edge_cost - reward).max(edge.cost * 0.2);
            if tentative < *g_score.get(&nb_state).unwrap_or(&f64::INFINITY) {
                g_score.insert(nb_state, tentative);
                came_from.insert(nb_state, (cur, None));
                prev_dir.insert(nb_state, Some(new_dir));
                let h = heuristic(nb_state, goal_node, goal_layer, &graph.nodes, cost_model);
                open.push(Reverse(HeapEntry {
                    f: scale_cost(tentative + h),
                    h: scale_cost(h),
                    state: nb_state,
                }));
            }
        }

        // Via edges (no bend penalty across layer change; direction unchanged)
        if let Some(via_edges) = graph.via_edges.get(&(cur_node, cur_layer)) {
            for ve in via_edges {
                // Twin-legality gate for via transitions. The coupled
                // router's predicate checks that the offset twin via fits
                // at the same padstack on the perpendicular twin position.
                if let Some(pred) = legality {
                    let q = EdgeQuery::Via {
                        x: cur_pos.x,
                        y: cur_pos.y,
                        padstack_idx: ve.padstack_idx,
                    };
                    if !pred(&q) {
                        continue;
                    }
                }

                let nb_state = pack(cur_node, ve.to_layer);
                let tentative = cur_g + ve.cost;
                if tentative < *g_score.get(&nb_state).unwrap_or(&f64::INFINITY) {
                    g_score.insert(nb_state, tentative);
                    came_from.insert(nb_state, (cur, Some(ve.padstack_idx)));
                    prev_dir.insert(nb_state, cur_dir);
                    let h = heuristic(nb_state, goal_node, goal_layer, &graph.nodes, cost_model);
                    open.push(Reverse(HeapEntry {
                        f: scale_cost(tentative + h),
                        h: scale_cost(h),
                        state: nb_state,
                    }));
                }
            }
        }
    }

    None
}

fn reference_edge_reward(
    a: Point,
    b: Point,
    layer: u8,
    bias: &ReferenceBias<'_>,
    cost_model: &CostModel,
) -> f64 {
    let gap = bias.gap.max(0.05);
    let window = (gap * 3.0).max(gap + 0.35);
    let midx = (a.x + b.x) * 0.5;
    let midy = (a.y + b.y) * 0.5;
    let len = ((b.x - a.x).powi(2) + (b.y - a.y).powi(2)).sqrt();
    if len < 1e-9 {
        return 0.0;
    }

    let mut best_shape = 0.0_f64;
    for ref_seg in &bias.route.segments {
        if ref_seg.layer != layer {
            continue;
        }
        let dist = point_to_segment_distance(midx, midy, ref_seg.a, ref_seg.b);
        if dist > window {
            continue;
        }
        // Peak near the requested pair gap, tapering both toward overlap
        // and far-away unrelated parallel tracks.
        let shape = (1.0 - ((dist - gap).abs() / window)).clamp(0.0, 1.0);
        best_shape = best_shape.max(shape);
    }

    if best_shape <= 0.0 {
        return 0.0;
    }
    let layer_cost = cost_model
        .layer_trace_cost
        .get(layer as usize)
        .copied()
        .unwrap_or(1.0);
    len * layer_cost * bias.strength.clamp(0.0, 0.8) * best_shape
}

fn reconstruct_path(
    goal: State,
    came_from: &HashMap<State, (State, Option<u32>)>,
    g_score: &HashMap<State, f64>,
) -> Path {
    let mut states = vec![goal];
    let mut via_padstacks_rev = Vec::new();
    let mut cur = goal;
    while let Some(&(prev, via_padstack)) = came_from.get(&cur) {
        states.push(prev);
        via_padstacks_rev.push(via_padstack);
        cur = prev;
    }
    states.reverse();
    via_padstacks_rev.reverse();
    let g_cost = *g_score.get(&goal).unwrap_or(&0.0);
    Path {
        states,
        via_padstacks: via_padstacks_rev,
        g_cost,
    }
}

fn direction_octant(a: Point, b: Point) -> (i8, i8) {
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let sx = if dx.abs() < 1e-9 {
        0
    } else if dx > 0.0 {
        1
    } else {
        -1
    };
    let sy = if dy.abs() < 1e-9 {
        0
    } else if dy > 0.0 {
        1
    } else {
        -1
    };
    (sx, sy)
}

fn bend_penalty(prev: Option<(i8, i8)>, new: (i8, i8), cost_model: &CostModel) -> f64 {
    let Some(prev) = prev else { return 0.0 };
    if prev == new {
        return 0.0;
    }
    let dot = (prev.0 * new.0 + prev.1 * new.1) as f64;
    let mag_prev = ((prev.0.pow(2) + prev.1.pow(2)) as f64).sqrt();
    let mag_new = ((new.0.pow(2) + new.1.pow(2)) as f64).sqrt();
    if mag_prev < 1e-9 || mag_new < 1e-9 {
        return 0.0;
    }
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
    for (edge_idx, w) in path.states.windows(2).enumerate() {
        let (n0, l0) = unpack(w[0]);
        let (n1, l1) = unpack(w[1]);
        if l0 == l1 {
            let p0 = graph.nodes[n0 as usize];
            let p1 = graph.nodes[n1 as usize];
            segments.push(Segment3D {
                a: (p0.x, p0.y),
                b: (p1.x, p1.y),
                layer: l0,
            });
        } else {
            debug_assert_eq!(n0, n1, "via edge must keep node fixed");
            let p = graph.nodes[n0 as usize];
            vias.push(Via {
                net_name: net_name.to_string(),
                x: p.x,
                y: p.y,
                from_layer: l0,
                to_layer: l1,
                padstack_idx: path
                    .via_padstacks
                    .get(edge_idx)
                    .copied()
                    .flatten()
                    .unwrap_or(0),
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
        if l0 != l1 {
            continue;
        }
        let a = graph.nodes[n0 as usize];
        let b = graph.nodes[n1 as usize];
        let seg_len = ((b.x - a.x).powi(2) + (b.y - a.y).powi(2)).sqrt();
        let midx = (a.x + b.x) * 0.5;
        let midy = (a.y + b.y) * 0.5;
        for ps in &p_route.segments {
            if ps.layer != l0 {
                continue;
            }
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vg_3d::{LayerEdge, ViaEdge};

    #[test]
    fn biased_search_prefers_reference_corridor_when_costs_tie() {
        let mut graph = ProductGraph::with_num_layers(1);
        graph.nodes = vec![
            Point::new(0.0, 0.0),
            Point::new(2.0, 0.0),
            Point::new(1.0, 0.25),
            Point::new(1.0, 1.5),
        ];
        graph.layer_adj[0] = vec![
            vec![
                LayerEdge { to: 2, cost: 1.0 },
                LayerEdge { to: 3, cost: 1.0 },
            ],
            vec![],
            vec![LayerEdge { to: 1, cost: 1.0 }],
            vec![LayerEdge { to: 1, cost: 1.0 }],
        ];
        let cost_model = CostModel {
            layer_trace_cost: vec![1.0],
            via_cost: vec![vec![0.0]],
            bga_via_discount: 1.0,
            power_via_discount: 1.0,
            bend_cost_45: 0.0,
            bend_cost_90: 0.0,
            negotiation_multiplier: 1.0,
        };
        let reference = Route3D {
            net_name: "P".to_string(),
            segments: vec![Segment3D {
                a: (0.0, 0.5),
                b: (2.0, 0.5),
                layer: 0,
            }],
            width: 0.1,
        };

        let path = search_biased(
            &graph,
            0,
            0,
            1,
            0,
            &cost_model,
            None,
            0.0,
            Some(ReferenceBias {
                route: &reference,
                gap: 0.25,
                strength: 0.5,
            }),
        )
        .expect("biased search should find a path");

        assert_eq!(state_node(path.states[1]), 2);
    }

    #[test]
    fn path_to_route_preserves_selected_via_padstack() {
        let mut graph = ProductGraph::with_num_layers(3);
        graph.nodes = vec![Point::new(0.0, 0.0), Point::new(1.0, 0.0)];
        graph.layer_adj = vec![
            vec![vec![], vec![]],
            vec![vec![], vec![]],
            vec![vec![LayerEdge { to: 1, cost: 1.0 }], vec![]],
        ];
        graph.via_edges.insert(
            (0, 0),
            vec![ViaEdge {
                to_layer: 2,
                padstack_idx: 1,
                cost: 1.0,
            }],
        );
        let cost_model = CostModel {
            layer_trace_cost: vec![10.0, 10.0, 1.0],
            via_cost: vec![
                vec![0.0, 5.0, 1.0],
                vec![5.0, 0.0, 5.0],
                vec![1.0, 5.0, 0.0],
            ],
            bga_via_discount: 1.0,
            power_via_discount: 1.0,
            bend_cost_45: 0.0,
            bend_cost_90: 0.0,
            negotiation_multiplier: 1.0,
        };

        let path = search(&graph, 0, 0, 1, 2, &cost_model, None, 0.0)
            .expect("via path should route on layer 2");
        let (_route, vias) = path_to_route(&path, &graph, "N", 0.1);

        assert_eq!(vias.len(), 1);
        assert_eq!(vias[0].padstack_idx, 1);
    }

    #[test]
    fn astar_prefers_stacked_microvias_over_through_via_for_full_layer_span() {
        // At a single-XY node that needs to traverse F.Cu → B.Cu (5 layer
        // span), the router should prefer a stacked microvia path
        // (F→In1 small + In1→B small) over a direct through-via with a
        // big pad. This is the kvm-board fix that lets fine-pitch BGA
        // pad columns route to bottom layer without 0.45mm pads
        // blocking neighbors at 0.5mm pitch.
        //
        // Setup mirrors the kvm-board stackup:
        //   layer 0  F.Cu (signal)
        //   layer 1  In1.Cu (signal, shared by both microvias)
        //   layer 2  In2.Cu plane (skipped — no signal traffic)
        //   layer 3  In3.Cu plane
        //   layer 4  In4.Cu plane
        //   layer 5  B.Cu (signal)
        //
        // Padstacks:
        //   - 0: BGA microvia      F→In1, pad=0.23  (small, fine-pitch friendly)
        //   - 1: Stacked microvia  In1→B, pad=0.25  (small, fine-pitch friendly)
        //   - 2: Through via        F→B, pad=0.45  (big, blocks fine-pitch neighbors)
        //
        // Cost model uses the production quadratic `1.5 * span²` cost so
        // a single F→B via costs 37.5 and a stacked F→In1 + In1→B path
        // costs 1.5 + 24 = 25.5 — stacked is strictly cheaper.
        let mut graph = ProductGraph::with_num_layers(6);
        graph.nodes = vec![Point::new(0.0, 0.0)];

        // No on-layer trace edges needed — single-node single-XY case.
        for layer_adj in &mut graph.layer_adj {
            layer_adj.push(Vec::new());
        }

        // Padstack 0: BGA microvia F.Cu → In1.Cu, span 1, cost 1.5
        // Padstack 1: Stacked microvia In1.Cu → B.Cu, span 4, cost 24.0
        // Padstack 2: Through via F.Cu → B.Cu, span 5, cost 37.5
        graph.via_edges.insert(
            (0, 0),
            vec![
                // BGA microvia F→In1
                ViaEdge {
                    to_layer: 1,
                    padstack_idx: 0,
                    cost: 1.5,
                },
                // Through via F→B (direct path, expensive)
                ViaEdge {
                    to_layer: 5,
                    padstack_idx: 2,
                    cost: 37.5,
                },
            ],
        );
        graph.via_edges.insert(
            (0, 1),
            vec![
                // Stacked microvia In1→B
                ViaEdge {
                    to_layer: 5,
                    padstack_idx: 1,
                    cost: 24.0,
                },
            ],
        );

        let cost_model = CostModel {
            layer_trace_cost: vec![1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
            via_cost: {
                let mut m = vec![vec![0.0; 6]; 6];
                for i in 0..6 {
                    for j in 0..6 {
                        if i != j {
                            let span = (i as f64 - j as f64).abs();
                            m[i][j] = (1.5 * span * span).max(1.5);
                        }
                    }
                }
                m
            },
            bga_via_discount: 1.0,
            power_via_discount: 1.0,
            bend_cost_45: 0.0,
            bend_cost_90: 0.0,
            negotiation_multiplier: 1.0,
        };

        let path = search(&graph, 0, 0, 0, 5, &cost_model, None, 0.0)
            .expect("F.Cu → B.Cu single-node path should exist");

        // Expectation: A* picks the stacked path (2 vias) over the
        // single through-via (1 via).
        let via_padstacks: Vec<u32> = path.via_padstacks.iter().filter_map(|&p| p).collect();

        assert_eq!(
            via_padstacks,
            vec![0, 1],
            "router should pick stacked microvias [BGA microvia, Stacked microvia] \
             instead of single through-via [padstack 2]; got via_padstacks={:?}",
            via_padstacks
        );

        // And the total cost should reflect the stacked path.
        assert!(
            (path.g_cost - 25.5).abs() < 0.01,
            "expected g_cost ≈ 25.5 (stacked microvia path), got {}",
            path.g_cost
        );
    }

    #[test]
    fn equal_cost_frontier_uses_deterministic_state_tiebreak() {
        let mut graph = ProductGraph::with_num_layers(1);
        graph.nodes = vec![
            Point::new(0.0, 0.0),
            Point::new(2.0, 0.0),
            Point::new(1.0, -1.0),
            Point::new(1.0, 1.0),
        ];
        graph.layer_adj[0] = vec![
            vec![
                // Deliberately insert the higher node first; the heap
                // tiebreak should still choose node 2.
                LayerEdge { to: 3, cost: 1.0 },
                LayerEdge { to: 2, cost: 1.0 },
            ],
            vec![],
            vec![LayerEdge { to: 1, cost: 1.0 }],
            vec![LayerEdge { to: 1, cost: 1.0 }],
        ];
        let cost_model = CostModel {
            layer_trace_cost: vec![1.0],
            via_cost: vec![vec![0.0]],
            bga_via_discount: 1.0,
            power_via_discount: 1.0,
            bend_cost_45: 0.0,
            bend_cost_90: 0.0,
            negotiation_multiplier: 1.0,
        };

        let path =
            search(&graph, 0, 0, 1, 0, &cost_model, None, 0.0).expect("tie route should exist");

        assert_eq!(state_node(path.states[1]), 2);
    }

    #[test]
    fn astar_prefers_hdi_stacked_microvias_over_through_via() {
        // Phase 4.10.C: verify A* picks stacked HDI microvias for the
        // full F.Cu → B.Cu span when the HDI catalog is present.
        //
        // Signal-only stackup (post plane-strip):
        //   layer 0  F.Cu
        //   layer 1  In1.Cu
        //   layer 2  B.Cu
        //
        // Padstacks (catalog index):
        //   0: HDI microvia F→In1, pad 0.175, cost 1.5  (span 1)
        //   1: HDI microvia In1→B, pad 0.175, cost 1.5  (span 1)
        //   2: Through via  F→B,   pad 0.45,  cost 6.0  (span 2)
        //
        // Stacked HDI path total: 1.5 + 1.5 = 3.0
        // Through via:                              6.0
        // A* should pick [0, 1] (stacked).
        let mut graph = ProductGraph::with_num_layers(3);
        graph.nodes = vec![Point::new(0.0, 0.0)];
        for layer_adj in &mut graph.layer_adj {
            layer_adj.push(Vec::new());
        }

        // From F.Cu: HDI F→In1 (cost 1.5) OR thru-via F→B (cost 6.0).
        graph.via_edges.insert(
            (0, 0),
            vec![
                ViaEdge { to_layer: 1, padstack_idx: 0, cost: 1.5 },
                ViaEdge { to_layer: 2, padstack_idx: 2, cost: 6.0 },
            ],
        );
        // From In1.Cu: HDI In1→B (cost 1.5).
        graph.via_edges.insert(
            (0, 1),
            vec![ViaEdge { to_layer: 2, padstack_idx: 1, cost: 1.5 }],
        );

        let cost_model = CostModel {
            layer_trace_cost: vec![1.0, 1.0, 1.0],
            via_cost: {
                let mut m = vec![vec![0.0; 3]; 3];
                for i in 0..3 {
                    for j in 0..3 {
                        if i != j {
                            let span = (i as f64 - j as f64).abs();
                            m[i][j] = (1.5 * span * span).max(1.5);
                        }
                    }
                }
                m
            },
            bga_via_discount: 1.0,
            power_via_discount: 1.0,
            bend_cost_45: 0.0,
            bend_cost_90: 0.0,
            negotiation_multiplier: 1.0,
        };

        let path = search(&graph, 0, 0, 0, 2, &cost_model, None, 0.0)
            .expect("F.Cu → B.Cu single-node HDI path should exist");

        // A* should pick the 2-hop HDI stack (padstacks [0, 1]) at cost 3.0,
        // not the single thru-via (padstack 2) at cost 6.0.
        let via_padstacks: Vec<u32> = path.via_padstacks.iter().filter_map(|&p| p).collect();
        assert_eq!(
            via_padstacks,
            vec![0, 1],
            "A* should pick stacked HDI microvias [0, 1], got {:?}",
            via_padstacks
        );
        assert!(
            (path.g_cost - 3.0).abs() < 0.01,
            "expected g_cost ≈ 3.0 (stacked HDI path), got {}",
            path.g_cost
        );
    }
}
