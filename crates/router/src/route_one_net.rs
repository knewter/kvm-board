//! Per-net routing entry points.
//!
//! - `route_one_net_3d` — top-level public entry, used directly by the
//!   `router-wasm` crate to route a single net in isolation.
//! - `route_one_net_3d_with_locks` — variant accepting a set of locked
//!   geometry from already-committed nets; used by the rescue / patch
//!   passes that re-route a single net against the live `RoutingResult`.
//! - `route_one_net_3d_with_locks_internal` — the actual A* driver
//!   that both public entry points delegate to.
//! - `attempt_branch_guided_route` — fallback that retries the same net
//!   under a coarse-grid guide when the unguided attempt fails.
//! - Plus helpers: `push_same_net_route_obstacles`,
//!   `route_one_net_3d_with_pair_reference`,
//!   `padstack_clear_of_committed_routes`.

use crate::astar_3d::{
    path_to_route, search_biased, search_with_legality, LegalityPredicate, ReferenceBias,
};
use crate::coarse_routing::*;
use crate::endpoint_injection::*;
use crate::geometry::{CostModel, Point, Stackup};
use crate::obstacles::LayeredObstacles;
use crate::router::{Route3D, Via};
use crate::vg_3d::ProductGraph;

fn force_starved_endpoint_connectivity(
    graph: &mut ProductGraph,
    obstacles: &LayeredObstacles,
    cost_model: &CostModel,
    endpoint: usize,
) {
    use crate::vg_3d::LayerEdge;

    if endpoint >= graph.nodes.len() {
        return;
    }

    let ep = graph.nodes[endpoint];
    for sl in 0..graph.layer_adj.len() {
        let edge_count = graph.layer_adj[sl][endpoint].len();
        if edge_count >= 3 {
            continue;
        }
        let layer_mult = cost_model.layer_trace_cost[sl];
        let mut candidates: Vec<(u32, f64)> = Vec::new();
        for (idx, pos) in graph.nodes.iter().enumerate() {
            if idx == endpoint {
                continue;
            }
            let dx = pos.x - ep.x;
            let dy = pos.y - ep.y;
            let dist = (dx * dx + dy * dy).sqrt();
            if dist > 5.0 || dist < 1e-6 {
                continue;
            }
            let already = graph.layer_adj[sl][endpoint]
                .iter()
                .any(|edge| edge.to == idx as u32);
            if already {
                continue;
            }
            if obstacles
                .obstacles_on_layer(sl as u8)
                .filter(|obstacle| obstacle.net == "__board_edge__")
                .any(|obstacle| obstacle.blocks_segment(ep.x, ep.y, pos.x, pos.y))
            {
                continue;
            }
            candidates.push((idx as u32, dist));
        }
        candidates.sort_by(|a, b| a.1.partial_cmp(&b.1).unwrap());
        let inject_count = (6_usize).saturating_sub(edge_count).min(candidates.len());
        for &(node_idx, dist) in &candidates[..inject_count] {
            let cost = dist * layer_mult;
            graph.layer_adj[sl][endpoint].push(LayerEdge { to: node_idx, cost });
            graph.layer_adj[sl][node_idx as usize].push(LayerEdge {
                to: endpoint as u32,
                cost,
            });
        }
    }
}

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
    route_one_net_3d_with_locks_internal(
        net_name,
        src_pad,
        tgt_pad,
        obstacles,
        stackup,
        cost_model,
        width,
        corner_inflate,
        false,
        false,
        None,
        0.0,
        &[],
        0.0,
        true,
        true,
        None,
        None,
    )
}

pub(crate) fn push_same_net_route_obstacles(
    obstacles: &mut LayeredObstacles,
    net_name: &str,
    route3d: &Route3D,
    vias: &[Via],
    width: f64,
    clearance: f64,
    via_diameter: f64,
    num_layers: usize,
) {
    use crate::obstacles::{Obstacle, LAYER_ALL};

    let inflate = width * 0.5 + clearance;
    for seg in &route3d.segments {
        obstacles.push(Obstacle::from_segment(
            seg.a.0,
            seg.a.1,
            seg.b.0,
            seg.b.1,
            inflate,
            net_name,
            if (seg.layer as usize) < num_layers {
                seg.layer
            } else {
                LAYER_ALL
            },
        ));
    }
    let via_r = via_diameter * 0.5 + clearance;
    for via in vias {
        obstacles.push(Obstacle {
            x_min: via.x - via_r,
            y_min: via.y - via_r,
            x_max: via.x + via_r,
            y_max: via.y + via_r,
            net: net_name.to_string(),
            layer: LAYER_ALL,
        });
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn attempt_branch_guided_route(
    net_name: &str,
    src_pad: (f64, f64, u8),
    tgt_pad: (f64, f64, u8),
    guide_candidates: &[BranchGuide],
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
    cost_model: &CostModel,
    width: f64,
    corner_inflate: f64,
    src_layer_locked: bool,
    tgt_layer_locked: bool,
    congestion: Option<&crate::congestion::Congestion>,
    p_fac: f64,
    committed_routes: &[Route3D],
    via_keepout_radius: f64,
) -> Option<(Route3D, Vec<Via>)> {
    if guide_candidates.is_empty() {
        return None;
    }

    let mut ranked: Vec<(f64, &BranchGuide)> = guide_candidates
        .iter()
        .map(|candidate| {
            let live_score = coarse_guide_score(
                net_name,
                src_pad,
                tgt_pad,
                &candidate.waypoints,
                obstacles,
                stackup,
                congestion,
                p_fac,
            );
            (live_score + candidate.score * 0.1, candidate)
        })
        .collect();
    ranked.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));

    let guide_via_diameter = stackup
        .padstacks
        .get(1)
        .map(|ps| ps.pad_diameter)
        .unwrap_or(0.45);
    let intent_strength = route_intent_strength();
    let intent_gap = route_intent_centerline_gap_mm();
    for (_score, candidate) in ranked.into_iter().take(2) {
        let mut staged_obstacles = LayeredObstacles::with_num_layers(
            stackup.num_layers,
            obstacles.all_obstacles().to_vec(),
        );
        let intent_route = (intent_strength > 0.0).then(|| {
            route_intent_from_guide(net_name, src_pad, tgt_pad, candidate, stackup, width)
        });
        let mut current = src_pad;
        let mut all_segments = Vec::new();
        let mut all_vias = Vec::new();
        let mut failed = false;
        let leg_count = candidate.waypoints.len() + 1;

        for leg_idx in 0..leg_count {
            let is_first = leg_idx == 0;
            let is_last = leg_idx + 1 == leg_count;
            let target = if is_last {
                tgt_pad
            } else {
                let waypoint = candidate.waypoints[leg_idx];
                (waypoint.0, waypoint.1, 255)
            };
            let leg = route_one_net_3d_with_locks_internal(
                net_name,
                current,
                target,
                &staged_obstacles,
                stackup,
                cost_model,
                width,
                corner_inflate,
                if is_first { src_layer_locked } else { false },
                if is_last { tgt_layer_locked } else { false },
                congestion,
                p_fac,
                committed_routes,
                via_keepout_radius,
                is_first,
                is_last,
                intent_route.as_ref().map(|route| ReferenceBias {
                    route,
                    gap: intent_gap,
                    strength: intent_strength,
                }),
                None,
            );
            let Some((route_leg, vias_leg)) = leg else {
                failed = true;
                break;
            };
            let end_layer = route_leg
                .segments
                .last()
                .map(|seg| seg.layer)
                .unwrap_or_else(|| default_route_layer(current.2, stackup));
            push_same_net_route_obstacles(
                &mut staged_obstacles,
                net_name,
                &route_leg,
                &vias_leg,
                width,
                corner_inflate,
                guide_via_diameter,
                stackup.num_layers,
            );
            all_segments.extend(route_leg.segments);
            all_vias.extend(vias_leg);
            if !is_last {
                let waypoint = candidate.waypoints[leg_idx];
                current = (waypoint.0, waypoint.1, end_layer);
            }
        }

        if failed {
            continue;
        }

        eprintln!(
            "    [guide] {} staged {} with {} waypoints",
            net_name,
            candidate.mode,
            candidate.waypoints.len()
        );
        return Some((
            Route3D {
                net_name: net_name.to_string(),
                segments: all_segments,
                width,
            },
            all_vias,
        ));
    }

    None
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn route_one_net_3d_with_locks_internal(
    net_name: &str,
    src_pad: (f64, f64, u8),
    tgt_pad: (f64, f64, u8),
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
    cost_model: &CostModel,
    width: f64,
    corner_inflate: f64,
    src_layer_locked: bool,
    tgt_layer_locked: bool,
    congestion: Option<&crate::congestion::Congestion>,
    p_fac: f64,
    committed_routes: &[Route3D],
    via_keepout_radius: f64,
    src_endpoint_escape: bool,
    tgt_endpoint_escape: bool,
    reference_bias: Option<ReferenceBias<'_>>,
    legality: Option<LegalityPredicate<'_>>,
) -> Option<(Route3D, Vec<Via>)> {
    let direct = {
        let src = Point::new(src_pad.0, src_pad.1);
        let tgt = Point::new(tgt_pad.0, tgt_pad.1);

        // No spatial pre-filter — use the full obstacle set for correctness.
        // The R-tree in LayeredObstacles makes segment checks fast regardless.

        // Build graph once — independent of src/tgt entry layer.
        let mut graph = ProductGraph::build(
            src,
            tgt,
            obstacles,
            stackup,
            Some(net_name),
            cost_model,
            corner_inflate,
        );

        // Endpoint pads (BGA balls, PTH holes) physically provide built-in
        // connectivity that the generic VG visibility/via-fit checks can't see.
        // Grant the src and tgt nodes special escape edges.
        inject_endpoint_pad_escape(
            &mut graph,
            cost_model,
            obstacles,
            net_name,
            committed_routes,
            via_keepout_radius,
            stackup,
            src_endpoint_escape,
            tgt_endpoint_escape,
            // TODO: thread config.constraints.endpoint_access.enabled through
            // route_one_net_3d_with_locks_internal so this read site can
            // consume the typed constraint instead of the env var. The
            // current default (true) and the env-override path through
            // apply_env_overrides keep the effective behaviour identical.
            std::env::var("ROUTER_ENDPOINT_ACCESS")
                .map(|value| value != "0")
                .unwrap_or(true),
        );

        // BGA fanout layer lock: prevent A* from immediately hopping back to
        // F.Cu at the escape node, which would orphan the fanout microvia.
        // Only remove the via edge back to F.Cu at the endpoint —
        // transitions to other inner layers (In4.Cu, B.Cu) remain available
        // as escape routes when In1.Cu is congested. The old approach of
        // removing ALL via edges at the endpoint isolated the node when
        // committed routes blocked In1.Cu visibility, causing suppression.
        //
        // F.Cu layer comes from padstack[0] (microvia) from_layer — same
        // padstack that defines the BGA escape span, so no hardcoded 0.
        let f_cu_layer = stackup
            .padstacks
            .first()
            .map(|ps| ps.from_layer)
            .unwrap_or(0);
        if src_layer_locked {
            if let Some(edges) = graph.via_edges.get_mut(&(0, src_pad.2)) {
                edges.retain(|e| e.to_layer != f_cu_layer); // keep all except back-to-F.Cu
            }
        }
        if tgt_layer_locked {
            if let Some(edges) = graph.via_edges.get_mut(&(1, tgt_pad.2)) {
                edges.retain(|e| e.to_layer != f_cu_layer);
            }
        }

        // BGA escape forced connectivity: when the src is on an inner layer
        // (whether layer-locked or not), committed routes from earlier nets in
        // the same pathfinder pass may block ALL visibility edges from node 0
        // on the escape layer. This leaves A* with nowhere to go.
        //
        // Fix: if node 0 has fewer than 3 in-plane edges on the escape layer,
        // force-inject edges to the nearest K nodes (by distance, regardless
        // of obstacle visibility). These model the physical reality that the
        // microvia landing pad has a small clearance zone on the inner layer
        // where a trace can start. Limit the forced radius to 3mm to prevent
        // unrealistically long phantom edges.
        //
        // This applies regardless of src_layer_locked — the unlocked fallback
        // path still starts A* on the inner layer and needs connectivity there.
        // Also applies when src is on F.Cu (layer 0) for BGA pads surrounded by
        // foreign pad obstacles that block all visibility/escape edges.
        // Inject forced connectivity on EVERY layer where node 0 is starved.
        // This handles: (a) inner-layer escape points with blocked visibility,
        // (b) BGA pads on F.Cu surrounded by foreign pads, and (c) phantom-via
        // landing on a layer with no edges (A* hops via phantom via but then
        // finds zero neighbours on the destination layer).
        force_starved_endpoint_connectivity(&mut graph, obstacles, cost_model, 0);

        let graph_num_layers = graph.num_layers();
        let pad_layers = |pad_layer: u8| -> Vec<u8> {
            if (pad_layer as usize) < graph_num_layers {
                vec![pad_layer]
            } else {
                (0..graph_num_layers as u8).collect()
            }
        };
        let src_layers = pad_layers(src_pad.2);
        let tgt_layers = pad_layers(tgt_pad.2);

        {
            let n0_total_layer_edges: usize = (0..graph.layer_adj.len())
                .map(|l| graph.layer_adj[l][0].len())
                .sum();
            let n0_via_edges: usize = (0..graph_num_layers as u8)
                .map(|l| graph.via_edges.get(&(0, l)).map_or(0, |v| v.len()))
                .sum();
            if n0_total_layer_edges < 6 {
                let ep = graph.nodes[0];
                let mut dists: Vec<f64> = graph
                    .nodes
                    .iter()
                    .enumerate()
                    .filter(|(i, _)| *i != 0)
                    .map(|(_, p)| ((p.x - ep.x).powi(2) + (p.y - ep.y).powi(2)).sqrt())
                    .collect();
                dists.sort_by(|a, b| a.partial_cmp(b).unwrap());
                let nearest_3: Vec<String> =
                    dists.iter().take(3).map(|d| format!("{:.3}", d)).collect();
                eprintln!("    [diag] {} src node: {} layer_edges, {} via_edges, {} graph_nodes, src_layer={}, locked={}, pos=({:.3},{:.3}), nearest=[{}]",
                    net_name, n0_total_layer_edges, n0_via_edges, graph.nodes.len(),
                    src_pad.2, src_layer_locked, ep.x, ep.y, nearest_3.join(", "));
                for l in 0..graph.layer_adj.len() {
                    let count = graph.layer_adj[l][0].len();
                    if count > 0 {
                        eprintln!("      layer {}: {} edges", l, count);
                    }
                }
            }
        }
        if graph.nodes.len() > 1 {
            let n1_total: usize = (0..graph.layer_adj.len())
                .map(|l| graph.layer_adj[l][1].len())
                .sum();
            let n1_via: usize = (0..graph_num_layers as u8)
                .map(|l| graph.via_edges.get(&(1, l)).map_or(0, |v| v.len()))
                .sum();
            if n1_total < 6 {
                let tp = graph.nodes[1];
                eprintln!(
                    "    [diag] {} tgt node: {} layer_edges, {} via_edges, pos=({:.3},{:.3})",
                    net_name, n1_total, n1_via, tp.x, tp.y
                );
            }
        }
        let mut best: Option<(f64, crate::astar_3d::Path)> = None;
        for &sl in &src_layers {
            for &tl in &tgt_layers {
                let path_opt = if legality.is_some() {
                    search_with_legality(
                        &graph,
                        0,
                        sl,
                        1,
                        tl,
                        cost_model,
                        congestion,
                        p_fac,
                        reference_bias,
                        legality,
                    )
                } else {
                    search_biased(
                        &graph,
                        0,
                        sl,
                        1,
                        tl,
                        cost_model,
                        congestion,
                        p_fac,
                        reference_bias,
                    )
                };
                if let Some(path) = path_opt {
                    let cost = path.g_cost;
                    if best.as_ref().map_or(true, |(c, _)| cost < *c) {
                        best = Some((cost, path));
                    }
                }
            }
        }

        best.map(|(_, path)| path_to_route(&path, &graph, net_name, width))
    };
    direct
}

/// Variant of `route_one_net_3d` that can lock src/tgt start layers so A*
/// cannot take a via at the endpoint on its first move. Used by the BGA
/// fanout override path so the caller's already-committed microvia is not
/// bypassed by a phantom jump back to F.Cu at the escape node.
pub fn route_one_net_3d_with_locks(
    net_name: &str,
    src_pad: (f64, f64, u8),
    tgt_pad: (f64, f64, u8),
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
    cost_model: &CostModel,
    width: f64,
    corner_inflate: f64,
    src_layer_locked: bool,
    tgt_layer_locked: bool,
    congestion: Option<&crate::congestion::Congestion>,
    p_fac: f64,
    committed_routes: &[Route3D],
    via_keepout_radius: f64,
) -> Option<(Route3D, Vec<Via>)> {
    route_one_net_3d_with_locks_internal(
        net_name,
        src_pad,
        tgt_pad,
        obstacles,
        stackup,
        cost_model,
        width,
        corner_inflate,
        src_layer_locked,
        tgt_layer_locked,
        congestion,
        p_fac,
        committed_routes,
        via_keepout_radius,
        true,
        true,
        None,
        None,
    )
}

pub(crate) fn route_one_net_3d_with_pair_reference(
    net_name: &str,
    src_pad: (f64, f64, u8),
    tgt_pad: (f64, f64, u8),
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
    cost_model: &CostModel,
    width: f64,
    corner_inflate: f64,
    src_layer_locked: bool,
    tgt_layer_locked: bool,
    congestion: Option<&crate::congestion::Congestion>,
    p_fac: f64,
    committed_routes: &[Route3D],
    via_keepout_radius: f64,
    reference_bias: Option<ReferenceBias<'_>>,
) -> Option<(Route3D, Vec<Via>)> {
    route_one_net_3d_with_locks_internal(
        net_name,
        src_pad,
        tgt_pad,
        obstacles,
        stackup,
        cost_model,
        width,
        corner_inflate,
        src_layer_locked,
        tgt_layer_locked,
        congestion,
        p_fac,
        committed_routes,
        via_keepout_radius,
        true,
        true,
        reference_bias,
        None,
    )
}

pub(crate) fn padstack_clear_of_committed_routes(
    x: f64,
    y: f64,
    padstack: &crate::obstacles::ViaPadstack,
    net_name: &str,
    committed_routes: &[Route3D],
) -> bool {
    let via_lo = padstack.from_layer.min(padstack.to_layer);
    let via_hi = padstack.from_layer.max(padstack.to_layer);
    let keepout = padstack.keepout_radius();

    for route in committed_routes {
        if route.net_name == net_name {
            continue;
        }
        let threshold = keepout + route.width * 0.5;
        let threshold_sq = threshold * threshold;
        for seg in &route.segments {
            if seg.layer < via_lo || seg.layer > via_hi {
                continue;
            }
            let dx = seg.b.0 - seg.a.0;
            let dy = seg.b.1 - seg.a.1;
            let len_sq = dx * dx + dy * dy;
            let dist_sq = if len_sq < 1e-20 {
                (x - seg.a.0).powi(2) + (y - seg.a.1).powi(2)
            } else {
                let t = (((x - seg.a.0) * dx + (y - seg.a.1) * dy) / len_sq).clamp(0.0, 1.0);
                let qx = seg.a.0 + t * dx;
                let qy = seg.a.1 + t * dy;
                (x - qx).powi(2) + (y - qy).powi(2)
            };
            if dist_sq < threshold_sq {
                return false;
            }
        }
    }

    true
}
