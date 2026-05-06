//! Per-net A*-graph endpoint augmentation.
//!
//! Helpers that decorate the routing visibility graph with extra nodes
//! near each net's pads before A* runs: pad-escape entries that drop
//! through stacked vias, radial access nodes around a pad, and offset
//! twin-via injections for diff-pair / coupled cases.

use crate::geometry::{CostModel, Point, Stackup};
use crate::obstacles::LayeredObstacles;
use crate::route_planning::{endpoint_is_in_foreign_row, plan_endpoint_access};
use crate::router::{padstack_clear_of_committed_routes, Route3D};

const PTH_STRICT_ACCESS_EDGE_MIN_MM: f64 = 2.0;

fn endpoint_access_edge_blocked(
    obstacles: &LayeredObstacles,
    ax: f64,
    ay: f64,
    bx: f64,
    by: f64,
    layer: u8,
    net_name: &str,
) -> bool {
    let dist = ((ax - bx).powi(2) + (ay - by).powi(2)).sqrt();
    if dist <= PTH_STRICT_ACCESS_EDGE_MIN_MM {
        obstacles.blocks_segment_on_layer_ignoring_pth(ax, ay, bx, by, layer, Some(net_name))
    } else {
        obstacles.blocks_segment_on_layer(ax, ay, bx, by, layer, Some(net_name))
    }
}

pub(crate) fn inject_offset_endpoint_via_nodes(
    graph: &mut crate::vg_3d::ProductGraph,
    cost_model: &CostModel,
    obstacles: &LayeredObstacles,
    net_name: &str,
    committed_routes: &[Route3D],
    stackup: &Stackup,
    endpoint: u32,
) -> usize {
    use crate::vg_3d::{LayerEdge, ViaEdge};

    if (endpoint as usize) >= graph.nodes.len() {
        return 0;
    }

    const OFFSET_RADII_MM: [f64; 5] = [0.35, 0.50, 0.75, 1.00, 1.50];
    const SQRT_1_2: f64 = std::f64::consts::FRAC_1_SQRT_2;
    const OFFSET_DIRS: [(f64, f64); 8] = [
        (1.0, 0.0),
        (-1.0, 0.0),
        (0.0, 1.0),
        (0.0, -1.0),
        (SQRT_1_2, SQRT_1_2),
        (SQRT_1_2, -SQRT_1_2),
        (-SQRT_1_2, SQRT_1_2),
        (-SQRT_1_2, -SQRT_1_2),
    ];
    const NODE_QUANT: f64 = 10_000.0;

    let num_layers = graph.num_layers();
    let ep_pos = graph.nodes[endpoint as usize];
    let mut seen: std::collections::HashSet<(i64, i64)> = graph
        .nodes
        .iter()
        .map(|p| {
            (
                (p.x * NODE_QUANT).round() as i64,
                (p.y * NODE_QUANT).round() as i64,
            )
        })
        .collect();
    let mut added = 0usize;

    for radius in OFFSET_RADII_MM {
        for (dx, dy) in OFFSET_DIRS {
            let p = Point::new(ep_pos.x + dx * radius, ep_pos.y + dy * radius);
            let key = (
                (p.x * NODE_QUANT).round() as i64,
                (p.y * NODE_QUANT).round() as i64,
            );
            if !seen.insert(key) {
                continue;
            }

            let viable_padstacks: Vec<(usize, &crate::obstacles::ViaPadstack)> = stackup
                .padstacks
                .iter()
                .enumerate()
                .filter(|(_, padstack)| {
                    obstacles.via_fits_at(p.x, p.y, padstack, Some(net_name))
                        && padstack_clear_of_committed_routes(
                            p.x,
                            p.y,
                            padstack,
                            net_name,
                            committed_routes,
                        )
                })
                .collect();
            if viable_padstacks.is_empty() {
                continue;
            }

            let new_idx = graph.nodes.len() as u32;
            graph.nodes.push(p);
            for layer_adj in &mut graph.layer_adj {
                layer_adj.push(Vec::new());
            }

            for layer in 0..num_layers {
                let layer = layer as u8;
                let layer_mult = cost_model.layer_trace_cost[layer as usize];
                let mut layer_edges: Vec<(u32, f64)> = Vec::new();
                for other_idx in 0..new_idx as usize {
                    let other = graph.nodes[other_idx];
                    if !crate::vg_3d::is_octilinear(p, other, 0.5) {
                        continue;
                    }
                    if endpoint_access_edge_blocked(
                        obstacles, p.x, p.y, other.x, other.y, layer, net_name,
                    ) {
                        continue;
                    }
                    let dist = ((p.x - other.x).powi(2) + (p.y - other.y).powi(2)).sqrt();
                    if dist < 1e-9 {
                        continue;
                    }
                    layer_edges.push((other_idx as u32, dist * layer_mult));
                }
                for (other_idx, cost) in layer_edges {
                    graph.layer_adj[layer as usize][new_idx as usize].push(LayerEdge {
                        to: other_idx,
                        cost,
                    });
                    graph.layer_adj[layer as usize][other_idx as usize]
                        .push(LayerEdge { to: new_idx, cost });
                }
            }

            for (ps_idx, padstack) in viable_padstacks {
                let lo = padstack.from_layer.min(padstack.to_layer);
                let hi = padstack.from_layer.max(padstack.to_layer);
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
                        graph
                            .via_edges
                            .entry((new_idx, from))
                            .or_default()
                            .push(ViaEdge {
                                to_layer: to,
                                padstack_idx: ps_idx as u32,
                                cost: base_cost + overspan_penalty + geometry_tiebreaker,
                            });
                    }
                }
            }

            added += 1;
        }
    }

    added
}

pub(crate) fn endpoint_total_layer_edges(
    graph: &crate::vg_3d::ProductGraph,
    endpoint: u32,
) -> usize {
    if (endpoint as usize) >= graph.nodes.len() {
        return 0;
    }
    graph
        .layer_adj
        .iter()
        .map(|layer_adj| layer_adj[endpoint as usize].len())
        .sum()
}

fn endpoint_via_site_blacklisted(
    obstacles: &LayeredObstacles,
    x: f64,
    y: f64,
    radius: f64,
) -> bool {
    obstacles.all_obstacles().iter().any(|obstacle| {
        if obstacle.net != "___blacklist___" {
            return false;
        }
        let nx = x.clamp(obstacle.x_min, obstacle.x_max);
        let ny = y.clamp(obstacle.y_min, obstacle.y_max);
        let dx = x - nx;
        let dy = y - ny;
        dx * dx + dy * dy <= radius * radius
    })
}

pub(crate) fn inject_endpoint_access_nodes(
    graph: &mut crate::vg_3d::ProductGraph,
    cost_model: &CostModel,
    obstacles: &LayeredObstacles,
    net_name: &str,
    endpoint: u32,
    stackup: Option<&Stackup>,
    committed_routes: &[Route3D],
) -> usize {
    use crate::vg_3d::{LayerEdge, ViaEdge};

    if (endpoint as usize) >= graph.nodes.len() {
        return 0;
    }

    let num_layers = graph.num_layers();
    let plan = plan_endpoint_access(graph, obstacles, net_name, endpoint, stackup);
    let mut added = 0usize;

    if let Some((rx, ry)) = plan.row_axis {
        eprintln!(
            "    pin-access oracle: {} endpoint {} detected row axis ({:.2},{:.2}) — restricting access to perpendicular directions",
            net_name, endpoint, rx, ry
        );
    }

    for candidate in plan.candidates {
        let p = candidate.point;
        let new_idx = graph.nodes.len() as u32;
        let mut per_layer_edges: Vec<Vec<(u32, f64)>> = vec![Vec::new(); num_layers];
        for &layer_u8 in &candidate.clear_layers {
            let layer = layer_u8 as usize;
            if layer >= num_layers {
                continue;
            }
            let layer_mult = cost_model.layer_trace_cost[layer];

            if candidate.endpoint_edge_layers.contains(&layer_u8) {
                per_layer_edges[layer].push((endpoint, candidate.radius_mm * layer_mult));
            }

            for other_idx in 0..graph.nodes.len() {
                let other = graph.nodes[other_idx];
                if !crate::vg_3d::is_octilinear(p, other, 0.5) {
                    continue;
                }
                if endpoint_access_edge_blocked(
                    obstacles, p.x, p.y, other.x, other.y, layer_u8, net_name,
                ) {
                    continue;
                }
                let dist = ((p.x - other.x).powi(2) + (p.y - other.y).powi(2)).sqrt();
                if dist < 1e-9 {
                    continue;
                }
                per_layer_edges[layer].push((other_idx as u32, dist * layer_mult));
            }
        }

        if per_layer_edges.iter().all(|edges| edges.is_empty()) {
            continue;
        }

        graph.nodes.push(p);
        for layer_adj in &mut graph.layer_adj {
            layer_adj.push(Vec::new());
        }
        for (layer, edges) in per_layer_edges.into_iter().enumerate() {
            for (other_idx, cost) in edges {
                let already = graph.layer_adj[layer][new_idx as usize]
                    .iter()
                    .any(|edge| edge.to == other_idx);
                if already {
                    continue;
                }
                graph.layer_adj[layer][new_idx as usize].push(LayerEdge {
                    to: other_idx,
                    cost,
                });
                graph.layer_adj[layer][other_idx as usize].push(LayerEdge { to: new_idx, cost });
            }
        }
        if let Some(stackup) = stackup {
            for planned_via in candidate.via_edges {
                let Some(padstack) = stackup.padstacks.get(planned_via.padstack_idx as usize)
                else {
                    continue;
                };
                if !padstack_clear_of_committed_routes(
                    p.x,
                    p.y,
                    padstack,
                    net_name,
                    committed_routes,
                ) {
                    continue;
                }
                let from_layer = planned_via.from_layer;
                let to_layer = planned_via.to_layer;
                let base_cost = cost_model.via_cost[from_layer as usize][to_layer as usize];
                if !base_cost.is_finite() {
                    continue;
                }
                let lo = padstack.from_layer.min(padstack.to_layer);
                let hi = padstack.from_layer.max(padstack.to_layer);
                let physical_span = (hi - lo) as f64;
                let transition_span = from_layer.abs_diff(to_layer) as f64;
                let overspan_penalty = (physical_span - transition_span).max(0.0);
                let geometry_tiebreaker = padstack.pad_diameter * 0.01;
                graph
                    .via_edges
                    .entry((new_idx, from_layer))
                    .or_default()
                    .push(ViaEdge {
                        to_layer,
                        padstack_idx: planned_via.padstack_idx,
                        cost: base_cost + overspan_penalty + geometry_tiebreaker,
                    });
            }
        }
        added += 1;
    }

    added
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
pub(crate) fn inject_endpoint_pad_escape(
    graph: &mut crate::vg_3d::ProductGraph,
    cost_model: &CostModel,
    obstacles: &LayeredObstacles,
    net_name: &str,
    committed_routes: &[Route3D],
    via_keepout_radius: f64,
    stackup: &Stackup,
    src_endpoint_escape: bool,
    tgt_endpoint_escape: bool,
    endpoint_access_enabled: bool,
) {
    use crate::vg_3d::{LayerEdge, ViaEdge};

    let num_layers = graph.num_layers();

    // Read microvia span from padstack[0] instead of hardcoding (0,1).
    let micro = stackup
        .padstacks
        .first()
        .expect("stackup must have at least one padstack (microvia)");
    let (micro_f, micro_t) = (micro.from_layer, micro.to_layer);
    let micro_max_layer = micro_f.max(micro_t);

    const ESCAPE_RADIUS_MM: f64 = 2.0;

    for (endpoint, allow_escape) in [(0u32, src_endpoint_escape), (1u32, tgt_endpoint_escape)] {
        if !allow_escape {
            continue;
        }
        if (endpoint as usize) >= graph.nodes.len() {
            continue;
        }
        let ep_pos = graph.nodes[endpoint as usize];

        // Mechanism A: phantom via edges at every layer pair.
        //
        // Phase B fix: before injecting a phantom via at this endpoint,
        // check whether the resulting through-via position would sit on
        // top of any already-committed foreign TRACK (capsule-vs-circle).
        // We intentionally skip foreign PAD obstacles here — phantom vias
        // exist precisely to bypass them (a BGA ball surrounded by other
        // BGA balls has no other escape). Only committed foreign traces
        // are a genuine DRC short risk, and those arrive via
        // `committed_routes`.
        //
        // `via_keepout_radius` is the through-via's keep-out radius
        // (pad_radius + clearance). When it is zero (e.g. called from
        // `route_one_net_3d` without a via keepout hint) we skip the
        // track-vs-phantom-via check and fall back to the old behaviour
        // of unconditional injection.
        let phantom_blacklisted =
            endpoint_via_site_blacklisted(obstacles, ep_pos.x, ep_pos.y, via_keepout_radius);
        let phantom_clear = !phantom_blacklisted
            && if via_keepout_radius > 0.0 {
                let mut hits = false;
                'outer: for route in committed_routes {
                    if route.net_name == net_name {
                        continue;
                    }
                    let threshold = via_keepout_radius + route.width * 0.5;
                    let threshold_sq = threshold * threshold;
                    for seg in &route.segments {
                        if (seg.layer as usize) >= num_layers {
                            continue;
                        }
                        // Phantom via is through-layer so it spans every layer;
                        // every foreign segment is a candidate collision.
                        let dx = seg.b.0 - seg.a.0;
                        let dy = seg.b.1 - seg.a.1;
                        let len_sq = dx * dx + dy * dy;
                        let dist_sq = if len_sq < 1e-20 {
                            (ep_pos.x - seg.a.0).powi(2) + (ep_pos.y - seg.a.1).powi(2)
                        } else {
                            let t = (((ep_pos.x - seg.a.0) * dx + (ep_pos.y - seg.a.1) * dy)
                                / len_sq)
                                .clamp(0.0, 1.0);
                            let qx = seg.a.0 + t * dx;
                            let qy = seg.a.1 + t * dy;
                            (ep_pos.x - qx).powi(2) + (ep_pos.y - qy).powi(2)
                        };
                        if dist_sq < threshold_sq {
                            hits = true;
                            break 'outer;
                        }
                    }
                }
                !hits
            } else {
                true
            };

        if phantom_clear {
            for from_layer in 0..num_layers as u8 {
                let entry = graph.via_edges.entry((endpoint, from_layer)).or_default();
                for to_layer in 0..num_layers as u8 {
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
                    // Phase 1 Task 1.4: padstack index 0 is now the BGA
                    // microvia (F.Cu<->In1.Cu only). Use the through-via
                    // (index 1) for the phantom edge so any layer pair works.
                    entry.push(ViaEdge {
                        to_layer,
                        padstack_idx: 1, // through via — spans all layers
                        cost,
                    });
                }
            }
        } else {
            // Through-via blocked by committed route. Try microvia-sized
            // clearance: if the smaller microvia fits, inject ONLY the
            // microvia layer pairs (F.Cu <-> In1.Cu). This enables BGA
            // escape routes to transition back to F.Cu at the target pad
            // even in congested areas where through-vias are blocked.
            // This is smaller than the through-via keepout used above, so a
            // microvia may fit where a through-via does not.
            let microvia_keepout = micro.pad_diameter * 0.5 + micro.clearance;
            let micro_clear =
                !endpoint_via_site_blacklisted(obstacles, ep_pos.x, ep_pos.y, microvia_keepout)
                    && {
                        let mut hits = false;
                        'micro_outer: for route in committed_routes {
                            if route.net_name == net_name {
                                continue;
                            }
                            let threshold = microvia_keepout + route.width * 0.5;
                            let threshold_sq = threshold * threshold;
                            for seg in &route.segments {
                                if (seg.layer as usize) >= num_layers {
                                    continue;
                                }
                                // Microvia only spans from_layer..to_layer of padstack[0].
                                if seg.layer > micro_max_layer {
                                    continue;
                                }
                                let dx = seg.b.0 - seg.a.0;
                                let dy = seg.b.1 - seg.a.1;
                                let len_sq = dx * dx + dy * dy;
                                let dist_sq = if len_sq < 1e-20 {
                                    (ep_pos.x - seg.a.0).powi(2) + (ep_pos.y - seg.a.1).powi(2)
                                } else {
                                    let t = (((ep_pos.x - seg.a.0) * dx
                                        + (ep_pos.y - seg.a.1) * dy)
                                        / len_sq)
                                        .clamp(0.0, 1.0);
                                    let qx = seg.a.0 + t * dx;
                                    let qy = seg.a.1 + t * dy;
                                    (ep_pos.x - qx).powi(2) + (ep_pos.y - qy).powi(2)
                                };
                                if dist_sq < threshold_sq {
                                    hits = true;
                                    break 'micro_outer;
                                }
                            }
                        }
                        !hits
                    };
            if micro_clear {
                // Inject microvia edges: padstack[0] layer pair only.
                for &(from_layer, to_layer) in &[(micro_f, micro_t), (micro_t, micro_f)] {
                    let entry = graph.via_edges.entry((endpoint, from_layer)).or_default();
                    if entry.iter().any(|e| e.to_layer == to_layer) {
                        continue;
                    }
                    let cost = cost_model.via_cost[from_layer as usize][to_layer as usize];
                    if !cost.is_finite() {
                        continue;
                    }
                    entry.push(ViaEdge {
                        to_layer,
                        padstack_idx: 0, // microvia
                        cost,
                    });
                }
            } else {
                let offset_nodes = inject_offset_endpoint_via_nodes(
                    graph,
                    cost_model,
                    obstacles,
                    net_name,
                    committed_routes,
                    stackup,
                    endpoint,
                );
                if offset_nodes > 0 {
                    eprintln!(
                        "    endpoint escape: {} added {} legal offset via node(s) near endpoint {}",
                        net_name, offset_nodes, endpoint
                    );
                } else if std::env::var("ROUTER_ALLOW_BLOCKED_ENDPOINT_PHANTOM")
                    .map(|value| value != "0")
                    .unwrap_or(false)
                {
                    // Diagnostic legacy mode only: both through-via and microvia are
                    // blocked by committed routes. Emitting a phantom via here creates
                    // a real short and makes the via-collision retry loop revisit the
                    // same endpoint forever, so production routing leaves the endpoint
                    // on its current layer and lets A* escape to a legal nearby via.
                    for from_layer in 0..num_layers as u8 {
                        let entry = graph.via_edges.entry((endpoint, from_layer)).or_default();
                        for to_layer in 0..num_layers as u8 {
                            if from_layer == to_layer {
                                continue;
                            }
                            if entry.iter().any(|e| e.to_layer == to_layer) {
                                continue;
                            }
                            let base_cost =
                                cost_model.via_cost[from_layer as usize][to_layer as usize];
                            if !base_cost.is_finite() {
                                continue;
                            }
                            // 3x penalty for using a phantom via at a congested endpoint
                            entry.push(ViaEdge {
                                to_layer,
                                padstack_idx: 1, // through via
                                cost: base_cost * 3.0,
                            });
                        }
                    }
                }
            }
        }

        // Inject access nodes when (a) the endpoint has too few existing
        // layer edges (the original "starved BGA" trigger) OR (b) the
        // endpoint is in a foreign-pad row (connector / header), where
        // the row-aware constraint inside inject_endpoint_access_nodes
        // adds perpendicular escape alternatives that the natural VG
        // edges (which freely cross neighbour pads) lack.
        if endpoint_access_enabled
            && (endpoint_total_layer_edges(graph, endpoint) < 4
                || endpoint_is_in_foreign_row(obstacles, net_name, ep_pos.x, ep_pos.y, num_layers))
        {
            let access_nodes = inject_endpoint_access_nodes(
                graph,
                cost_model,
                obstacles,
                net_name,
                endpoint,
                Some(stackup),
                committed_routes,
            );
            if access_nodes > 0 {
                eprintln!(
                    "    endpoint access: {} added {} radial access node(s) near endpoint {}",
                    net_name, access_nodes, endpoint
                );
            }
        }

        // Mechanism B: short-range escape edges (bypass visibility check).
        for layer in 0..num_layers {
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
                // Only allow octilinear escape edges (consistent with
                // build_layer_edges filtering).
                if !crate::vg_3d::is_octilinear(ep_pos, *other_pos, 0.5) {
                    continue;
                }
                // Check if this edge already exists in layer_adj.
                let already = graph.layer_adj[layer][endpoint as usize]
                    .iter()
                    .any(|e| e.to == other_idx);
                if already {
                    continue;
                }
                if obstacles.blocks_segment_on_layer_ignoring_pth(
                    ep_pos.x,
                    ep_pos.y,
                    other_pos.x,
                    other_pos.y,
                    layer as u8,
                    Some(net_name),
                ) {
                    continue;
                }
                let layer_mult = cost_model.layer_trace_cost[layer];
                let cost = dist * layer_mult;
                escape_edges.push((other_idx, cost));
            }
            for (other_idx, cost) in escape_edges {
                graph.layer_adj[layer][endpoint as usize].push(LayerEdge {
                    to: other_idx,
                    cost,
                });
                graph.layer_adj[layer][other_idx as usize].push(LayerEdge { to: endpoint, cost });
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::{CostModel, Point, Stackup};
    use crate::obstacles::{LayeredObstacles, Obstacle, ViaPadstack, LAYER_ALL};
    use crate::vg_3d::ProductGraph;
    use std::collections::HashMap;

    fn test_stackup() -> Stackup {
        Stackup {
            num_layers: 3,
            layer_names: vec!["F.Cu".into(), "In1.Cu".into(), "B.Cu".into()],
            padstacks: vec![
                ViaPadstack {
                    from_layer: 0,
                    to_layer: 1,
                    pad_diameter: 0.25,
                    drill: 0.15,
                    clearance: 0.09,
                },
                ViaPadstack {
                    from_layer: 0,
                    to_layer: 2,
                    pad_diameter: 0.45,
                    drill: 0.20,
                    clearance: 0.15,
                },
            ],
        }
    }

    fn test_graph() -> ProductGraph {
        ProductGraph {
            nodes: vec![Point::new(10.0, 10.0), Point::new(14.0, 10.0)],
            layer_adj: vec![vec![Vec::new(), Vec::new()]; 3],
            via_edges: HashMap::new(),
        }
    }

    #[test]
    fn endpoint_phantom_vias_respect_retry_blacklist() {
        let stackup = test_stackup();
        let cost_model = CostModel::from_stackup(&stackup);
        let mut graph = test_graph();
        let obstacles = LayeredObstacles::with_num_layers(
            stackup.num_layers,
            vec![Obstacle {
                x_min: 9.5,
                y_min: 9.5,
                x_max: 10.5,
                y_max: 10.5,
                net: "___blacklist___".to_string(),
                layer: LAYER_ALL,
            }],
        );

        inject_endpoint_pad_escape(
            &mut graph,
            &cost_model,
            &obstacles,
            "N1",
            &[],
            0.375,
            &stackup,
            true,
            false,
            false,
        );

        assert!(
            !graph.via_edges.contains_key(&(0, 0)),
            "blacklisted endpoint should not get a phantom via transition"
        );
    }
}
