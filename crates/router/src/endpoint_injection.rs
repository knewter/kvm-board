//! Per-net A*-graph endpoint augmentation.
//!
//! Helpers that decorate the routing visibility graph with extra nodes
//! near each net's pads before A* runs: pad-escape entries that drop
//! through stacked vias, radial access nodes around a pad, and offset
//! twin-via injections for diff-pair / coupled cases. Plus three pure
//! geometric query helpers used by the injection logic.

use crate::geometry::{CostModel, Point, Stackup};
use crate::obstacles::LayeredObstacles;
use crate::router::{padstack_clear_of_committed_routes, Route3D};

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
                    if obstacles.blocks_segment_on_layer_ignoring_pth(
                        p.x,
                        p.y,
                        other.x,
                        other.y,
                        layer,
                        Some(net_name),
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

pub(crate) fn endpoint_total_layer_edges(graph: &crate::vg_3d::ProductGraph, endpoint: u32) -> usize {
    if (endpoint as usize) >= graph.nodes.len() {
        return 0;
    }
    graph
        .layer_adj
        .iter()
        .map(|layer_adj| layer_adj[endpoint as usize].len())
        .sum()
}

pub(crate) fn point_clear_on_layer(
    net_name: &str,
    x: f64,
    y: f64,
    layer: u8,
    obstacles: &LayeredObstacles,
) -> bool {
    !obstacles
        .iter_on_layer(layer)
        .any(|obs| obs.net != net_name && obs.contains(x, y))
}

/// Pin-access oracle helper: given an endpoint, return the maximum free
/// distance (in mm) we can travel from `ep_pos` in direction `(dx, dy)` on
/// ANY routable layer before hitting a foreign-net obstacle.
///
/// Returns the distance to the nearest foreign-pad edge along the ray.
/// Used to skip access-node candidates that would land on a foreign pad
/// (e.g., J5 connector signal pin's neighbouring GND pad), which the prior
/// fixed-radii approach happily produced. A candidate is considered safe
/// if it sits at least `safety_mm` short of the nearest blocker on every
/// layer it could span as a via site.
pub(crate) fn endpoint_free_distance_along_dir(
    obstacles: &LayeredObstacles,
    net_name: &str,
    ep_x: f64,
    ep_y: f64,
    dx: f64,
    dy: f64,
    num_layers: usize,
    max_search_mm: f64,
) -> f64 {
    use crate::obstacles::LAYER_ALL;

    let step = 0.025_f64; // 25 µm probe cadence — finer than typical pad gaps
    let mut t = 0.0_f64;
    let mut nearest_blocker = f64::INFINITY;
    while t <= max_search_mm {
        t += step;
        let x = ep_x + dx * t;
        let y = ep_y + dy * t;
        // A via at this point spans every signal layer; reject the candidate
        // if any foreign-net pad on any layer (or LAYER_ALL) contains it.
        let mut blocked = false;
        for layer in 0..=num_layers {
            // Layer indices for obstacle iter; LAYER_ALL covered by 0 in the
            // existing iter_on_layer helper since LAYER_ALL obstacles match
            // any layer. Iterate signal layers explicitly.
            let layer_u8 = if layer == num_layers {
                LAYER_ALL
            } else {
                layer as u8
            };
            for obs in obstacles.iter_on_layer(layer_u8) {
                if obs.net == net_name {
                    continue;
                }
                // Skip non-pad obstacles for this oracle: tracks/vias are
                // the concern of the obstacle model during A*, not the
                // pad-access decision. Pad obstacles use the
                // `__pad_obstacle__` sentinel net prefix.
                if !obs.net.starts_with("__pad_obstacle__")
                    && !obs.net.starts_with("__pth_obstacle__")
                {
                    continue;
                }
                if obs.contains(x, y) {
                    blocked = true;
                    break;
                }
            }
            if blocked {
                break;
            }
        }
        if blocked {
            nearest_blocker = nearest_blocker.min(t);
            break;
        }
    }
    nearest_blocker
}

/// Lightweight precheck: does this endpoint sit in a row of foreign-net
/// pads (connector / header geometry)? Used at the access-node-injection
/// gate to ensure row-aware filtering runs even on dense PTH endpoints
/// that already have plenty of natural layer edges.
pub(crate) fn endpoint_is_in_foreign_row(
    obstacles: &LayeredObstacles,
    net_name: &str,
    ep_x: f64,
    ep_y: f64,
    num_layers: usize,
) -> bool {
    use crate::obstacles::LAYER_ALL;
    const NEIGHBOR_RADIUS_MM: f64 = 3.0;
    const COLLINEARITY_THRESHOLD: f64 = 4.0;

    let mut neighbour_offsets: Vec<(f64, f64)> = Vec::new();
    for layer in 0..=num_layers {
        let layer_u8 = if layer == num_layers {
            LAYER_ALL
        } else {
            layer as u8
        };
        for obs in obstacles.iter_on_layer(layer_u8) {
            if obs.net == net_name {
                continue;
            }
            if !obs.net.starts_with("__pad_obstacle__") {
                continue;
            }
            let cx = (obs.x_min + obs.x_max) * 0.5;
            let cy = (obs.y_min + obs.y_max) * 0.5;
            let dx = cx - ep_x;
            let dy = cy - ep_y;
            let d_sq = dx * dx + dy * dy;
            if d_sq <= NEIGHBOR_RADIUS_MM * NEIGHBOR_RADIUS_MM && d_sq > 1e-6 {
                neighbour_offsets.push((dx, dy));
            }
        }
    }
    // Connector rows have 2-4 neighbours within a few mm; BGA pads have
    // 5+ in a 2D grid. Excluding the dense case prevents row-axis
    // detection from over-restricting BGA escape routes (which legitimately
    // need many access directions, not just perpendicular to one row).
    if neighbour_offsets.len() < 2 || neighbour_offsets.len() > 4 {
        return false;
    }
    let (mut sxx, mut syy, mut sxy) = (0.0_f64, 0.0_f64, 0.0_f64);
    for &(dx, dy) in &neighbour_offsets {
        sxx += dx * dx;
        syy += dy * dy;
        sxy += dx * dy;
    }
    let trace = sxx + syy;
    let disc = ((sxx - syy).powi(2) + 4.0 * sxy * sxy).max(0.0).sqrt();
    let lam_major = (trace + disc) * 0.5;
    let lam_minor = (trace - disc) * 0.5;
    lam_major > 0.0 && lam_minor > 0.0 && lam_major / lam_minor.max(1e-9) >= COLLINEARITY_THRESHOLD
}

pub(crate) fn inject_endpoint_access_nodes(
    graph: &mut crate::vg_3d::ProductGraph,
    cost_model: &CostModel,
    obstacles: &LayeredObstacles,
    net_name: &str,
    endpoint: u32,
) -> usize {
    use crate::vg_3d::LayerEdge;

    if (endpoint as usize) >= graph.nodes.len() {
        return 0;
    }

    // Adaptive radii: the oracle decides per-direction how far is safe before
    // hitting a foreign pad. Each candidate must (a) not land on a foreign
    // pad on any spanned layer and (b) sit at least `SAFETY_MARGIN_MM` short
    // of the nearest blocker so a via at the access point still has room.
    //
    // Oracle v3 (2026-04-28): added the two short radii (0.15, 0.22 mm) so
    // the BGA-corner case has access nodes that stay inside the pad's own
    // copper area. The longer radii fail the EP→candidate segment check when
    // the candidate crosses into a neighbour's inflated clearance bbox; the
    // short radii sit inside the pad keepout and clear because the EP's own
    // pad is same-net (skipped). They bridge EP to the longer-radius
    // candidates that connect to the rest of the visibility graph (both lie
    // on the same octilinear ray from EP, so the standard candidate-to-other
    // link makes them visible to each other). Diagnostic case: AVDD12_FILT
    // pin 1 at (24.481,46.175) reported `0 layer_edges, 2 via_edges` even
    // though 37 access nodes were "added" — none had a back-edge to EP.
    const ACCESS_RADII_MM: [f64; 8] = [0.15, 0.22, 0.30, 0.45, 0.65, 0.90, 1.25, 1.75];
    const SAFETY_MARGIN_MM: f64 = 0.075;
    const MAX_RAY_MM: f64 = 2.5;
    const SQRT_1_2: f64 = std::f64::consts::FRAC_1_SQRT_2;
    const ACCESS_DIRS: [(f64, f64); 8] = [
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

    // Precompute per-direction free distance once per endpoint. This is the
    // pin-access oracle: only generate access nodes in directions where the
    // ray from the pad clears foreign pads on every spanned layer.
    let mut free_dist: [f64; 8] = [f64::INFINITY; 8];
    for (i, &(dx, dy)) in ACCESS_DIRS.iter().enumerate() {
        free_dist[i] = endpoint_free_distance_along_dir(
            obstacles,
            net_name,
            ep_pos.x,
            ep_pos.y,
            dx,
            dy,
            num_layers,
            MAX_RAY_MM,
        );
    }

    // Connector-row detection. If two or more foreign-net pads sit close to
    // this endpoint and lie roughly collinear, this is a connector or
    // header pin. Any access direction that runs ALONG the row would force
    // an approach trace through the neighbouring pads, even when the
    // access node itself is technically clear. Restrict access directions
    // to those whose component perpendicular to the row dominates.
    //
    // Detection: PCA on the offset vectors of foreign-net __pad_obstacle__
    // entries within NEIGHBOR_RADIUS_MM. If the principal eigenvector is
    // strong enough (variance ratio > collinearity threshold), it's a row.
    const NEIGHBOR_RADIUS_MM: f64 = 3.0;
    const COLLINEARITY_THRESHOLD: f64 = 4.0; // major-axis variance >= 4x minor
    const ROW_PROJECTION_LIMIT: f64 = 0.6; // |dot| <= 0.6 → mostly perpendicular
    let row_axis: Option<(f64, f64)> = {
        use crate::obstacles::LAYER_ALL;
        let mut neighbour_offsets: Vec<(f64, f64)> = Vec::new();
        for layer in 0..=num_layers {
            let layer_u8 = if layer == num_layers {
                LAYER_ALL
            } else {
                layer as u8
            };
            for obs in obstacles.iter_on_layer(layer_u8) {
                if obs.net == net_name {
                    continue;
                }
                if !obs.net.starts_with("__pad_obstacle__")
                    && !obs.net.starts_with("__pth_obstacle__")
                {
                    continue;
                }
                let cx = (obs.x_min + obs.x_max) * 0.5;
                let cy = (obs.y_min + obs.y_max) * 0.5;
                let dx = cx - ep_pos.x;
                let dy = cy - ep_pos.y;
                let d_sq = dx * dx + dy * dy;
                if d_sq <= NEIGHBOR_RADIUS_MM * NEIGHBOR_RADIUS_MM && d_sq > 1e-6 {
                    neighbour_offsets.push((dx, dy));
                }
            }
        }
        if neighbour_offsets.len() < 2 || neighbour_offsets.len() > 4 {
            None
        } else {
            // 2x2 covariance matrix of neighbour offsets (mean-centred is
            // not necessary because we want the row PASSING THROUGH this
            // pad, so origin is the natural centre).
            let (mut sxx, mut syy, mut sxy) = (0.0_f64, 0.0_f64, 0.0_f64);
            for &(dx, dy) in &neighbour_offsets {
                sxx += dx * dx;
                syy += dy * dy;
                sxy += dx * dy;
            }
            // Eigenvalues of [[sxx,sxy],[sxy,syy]]: (trace ± sqrt(disc)) / 2
            let trace = sxx + syy;
            let disc = ((sxx - syy).powi(2) + 4.0 * sxy * sxy).max(0.0).sqrt();
            let lam_major = (trace + disc) * 0.5;
            let lam_minor = (trace - disc) * 0.5;
            if lam_major <= 0.0 || lam_minor <= 0.0
                || lam_major / lam_minor.max(1e-9) < COLLINEARITY_THRESHOLD
            {
                None
            } else {
                // Major eigenvector. For [[a,b],[b,c]] with eigenvalue lam,
                // (a-lam, b)·v = 0 → v ∝ (b, lam-a) (when b != 0), or
                // (1, 0) if matrix is already diagonal and a is the larger.
                let (vx, vy) = if sxy.abs() > 1e-9 {
                    let mut vx = sxy;
                    let mut vy = lam_major - sxx;
                    let n = (vx * vx + vy * vy).sqrt().max(1e-12);
                    vx /= n;
                    vy /= n;
                    (vx, vy)
                } else if sxx >= syy {
                    (1.0_f64, 0.0)
                } else {
                    (0.0, 1.0_f64)
                };
                Some((vx, vy))
            }
        }
    };
    if let Some((rx, ry)) = row_axis {
        eprintln!(
            "    pin-access oracle: {} endpoint {} detected row axis ({:.2},{:.2}) — restricting access to perpendicular directions",
            net_name, endpoint, rx, ry
        );
    }

    for radius in ACCESS_RADII_MM {
        for (dir_i, (dx, dy)) in ACCESS_DIRS.iter().copied().enumerate() {
            // Oracle filter: refuse a candidate that would sit beyond this
            // direction's free distance (minus a safety margin so the via
            // body itself doesn't intrude on the foreign pad).
            if radius >= free_dist[dir_i] - SAFETY_MARGIN_MM {
                continue;
            }
            // Connector-row filter: when this endpoint is in a row of
            // foreign pads (e.g. J5 header signal pin between adjacent
            // GND pins), reject access directions that run ALONG the row.
            // An access node along the row is technically clear at its
            // own position, but ANY approach trace from middle-board to
            // it must cross neighbouring pads. Restrict to perpendicular.
            if let Some((rx, ry)) = row_axis {
                let proj = (dx * rx + dy * ry).abs();
                if proj > ROW_PROJECTION_LIMIT {
                    continue;
                }
            }
            let p = Point::new(ep_pos.x + dx * radius, ep_pos.y + dy * radius);
            let key = (
                (p.x * NODE_QUANT).round() as i64,
                (p.y * NODE_QUANT).round() as i64,
            );
            if !seen.insert(key) {
                continue;
            }

            let new_idx = graph.nodes.len() as u32;
            let mut per_layer_edges: Vec<Vec<(u32, f64)>> = vec![Vec::new(); num_layers];
            for layer in 0..num_layers {
                let layer_u8 = layer as u8;
                if !point_clear_on_layer(net_name, p.x, p.y, layer_u8, obstacles) {
                    continue;
                }
                let layer_mult = cost_model.layer_trace_cost[layer];

                if !obstacles.blocks_segment_on_layer_ignoring_pth(
                    ep_pos.x,
                    ep_pos.y,
                    p.x,
                    p.y,
                    layer_u8,
                    Some(net_name),
                ) {
                    per_layer_edges[layer].push((endpoint, radius * layer_mult));
                }

                for other_idx in 0..graph.nodes.len() {
                    let other = graph.nodes[other_idx];
                    if !crate::vg_3d::is_octilinear(p, other, 0.5) {
                        continue;
                    }
                    if obstacles.blocks_segment_on_layer_ignoring_pth(
                        p.x,
                        p.y,
                        other.x,
                        other.y,
                        layer_u8,
                        Some(net_name),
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
                    graph.layer_adj[layer][other_idx as usize]
                        .push(LayerEdge { to: new_idx, cost });
                }
            }
            added += 1;
        }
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
        let phantom_clear = if via_keepout_radius > 0.0 {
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
                        let t = (((ep_pos.x - seg.a.0) * dx + (ep_pos.y - seg.a.1) * dy) / len_sq)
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
            let micro_clear = {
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
                            let t = (((ep_pos.x - seg.a.0) * dx + (ep_pos.y - seg.a.1) * dy)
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
            let access_nodes =
                inject_endpoint_access_nodes(graph, cost_model, obstacles, net_name, endpoint);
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
                // Phase 1 Task 1.4: require visibility along the escape
                // segment, ignoring PTH all-layer obstacles (the router
                // models escape through the plated hole). This prevents
                // unlimited-range bypass edges that caused shorts across
                // foreign signal traces in the BGA area while still
                // allowing short stubs from surrounded PTH pads.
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
