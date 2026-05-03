//! Testable pre-routing planning decisions.
//!
//! This module intentionally does not mutate the visibility graph. It answers
//! which endpoint access candidates should exist; endpoint injection turns the
//! plan into graph nodes and edges.

use crate::geometry::{Point, Stackup};
use crate::obstacles::{obstacle_matches_ignore_net, LayeredObstacles, LAYER_ALL};
use crate::vg_3d::ProductGraph;

pub(crate) const ACCESS_RADII_MM: [f64; 8] = [0.15, 0.22, 0.30, 0.45, 0.65, 0.90, 1.25, 1.75];
pub(crate) const SAFETY_MARGIN_MM: f64 = 0.075;
pub(crate) const MAX_RAY_MM: f64 = 2.5;
pub(crate) const ROW_PROJECTION_LIMIT: f64 = 0.6;
const NEIGHBOR_RADIUS_MM: f64 = 3.0;
const COLLINEARITY_THRESHOLD: f64 = 4.0;
const ROW_STRIP_MAX_PERP_MM: f64 = 0.20;
const SQRT_1_2: f64 = std::f64::consts::FRAC_1_SQRT_2;
pub(crate) const ACCESS_DIRS: [(f64, f64); 8] = [
    (1.0, 0.0),
    (-1.0, 0.0),
    (0.0, 1.0),
    (0.0, -1.0),
    (SQRT_1_2, SQRT_1_2),
    (SQRT_1_2, -SQRT_1_2),
    (-SQRT_1_2, SQRT_1_2),
    (-SQRT_1_2, -SQRT_1_2),
];

#[derive(Debug, Clone)]
pub(crate) struct PlannedAccessVia {
    pub padstack_idx: u32,
    pub from_layer: u8,
    pub to_layer: u8,
}

#[derive(Debug, Clone)]
pub(crate) struct EndpointAccessCandidate {
    pub point: Point,
    pub radius_mm: f64,
    #[cfg(test)]
    pub direction: (f64, f64),
    pub clear_layers: Vec<u8>,
    pub endpoint_edge_layers: Vec<u8>,
    pub via_edges: Vec<PlannedAccessVia>,
}

#[derive(Debug, Clone)]
pub(crate) struct EndpointAccessPlan {
    pub row_axis: Option<(f64, f64)>,
    pub candidates: Vec<EndpointAccessCandidate>,
}

pub(crate) fn plan_endpoint_access(
    graph: &ProductGraph,
    obstacles: &LayeredObstacles,
    net_name: &str,
    endpoint: u32,
    stackup: Option<&Stackup>,
) -> EndpointAccessPlan {
    if (endpoint as usize) >= graph.nodes.len() {
        return EndpointAccessPlan {
            row_axis: None,
            candidates: Vec::new(),
        };
    }

    const NODE_QUANT: f64 = 10_000.0;
    let num_layers = graph.num_layers();
    let ep_pos = graph.nodes[endpoint as usize];
    let row_axis = detect_endpoint_row_axis(obstacles, net_name, ep_pos.x, ep_pos.y, num_layers);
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
    let mut free_dist_by_layer = vec![[f64::INFINITY; ACCESS_DIRS.len()]; num_layers];
    for (layer, free_dist) in free_dist_by_layer.iter_mut().enumerate() {
        for (i, &(dx, dy)) in ACCESS_DIRS.iter().enumerate() {
            free_dist[i] = endpoint_free_distance_along_dir_on_layer(
                obstacles,
                net_name,
                ep_pos.x,
                ep_pos.y,
                dx,
                dy,
                layer as u8,
                MAX_RAY_MM,
            );
        }
    }

    let mut candidates = Vec::new();
    for radius in ACCESS_RADII_MM {
        for (dir_i, (dx, dy)) in ACCESS_DIRS.iter().copied().enumerate() {
            if let Some((rx, ry)) = row_axis {
                let proj = (dx * rx + dy * ry).abs();
                if proj > ROW_PROJECTION_LIMIT {
                    continue;
                }
            }
            let point = Point::new(ep_pos.x + dx * radius, ep_pos.y + dy * radius);
            let key = (
                (point.x * NODE_QUANT).round() as i64,
                (point.y * NODE_QUANT).round() as i64,
            );
            if !seen.insert(key) {
                continue;
            }

            let mut clear_layers = Vec::new();
            let mut endpoint_edge_layers = Vec::new();
            for layer in 0..num_layers {
                let layer = layer as u8;
                if radius >= free_dist_by_layer[layer as usize][dir_i] - SAFETY_MARGIN_MM {
                    continue;
                }
                if !point_clear_on_layer(net_name, point.x, point.y, layer, obstacles) {
                    continue;
                }
                clear_layers.push(layer);
                if !obstacles.blocks_segment_on_layer_ignoring_pth(
                    ep_pos.x,
                    ep_pos.y,
                    point.x,
                    point.y,
                    layer,
                    Some(net_name),
                ) {
                    endpoint_edge_layers.push(layer);
                }
            }
            if clear_layers.is_empty() {
                continue;
            }
            candidates.push(EndpointAccessCandidate {
                point,
                radius_mm: radius,
                #[cfg(test)]
                direction: (dx, dy),
                clear_layers,
                endpoint_edge_layers,
                via_edges: plan_access_via_edges(point, obstacles, net_name, stackup),
            });
        }
    }

    EndpointAccessPlan {
        row_axis,
        candidates,
    }
}

fn plan_access_via_edges(
    point: Point,
    obstacles: &LayeredObstacles,
    net_name: &str,
    stackup: Option<&Stackup>,
) -> Vec<PlannedAccessVia> {
    let Some(stackup) = stackup else {
        return Vec::new();
    };
    let mut edges = Vec::new();
    for (padstack_idx, padstack) in stackup.padstacks.iter().enumerate() {
        if !obstacles.via_fits_at(point.x, point.y, padstack, Some(net_name)) {
            continue;
        }
        let lo = padstack.from_layer.min(padstack.to_layer);
        let hi = padstack
            .from_layer
            .max(padstack.to_layer)
            .min(stackup.num_layers.saturating_sub(1) as u8);
        if lo >= stackup.num_layers as u8 {
            continue;
        }
        for from_layer in lo..=hi {
            for to_layer in lo..=hi {
                if from_layer == to_layer {
                    continue;
                }
                edges.push(PlannedAccessVia {
                    padstack_idx: padstack_idx as u32,
                    from_layer,
                    to_layer,
                });
            }
        }
    }
    edges
}

pub(crate) fn endpoint_is_in_foreign_row(
    obstacles: &LayeredObstacles,
    net_name: &str,
    ep_x: f64,
    ep_y: f64,
    num_layers: usize,
) -> bool {
    detect_endpoint_row_axis(obstacles, net_name, ep_x, ep_y, num_layers).is_some()
}

pub(crate) fn endpoint_free_distance_along_dir_on_layer(
    obstacles: &LayeredObstacles,
    net_name: &str,
    ep_x: f64,
    ep_y: f64,
    dx: f64,
    dy: f64,
    layer: u8,
    max_search_mm: f64,
) -> f64 {
    let step = 0.025_f64;
    let mut t = 0.0_f64;
    while t <= max_search_mm {
        t += step;
        let x = ep_x + dx * t;
        let y = ep_y + dy * t;
        for obs in obstacles.iter_on_layer(layer) {
            if obstacle_matches_ignore_net(&obs.net, Some(net_name)) {
                continue;
            }
            if !obs.net.starts_with("__pad_obstacle__") && !obs.net.starts_with("__pth_obstacle__")
            {
                continue;
            }
            if obs.contains(x, y) {
                return t;
            }
        }
    }
    f64::INFINITY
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
        .any(|obs| !obstacle_matches_ignore_net(&obs.net, Some(net_name)) && obs.contains(x, y))
}

fn detect_endpoint_row_axis(
    obstacles: &LayeredObstacles,
    net_name: &str,
    ep_x: f64,
    ep_y: f64,
    num_layers: usize,
) -> Option<(f64, f64)> {
    let mut neighbour_offsets: Vec<(f64, f64)> = Vec::new();
    for obs in obstacles.all_obstacles() {
        if obs.layer != LAYER_ALL && (obs.layer as usize) >= num_layers {
            continue;
        }
        if obstacle_matches_ignore_net(&obs.net, Some(net_name)) {
            continue;
        }
        if !obs.net.starts_with("__pad_obstacle__") && !obs.net.starts_with("__pth_obstacle__") {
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
    if neighbour_offsets.len() < 2 {
        return None;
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
    if lam_major <= 0.0 || lam_major / lam_minor.max(1e-9) < COLLINEARITY_THRESHOLD {
        return None;
    }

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
    let max_perp = neighbour_offsets
        .iter()
        .map(|&(dx, dy)| (dx * -vy + dy * vx).abs())
        .fold(0.0_f64, f64::max);
    if max_perp > ROW_STRIP_MAX_PERP_MM {
        return None;
    }
    Some((vx, vy))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::obstacles::{LayeredObstacles, Obstacle, LAYER_ALL};
    use crate::vg_3d::ProductGraph;

    fn graph_with_endpoint_at_origin(num_layers: usize) -> ProductGraph {
        let mut graph = ProductGraph::with_num_layers(num_layers);
        graph.nodes = vec![Point::new(0.0, 0.0), Point::new(4.0, 0.0)];
        graph.layer_adj = (0..num_layers)
            .map(|_| vec![Vec::new(), Vec::new()])
            .collect();
        graph
    }

    fn endpoint_is_starved(graph: &ProductGraph, endpoint: u32) -> bool {
        graph
            .layer_adj
            .iter()
            .map(|layer_adj| layer_adj[endpoint as usize].len())
            .sum::<usize>()
            < 4
    }

    #[test]
    fn plans_offset_access_for_starved_endpoint() {
        let graph = graph_with_endpoint_at_origin(2);
        let obstacles = LayeredObstacles::with_num_layers(2, Vec::new());

        let plan = plan_endpoint_access(&graph, &obstacles, "N1", 0, None);

        assert!(endpoint_is_starved(&graph, 0));
        assert!(
            !plan.candidates.is_empty(),
            "starved endpoint should get explicit planned access candidates"
        );
        assert!(
            plan.candidates
                .iter()
                .any(|candidate| !candidate.endpoint_edge_layers.is_empty()),
            "at least one planned candidate should connect back to the endpoint"
        );
    }

    #[test]
    fn connector_row_plan_rejects_row_axis_candidates() {
        let graph = graph_with_endpoint_at_origin(1);
        let obstacles = LayeredObstacles::with_num_layers(
            1,
            vec![
                Obstacle::from_pad(-1.0, 0.0, 0.25, 0.25, 0.05, "__pad_obstacle__LEFT", 0),
                Obstacle::from_pad(1.0, 0.0, 0.25, 0.25, 0.05, "__pad_obstacle__RIGHT", 0),
            ],
        );

        let plan = plan_endpoint_access(&graph, &obstacles, "N1", 0, None);

        assert!(plan.row_axis.is_some(), "connector row should be detected");
        assert!(
            plan.candidates
                .iter()
                .any(|candidate| candidate.direction.1.abs() > candidate.direction.0.abs()),
            "perpendicular row escapes should be planned"
        );
        assert!(
            plan.candidates
                .iter()
                .all(|candidate| candidate.direction.0.abs() <= 0.6),
            "row-axis candidates should be filtered out: {:?}",
            plan.candidates
        );
    }

    #[test]
    fn dense_connector_row_still_detects_row_axis() {
        let mut graph = ProductGraph::with_num_layers(4);
        graph.nodes = vec![Point::new(22.79, 13.995), Point::new(39.4045, 47.8745)];
        graph.layer_adj = (0..4).map(|_| vec![Vec::new(), Vec::new()]).collect();
        let obstacles = LayeredObstacles::with_num_layers(
            4,
            vec![
                Obstacle::from_pad(20.29, 13.995, 0.15, 0.95, 0.0, "__pad_obstacle__HDMICP", 0),
                Obstacle::from_pad(20.79, 13.995, 0.15, 0.95, 0.0, "__pad_obstacle__GND", 0),
                Obstacle::from_pad(21.29, 13.995, 0.15, 0.95, 0.0, "__pad_obstacle__HDMICN", 0),
                Obstacle::from_pad(21.79, 13.995, 0.15, 0.95, 0.0, "__pad_obstacle__CEC", 0),
                Obstacle::from_pad(
                    22.29,
                    13.995,
                    0.15,
                    0.95,
                    0.0,
                    "__pad_obstacle__unconnected-(J6-Pad14)",
                    0,
                ),
                Obstacle::from_pad(23.29, 13.995, 0.15, 0.95, 0.0, "__pad_obstacle__DDC_SDA", 0),
                Obstacle::from_pad(23.79, 13.995, 0.15, 0.95, 0.0, "__pad_obstacle__GND", 0),
                Obstacle::from_pad(24.29, 13.995, 0.15, 0.95, 0.0, "__pad_obstacle__+5V", 0),
                Obstacle::from_pad(
                    27.79,
                    12.995,
                    0.9,
                    0.9,
                    0.0,
                    "__pth_obstacle__J6_SH",
                    LAYER_ALL,
                ),
            ],
        );

        let plan = plan_endpoint_access(&graph, &obstacles, "DDC_SCL", 0, None);

        let (rx, ry) = plan
            .row_axis
            .expect("dense connector pad row should still be detected");
        assert!(
            rx.abs() > 0.9 && ry.abs() < 0.2,
            "row axis should follow the connector row: ({rx:.3}, {ry:.3})"
        );
        assert!(
            plan.candidates
                .iter()
                .any(|candidate| candidate.endpoint_edge_layers.contains(&0)
                    && candidate.direction.1.abs() > candidate.direction.0.abs()),
            "dense row should still plan a perpendicular layer-0 access candidate: {:?}",
            plan.candidates
        );
        assert!(
            plan.candidates
                .iter()
                .all(|candidate| candidate.direction.0.abs() <= ROW_PROJECTION_LIMIT),
            "dense row should reject along-row access candidates: {:?}",
            plan.candidates
        );
    }

    #[test]
    fn own_pseudo_pad_does_not_starve_hdmi_connector_endpoint_access() {
        let mut graph = ProductGraph::with_num_layers(4);
        graph.nodes = vec![Point::new(21.29, 13.995), Point::new(38.9045, 45.3745)];
        graph.layer_adj = (0..4).map(|_| vec![Vec::new(), Vec::new()]).collect();
        let obstacles = LayeredObstacles::with_num_layers(
            4,
            vec![
                Obstacle::from_pad(20.29, 13.995, 0.15, 0.95, 0.0, "__pad_obstacle__HDMICP", 0),
                Obstacle::from_pad(20.79, 13.995, 0.15, 0.95, 0.0, "__pad_obstacle__GND", 0),
                Obstacle::from_pad(21.29, 13.995, 0.15, 0.95, 0.0, "__pad_obstacle__HDMICN", 0),
                Obstacle::from_pad(21.79, 13.995, 0.15, 0.95, 0.0, "__pad_obstacle__CEC", 0),
            ],
        );

        let plan = plan_endpoint_access(&graph, &obstacles, "HDMICN", 0, None);

        assert!(
            plan.candidates
                .iter()
                .any(|candidate| candidate.endpoint_edge_layers.contains(&0)),
            "own __pad_obstacle__HDMICN should not block edge back to endpoint: {:?}",
            plan.candidates
        );
    }

    #[test]
    fn bga_corner_grid_does_not_look_like_connector_row() {
        let graph = graph_with_endpoint_at_origin(4);
        let obstacles = LayeredObstacles::with_num_layers(
            4,
            vec![
                Obstacle::from_pad(0.5, 0.0, 0.25, 0.25, 0.05, "__pad_obstacle__BGA_A2", 0),
                Obstacle::from_pad(1.0, 0.0, 0.25, 0.25, 0.05, "__pad_obstacle__BGA_A3", 0),
                Obstacle::from_pad(0.0, 0.5, 0.25, 0.25, 0.05, "__pad_obstacle__BGA_B1", 0),
                Obstacle::from_pad(0.5, 0.5, 0.25, 0.25, 0.05, "__pad_obstacle__BGA_B2", 0),
                Obstacle::from_pad(1.0, 0.5, 0.25, 0.25, 0.05, "__pad_obstacle__BGA_B3", 0),
                Obstacle::from_pad(0.0, 1.0, 0.25, 0.25, 0.05, "__pad_obstacle__BGA_C1", 0),
                Obstacle::from_pad(0.5, 1.0, 0.25, 0.25, 0.05, "__pad_obstacle__BGA_C2", 0),
                Obstacle::from_pad(1.0, 1.0, 0.25, 0.25, 0.05, "__pad_obstacle__BGA_C3", 0),
            ],
        );

        let plan = plan_endpoint_access(&graph, &obstacles, "BGA_A1_NET", 0, None);

        assert!(
            plan.row_axis.is_none(),
            "BGA grid/corner must not be treated as a one-dimensional connector row: {:?}",
            plan.row_axis
        );
    }

    #[test]
    fn inner_layer_bga_escape_can_egress_under_top_only_neighbor_pad() {
        let mut graph = ProductGraph::with_num_layers(2);
        graph.nodes = vec![Point::with_layer(0.0, 0.0, 1), Point::new(4.0, 0.0)];
        graph.layer_adj = (0..2).map(|_| vec![Vec::new(), Vec::new()]).collect();
        let obstacles = LayeredObstacles::with_num_layers(
            2,
            vec![Obstacle::from_pad(
                0.30,
                0.0,
                0.08,
                0.08,
                0.0,
                "__pad_obstacle__TOP_ONLY_BGA_NEIGHBOR",
                0,
            )],
        );

        let plan = plan_endpoint_access(&graph, &obstacles, "ESCAPED_BGA_NET", 0, None);

        assert!(
            plan.candidates.iter().any(|candidate| {
                candidate.direction.0 > 0.9
                    && candidate.direction.1.abs() < 1e-9
                    && candidate.radius_mm >= 0.30
                    && candidate.clear_layers.contains(&1)
                    && candidate.endpoint_edge_layers.contains(&1)
            }),
            "In1 escape should retain same-layer +x egress under a top-only BGA pad: {:?}",
            plan.candidates
        );
    }

    #[test]
    fn planned_access_includes_legal_offset_via_edges() {
        let graph = graph_with_endpoint_at_origin(4);
        let obstacles = LayeredObstacles::with_num_layers(4, Vec::new());
        let stackup = Stackup::synthetic_4layer();

        let plan = plan_endpoint_access(&graph, &obstacles, "N1", 0, Some(&stackup));

        let via_edges: Vec<_> = plan
            .candidates
            .iter()
            .flat_map(|candidate| candidate.via_edges.iter())
            .collect();
        assert!(
            via_edges
                .iter()
                .any(|edge| edge.from_layer == 0 && edge.to_layer == 1),
            "planned access should include a legal top-to-inner via transition"
        );
        assert!(
            via_edges.iter().any(|edge| edge.padstack_idx == 0),
            "smallest BGA microvia padstack should be represented in the plan"
        );
    }
}
