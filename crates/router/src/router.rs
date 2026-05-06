use crate::collision_sweeps::*;
use crate::patch_hints::*;

pub use crate::blocker_oracle::*;
pub use crate::routing_types::*;

pub use crate::bga_fanout::{
    bga_escape_offset_site_reservation_obstacles, bga_escape_site_reservation_obstacles,
    bga_fanout_pass, pin_access_v3_offset_candidates, substitute_multiball_escape_pins, BgaEscape,
    BgaFanoutResult,
};
pub use crate::coupled_pair::{route_coupled_pair_3d, CoupledRoute};
pub use crate::mst::rectilinear_mst_edges;
pub use crate::net_component_patch::{
    apply_net_component_patch_hints_excluding,
    apply_net_component_patch_hints_excluding_with_physical_layers, drop_orphan_via_hints,
};
pub use crate::offset_twin::offset_twin;
pub use crate::patch_hints::{
    apply_direct_patch_hints, apply_direct_patch_hints_exact_gated_with_physical_layers,
    apply_direct_patch_hints_exact_gated_with_physical_layers_and_ignored_failures,
    apply_direct_patch_hints_with_physical_layers,
    apply_direct_patch_hints_with_physical_layers_and_ignored_failures, apply_guided_patch_hints,
};
pub use crate::rescue::{drop_short_hint_tracks, drop_short_hint_vias};
pub(crate) use crate::route_one_net::{
    padstack_clear_of_committed_routes, route_one_net_3d_with_locks_internal,
};
pub use crate::route_one_net::{route_one_net_3d, route_one_net_3d_with_locks};

impl NetFragmentIndex {
    pub(crate) fn from_routing_result(result: &RoutingResult, config: &RoutingConfig) -> Self {
        let mut index = NetFragmentIndex::default();
        for via in &result.vias {
            for layer in via_signal_layers(via, 255, &config.stackup) {
                index.push_fragment(
                    &via.net_name,
                    GuidedRescueTargetKind::Via,
                    (via.x, via.y, layer),
                    "via",
                );
            }
        }

        for route in &result.routes {
            let Some(layer) = signal_layer_index(&config.stackup, &route.layer) else {
                continue;
            };
            if let Some(point) = route.points.first().copied() {
                index.push_fragment(
                    &route.net_name,
                    GuidedRescueTargetKind::Track,
                    (point.0, point.1, layer),
                    "track-end",
                );
            }
            if let Some(point) = route.points.last().copied() {
                index.push_fragment(
                    &route.net_name,
                    GuidedRescueTargetKind::Track,
                    (point.0, point.1, layer),
                    "track-end",
                );
            }
            for window in route.points.windows(2) {
                index.push_segment(&route.net_name, window[0], window[1], layer);
            }
        }

        index
    }
}

pub use crate::route_all::{
    route_all_nets_3d, route_all_nets_3d_with_overrides,
    route_all_nets_3d_with_overrides_and_suppression,
};
pub(crate) use crate::routing_flags::*;
pub(crate) use crate::routing_result::*;
pub(crate) fn signal_layer_index(
    stackup: &crate::geometry::Stackup,
    layer_name: &str,
) -> Option<u8> {
    stackup
        .layer_names
        .iter()
        .position(|name| name == layer_name)
        .map(|idx| idx as u8)
}

pub(crate) fn effective_trace_width_for_net(config: &RoutingConfig, net_name: &str) -> f64 {
    if is_power_net(net_name) {
        config.power_trace_width
    } else {
        config.trace_width
    }
}

pub(crate) fn via_span_layer_indices(
    stackup: &crate::geometry::Stackup,
    top: &str,
    bot: &str,
) -> Vec<u8> {
    let Some(a) = stackup.layer_names.iter().position(|name| name == top) else {
        return Vec::new();
    };
    let Some(b) = stackup.layer_names.iter().position(|name| name == bot) else {
        return Vec::new();
    };
    let lo = a.min(b);
    let hi = a.max(b);
    (lo..=hi).map(|idx| idx as u8).collect()
}

pub(crate) fn via_span_signal_layer_indices(
    signal_stackup: &crate::geometry::Stackup,
    physical_layers: &[String],
    top: &str,
    bot: &str,
) -> Vec<u8> {
    let Some(a) = physical_layers.iter().position(|name| name == top) else {
        return via_span_layer_indices(signal_stackup, top, bot);
    };
    let Some(b) = physical_layers.iter().position(|name| name == bot) else {
        return via_span_layer_indices(signal_stackup, top, bot);
    };
    let lo = a.min(b);
    let hi = a.max(b);
    let mut out = Vec::new();
    for layer_name in &physical_layers[lo..=hi] {
        if let Some(signal_idx) = signal_layer_index(signal_stackup, layer_name) {
            if !out.contains(&signal_idx) {
                out.push(signal_idx);
            }
        }
    }
    out
}

pub(crate) fn committed_routes_from_result(
    result: &RoutingResult,
    config: &RoutingConfig,
    exclude_net: &str,
) -> Vec<Route3D> {
    let mut routes: Vec<Route3D> = result
        .routes
        .iter()
        .filter_map(|route| {
            if route.net_name == exclude_net {
                return None;
            }
            let layer = signal_layer_index(&config.stackup, &route.layer)?;
            let segments: Vec<Segment3D> = route
                .points
                .windows(2)
                .map(|window| Segment3D {
                    a: window[0],
                    b: window[1],
                    layer,
                })
                .collect();
            if segments.is_empty() {
                None
            } else {
                Some(Route3D {
                    net_name: route.net_name.clone(),
                    segments,
                    width: route.width,
                })
            }
        })
        .collect();
    routes.sort_by(|a, b| a.net_name.cmp(&b.net_name));
    routes
}

pub(crate) fn plane_access_history_seed(
    access_plan: &crate::power_vias::PowerAccessPlan,
    stackup: &crate::geometry::Stackup,
    physical_layers: Option<&[String]>,
    cell_size: f64,
    radius_mm: f64,
    strength: f64,
) -> Vec<(u8, i16, i16, f64)> {
    if strength <= 0.0 || cell_size <= 0.0 {
        return Vec::new();
    }
    let outer_top = stackup.layer_names.first();
    let outer_bot = stackup.layer_names.last();
    let radius = radius_mm.max(cell_size * 0.5);
    let cells = (radius / cell_size).ceil() as i16;
    let mut seeded: std::collections::HashMap<(u8, i16, i16), f64> =
        std::collections::HashMap::new();

    for sites in access_plan.by_pad.values() {
        for site in sites {
            let cx = (site.x / cell_size).floor() as i16;
            let cy = (site.y / cell_size).floor() as i16;
            for (top, bot) in &site.via_layers {
                let span_layers = physical_layers
                    .map(|layers| via_span_signal_layer_indices(stackup, layers, top, bot))
                    .unwrap_or_else(|| via_span_layer_indices(stackup, top, bot));
                for layer_idx in span_layers {
                    let Some(layer_name) = stackup.layer_names.get(layer_idx as usize) else {
                        continue;
                    };
                    if Some(layer_name) == outer_top || Some(layer_name) == outer_bot {
                        continue;
                    }
                    for dx in -cells..=cells {
                        for dy in -cells..=cells {
                            let dist = ((dx as f64 * cell_size).powi(2)
                                + (dy as f64 * cell_size).powi(2))
                            .sqrt();
                            if dist > radius {
                                continue;
                            }
                            let taper = 1.0 - dist / (radius + 1e-9);
                            *seeded.entry((layer_idx, cx + dx, cy + dy)).or_insert(0.0) +=
                                strength * taper.max(0.15);
                        }
                    }
                }
            }
        }
    }

    let mut out: Vec<_> = seeded
        .into_iter()
        .map(|((layer, x, y), cost)| (layer, x, y, cost))
        .collect();
    out.sort_by(|a, b| (a.0, a.1, a.2).cmp(&(b.0, b.1, b.2)));
    out
}

pub(crate) fn escape_site_avoid_obstacles(
    config: &RoutingConfig,
) -> Vec<crate::obstacles::Obstacle> {
    const ESCAPE_SITE_QUANT: f64 = 10_000.0;

    let mut seen = std::collections::HashSet::new();
    let mut obstacles = Vec::new();
    for hint in &config.escape_site_avoid_hints {
        let radius = hint.radius_mm.max(0.01);
        let layer = if (hint.location.2 as usize) < config.stackup.num_layers {
            hint.location.2
        } else {
            crate::obstacles::LAYER_ALL
        };
        let key = (
            (hint.location.0 * ESCAPE_SITE_QUANT).round() as i64,
            (hint.location.1 * ESCAPE_SITE_QUANT).round() as i64,
            layer,
            (radius * ESCAPE_SITE_QUANT).round() as i64,
        );
        if !seen.insert(key) {
            continue;
        }
        obstacles.push(crate::obstacles::Obstacle::from_pad(
            hint.location.0,
            hint.location.1,
            radius,
            radius,
            0.0,
            &format!("__escape_avoid__{}", hint.net_name),
            layer,
        ));
    }
    obstacles
}

#[cfg(test)]
fn build_rescue_obstacles(
    net_name: &str,
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    rescue_clearance: f64,
) -> crate::obstacles::LayeredObstacles {
    build_rescue_obstacles_with_physical_layers(
        net_name,
        result,
        pad_pos,
        config,
        rescue_clearance,
        None,
    )
}

pub(crate) fn build_rescue_obstacles_with_physical_layers(
    net_name: &str,
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    rescue_clearance: f64,
    physical_layers: Option<&[String]>,
) -> crate::obstacles::LayeredObstacles {
    build_rescue_obstacles_with_physical_layers_excluding_bga_reservations(
        net_name,
        result,
        pad_pos,
        config,
        rescue_clearance,
        physical_layers,
        &std::collections::HashSet::new(),
    )
}

pub(crate) fn build_rescue_obstacles_with_physical_layers_excluding_bga_reservations(
    net_name: &str,
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    rescue_clearance: f64,
    physical_layers: Option<&[String]>,
    excluded_bga_reservation_nets: &std::collections::HashSet<String>,
) -> crate::obstacles::LayeredObstacles {
    use crate::obstacles::{LayeredObstacles, Obstacle, LAYER_ALL};

    let mut obs_vec: Vec<Obstacle> = Vec::new();
    let candidate_width = effective_trace_width_for_net(config, net_name);
    obs_vec.extend(board_edge_obstacles(
        config.board_width,
        config.board_height,
        config.board_edge_clearance + candidate_width * 0.5,
    ));
    let inflate = candidate_width / 2.0 + rescue_clearance;
    obs_vec.extend(
        config
            .bga_escape_site_reservations
            .iter()
            .filter(|reservation| !excluded_bga_reservation_nets.contains(&reservation.net))
            .cloned(),
    );

    let mut pad_pos_sorted: Vec<_> = pad_pos.iter().collect();
    pad_pos_sorted.sort_by(|a, b| a.0.cmp(b.0));
    for (obs_net, pads) in pad_pos_sorted {
        let real = obs_net
            .strip_prefix("__pad_obstacle__")
            .unwrap_or(obs_net.as_str());
        if real == net_name {
            continue;
        }
        if obs_net.starts_with("__pth_obstacle__") {
            for &(x, y, hw, hh, _, _, _) in pads {
                if hw < 0.05 && hh < 0.05 {
                    continue;
                }
                if pad_positions_have_matching_all_layer_pad(pad_pos, net_name, x, y, hw, hh) {
                    continue;
                }
                obs_vec.push(Obstacle::from_pad(
                    x,
                    y,
                    hw,
                    hh,
                    inflate + crate::obstacles::pth_hole_clearance_extra(rescue_clearance),
                    real,
                    LAYER_ALL,
                ));
            }
            continue;
        }
        // BGA balls reserve their pad XY on every signal layer with a
        // tighter via-footprint keepout — see the matching block in
        // route_design_v2_with_debug for rationale.
        let net_is_bga = config.bga_pad_nets.contains(real);
        for &(x, y, hw, hh, layer, _, _) in pads {
            if hw < 0.05 && hh < 0.05 {
                continue;
            }
            obs_vec.push(Obstacle::from_pad(x, y, hw, hh, inflate, real, layer));
            let pad_is_bga_ball = net_is_bga && hw <= 0.20 && hh <= 0.20 && (hw - hh).abs() < 0.05;
            if pad_is_bga_ball {
                obs_vec.push(Obstacle::from_pad(
                    x, y, 0.115, 0.115, 0.07, real, LAYER_ALL,
                ));
            }
        }
    }

    for route in &result.routes {
        if route.net_name == net_name {
            continue;
        }
        let Some(layer) = signal_layer_index(&config.stackup, &route.layer) else {
            continue;
        };
        for window in route.points.windows(2) {
            obs_vec.push(Obstacle::from_segment(
                window[0].0,
                window[0].1,
                window[1].0,
                window[1].1,
                route.width * 0.5 + candidate_width * 0.5 + rescue_clearance,
                &route.net_name,
                layer,
            ));
        }
    }

    for via in &result.vias {
        if via.net_name == net_name {
            continue;
        }
        // The router checks zero-width candidate segments against inflated
        // obstacles, while post-patch DRC sweeps check the real trace width.
        // Include the candidate trace half-width here so the ECO router and
        // validation sweep agree on via-to-track clearance.
        let radius = via.diameter * 0.5 + candidate_width * 0.5 + rescue_clearance;
        let via_layers = physical_layers
            .map(|layers| {
                via_span_signal_layer_indices(&config.stackup, layers, &via.layers.0, &via.layers.1)
            })
            .unwrap_or_else(|| via_signal_layers(via, LAYER_ALL, &config.stackup));
        for layer in via_layers {
            obs_vec.push(Obstacle {
                x_min: via.x - radius,
                y_min: via.y - radius,
                x_max: via.x + radius,
                y_max: via.y + radius,
                net: via.net_name.clone(),
                layer,
            });
        }
    }

    LayeredObstacles::with_num_layers(config.stackup.num_layers, obs_vec)
}

fn pad_positions_have_matching_all_layer_pad(
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    net_name: &str,
    x: f64,
    y: f64,
    hw: f64,
    hh: f64,
) -> bool {
    const PAD_MATCH_EPS: f64 = 1e-4;
    let obstacle_key = format!("__pad_obstacle__{net_name}");
    let matches_key = |key: &str| {
        pad_pos.get(key).is_some_and(|pads| {
            pads.iter().any(|&(px, py, phw, phh, layer, _, _)| {
                layer == crate::obstacles::LAYER_ALL
                    && (px - x).abs() < PAD_MATCH_EPS
                    && (py - y).abs() < PAD_MATCH_EPS
                    && (phw - hw).abs() < PAD_MATCH_EPS
                    && (phh - hh).abs() < PAD_MATCH_EPS
            })
        })
    };
    matches_key(net_name) || matches_key(&obstacle_key)
}

pub(crate) fn board_edge_obstacles(
    board_width: f64,
    board_height: f64,
    centerline_keepout: f64,
) -> Vec<crate::obstacles::Obstacle> {
    use crate::obstacles::{Obstacle, LAYER_ALL};

    if board_width <= 0.0 || board_height <= 0.0 || centerline_keepout <= 0.0 {
        return Vec::new();
    }

    let moat = board_width.max(board_height).max(100.0);
    let k = centerline_keepout;
    vec![
        Obstacle {
            x_min: -moat,
            y_min: -moat,
            x_max: k,
            y_max: board_height + moat,
            net: "__board_edge__".to_string(),
            layer: LAYER_ALL,
        },
        Obstacle {
            x_min: board_width - k,
            y_min: -moat,
            x_max: board_width + moat,
            y_max: board_height + moat,
            net: "__board_edge__".to_string(),
            layer: LAYER_ALL,
        },
        Obstacle {
            x_min: -moat,
            y_min: -moat,
            x_max: board_width + moat,
            y_max: k,
            net: "__board_edge__".to_string(),
            layer: LAYER_ALL,
        },
        Obstacle {
            x_min: -moat,
            y_min: board_height - k,
            x_max: board_width + moat,
            y_max: board_height + moat,
            net: "__board_edge__".to_string(),
            layer: LAYER_ALL,
        },
    ]
}

pub(crate) fn routed_pin_count(
    net_name: &str,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
) -> usize {
    pad_pos.get(net_name).map(|pins| pins.len()).unwrap_or(0)
}

pub(crate) fn normalized_failure_blockers(record: &RoutingEventRecord) -> Vec<String> {
    let mut blockers = Vec::new();
    let mut seen = std::collections::HashSet::new();
    for blocker in &record.blockers {
        if blocker == &record.net_name {
            continue;
        }
        if seen.insert(blocker.clone()) {
            blockers.push(blocker.clone());
        }
    }
    blockers
}

pub(crate) fn select_blocker_repair_records(
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
) -> Vec<RoutingEventRecord> {
    const MAX_BLOCKER_REPAIR_RECORDS: usize = 6;
    const MAX_TRANSACTION_PINS: usize = 4;

    let failed: std::collections::HashSet<&str> =
        result.failed.iter().map(|net| net.as_str()).collect();
    let mut selected = Vec::new();
    let mut seen_nets = std::collections::HashSet::new();

    for record in result.event_records.iter().rev() {
        if !matches!(
            record.kind,
            RoutingEventKind::ViaTrackCollisionDrop
                | RoutingEventKind::ViaViaCollisionDrop
                | RoutingEventKind::ViaPadCollisionDrop
                | RoutingEventKind::TracePadCollisionDrop
                | RoutingEventKind::TraceViaCollisionDrop
                | RoutingEventKind::TraceTraceCollisionDrop
        ) {
            continue;
        }
        if !failed.contains(record.net_name.as_str()) {
            continue;
        }
        if !seen_nets.insert(record.net_name.clone()) {
            continue;
        }
        let target_pins = routed_pin_count(&record.net_name, pad_pos);
        if !(2..=MAX_TRANSACTION_PINS).contains(&target_pins) {
            continue;
        }
        let blockers = normalized_failure_blockers(record);
        if blockers.is_empty() || blockers.len() > 2 {
            continue;
        }
        if blockers.iter().any(|blocker| {
            let blocker_pins = routed_pin_count(blocker, pad_pos);
            !(2..=MAX_TRANSACTION_PINS).contains(&blocker_pins)
        }) {
            continue;
        }

        let mut cloned = record.clone();
        cloned.blockers = blockers;
        selected.push(cloned);
        if selected.len() >= MAX_BLOCKER_REPAIR_RECORDS {
            break;
        }
    }

    selected.reverse();
    selected
}

pub(crate) fn remove_net_geometry(result: &mut RoutingResult, net_name: &str) {
    result.routes.retain(|route| route.net_name != net_name);
    result.vias.retain(|via| via.net_name != net_name);
    result.failed.retain(|failed| failed != net_name);
}

#[derive(Debug, Clone)]
pub(crate) enum RepairRouteAttempt {
    Routed(Vec<RouteResult>, Vec<ViaResult>),
    GeometryRejected(String),
    Failed,
}

pub(crate) fn attempt_repair_route_with_physical_layers(
    net_name: &str,
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    rescue_clearance: f64,
    physical_layers: Option<&[String]>,
) -> Option<(Vec<RouteResult>, Vec<ViaResult>)> {
    let obstacles = build_rescue_obstacles_with_physical_layers(
        net_name,
        result,
        pad_pos,
        config,
        rescue_clearance,
        physical_layers,
    );
    match attempt_repair_route_with_obstacles_attempt(net_name, result, pad_pos, config, &obstacles)
    {
        RepairRouteAttempt::Routed(routes, vias) => Some((routes, vias)),
        RepairRouteAttempt::GeometryRejected(_) | RepairRouteAttempt::Failed => None,
    }
}

pub(crate) fn attempt_repair_route_with_obstacles(
    net_name: &str,
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    obstacles: &crate::obstacles::LayeredObstacles,
) -> Option<(Vec<RouteResult>, Vec<ViaResult>)> {
    match attempt_repair_route_with_obstacles_attempt(net_name, result, pad_pos, config, obstacles)
    {
        RepairRouteAttempt::Routed(routes, vias) => Some((routes, vias)),
        RepairRouteAttempt::GeometryRejected(_) | RepairRouteAttempt::Failed => None,
    }
}

pub(crate) fn attempt_repair_route_with_physical_layers_attempt(
    net_name: &str,
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    rescue_clearance: f64,
    physical_layers: Option<&[String]>,
) -> RepairRouteAttempt {
    let obstacles = build_rescue_obstacles_with_physical_layers(
        net_name,
        result,
        pad_pos,
        config,
        rescue_clearance,
        physical_layers,
    );
    attempt_repair_route_with_obstacles_attempt(net_name, result, pad_pos, config, &obstacles)
}

pub(crate) fn attempt_repair_route_with_obstacles_attempt(
    net_name: &str,
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    obstacles: &crate::obstacles::LayeredObstacles,
) -> RepairRouteAttempt {
    let Some(pins) = pad_pos.get(net_name).filter(|pins| pins.len() >= 2) else {
        return RepairRouteAttempt::Failed;
    };
    let committed_routes = committed_routes_from_result(result, config, net_name);
    let via_keepout = config.via_diameter * 0.5 + config.clearance;
    let trace_width = effective_trace_width_for_net(config, net_name);

    let guided_hints: Vec<GuidedRescueHint> = config
        .guided_rescue_hints
        .iter()
        .filter(|hint| hint.net_name == net_name && guided_hint_eligible_for_rescue(hint))
        .cloned()
        .collect();
    if let Some(routed) = attempt_guided_rescue(net_name, &guided_hints, result, obstacles, config)
    {
        return RepairRouteAttempt::Routed(routed.0, routed.1);
    }

    let mut net_routes: Vec<RouteResult> = Vec::new();
    let mut net_vias: Vec<ViaResult> = Vec::new();
    for window in pins.windows(2) {
        let (sx, sy, _, _, sl, _, _) = window[0];
        let (tx, ty, _, _, tl, _, _) = window[1];
        let Some(routed) = route_one_net_3d_with_locks(
            net_name,
            (sx, sy, sl),
            (tx, ty, tl),
            obstacles,
            &config.stackup,
            &config.cost_model,
            trace_width,
            0.05,
            false,
            false,
            None,
            0.0,
            &committed_routes,
            via_keepout,
        ) else {
            return RepairRouteAttempt::Failed;
        };
        extend_route_results_from_route3d(
            net_name,
            &routed.0,
            &routed.1,
            config,
            &mut net_routes,
            &mut net_vias,
        );
    }

    if net_routes.is_empty() {
        RepairRouteAttempt::Failed
    } else if let Some(reason) = rescue_geometry_validation_enabled()
        .then(|| candidate_geometry_collision(&net_routes, &net_vias, result, config))
        .flatten()
    {
        eprintln!(
            "  repair: {} rejected by pre-commit geometry validation: {}",
            net_name, reason
        );
        RepairRouteAttempt::GeometryRejected(reason)
    } else {
        RepairRouteAttempt::Routed(net_routes, net_vias)
    }
}

pub(crate) fn extend_route_results_from_route3d(
    net_name: &str,
    route3d: &Route3D,
    vias: &[Via],
    config: &RoutingConfig,
    route_results: &mut Vec<RouteResult>,
    via_results: &mut Vec<ViaResult>,
) {
    let sig_layers = &config.stackup.layer_names;
    let mut current_layer: Option<u8> = None;
    let mut current_pts: Vec<(f64, f64)> = Vec::new();
    for seg in &route3d.segments {
        if Some(seg.layer) != current_layer {
            if current_pts.len() >= 2 {
                let layer = current_layer.unwrap_or(0);
                let layer_name = sig_layers.get(layer as usize).cloned().unwrap_or_default();
                route_results.push(RouteResult {
                    net_name: net_name.to_string(),
                    points: std::mem::take(&mut current_pts),
                    layer: layer_name,
                    width: route3d.width,
                });
            }
            current_layer = Some(seg.layer);
            current_pts.clear();
            current_pts.push(seg.a);
            current_pts.push(seg.b);
        } else {
            let last = current_pts.last().copied();
            if last.map_or(true, |point| {
                (point.0 - seg.a.0).abs() > 1e-9 || (point.1 - seg.a.1).abs() > 1e-9
            }) {
                current_pts.push(seg.a);
            }
            current_pts.push(seg.b);
        }
    }
    if current_pts.len() >= 2 {
        let layer = current_layer.unwrap_or(0);
        let layer_name = sig_layers.get(layer as usize).cloned().unwrap_or_default();
        route_results.push(RouteResult {
            net_name: net_name.to_string(),
            points: current_pts,
            layer: layer_name,
            width: route3d.width,
        });
    }

    for via in vias {
        let padstack = config.stackup.padstacks.get(via.padstack_idx as usize);
        let (diameter, drill) = padstack
            .map(|padstack| (padstack.pad_diameter, padstack.drill))
            .unwrap_or((config.via_diameter, config.via_drill));
        let physical_from_layer = padstack
            .map(|padstack| padstack.from_layer)
            .unwrap_or(via.from_layer);
        let physical_to_layer = padstack
            .map(|padstack| padstack.to_layer)
            .unwrap_or(via.to_layer);
        let from_name = sig_layers
            .get(physical_from_layer as usize)
            .cloned()
            .unwrap_or_default();
        let to_name = sig_layers
            .get(physical_to_layer as usize)
            .cloned()
            .unwrap_or_default();
        let (l1, l2) = if physical_from_layer <= physical_to_layer {
            (from_name, to_name)
        } else {
            (to_name, from_name)
        };
        via_results.push(ViaResult {
            net_name: net_name.to_string(),
            x: via.x,
            y: via.y,
            diameter,
            drill,
            layers: (l1, l2),
        });
    }
}

pub(crate) fn via_signal_layers(
    via: &ViaResult,
    anchor_layer: u8,
    stackup: &crate::geometry::Stackup,
) -> Vec<u8> {
    let from = signal_layer_index(stackup, &via.layers.0);
    let to = signal_layer_index(stackup, &via.layers.1);
    match (from, to) {
        (Some(a), Some(b)) => {
            let lo = a.min(b);
            let hi = a.max(b);
            if anchor_layer != 255 && anchor_layer >= lo && anchor_layer <= hi {
                vec![anchor_layer]
            } else {
                (lo..=hi).collect()
            }
        }
        (Some(layer), None) | (None, Some(layer)) => vec![layer],
        (None, None) => Vec::new(),
    }
}

pub(crate) fn guided_dist_2d(a: (f64, f64), b: (f64, f64)) -> f64 {
    let dx = a.0 - b.0;
    let dy = a.1 - b.1;
    (dx * dx + dy * dy).sqrt()
}

pub(crate) fn project_point_onto_segment(
    point: (f64, f64),
    a: (f64, f64),
    b: (f64, f64),
) -> Option<(f64, f64)> {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let len_sq = dx * dx + dy * dy;
    if len_sq < 1e-12 {
        return None;
    }
    let t = (((point.0 - a.0) * dx + (point.1 - a.1) * dy) / len_sq).clamp(0.0, 1.0);
    Some((a.0 + t * dx, a.1 + t * dy))
}

pub use crate::route_design::{route_design, route_design_v2, route_design_v2_with_debug};

pub(crate) use crate::layer_transition_vias::{
    add_missing_layer_transition_vias, drop_one_sided_dangling_vias,
};

#[cfg(test)]
#[path = "router_tests.rs"]
mod tests;
