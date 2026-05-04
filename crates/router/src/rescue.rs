//! Post-routing rescue / repair passes.
//!
//! After the main per-net routing pass finishes, this module's passes
//! try to recover failed nets by editing the committed result rather
//! than re-running A* from scratch:
//!
//! - **Recursive shove**: shove blocking traces aside for a failed net
//!   and let it re-route into the freed space.
//! - **Routing-proxy scoring**: lightweight conflict counter used by
//!   higher passes to gate destructive edits.
//! - **Failure-record repair**: re-routes failed nets with relaxed
//!   constraints derived from the recorded blockers.
//! - **Pin-access v3 rescue**: alternative pad-escape topology when
//!   the default escape is blocked.
//! - **Short repair**: drops blocking traces / vias near detected
//!   shorts and lets the next iteration retry.
//! - **Pipeline-driven hint drops**: `drop_short_hint_vias` /
//!   `drop_short_hint_tracks` exposed for the pipeline orchestrator
//!   to remove specific committed geometry between rounds.

use crate::bga_fanout::pin_access_v3_offset_candidates;
use crate::collision_sweeps::{
    candidate_geometry_collision, sweep_trace_pad_collisions, sweep_trace_trace_collisions,
    sweep_trace_via_collisions, sweep_via_pad_collisions, sweep_via_track_collisions,
    sweep_via_track_collisions_with_physical_layers, sweep_via_via_collisions,
    sweep_via_via_collisions_with_physical_layers,
};
use crate::congestion::{count_drc_conflicts, ConflictVia};
use crate::net_component_patch::{build_net_patch_components, detailed_eco_reroutable_net};
use crate::router::{
    attempt_repair_route_with_obstacles, attempt_repair_route_with_physical_layers,
    attempt_repair_route_with_physical_layers_attempt, build_rescue_obstacles_with_physical_layers,
    build_rescue_obstacles_with_physical_layers_excluding_bga_reservations,
    committed_routes_from_result, effective_trace_width_for_net, extend_route_results_from_route3d,
    guided_dist_2d, normalized_failure_blockers, project_point_onto_segment, remove_net_geometry,
    route_one_net_3d_with_locks, routed_pin_count, select_blocker_repair_records,
    signal_layer_index, via_signal_layers, EscapeOverride, RepairRouteAttempt, Route3D,
    RouteResult, RoutingConfig, RoutingEventKind, RoutingResult, Segment3D, ShortRepairHint,
    ViaResult,
};
use crate::routing_flags::rescue_geometry_validation_enabled;
use crate::routing_types::is_power_net;

pub(crate) fn recursive_shove_enabled() -> bool {
    std::env::var("KVM_RECURSIVE_SHOVE")
        .map(|value| value != "0")
        .unwrap_or(true)
}

pub(crate) fn recursive_shove_depth() -> usize {
    std::env::var("KVM_RECURSIVE_SHOVE_DEPTH")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(2)
}

pub(crate) fn recursive_shove_max_candidates() -> usize {
    configured_nonzero_usize(std::env::var("KVM_RECURSIVE_SHOVE_MAX_CANDIDATES").ok(), 8)
}

pub(crate) fn configured_nonzero_usize(value: Option<String>, default: usize) -> usize {
    value
        .as_deref()
        .and_then(|value| value.parse::<usize>().ok())
        .filter(|value| *value > 0)
        .unwrap_or(default)
}

pub(crate) fn net_pin_bbox(
    net_name: &str,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
) -> Option<(f64, f64, f64, f64)> {
    let pins = pad_pos.get(net_name).filter(|pins| !pins.is_empty())?;
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for &(x, y, hw, hh, _, _, _) in pins {
        min_x = min_x.min(x - hw);
        min_y = min_y.min(y - hh);
        max_x = max_x.max(x + hw);
        max_y = max_y.max(y + hh);
    }
    Some((min_x, min_y, max_x, max_y))
}

pub(crate) fn point_to_bbox_distance_sq(x: f64, y: f64, bbox: (f64, f64, f64, f64)) -> f64 {
    let dx = if x < bbox.0 {
        bbox.0 - x
    } else if x > bbox.2 {
        x - bbox.2
    } else {
        0.0
    };
    let dy = if y < bbox.1 {
        bbox.1 - y
    } else if y > bbox.3 {
        y - bbox.3
    } else {
        0.0
    };
    dx * dx + dy * dy
}

pub(crate) fn recursive_shove_candidate_blockers(
    net_name: &str,
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    protected: &std::collections::HashSet<String>,
) -> Vec<String> {
    const BBOX_MARGIN_MM: f64 = 8.0;

    let Some((min_x, min_y, max_x, max_y)) = net_pin_bbox(net_name, pad_pos) else {
        return Vec::new();
    };
    let bbox = (
        min_x - BBOX_MARGIN_MM,
        min_y - BBOX_MARGIN_MM,
        max_x + BBOX_MARGIN_MM,
        max_y + BBOX_MARGIN_MM,
    );

    let mut scores = std::collections::HashMap::<String, (usize, f64)>::new();
    let mut bump = |candidate: &str, priority: usize, distance_sq: f64| {
        if candidate == net_name
            || protected.contains(candidate)
            || !detailed_eco_reroutable_net(candidate, net_name, pad_pos)
        {
            return;
        }
        let entry = scores
            .entry(candidate.to_string())
            .or_insert((0, f64::INFINITY));
        entry.0 = entry.0.max(priority);
        entry.1 = entry.1.min(distance_sq);
    };

    for record in result.event_records.iter().rev() {
        if record.net_name != net_name {
            continue;
        }
        for blocker in normalized_failure_blockers(record) {
            bump(&blocker, 3, 0.0);
        }
    }

    for route in &result.routes {
        if route.net_name == net_name || route.points.len() < 2 {
            continue;
        }
        let mut best = f64::INFINITY;
        for segment in route.points.windows(2) {
            let sx_min = segment[0].0.min(segment[1].0);
            let sx_max = segment[0].0.max(segment[1].0);
            let sy_min = segment[0].1.min(segment[1].1);
            let sy_max = segment[0].1.max(segment[1].1);
            if sx_max < bbox.0 || sx_min > bbox.2 || sy_max < bbox.1 || sy_min > bbox.3 {
                continue;
            }
            let mid_x = (segment[0].0 + segment[1].0) * 0.5;
            let mid_y = (segment[0].1 + segment[1].1) * 0.5;
            best = best.min(point_to_bbox_distance_sq(mid_x, mid_y, bbox));
        }
        if best.is_finite() {
            bump(&route.net_name, 1, best);
        }
    }

    for via in &result.vias {
        let distance_sq = point_to_bbox_distance_sq(via.x, via.y, bbox);
        if distance_sq <= BBOX_MARGIN_MM * BBOX_MARGIN_MM {
            bump(&via.net_name, 2, distance_sq);
        }
    }

    let mut ranked: Vec<_> = scores.into_iter().collect();
    ranked.sort_by(|a, b| {
        b.1 .0
            .cmp(&a.1 .0)
            .then_with(|| a.1 .1.total_cmp(&b.1 .1))
            .then_with(|| a.0.cmp(&b.0))
    });
    ranked.truncate(recursive_shove_max_candidates());
    ranked.into_iter().map(|(net, _)| net).collect()
}

pub(crate) fn repair_net_with_recursive_shove(
    net_name: &str,
    result: &mut RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    rescue_clearance: f64,
    physical_layers: Option<&[String]>,
    depth_remaining: usize,
    protected: &mut std::collections::HashSet<String>,
) -> bool {
    let mut discovered_blockers = Vec::new();
    let direct_proxy_blockers = std::collections::HashSet::new();
    repair_net_with_recursive_shove_collecting_blockers(
        net_name,
        result,
        pad_pos,
        config,
        rescue_clearance,
        physical_layers,
        depth_remaining,
        protected,
        &mut discovered_blockers,
        &direct_proxy_blockers,
    )
}

fn record_recursive_validation_blocker(
    net_name: &str,
    reason: &str,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    protected: &std::collections::HashSet<String>,
    discovered_blockers: &mut Vec<String>,
) -> Option<String> {
    let blocker = validation_collision_blocker(reason, net_name, pad_pos)?;
    if blocker == net_name || protected.contains(&blocker) {
        return None;
    }
    if !discovered_blockers.iter().any(|known| known == &blocker) {
        eprintln!(
            "  recursive-shove: {} validation identified additional blocker {} ({})",
            net_name, blocker, reason
        );
        discovered_blockers.push(blocker.clone());
    }
    Some(blocker)
}

pub(crate) fn repair_net_with_recursive_shove_collecting_blockers(
    net_name: &str,
    result: &mut RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    rescue_clearance: f64,
    physical_layers: Option<&[String]>,
    depth_remaining: usize,
    protected: &mut std::collections::HashSet<String>,
    discovered_blockers: &mut Vec<String>,
    direct_proxy_blockers: &std::collections::HashSet<String>,
) -> bool {
    // PNS-style legality maintenance: every shove must finish with a
    // pairwise-conflict count no higher than where we started.  The
    // earlier implementation accepted a shove if the rerouted target +
    // displaced blocker each individually returned a route, but didn't
    // verify the COMBINED geometry doesn't short with each other or with
    // other already-committed routes. SOTA practice (KiCad PNS, Allegro
    // push/shove, TritonRoute ripup-and-reroute) all validate clearance
    // *during* the shove and reject it on conflict — they never "trade
    // an open for a short."  We snapshot the entry state and roll back
    // any path that would introduce new conflicts.
    let entry_snapshot = result.clone();
    let entry_conflicts = routing_proxy_conflicts(&entry_snapshot, config);

    remove_net_geometry(result, net_name);
    result.refresh_fragment_index(config);

    let direct_attempt = attempt_repair_route_with_physical_layers_attempt(
        net_name,
        result,
        pad_pos,
        config,
        rescue_clearance,
        physical_layers,
    );
    match direct_attempt {
        RepairRouteAttempt::Routed(routes, vias) => {
            result.routes.extend(routes);
            result.vias.extend(vias);
            result.failed.retain(|failed| failed != net_name);
            result.refresh_fragment_index(config);
            let post_conflicts = routing_proxy_conflicts(result, config);
            if post_conflicts > entry_conflicts {
                let attribution = new_proxy_conflict_attribution_with_direct_proxy_blockers(
                    net_name,
                    &entry_snapshot,
                    result,
                    config,
                    pad_pos,
                    direct_proxy_blockers,
                );
                for blocker in &attribution.blockers {
                    if !discovered_blockers.iter().any(|known| known == blocker) {
                        discovered_blockers.push(blocker.clone());
                    }
                }
                eprintln!(
                    "  recursive-shove: {} reroute rolled back — added {} pairwise conflict(s), blockers={:?}, raw={:?}",
                    net_name,
                    post_conflicts - entry_conflicts,
                    attribution.blockers,
                    attribution.raw_conflicts
                );
                *result = entry_snapshot;
                return false;
            }
            return true;
        }
        RepairRouteAttempt::GeometryRejected(reason) => {
            record_recursive_validation_blocker(
                net_name,
                &reason,
                pad_pos,
                protected,
                discovered_blockers,
            );
        }
        RepairRouteAttempt::Failed => {}
    }

    if depth_remaining == 0 || !recursive_shove_enabled() {
        *result = entry_snapshot;
        return false;
    }

    let mut blockers = recursive_shove_candidate_blockers(net_name, result, pad_pos, protected);
    for blocker in discovered_blockers.iter().rev() {
        if blocker != net_name
            && !protected.contains(blocker)
            && !blockers.iter().any(|known| known == blocker)
            && detailed_eco_reroutable_net(blocker, net_name, pad_pos)
        {
            blockers.insert(0, blocker.clone());
        }
    }
    if blockers.is_empty() {
        *result = entry_snapshot;
        return false;
    }

    for blocker in blockers {
        let snapshot = result.clone();
        eprintln!(
            "  recursive-shove: {} trying blocker {} (depth {})",
            net_name, blocker, depth_remaining
        );

        protected.insert(net_name.to_string());
        remove_net_geometry(result, &blocker);
        result.refresh_fragment_index(config);

        let target_ok = match attempt_repair_route_with_physical_layers_attempt(
            net_name,
            result,
            pad_pos,
            config,
            rescue_clearance,
            physical_layers,
        ) {
            RepairRouteAttempt::Routed(routes, vias) => {
                result.routes.extend(routes);
                result.vias.extend(vias);
                result.failed.retain(|failed| failed != net_name);
                result.refresh_fragment_index(config);
                true
            }
            RepairRouteAttempt::GeometryRejected(reason) => {
                record_recursive_validation_blocker(
                    net_name,
                    &reason,
                    pad_pos,
                    protected,
                    discovered_blockers,
                );
                false
            }
            RepairRouteAttempt::Failed => false,
        };

        let blocker_ok = target_ok
            && repair_net_with_recursive_shove_collecting_blockers(
                &blocker,
                result,
                pad_pos,
                config,
                rescue_clearance,
                physical_layers,
                depth_remaining - 1,
                protected,
                discovered_blockers,
                direct_proxy_blockers,
            );

        protected.remove(net_name);

        if blocker_ok {
            // Final SOTA-style legality check on the combined target +
            // blocker geometry. Even though each individual shove step
            // checked its own delta, the combination can still produce a
            // pairwise conflict that no single step saw — e.g., the new
            // target route and the new blocker route running too close on
            // the same layer.  If any new conflict appeared, roll all the
            // way back to the entry snapshot and try the next blocker.
            let post_conflicts = routing_proxy_conflicts(result, config);
            if post_conflicts > entry_conflicts {
                let attribution = new_proxy_conflict_attribution_with_direct_proxy_blockers(
                    net_name,
                    &entry_snapshot,
                    result,
                    config,
                    pad_pos,
                    direct_proxy_blockers,
                );
                for blocker in &attribution.blockers {
                    if !discovered_blockers.iter().any(|known| known == blocker) {
                        discovered_blockers.push(blocker.clone());
                    }
                }
                eprintln!(
                    "  recursive-shove: {} + blocker {} rolled back — combined geometry added {} pairwise conflict(s), blockers={:?}, raw={:?}",
                    net_name,
                    blocker,
                    post_conflicts - entry_conflicts,
                    attribution.blockers,
                    attribution.raw_conflicts
                );
                *result = snapshot;
                continue;
            }
            result.push_failure_record(
                net_name.to_string(),
                RoutingEventKind::RecoveredByRecursiveShove,
                "recursive-shove".to_string(),
                format!("moved {}", blocker),
                None,
                vec![blocker.clone()],
            );
            eprintln!(
                "  recursive-shove: {} recovered by moving {}",
                net_name, blocker
            );
            return true;
        }

        *result = snapshot;
    }

    *result = entry_snapshot;
    false
}

fn proxy_point_to_segment_distance_sq(px: f64, py: f64, a: (f64, f64), b: (f64, f64)) -> f64 {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let len_sq = dx * dx + dy * dy;
    if len_sq < 1e-20 {
        return (px - a.0).powi(2) + (py - a.1).powi(2);
    }
    let t = (((px - a.0) * dx + (py - a.1) * dy) / len_sq).clamp(0.0, 1.0);
    let qx = a.0 + t * dx;
    let qy = a.1 + t * dy;
    (px - qx).powi(2) + (py - qy).powi(2)
}

fn proxy_segments_cross(a1: (f64, f64), a2: (f64, f64), b1: (f64, f64), b2: (f64, f64)) -> bool {
    fn orient(a: (f64, f64), b: (f64, f64), c: (f64, f64)) -> f64 {
        (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
    }
    let d1 = orient(b1, b2, a1);
    let d2 = orient(b1, b2, a2);
    let d3 = orient(a1, a2, b1);
    let d4 = orient(a1, a2, b2);
    ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0))
        && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0))
}

fn proxy_conflict_key(a: &str, b: &str, kind: &str) -> (String, String, String) {
    if a <= b {
        (a.to_string(), b.to_string(), kind.to_string())
    } else {
        (b.to_string(), a.to_string(), kind.to_string())
    }
}

pub(crate) fn routing_proxy_conflict_pairs(
    result: &RoutingResult,
    config: &RoutingConfig,
) -> std::collections::BTreeSet<(String, String, String)> {
    let routes: Vec<_> = result
        .routes
        .iter()
        .filter_map(|route| {
            let layer = signal_layer_index(&config.stackup, &route.layer)?;
            Some((route, layer))
        })
        .collect();
    let vias: Vec<_> = result
        .vias
        .iter()
        .filter_map(|via| {
            let from_layer = signal_layer_index(&config.stackup, &via.layers.0)?;
            let to_layer = signal_layer_index(&config.stackup, &via.layers.1)?;
            Some((via, from_layer.min(to_layer), from_layer.max(to_layer)))
        })
        .collect();
    let mut pairs = std::collections::BTreeSet::new();

    for (route, route_layer) in &routes {
        let half_w = route.width * 0.5;
        for window in route.points.windows(2) {
            for (via, via_lo, via_hi) in &vias {
                if via.net_name == route.net_name || route_layer < via_lo || route_layer > via_hi {
                    continue;
                }
                let threshold = half_w + via.diameter * 0.5 + config.clearance;
                if proxy_point_to_segment_distance_sq(via.x, via.y, window[0], window[1])
                    < threshold * threshold
                {
                    pairs.insert(proxy_conflict_key(
                        &route.net_name,
                        &via.net_name,
                        "trace-via",
                    ));
                }
            }
        }
    }

    for i in 0..routes.len() {
        for j in (i + 1)..routes.len() {
            let (a, a_layer) = routes[i];
            let (b, b_layer) = routes[j];
            if a.net_name == b.net_name || a_layer != b_layer {
                continue;
            }
            if a.points.windows(2).any(|wa| {
                b.points
                    .windows(2)
                    .any(|wb| proxy_segments_cross(wa[0], wa[1], wb[0], wb[1]))
            }) {
                pairs.insert(proxy_conflict_key(&a.net_name, &b.net_name, "trace-trace"));
            }
        }
    }

    for i in 0..vias.len() {
        for j in (i + 1)..vias.len() {
            let (a, a_lo, a_hi) = vias[i];
            let (b, b_lo, b_hi) = vias[j];
            if a.net_name == b.net_name || a_hi < b_lo || b_hi < a_lo {
                continue;
            }
            let threshold = a.diameter * 0.5 + b.diameter * 0.5 + config.clearance;
            if (a.x - b.x).powi(2) + (a.y - b.y).powi(2) < threshold * threshold {
                pairs.insert(proxy_conflict_key(&a.net_name, &b.net_name, "via-via"));
            }
        }
    }

    pairs
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct ProxyConflictAttribution {
    pub(crate) blockers: Vec<String>,
    pub(crate) raw_conflicts: Vec<(String, String, String)>,
}

fn has_committed_geometry(result: &RoutingResult, net_name: &str) -> bool {
    result.routes.iter().any(|route| route.net_name == net_name)
        || result.vias.iter().any(|via| via.net_name == net_name)
}

fn direct_power_proxy_blocker_allowed(
    candidate: &str,
    target_net: &str,
    after: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
) -> bool {
    candidate != target_net
        && is_power_net(candidate)
        && pad_pos.get(candidate).is_some_and(|pins| pins.len() >= 2)
        && has_committed_geometry(after, candidate)
}

fn direct_proxy_blocker_allowed(
    candidate: &str,
    target_net: &str,
    after: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    direct_proxy_blockers: &std::collections::HashSet<String>,
) -> bool {
    direct_power_proxy_blocker_allowed(candidate, target_net, after, pad_pos)
        || (candidate != target_net
            && direct_proxy_blockers.contains(candidate)
            && has_committed_geometry(after, candidate))
}

#[cfg(test)]
pub(crate) fn new_proxy_conflict_attribution(
    target_net: &str,
    before: &RoutingResult,
    after: &RoutingResult,
    config: &RoutingConfig,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
) -> ProxyConflictAttribution {
    let direct_proxy_blockers = std::collections::HashSet::new();
    new_proxy_conflict_attribution_with_direct_proxy_blockers(
        target_net,
        before,
        after,
        config,
        pad_pos,
        &direct_proxy_blockers,
    )
}

pub(crate) fn new_proxy_conflict_attribution_with_direct_proxy_blockers(
    target_net: &str,
    before: &RoutingResult,
    after: &RoutingResult,
    config: &RoutingConfig,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    direct_proxy_blockers: &std::collections::HashSet<String>,
) -> ProxyConflictAttribution {
    let before_pairs = routing_proxy_conflict_pairs(before, config);
    let mut blockers = std::collections::BTreeSet::<String>::new();
    let mut raw_conflicts = Vec::<(String, String, String)>::new();
    for (a, b, kind) in routing_proxy_conflict_pairs(after, config) {
        if before_pairs.contains(&(a.clone(), b.clone(), kind.clone())) {
            continue;
        }
        raw_conflicts.push((a.clone(), b.clone(), kind.clone()));
        let direct_target_conflict = a == target_net || b == target_net;
        let candidate = if a == target_net {
            Some(b.as_str())
        } else if b == target_net {
            Some(a.as_str())
        } else if detailed_eco_reroutable_net(&a, target_net, pad_pos) {
            Some(a.as_str())
        } else if detailed_eco_reroutable_net(&b, target_net, pad_pos) {
            Some(b.as_str())
        } else {
            None
        };
        if let Some(candidate) = candidate {
            if detailed_eco_reroutable_net(candidate, target_net, pad_pos)
                || (direct_target_conflict
                    && direct_proxy_blocker_allowed(
                        candidate,
                        target_net,
                        after,
                        pad_pos,
                        direct_proxy_blockers,
                    ))
            {
                blockers.insert(candidate.to_string());
            }
        }
    }
    ProxyConflictAttribution {
        blockers: blockers.into_iter().collect(),
        raw_conflicts,
    }
}

pub(crate) fn routing_proxy_conflicts(result: &RoutingResult, config: &RoutingConfig) -> usize {
    let routes: Vec<Route3D> = result
        .routes
        .iter()
        .filter_map(|route| {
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
    let vias: Vec<ConflictVia> = result
        .vias
        .iter()
        .filter_map(|via| {
            let from_layer = signal_layer_index(&config.stackup, &via.layers.0)?;
            let to_layer = signal_layer_index(&config.stackup, &via.layers.1)?;
            Some(ConflictVia {
                net_name: via.net_name.clone(),
                x: via.x,
                y: via.y,
                pad_radius: via.diameter * 0.5,
                from_layer,
                to_layer,
            })
        })
        .collect();
    count_drc_conflicts(&routes, &vias, config.clearance)
}

pub(crate) fn routing_proxy_score(result: &RoutingResult, config: &RoutingConfig) -> usize {
    result.failed.len() * 10 + routing_proxy_conflicts(result, config)
}

const PIN_ACCESS_HEALTHY_GEOMETRY_MOVE_PENALTY: usize = 10;

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct PinAccessBoardAcceptance {
    pub(crate) score: usize,
    pub(crate) failed_nets: Vec<String>,
    pub(crate) fragmented_nets: Vec<String>,
    pub(crate) proxy_conflicts: usize,
    pub(crate) healthy_changed_nets: Vec<String>,
}

pub(crate) fn pin_access_board_acceptance(
    pre: &RoutingResult,
    post: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    plane_map: &std::collections::HashMap<String, String>,
    config: &RoutingConfig,
) -> PinAccessBoardAcceptance {
    let pre_failed: std::collections::HashSet<&str> =
        pre.failed.iter().map(String::as_str).collect();
    let mut failed_nets: std::collections::BTreeSet<String> = post
        .failed
        .iter()
        .filter(|net| !plane_map.contains_key(net.as_str()))
        .cloned()
        .collect();
    let mut fragmented_nets = Vec::new();
    for net_name in pad_pos.keys() {
        if plane_map.contains_key(net_name.as_str())
            || net_name.starts_with("__pad_obstacle__")
            || net_name.starts_with("__pth_obstacle__")
        {
            continue;
        }
        if build_net_patch_components(net_name, post, pad_pos, config).len() > 1 {
            failed_nets.insert(net_name.clone());
            fragmented_nets.push(net_name.clone());
        }
    }
    fragmented_nets.sort();
    fragmented_nets.dedup();

    let mut healthy_changed_nets: Vec<String> = geometry_changed_nets(pre, post)
        .into_iter()
        .filter(|net| {
            !pre_failed.contains(net.as_str())
                && !failed_nets.contains(net)
                && !plane_map.contains_key(net.as_str())
        })
        .collect();
    healthy_changed_nets.sort();
    healthy_changed_nets.dedup();

    let failed_nets: Vec<String> = failed_nets.into_iter().collect();
    let proxy_conflicts = routing_proxy_conflicts(post, config);
    let score = failed_nets.len() * 10
        + proxy_conflicts
        + healthy_changed_nets.len() * PIN_ACCESS_HEALTHY_GEOMETRY_MOVE_PENALTY;
    PinAccessBoardAcceptance {
        score,
        failed_nets,
        fragmented_nets,
        proxy_conflicts,
        healthy_changed_nets,
    }
}

pub(crate) fn touched_net_component_regressions(
    pre: &RoutingResult,
    post: &RoutingResult,
    touched_nets: &[String],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) -> Vec<(String, usize, usize)> {
    let mut regressions = Vec::new();
    let mut seen = std::collections::HashSet::<&str>::new();
    for net_name in touched_nets {
        if !seen.insert(net_name.as_str()) {
            continue;
        }
        let pre_components = build_net_patch_components(net_name, pre, pad_pos, config).len();
        if pre_components == 0 {
            continue;
        }
        let post_components = build_net_patch_components(net_name, post, pad_pos, config).len();
        if post_components > pre_components {
            regressions.push((net_name.clone(), pre_components, post_components));
        }
    }
    regressions
}

fn net_geometry_fingerprint(result: &RoutingResult) -> std::collections::HashMap<String, i64> {
    fn q(value: f64) -> i64 {
        (value * 1000.0).round() as i64
    }
    fn layer_hash(layer: &str) -> i64 {
        layer.bytes().fold(0i64, |acc, byte| {
            acc.wrapping_mul(131).wrapping_add(byte as i64)
        })
    }

    let mut by_net = std::collections::HashMap::<String, i64>::new();
    for route in &result.routes {
        let entry = by_net.entry(route.net_name.clone()).or_default();
        *entry = entry
            .wrapping_mul(257)
            .wrapping_add(layer_hash(&route.layer))
            .wrapping_add(q(route.width));
        for &(x, y) in &route.points {
            *entry = entry
                .wrapping_mul(257)
                .wrapping_add(q(x))
                .wrapping_mul(257)
                .wrapping_add(q(y));
        }
    }
    for via in &result.vias {
        let entry = by_net.entry(via.net_name.clone()).or_default();
        *entry = entry
            .wrapping_mul(257)
            .wrapping_add(q(via.x))
            .wrapping_mul(257)
            .wrapping_add(q(via.y))
            .wrapping_mul(257)
            .wrapping_add(q(via.diameter))
            .wrapping_mul(257)
            .wrapping_add(q(via.drill))
            .wrapping_mul(257)
            .wrapping_add(layer_hash(&via.layers.0))
            .wrapping_mul(257)
            .wrapping_add(layer_hash(&via.layers.1));
    }
    by_net
}

pub(crate) fn geometry_changed_nets(pre: &RoutingResult, post: &RoutingResult) -> Vec<String> {
    let pre_fp = net_geometry_fingerprint(pre);
    let post_fp = net_geometry_fingerprint(post);
    let mut nets: Vec<String> = pre_fp
        .keys()
        .chain(post_fp.keys())
        .filter(|net| pre_fp.get(*net) != post_fp.get(*net))
        .cloned()
        .collect();
    nets.sort();
    nets.dedup();
    nets
}

pub(crate) fn bga_escape_site_route_blockers(
    net_name: &str,
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    x: f64,
    y: f64,
    padstack: &crate::obstacles::ViaPadstack,
) -> Vec<String> {
    let mut scores = std::collections::HashMap::<String, (usize, f64)>::new();
    let lo = padstack.from_layer.min(padstack.to_layer);
    let hi = padstack.from_layer.max(padstack.to_layer);
    let keepout = padstack.keepout_radius();
    let mut bump = |candidate: &str, priority: usize, distance_sq: f64| {
        if candidate == net_name || !detailed_eco_reroutable_net(candidate, net_name, pad_pos) {
            return;
        }
        let entry = scores
            .entry(candidate.to_string())
            .or_insert((0, f64::INFINITY));
        entry.0 = entry.0.max(priority);
        entry.1 = entry.1.min(distance_sq);
    };

    for reservation in &config.bga_escape_site_reservations {
        if reservation.net == net_name
            || !detailed_eco_reroutable_net(&reservation.net, net_name, pad_pos)
        {
            continue;
        }
        if reservation.layer != crate::obstacles::LAYER_ALL
            && (reservation.layer < lo || reservation.layer > hi)
        {
            continue;
        }
        let nearest_x = x.max(reservation.x_min).min(reservation.x_max);
        let nearest_y = y.max(reservation.y_min).min(reservation.y_max);
        let dist_sq = (nearest_x - x).powi(2) + (nearest_y - y).powi(2);
        if dist_sq <= keepout * keepout {
            bump(&reservation.net, 4, dist_sq);
        }
    }

    for route in &result.routes {
        if route.net_name == net_name {
            continue;
        }
        let Some(layer) = signal_layer_index(&config.stackup, &route.layer) else {
            continue;
        };
        if layer < lo || layer > hi {
            continue;
        }
        for window in route.points.windows(2) {
            let (sx, sy) = window[0];
            let (ex, ey) = window[1];
            let dx = ex - sx;
            let dy = ey - sy;
            let len_sq = dx * dx + dy * dy;
            if len_sq < 1e-12 {
                continue;
            }
            let t = (((x - sx) * dx + (y - sy) * dy) / len_sq).clamp(0.0, 1.0);
            let nx = sx + t * dx;
            let ny = sy + t * dy;
            let dist_sq = (nx - x).powi(2) + (ny - y).powi(2);
            let route_keepout = keepout + route.width * 0.5 + config.clearance;
            if dist_sq <= route_keepout * route_keepout {
                bump(&route.net_name, 3, dist_sq);
            }
        }
    }

    for via in &result.vias {
        if via.net_name == net_name {
            continue;
        }
        let via_layers = via_signal_layers(via, 255, &config.stackup);
        if !via_layers.iter().any(|layer| *layer >= lo && *layer <= hi) {
            continue;
        }
        let dist_sq = (via.x - x).powi(2) + (via.y - y).powi(2);
        let via_keepout = keepout + via.diameter * 0.5 + config.clearance;
        if dist_sq <= via_keepout * via_keepout {
            bump(&via.net_name, 2, dist_sq);
        }
    }

    let mut ranked: Vec<_> = scores.into_iter().collect();
    ranked.sort_by(|a, b| {
        b.1 .0
            .cmp(&a.1 .0)
            .then_with(|| a.1 .1.total_cmp(&b.1 .1))
            .then_with(|| a.0.cmp(&b.0))
    });
    ranked
        .into_iter()
        .take(recursive_shove_max_candidates())
        .map(|(net, _)| net)
        .collect()
}

pub(crate) fn validation_collision_blocker(
    reason: &str,
    target_net: &str,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
) -> Option<String> {
    for marker in [" violates ", " hits "] {
        let Some((_, tail)) = reason.split_once(marker) else {
            continue;
        };
        for suffix in [" trace", " via", " pad"] {
            if let Some((candidate, _)) = tail.split_once(suffix) {
                let candidate = candidate.trim();
                if detailed_eco_reroutable_net(candidate, target_net, pad_pos) {
                    return Some(candidate.to_string());
                }
            }
        }
    }
    None
}

pub(crate) fn failure_record_repair_enabled() -> bool {
    std::env::var("ROUTER_FAILURE_REPAIR")
        .map(|value| value != "0")
        .unwrap_or(false)
}

pub(crate) fn run_failure_record_repair_pass(
    result: &mut RoutingResult,
    all_layers: &[String],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) {
    let candidates = select_blocker_repair_records(result, pad_pos);
    if candidates.is_empty() {
        return;
    }

    let mut applied = 0usize;
    for record in candidates {
        let mut nets = vec![record.net_name.clone()];
        nets.extend(record.blockers.iter().cloned());
        let pre = result.clone();
        let pre_failed: std::collections::HashSet<String> = pre.failed.iter().cloned().collect();
        let pre_score = routing_proxy_score(&pre, config);

        if let Some((x, y, layer)) = record.location {
            eprintln!(
                "  failure-repair: {} attempting txn with blockers {:?} at ({:.3},{:.3}) L{}",
                record.net_name, record.blockers, x, y, layer
            );
        } else {
            eprintln!(
                "  failure-repair: {} attempting txn with blockers {:?}",
                record.net_name, record.blockers
            );
        }

        for net_name in &nets {
            remove_net_geometry(result, net_name);
        }
        result.refresh_fragment_index(config);

        let mut repaired_all = true;
        let physical_layers = (!all_layers.is_empty()).then_some(all_layers);
        for net_name in &nets {
            match attempt_repair_route_with_physical_layers(
                net_name,
                result,
                pad_pos,
                config,
                0.05,
                physical_layers,
            ) {
                Some((net_routes, net_vias)) => {
                    result.routes.extend(net_routes);
                    result.vias.extend(net_vias);
                    result.failed.retain(|failed| failed != net_name);
                    result.refresh_fragment_index(config);
                }
                None => {
                    repaired_all = false;
                    eprintln!(
                        "  failure-repair: {} txn reroute failed while rebuilding {}",
                        record.net_name, net_name
                    );
                    break;
                }
            }
        }

        if !repaired_all {
            *result = pre;
            continue;
        }

        sweep_trace_via_collisions(result, &config.stackup, "failure-repair");
        sweep_via_track_collisions(result, &config.stackup, "failure-repair");
        sweep_via_via_collisions(result, &config.stackup, "failure-repair");
        sweep_via_pad_collisions(result, &config.stackup, pad_pos, "failure-repair");
        sweep_trace_pad_collisions(result, &config.stackup, pad_pos, "failure-repair");
        sweep_trace_trace_collisions(result, &config.stackup, "failure-repair");

        let new_failures: Vec<String> = result
            .failed
            .iter()
            .filter(|failed| !pre_failed.contains(failed.as_str()))
            .cloned()
            .collect();
        let unresolved: Vec<String> = nets
            .iter()
            .filter(|net_name| result.failed.contains(*net_name))
            .cloned()
            .collect();
        let post_score = routing_proxy_score(result, config);

        if !new_failures.is_empty() || !unresolved.is_empty() || post_score >= pre_score {
            eprintln!(
                "  failure-repair: {} reverted (unresolved={:?}, new_failures={:?}, score {} -> {})",
                record.net_name,
                unresolved,
                new_failures,
                pre_score,
                post_score,
            );
            *result = pre;
            continue;
        }

        result.refresh_fragment_index(config);
        applied += 1;
        eprintln!(
            "  failure-repair: {} committed by rerouting {}",
            record.net_name,
            nets.join(" + ")
        );
    }

    if applied > 0 {
        eprintln!("  failure-repair: committed {} transaction(s)", applied);
    }
}

fn route_pin_access_v3_escape(
    net_name: &str,
    result: &RoutingResult,
    override_data: EscapeOverride,
    stacked_xy: (f64, f64),
    deepest: u8,
    stacked_ps: &crate::obstacles::ViaPadstack,
    obstacles: &crate::obstacles::LayeredObstacles,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) -> Option<(Vec<RouteResult>, Vec<ViaResult>)> {
    let pads = pad_pos.get(net_name).filter(|pads| pads.len() >= 2)?;
    let bga_xy = (override_data.x, override_data.y);
    let dest_pads: Vec<(f64, f64, u8)> = pads
        .iter()
        .filter_map(|&(px, py, _, _, plr, _, _)| {
            let dx = px - bga_xy.0;
            let dy = py - bga_xy.1;
            if (dx * dx + dy * dy).sqrt() < 0.5 {
                None
            } else {
                Some((px, py, plr))
            }
        })
        .collect();
    if dest_pads.is_empty() {
        return None;
    }

    let trace_width = effective_trace_width_for_net(config, net_name);
    let via_keepout = stacked_ps.pad_diameter * 0.5 + stacked_ps.clearance;
    let committed = committed_routes_from_result(result, config, net_name);
    let mut net_routes: Vec<RouteResult> = Vec::new();
    let mut net_vias: Vec<ViaResult> = Vec::new();
    let needs_dogbone = guided_dist_2d((override_data.x, override_data.y), stacked_xy) > 1e-6;
    if needs_dogbone {
        if obstacles.blocks_segment_on_layer_ignoring_pth(
            override_data.x,
            override_data.y,
            stacked_xy.0,
            stacked_xy.1,
            override_data.inner_layer,
            Some(net_name),
        ) {
            return None;
        }
        net_routes.push(RouteResult {
            net_name: net_name.to_string(),
            points: vec![(override_data.x, override_data.y), stacked_xy],
            layer: config.stackup.layer_names[override_data.inner_layer as usize].clone(),
            width: trace_width,
        });
    }
    let mut current = (stacked_xy.0, stacked_xy.1, deepest);
    for &dest in &dest_pads {
        let (route3d, vias) = route_one_net_3d_with_locks(
            net_name,
            current,
            dest,
            obstacles,
            &config.stackup,
            &config.cost_model,
            trace_width,
            0.05,
            true,  // src_layer_locked: must start on deepest escape layer
            false, // tgt_layer_locked: pad layer is fine
            None,
            0.0,
            &committed,
            via_keepout,
        )?;
        extend_route_results_from_route3d(
            net_name,
            &route3d,
            &vias,
            config,
            &mut net_routes,
            &mut net_vias,
        );
        current = dest;
    }

    if net_routes.is_empty() {
        return None;
    }
    let (primary_routes, primary_vias) =
        pin_access_v3_primary_escape_chain(net_name, override_data, result, config);
    net_routes.extend(primary_routes);
    net_vias.extend(primary_vias);
    net_vias.push(ViaResult {
        net_name: net_name.to_string(),
        x: stacked_xy.0,
        y: stacked_xy.1,
        diameter: stacked_ps.pad_diameter,
        drill: stacked_ps.drill,
        layers: (
            config.stackup.layer_names[stacked_ps.from_layer as usize].clone(),
            config.stackup.layer_names[stacked_ps.to_layer as usize].clone(),
        ),
    });
    Some((net_routes, net_vias))
}

pub(crate) struct PinAccessV3OffsetSiteReport {
    pub(crate) sites: Vec<(f64, f64)>,
    pub(crate) via_blocked: usize,
    pub(crate) dogbone_blocked: usize,
}

fn pin_access_v3_has_primary_escape_via(
    net_name: &str,
    x: f64,
    y: f64,
    fanout_layer: u8,
    inner_layer: u8,
    result: &RoutingResult,
    config: &RoutingConfig,
) -> bool {
    const TOL_MM: f64 = 1e-4;
    result.vias.iter().any(|via| {
        via.net_name == net_name && guided_dist_2d((via.x, via.y), (x, y)) <= TOL_MM && {
            let layers = via_signal_layers(via, 255, &config.stackup);
            layers.contains(&fanout_layer) && layers.contains(&inner_layer)
        }
    })
}

fn pin_access_v3_has_primary_escape_route(
    net_name: &str,
    pad: (f64, f64),
    escape: (f64, f64),
    fanout_layer: u8,
    result: &RoutingResult,
    config: &RoutingConfig,
) -> bool {
    const TOL_MM: f64 = 1e-4;
    result.routes.iter().any(|route| {
        route.net_name == net_name
            && signal_layer_index(&config.stackup, &route.layer) == Some(fanout_layer)
            && route.points.windows(2).any(|pair| {
                let a = pair[0];
                let b = pair[1];
                (guided_dist_2d(a, pad) <= TOL_MM && guided_dist_2d(b, escape) <= TOL_MM)
                    || (guided_dist_2d(a, escape) <= TOL_MM && guided_dist_2d(b, pad) <= TOL_MM)
            })
    })
}

fn pin_access_v3_primary_escape_chain(
    net_name: &str,
    override_data: EscapeOverride,
    result: &RoutingResult,
    config: &RoutingConfig,
) -> (Vec<RouteResult>, Vec<ViaResult>) {
    const TOL_MM: f64 = 1e-4;
    let mut routes = Vec::new();
    let mut vias = Vec::new();

    for terminal in config.bga_escape_terminals.iter().filter(|terminal| {
        terminal.net_name == net_name
            && terminal.inner_layer == override_data.inner_layer
            && guided_dist_2d(terminal.escape_position, (override_data.x, override_data.y))
                <= TOL_MM
    }) {
        let stub_len = guided_dist_2d(terminal.pad_position, terminal.escape_position);
        if stub_len > 1e-6
            && !pin_access_v3_has_primary_escape_route(
                net_name,
                terminal.pad_position,
                terminal.escape_position,
                terminal.fanout_layer,
                result,
                config,
            )
        {
            let mut points = vec![terminal.pad_position];
            if let Some(mid) = terminal.mid_point {
                points.push(mid);
            }
            points.push(terminal.escape_position);
            routes.push(RouteResult {
                net_name: net_name.to_string(),
                points,
                layer: config
                    .stackup
                    .layer_names
                    .get(terminal.fanout_layer as usize)
                    .cloned()
                    .unwrap_or_else(|| format!("Layer{}", terminal.fanout_layer)),
                width: effective_trace_width_for_net(config, net_name),
            });
        }

        if !pin_access_v3_has_primary_escape_via(
            net_name,
            terminal.escape_position.0,
            terminal.escape_position.1,
            terminal.fanout_layer,
            terminal.inner_layer,
            result,
            config,
        ) {
            if let Some(padstack) = config
                .stackup
                .padstacks
                .get(terminal.via_padstack_idx as usize)
            {
                vias.push(ViaResult {
                    net_name: net_name.to_string(),
                    x: terminal.escape_position.0,
                    y: terminal.escape_position.1,
                    diameter: padstack.pad_diameter,
                    drill: padstack.drill,
                    layers: (
                        config
                            .stackup
                            .layer_names
                            .get(padstack.from_layer as usize)
                            .cloned()
                            .unwrap_or_else(|| format!("Layer{}", padstack.from_layer)),
                        config
                            .stackup
                            .layer_names
                            .get(padstack.to_layer as usize)
                            .cloned()
                            .unwrap_or_else(|| format!("Layer{}", padstack.to_layer)),
                    ),
                });
            }
        }
    }

    (routes, vias)
}

pub(crate) fn pin_access_v3_offset_site_report(
    net_name: &str,
    override_data: EscapeOverride,
    stacked_ps: &crate::obstacles::ViaPadstack,
    obstacles: &crate::obstacles::LayeredObstacles,
) -> PinAccessV3OffsetSiteReport {
    let mut sites = Vec::new();
    let mut via_blocked = 0usize;
    let mut dogbone_blocked = 0usize;
    for site in pin_access_v3_offset_candidates(override_data.x, override_data.y) {
        if !obstacles.via_fits_at(site.0, site.1, stacked_ps, Some(net_name)) {
            via_blocked += 1;
            continue;
        }
        if obstacles.blocks_segment_on_layer_ignoring_pth(
            override_data.x,
            override_data.y,
            site.0,
            site.1,
            override_data.inner_layer,
            Some(net_name),
        ) {
            dogbone_blocked += 1;
            continue;
        }
        sites.push(site);
    }
    PinAccessV3OffsetSiteReport {
        sites,
        via_blocked,
        dogbone_blocked,
    }
}

fn try_pin_access_v3_offset_escape(
    result: &mut RoutingResult,
    net_name: &str,
    override_data: EscapeOverride,
    deepest: u8,
    stacked_ps: &crate::obstacles::ViaPadstack,
    obstacles: &crate::obstacles::LayeredObstacles,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) -> bool {
    let report = pin_access_v3_offset_site_report(net_name, override_data, stacked_ps, obstacles);
    if report.sites.is_empty() {
        eprintln!(
            "  pin-access v3: {} found no legal offset stacked sites (via_blocked={}, dogbone_blocked={})",
            net_name, report.via_blocked, report.dogbone_blocked
        );
    }
    for site in report.sites {
        let Some((net_routes, net_vias)) = route_pin_access_v3_escape(
            net_name,
            result,
            override_data,
            site,
            deepest,
            stacked_ps,
            obstacles,
            pad_pos,
            config,
        ) else {
            continue;
        };
        if let Some(reason) = rescue_geometry_validation_enabled()
            .then(|| candidate_geometry_collision(&net_routes, &net_vias, result, config))
            .flatten()
        {
            eprintln!(
                "  pin-access v3: {} offset stacked escape at ({:.3},{:.3}) rejected: {}",
                net_name, site.0, site.1, reason
            );
            continue;
        }

        result.routes.extend(net_routes);
        result.vias.extend(net_vias);
        result.failed.retain(|n| n != net_name);
        result.refresh_fragment_index(config);
        eprintln!(
            "  pin-access v3: {} rescued via offset stacked {}↔{} microvia ({:.2}mm) at ({:.3},{:.3})",
            net_name,
            config.stackup.layer_names[stacked_ps.from_layer as usize],
            config.stackup.layer_names[stacked_ps.to_layer as usize],
            stacked_ps.pad_diameter,
            site.0,
            site.1
        );
        return true;
    }
    false
}

fn pin_access_v3_diff_pair_partner(config: &RoutingConfig, net_name: &str) -> Option<String> {
    config.diff_pairs.iter().find_map(|(p, n, _)| {
        if p == net_name {
            Some(n.clone())
        } else if n == net_name {
            Some(p.clone())
        } else {
            None
        }
    })
}

pub(crate) fn pin_access_rebuild_order_with_dependency(
    order: &[String],
    blocked: &str,
    already_rebuilt_blocker: &str,
) -> Option<Vec<String>> {
    let blocked_pos = order.iter().position(|net| net == blocked)?;
    let blocker_pos = order
        .iter()
        .position(|net| net == already_rebuilt_blocker)?;
    if blocker_pos >= blocked_pos {
        return None;
    }
    let mut reordered = order.to_vec();
    let moved = reordered.remove(blocked_pos);
    reordered.insert(blocker_pos, moved);
    Some(reordered)
}

pub(crate) fn pin_access_apply_rebuild_precedence(
    order: &[String],
    precedence: &[(String, String)],
) -> Vec<String> {
    let mut reordered = order.to_vec();
    for _ in 0..precedence.len().max(1) {
        let mut changed = false;
        for (blocked, prior_conflict) in precedence {
            if let Some(next) =
                pin_access_rebuild_order_with_dependency(&reordered, blocked, prior_conflict)
            {
                reordered = next;
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }
    reordered
}

pub(crate) fn pin_access_expand_active_blockers_with_precedence(
    prefix: &[String],
    ordered_blockers: &[String],
    precedence: &[(String, String)],
    limit: usize,
) -> Vec<String> {
    let mut active = prefix.to_vec();
    let mut active_set: std::collections::HashSet<String> = active.iter().cloned().collect();
    let ordered_set: std::collections::HashSet<&str> =
        ordered_blockers.iter().map(String::as_str).collect();

    loop {
        let mut changed = false;
        for (must_rebuild_first, must_rebuild_after) in precedence {
            if active.len() >= limit {
                break;
            }
            if is_power_net(must_rebuild_after) {
                continue;
            }
            if !active_set.contains(must_rebuild_after) {
                continue;
            }
            if active_set.contains(must_rebuild_first) {
                continue;
            }
            if !ordered_set.contains(must_rebuild_first.as_str()) {
                continue;
            }
            active.push(must_rebuild_first.clone());
            active_set.insert(must_rebuild_first.clone());
            changed = true;
        }
        if !changed {
            break;
        }
    }

    pin_access_apply_rebuild_precedence(&active, precedence)
}

pub(crate) fn pin_access_add_ordered_blocker_with_pair_closure(
    ordered_blockers: &mut Vec<String>,
    blocker: String,
    config: &RoutingConfig,
    allow_blocker: impl Fn(&str) -> bool,
) -> Vec<String> {
    let mut added = Vec::new();
    let mut pending = vec![blocker];
    while let Some(candidate) = pending.pop() {
        if ordered_blockers.iter().any(|known| known == &candidate) {
            continue;
        }
        if !allow_blocker(&candidate) {
            continue;
        }
        ordered_blockers.push(candidate.clone());
        added.push(candidate.clone());
        if let Some(partner) = pin_access_v3_diff_pair_partner(config, &candidate) {
            if !ordered_blockers.iter().any(|known| known == &partner)
                && !pending.iter().any(|known| known == &partner)
            {
                pending.push(partner);
            }
        }
    }
    added
}

pub(crate) fn pin_access_record_rebuild_precedence(
    precedence: &mut Vec<(String, String)>,
    must_rebuild_first: &str,
    must_rebuild_after: &str,
) -> bool {
    if must_rebuild_first == must_rebuild_after {
        return false;
    }
    let edge = (
        must_rebuild_first.to_string(),
        must_rebuild_after.to_string(),
    );
    if precedence.iter().any(|known| known == &edge) {
        return false;
    }
    precedence.push(edge);
    true
}

pub(crate) fn pin_access_valid_discovered_blocker(
    discovered: &str,
    target_net: &str,
    rebuilding_blocker: &str,
) -> bool {
    !discovered.is_empty() && discovered != target_net && discovered != rebuilding_blocker
}

pub(crate) fn pin_access_v3_blocker_limit(
    ordered_blocker_count: usize,
    initial_blocker_count: usize,
    recursive_candidate_limit: usize,
) -> usize {
    const PIN_ACCESS_V3_NORMAL_MAX_BLOCKERS: usize = 3;
    const PIN_ACCESS_V3_MAX_DISCOVERED_BLOCKERS: usize = 8;

    let cap = if ordered_blocker_count > initial_blocker_count {
        initial_blocker_count + PIN_ACCESS_V3_MAX_DISCOVERED_BLOCKERS
    } else {
        PIN_ACCESS_V3_NORMAL_MAX_BLOCKERS
    };
    ordered_blocker_count
        .min(recursive_candidate_limit)
        .min(cap)
}

pub(crate) fn pin_access_v3_route_candidate_limit() -> usize {
    configured_nonzero_usize(std::env::var("KVM_PIN_ACCESS_V3_ROUTE_CANDIDATES").ok(), 16)
}

pub(crate) fn pin_access_v3_transaction_limit() -> usize {
    configured_nonzero_usize(std::env::var("KVM_PIN_ACCESS_V3_TRANSACTIONS").ok(), 96)
}

pub(crate) fn pin_access_v3_oracle_closure_scan_limit() -> usize {
    configured_nonzero_usize(std::env::var("KVM_PIN_ACCESS_V3_ORACLE_SCAN").ok(), 16)
}

pub(crate) fn pin_access_v3_oracle_blocker_limit() -> usize {
    configured_nonzero_usize(std::env::var("KVM_PIN_ACCESS_V3_ORACLE_BLOCKERS").ok(), 2)
}

pub(crate) fn pin_access_v3_ordered_blockers_with_oracle<F>(
    target_net: &str,
    blockers: &[String],
    blocker_oracle: &crate::blocker_oracle::BlockerOracle,
    max_closure: usize,
    max_oracle_blockers: usize,
    allow_oracle_blocker: F,
) -> Vec<String>
where
    F: Fn(&str) -> bool,
{
    let mut ordered = blockers.to_vec();
    let mut added = 0usize;
    for blocker in blocker_oracle.blocker_closure(target_net, max_closure) {
        if added >= max_oracle_blockers {
            break;
        }
        if blocker == target_net {
            continue;
        }
        if ordered.iter().any(|known| known == &blocker) {
            continue;
        }
        if !allow_oracle_blocker(&blocker) {
            continue;
        }
        ordered.push(blocker);
        added += 1;
    }
    ordered
}

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub(crate) struct PinAccessV3TransactionKey {
    target_net: String,
    site: (i64, i64),
    active_blockers: Vec<String>,
    rebuild_order: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub(crate) struct PinAccessV3RebuildFailureKey {
    target_net: String,
    active_blockers: Vec<String>,
    rebuild_order: Vec<String>,
    failed_rebuild_net: String,
}

pub(crate) fn pin_access_v3_transaction_key(
    target_net: &str,
    site: (f64, f64),
    active_blockers: &[String],
    rebuild_order: &[String],
) -> PinAccessV3TransactionKey {
    const SITE_QUANT: f64 = 1000.0;
    PinAccessV3TransactionKey {
        target_net: target_net.to_string(),
        site: (
            (site.0 * SITE_QUANT).round() as i64,
            (site.1 * SITE_QUANT).round() as i64,
        ),
        active_blockers: active_blockers.to_vec(),
        rebuild_order: rebuild_order.to_vec(),
    }
}

pub(crate) fn pin_access_v3_rebuild_failure_key(
    target_net: &str,
    active_blockers: &[String],
    rebuild_order: &[String],
    failed_rebuild_net: &str,
) -> PinAccessV3RebuildFailureKey {
    PinAccessV3RebuildFailureKey {
        target_net: target_net.to_string(),
        active_blockers: active_blockers.to_vec(),
        rebuild_order: rebuild_order.to_vec(),
        failed_rebuild_net: failed_rebuild_net.to_string(),
    }
}

fn pin_access_power_access_preflight(
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    plane_map: &std::collections::HashMap<String, String>,
    config: &RoutingConfig,
    all_layers: &[String],
    access_plan: &crate::power_vias::PowerAccessPlan,
) -> crate::power_vias::PowerViaResult {
    crate::power_vias::place_power_vias_bounded_with_access_plan(
        &result.routes,
        &result.vias,
        pad_pos,
        plane_map,
        &config.stackup,
        None,
        (!all_layers.is_empty()).then_some(all_layers),
        Some(access_plan),
    )
}

fn pin_access_power_access_failed_keys(
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    plane_map: &std::collections::HashMap<String, String>,
    config: &RoutingConfig,
    all_layers: &[String],
    access_plan: &crate::power_vias::PowerAccessPlan,
) -> std::collections::HashSet<String> {
    pin_access_power_access_preflight(result, pad_pos, plane_map, config, all_layers, access_plan)
        .failed_pads
        .into_iter()
        .map(|failure| failure.pad_key)
        .collect()
}

#[cfg(test)]
pub(crate) fn pin_access_new_power_access_failures(
    before: &RoutingResult,
    after: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    plane_map: &std::collections::HashMap<String, String>,
    config: &RoutingConfig,
    all_layers: &[String],
) -> Vec<crate::power_vias::PowerAccessFailure> {
    let access_plan = crate::power_vias::plan_power_access_sites(
        pad_pos,
        plane_map,
        &config.stackup,
        Some(all_layers),
    );
    let before_failed = pin_access_power_access_failed_keys(
        before,
        pad_pos,
        plane_map,
        config,
        all_layers,
        &access_plan,
    );
    pin_access_power_access_preflight(after, pad_pos, plane_map, config, all_layers, &access_plan)
        .failed_pads
        .into_iter()
        .filter(|failure| !before_failed.contains(&failure.pad_key))
        .collect()
}

fn pin_access_v3_route_candidates(
    net_name: &str,
    result: &RoutingResult,
    override_data: EscapeOverride,
    deepest: u8,
    stacked_ps: &crate::obstacles::ViaPadstack,
    obstacles: &crate::obstacles::LayeredObstacles,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) -> (
    Vec<(Vec<RouteResult>, Vec<ViaResult>, (f64, f64))>,
    PinAccessV3OffsetSiteReport,
    usize,
) {
    let mut route_candidates = Vec::<(Vec<RouteResult>, Vec<ViaResult>, (f64, f64))>::new();
    if obstacles.via_fits_at(override_data.x, override_data.y, stacked_ps, Some(net_name)) {
        if let Some((net_routes, net_vias)) = route_pin_access_v3_escape(
            net_name,
            result,
            override_data,
            (override_data.x, override_data.y),
            deepest,
            stacked_ps,
            obstacles,
            pad_pos,
            config,
        ) {
            route_candidates.push((net_routes, net_vias, (override_data.x, override_data.y)));
        }
    }

    let offset_report =
        pin_access_v3_offset_site_report(net_name, override_data, stacked_ps, obstacles);
    let mut offset_route_failed = 0usize;
    for site in &offset_report.sites {
        if let Some((net_routes, net_vias)) = route_pin_access_v3_escape(
            net_name,
            result,
            override_data,
            *site,
            deepest,
            stacked_ps,
            obstacles,
            pad_pos,
            config,
        ) {
            route_candidates.push((net_routes, net_vias, *site));
        } else {
            offset_route_failed += 1;
        }
    }

    let route_candidate_limit = pin_access_v3_route_candidate_limit();
    if route_candidates.len() > route_candidate_limit {
        route_candidates.sort_by(|a, b| {
            guided_dist_2d(a.2, (override_data.x, override_data.y))
                .total_cmp(&guided_dist_2d(b.2, (override_data.x, override_data.y)))
                .then_with(|| a.2 .0.total_cmp(&b.2 .0))
                .then_with(|| a.2 .1.total_cmp(&b.2 .1))
        });
        route_candidates.truncate(route_candidate_limit);
        eprintln!(
            "  pin-access v3: {} capped stacked candidates at {} nearest legal site(s)",
            net_name, route_candidate_limit
        );
    }

    (route_candidates, offset_report, offset_route_failed)
}

pub(crate) fn try_pin_access_v3_pair_blocker_transaction(
    result: &mut RoutingResult,
    net_name: &str,
    override_data: EscapeOverride,
    partner_name: &str,
    partner_override: EscapeOverride,
    deepest: u8,
    stacked_ps: &crate::obstacles::ViaPadstack,
    blockers: &[String],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    plane_map: &std::collections::HashMap<String, String>,
    config: &RoutingConfig,
    all_layers: &[String],
) -> bool {
    if !pad_pos.contains_key(partner_name) {
        return false;
    }
    let pre = result.clone();
    let pre_failed: std::collections::HashSet<String> = pre.failed.iter().cloned().collect();
    let pre_score = routing_proxy_score(&pre, config);
    let power_access_plan = crate::power_vias::plan_power_access_sites(
        pad_pos,
        plane_map,
        &config.stackup,
        Some(all_layers),
    );
    let pre_power_access_failed = pin_access_power_access_failed_keys(
        &pre,
        pad_pos,
        plane_map,
        config,
        all_layers,
        &power_access_plan,
    );
    let mut ordered_blockers = pin_access_v3_ordered_blockers_with_oracle(
        net_name,
        blockers,
        &result.blocker_oracle,
        pin_access_v3_oracle_closure_scan_limit(),
        pin_access_v3_oracle_blocker_limit(),
        |blocker| has_committed_geometry(&pre, blocker),
    );
    for blocker in ordered_blockers.clone() {
        pin_access_add_ordered_blocker_with_pair_closure(
            &mut ordered_blockers,
            blocker,
            config,
            |candidate| has_committed_geometry(&pre, candidate),
        );
    }
    for blocker in ordered_blockers.clone() {
        pin_access_add_ordered_blocker_with_pair_closure(
            &mut ordered_blockers,
            blocker,
            config,
            |candidate| has_committed_geometry(&pre, candidate),
        );
    }
    if !ordered_blockers
        .iter()
        .any(|blocker| blocker == partner_name)
    {
        ordered_blockers.insert(0, partner_name.to_string());
    }
    let initial_blocker_count = ordered_blockers.len().max(1);
    let physical_layers = (!all_layers.is_empty()).then_some(all_layers);
    let plane_proxy_blockers: std::collections::HashSet<String> =
        plane_map.keys().cloned().collect();
    let transaction_limit = pin_access_v3_transaction_limit();
    let mut transaction_attempts = 0usize;

    let mut blocker_count = 1usize;
    loop {
        let max_blockers = pin_access_v3_blocker_limit(
            ordered_blockers.len(),
            initial_blocker_count,
            recursive_shove_max_candidates(),
        )
        .max(1);
        if blocker_count > max_blockers {
            break;
        }

        let mut active_blockers = ordered_blockers[..blocker_count].to_vec();
        if !active_blockers
            .iter()
            .any(|blocker| blocker == partner_name)
        {
            active_blockers.insert(0, partner_name.to_string());
        }
        active_blockers.sort();
        active_blockers.dedup();
        let active_plane_blockers: std::collections::BTreeSet<String> = active_blockers
            .iter()
            .filter(|blocker| plane_map.contains_key(blocker.as_str()))
            .cloned()
            .collect();

        let mut base_txn = pre.clone();
        remove_net_geometry(&mut base_txn, net_name);
        remove_net_geometry(&mut base_txn, partner_name);
        for blocker in &active_blockers {
            remove_net_geometry(&mut base_txn, blocker);
        }
        base_txn
            .failed
            .retain(|failed| failed != net_name && failed != partner_name);
        base_txn.refresh_fragment_index(config);

        let excluded_bga_reservation_nets: std::collections::HashSet<String> = active_blockers
            .iter()
            .cloned()
            .chain([net_name.to_string(), partner_name.to_string()])
            .collect();
        let target_obstacles =
            build_rescue_obstacles_with_physical_layers_excluding_bga_reservations(
                net_name,
                &base_txn,
                pad_pos,
                config,
                0.05,
                physical_layers,
                &excluded_bga_reservation_nets,
            );
        let (target_candidates, _, _) = pin_access_v3_route_candidates(
            net_name,
            &base_txn,
            override_data,
            deepest,
            stacked_ps,
            &target_obstacles,
            pad_pos,
            config,
        );
        if target_candidates.is_empty() {
            blocker_count += 1;
            continue;
        }

        for (target_routes, target_vias, target_site) in target_candidates {
            if transaction_attempts >= transaction_limit {
                eprintln!(
                    "  pin-access v3 pair: {} exhausted {} transaction attempt(s) while moving {} + {:?}",
                    net_name, transaction_limit, partner_name, active_blockers
                );
                return false;
            }
            transaction_attempts += 1;
            let mut txn = base_txn.clone();
            if let Some(reason) = rescue_geometry_validation_enabled()
                .then(|| candidate_geometry_collision(&target_routes, &target_vias, &txn, config))
                .flatten()
            {
                eprintln!(
                    "  pin-access v3 pair: {} target site ({:.3},{:.3}) rejected before partner route: {}",
                    net_name, target_site.0, target_site.1, reason
                );
                continue;
            }
            txn.routes.extend(target_routes);
            txn.vias.extend(target_vias);
            txn.refresh_fragment_index(config);

            let partner_obstacles =
                build_rescue_obstacles_with_physical_layers_excluding_bga_reservations(
                    partner_name,
                    &txn,
                    pad_pos,
                    config,
                    0.05,
                    physical_layers,
                    &excluded_bga_reservation_nets,
                );
            let (partner_candidates, _, _) = pin_access_v3_route_candidates(
                partner_name,
                &txn,
                partner_override,
                deepest,
                stacked_ps,
                &partner_obstacles,
                pad_pos,
                config,
            );

            for (partner_routes, partner_vias, partner_site) in partner_candidates {
                let mut pair_txn = txn.clone();
                if let Some(reason) = rescue_geometry_validation_enabled()
                    .then(|| {
                        candidate_geometry_collision(
                            &partner_routes,
                            &partner_vias,
                            &pair_txn,
                            config,
                        )
                    })
                    .flatten()
                {
                    eprintln!(
                        "  pin-access v3 pair: {} partner {} site ({:.3},{:.3}) rejected: {}",
                        net_name, partner_name, partner_site.0, partner_site.1, reason
                    );
                    continue;
                }
                pair_txn.routes.extend(partner_routes);
                pair_txn.vias.extend(partner_vias);
                pair_txn
                    .failed
                    .retain(|failed| failed != net_name && failed != partner_name);
                pair_txn.refresh_fragment_index(config);

                let mut rebuilt_all = true;
                for blocker in &active_blockers {
                    if blocker == partner_name || active_plane_blockers.contains(blocker) {
                        continue;
                    }
                    let mut protected = std::collections::HashSet::from([
                        net_name.to_string(),
                        partner_name.to_string(),
                    ]);
                    let mut discovered_rebuild_blockers = Vec::new();
                    if repair_net_with_recursive_shove_collecting_blockers(
                        blocker,
                        &mut pair_txn,
                        pad_pos,
                        config,
                        0.05,
                        physical_layers,
                        recursive_shove_depth(),
                        &mut protected,
                        &mut discovered_rebuild_blockers,
                        &plane_proxy_blockers,
                    ) {
                        pair_txn.failed.retain(|failed| failed != blocker);
                        pair_txn.refresh_fragment_index(config);
                    } else {
                        for discovered in discovered_rebuild_blockers {
                            if !pin_access_valid_discovered_blocker(&discovered, net_name, blocker)
                            {
                                continue;
                            }
                            let added = pin_access_add_ordered_blocker_with_pair_closure(
                                &mut ordered_blockers,
                                discovered.clone(),
                                config,
                                |candidate| has_committed_geometry(&pre, candidate),
                            );
                            for added_blocker in added {
                                eprintln!(
                                    "  pin-access v3 pair: {} rebuild of {} identified additional blocker {}",
                                    net_name, blocker, added_blocker
                                );
                            }
                        }
                        rebuilt_all = false;
                        eprintln!(
                            "  pin-access v3 pair: {} transaction failed rebuilding blocker {} after pair sites ({:.3},{:.3}) + ({:.3},{:.3})",
                            net_name,
                            blocker,
                            target_site.0,
                            target_site.1,
                            partner_site.0,
                            partner_site.1
                        );
                        break;
                    }
                }
                if !rebuilt_all {
                    continue;
                }

                let power_preflight = pin_access_power_access_preflight(
                    &pair_txn,
                    pad_pos,
                    plane_map,
                    config,
                    all_layers,
                    &power_access_plan,
                );
                let active_plane_failures: Vec<_> = power_preflight
                    .failed_pads
                    .iter()
                    .filter(|failure| active_plane_blockers.contains(&failure.net_name))
                    .cloned()
                    .collect();
                let new_plane_failures: Vec<_> = power_preflight
                    .failed_pads
                    .iter()
                    .filter(|failure| !pre_power_access_failed.contains(&failure.pad_key))
                    .cloned()
                    .collect();
                if !active_plane_failures.is_empty() || !new_plane_failures.is_empty() {
                    eprintln!(
                        "  pin-access v3 pair: {} transaction rejected because plane access would regress (active_failures={:?}, new_failures={:?})",
                        net_name, active_plane_failures, new_plane_failures
                    );
                    continue;
                }
                if !active_plane_blockers.is_empty() {
                    pair_txn.vias.extend(
                        power_preflight
                            .vias
                            .into_iter()
                            .filter(|via| active_plane_blockers.contains(&via.net_name)),
                    );
                    pair_txn.routes.extend(
                        power_preflight
                            .stubs
                            .into_iter()
                            .filter(|route| active_plane_blockers.contains(&route.net_name)),
                    );
                    pair_txn.refresh_fragment_index(config);
                }

                sweep_via_track_collisions_with_physical_layers(
                    &mut pair_txn,
                    &config.stackup,
                    physical_layers,
                    "pin-access-v3-pair",
                );
                sweep_via_via_collisions_with_physical_layers(
                    &mut pair_txn,
                    &config.stackup,
                    physical_layers,
                    "pin-access-v3-pair",
                );
                sweep_via_pad_collisions(
                    &mut pair_txn,
                    &config.stackup,
                    pad_pos,
                    "pin-access-v3-pair",
                );
                sweep_trace_pad_collisions(
                    &mut pair_txn,
                    &config.stackup,
                    pad_pos,
                    "pin-access-v3-pair",
                );
                sweep_trace_trace_collisions(&mut pair_txn, &config.stackup, "pin-access-v3-pair");
                pair_txn.refresh_fragment_index(config);

                let active: std::collections::HashSet<&str> =
                    active_blockers.iter().map(|s| s.as_str()).collect();
                let unresolved_touched: Vec<String> = std::iter::once(net_name)
                    .chain(std::iter::once(partner_name))
                    .chain(active.iter().copied())
                    .filter(|net| pair_txn.failed.iter().any(|failed| failed == *net))
                    .map(str::to_string)
                    .collect();
                let new_failures: Vec<String> = pair_txn
                    .failed
                    .iter()
                    .filter(|failed| {
                        !pre_failed.contains(failed.as_str())
                            && failed.as_str() != net_name
                            && failed.as_str() != partner_name
                            && !active.contains(failed.as_str())
                    })
                    .cloned()
                    .collect();
                let post_score = routing_proxy_score(&pair_txn, config);
                if unresolved_touched.is_empty()
                    && new_failures.is_empty()
                    && post_score < pre_score
                {
                    pair_txn.canonicalize_vias(config);
                    pair_txn.dedup_vias_against_pth_and_clusters(config);
                    pair_txn.refresh_fragment_index(config);
                    eprintln!(
                        "  pin-access v3 pair: {} recovered with partner {} after moving {:?} via ({:.3},{:.3}) + ({:.3},{:.3}) (score {} -> {})",
                        net_name,
                        partner_name,
                        active_blockers,
                        target_site.0,
                        target_site.1,
                        partner_site.0,
                        partner_site.1,
                        pre_score,
                        post_score
                    );
                    *result = pair_txn;
                    return true;
                }

                eprintln!(
                    "  pin-access v3 pair: {} transaction reverted with partner {} (unresolved={:?}, new_failures={:?}, score {} -> {})",
                    net_name, partner_name, unresolved_touched, new_failures, pre_score, post_score
                );
            }
        }
        blocker_count += 1;
    }

    false
}

pub(crate) fn try_pin_access_v3_blocker_transaction(
    result: &mut RoutingResult,
    net_name: &str,
    override_data: EscapeOverride,
    deepest: u8,
    stacked_ps: &crate::obstacles::ViaPadstack,
    blockers: &[String],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    plane_map: &std::collections::HashMap<String, String>,
    escape_overrides: &std::collections::HashMap<String, EscapeOverride>,
    config: &RoutingConfig,
    all_layers: &[String],
) -> bool {
    if blockers.is_empty() {
        return false;
    }

    let pre = result.clone();
    let pre_failed: std::collections::HashSet<String> = pre.failed.iter().cloned().collect();
    let pre_score = routing_proxy_score(&pre, config);
    let pre_board_acceptance = pin_access_board_acceptance(&pre, &pre, pad_pos, plane_map, config);
    let power_access_plan = crate::power_vias::plan_power_access_sites(
        pad_pos,
        plane_map,
        &config.stackup,
        Some(all_layers),
    );
    let plane_proxy_blockers: std::collections::HashSet<String> =
        plane_map.keys().cloned().collect();
    let pre_power_access_failed = pin_access_power_access_failed_keys(
        &pre,
        pad_pos,
        plane_map,
        config,
        all_layers,
        &power_access_plan,
    );
    let mut ordered_blockers = pin_access_v3_ordered_blockers_with_oracle(
        net_name,
        blockers,
        &result.blocker_oracle,
        pin_access_v3_oracle_closure_scan_limit(),
        pin_access_v3_oracle_blocker_limit(),
        |blocker| has_committed_geometry(&pre, blocker),
    );
    let initial_blocker_count = blockers.len();
    let mut rebuild_precedence = Vec::<(String, String)>::new();
    let mut learned_oracle = result.blocker_oracle.clone();
    learned_oracle.record_many(
        net_name,
        blockers.iter().map(String::as_str),
        crate::blocker_oracle::BlockerKind::ValidationCollision,
        "pin-access-v3",
        Some("stacked escape site blocked by existing route/via geometry"),
        Some((override_data.x, override_data.y, deepest)),
    );
    let physical_layers = (!all_layers.is_empty()).then_some(all_layers);
    let transaction_limit = pin_access_v3_transaction_limit();
    let mut transaction_attempts = 0usize;
    let mut attempted_transactions = std::collections::HashSet::<PinAccessV3TransactionKey>::new();
    let mut failed_rebuilds = std::collections::HashSet::<PinAccessV3RebuildFailureKey>::new();
    let mut attempted_active_blocker_sets = std::collections::HashSet::<Vec<String>>::new();
    let mut skipped_duplicate_transactions = 0usize;
    let mut skipped_failed_rebuilds = 0usize;

    let mut blocker_count = 1usize;
    loop {
        let max_blockers = pin_access_v3_blocker_limit(
            ordered_blockers.len(),
            initial_blocker_count,
            recursive_shove_max_candidates(),
        );
        if blocker_count > max_blockers {
            break;
        }
        let active_prefix = &ordered_blockers[..blocker_count];
        let active_blockers = pin_access_expand_active_blockers_with_precedence(
            active_prefix,
            &ordered_blockers,
            &rebuild_precedence,
            max_blockers,
        );
        if !attempted_active_blocker_sets.insert(active_blockers.clone()) {
            blocker_count += 1;
            continue;
        }
        let active_plane_blockers: std::collections::BTreeSet<String> = active_blockers
            .iter()
            .filter(|blocker| plane_map.contains_key(blocker.as_str()))
            .cloned()
            .collect();
        let mut base_txn = pre.clone();
        for blocker in &active_blockers {
            remove_net_geometry(&mut base_txn, blocker);
        }
        base_txn.refresh_fragment_index(config);

        let excluded_bga_reservation_nets: std::collections::HashSet<String> =
            active_blockers.iter().cloned().collect();
        let obstacles = build_rescue_obstacles_with_physical_layers_excluding_bga_reservations(
            net_name,
            &base_txn,
            pad_pos,
            config,
            0.05,
            physical_layers,
            &excluded_bga_reservation_nets,
        );

        let mut route_candidates = Vec::<(Vec<RouteResult>, Vec<ViaResult>, (f64, f64))>::new();
        if obstacles.via_fits_at(override_data.x, override_data.y, stacked_ps, Some(net_name)) {
            if let Some((net_routes, net_vias)) = route_pin_access_v3_escape(
                net_name,
                &base_txn,
                override_data,
                (override_data.x, override_data.y),
                deepest,
                stacked_ps,
                &obstacles,
                pad_pos,
                config,
            ) {
                route_candidates.push((net_routes, net_vias, (override_data.x, override_data.y)));
            }
        }
        let offset_report =
            pin_access_v3_offset_site_report(net_name, override_data, stacked_ps, &obstacles);
        let offset_site_count = offset_report.sites.len();
        let mut offset_route_failed = 0usize;
        for site in offset_report.sites {
            if let Some((net_routes, net_vias)) = route_pin_access_v3_escape(
                net_name,
                &base_txn,
                override_data,
                site,
                deepest,
                stacked_ps,
                &obstacles,
                pad_pos,
                config,
            ) {
                route_candidates.push((net_routes, net_vias, site));
            } else {
                offset_route_failed += 1;
            }
        }
        let route_candidate_limit = pin_access_v3_route_candidate_limit();
        if route_candidates.len() > route_candidate_limit {
            route_candidates.sort_by(|a, b| {
                guided_dist_2d(a.2, (override_data.x, override_data.y))
                    .total_cmp(&guided_dist_2d(b.2, (override_data.x, override_data.y)))
                    .then_with(|| a.2 .0.total_cmp(&b.2 .0))
                    .then_with(|| a.2 .1.total_cmp(&b.2 .1))
            });
            route_candidates.truncate(route_candidate_limit);
            eprintln!(
                "  pin-access v3: {} capped stacked candidates at {} nearest legal site(s)",
                net_name, route_candidate_limit
            );
        }
        if route_candidates.is_empty() {
            eprintln!(
                "  pin-access v3: {} transaction found no stacked candidate after moving {:?} (offset_sites={}, via_blocked={}, dogbone_blocked={}, offset_route_failed={})",
                net_name,
                active_blockers,
                offset_site_count,
                offset_report.via_blocked,
                offset_report.dogbone_blocked,
                offset_route_failed
            );
            blocker_count += 1;
            continue;
        }
        if route_candidates.len() == 1
            && guided_dist_2d(route_candidates[0].2, (override_data.x, override_data.y)) < 1e-6
            && (offset_report.via_blocked > 0
                || offset_report.dogbone_blocked > 0
                || offset_route_failed > 0)
        {
            eprintln!(
                "  pin-access v3: {} transaction only has center stacked candidate after moving {:?} (offset_sites={}, via_blocked={}, dogbone_blocked={}, offset_route_failed={})",
                net_name,
                active_blockers,
                offset_site_count,
                offset_report.via_blocked,
                offset_report.dogbone_blocked,
                offset_route_failed
            );
        }

        let seed_rebuild_order =
            pin_access_apply_rebuild_precedence(&active_blockers, &rebuild_precedence);
        let mut pending_rebuild_orders =
            std::collections::VecDeque::from([seed_rebuild_order.clone()]);
        if seed_rebuild_order != active_blockers {
            pending_rebuild_orders.push_back(active_blockers.clone());
        }
        let mut tried_rebuild_orders = std::collections::HashSet::<Vec<String>>::new();
        while let Some(rebuild_order) = pending_rebuild_orders.pop_front() {
            if !tried_rebuild_orders.insert(rebuild_order.clone()) {
                continue;
            }
            for (net_routes, net_vias, site) in route_candidates.clone() {
                let transaction_key =
                    pin_access_v3_transaction_key(net_name, site, &active_blockers, &rebuild_order);
                if !attempted_transactions.insert(transaction_key) {
                    skipped_duplicate_transactions += 1;
                    continue;
                }
                if rebuild_order.iter().any(|blocker| {
                    failed_rebuilds.contains(&pin_access_v3_rebuild_failure_key(
                        net_name,
                        &active_blockers,
                        &rebuild_order,
                        blocker,
                    ))
                }) {
                    skipped_failed_rebuilds += 1;
                    continue;
                }
                if transaction_attempts >= transaction_limit {
                    eprintln!(
                        "  pin-access v3: {} exhausted {} transaction attempt(s) while moving {:?}",
                        net_name, transaction_limit, active_blockers
                    );
                    result.blocker_oracle = learned_oracle;
                    return false;
                }
                transaction_attempts += 1;
                let mut txn = base_txn.clone();
                if let Some(reason) = rescue_geometry_validation_enabled()
                    .then(|| candidate_geometry_collision(&net_routes, &net_vias, &txn, config))
                    .flatten()
                {
                    if let Some(blocker) = validation_collision_blocker(&reason, net_name, pad_pos)
                        .filter(|blocker| {
                            !ordered_blockers.iter().any(|known| known == blocker)
                                && !active_blockers.iter().any(|active| active == blocker)
                        })
                    {
                        eprintln!(
                            "  pin-access v3: {} validation identified additional blocker {} ({})",
                            net_name, blocker, reason
                        );
                        learned_oracle.record(
                            net_name,
                            &blocker,
                            crate::blocker_oracle::BlockerKind::ValidationCollision,
                            "pin-access-v3",
                            Some(&reason),
                            Some((site.0, site.1, deepest)),
                        );
                        ordered_blockers.push(blocker);
                    }
                    eprintln!(
                    "  pin-access v3: {} transaction rejected before commit with blockers {:?}: {}",
                    net_name, active_blockers, reason
                );
                    continue;
                }

                txn.routes.extend(net_routes);
                txn.vias.extend(net_vias);
                txn.failed.retain(|failed| failed != net_name);
                txn.refresh_fragment_index(config);

                let mut cluster_routed = std::collections::HashSet::<String>::new();
                for cluster_net in &rebuild_order {
                    if active_plane_blockers.contains(cluster_net) {
                        continue;
                    }
                    if !pre_failed.contains(cluster_net.as_str()) {
                        continue;
                    }
                    let Some(cluster_override) = escape_overrides.get(cluster_net.as_str()) else {
                        continue;
                    };
                    if !pad_pos.contains_key(cluster_net.as_str()) {
                        continue;
                    }
                    let cluster_obstacles =
                        build_rescue_obstacles_with_physical_layers_excluding_bga_reservations(
                            cluster_net,
                            &txn,
                            pad_pos,
                            config,
                            0.05,
                            physical_layers,
                            &excluded_bga_reservation_nets,
                        );
                    let (cluster_candidates, cluster_offset_report, cluster_offset_route_failed) =
                        pin_access_v3_route_candidates(
                            cluster_net,
                            &txn,
                            *cluster_override,
                            deepest,
                            stacked_ps,
                            &cluster_obstacles,
                            pad_pos,
                            config,
                        );
                    if cluster_candidates.is_empty() {
                        eprintln!(
                            "  pin-access v3 cluster: {} found no stacked candidate for BGA blocker {} (offset_sites={}, via_blocked={}, dogbone_blocked={}, offset_route_failed={})",
                            net_name,
                            cluster_net,
                            cluster_offset_report.sites.len(),
                            cluster_offset_report.via_blocked,
                            cluster_offset_report.dogbone_blocked,
                            cluster_offset_route_failed
                        );
                        continue;
                    }

                    let mut committed_cluster = false;
                    for (cluster_routes, cluster_vias, cluster_site) in cluster_candidates {
                        if let Some(reason) = rescue_geometry_validation_enabled()
                            .then(|| {
                                candidate_geometry_collision(
                                    &cluster_routes,
                                    &cluster_vias,
                                    &txn,
                                    config,
                                )
                            })
                            .flatten()
                        {
                            eprintln!(
                                "  pin-access v3 cluster: {} BGA blocker {} site ({:.3},{:.3}) rejected: {}",
                                net_name, cluster_net, cluster_site.0, cluster_site.1, reason
                            );
                            continue;
                        }
                        txn.routes.extend(cluster_routes);
                        txn.vias.extend(cluster_vias);
                        txn.failed.retain(|failed| failed != cluster_net);
                        txn.refresh_fragment_index(config);
                        cluster_routed.insert(cluster_net.clone());
                        committed_cluster = true;
                        eprintln!(
                            "  pin-access v3 cluster: {} re-routed BGA blocker {} via stacked escape ({:.3},{:.3})",
                            net_name, cluster_net, cluster_site.0, cluster_site.1
                        );
                        break;
                    }

                    if !committed_cluster {
                        eprintln!(
                            "  pin-access v3 cluster: {} could not re-route BGA blocker {}; falling back to recursive rebuild",
                            net_name, cluster_net
                        );
                    }
                }

                let mut rebuilt_all = true;
                let mut failed_rebuild_net: Option<String> = None;
                for blocker in &rebuild_order {
                    if active_plane_blockers.contains(blocker) {
                        continue;
                    }
                    if cluster_routed.contains(blocker) {
                        continue;
                    }
                    let mut protected = std::collections::HashSet::from([net_name.to_string()]);
                    protected.extend(cluster_routed.iter().cloned());
                    let mut discovered_rebuild_blockers = Vec::new();
                    if repair_net_with_recursive_shove_collecting_blockers(
                        blocker,
                        &mut txn,
                        pad_pos,
                        config,
                        0.05,
                        physical_layers,
                        recursive_shove_depth(),
                        &mut protected,
                        &mut discovered_rebuild_blockers,
                        &plane_proxy_blockers,
                    ) {
                        txn.failed.retain(|failed| failed != blocker);
                        txn.refresh_fragment_index(config);
                    } else {
                        for discovered in discovered_rebuild_blockers {
                            if !pin_access_valid_discovered_blocker(&discovered, net_name, blocker)
                            {
                                continue;
                            }
                            if let Some(reordered) = pin_access_rebuild_order_with_dependency(
                                &rebuild_order,
                                blocker,
                                &discovered,
                            ) {
                                pin_access_record_rebuild_precedence(
                                    &mut rebuild_precedence,
                                    blocker,
                                    &discovered,
                                );
                                learned_oracle.record_precedence(
                                    blocker,
                                    &discovered,
                                    "pin-access-v3",
                                    Some("blocker rebuild conflicted with already rebuilt net"),
                                );
                                learned_oracle.record(
                                    blocker,
                                    &discovered,
                                    crate::blocker_oracle::BlockerKind::RecursiveShove,
                                    "pin-access-v3",
                                    Some("blocker rebuild discovered recursive shove blocker"),
                                    Some((site.0, site.1, deepest)),
                                );
                                eprintln!(
                                "  pin-access v3: {} retrying rebuild order {:?} after {} conflicted with already-rebuilt {}",
                                net_name, reordered, blocker, discovered
                            );
                                pending_rebuild_orders.push_back(reordered);
                            } else {
                                pin_access_record_rebuild_precedence(
                                    &mut rebuild_precedence,
                                    &discovered,
                                    blocker,
                                );
                                learned_oracle.record_precedence(
                                    &discovered,
                                    blocker,
                                    "pin-access-v3",
                                    Some("discovered blocker must rebuild before current blocker"),
                                );
                                learned_oracle.record(
                                    blocker,
                                    &discovered,
                                    crate::blocker_oracle::BlockerKind::RecursiveShove,
                                    "pin-access-v3",
                                    Some("blocker rebuild discovered recursive shove blocker"),
                                    Some((site.0, site.1, deepest)),
                                );
                            }
                            if !active_blockers.iter().any(|active| active == &discovered) {
                                let added = pin_access_add_ordered_blocker_with_pair_closure(
                                    &mut ordered_blockers,
                                    discovered.clone(),
                                    config,
                                    |candidate| has_committed_geometry(&pre, candidate),
                                );
                                for added_blocker in added {
                                    eprintln!(
                                        "  pin-access v3: {} rebuild of {} identified additional blocker {}",
                                        net_name, blocker, added_blocker
                                    );
                                }
                            }
                        }
                        rebuilt_all = false;
                        failed_rebuild_net = Some(blocker.clone());
                        eprintln!(
                        "  pin-access v3: {} transaction failed rebuilding blocker {} after stacked site ({:.3},{:.3}) with order {:?}",
                        net_name, blocker, site.0, site.1, rebuild_order
                    );
                        break;
                    }
                }
                if !rebuilt_all {
                    if let Some(failed_rebuild_net) = failed_rebuild_net {
                        failed_rebuilds.insert(pin_access_v3_rebuild_failure_key(
                            net_name,
                            &active_blockers,
                            &rebuild_order,
                            &failed_rebuild_net,
                        ));
                    }
                    continue;
                }

                let power_preflight = pin_access_power_access_preflight(
                    &txn,
                    pad_pos,
                    plane_map,
                    config,
                    all_layers,
                    &power_access_plan,
                );
                let active_plane_failures: Vec<_> = power_preflight
                    .failed_pads
                    .iter()
                    .filter(|failure| active_plane_blockers.contains(&failure.net_name))
                    .cloned()
                    .collect();
                let new_plane_failures: Vec<_> = power_preflight
                    .failed_pads
                    .iter()
                    .filter(|failure| !pre_power_access_failed.contains(&failure.pad_key))
                    .cloned()
                    .collect();
                if !active_plane_failures.is_empty() || !new_plane_failures.is_empty() {
                    eprintln!(
                        "  pin-access v3: {} transaction rejected because plane access would regress (active_failures={:?}, new_failures={:?})",
                        net_name, active_plane_failures, new_plane_failures
                    );
                    continue;
                }
                if !active_plane_blockers.is_empty() {
                    txn.vias.extend(
                        power_preflight
                            .vias
                            .into_iter()
                            .filter(|via| active_plane_blockers.contains(&via.net_name)),
                    );
                    txn.routes.extend(
                        power_preflight
                            .stubs
                            .into_iter()
                            .filter(|route| active_plane_blockers.contains(&route.net_name)),
                    );
                    txn.refresh_fragment_index(config);
                }

                sweep_via_track_collisions_with_physical_layers(
                    &mut txn,
                    &config.stackup,
                    physical_layers,
                    "pin-access-v3",
                );
                sweep_via_via_collisions_with_physical_layers(
                    &mut txn,
                    &config.stackup,
                    physical_layers,
                    "pin-access-v3",
                );
                sweep_via_pad_collisions(&mut txn, &config.stackup, pad_pos, "pin-access-v3");
                sweep_trace_pad_collisions(&mut txn, &config.stackup, pad_pos, "pin-access-v3");
                sweep_trace_trace_collisions(&mut txn, &config.stackup, "pin-access-v3");
                txn.refresh_fragment_index(config);

                let active: std::collections::HashSet<&str> =
                    active_blockers.iter().map(|s| s.as_str()).collect();
                let mut touched_nets = Vec::with_capacity(1 + active_blockers.len());
                touched_nets.push(net_name.to_string());
                touched_nets.extend(
                    active_blockers
                        .iter()
                        .filter(|blocker| !active_plane_blockers.contains(*blocker))
                        .cloned(),
                );
                let unresolved_touched: Vec<String> = std::iter::once(net_name)
                    .chain(active.iter().copied())
                    .filter(|net| txn.failed.iter().any(|failed| failed == *net))
                    .map(str::to_string)
                    .collect();
                let new_failures: Vec<String> = txn
                    .failed
                    .iter()
                    .filter(|failed| {
                        !pre_failed.contains(failed.as_str())
                            && failed.as_str() != net_name
                            && !active.contains(failed.as_str())
                    })
                    .cloned()
                    .collect();
                let post_score = routing_proxy_score(&txn, config);
                touched_nets.extend(
                    geometry_changed_nets(&pre, &txn)
                        .into_iter()
                        .filter(|net| !active_plane_blockers.contains(net)),
                );
                let component_regressions =
                    touched_net_component_regressions(&pre, &txn, &touched_nets, pad_pos, config);
                let board_acceptance =
                    pin_access_board_acceptance(&pre, &txn, pad_pos, plane_map, config);
                if unresolved_touched.is_empty()
                    && new_failures.is_empty()
                    && component_regressions.is_empty()
                    && board_acceptance.score < pre_board_acceptance.score
                {
                    txn.canonicalize_vias(config);
                    txn.dedup_vias_against_pth_and_clusters(config);
                    txn.refresh_fragment_index(config);
                    txn.blocker_oracle = learned_oracle.clone();
                    if skipped_duplicate_transactions > 0 || skipped_failed_rebuilds > 0 {
                        eprintln!(
                            "  pin-access v3: {} skipped {} duplicate transaction(s), {} known-failed rebuild replay(s)",
                            net_name, skipped_duplicate_transactions, skipped_failed_rebuilds
                        );
                    }
                    eprintln!(
                    "  pin-access v3: {} recovered by stacked escape after moving {:?} via ({:.3},{:.3}) (proxy {} -> {}, board {} -> {}, healthy_changed={:?})",
                    net_name, active_blockers, site.0, site.1, pre_score, post_score, pre_board_acceptance.score, board_acceptance.score, board_acceptance.healthy_changed_nets
                );
                    *result = txn;
                    return true;
                }

                eprintln!(
                "  pin-access v3: {} transaction reverted with blockers {:?} via ({:.3},{:.3}) (unresolved={:?}, new_failures={:?}, component_regressions={:?}, proxy {} -> {}, board {} -> {}, healthy_changed={:?}, fragmented={:?})",
                net_name, rebuild_order, site.0, site.1, unresolved_touched, new_failures, component_regressions, pre_score, post_score, pre_board_acceptance.score, board_acceptance.score, board_acceptance.healthy_changed_nets, board_acceptance.fragmented_nets
            );
            }
        }
        blocker_count += 1;
    }

    if skipped_duplicate_transactions > 0 || skipped_failed_rebuilds > 0 {
        eprintln!(
            "  pin-access v3: {} skipped {} duplicate transaction(s), {} known-failed rebuild replay(s)",
            net_name, skipped_duplicate_transactions, skipped_failed_rebuilds
        );
    }
    result.blocker_oracle = learned_oracle;
    false
}

/// Pin-Access Oracle v3: stacked-via rescue for BGA-stuck nets.
///
/// Targets the failure mode where the BGA fanout pre-pass emitted a
/// microvia (F.Cu→In1.Cu) for a net but main routing on In1.Cu around the
/// BGA still hit "0 layer_edges" — typically because adjacent BGA balls
/// have already filled In1.Cu with their own escapes, leaving no path out.
///
/// Strategy: for each failed net that has an `EscapeOverride`, attempt to
/// add a stacked **through-via** at the escape position spanning F.Cu→B.Cu.
/// That gives A* a B.Cu starting point where the inner-layer congestion
/// cannot reach. If the through-via fits and a route from B.Cu to the
/// destination is found, commit both. The new via merges with the existing
/// fanout microvia at the same (net, x, y) during canonicalisation.
///
/// Conservative semantics: snapshot before each net, only commit if the
/// route lands without geometry validation rejection. Same-net via overlap
/// is fine (canonicalize widens the span); foreign-net keepout is checked
/// via `via_fits_at`.
pub(crate) fn run_pin_access_v3_rescue(
    result: &mut RoutingResult,
    escape_overrides: &std::collections::HashMap<String, EscapeOverride>,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    plane_map: &std::collections::HashMap<String, String>,
    config: &RoutingConfig,
    all_layers: &[String],
) {
    if escape_overrides.is_empty() || result.failed.is_empty() {
        return;
    }

    let stackup = &config.stackup;
    let f_cu = match signal_layer_index(stackup, "F.Cu") {
        Some(idx) => idx,
        None => return,
    };
    // Deepest signal layer (typically B.Cu).
    let deepest: u8 = match stackup.layer_names.last() {
        Some(name) => match signal_layer_index(stackup, name) {
            Some(idx) => idx,
            None => return,
        },
        None => return,
    };
    if deepest == f_cu {
        return; // single-layer board, nothing to do
    }

    let mut candidates: Vec<String> = result
        .failed
        .iter()
        .filter(|n| escape_overrides.contains_key(n.as_str()))
        .filter(|n| !plane_map.contains_key(n.as_str()))
        .filter(|n| pad_pos.contains_key(n.as_str()))
        .cloned()
        .collect();
    candidates.sort();
    candidates.dedup();
    if candidates.is_empty() {
        return;
    }

    eprintln!(
        "  pin-access v3: attempting {} BGA-stuck net(s): {:?}",
        candidates.len(),
        candidates,
    );

    let mut rescued = 0usize;
    for net_name in &candidates {
        let override_data = match escape_overrides.get(net_name.as_str()) {
            Some(o) => *o,
            None => continue,
        };
        if !pad_pos
            .get(net_name.as_str())
            .is_some_and(|pads| pads.len() >= 2)
        {
            continue;
        }
        let pre = result.clone();

        // Pick a padstack that spans inner_layer↔deepest (typically
        // In1.Cu↔B.Cu) and has the smallest pad_diameter. The fanout pre-
        // pass already provides F.Cu↔inner_layer; we add this stacked drop
        // so A* can route on the deeper layer where the BGA-area
        // congestion can't reach. At 0.5mm BGA pitch the stacked-microvia
        // padstack is what fits — the through-via padstack is too big.
        let stacked_pick = stackup
            .padstacks
            .iter()
            .enumerate()
            .filter(|(_, ps)| {
                let lo = ps.from_layer.min(ps.to_layer);
                let hi = ps.from_layer.max(ps.to_layer);
                lo == override_data.inner_layer && hi == deepest
            })
            .min_by(|a, b| {
                a.1.pad_diameter
                    .partial_cmp(&b.1.pad_diameter)
                    .unwrap_or(std::cmp::Ordering::Equal)
            });
        let stacked_ps = match stacked_pick {
            Some((_, ps)) => ps.clone(),
            None => {
                eprintln!(
                    "  pin-access v3: {} no padstack spans {}↔{} — skip",
                    net_name,
                    stackup.layer_names[override_data.inner_layer as usize],
                    stackup.layer_names[deepest as usize]
                );
                continue;
            }
        };

        let obstacles = build_rescue_obstacles_with_physical_layers(
            net_name.as_str(),
            result,
            pad_pos,
            config,
            0.05, // tight clearance — v3 is the last line of defense
            (!all_layers.is_empty()).then_some(all_layers),
        );

        if !obstacles.via_fits_at(
            override_data.x,
            override_data.y,
            &stacked_ps,
            Some(net_name.as_str()),
        ) {
            if try_pin_access_v3_offset_escape(
                result,
                net_name.as_str(),
                override_data,
                deepest,
                &stacked_ps,
                &obstacles,
                pad_pos,
                config,
            ) {
                rescued += 1;
                continue;
            }
            let blockers = bga_escape_site_route_blockers(
                net_name.as_str(),
                result,
                pad_pos,
                config,
                override_data.x,
                override_data.y,
                &stacked_ps,
            );
            if let Some(partner_name) = pin_access_v3_diff_pair_partner(config, net_name.as_str()) {
                if let Some(partner_override) = escape_overrides.get(partner_name.as_str()) {
                    if try_pin_access_v3_pair_blocker_transaction(
                        result,
                        net_name.as_str(),
                        override_data,
                        partner_name.as_str(),
                        *partner_override,
                        deepest,
                        &stacked_ps,
                        &blockers,
                        pad_pos,
                        plane_map,
                        config,
                        all_layers,
                    ) {
                        rescued += 1;
                        continue;
                    }
                }
            }
            if try_pin_access_v3_blocker_transaction(
                result,
                net_name.as_str(),
                override_data,
                deepest,
                &stacked_ps,
                &blockers,
                pad_pos,
                plane_map,
                escape_overrides,
                config,
                all_layers,
            ) {
                rescued += 1;
                continue;
            }
            let blocker = blockers.first().cloned().unwrap_or_else(|| "?".to_string());
            eprintln!(
                "  pin-access v3: {} stacked microvia ({:.2}mm) at ({:.3},{:.3}) blocked by {} — skip",
                net_name, stacked_ps.pad_diameter, override_data.x, override_data.y, blocker
            );
            continue;
        }

        let Some((net_routes, net_vias)) = route_pin_access_v3_escape(
            net_name.as_str(),
            result,
            override_data,
            (override_data.x, override_data.y),
            deepest,
            &stacked_ps,
            &obstacles,
            pad_pos,
            config,
        ) else {
            if try_pin_access_v3_offset_escape(
                result,
                net_name.as_str(),
                override_data,
                deepest,
                &stacked_ps,
                &obstacles,
                pad_pos,
                config,
            ) {
                rescued += 1;
                continue;
            }
            if let Some(partner_name) = pin_access_v3_diff_pair_partner(config, net_name.as_str()) {
                if let Some(partner_override) = escape_overrides.get(partner_name.as_str()) {
                    let mut blockers = recursive_shove_candidate_blockers(
                        net_name.as_str(),
                        result,
                        pad_pos,
                        &std::collections::HashSet::new(),
                    );
                    if !blockers.iter().any(|blocker| blocker == &partner_name) {
                        blockers.insert(0, partner_name.clone());
                    }
                    if try_pin_access_v3_pair_blocker_transaction(
                        result,
                        net_name.as_str(),
                        override_data,
                        partner_name.as_str(),
                        *partner_override,
                        deepest,
                        &stacked_ps,
                        &blockers,
                        pad_pos,
                        plane_map,
                        config,
                        all_layers,
                    ) {
                        rescued += 1;
                        continue;
                    }
                }
            }
            *result = pre;
            eprintln!(
                "  pin-access v3: {} reroute from {} failed",
                net_name, stackup.layer_names[deepest as usize]
            );
            continue;
        };

        result.routes.extend(net_routes);
        result.vias.extend(net_vias);
        result.failed.retain(|n| n != net_name);
        result.refresh_fragment_index(config);
        rescued += 1;
        eprintln!(
            "  pin-access v3: {} rescued via stacked {}↔{} microvia ({:.2}mm) at ({:.3},{:.3})",
            net_name,
            stackup.layer_names[stacked_ps.from_layer as usize],
            stackup.layer_names[stacked_ps.to_layer as usize],
            stacked_ps.pad_diameter,
            override_data.x,
            override_data.y
        );
    }

    if rescued > 0 {
        result.canonicalize_vias(config);
        result.dedup_vias_against_pth_and_clusters(config);
        result.refresh_fragment_index(config);
        eprintln!("  pin-access v3: rescued {} net(s)", rescued);
    }
}

pub(crate) fn run_short_repair_pass(
    result: &mut RoutingResult,
    all_layers: &[String],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) {
    use crate::obstacles::Obstacle;

    if config.short_repair_hints.is_empty() {
        return;
    }

    const SHORT_RESCUE_CLEARANCE: f64 = 0.05;
    const MAX_SHORT_REPAIR_PINS: usize = 4;
    const SITE_QUANT: f64 = 10_000.0;

    let mut applied = 0usize;
    let mut seen = std::collections::HashSet::<(String, i64, i64, u8)>::new();

    for hint in &config.short_repair_hints {
        let key = (
            hint.net_name.clone(),
            (hint.location.0 * SITE_QUANT).round() as i64,
            (hint.location.1 * SITE_QUANT).round() as i64,
            hint.location.2,
        );
        if !seen.insert(key) {
            continue;
        }

        let pin_count = routed_pin_count(&hint.net_name, pad_pos);
        if !(2..=MAX_SHORT_REPAIR_PINS).contains(&pin_count) {
            continue;
        }

        let pre = result.clone();
        let pre_failed: std::collections::HashSet<String> = pre.failed.iter().cloned().collect();
        let pre_score = routing_proxy_score(&pre, config);

        eprintln!(
            "  short-repair: {} reroute away from ({:.3},{:.3}) L{} blockers={:?}",
            hint.net_name, hint.location.0, hint.location.1, hint.location.2, hint.blockers
        );

        remove_net_geometry(result, &hint.net_name);
        result.refresh_fragment_index(config);

        let physical_layers = (!all_layers.is_empty()).then_some(all_layers);
        let mut obstacles = build_rescue_obstacles_with_physical_layers(
            &hint.net_name,
            result,
            pad_pos,
            config,
            SHORT_RESCUE_CLEARANCE,
            physical_layers,
        );
        let radius = hint.radius_mm.max(config.trace_width * 0.5).max(0.05);
        obstacles.push(Obstacle {
            x_min: hint.location.0 - radius,
            y_min: hint.location.1 - radius,
            x_max: hint.location.0 + radius,
            y_max: hint.location.1 + radius,
            net: format!("__short_repair__{}", hint.net_name),
            layer: hint.location.2,
        });

        let Some((net_routes, net_vias)) = attempt_repair_route_with_obstacles(
            &hint.net_name,
            result,
            pad_pos,
            config,
            &obstacles,
        ) else {
            eprintln!(
                "  short-repair: {} reroute failed at short site",
                hint.net_name
            );
            *result = pre;
            continue;
        };

        result.routes.extend(net_routes);
        result.vias.extend(net_vias);
        result.failed.retain(|failed| failed != &hint.net_name);
        result.refresh_fragment_index(config);

        sweep_via_track_collisions(result, &config.stackup, "short-repair");
        sweep_via_via_collisions(result, &config.stackup, "short-repair");
        sweep_via_pad_collisions(result, &config.stackup, pad_pos, "short-repair");
        sweep_trace_pad_collisions(result, &config.stackup, pad_pos, "short-repair");
        sweep_trace_trace_collisions(result, &config.stackup, "short-repair");

        let new_failures: Vec<String> = result
            .failed
            .iter()
            .filter(|failed| !pre_failed.contains(failed.as_str()))
            .cloned()
            .collect();
        let post_score = routing_proxy_score(result, config);

        if result.failed.contains(&hint.net_name)
            || !new_failures.is_empty()
            || post_score >= pre_score
        {
            eprintln!(
                "  short-repair: {} reverted (new_failures={:?}, score {} -> {})",
                hint.net_name, new_failures, pre_score, post_score,
            );
            *result = pre;
            continue;
        }

        result.refresh_fragment_index(config);
        applied += 1;
        eprintln!(
            "  short-repair: {} committed by avoiding short site",
            hint.net_name
        );
    }

    if applied > 0 {
        eprintln!("  short-repair: committed {} reroute(s)", applied);
    }
}

pub fn drop_short_hint_vias(
    result: &mut RoutingResult,
    hints: &[ShortRepairHint],
    config: &RoutingConfig,
) -> usize {
    const SHORT_VIA_SITE_TOLERANCE_MM: f64 = 0.025;
    const STACK_SITE_TOLERANCE_MM: f64 = 0.0001;

    if hints.is_empty() || result.vias.is_empty() {
        return 0;
    }

    let mut drop_reasons = std::collections::HashMap::<usize, ShortRepairHint>::new();

    for hint in hints {
        let tol_sq = SHORT_VIA_SITE_TOLERANCE_MM * SHORT_VIA_SITE_TOLERANCE_MM;
        for (idx, via) in result.vias.iter().enumerate() {
            if via.net_name != hint.net_name {
                continue;
            }
            let dx = via.x - hint.location.0;
            let dy = via.y - hint.location.1;
            if dx * dx + dy * dy > tol_sq {
                continue;
            }
            if hint.location.2 != crate::obstacles::LAYER_ALL {
                let layers = via_signal_layers(via, hint.location.2, &config.stackup);
                if !layers.contains(&hint.location.2) {
                    continue;
                }
            }
            drop_reasons.entry(idx).or_insert_with(|| hint.clone());
        }
    }

    let seed_indices: Vec<usize> = drop_reasons.keys().copied().collect();
    for seed_idx in seed_indices {
        let Some(seed_via) = result.vias.get(seed_idx) else {
            continue;
        };
        let Some(reason) = drop_reasons.get(&seed_idx).cloned() else {
            continue;
        };
        for (idx, via) in result.vias.iter().enumerate() {
            if via.net_name != seed_via.net_name {
                continue;
            }
            if (via.x - seed_via.x).abs() <= STACK_SITE_TOLERANCE_MM
                && (via.y - seed_via.y).abs() <= STACK_SITE_TOLERANCE_MM
            {
                drop_reasons.entry(idx).or_insert_with(|| reason.clone());
            }
        }
    }

    let mut drops: Vec<usize> = drop_reasons.keys().copied().collect();
    drops.sort_unstable();
    drops.dedup();
    let dropped_count = drops.len();

    for idx in drops.into_iter().rev() {
        let reason = drop_reasons
            .remove(&idx)
            .unwrap_or_else(|| ShortRepairHint {
                net_name: result.vias[idx].net_name.clone(),
                location: (
                    result.vias[idx].x,
                    result.vias[idx].y,
                    crate::obstacles::LAYER_ALL,
                ),
                radius_mm: SHORT_VIA_SITE_TOLERANCE_MM,
                blockers: Vec::new(),
            });
        let via = result.vias.remove(idx);
        eprintln!(
            "  short-via-drop: drop {} via ({:.3},{:.3}) {}↔{} from exact DRC short blockers={:?}",
            via.net_name, via.x, via.y, via.layers.0, via.layers.1, reason.blockers
        );
        if !result.failed.contains(&via.net_name) {
            result.failed.push(via.net_name.clone());
        }
        let record_layer = via_signal_layers(&via, reason.location.2, &config.stackup)
            .into_iter()
            .next()
            .unwrap_or(reason.location.2);
        result.push_failure_record(
            via.net_name,
            RoutingEventKind::ViaPadCollisionDrop,
            "short-via-drop",
            format!(
                "via ({:.3},{:.3}) {}↔{} removed from exact DRC short",
                via.x, via.y, via.layers.0, via.layers.1
            ),
            Some((via.x, via.y, record_layer)),
            reason.blockers,
        );
    }

    if dropped_count > 0 {
        result.refresh_fragment_index(config);
    }
    dropped_count
}

pub fn drop_short_hint_tracks(
    result: &mut RoutingResult,
    hints: &[ShortRepairHint],
    config: &RoutingConfig,
) -> usize {
    const SHORT_TRACK_SITE_TOLERANCE_MM: f64 = 0.08;

    if hints.is_empty() || result.routes.is_empty() {
        return 0;
    }

    let mut dropped = 0usize;
    let mut seen = std::collections::HashSet::<(String, i64, i64, u8)>::new();

    for hint in hints {
        let key = (
            hint.net_name.clone(),
            (hint.location.0 * 10_000.0).round() as i64,
            (hint.location.1 * 10_000.0).round() as i64,
            hint.location.2,
        );
        if !seen.insert(key) {
            continue;
        }

        let mut best: Option<(usize, usize, f64, u8)> = None;
        let tolerance = hint.radius_mm.max(SHORT_TRACK_SITE_TOLERANCE_MM);

        for (route_idx, route) in result.routes.iter().enumerate() {
            if route.net_name != hint.net_name {
                continue;
            }
            let Some(route_layer) = signal_layer_index(&config.stackup, &route.layer) else {
                continue;
            };
            if hint.location.2 != crate::obstacles::LAYER_ALL && route_layer != hint.location.2 {
                continue;
            }
            for (seg_idx, window) in route.points.windows(2).enumerate() {
                let Some(proj) = project_point_onto_segment(
                    (hint.location.0, hint.location.1),
                    window[0],
                    window[1],
                ) else {
                    continue;
                };
                let dist = guided_dist_2d(proj, (hint.location.0, hint.location.1));
                if dist > tolerance {
                    continue;
                }
                if best
                    .map(|(_, _, best_dist, _)| dist < best_dist)
                    .unwrap_or(true)
                {
                    best = Some((route_idx, seg_idx, dist, route_layer));
                }
            }
        }

        let Some((route_idx, seg_idx, _dist, route_layer)) = best else {
            continue;
        };
        let route = result.routes.remove(route_idx);
        let seg_a = route.points[seg_idx];
        let seg_b = route.points[seg_idx + 1];

        let mut replacements = Vec::new();
        if seg_idx + 1 >= 2 {
            let before = route.points[..=seg_idx].to_vec();
            if before.len() >= 2 {
                replacements.push(RouteResult {
                    net_name: route.net_name.clone(),
                    points: before,
                    layer: route.layer.clone(),
                    width: route.width,
                });
            }
        }
        let after = route.points[seg_idx + 1..].to_vec();
        if after.len() >= 2 {
            replacements.push(RouteResult {
                net_name: route.net_name.clone(),
                points: after,
                layer: route.layer.clone(),
                width: route.width,
            });
        }
        for replacement in replacements.into_iter().rev() {
            result.routes.insert(route_idx, replacement);
        }

        eprintln!(
            "  short-track-drop: drop {} trace on {} seg ({:.3},{:.3})→({:.3},{:.3}) from exact DRC short blockers={:?}",
            route.net_name, route.layer, seg_a.0, seg_a.1, seg_b.0, seg_b.1, hint.blockers
        );
        if !result.failed.contains(&route.net_name) {
            result.failed.push(route.net_name.clone());
        }
        result.push_failure_record(
            route.net_name,
            RoutingEventKind::TracePadCollisionDrop,
            "short-track-drop",
            format!(
                "trace on {} seg ({:.3},{:.3})→({:.3},{:.3}) removed from exact DRC short",
                route.layer, seg_a.0, seg_a.1, seg_b.0, seg_b.1
            ),
            Some((hint.location.0, hint.location.1, route_layer)),
            hint.blockers.clone(),
        );
        dropped += 1;
    }

    if dropped > 0 {
        result.refresh_fragment_index(config);
    }
    dropped
}
