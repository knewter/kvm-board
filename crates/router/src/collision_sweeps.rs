//! Geometric collision sweeps over committed routes / vias / pads.
//!
//! Pure detection helpers used by the per-net router and ripup logic
//! after a route has been committed: spot violations between newly
//! placed geometry and pre-existing geometry from other nets.
//! All functions are pure (read-only) except `remove_route_segment`,
//! which mutates a `RouteResult` in place to drop a segment that a
//! sweep flagged.

use crate::router::{
    signal_layer_index, via_span_layer_indices, via_span_signal_layer_indices, RouteResult,
    RoutingConfig, RoutingEventKind, RoutingEventRecord, RoutingResult, ViaResult,
};

/// Drop vias that physically overlap foreign traces on layers they span.
/// Returns the names of nets whose vias were dropped.
pub(crate) fn sweep_via_track_collisions(
    result: &mut RoutingResult,
    stackup: &crate::geometry::Stackup,
    label: &str,
) {
    sweep_via_track_collisions_with_physical_layers(result, stackup, None, label);
}

pub(crate) fn sweep_via_track_collisions_with_physical_layers(
    result: &mut RoutingResult,
    stackup: &crate::geometry::Stackup,
    physical_layers: Option<&[String]>,
    label: &str,
) {
    sweep_via_track_collisions_with_physical_layers_and_bga_reservations(
        result,
        stackup,
        physical_layers,
        label,
        &[],
    );
}

pub(crate) fn sweep_via_track_collisions_with_physical_layers_and_bga_reservations(
    result: &mut RoutingResult,
    stackup: &crate::geometry::Stackup,
    physical_layers: Option<&[String]>,
    label: &str,
    bga_escape_site_reservations: &[crate::obstacles::Obstacle],
) {
    let mut drops: Vec<usize> = Vec::new();
    let mut route_drops: std::collections::HashSet<usize> = std::collections::HashSet::new();
    let mut records: Vec<RoutingEventRecord> = Vec::new();
    const DRU_MIN_CLEARANCE: f64 = 0.05;
    for (vi, via) in result.vias.iter().enumerate() {
        let via_layers = physical_layers
            .map(|layers| {
                via_span_signal_layer_indices(stackup, layers, &via.layers.0, &via.layers.1)
            })
            .unwrap_or_else(|| via_span_layer_indices(stackup, &via.layers.0, &via.layers.1));
        if via_layers.is_empty() {
            continue;
        }
        let via_clearance = via.diameter * 0.5 + DRU_MIN_CLEARANCE;
        for (route_idx, route) in result.routes.iter().enumerate() {
            if route.net_name == via.net_name {
                continue;
            }
            let route_layer = match signal_layer_index(stackup, &route.layer) {
                Some(i) => i,
                None => continue,
            };
            if !via_layers.contains(&route_layer) {
                continue;
            }
            let threshold = via_clearance + route.width * 0.5;
            let threshold_sq = threshold * threshold;
            for w in route.points.windows(2) {
                let (ax, ay) = w[0];
                let (bx, by) = w[1];
                let dx = bx - ax;
                let dy = by - ay;
                let len_sq = dx * dx + dy * dy;
                let dist_sq = if len_sq < 1e-20 {
                    (via.x - ax).powi(2) + (via.y - ay).powi(2)
                } else {
                    let t = (((via.x - ax) * dx + (via.y - ay) * dy) / len_sq).clamp(0.0, 1.0);
                    let qx = ax + t * dx;
                    let qy = ay + t * dy;
                    (via.x - qx).powi(2) + (via.y - qy).powi(2)
                };
                if dist_sq < threshold_sq {
                    if bga_escape_site_reservations.iter().any(|reservation| {
                        reservation.net == via.net_name
                            && reservation.layer == route_layer
                            && reservation.contains(via.x, via.y)
                    }) {
                        eprintln!(
                            "  via-sweep[{}]: drop {} route on {} — hits reserved {} escape via ({:.3},{:.3}) {}↔{}",
                            label,
                            route.net_name,
                            route.layer,
                            via.net_name,
                            via.x,
                            via.y,
                            via.layers.0,
                            via.layers.1,
                        );
                        records.push(RoutingEventRecord {
                            net_name: route.net_name.clone(),
                            kind: RoutingEventKind::ViaTrackCollisionDrop,
                            stage: format!("via-sweep[{label}]"),
                            detail: format!(
                                "{} track on {} hits reserved {} escape via ({:.3},{:.3}) {}↔{}",
                                route.net_name,
                                route.layer,
                                via.net_name,
                                via.x,
                                via.y,
                                via.layers.0,
                                via.layers.1
                            ),
                            location: Some((via.x, via.y, route_layer)),
                            blockers: vec![via.net_name.clone()],
                        });
                        route_drops.insert(route_idx);
                        break;
                    }
                    eprintln!(
                        "  via-sweep[{}]: drop {} via ({:.3},{:.3}) {}↔{} — hits {} track on {}",
                        label,
                        via.net_name,
                        via.x,
                        via.y,
                        via.layers.0,
                        via.layers.1,
                        route.net_name,
                        route.layer,
                    );
                    records.push(RoutingEventRecord {
                        net_name: via.net_name.clone(),
                        kind: RoutingEventKind::ViaTrackCollisionDrop,
                        stage: format!("via-sweep[{label}]"),
                        detail: format!(
                            "via ({:.3},{:.3}) {}↔{} hits {} track on {}",
                            via.x, via.y, via.layers.0, via.layers.1, route.net_name, route.layer
                        ),
                        location: Some((via.x, via.y, route_layer)),
                        blockers: vec![route.net_name.clone()],
                    });
                    drops.push(vi);
                    break;
                }
            }
            if drops.last() == Some(&vi) {
                break;
            }
        }
    }
    // Expand drops to cover the whole stacked-microvia group: if one via in
    // a stack at (x, y) for net N shorts, drop ALL vias at the same (x, y)
    // on the same net. Stacked microvias (F-In1 + In1-In2 + In2-In3) are
    // semantically one connection; keeping a partial stack leaves the
    // target pad unconnected anyway but also contributes stray drill holes.
    drops.sort();
    drops.dedup();
    let initial_drops = drops.len();
    let mut expanded: std::collections::HashSet<usize> = drops.iter().copied().collect();
    for &vi in &drops {
        let anchor = &result.vias[vi];
        for (vj, other) in result.vias.iter().enumerate() {
            if vj == vi {
                continue;
            }
            if other.net_name != anchor.net_name {
                continue;
            }
            if (other.x - anchor.x).abs() < 1e-4 && (other.y - anchor.y).abs() < 1e-4 {
                expanded.insert(vj);
            }
        }
    }
    let mut drops_vec: Vec<usize> = expanded.into_iter().collect();
    drops_vec.sort();
    let mut route_drops_vec: Vec<usize> = route_drops.into_iter().collect();
    route_drops_vec.sort();
    for route_idx in route_drops_vec.into_iter().rev() {
        let dropped = result.routes.remove(route_idx);
        if !result.failed.contains(&dropped.net_name) {
            result.failed.push(dropped.net_name);
        }
    }
    if !drops_vec.is_empty() {
        eprintln!(
            "  via-sweep[{}]: dropped {} vias (incl. {} stack members)",
            label,
            drops_vec.len(),
            drops_vec.len() - initial_drops,
        );
        for vi in drops_vec.into_iter().rev() {
            let dropped = result.vias.remove(vi);
            if !result.failed.contains(&dropped.net_name) {
                result.failed.push(dropped.net_name);
            }
        }
    }
    result.extend_failure_records(records);
}

/// Drop vias that violate clearance to foreign vias on overlapping layers.
pub(crate) fn sweep_via_via_collisions(
    result: &mut RoutingResult,
    stackup: &crate::geometry::Stackup,
    label: &str,
) {
    sweep_via_via_collisions_with_physical_layers(result, stackup, None, label);
}

pub(crate) fn sweep_via_via_collisions_with_physical_layers(
    result: &mut RoutingResult,
    stackup: &crate::geometry::Stackup,
    physical_layers: Option<&[String]>,
    label: &str,
) {
    const DRU_MIN_CLEARANCE: f64 = 0.05;
    let mut drops = std::collections::HashSet::<usize>::new();
    let mut records: Vec<RoutingEventRecord> = Vec::new();
    let failed_set: std::collections::HashSet<&str> =
        result.failed.iter().map(|name| name.as_str()).collect();

    let via_layers = |via: &ViaResult| -> Vec<u8> {
        physical_layers
            .map(|layers| {
                via_span_signal_layer_indices(stackup, layers, &via.layers.0, &via.layers.1)
            })
            .unwrap_or_else(|| via_span_layer_indices(stackup, &via.layers.0, &via.layers.1))
    };

    for i in 0..result.vias.len() {
        if drops.contains(&i) {
            continue;
        }
        let via = &result.vias[i];
        let layers_i = via_layers(via);
        if layers_i.is_empty() {
            continue;
        }
        for j in (i + 1)..result.vias.len() {
            if drops.contains(&j) {
                continue;
            }
            let other = &result.vias[j];
            if via.net_name == other.net_name {
                continue;
            }
            let layers_j = via_layers(other);
            if layers_j.is_empty() || !layers_i.iter().any(|layer| layers_j.contains(layer)) {
                continue;
            }
            let threshold = via.diameter * 0.5 + other.diameter * 0.5 + DRU_MIN_CLEARANCE;
            let dist_sq = (via.x - other.x).powi(2) + (via.y - other.y).powi(2);
            if dist_sq >= threshold * threshold {
                continue;
            }

            let drop_idx = match (
                failed_set.contains(via.net_name.as_str()),
                failed_set.contains(other.net_name.as_str()),
            ) {
                (true, false) => i,
                (false, true) => j,
                _ => j,
            };
            let keep_idx = if drop_idx == i { j } else { i };
            let dropped_layers = if drop_idx == i {
                layers_i.clone()
            } else {
                layers_j.clone()
            };
            let dropped = &result.vias[drop_idx];
            let blocker = &result.vias[keep_idx];
            eprintln!(
                "  via-via-sweep[{}]: drop {} via ({:.3},{:.3}) {}↔{} — hits {} via ({:.3},{:.3}) {}↔{}",
                label,
                dropped.net_name,
                dropped.x,
                dropped.y,
                dropped.layers.0,
                dropped.layers.1,
                blocker.net_name,
                blocker.x,
                blocker.y,
                blocker.layers.0,
                blocker.layers.1,
            );
            records.push(RoutingEventRecord {
                net_name: dropped.net_name.clone(),
                kind: RoutingEventKind::ViaViaCollisionDrop,
                stage: format!("via-via-sweep[{label}]"),
                detail: format!(
                    "via ({:.3},{:.3}) {}↔{} hits {} via ({:.3},{:.3}) {}↔{}",
                    dropped.x,
                    dropped.y,
                    dropped.layers.0,
                    dropped.layers.1,
                    blocker.net_name,
                    blocker.x,
                    blocker.y,
                    blocker.layers.0,
                    blocker.layers.1,
                ),
                location: Some((
                    dropped.x,
                    dropped.y,
                    dropped_layers.first().copied().unwrap_or(0),
                )),
                blockers: vec![blocker.net_name.clone()],
            });
            drops.insert(drop_idx);
            break;
        }
    }

    let initial_drops = drops.len();
    let mut expanded = drops.clone();
    for &vi in &drops {
        let anchor = &result.vias[vi];
        for (vj, other) in result.vias.iter().enumerate() {
            if vj == vi || other.net_name != anchor.net_name {
                continue;
            }
            if (other.x - anchor.x).abs() < 1e-4 && (other.y - anchor.y).abs() < 1e-4 {
                expanded.insert(vj);
            }
        }
    }

    let mut drops_vec: Vec<usize> = expanded.into_iter().collect();
    drops_vec.sort();
    if !drops_vec.is_empty() {
        eprintln!(
            "  via-via-sweep[{}]: dropped {} vias (incl. {} stack members)",
            label,
            drops_vec.len(),
            drops_vec.len() - initial_drops,
        );
        for vi in drops_vec.into_iter().rev() {
            let dropped = result.vias.remove(vi);
            if !result.failed.contains(&dropped.net_name) {
                result.failed.push(dropped.net_name);
            }
        }
    }
    result.extend_failure_records(records);
}

/// Drop vias that physically overlap foreign pads on layers they span.
pub(crate) fn sweep_via_pad_collisions(
    result: &mut RoutingResult,
    stackup: &crate::geometry::Stackup,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    label: &str,
) {
    let mut drops: Vec<usize> = Vec::new();
    let mut records: Vec<RoutingEventRecord> = Vec::new();
    const DRU_MIN_CLEARANCE: f64 = 0.05;

    let mut pad_pos_sorted: Vec<_> = pad_pos.iter().collect();
    pad_pos_sorted.sort_by(|a, b| a.0.cmp(b.0));

    'vias: for (vi, via) in result.vias.iter().enumerate() {
        let top = match signal_layer_index(stackup, &via.layers.0) {
            Some(i) => i,
            None => continue,
        };
        let bot = match signal_layer_index(stackup, &via.layers.1) {
            Some(i) => i,
            None => continue,
        };
        let (via_lo, via_hi) = (top.min(bot), top.max(bot));
        let via_radius = via.diameter * 0.5 + DRU_MIN_CLEARANCE;
        let via_radius_sq = via_radius * via_radius;

        for (pad_net_raw, pads) in &pad_pos_sorted {
            let pad_real = pad_net_raw
                .strip_prefix("__pad_obstacle__")
                .unwrap_or(pad_net_raw.as_str());
            if pad_real == via.net_name {
                continue;
            }
            if pad_net_raw.starts_with("__") && !pad_net_raw.starts_with("__pad_obstacle__") {
                continue;
            }
            for &(px, py, phw, phh, pad_layer, _shape, _rratio) in *pads {
                if phw < 0.05 && phh < 0.05 {
                    continue;
                }
                if pad_layer != crate::obstacles::LAYER_ALL
                    && (pad_layer < via_lo || pad_layer > via_hi)
                {
                    continue;
                }

                let nearest_x = via.x.max(px - phw).min(px + phw);
                let nearest_y = via.y.max(py - phh).min(py + phh);
                let dx = via.x - nearest_x;
                let dy = via.y - nearest_y;
                if dx * dx + dy * dy <= via_radius_sq {
                    let record_layer = if pad_layer == crate::obstacles::LAYER_ALL {
                        via_lo
                    } else {
                        pad_layer
                    };
                    eprintln!(
                        "  via-pad-sweep[{}]: drop {} via ({:.3},{:.3}) {}↔{} — hits {} pad ({:.3},{:.3})",
                        label,
                        via.net_name,
                        via.x,
                        via.y,
                        via.layers.0,
                        via.layers.1,
                        pad_real,
                        px,
                        py,
                    );
                    records.push(RoutingEventRecord {
                        net_name: via.net_name.clone(),
                        kind: RoutingEventKind::ViaPadCollisionDrop,
                        stage: format!("via-pad-sweep[{label}]"),
                        detail: format!(
                            "via ({:.3},{:.3}) {}↔{} hits {} pad",
                            via.x, via.y, via.layers.0, via.layers.1, pad_real
                        ),
                        location: Some((via.x, via.y, record_layer)),
                        blockers: vec![pad_real.to_string()],
                    });
                    drops.push(vi);
                    continue 'vias;
                }
            }
        }
    }

    drops.sort();
    drops.dedup();
    let initial_drops = drops.len();
    let mut expanded: std::collections::HashSet<usize> = drops.iter().copied().collect();
    for &vi in &drops {
        let anchor = &result.vias[vi];
        for (vj, other) in result.vias.iter().enumerate() {
            if vj == vi {
                continue;
            }
            if other.net_name != anchor.net_name {
                continue;
            }
            if (other.x - anchor.x).abs() < 1e-4 && (other.y - anchor.y).abs() < 1e-4 {
                expanded.insert(vj);
            }
        }
    }
    let mut drops_vec: Vec<usize> = expanded.into_iter().collect();
    drops_vec.sort();
    if !drops_vec.is_empty() {
        eprintln!(
            "  via-pad-sweep[{}]: dropped {} vias (incl. {} stack members)",
            label,
            drops_vec.len(),
            drops_vec.len() - initial_drops,
        );
        for vi in drops_vec.into_iter().rev() {
            let dropped = result.vias.remove(vi);
            if !result.failed.contains(&dropped.net_name) {
                result.failed.push(dropped.net_name);
            }
        }
    }
    result.extend_failure_records(records);
}

/// Drop traces that sit too close to foreign pads (physical short risk).
pub(crate) fn sweep_trace_pad_collisions(
    result: &mut RoutingResult,
    stackup: &crate::geometry::Stackup,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    label: &str,
) {
    sweep_trace_pad_collisions_with_pad_margin(result, stackup, pad_pos, label, 0.0);
}

pub(crate) fn sweep_trace_pad_collisions_with_pad_margin(
    result: &mut RoutingResult,
    stackup: &crate::geometry::Stackup,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    label: &str,
    pad_model_margin: f64,
) {
    const DRU_MIN_CLEARANCE: f64 = 0.05;
    const PAD_MATCH_EPS: f64 = 1e-4;
    let mut route_drops: Vec<usize> = Vec::new();
    let mut records: Vec<RoutingEventRecord> = Vec::new();
    'routes: for (ri, route) in result.routes.iter().enumerate() {
        let route_layer = match signal_layer_index(stackup, &route.layer) {
            Some(i) => i,
            None => continue,
        };
        let half_w = route.width * 0.5;
        let own_real = route.net_name.as_str();
        for (pad_net_raw, pads) in pad_pos.iter() {
            let pad_real = pad_net_raw
                .strip_prefix("__pad_obstacle__")
                .unwrap_or(pad_net_raw.as_str());
            if pad_real == own_real {
                continue;
            }
            if pad_real.starts_with("nonet_")
                || pad_real.starts_with("unconnected-(")
                || pad_real.starts_with("Net-(")
            {
                continue;
            }
            for &(px, py, phw, phh, pad_layer, _shape, _rratio) in pads {
                if phw < 0.05 && phh < 0.05 {
                    continue;
                }
                if pad_layer != crate::obstacles::LAYER_ALL && pad_layer != route_layer {
                    continue;
                }
                if pad_net_raw.starts_with("__pth_obstacle__")
                    && pad_pos.get(own_real).is_some_and(|own_pads| {
                        own_pads
                            .iter()
                            .any(|&(own_x, own_y, own_hw, own_hh, own_layer, _, _)| {
                                own_layer == crate::obstacles::LAYER_ALL
                                    && (own_x - px).abs() < PAD_MATCH_EPS
                                    && (own_y - py).abs() < PAD_MATCH_EPS
                                    && (own_hw - phw).abs() < PAD_MATCH_EPS
                                    && (own_hh - phh).abs() < PAD_MATCH_EPS
                            })
                    })
                {
                    continue;
                }
                let pad_clearance =
                    crate::obstacles::pth_trace_pad_clearance(DRU_MIN_CLEARANCE, pad_net_raw);
                let threshold_x = phw + half_w + pad_clearance + pad_model_margin;
                let threshold_y = phh + half_w + pad_clearance + pad_model_margin;
                for w in route.points.windows(2) {
                    let (ax, ay) = w[0];
                    let (bx, by) = w[1];
                    let dx = bx - ax;
                    let dy = by - ay;
                    let len_sq = dx * dx + dy * dy;
                    let (qx, qy) = if len_sq < 1e-20 {
                        (ax, ay)
                    } else {
                        let t = (((px - ax) * dx + (py - ay) * dy) / len_sq).clamp(0.0, 1.0);
                        (ax + t * dx, ay + t * dy)
                    };
                    if (qx - px).abs() < threshold_x && (qy - py).abs() < threshold_y {
                        eprintln!(
                            "  trace-sweep[{}]: drop {} trace on {} seg ({:.3},{:.3})→({:.3},{:.3}) — hits {} pad ({:.3},{:.3})",
                            label, route.net_name, route.layer,
                            ax, ay, bx, by, pad_real, px, py,
                        );
                        records.push(RoutingEventRecord {
                            net_name: route.net_name.clone(),
                            kind: RoutingEventKind::TracePadCollisionDrop,
                            stage: format!("trace-sweep[{label}]"),
                            detail: format!(
                                "trace on {} seg ({:.3},{:.3})→({:.3},{:.3}) hits {} pad",
                                route.layer, ax, ay, bx, by, pad_real
                            ),
                            location: Some((qx, qy, route_layer)),
                            blockers: vec![pad_real.to_string()],
                        });
                        route_drops.push(ri);
                        continue 'routes;
                    }
                }
            }
        }
    }
    if !route_drops.is_empty() {
        eprintln!(
            "  trace-sweep[{}]: dropped {} traces",
            label,
            route_drops.len()
        );
        route_drops.sort();
        route_drops.dedup();
        for ri in route_drops.into_iter().rev() {
            let dropped = result.routes.remove(ri);
            if !result.failed.contains(&dropped.net_name) {
                result.failed.push(dropped.net_name);
            }
        }
    }
    result.extend_failure_records(records);
}

pub(crate) fn point_to_segment_distance_sq(px: f64, py: f64, a: (f64, f64), b: (f64, f64)) -> f64 {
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

pub(crate) fn route_segment_len(route: &RouteResult, seg_idx: usize) -> f64 {
    let Some(a) = route.points.get(seg_idx).copied() else {
        return f64::INFINITY;
    };
    let Some(b) = route.points.get(seg_idx + 1).copied() else {
        return f64::INFINITY;
    };
    ((b.0 - a.0).powi(2) + (b.1 - a.1).powi(2)).sqrt()
}

pub(crate) fn remove_route_segment(
    result: &mut RoutingResult,
    route_idx: usize,
    seg_idx: usize,
) -> Option<(RouteResult, (f64, f64), (f64, f64))> {
    if route_idx >= result.routes.len() {
        return None;
    }
    if seg_idx + 1 >= result.routes[route_idx].points.len() {
        return None;
    }

    let route = result.routes.remove(route_idx);
    let seg_a = route.points[seg_idx];
    let seg_b = route.points[seg_idx + 1];

    let mut replacements = Vec::new();
    let before = route.points[..=seg_idx].to_vec();
    if before.len() >= 2 {
        replacements.push(RouteResult {
            net_name: route.net_name.clone(),
            points: before,
            layer: route.layer.clone(),
            width: route.width,
        });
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

    Some((route, seg_a, seg_b))
}

/// Drop trace segments that collide with foreign vias on layers the via spans.
///
/// This is intentionally route-destructive rather than via-destructive. It runs
/// as a late sanitizer after rescue/ECO passes, where preserving already-placed
/// plane-access vias is usually preferable to keeping a newly introduced trace
/// short.
pub(crate) fn sweep_trace_via_collisions(
    result: &mut RoutingResult,
    stackup: &crate::geometry::Stackup,
    label: &str,
) {
    sweep_trace_via_collisions_impl(result, stackup, label, None);
}

pub(crate) fn sweep_trace_via_collisions_for_nets(
    result: &mut RoutingResult,
    stackup: &crate::geometry::Stackup,
    label: &str,
    target_nets: &std::collections::HashSet<String>,
) {
    sweep_trace_via_collisions_impl(result, stackup, label, Some(target_nets));
}

pub(crate) fn sweep_trace_via_collisions_impl(
    result: &mut RoutingResult,
    stackup: &crate::geometry::Stackup,
    label: &str,
    target_nets: Option<&std::collections::HashSet<String>>,
) {
    const DRU_MIN_CLEARANCE: f64 = 0.05;
    let mut drops: Vec<(usize, usize, RoutingEventRecord)> = Vec::new();
    let mut seen_routes = std::collections::HashSet::new();

    'routes: for (ri, route) in result.routes.iter().enumerate() {
        if let Some(target_nets) = target_nets {
            if !target_nets.contains(&route.net_name) {
                continue;
            }
        }
        let Some(route_layer) = signal_layer_index(stackup, &route.layer) else {
            continue;
        };
        for via in &result.vias {
            if via.net_name == route.net_name {
                continue;
            }
            let Some(top) = signal_layer_index(stackup, &via.layers.0) else {
                continue;
            };
            let Some(bot) = signal_layer_index(stackup, &via.layers.1) else {
                continue;
            };
            let (via_lo, via_hi) = (top.min(bot), top.max(bot));
            if route_layer < via_lo || route_layer > via_hi {
                continue;
            }
            let threshold = via.diameter * 0.5 + route.width * 0.5 + DRU_MIN_CLEARANCE;
            let threshold_sq = threshold * threshold;
            for (seg_idx, window) in route.points.windows(2).enumerate() {
                let dist_sq = point_to_segment_distance_sq(via.x, via.y, window[0], window[1]);
                if dist_sq < threshold_sq && seen_routes.insert(ri) {
                    drops.push((
                        ri,
                        seg_idx,
                        RoutingEventRecord {
                            net_name: route.net_name.clone(),
                            kind: RoutingEventKind::TraceViaCollisionDrop,
                            stage: format!("trace-via-sweep[{label}]"),
                            detail: format!(
                                "trace on {} seg ({:.3},{:.3})→({:.3},{:.3}) hits {} via ({:.3},{:.3}) {}↔{}",
                                route.layer,
                                window[0].0,
                                window[0].1,
                                window[1].0,
                                window[1].1,
                                via.net_name,
                                via.x,
                                via.y,
                                via.layers.0,
                                via.layers.1
                            ),
                            location: Some((via.x, via.y, route_layer)),
                            blockers: vec![via.net_name.clone()],
                        },
                    ));
                    continue 'routes;
                }
            }
        }
    }

    drops.sort_by(|a, b| b.0.cmp(&a.0));
    let mut records = Vec::new();
    for (route_idx, seg_idx, record) in drops {
        if let Some((route, seg_a, seg_b)) = remove_route_segment(result, route_idx, seg_idx) {
            eprintln!(
                "  trace-via-sweep[{}]: drop {} trace on {} seg ({:.3},{:.3})→({:.3},{:.3})",
                label, route.net_name, route.layer, seg_a.0, seg_a.1, seg_b.0, seg_b.1,
            );
            if !result.failed.contains(&route.net_name) {
                result.failed.push(route.net_name);
            }
            records.push(record);
        }
    }
    result.extend_failure_records(records);
}

/// Drop same-layer trace segments that cross or violate the DRC floor clearance.
pub(crate) fn sweep_trace_trace_collisions(
    result: &mut RoutingResult,
    stackup: &crate::geometry::Stackup,
    label: &str,
) {
    const DRU_MIN_CLEARANCE: f64 = 0.05;
    let failed: std::collections::HashSet<&str> =
        result.failed.iter().map(|net| net.as_str()).collect();
    let mut drops: Vec<(usize, usize, RoutingEventRecord)> = Vec::new();
    let mut seen_routes = std::collections::HashSet::new();

    for ai in 0..result.routes.len() {
        if seen_routes.contains(&ai) {
            continue;
        }
        let a = &result.routes[ai];
        let Some(a_layer) = signal_layer_index(stackup, &a.layer) else {
            continue;
        };
        for bi in (ai + 1)..result.routes.len() {
            if seen_routes.contains(&ai) {
                break;
            }
            if seen_routes.contains(&bi) {
                continue;
            }
            let b = &result.routes[bi];
            if a.net_name == b.net_name {
                continue;
            }
            let Some(b_layer) = signal_layer_index(stackup, &b.layer) else {
                continue;
            };
            if a_layer != b_layer {
                continue;
            }
            let threshold = a.width * 0.5 + b.width * 0.5 + DRU_MIN_CLEARANCE;
            for (a_seg_idx, a_window) in a.points.windows(2).enumerate() {
                let a_seg = crate::geometry::Segment::new(
                    crate::geometry::Point::new(a_window[0].0, a_window[0].1),
                    crate::geometry::Point::new(a_window[1].0, a_window[1].1),
                );
                for (b_seg_idx, b_window) in b.points.windows(2).enumerate() {
                    let b_seg = crate::geometry::Segment::new(
                        crate::geometry::Point::new(b_window[0].0, b_window[0].1),
                        crate::geometry::Point::new(b_window[1].0, b_window[1].1),
                    );
                    if a_seg.min_distance_to(&b_seg) >= threshold {
                        continue;
                    }

                    let a_failed = failed.contains(a.net_name.as_str());
                    let b_failed = failed.contains(b.net_name.as_str());
                    let drop_a = if a_failed != b_failed {
                        a_failed
                    } else {
                        route_segment_len(a, a_seg_idx) <= route_segment_len(b, b_seg_idx)
                    };
                    let (drop_idx, drop_seg_idx, drop_route, keep_route, location) = if drop_a {
                        (ai, a_seg_idx, a, b, a_window[0])
                    } else {
                        (bi, b_seg_idx, b, a, b_window[0])
                    };
                    if !seen_routes.insert(drop_idx) {
                        continue;
                    }
                    drops.push((
                        drop_idx,
                        drop_seg_idx,
                        RoutingEventRecord {
                            net_name: drop_route.net_name.clone(),
                            kind: RoutingEventKind::TraceTraceCollisionDrop,
                            stage: format!("trace-trace-sweep[{label}]"),
                            detail: format!(
                                "trace on {} violates {} trace on {}",
                                drop_route.layer, keep_route.net_name, keep_route.layer
                            ),
                            location: Some((location.0, location.1, a_layer)),
                            blockers: vec![keep_route.net_name.clone()],
                        },
                    ));
                    break;
                }
                if seen_routes.contains(&ai) || seen_routes.contains(&bi) {
                    break;
                }
            }
        }
    }

    drops.sort_by(|a, b| b.0.cmp(&a.0));
    let mut records = Vec::new();
    for (route_idx, seg_idx, record) in drops {
        if let Some((route, seg_a, seg_b)) = remove_route_segment(result, route_idx, seg_idx) {
            eprintln!(
                "  trace-trace-sweep[{}]: drop {} trace on {} seg ({:.3},{:.3})→({:.3},{:.3})",
                label, route.net_name, route.layer, seg_a.0, seg_a.1, seg_b.0, seg_b.1,
            );
            if !result.failed.contains(&route.net_name) {
                result.failed.push(route.net_name);
            }
            records.push(record);
        }
    }
    result.extend_failure_records(records);
}

pub(crate) fn route_hits_foreign_via(
    route: &RouteResult,
    result: &RoutingResult,
    stackup: &crate::geometry::Stackup,
    clearance: f64,
) -> Option<String> {
    let route_layer = signal_layer_index(stackup, &route.layer)?;
    for via in &result.vias {
        if via.net_name == route.net_name {
            continue;
        }
        let top = signal_layer_index(stackup, &via.layers.0)?;
        let bot = signal_layer_index(stackup, &via.layers.1)?;
        let (via_lo, via_hi) = (top.min(bot), top.max(bot));
        if route_layer < via_lo || route_layer > via_hi {
            continue;
        }
        let threshold = via.diameter * 0.5 + route.width * 0.5 + clearance;
        let threshold_sq = threshold * threshold;
        for window in route.points.windows(2) {
            if point_to_segment_distance_sq(via.x, via.y, window[0], window[1]) < threshold_sq {
                return Some(format!(
                    "{} trace on {} hits {} via {:.3},{:.3}",
                    route.net_name, route.layer, via.net_name, via.x, via.y
                ));
            }
        }
    }
    None
}

pub(crate) fn route_hits_foreign_pad(
    route: &RouteResult,
    stackup: &crate::geometry::Stackup,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    clearance: f64,
) -> Option<String> {
    const PAD_MATCH_EPS: f64 = 1e-4;
    let route_layer = signal_layer_index(stackup, &route.layer)?;
    let half_w = route.width * 0.5;
    let own_real = route.net_name.as_str();
    for (pad_net_raw, pads) in pad_pos {
        let pad_real = pad_net_raw
            .strip_prefix("__pad_obstacle__")
            .unwrap_or(pad_net_raw.as_str());
        if pad_real == own_real {
            continue;
        }
        if pad_real.starts_with("nonet_")
            || pad_real.starts_with("unconnected-(")
            || pad_real.starts_with("Net-(")
        {
            continue;
        }
        for &(px, py, phw, phh, pad_layer, _shape, _rratio) in pads {
            if phw < 0.05 && phh < 0.05 {
                continue;
            }
            if pad_layer != crate::obstacles::LAYER_ALL && pad_layer != route_layer {
                continue;
            }
            if pad_net_raw.starts_with("__pth_obstacle__")
                && pad_pos.get(own_real).is_some_and(|own_pads| {
                    own_pads
                        .iter()
                        .any(|&(own_x, own_y, own_hw, own_hh, own_layer, _, _)| {
                            own_layer == crate::obstacles::LAYER_ALL
                                && (own_x - px).abs() < PAD_MATCH_EPS
                                && (own_y - py).abs() < PAD_MATCH_EPS
                                && (own_hw - phw).abs() < PAD_MATCH_EPS
                                && (own_hh - phh).abs() < PAD_MATCH_EPS
                        })
                })
            {
                continue;
            }
            let pad_clearance = crate::obstacles::pth_trace_pad_clearance(clearance, pad_net_raw);
            let threshold_x = phw + half_w + pad_clearance;
            let threshold_y = phh + half_w + pad_clearance;
            for window in route.points.windows(2) {
                let (ax, ay) = window[0];
                let (bx, by) = window[1];
                let dx = bx - ax;
                let dy = by - ay;
                let len_sq = dx * dx + dy * dy;
                let (qx, qy) = if len_sq < 1e-20 {
                    (ax, ay)
                } else {
                    let t = (((px - ax) * dx + (py - ay) * dy) / len_sq).clamp(0.0, 1.0);
                    (ax + t * dx, ay + t * dy)
                };
                if (qx - px).abs() < threshold_x && (qy - py).abs() < threshold_y {
                    return Some(format!(
                        "{} trace on {} hits {} pad {:.3},{:.3}",
                        route.net_name, route.layer, pad_real, px, py
                    ));
                }
            }
        }
    }
    None
}

pub(crate) fn via_hits_foreign_route(
    via: &ViaResult,
    result: &RoutingResult,
    stackup: &crate::geometry::Stackup,
    clearance: f64,
) -> Option<String> {
    let top = signal_layer_index(stackup, &via.layers.0)?;
    let bot = signal_layer_index(stackup, &via.layers.1)?;
    let (via_lo, via_hi) = (top.min(bot), top.max(bot));
    for route in &result.routes {
        if route.net_name == via.net_name {
            continue;
        }
        let route_layer = signal_layer_index(stackup, &route.layer)?;
        if route_layer < via_lo || route_layer > via_hi {
            continue;
        }
        let threshold = via.diameter * 0.5 + route.width * 0.5 + clearance;
        let threshold_sq = threshold * threshold;
        for window in route.points.windows(2) {
            if point_to_segment_distance_sq(via.x, via.y, window[0], window[1]) < threshold_sq {
                return Some(format!(
                    "{} via {:.3},{:.3} hits {} trace on {}",
                    via.net_name, via.x, via.y, route.net_name, route.layer
                ));
            }
        }
    }
    None
}

pub(crate) fn via_hits_foreign_via(
    via: &ViaResult,
    result: &RoutingResult,
    stackup: &crate::geometry::Stackup,
    clearance: f64,
) -> Option<String> {
    let via_layers = via_span_layer_indices(stackup, &via.layers.0, &via.layers.1);
    if via_layers.is_empty() {
        return None;
    }
    for other in &result.vias {
        if other.net_name == via.net_name {
            continue;
        }
        let other_layers = via_span_layer_indices(stackup, &other.layers.0, &other.layers.1);
        if other_layers.is_empty() || !via_layers.iter().any(|layer| other_layers.contains(layer)) {
            continue;
        }
        let threshold = via.diameter * 0.5 + other.diameter * 0.5 + clearance;
        let dist_sq = (via.x - other.x).powi(2) + (via.y - other.y).powi(2);
        if dist_sq < threshold * threshold {
            return Some(format!(
                "{} via {:.3},{:.3} hits {} via {:.3},{:.3}",
                via.net_name, via.x, via.y, other.net_name, other.x, other.y
            ));
        }
    }
    None
}

pub(crate) fn via_hits_foreign_pad(
    via: &ViaResult,
    stackup: &crate::geometry::Stackup,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    clearance: f64,
) -> Option<String> {
    let top = signal_layer_index(stackup, &via.layers.0)?;
    let bot = signal_layer_index(stackup, &via.layers.1)?;
    let (via_lo, via_hi) = (top.min(bot), top.max(bot));
    let via_radius = via.diameter * 0.5 + clearance;
    let via_radius_sq = via_radius * via_radius;

    let mut pad_pos_sorted: Vec<_> = pad_pos.iter().collect();
    pad_pos_sorted.sort_by(|a, b| a.0.cmp(b.0));
    for (pad_net_raw, pads) in pad_pos_sorted {
        let pad_real = pad_net_raw
            .strip_prefix("__pad_obstacle__")
            .unwrap_or(pad_net_raw.as_str());
        if pad_real == via.net_name {
            continue;
        }
        if pad_net_raw.starts_with("__") && !pad_net_raw.starts_with("__pad_obstacle__") {
            continue;
        }
        for &(px, py, phw, phh, pad_layer, _shape, _rratio) in pads {
            if phw < 0.05 && phh < 0.05 {
                continue;
            }
            if pad_layer != crate::obstacles::LAYER_ALL
                && (pad_layer < via_lo || pad_layer > via_hi)
            {
                continue;
            }
            let nearest_x = via.x.max(px - phw).min(px + phw);
            let nearest_y = via.y.max(py - phh).min(py + phh);
            let dx = via.x - nearest_x;
            let dy = via.y - nearest_y;
            if dx * dx + dy * dy <= via_radius_sq {
                return Some(format!(
                    "{} via {:.3},{:.3} violates {} pad {:.3},{:.3}",
                    via.net_name, via.x, via.y, pad_real, px, py
                ));
            }
        }
    }
    None
}

pub(crate) fn route_hits_foreign_route(
    route: &RouteResult,
    result: &RoutingResult,
    stackup: &crate::geometry::Stackup,
    clearance: f64,
) -> Option<String> {
    let route_layer = signal_layer_index(stackup, &route.layer)?;
    for other in &result.routes {
        if other.net_name == route.net_name {
            continue;
        }
        let other_layer = signal_layer_index(stackup, &other.layer)?;
        if route_layer != other_layer {
            continue;
        }
        let threshold = route.width * 0.5 + other.width * 0.5 + clearance;
        for window in route.points.windows(2) {
            let segment = crate::geometry::Segment::new(
                crate::geometry::Point::new(window[0].0, window[0].1),
                crate::geometry::Point::new(window[1].0, window[1].1),
            );
            for other_window in other.points.windows(2) {
                let other_segment = crate::geometry::Segment::new(
                    crate::geometry::Point::new(other_window[0].0, other_window[0].1),
                    crate::geometry::Point::new(other_window[1].0, other_window[1].1),
                );
                if segment.min_distance_to(&other_segment) < threshold {
                    return Some(format!(
                        "{} trace on {} violates {} trace",
                        route.net_name, route.layer, other.net_name
                    ));
                }
            }
        }
    }
    None
}

pub(crate) fn candidate_geometry_collision(
    routes: &[RouteResult],
    vias: &[ViaResult],
    result: &RoutingResult,
    config: &RoutingConfig,
) -> Option<String> {
    const DRU_MIN_CLEARANCE: f64 = 0.05;
    for route in routes {
        if let Some(reason) =
            route_hits_foreign_via(route, result, &config.stackup, DRU_MIN_CLEARANCE)
        {
            return Some(reason);
        }
        if let Some(reason) =
            route_hits_foreign_route(route, result, &config.stackup, DRU_MIN_CLEARANCE)
        {
            return Some(reason);
        }
        if let Some(ref pad_pos) = config.pad_positions {
            if let Some(reason) =
                route_hits_foreign_pad(route, &config.stackup, pad_pos, DRU_MIN_CLEARANCE)
            {
                return Some(reason);
            }
        }
    }
    for via in vias {
        if let Some(reason) =
            via_hits_foreign_route(via, result, &config.stackup, DRU_MIN_CLEARANCE)
        {
            return Some(reason);
        }
        if let Some(reason) = via_hits_foreign_via(via, result, &config.stackup, DRU_MIN_CLEARANCE)
        {
            return Some(reason);
        }
        if let Some(ref pad_pos) = config.pad_positions {
            if let Some(reason) =
                via_hits_foreign_pad(via, &config.stackup, pad_pos, DRU_MIN_CLEARANCE)
            {
                return Some(reason);
            }
        }
    }
    None
}
