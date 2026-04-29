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

use crate::collision_sweeps::{
    sweep_trace_pad_collisions, sweep_trace_trace_collisions, sweep_trace_via_collisions,
    sweep_via_pad_collisions, sweep_via_track_collisions, sweep_via_via_collisions,
};
use crate::congestion::{count_drc_conflicts, ConflictVia};
use crate::net_component_patch::detailed_eco_reroutable_net;
use crate::router::{
    attempt_repair_route_with_obstacles, attempt_repair_route_with_physical_layers,
    build_rescue_obstacles_with_physical_layers, committed_routes_from_result,
    effective_trace_width_for_net, extend_route_results_from_route3d,
    normalized_failure_blockers, project_point_onto_segment, remove_net_geometry, routed_pin_count,
    route_one_net_3d_with_locks, select_blocker_repair_records, signal_layer_index,
    via_signal_layers, guided_dist_2d, EscapeOverride, Route3D, RouteResult, RoutingConfig,
    RoutingFailureKind, RoutingResult, Segment3D, ShortRepairHint, ViaResult,
};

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
    std::env::var("KVM_RECURSIVE_SHOVE_MAX_CANDIDATES")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(8)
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

    for record in result.failure_records.iter().rev() {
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

    if let Some((routes, vias)) = attempt_repair_route_with_physical_layers(
        net_name,
        result,
        pad_pos,
        config,
        rescue_clearance,
        physical_layers,
    ) {
        result.routes.extend(routes);
        result.vias.extend(vias);
        result.failed.retain(|failed| failed != net_name);
        result.refresh_fragment_index(config);
        let post_conflicts = routing_proxy_conflicts(result, config);
        if post_conflicts > entry_conflicts {
            eprintln!(
                "  recursive-shove: {} reroute rolled back — added {} pairwise conflict(s)",
                net_name,
                post_conflicts - entry_conflicts
            );
            *result = entry_snapshot;
            return false;
        }
        return true;
    }

    if depth_remaining == 0 || !recursive_shove_enabled() {
        *result = entry_snapshot;
        return false;
    }

    let blockers = recursive_shove_candidate_blockers(net_name, result, pad_pos, protected);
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

        let target_ok = attempt_repair_route_with_physical_layers(
            net_name,
            result,
            pad_pos,
            config,
            rescue_clearance,
            physical_layers,
        )
        .map(|(routes, vias)| {
            result.routes.extend(routes);
            result.vias.extend(vias);
            result.failed.retain(|failed| failed != net_name);
            result.refresh_fragment_index(config);
        })
        .is_some();

        let blocker_ok = target_ok
            && repair_net_with_recursive_shove(
                &blocker,
                result,
                pad_pos,
                config,
                rescue_clearance,
                physical_layers,
                depth_remaining - 1,
                protected,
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
                eprintln!(
                    "  recursive-shove: {} + blocker {} rolled back — combined geometry added {} pairwise conflict(s)",
                    net_name,
                    blocker,
                    post_conflicts - entry_conflicts
                );
                *result = snapshot;
                continue;
            }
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
        let pads = match pad_pos.get(net_name.as_str()) {
            Some(p) if p.len() >= 2 => p,
            _ => continue,
        };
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
            // Diagnose which foreign route/via blocks the via site so
            // future v3-with-ripup work knows what to evict. Walk the
            // current result and report the closest foreign segment/via
            // intersecting the via's keepout disk on the v3 layer span.
            let r = stacked_ps.keepout_radius();
            let lo = stacked_ps.from_layer.min(stacked_ps.to_layer);
            let hi = stacked_ps.from_layer.max(stacked_ps.to_layer);
            let layer_in_span = |name: &str| -> bool {
                signal_layer_index(&config.stackup, name)
                    .map(|idx| idx >= lo && idx <= hi)
                    .unwrap_or(false)
            };
            let mut blocker = String::from("?");
            'outer: for route in &result.routes {
                if route.net_name == net_name.as_str() || !layer_in_span(&route.layer) {
                    continue;
                }
                for window in route.points.windows(2) {
                    let (sx, sy) = window[0];
                    let (ex, ey) = window[1];
                    let dx = ex - sx;
                    let dy = ey - sy;
                    let len2 = dx * dx + dy * dy;
                    if len2 < 1e-9 {
                        continue;
                    }
                    let t = (((override_data.x - sx) * dx + (override_data.y - sy) * dy) / len2)
                        .clamp(0.0, 1.0);
                    let nx = sx + t * dx;
                    let ny = sy + t * dy;
                    let d2 = (nx - override_data.x).powi(2) + (ny - override_data.y).powi(2);
                    let half_w = route.width * 0.5;
                    if d2 < (r + half_w).powi(2) {
                        blocker = format!(
                            "{}'s {} trace through ({:.3},{:.3})",
                            route.net_name, route.layer, nx, ny
                        );
                        break 'outer;
                    }
                }
            }
            eprintln!(
                "  pin-access v3: {} stacked microvia ({:.2}mm) at ({:.3},{:.3}) blocked by {} — skip",
                net_name, stacked_ps.pad_diameter, override_data.x, override_data.y, blocker
            );
            continue;
        }

        // Filter pads: skip the BGA ball at the escape position; route from
        // (esc_x, esc_y, deepest) to each remaining pad.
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
            continue;
        }

        let trace_width = effective_trace_width_for_net(config, net_name.as_str());
        let via_keepout = stacked_ps.pad_diameter * 0.5 + stacked_ps.clearance;
        let committed = committed_routes_from_result(result, config, net_name.as_str());

        let mut net_routes: Vec<RouteResult> = Vec::new();
        let mut net_vias: Vec<ViaResult> = Vec::new();
        let mut all_ok = true;
        let mut current = (override_data.x, override_data.y, deepest);
        for &dest in &dest_pads {
            let route = route_one_net_3d_with_locks(
                net_name.as_str(),
                current,
                dest,
                &obstacles,
                stackup,
                &config.cost_model,
                trace_width,
                0.05,
                true,  // src_layer_locked: must start on B.Cu
                false, // tgt_layer_locked: pad layer is fine
                None,
                0.0,
                &committed,
                via_keepout,
            );
            match route {
                Some((route3d, vias)) => {
                    extend_route_results_from_route3d(
                        net_name.as_str(),
                        &route3d,
                        &vias,
                        config,
                        &mut net_routes,
                        &mut net_vias,
                    );
                    current = dest;
                }
                None => {
                    all_ok = false;
                    break;
                }
            }
        }

        if !all_ok || net_routes.is_empty() {
            *result = pre;
            eprintln!(
                "  pin-access v3: {} reroute from {} failed",
                net_name, stackup.layer_names[deepest as usize]
            );
            continue;
        }

        // Emit the v3 stacked microvia at the escape position.
        net_vias.push(ViaResult {
            net_name: net_name.clone(),
            x: override_data.x,
            y: override_data.y,
            diameter: stacked_ps.pad_diameter,
            drill: stacked_ps.drill,
            layers: (
                stackup.layer_names[stacked_ps.from_layer as usize].clone(),
                stackup.layer_names[stacked_ps.to_layer as usize].clone(),
            ),
        });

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
            RoutingFailureKind::ViaPadCollisionDrop,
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
            RoutingFailureKind::TracePadCollisionDrop,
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
