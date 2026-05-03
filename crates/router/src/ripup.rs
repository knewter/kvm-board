//! Targeted ripup phase — runs after the main per-net routing pass to
//! free up congested channels by selectively dropping committed routes
//! and vias that block as-yet-unrouted nets, then letting the next
//! routing iteration retry the freed nets with reduced obstacles.
//!
//! Consumes the live RoutingResult and the failure-blocker hints, picks
//! candidates with `prioritize_ripup_candidates`, optionally seeds via
//! conflicts via `seed_via_conflicts_from_escape_hints`, and returns a
//! `RipupResult` summarising what was dropped.

use crate::astar_3d::{EdgeQuery, LegalityPredicate};
use crate::geometry::{CostModel, Point};
use crate::route_one_net::push_same_net_route_obstacles;
use crate::route_one_net::route_one_net_3d_with_locks_internal;
use crate::router::{
    route_one_net_3d_with_locks, EscapeOverride, Route3D, RoutingConfig, RoutingEventKind,
    RoutingEventRecord, Segment3D, ViaResult,
};

pub(crate) struct RipupResult {
    /// Nets that are still unrouted after ripup attempts.
    pub(crate) still_failed: Vec<String>,
    /// Number of nets recovered by ripup.
    pub(crate) recovered: usize,
    /// Nets whose routes/vias were changed (either recovered failed nets or
    /// rerouted victim nets). Used to selectively rebuild the output.
    pub(crate) touched_nets: std::collections::HashSet<String>,
    /// New ViaResults for touched nets.
    pub(crate) new_vias: Vec<ViaResult>,
    /// Structured failures for unrecovered nets in this ripup phase.
    pub(crate) event_records: Vec<RoutingEventRecord>,
}

fn pins_with_escape_override(
    net_name: &str,
    pin_lookup: &std::collections::HashMap<&str, &Vec<Point>>,
    escape_overrides: &std::collections::HashMap<String, EscapeOverride>,
) -> Option<Vec<Point>> {
    let mut pins = (*pin_lookup.get(net_name)?).clone();
    if let Some(&EscapeOverride {
        x,
        y,
        inner_layer,
        stacked_to_layer: _,
    }) = escape_overrides.get(net_name)
    {
        if let Some(first) = pins.first_mut() {
            *first = Point::with_layer(x, y, inner_layer);
        }
    }
    Some(pins)
}

fn via_to_result(
    net_name: &str,
    via: &crate::router::Via,
    config: &RoutingConfig,
    layer_name: &dyn Fn(u8) -> String,
) -> ViaResult {
    let from_name = layer_name(via.from_layer);
    let to_name = layer_name(via.to_layer);
    let (l1, l2) = if via.from_layer <= via.to_layer {
        (from_name, to_name)
    } else {
        (to_name, from_name)
    };
    ViaResult {
        net_name: net_name.to_string(),
        x: via.x,
        y: via.y,
        diameter: config.via_diameter,
        drill: config.via_drill,
        layers: (l1, l2),
    }
}

fn committed_obstacles_excluding(
    committed_routes: &std::collections::HashMap<String, Route3D>,
    initial_obstacles: &[crate::obstacles::Obstacle],
    removed: &std::collections::HashSet<String>,
    config: &RoutingConfig,
    effective_trace_inflate: &dyn Fn(&str) -> f64,
    via_r: f64,
) -> crate::obstacles::LayeredObstacles {
    use crate::obstacles::{LayeredObstacles, Obstacle, LAYER_ALL};

    let mut obs = LayeredObstacles::new(initial_obstacles.to_vec());
    for (name, route) in committed_routes {
        if removed.contains(name) {
            continue;
        }
        let inflate = effective_trace_inflate(name);
        for seg in &route.segments {
            obs.push(Obstacle::from_segment(
                seg.a.0,
                seg.a.1,
                seg.b.0,
                seg.b.1,
                inflate,
                name,
                if (seg.layer as usize) < config.stackup.num_layers {
                    seg.layer
                } else {
                    LAYER_ALL
                },
            ));
        }
        for pair in route.segments.windows(2) {
            if pair[0].layer == pair[1].layer {
                continue;
            }
            let vx = pair[1].a.0;
            let vy = pair[1].a.1;
            obs.push(Obstacle {
                x_min: vx - via_r,
                y_min: vy - via_r,
                x_max: vx + via_r,
                y_max: vy + via_r,
                net: name.clone(),
                layer: LAYER_ALL,
            });
        }
    }
    obs
}

fn route_transaction_net(
    net_name: &str,
    pin_lookup: &std::collections::HashMap<&str, &Vec<Point>>,
    escape_overrides: &std::collections::HashMap<String, EscapeOverride>,
    committed_routes: &std::collections::HashMap<String, Route3D>,
    removed: &std::collections::HashSet<String>,
    obstacles: &crate::obstacles::LayeredObstacles,
    config: &RoutingConfig,
    bga_cost_model: &CostModel,
    corner_inflate: f64,
    effective_trace_width: &dyn Fn(&str) -> f64,
    layer_name: &dyn Fn(u8) -> String,
) -> Option<(Route3D, Vec<ViaResult>, Vec<crate::router::Via>)> {
    let pins = pins_with_escape_override(net_name, pin_lookup, escape_overrides)?;
    if pins.len() < 2 {
        return None;
    }
    let cost = if config.bga_pad_nets.contains(net_name) {
        bga_cost_model
    } else {
        &config.cost_model
    };
    let width = effective_trace_width(net_name);
    let via_keepout_r = config.via_diameter * 0.5 + config.clearance;
    let committed_snapshot: Vec<Route3D> = committed_routes
        .values()
        .filter(|route| route.net_name != net_name && !removed.contains(&route.net_name))
        .cloned()
        .collect();
    let mut segments = Vec::<Segment3D>::new();
    let mut via_results = Vec::<ViaResult>::new();
    let mut raw_vias = Vec::<crate::router::Via>::new();

    for (idx, pair) in pins.windows(2).enumerate() {
        let src = &pair[0];
        let tgt = &pair[1];
        let src_layer = src.layer.unwrap_or(255);
        let tgt_layer = tgt.layer.unwrap_or(255);
        let has_escape = idx == 0 && escape_overrides.contains_key(net_name);
        let result = route_one_net_3d_with_locks(
            net_name,
            (src.x, src.y, src_layer),
            (tgt.x, tgt.y, tgt_layer),
            obstacles,
            &config.stackup,
            cost,
            width,
            corner_inflate,
            has_escape,
            false,
            None,
            0.0,
            &committed_snapshot,
            via_keepout_r,
        )
        .or_else(|| {
            has_escape.then(|| {
                route_one_net_3d_with_locks(
                    net_name,
                    (src.x, src.y, src_layer),
                    (tgt.x, tgt.y, tgt_layer),
                    obstacles,
                    &config.stackup,
                    cost,
                    width,
                    corner_inflate,
                    false,
                    false,
                    None,
                    0.0,
                    &committed_snapshot,
                    via_keepout_r,
                )
            })?
        });
        let (route, vias) = result?;
        for via in &vias {
            via_results.push(via_to_result(net_name, via, config, layer_name));
        }
        raw_vias.extend(vias);
        segments.extend(route.segments);
    }
    if segments.is_empty() {
        return None;
    }
    Some((
        Route3D {
            net_name: net_name.to_string(),
            segments,
            width,
        },
        via_results,
        raw_vias,
    ))
}

#[allow(clippy::too_many_arguments)]
fn route_shaped_diff_pair_transaction(
    p_net: &str,
    n_net: &str,
    gap: f64,
    pin_lookup: &std::collections::HashMap<&str, &Vec<Point>>,
    escape_overrides: &std::collections::HashMap<String, EscapeOverride>,
    committed_routes: &std::collections::HashMap<String, Route3D>,
    removed: &std::collections::HashSet<String>,
    obstacles: &crate::obstacles::LayeredObstacles,
    config: &RoutingConfig,
    bga_cost_model: &CostModel,
    corner_inflate: f64,
    effective_trace_width: &dyn Fn(&str) -> f64,
    layer_name: &dyn Fn(u8) -> String,
) -> Option<Vec<(String, Route3D, Vec<ViaResult>, Vec<crate::router::Via>)>> {
    let p_pins = pins_with_escape_override(p_net, pin_lookup, escape_overrides)?;
    let n_pins = pins_with_escape_override(n_net, pin_lookup, escape_overrides)?;
    if p_pins.len() != 2 || n_pins.len() != 2 {
        return None;
    }

    let p_width = effective_trace_width(p_net);
    let p_cost = if config.bga_pad_nets.contains(p_net) {
        bga_cost_model
    } else {
        &config.cost_model
    };
    let via_keepout_r = config.via_diameter * 0.5 + config.clearance;
    let committed_snapshot: Vec<Route3D> = committed_routes
        .values()
        .filter(|route| !removed.contains(&route.net_name))
        .cloned()
        .collect();
    let p_src = (p_pins[0].x, p_pins[0].y, p_pins[0].layer.unwrap_or(255));
    let p_tgt = (p_pins[1].x, p_pins[1].y, p_pins[1].layer.unwrap_or(255));
    let effective_gap = crate::coupled_pair::coupled_safe_offset(gap, p_width);
    let endpoint_skip_r_sq = 2.5_f64 * 2.5_f64;
    let p_src_x = p_src.0;
    let p_src_y = p_src.1;
    let p_tgt_x = p_tgt.0;
    let p_tgt_y = p_tgt.1;

    let mut best_p: Option<(f64, Route3D, Vec<crate::router::Via>)> = None;
    for &sign in &[1.0_f64, -1.0_f64] {
        let legality = |q: &EdgeQuery| -> bool {
            match *q {
                EdgeQuery::Trace {
                    ax,
                    ay,
                    bx,
                    by,
                    layer,
                } => {
                    let mid_x = (ax + bx) * 0.5;
                    let mid_y = (ay + by) * 0.5;
                    let d_src_sq = (mid_x - p_src_x).powi(2) + (mid_y - p_src_y).powi(2);
                    let d_tgt_sq = (mid_x - p_tgt_x).powi(2) + (mid_y - p_tgt_y).powi(2);
                    if d_src_sq < endpoint_skip_r_sq || d_tgt_sq < endpoint_skip_r_sq {
                        return true;
                    }
                    if let Some((oa, ob)) =
                        crate::coupled_pair::twin_segment(ax, ay, bx, by, effective_gap, sign)
                    {
                        !obstacles.blocks_segment_on_layer(
                            oa.0,
                            oa.1,
                            ob.0,
                            ob.1,
                            layer,
                            Some(n_net),
                        )
                    } else {
                        true
                    }
                }
                EdgeQuery::Via { .. } => true,
            }
        };
        let Some((p_route, p_vias)) = route_one_net_3d_with_locks_internal(
            p_net,
            p_src,
            p_tgt,
            obstacles,
            &config.stackup,
            p_cost,
            p_width,
            corner_inflate,
            escape_overrides.contains_key(p_net),
            false,
            None,
            0.0,
            &committed_snapshot,
            via_keepout_r,
            true,
            true,
            None,
            Some(&legality as LegalityPredicate),
        ) else {
            continue;
        };
        let p_len: f64 = p_route
            .segments
            .iter()
            .map(|s| ((s.b.0 - s.a.0).powi(2) + (s.b.1 - s.a.1).powi(2)).sqrt())
            .sum();
        if best_p
            .as_ref()
            .map_or(true, |(best_len, _, _)| p_len < *best_len)
        {
            best_p = Some((p_len, p_route, p_vias));
        }
    }
    let (_, p_route, p_raw_vias) = best_p?;

    let mut staged_obstacles = crate::obstacles::LayeredObstacles::with_num_layers(
        obstacles.num_layers(),
        obstacles.obstacles.clone(),
    );
    push_same_net_route_obstacles(
        &mut staged_obstacles,
        p_net,
        &p_route,
        &p_raw_vias,
        p_route.width,
        config.clearance,
        config.via_diameter,
        config.stackup.num_layers,
    );
    let (n_route, n_vias, n_raw_vias) = route_transaction_net(
        n_net,
        pin_lookup,
        escape_overrides,
        committed_routes,
        removed,
        &staged_obstacles,
        config,
        bga_cost_model,
        corner_inflate,
        effective_trace_width,
        layer_name,
    )?;

    let p_vias: Vec<ViaResult> = p_raw_vias
        .iter()
        .map(|via| via_to_result(p_net, via, config, layer_name))
        .collect();

    Some(vec![
        (p_net.to_string(), p_route, p_vias, p_raw_vias),
        (n_net.to_string(), n_route, n_vias, n_raw_vias),
    ])
}

fn diff_pair_transaction_blockers(
    failed_net: &str,
    partner_net: &str,
    committed_routes: &std::collections::HashMap<String, Route3D>,
    pin_lookup: &std::collections::HashMap<&str, &Vec<Point>>,
    escape_overrides: &std::collections::HashMap<String, EscapeOverride>,
    learned_blockers: &[String],
    via_conflicts: &std::collections::HashMap<String, Vec<String>>,
) -> Vec<String> {
    const MAX_BLOCKERS: usize = 8;
    const BBOX_MARGIN_MM: f64 = 10.0;

    let mut ordered = Vec::<String>::new();

    for blocker in learned_blockers {
        if blocker != failed_net
            && blocker != partner_net
            && committed_routes.contains_key(blocker)
            && !ordered.iter().any(|known| known == blocker)
        {
            ordered.push(blocker.clone());
        }
    }

    if let Some(blockers) = via_conflicts.get(failed_net) {
        for blocker in blockers {
            if blocker != failed_net
                && blocker != partner_net
                && committed_routes.contains_key(blocker)
                && !ordered.iter().any(|known| known == blocker)
            {
                ordered.push(blocker.clone());
            }
        }
    }
    if let Some(blockers) = via_conflicts.get(partner_net) {
        for blocker in blockers {
            if blocker != failed_net
                && blocker != partner_net
                && committed_routes.contains_key(blocker)
                && !ordered.iter().any(|known| known == blocker)
            {
                ordered.push(blocker.clone());
            }
        }
    }

    let mut pins = Vec::<Point>::new();
    if let Some(mut failed_pins) =
        pins_with_escape_override(failed_net, pin_lookup, escape_overrides)
    {
        pins.append(&mut failed_pins);
    }
    if let Some(mut partner_pins) =
        pins_with_escape_override(partner_net, pin_lookup, escape_overrides)
    {
        pins.append(&mut partner_pins);
    }
    if pins.is_empty() {
        ordered.truncate(MAX_BLOCKERS);
        return ordered;
    }

    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for pin in &pins {
        min_x = min_x.min(pin.x);
        min_y = min_y.min(pin.y);
        max_x = max_x.max(pin.x);
        max_y = max_y.max(pin.y);
    }
    let center = ((min_x + max_x) * 0.5, (min_y + max_y) * 0.5);
    let mut nearby = Vec::<(String, f64)>::new();
    for (name, route) in committed_routes {
        if name == failed_net || name == partner_net || ordered.iter().any(|known| known == name) {
            continue;
        }
        let mut best = f64::INFINITY;
        for seg in &route.segments {
            let sx_min = seg.a.0.min(seg.b.0);
            let sy_min = seg.a.1.min(seg.b.1);
            let sx_max = seg.a.0.max(seg.b.0);
            let sy_max = seg.a.1.max(seg.b.1);
            if sx_max < min_x - BBOX_MARGIN_MM
                || sx_min > max_x + BBOX_MARGIN_MM
                || sy_max < min_y - BBOX_MARGIN_MM
                || sy_min > max_y + BBOX_MARGIN_MM
            {
                continue;
            }
            let mid = ((seg.a.0 + seg.b.0) * 0.5, (seg.a.1 + seg.b.1) * 0.5);
            best = best.min(((mid.0 - center.0).powi(2) + (mid.1 - center.1).powi(2)).sqrt());
        }
        if best.is_finite() {
            nearby.push((name.clone(), best));
        }
    }
    nearby.sort_by(|a, b| a.1.total_cmp(&b.1).then_with(|| a.0.cmp(&b.0)));
    for (name, _) in nearby {
        if !ordered.iter().any(|known| known == &name) {
            ordered.push(name);
        }
        if ordered.len() >= MAX_BLOCKERS {
            break;
        }
    }
    ordered.truncate(MAX_BLOCKERS);
    ordered
}

pub(crate) fn diff_pair_transaction_rescue_phase(
    failed_nets: &[String],
    committed_routes: &mut std::collections::HashMap<String, Route3D>,
    ordered_pins: &[(String, Vec<Point>)],
    initial_obstacles: &[crate::obstacles::Obstacle],
    config: &RoutingConfig,
    escape_overrides: &std::collections::HashMap<String, EscapeOverride>,
    bga_cost_model: &CostModel,
    corner_inflate: f64,
    effective_trace_width: &dyn Fn(&str) -> f64,
    effective_trace_inflate: &dyn Fn(&str) -> f64,
    layer_name: &dyn Fn(u8) -> String,
    prior_event_records: &[RoutingEventRecord],
    blocker_oracle: &crate::blocker_oracle::BlockerOracle,
    via_conflicts: &std::collections::HashMap<String, Vec<String>>,
) -> RipupResult {
    let pin_lookup: std::collections::HashMap<&str, &Vec<Point>> = ordered_pins
        .iter()
        .map(|(name, pins)| (name.as_str(), pins))
        .collect();
    let mut p_to_n = std::collections::HashMap::<String, String>::new();
    let mut n_to_p = std::collections::HashMap::<String, String>::new();
    let mut pair_gap = std::collections::HashMap::<String, f64>::new();
    for (p, n, _) in &config.diff_pairs {
        p_to_n.insert(p.clone(), n.clone());
        n_to_p.insert(n.clone(), p.clone());
    }
    for (p, n, gap) in &config.diff_pairs {
        pair_gap.insert(p.clone(), *gap);
        pair_gap.insert(n.clone(), *gap);
    }

    let mut touched_nets = std::collections::HashSet::<String>::new();
    let mut new_vias = Vec::<ViaResult>::new();
    let mut event_records = Vec::<RoutingEventRecord>::new();
    let mut recovered_nets = std::collections::HashSet::<String>::new();
    let mut recovered = 0usize;
    let via_r = config.via_diameter * 0.5 + config.clearance;

    for failed_net in failed_nets {
        if recovered_nets.contains(failed_net) {
            continue;
        }
        let Some(partner_net) = n_to_p
            .get(failed_net)
            .or_else(|| p_to_n.get(failed_net))
            .cloned()
        else {
            continue;
        };
        if !committed_routes.contains_key(&partner_net) {
            continue;
        }

        let mut learned_blockers = Vec::<String>::new();
        for record in prior_event_records.iter().rev() {
            if record.net_name != *failed_net && record.net_name != partner_net {
                continue;
            }
            for blocker in &record.blockers {
                if blocker != failed_net
                    && blocker != &partner_net
                    && committed_routes.contains_key(blocker)
                    && !learned_blockers.iter().any(|known| known == blocker)
                {
                    learned_blockers.push(blocker.clone());
                }
            }
        }
        const DIFF_PAIR_ORACLE_BLOCKER_BUDGET: usize = 8;
        for blocker in blocker_oracle
            .blocker_closure(failed_net, DIFF_PAIR_ORACLE_BLOCKER_BUDGET)
            .into_iter()
            .chain(blocker_oracle.blocker_closure(&partner_net, DIFF_PAIR_ORACLE_BLOCKER_BUDGET))
        {
            if blocker != *failed_net
                && blocker != partner_net
                && committed_routes.contains_key(&blocker)
                && !learned_blockers.iter().any(|known| known == &blocker)
            {
                learned_blockers.push(blocker);
            }
        }

        let candidate_blockers = diff_pair_transaction_blockers(
            failed_net,
            &partner_net,
            committed_routes,
            &pin_lookup,
            escape_overrides,
            &learned_blockers,
            via_conflicts,
        );
        let mut blocker_sets = Vec::<Vec<String>>::from([Vec::new()]);
        for blocker in &candidate_blockers {
            blocker_sets.push(vec![blocker.clone()]);
        }
        for i in 0..candidate_blockers.len().min(5) {
            for j in (i + 1)..candidate_blockers.len().min(6) {
                blocker_sets.push(vec![
                    candidate_blockers[i].clone(),
                    candidate_blockers[j].clone(),
                ]);
            }
        }
        // Triple-blocker tuples. Bounded: top-4 candidates → C(4,3)=4
        // combinations. Empirically (kvm-board, 2026-05-03): the 3 remaining
        // failed N-side diff pairs (HDMICN, HDMID0N, HDMID2N) all fail with
        // 24 pair attempts exhausted — same blockers (+5V, HDMICP, CEC,
        // DDC_SCL, HDMI_HPD) form an immovable wall. Trying triples gives
        // a chance for the search to find a triple-displacement that opens
        // a corridor where pairs cannot.
        for i in 0..candidate_blockers.len().min(4) {
            for j in (i + 1)..candidate_blockers.len().min(5) {
                for k in (j + 1)..candidate_blockers.len().min(6) {
                    blocker_sets.push(vec![
                        candidate_blockers[i].clone(),
                        candidate_blockers[j].clone(),
                        candidate_blockers[k].clone(),
                    ]);
                }
            }
        }

        let mut attempted = Vec::<String>::new();
        let mut committed = false;
        for blockers in blocker_sets {
            attempted.push(if blockers.is_empty() {
                partner_net.clone()
            } else {
                format!("{}+{}", partner_net, blockers.join("+"))
            });
            let mut removed = std::collections::HashSet::<String>::from([
                failed_net.clone(),
                partner_net.clone(),
            ]);
            for blocker in &blockers {
                removed.insert(blocker.clone());
            }
            let mut obs = committed_obstacles_excluding(
                committed_routes,
                initial_obstacles,
                &removed,
                config,
                effective_trace_inflate,
                via_r,
            );

            let p_net = n_to_p
                .get(failed_net)
                .cloned()
                .unwrap_or_else(|| failed_net.clone());
            let n_net = p_to_n
                .get(failed_net)
                .cloned()
                .unwrap_or_else(|| failed_net.clone());
            let pair_routes = if let Some(gap) = pair_gap.get(failed_net).copied() {
                route_shaped_diff_pair_transaction(
                    &p_net,
                    &n_net,
                    gap,
                    &pin_lookup,
                    escape_overrides,
                    committed_routes,
                    &removed,
                    &obs,
                    config,
                    bga_cost_model,
                    corner_inflate,
                    effective_trace_width,
                    layer_name,
                )
            } else {
                None
            };
            let Some(pair_routes) = pair_routes.or_else(|| {
                let (failed_route, failed_vias, failed_raw_vias) = route_transaction_net(
                    failed_net,
                    &pin_lookup,
                    escape_overrides,
                    committed_routes,
                    &removed,
                    &obs,
                    config,
                    bga_cost_model,
                    corner_inflate,
                    effective_trace_width,
                    layer_name,
                )?;
                push_same_net_route_obstacles(
                    &mut obs,
                    failed_net,
                    &failed_route,
                    &failed_raw_vias,
                    failed_route.width,
                    config.clearance,
                    config.via_diameter,
                    config.stackup.num_layers,
                );

                let (partner_route, partner_vias, partner_raw_vias) = route_transaction_net(
                    &partner_net,
                    &pin_lookup,
                    escape_overrides,
                    committed_routes,
                    &removed,
                    &obs,
                    config,
                    bga_cost_model,
                    corner_inflate,
                    effective_trace_width,
                    layer_name,
                )?;
                Some(vec![
                    (
                        failed_net.clone(),
                        failed_route,
                        failed_vias,
                        failed_raw_vias,
                    ),
                    (
                        partner_net.clone(),
                        partner_route,
                        partner_vias,
                        partner_raw_vias,
                    ),
                ])
            }) else {
                continue;
            };
            for (net, route, _, raw_vias) in &pair_routes {
                push_same_net_route_obstacles(
                    &mut obs,
                    net,
                    route,
                    raw_vias,
                    route.width,
                    config.clearance,
                    config.via_diameter,
                    config.stackup.num_layers,
                );
            }

            let mut blocker_routes =
                Vec::<(String, Route3D, Vec<ViaResult>, Vec<crate::router::Via>)>::new();
            let mut blockers_ok = true;
            for blocker in &blockers {
                let Some((route, vias, raw_vias)) = route_transaction_net(
                    blocker,
                    &pin_lookup,
                    escape_overrides,
                    committed_routes,
                    &removed,
                    &obs,
                    config,
                    bga_cost_model,
                    corner_inflate,
                    effective_trace_width,
                    layer_name,
                ) else {
                    blockers_ok = false;
                    break;
                };
                push_same_net_route_obstacles(
                    &mut obs,
                    blocker,
                    &route,
                    &raw_vias,
                    route.width,
                    config.clearance,
                    config.via_diameter,
                    config.stackup.num_layers,
                );
                blocker_routes.push((blocker.clone(), route, vias, raw_vias));
            }
            if !blockers_ok {
                continue;
            }

            for (net, route, vias, _) in pair_routes {
                committed_routes.insert(net.clone(), route);
                touched_nets.insert(net);
                new_vias.extend(vias);
            }
            for (blocker, route, vias, _) in blocker_routes {
                committed_routes.insert(blocker.clone(), route);
                touched_nets.insert(blocker);
                new_vias.extend(vias);
            }
            recovered_nets.insert(failed_net.clone());
            recovered_nets.insert(partner_net.clone());
            recovered += 1;
            committed = true;
            eprintln!(
                "  diff-pair rescue: {} recovered with partner {} after moving {:?}",
                failed_net, partner_net, blockers
            );
            break;
        }

        if !committed {
            event_records.push(RoutingEventRecord {
                net_name: failed_net.clone(),
                kind: RoutingEventKind::RescueFailed,
                stage: "diff-pair-rescue".to_string(),
                detail: "partner transaction failed".to_string(),
                location: pin_lookup
                    .get(failed_net.as_str())
                    .and_then(|pins| pins.first())
                    .map(|point| (point.x, point.y, point.layer.unwrap_or(255))),
                blockers: attempted,
            });
        }
    }

    let still_failed = failed_nets
        .iter()
        .filter(|net| !recovered_nets.contains(*net))
        .cloned()
        .collect();

    RipupResult {
        still_failed,
        recovered,
        touched_nets,
        new_vias,
        event_records,
    }
}

/// After the main routing pass, attempt to route failed nets by temporarily
/// ripping up committed nets that block them.
///
/// For each failed net, we identify candidate "blocker" nets whose committed
/// routes pass through the failed net's pin-pair bounding box.  For each
/// candidate blocker we:
///   1. Remove the blocker from the obstacle set
///   2. Try to route the failed net
///   3. If successful, add the failed net's route and try to re-route the blocker
///   4. If both succeed, keep the swap.  Otherwise revert.
pub(crate) fn targeted_ripup_phase(
    failed_nets: &[String],
    committed_routes: &mut std::collections::HashMap<String, Route3D>,
    ordered_pins: &[(String, Vec<Point>)],
    initial_obstacles: &[crate::obstacles::Obstacle],
    config: &RoutingConfig,
    escape_overrides: &std::collections::HashMap<String, EscapeOverride>,
    bga_cost_model: &CostModel,
    corner_inflate: f64,
    via_r: f64,
    effective_trace_width: &dyn Fn(&str) -> f64,
    effective_trace_inflate: &dyn Fn(&str) -> f64,
    layer_name: &dyn Fn(u8) -> String,
    via_conflicts: &std::collections::HashMap<String, Vec<String>>,
    blocker_oracle: &crate::blocker_oracle::BlockerOracle,
    ripup_iter: usize,
) -> RipupResult {
    use crate::obstacles::{LayeredObstacles, Obstacle, LAYER_ALL};
    use std::io::Write as _;
    use std::sync::atomic::{AtomicUsize, Ordering};

    // --- Structured logging setup ---
    static RIPUP_CALL_COUNTER: AtomicUsize = AtomicUsize::new(0);
    let iter = RIPUP_CALL_COUNTER.fetch_add(1, Ordering::SeqCst);
    let log_path =
        std::env::var("RIPUP_LOG").unwrap_or_else(|_| "/tmp/ripup-trace.jsonl".to_string());
    let mut log_file = std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(&log_path)
        .ok();
    let phase_start = std::time::Instant::now();

    // Helper: compute Euclidean length of a list of segments (in mm).
    let seg_len_mm = |segs: &[Segment3D]| -> f64 {
        segs.iter()
            .map(|s| {
                let dx = s.b.0 - s.a.0;
                let dy = s.b.1 - s.a.1;
                (dx * dx + dy * dy).sqrt()
            })
            .sum::<f64>()
    };

    // Helper: write one JSON-lines entry; silently ignores I/O errors.
    macro_rules! write_ripup_log {
        ($file:expr, $obj:expr) => {
            if let Some(ref mut f) = $file {
                writeln!(f, "{}", $obj).ok();
            }
        };
    }

    let mut still_failed: Vec<String> = Vec::new();
    let mut recovered: usize = 0;
    let mut touched_nets: std::collections::HashSet<String> = std::collections::HashSet::new();
    let mut new_vias: Vec<ViaResult> = Vec::new();
    let mut event_records: Vec<RoutingEventRecord> = Vec::new();

    // Build a quick lookup: net_name -> pin pairs from ordered_pins
    let pin_lookup: std::collections::HashMap<&str, &Vec<Point>> = ordered_pins
        .iter()
        .map(|(name, pins)| (name.as_str(), pins))
        .collect();

    // Max blocker candidates to try per failed net (avoid O(n^2) explosion).
    // Escalate per iteration: later iters cast wider nets because tight
    // iter-0 candidates already failed. Without escalation, iter 1+ reuses
    // the same inputs and produces the same zero-recovery result.
    let max_candidates: usize = match ripup_iter {
        0 => 8,
        1 => 16,
        2 => 32,
        _ => 64,
    };
    // Bbox margin for blocker candidate search, scaled per iter. Iter 0 keeps
    // the original tight 5mm corridor; later iters widen so blockers further
    // from the failed net's bbox become eligible.
    let bbox_margin: f64 = match ripup_iter {
        0 => 5.0,
        1 => 12.0,
        2 => 25.0,
        _ => 50.0,
    };

    for failed_net in failed_nets {
        // Look up the failed net's pins (with escape override applied)
        let pins_orig = match pin_lookup.get(failed_net.as_str()) {
            Some(p) => *p,
            None => {
                still_failed.push(failed_net.clone());
                event_records.push(RoutingEventRecord {
                    net_name: failed_net.clone(),
                    kind: RoutingEventKind::RipupExhausted,
                    stage: format!("ripup.iter.{:02}", ripup_iter),
                    detail: "missing pin metadata for failed net".to_string(),
                    location: None,
                    blockers: Vec::new(),
                });
                continue;
            }
        };
        if pins_orig.len() < 2 {
            still_failed.push(failed_net.clone());
            event_records.push(RoutingEventRecord {
                net_name: failed_net.clone(),
                kind: RoutingEventKind::RipupExhausted,
                stage: format!("ripup.iter.{:02}", ripup_iter),
                detail: "not enough pins for reroute".to_string(),
                location: pins_orig
                    .first()
                    .map(|point| (point.x, point.y, point.layer.unwrap_or(255))),
                blockers: Vec::new(),
            });
            continue;
        }

        // Apply escape override if present
        let pins_owned: Vec<Point>;
        let pins: &[Point] = if let Some(&EscapeOverride {
            x: ex,
            y: ey,
            inner_layer: il,
            stacked_to_layer: _,
        }) = escape_overrides.get(failed_net)
        {
            let mut v = pins_orig.clone();
            if !v.is_empty() {
                v[0] = Point::with_layer(ex, ey, il);
            }
            pins_owned = v;
            &pins_owned
        } else {
            pins_orig
        };

        // Compute bounding box of the failed net's pins (with margin)
        let (mut fx_min, mut fy_min) = (f64::INFINITY, f64::INFINITY);
        let (mut fx_max, mut fy_max) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
        for p in pins.iter() {
            fx_min = fx_min.min(p.x);
            fy_min = fy_min.min(p.y);
            fx_max = fx_max.max(p.x);
            fy_max = fy_max.max(p.y);
        }
        let margin = bbox_margin;

        // Find candidate blockers: committed nets whose routes pass through
        // the failed net's bounding box (expanded by margin).
        let mut candidates: Vec<(String, f64)> = committed_routes
            .iter()
            .filter(|(name, _)| *name != failed_net)
            .filter_map(|(name, route)| {
                // Check if any segment overlaps the expanded bbox
                let mut min_dist = f64::INFINITY;
                for seg in &route.segments {
                    let sx_min = seg.a.0.min(seg.b.0);
                    let sy_min = seg.a.1.min(seg.b.1);
                    let sx_max = seg.a.0.max(seg.b.0);
                    let sy_max = seg.a.1.max(seg.b.1);
                    if sx_max >= fx_min - margin
                        && sx_min <= fx_max + margin
                        && sy_max >= fy_min - margin
                        && sy_min <= fy_max + margin
                    {
                        // Compute distance from segment midpoint to failed net center
                        let mid_x = (seg.a.0 + seg.b.0) * 0.5;
                        let mid_y = (seg.a.1 + seg.b.1) * 0.5;
                        let cx = (fx_min + fx_max) * 0.5;
                        let cy = (fy_min + fy_max) * 0.5;
                        let d = ((mid_x - cx).powi(2) + (mid_y - cy).powi(2)).sqrt();
                        min_dist = min_dist.min(d);
                    }
                }
                if min_dist.is_finite() {
                    Some((name.clone(), min_dist))
                } else {
                    None
                }
            })
            .collect();

        // Sort by proximity (closest blocker first), limit candidates
        candidates.sort_by(|a, b| {
            a.1.partial_cmp(&b.1)
                .unwrap_or(std::cmp::Ordering::Equal)
                .then_with(|| a.0.cmp(&b.0))
        });
        candidates.truncate(max_candidates);

        let prioritized = prioritize_ripup_candidates(
            failed_net,
            candidates,
            via_conflicts,
            blocker_oracle,
            committed_routes,
            max_candidates,
        );
        if let Some(vc_nets) = via_conflicts.get(failed_net) {
            let active_priorities: Vec<String> = prioritized
                .iter()
                .map(|(name, _)| name.clone())
                .filter(|name| vc_nets.contains(name))
                .collect();
            if !active_priorities.is_empty() {
                eprintln!(
                    "    ripup: {} via-collision priority blockers: {:?}",
                    failed_net, active_priorities
                );
            }
        }
        candidates = prioritized;

        // Pre-compute target_pins JSON array for logging.
        let target_pins_json: serde_json::Value = serde_json::Value::Array(
            pins.iter()
                .map(|p| serde_json::json!([p.x, p.y, p.layer.unwrap_or(255)]))
                .collect(),
        );
        let all_blocker_names_single: Vec<String> =
            candidates.iter().map(|(n, _)| n.clone()).collect();
        let _failed_count_before_single = committed_routes.len(); // proxy: how many committed

        let mut did_recover = false;
        let mut single_blockers_tried: Vec<String> = Vec::new();

        for (blocker_name, _) in &candidates {
            single_blockers_tried.push(blocker_name.clone());
            // 1. Remove blocker's routes from committed
            let blocker_data = match committed_routes.remove(blocker_name) {
                Some(d) => d,
                None => continue,
            };

            // 2. Rebuild obstacles: initial + all committed (without blocker)
            let mut obs = LayeredObstacles::new(initial_obstacles.to_vec());
            for (cname, croute) in committed_routes.iter() {
                let c_inflate = effective_trace_inflate(cname);
                for seg in &croute.segments {
                    obs.push(Obstacle::from_segment(
                        seg.a.0,
                        seg.a.1,
                        seg.b.0,
                        seg.b.1,
                        c_inflate,
                        cname,
                        if (seg.layer as usize) < config.stackup.num_layers {
                            seg.layer
                        } else {
                            LAYER_ALL
                        },
                    ));
                }
            }
            // Also add via obstacles for all committed nets (approximate:
            // use standard via radius for all)
            for (cname, croute) in committed_routes.iter() {
                // Detect vias from layer transitions in the route
                let segs = &croute.segments;
                for i in 1..segs.len() {
                    if segs[i].layer != segs[i - 1].layer {
                        // Via at the junction point
                        let vx = segs[i].a.0;
                        let vy = segs[i].a.1;
                        obs.push(Obstacle {
                            x_min: vx - via_r,
                            y_min: vy - via_r,
                            x_max: vx + via_r,
                            y_max: vy + via_r,
                            net: cname.clone(),
                            layer: LAYER_ALL,
                        });
                    }
                }
            }

            // 3. Try routing the failed net (all pin pairs)
            let failed_tw = effective_trace_width(failed_net);
            let failed_inflate = effective_trace_inflate(failed_net);
            let effective_cost = if config.bga_pad_nets.contains(failed_net.as_str()) {
                bga_cost_model
            } else {
                &config.cost_model
            };

            // Build committed_routes_snapshot for via collision check
            let committed_snapshot: Vec<Route3D> = committed_routes
                .values()
                .filter(|r| r.net_name != *failed_net)
                .cloned()
                .collect();
            let via_keepout_r = config.via_diameter * 0.5 + config.clearance;

            let mut failed_segments: Vec<Segment3D> = Vec::new();
            let mut failed_via_results: Vec<ViaResult> = Vec::new();
            let mut failed_obs: Vec<Obstacle> = Vec::new();
            let mut all_pairs_ok = true;

            for pair in pins.windows(2) {
                let src = &pair[0];
                let tgt = &pair[1];
                let src_layer = src.layer.unwrap_or(255);
                let tgt_layer = tgt.layer.unwrap_or(255);

                let has_escape = escape_overrides.contains_key(failed_net)
                    && std::ptr::eq(pair.as_ptr(), pins.as_ptr());

                let result = route_one_net_3d_with_locks(
                    failed_net,
                    (src.x, src.y, src_layer),
                    (tgt.x, tgt.y, tgt_layer),
                    &obs,
                    &config.stackup,
                    effective_cost,
                    failed_tw,
                    corner_inflate,
                    has_escape,
                    false,
                    None, // no congestion in ripup phase
                    0.0,
                    &committed_snapshot,
                    via_keepout_r,
                );

                // If locked route failed, try unlocked
                let result = match result {
                    Some(r) => Some(r),
                    None if has_escape => route_one_net_3d_with_locks(
                        failed_net,
                        (src.x, src.y, src_layer),
                        (tgt.x, tgt.y, tgt_layer),
                        &obs,
                        &config.stackup,
                        effective_cost,
                        failed_tw,
                        corner_inflate,
                        false,
                        false,
                        None,
                        0.0,
                        &committed_snapshot,
                        via_keepout_r,
                    ),
                    None => None,
                };

                match result {
                    Some((route3d, route_vias)) => {
                        // Fix #3: Ripup must honor via-on-track clearance
                        // just like the primary phase. Without this, a ripup
                        // can land a via on top of a committed foreign track
                        // (e.g. CSI_CKN↔PWR_LED_P short). The A* already
                        // checks phantom vias at endpoints, but intermediate
                        // vias are not validated — this post-route scan is
                        // the safety net.
                        let via_track_r_rip = config.via_diameter * 0.5 + config.clearance;
                        let via_collides = route_vias.iter().any(|via| {
                            committed_snapshot.iter().any(|croute| {
                                let threshold = via_track_r_rip + croute.width * 0.5;
                                let threshold_sq = threshold * threshold;
                                croute.segments.iter().any(|seg| {
                                    let via_lo = via.from_layer.min(via.to_layer);
                                    let via_hi = via.from_layer.max(via.to_layer);
                                    if seg.layer < via_lo || seg.layer > via_hi {
                                        return false;
                                    }
                                    let dx = seg.b.0 - seg.a.0;
                                    let dy = seg.b.1 - seg.a.1;
                                    let len_sq = dx * dx + dy * dy;
                                    let dist_sq = if len_sq < 1e-20 {
                                        (via.x - seg.a.0).powi(2) + (via.y - seg.a.1).powi(2)
                                    } else {
                                        let t = (((via.x - seg.a.0) * dx + (via.y - seg.a.1) * dy)
                                            / len_sq)
                                            .clamp(0.0, 1.0);
                                        let qx = seg.a.0 + t * dx;
                                        let qy = seg.a.1 + t * dy;
                                        (via.x - qx).powi(2) + (via.y - qy).powi(2)
                                    };
                                    dist_sq < threshold_sq
                                })
                            })
                        });
                        if via_collides {
                            eprintln!(
                                "    ripup: rejecting {} reroute — via-on-track collision with committed foreign route",
                                failed_net
                            );
                            all_pairs_ok = false;
                            break;
                        }

                        // Add segments as obstacles for subsequent pairs
                        for seg in &route3d.segments {
                            failed_obs.push(Obstacle::from_segment(
                                seg.a.0,
                                seg.a.1,
                                seg.b.0,
                                seg.b.1,
                                failed_inflate,
                                failed_net,
                                if (seg.layer as usize) < config.stackup.num_layers {
                                    seg.layer
                                } else {
                                    LAYER_ALL
                                },
                            ));
                        }
                        for via in &route_vias {
                            failed_obs.push(Obstacle {
                                x_min: via.x - via_r,
                                y_min: via.y - via_r,
                                x_max: via.x + via_r,
                                y_max: via.y + via_r,
                                net: failed_net.to_string(),
                                layer: LAYER_ALL,
                            });
                            let from_name = layer_name(via.from_layer);
                            let to_name = layer_name(via.to_layer);
                            let (l1, l2) = if via.from_layer <= via.to_layer {
                                (from_name, to_name)
                            } else {
                                (to_name, from_name)
                            };
                            failed_via_results.push(ViaResult {
                                net_name: failed_net.clone(),
                                x: via.x,
                                y: via.y,
                                diameter: config.via_diameter,
                                drill: config.via_drill,
                                layers: (l1, l2),
                            });
                        }
                        failed_segments.extend(route3d.segments);
                    }
                    None => {
                        all_pairs_ok = false;
                        break;
                    }
                }
            }

            if !all_pairs_ok || failed_segments.is_empty() {
                // Failed net still can't route. Revert blocker.
                committed_routes.insert(blocker_name.clone(), blocker_data);
                write_ripup_log!(
                    log_file,
                    serde_json::json!({
                        "iter": iter,
                        "target_net": failed_net,
                        "target_pins": target_pins_json,
                        "phase": "single",
                        "blockers_tried": [blocker_name],
                        "outcome": "target_reroute_failed",
                        "winning_blockers": null,
                        "target_route_len_mm": null,
                        "failed_count_before": failed_nets.len(),
                        "failed_count_after": null,
                        "timestamp_ms": phase_start.elapsed().as_millis() as u64,
                    })
                );
                continue;
            }

            // 4. Add the failed net's route as obstacles, try re-routing the blocker
            for o in &failed_obs {
                obs.push(o.clone());
            }

            // Look up blocker's pins
            let blocker_pins_orig = match pin_lookup.get(blocker_name.as_str()) {
                Some(p) => *p,
                None => {
                    // Can't find blocker pins — revert
                    committed_routes.insert(blocker_name.clone(), blocker_data);
                    continue;
                }
            };

            let blocker_pins_owned: Vec<Point>;
            let blocker_pins: &[Point] = if let Some(&EscapeOverride {
                x: ex,
                y: ey,
                inner_layer: il,
                stacked_to_layer: _,
            }) = escape_overrides.get(blocker_name)
            {
                let mut v = blocker_pins_orig.clone();
                if !v.is_empty() {
                    v[0] = Point::with_layer(ex, ey, il);
                }
                blocker_pins_owned = v;
                &blocker_pins_owned
            } else {
                blocker_pins_orig
            };

            let blocker_tw = effective_trace_width(blocker_name);
            let blocker_inflate = effective_trace_inflate(blocker_name);
            let blocker_cost = if config.bga_pad_nets.contains(blocker_name.as_str()) {
                bga_cost_model
            } else {
                &config.cost_model
            };

            // Include the failed net in the snapshot for blocker via collision check
            let blocker_snapshot: Vec<Route3D> = {
                let mut snap: Vec<Route3D> = committed_routes
                    .values()
                    .filter(|r| r.net_name != *blocker_name)
                    .cloned()
                    .collect();
                snap.push(Route3D {
                    net_name: failed_net.clone(),
                    segments: failed_segments.clone(),
                    width: failed_tw,
                });
                snap
            };

            let mut blocker_segments: Vec<Segment3D> = Vec::new();
            let mut blocker_via_results: Vec<ViaResult> = Vec::new();
            let mut blocker_ok = true;

            for pair in blocker_pins.windows(2) {
                let src = &pair[0];
                let tgt = &pair[1];
                let src_layer = src.layer.unwrap_or(255);
                let tgt_layer = tgt.layer.unwrap_or(255);

                let has_escape = escape_overrides.contains_key(blocker_name)
                    && std::ptr::eq(pair.as_ptr(), blocker_pins.as_ptr());

                let result = route_one_net_3d_with_locks(
                    blocker_name,
                    (src.x, src.y, src_layer),
                    (tgt.x, tgt.y, tgt_layer),
                    &obs,
                    &config.stackup,
                    blocker_cost,
                    blocker_tw,
                    corner_inflate,
                    has_escape,
                    false,
                    None,
                    0.0,
                    &blocker_snapshot,
                    via_keepout_r,
                );

                let result = match result {
                    Some(r) => Some(r),
                    None if has_escape => route_one_net_3d_with_locks(
                        blocker_name,
                        (src.x, src.y, src_layer),
                        (tgt.x, tgt.y, tgt_layer),
                        &obs,
                        &config.stackup,
                        blocker_cost,
                        blocker_tw,
                        corner_inflate,
                        false,
                        false,
                        None,
                        0.0,
                        &blocker_snapshot,
                        via_keepout_r,
                    ),
                    None => None,
                };

                match result {
                    Some((route3d, route_vias)) => {
                        // Add as obstacles for subsequent pairs of blocker
                        for seg in &route3d.segments {
                            obs.push(Obstacle::from_segment(
                                seg.a.0,
                                seg.a.1,
                                seg.b.0,
                                seg.b.1,
                                blocker_inflate,
                                blocker_name,
                                if (seg.layer as usize) < config.stackup.num_layers {
                                    seg.layer
                                } else {
                                    LAYER_ALL
                                },
                            ));
                        }
                        for via in &route_vias {
                            obs.push(Obstacle {
                                x_min: via.x - via_r,
                                y_min: via.y - via_r,
                                x_max: via.x + via_r,
                                y_max: via.y + via_r,
                                net: blocker_name.to_string(),
                                layer: LAYER_ALL,
                            });
                            let from_name = layer_name(via.from_layer);
                            let to_name = layer_name(via.to_layer);
                            let (l1, l2) = if via.from_layer <= via.to_layer {
                                (from_name, to_name)
                            } else {
                                (to_name, from_name)
                            };
                            blocker_via_results.push(ViaResult {
                                net_name: blocker_name.clone(),
                                x: via.x,
                                y: via.y,
                                diameter: config.via_diameter,
                                drill: config.via_drill,
                                layers: (l1, l2),
                            });
                        }
                        blocker_segments.extend(route3d.segments);
                    }
                    None => {
                        blocker_ok = false;
                        break;
                    }
                }
            }

            if !blocker_ok || blocker_segments.is_empty() {
                // Blocker can't re-route. Revert: put blocker back, discard failed route.
                committed_routes.insert(blocker_name.clone(), blocker_data);
                write_ripup_log!(
                    log_file,
                    serde_json::json!({
                        "iter": iter,
                        "target_net": failed_net,
                        "target_pins": target_pins_json,
                        "phase": "single",
                        "blockers_tried": [blocker_name],
                        "outcome": "blocker_reroute_failed",
                        "winning_blockers": null,
                        "target_route_len_mm": null,
                        "failed_count_before": failed_nets.len(),
                        "failed_count_after": null,
                        "timestamp_ms": phase_start.elapsed().as_millis() as u64,
                    })
                );
                continue;
            }

            // Both routed successfully! Commit the swap.
            event_records.push(RoutingEventRecord {
                net_name: failed_net.clone(),
                kind: RoutingEventKind::RecoveredByRipup,
                stage: format!("ripup.iter.{:02}", ripup_iter),
                detail: format!("ripped {}", blocker_name),
                location: None,
                blockers: vec![blocker_name.clone()],
            });
            eprintln!(
                "    ripup: {} recovered by ripping {}",
                failed_net, blocker_name
            );

            // Compute route length before moving failed_segments into committed_routes.
            let route_len_mm = seg_len_mm(&failed_segments);

            // Insert both nets into committed_routes
            committed_routes.insert(
                failed_net.clone(),
                Route3D {
                    net_name: failed_net.clone(),
                    segments: failed_segments,
                    width: failed_tw,
                },
            );
            committed_routes.insert(
                blocker_name.clone(),
                Route3D {
                    net_name: blocker_name.clone(),
                    segments: blocker_segments,
                    width: blocker_tw,
                },
            );

            touched_nets.insert(failed_net.clone());
            touched_nets.insert(blocker_name.clone());
            new_vias.extend(failed_via_results);
            new_vias.extend(blocker_via_results);
            recovered += 1;
            did_recover = true;
            write_ripup_log!(
                log_file,
                serde_json::json!({
                    "iter": iter,
                    "target_net": failed_net,
                    "target_pins": target_pins_json,
                    "phase": "single",
                    "blockers_tried": single_blockers_tried,
                    "outcome": "recovered",
                    "winning_blockers": [blocker_name],
                    "target_route_len_mm": route_len_mm,
                    "failed_count_before": failed_nets.len(),
                    "failed_count_after": failed_nets.len() - recovered,
                    "timestamp_ms": phase_start.elapsed().as_millis() as u64,
                })
            );
            break; // Move to next failed net
        }

        if !did_recover {
            let outcome = if candidates.is_empty() {
                "no_blocker_found"
            } else {
                "exhausted"
            };
            write_ripup_log!(
                log_file,
                serde_json::json!({
                    "iter": iter,
                    "target_net": failed_net,
                    "target_pins": target_pins_json,
                    "phase": "single",
                    "blockers_tried": all_blocker_names_single,
                    "outcome": outcome,
                    "winning_blockers": null,
                    "target_route_len_mm": null,
                    "failed_count_before": failed_nets.len(),
                    "failed_count_after": null,
                    "timestamp_ms": phase_start.elapsed().as_millis() as u64,
                })
            );
            still_failed.push(failed_net.clone());
        }
    }

    // ================================================================
    // Second pass: multi-blocker rip-up for nets that single-blocker
    // couldn't recover. Tries pairs of blockers.
    // ================================================================
    if !still_failed.is_empty() {
        let mut multi_still_failed: Vec<String> = Vec::new();
        for failed_net in &still_failed {
            let pins_orig = match pin_lookup.get(failed_net.as_str()) {
                Some(p) => *p,
                None => {
                    multi_still_failed.push(failed_net.clone());
                    continue;
                }
            };
            if pins_orig.len() < 2 {
                multi_still_failed.push(failed_net.clone());
                continue;
            }
            let pins_owned: Vec<Point>;
            let pins: &[Point] = if let Some(&EscapeOverride {
                x: ex,
                y: ey,
                inner_layer: il,
                stacked_to_layer: _,
            }) = escape_overrides.get(failed_net)
            {
                let mut v = pins_orig.clone();
                if !v.is_empty() {
                    v[0] = Point::with_layer(ex, ey, il);
                }
                pins_owned = v;
                &pins_owned
            } else {
                pins_orig
            };

            // Compute bounding box for candidate selection
            let (mut fx_min, mut fy_min) = (f64::INFINITY, f64::INFINITY);
            let (mut fx_max, mut fy_max) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
            for p in pins.iter() {
                fx_min = fx_min.min(p.x);
                fy_min = fy_min.min(p.y);
                fx_max = fx_max.max(p.x);
                fy_max = fy_max.max(p.y);
            }
            let margin = bbox_margin;

            let mut candidates: Vec<(String, f64)> = committed_routes
                .iter()
                .filter(|(name, _)| *name != failed_net)
                .filter_map(|(name, route)| {
                    let mut min_dist = f64::INFINITY;
                    for seg in &route.segments {
                        let sx_min = seg.a.0.min(seg.b.0);
                        let sy_min = seg.a.1.min(seg.b.1);
                        let sx_max = seg.a.0.max(seg.b.0);
                        let sy_max = seg.a.1.max(seg.b.1);
                        if sx_max >= fx_min - margin
                            && sx_min <= fx_max + margin
                            && sy_max >= fy_min - margin
                            && sy_min <= fy_max + margin
                        {
                            let mid_x = (seg.a.0 + seg.b.0) * 0.5;
                            let mid_y = (seg.a.1 + seg.b.1) * 0.5;
                            let cx = (fx_min + fx_max) * 0.5;
                            let cy = (fy_min + fy_max) * 0.5;
                            let d = ((mid_x - cx).powi(2) + (mid_y - cy).powi(2)).sqrt();
                            min_dist = min_dist.min(d);
                        }
                    }
                    if min_dist.is_finite() {
                        Some((name.clone(), min_dist))
                    } else {
                        None
                    }
                })
                .collect();
            candidates.sort_by(|a, b| {
                a.1.partial_cmp(&b.1)
                    .unwrap_or(std::cmp::Ordering::Equal)
                    .then_with(|| a.0.cmp(&b.0))
            });
            candidates.truncate(max_candidates);

            candidates = prioritize_ripup_candidates(
                failed_net,
                candidates,
                via_conflicts,
                blocker_oracle,
                committed_routes,
                max_candidates,
            );

            // Pre-compute JSON helpers for multi-blocker logging.
            let target_pins_json_multi: serde_json::Value = serde_json::Value::Array(
                pins.iter()
                    .map(|p| serde_json::json!([p.x, p.y, p.layer.unwrap_or(255)]))
                    .collect(),
            );

            let mut did_recover = false;
            let mut multi_blockers_tried: Vec<String> = Vec::new();
            let mut multi_blocker_pairs_tried: Vec<(String, String)> = Vec::new();

            const MAX_PAIR_OUTER: usize = 5;
            const MAX_PAIR_INNER: usize = 6;
            'pair_loop2: for i in 0..candidates.len().min(MAX_PAIR_OUTER) {
                for j in (i + 1)..candidates.len().min(MAX_PAIR_INNER) {
                    let blocker_a_name = candidates[i].0.clone();
                    let blocker_b_name = candidates[j].0.clone();
                    multi_blockers_tried.push(format!("{}+{}", blocker_a_name, blocker_b_name));
                    multi_blocker_pairs_tried
                        .push((blocker_a_name.clone(), blocker_b_name.clone()));

                    let data_a = match committed_routes.remove(&blocker_a_name) {
                        Some(d) => d,
                        None => continue,
                    };
                    let data_b = match committed_routes.remove(&blocker_b_name) {
                        Some(d) => d,
                        None => {
                            committed_routes.insert(blocker_a_name.clone(), data_a);
                            continue;
                        }
                    };

                    // Rebuild obstacles without both blockers
                    let mut obs = LayeredObstacles::new(initial_obstacles.to_vec());
                    for (cname, croute) in committed_routes.iter() {
                        let c_inflate = effective_trace_inflate(cname);
                        for seg in &croute.segments {
                            obs.push(Obstacle::from_segment(
                                seg.a.0,
                                seg.a.1,
                                seg.b.0,
                                seg.b.1,
                                c_inflate,
                                cname,
                                if (seg.layer as usize) < config.stackup.num_layers {
                                    seg.layer
                                } else {
                                    LAYER_ALL
                                },
                            ));
                        }
                    }
                    for (cname, croute) in committed_routes.iter() {
                        let segs = &croute.segments;
                        for k in 1..segs.len() {
                            if segs[k].layer != segs[k - 1].layer {
                                let vx = segs[k].a.0;
                                let vy = segs[k].a.1;
                                obs.push(Obstacle {
                                    x_min: vx - via_r,
                                    y_min: vy - via_r,
                                    x_max: vx + via_r,
                                    y_max: vy + via_r,
                                    net: cname.clone(),
                                    layer: LAYER_ALL,
                                });
                            }
                        }
                    }

                    // Try routing the failed net
                    let failed_tw = effective_trace_width(failed_net);
                    let failed_inflate = effective_trace_inflate(failed_net);
                    let effective_cost = if config.bga_pad_nets.contains(failed_net.as_str()) {
                        bga_cost_model
                    } else {
                        &config.cost_model
                    };
                    let committed_snapshot: Vec<Route3D> = committed_routes
                        .values()
                        .filter(|r| r.net_name != *failed_net)
                        .cloned()
                        .collect();
                    let via_keepout_r = config.via_diameter * 0.5 + config.clearance;

                    let mut failed_segments: Vec<Segment3D> = Vec::new();
                    let mut failed_via_results: Vec<ViaResult> = Vec::new();
                    let mut failed_obs_local: Vec<Obstacle> = Vec::new();
                    let mut all_pairs_ok = true;

                    for pair in pins.windows(2) {
                        let src = &pair[0];
                        let tgt = &pair[1];
                        let src_layer = src.layer.unwrap_or(255);
                        let tgt_layer = tgt.layer.unwrap_or(255);
                        let has_escape = escape_overrides.contains_key(failed_net)
                            && std::ptr::eq(pair.as_ptr(), pins.as_ptr());
                        let result = route_one_net_3d_with_locks(
                            failed_net,
                            (src.x, src.y, src_layer),
                            (tgt.x, tgt.y, tgt_layer),
                            &obs,
                            &config.stackup,
                            effective_cost,
                            failed_tw,
                            corner_inflate,
                            has_escape,
                            false,
                            None,
                            0.0,
                            &committed_snapshot,
                            via_keepout_r,
                        );
                        let result = match result {
                            Some(r) => Some(r),
                            None if has_escape => route_one_net_3d_with_locks(
                                failed_net,
                                (src.x, src.y, src_layer),
                                (tgt.x, tgt.y, tgt_layer),
                                &obs,
                                &config.stackup,
                                effective_cost,
                                failed_tw,
                                corner_inflate,
                                false,
                                false,
                                None,
                                0.0,
                                &committed_snapshot,
                                via_keepout_r,
                            ),
                            None => None,
                        };
                        match result {
                            Some((route3d, route_vias)) => {
                                for seg in &route3d.segments {
                                    failed_obs_local.push(Obstacle::from_segment(
                                        seg.a.0,
                                        seg.a.1,
                                        seg.b.0,
                                        seg.b.1,
                                        failed_inflate,
                                        failed_net,
                                        if (seg.layer as usize) < config.stackup.num_layers {
                                            seg.layer
                                        } else {
                                            LAYER_ALL
                                        },
                                    ));
                                }
                                for via in &route_vias {
                                    failed_obs_local.push(Obstacle {
                                        x_min: via.x - via_r,
                                        y_min: via.y - via_r,
                                        x_max: via.x + via_r,
                                        y_max: via.y + via_r,
                                        net: failed_net.to_string(),
                                        layer: LAYER_ALL,
                                    });
                                    let from_name = layer_name(via.from_layer);
                                    let to_name = layer_name(via.to_layer);
                                    let (l1, l2) = if via.from_layer <= via.to_layer {
                                        (from_name, to_name)
                                    } else {
                                        (to_name, from_name)
                                    };
                                    failed_via_results.push(ViaResult {
                                        net_name: failed_net.clone(),
                                        x: via.x,
                                        y: via.y,
                                        diameter: config.via_diameter,
                                        drill: config.via_drill,
                                        layers: (l1, l2),
                                    });
                                }
                                failed_segments.extend(route3d.segments);
                            }
                            None => {
                                all_pairs_ok = false;
                                break;
                            }
                        }
                    }

                    if !all_pairs_ok || failed_segments.is_empty() {
                        committed_routes.insert(blocker_a_name.clone(), data_a);
                        committed_routes.insert(blocker_b_name.clone(), data_b);
                        write_ripup_log!(
                            log_file,
                            serde_json::json!({
                                "iter": iter,
                                "target_net": failed_net,
                                "target_pins": target_pins_json_multi,
                                "phase": "multi",
                                "blockers_tried": [format!("{}+{}", blocker_a_name, blocker_b_name)],
                                "outcome": "target_reroute_failed",
                                "winning_blockers": null,
                                "target_route_len_mm": null,
                                "failed_count_before": still_failed.len(),
                                "failed_count_after": null,
                                "timestamp_ms": phase_start.elapsed().as_millis() as u64,
                            })
                        );
                        continue;
                    }

                    // Add failed net's obstacles, try re-routing both victims
                    for o in &failed_obs_local {
                        obs.push(o.clone());
                    }

                    // Route victim helper
                    let route_victim_multi =
                        |victim_name: &str,
                         obs: &LayeredObstacles|
                         -> Option<(Vec<Segment3D>, Vec<ViaResult>)> {
                            let victim_pins_orig = pin_lookup.get(victim_name)?;
                            let victim_pins_owned: Vec<Point>;
                            let victim_pins: &[Point] = if let Some(&EscapeOverride {
                                x: ex,
                                y: ey,
                                inner_layer: il,
                                stacked_to_layer: _,
                            }) = escape_overrides.get(victim_name)
                            {
                                let mut v = (*victim_pins_orig).clone();
                                if !v.is_empty() {
                                    v[0] = Point::with_layer(ex, ey, il);
                                }
                                victim_pins_owned = v;
                                &victim_pins_owned
                            } else {
                                victim_pins_orig
                            };
                            let vtw = effective_trace_width(victim_name);
                            let vcost = if config.bga_pad_nets.contains(victim_name) {
                                bga_cost_model
                            } else {
                                &config.cost_model
                            };
                            let vsnap: Vec<Route3D> = committed_routes
                                .values()
                                .filter(|r| r.net_name != victim_name)
                                .cloned()
                                .collect();
                            let mut segs: Vec<Segment3D> = Vec::new();
                            let mut via_results: Vec<ViaResult> = Vec::new();
                            for pair in victim_pins.windows(2) {
                                let src = &pair[0];
                                let tgt = &pair[1];
                                let sl = src.layer.unwrap_or(255);
                                let tl = tgt.layer.unwrap_or(255);
                                let he = escape_overrides.contains_key(victim_name)
                                    && std::ptr::eq(pair.as_ptr(), victim_pins.as_ptr());
                                let result = route_one_net_3d_with_locks(
                                    victim_name,
                                    (src.x, src.y, sl),
                                    (tgt.x, tgt.y, tl),
                                    obs,
                                    &config.stackup,
                                    vcost,
                                    vtw,
                                    corner_inflate,
                                    he,
                                    false,
                                    None,
                                    0.0,
                                    &vsnap,
                                    via_keepout_r,
                                );
                                let result = match result {
                                    Some(r) => Some(r),
                                    None if he => route_one_net_3d_with_locks(
                                        victim_name,
                                        (src.x, src.y, sl),
                                        (tgt.x, tgt.y, tl),
                                        obs,
                                        &config.stackup,
                                        vcost,
                                        vtw,
                                        corner_inflate,
                                        false,
                                        false,
                                        None,
                                        0.0,
                                        &vsnap,
                                        via_keepout_r,
                                    ),
                                    None => None,
                                };
                                match result {
                                    Some((r3d, rvias)) => {
                                        for via in &rvias {
                                            let from_name = layer_name(via.from_layer);
                                            let to_name = layer_name(via.to_layer);
                                            let (l1, l2) = if via.from_layer <= via.to_layer {
                                                (from_name, to_name)
                                            } else {
                                                (to_name, from_name)
                                            };
                                            via_results.push(ViaResult {
                                                net_name: victim_name.to_string(),
                                                x: via.x,
                                                y: via.y,
                                                diameter: config.via_diameter,
                                                drill: config.via_drill,
                                                layers: (l1, l2),
                                            });
                                        }
                                        segs.extend(r3d.segments);
                                    }
                                    None => return None,
                                }
                            }
                            if segs.is_empty() {
                                return None;
                            }
                            Some((segs, via_results))
                        };

                    let victim_a_result = route_victim_multi(&blocker_a_name, &obs);
                    if let Some((va_segs, va_vias)) = victim_a_result {
                        let va_inflate = effective_trace_inflate(&blocker_a_name);
                        for seg in &va_segs {
                            obs.push(Obstacle::from_segment(
                                seg.a.0,
                                seg.a.1,
                                seg.b.0,
                                seg.b.1,
                                va_inflate,
                                &blocker_a_name,
                                if (seg.layer as usize) < config.stackup.num_layers {
                                    seg.layer
                                } else {
                                    LAYER_ALL
                                },
                            ));
                        }
                        let victim_b_result = route_victim_multi(&blocker_b_name, &obs);
                        if let Some((vb_segs, vb_vias)) = victim_b_result {
                            let va_tw = effective_trace_width(&blocker_a_name);
                            let vb_tw = effective_trace_width(&blocker_b_name);
                            let route_len_mm_multi = seg_len_mm(&failed_segments);
                            committed_routes.insert(
                                failed_net.clone(),
                                Route3D {
                                    net_name: failed_net.clone(),
                                    segments: failed_segments,
                                    width: failed_tw,
                                },
                            );
                            committed_routes.insert(
                                blocker_a_name.clone(),
                                Route3D {
                                    net_name: blocker_a_name.clone(),
                                    segments: va_segs,
                                    width: va_tw,
                                },
                            );
                            committed_routes.insert(
                                blocker_b_name.clone(),
                                Route3D {
                                    net_name: blocker_b_name.clone(),
                                    segments: vb_segs,
                                    width: vb_tw,
                                },
                            );
                            touched_nets.insert(failed_net.clone());
                            touched_nets.insert(blocker_a_name.clone());
                            touched_nets.insert(blocker_b_name.clone());
                            new_vias.extend(failed_via_results);
                            new_vias.extend(va_vias);
                            new_vias.extend(vb_vias);
                            recovered += 1;
                            did_recover = true;
                            event_records.push(RoutingEventRecord {
                                net_name: failed_net.clone(),
                                kind: RoutingEventKind::RecoveredByRipup,
                                stage: format!("ripup.iter.{:02}", ripup_iter),
                                detail: format!(
                                    "ripped {} + {} (multi-blocker)",
                                    blocker_a_name, blocker_b_name
                                ),
                                location: None,
                                blockers: vec![blocker_a_name.clone(), blocker_b_name.clone()],
                            });
                            eprintln!(
                                "    ripup: {} recovered by ripping {} + {} (multi-blocker)",
                                failed_net, blocker_a_name, blocker_b_name
                            );
                            write_ripup_log!(
                                log_file,
                                serde_json::json!({
                                    "iter": iter,
                                    "target_net": failed_net,
                                    "target_pins": target_pins_json_multi,
                                    "phase": "multi",
                                    "blockers_tried": multi_blockers_tried,
                                    "outcome": "recovered",
                                    "winning_blockers": [blocker_a_name, blocker_b_name],
                                    "target_route_len_mm": route_len_mm_multi,
                                    "failed_count_before": still_failed.len(),
                                    "failed_count_after": still_failed.len() - recovered,
                                    "timestamp_ms": phase_start.elapsed().as_millis() as u64,
                                })
                            );
                            break 'pair_loop2;
                        } else {
                            // victim_b failed — blocker_reroute_failed
                            write_ripup_log!(
                                log_file,
                                serde_json::json!({
                                    "iter": iter,
                                    "target_net": failed_net,
                                    "target_pins": target_pins_json_multi,
                                    "phase": "multi",
                                    "blockers_tried": [format!("{}+{}", blocker_a_name, blocker_b_name)],
                                    "outcome": "blocker_reroute_failed",
                                    "winning_blockers": null,
                                    "target_route_len_mm": null,
                                    "failed_count_before": still_failed.len(),
                                    "failed_count_after": null,
                                    "timestamp_ms": phase_start.elapsed().as_millis() as u64,
                                })
                            );
                        }
                    } else {
                        // victim_a failed — blocker_reroute_failed
                        write_ripup_log!(
                            log_file,
                            serde_json::json!({
                                "iter": iter,
                                "target_net": failed_net,
                                "target_pins": target_pins_json_multi,
                                "phase": "multi",
                                "blockers_tried": [format!("{}+{}", blocker_a_name, blocker_b_name)],
                                "outcome": "blocker_reroute_failed",
                                "winning_blockers": null,
                                "target_route_len_mm": null,
                                "failed_count_before": still_failed.len(),
                                "failed_count_after": null,
                                "timestamp_ms": phase_start.elapsed().as_millis() as u64,
                            })
                        );
                    }
                    // Revert
                    committed_routes.insert(blocker_a_name.clone(), data_a);
                    committed_routes.insert(blocker_b_name.clone(), data_b);
                }
            }

            if !did_recover {
                let outcome = if candidates.is_empty() {
                    "no_blocker_found"
                } else {
                    "exhausted"
                };
                write_ripup_log!(
                    log_file,
                    serde_json::json!({
                        "iter": iter,
                        "target_net": failed_net,
                        "target_pins": target_pins_json_multi,
                        "phase": "multi",
                        "blockers_tried": multi_blockers_tried,
                        "outcome": outcome,
                        "winning_blockers": null,
                        "target_route_len_mm": null,
                        "failed_count_before": still_failed.len(),
                        "failed_count_after": null,
                        "timestamp_ms": phase_start.elapsed().as_millis() as u64,
                    })
                );
                event_records.push(RoutingEventRecord {
                    net_name: failed_net.clone(),
                    kind: RoutingEventKind::RipupExhausted,
                    stage: format!("ripup.iter.{:02}", ripup_iter),
                    detail: format!("single+multi blocker search {}", outcome),
                    location: pins
                        .first()
                        .map(|point| (point.x, point.y, point.layer.unwrap_or(255))),
                    blockers: flatten_multi_blocker_pairs(&multi_blocker_pairs_tried),
                });
                multi_still_failed.push(failed_net.clone());
            }
        }
        still_failed = multi_still_failed;
    }

    RipupResult {
        still_failed,
        recovered,
        touched_nets,
        new_vias,
        event_records,
    }
}

pub(crate) fn seed_via_conflicts_from_escape_hints(
    config: &RoutingConfig,
) -> std::collections::HashMap<String, Vec<String>> {
    let mut counts: std::collections::HashMap<String, std::collections::HashMap<String, usize>> =
        std::collections::HashMap::new();
    for hint in &config.escape_site_avoid_hints {
        let entry = counts.entry(hint.net_name.clone()).or_default();
        for blocker in &hint.blockers {
            if blocker == &hint.net_name {
                continue;
            }
            *entry.entry(blocker.clone()).or_insert(0) += 1;
        }
    }

    let mut seeded = std::collections::HashMap::new();
    for (net_name, blockers) in counts {
        let mut ranked: Vec<(String, usize)> = blockers.into_iter().collect();
        ranked.sort_by(|a, b| b.1.cmp(&a.1).then_with(|| a.0.cmp(&b.0)));
        let names: Vec<String> = ranked.into_iter().map(|(name, _)| name).collect();
        if !names.is_empty() {
            seeded.insert(net_name, names);
        }
    }
    seeded
}

pub(crate) fn flatten_multi_blocker_pairs(pairs: &[(String, String)]) -> Vec<String> {
    pairs
        .iter()
        .flat_map(|(a, b)| [a.clone(), b.clone()])
        .collect()
}

pub(crate) fn prioritize_ripup_candidates(
    failed_net: &str,
    candidates: Vec<(String, f64)>,
    via_conflicts: &std::collections::HashMap<String, Vec<String>>,
    blocker_oracle: &crate::blocker_oracle::BlockerOracle,
    committed_routes: &std::collections::HashMap<String, Route3D>,
    max_candidates: usize,
) -> Vec<(String, f64)> {
    let mut candidate_map: std::collections::HashMap<String, f64> = candidates
        .iter()
        .map(|(name, distance)| (name.clone(), *distance))
        .collect();
    let mut seen = std::collections::HashSet::new();
    let mut prioritized = Vec::new();

    let mut priority_names = Vec::<String>::new();
    if let Some(via_priority_names) = via_conflicts.get(failed_net) {
        priority_names.extend(via_priority_names.iter().cloned());
    }
    priority_names.extend(blocker_oracle.blocker_closure(failed_net, max_candidates));
    if priority_names.is_empty() {
        let mut out = candidates;
        out.truncate(max_candidates);
        return out;
    }

    for name in &priority_names {
        if name == failed_net {
            continue;
        }
        if !committed_routes.contains_key(name) {
            continue;
        }
        if !seen.insert(name.clone()) {
            continue;
        }
        let distance = candidate_map.remove(name).unwrap_or(-1.0);
        prioritized.push((name.clone(), distance));
    }

    for (name, distance) in candidates {
        if seen.insert(name.clone()) {
            prioritized.push((name, distance));
        }
    }

    prioritized.truncate(max_candidates);
    prioritized
}
