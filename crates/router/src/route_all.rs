use crate::astar_3d::{EdgeQuery, LegalityPredicate, ReferenceBias};
use crate::coarse_routing::*;
use crate::geometry::{CostModel, Point};
use crate::mst::rectilinear_mst_edges;
use crate::offset_twin::offset_twin;
use crate::ripup::*;
use crate::route_one_net::*;
use crate::router::add_missing_layer_transition_vias;
use crate::routing_types::*;

/// Route a single net using the new 3D product-graph A*.
///
/// Input: pad-level positions (cx, cy, layer) for source and target.
/// Layer values are router signal-layer indices; 255 means PTH/all.
/// PTH pads (layer 255) are treated as starting on F.Cu by default; future task can
/// generalize this to allow A* to choose the entry layer.
///
/// Output: Some((Route3D, Vec<Via>)) on success, None on no path found.
///
/// Coexists with `route_all_nets_with_debug` — production callers still use that.
/// Phase 6 will switch them over.

/// One half of a coupled diff-pair commit, pre-converted to the per-net
/// accumulator types used by the main routing loop. Built by the P-side
/// coupled commit path and drained when the partner N-net's iteration
/// arrives.
#[derive(Debug, Clone)]
struct PreroutedNetCommit {
    routes: Vec<RouteResult>,
    vias: Vec<ViaResult>,
    obstacles: Vec<crate::obstacles::Obstacle>,
    route3d_segments: Vec<Segment3D>,
    route3d_width: f64,
}

/// Lower is better. Connectivity dominates all geometric cleanup proxies:
/// downstream repair can often remove a short, but it cannot recover from
/// selecting a pass that drops ten extra BGA nets.
pub(crate) fn route_pass_selection_score(failed_count: usize, drc_conflicts: usize) -> usize {
    failed_count * 10_000 + drc_conflicts
}

/// 3D product-graph router over all nets with optional debug output.
///
/// Uses `route_one_net_3d` to route each net pair independently through the
/// product-graph A*, then converts `Route3D` / `Via` back to legacy
/// `RouteResult` / `ViaResult` for compatibility with the rest of the
/// pipeline (DRC, power vias, debug viz, Python consumers).
///
/// Multi-pin nets are routed by chaining consecutive pairs (p0→p1, p1→p2,
/// …). This is a daisy-chain topology; Steiner-tree optimisation is a
/// follow-up (Phase 8).
///
/// Each successful route's segments and vias are injected into the obstacle
/// set so subsequent nets see them, matching the semantics of the old
/// sequential negotiator.
pub fn route_all_nets_3d(
    net_pins: &[(String, Vec<Point>)],
    initial_obstacles: &[crate::obstacles::Obstacle],
    config: &RoutingConfig,
    _debug_dir: Option<&std::path::Path>,
) -> RoutingResult {
    route_all_nets_3d_with_overrides(
        net_pins,
        initial_obstacles,
        config,
        _debug_dir,
        &Default::default(),
    )
}

/// Variant of `route_all_nets_3d` that accepts per-net endpoint overrides,
/// used by the BGA fanout pre-pass to replace BGA pad endpoints with
/// their (escape_x, escape_y, inner_layer) drop points.
pub fn route_all_nets_3d_with_overrides(
    net_pins: &[(String, Vec<Point>)],
    initial_obstacles: &[crate::obstacles::Obstacle],
    config: &RoutingConfig,
    _debug_dir: Option<&std::path::Path>,
    escape_overrides: &std::collections::HashMap<String, EscapeOverride>,
) -> RoutingResult {
    route_all_nets_3d_with_overrides_and_suppression(
        net_pins,
        initial_obstacles,
        config,
        _debug_dir,
        escape_overrides,
        None,
    )
}

/// Full entry point that also reports which escape-override nets failed to
/// route on the locked inner layer and fell back to allowing the phantom via
/// at the escape node. Those nets' fanout microvias end up with a dangling
/// inner-layer side and must be stripped from the caller's fanout artefacts.
pub fn route_all_nets_3d_with_overrides_and_suppression(
    net_pins: &[(String, Vec<Point>)],
    initial_obstacles: &[crate::obstacles::Obstacle],
    config: &RoutingConfig,
    debug_dir: Option<&std::path::Path>,
    escape_overrides: &std::collections::HashMap<String, EscapeOverride>,
    suppressed_fanout: Option<&mut std::collections::HashSet<String>>,
) -> RoutingResult {
    use crate::obstacles::{LayeredObstacles, Obstacle};

    // Snapshot of initial obstacles used to rebuild per pass.
    let initial_obstacles_vec: Vec<Obstacle> = initial_obstacles.to_vec();

    // EXPERIMENT REVERTED (2nd attempt): tried adding a hard inner-layer
    // corridor reservation for filter-island nets again now that the
    // retry budget prevents the timeout pathology. Result: 0/12/6
    // unchanged because only ONE net on this board matches the
    // is_filter_island_topology criteria (≤3 pins, ≤3mm span), and that
    // one net wasn't failing to begin with.
    //
    // Critical finding: the nets I'd been calling "filter islands" on
    // this board (AVDD12_FILT, AVDD33_FILT, PCKIN_FILT, REXT_PIN) are
    // actually MULTI-PIN POWER RAILS with cross-board span:
    //   AVDD12_FILT  5 pins, 21.5 mm span
    //   AVDD33_FILT  5 pins, 20.6 mm span
    //   PCKIN_FILT   2 pins, 11.0 mm span
    //   REXT_PIN     2 pins, 10.0 mm span
    //
    // The "FILT" suffix means filtered supply (post-inductor), but the
    // chip has multiple AVDD pins all sharing one filtered rail — so
    // the net is a Steiner-tree problem across the BGA, not a 2-3mm
    // discrete-to-IC island. Real fix is the multi-drop Steiner
    // builder (SOTA gap #6).

    #[allow(unused_assignments)]
    let mut obstacles = LayeredObstacles::new(initial_obstacles_vec.clone());
    let mut routes: Vec<RouteResult> = Vec::new();
    let mut vias: Vec<ViaResult> = Vec::new();
    let mut failed: Vec<String> = Vec::new();
    let mut event_records: Vec<RoutingEventRecord> = Vec::new();

    let layer_name = |idx: u8| -> String {
        // Resolve from the stackup. If the caller never populated
        // `stackup.layer_names` (legacy unit tests, mostly), emit a
        // generic "Layer{idx}" name — no hardcoded "F.Cu"/"In1.Cu" etc.
        if (idx as usize) < config.stackup.layer_names.len() {
            return config.stackup.layer_names[idx as usize].clone();
        }
        format!("Layer{}", idx)
    };

    let pad_layer = |p: &Point| -> u8 {
        // Obstacles-module convention: 255 = PTH / any layer.
        p.layer.unwrap_or(255)
    };

    // Reverse of `layer_name`: map a layer string back to its stackup index.
    // Used by the DRC-proxy conflict scorer to interpret ViaResult.layers.
    let layer_index_of = |name: &str| -> u8 {
        if let Some((idx, _)) = config
            .stackup
            .layer_names
            .iter()
            .enumerate()
            .find(|(_, n)| n.as_str() == name)
        {
            return idx as u8;
        }
        // Unknown layer — treat as the top signal layer so it's
        // conservatively counted against everything that touches the top.
        0
    };

    let corner_inflate = 0.05_f64;
    let trace_half_w = config.trace_width / 2.0;
    let _trace_inflate = trace_half_w + config.clearance;
    let via_r = config.via_diameter / 2.0 + config.clearance;
    // Per-net effective trace width selector. Power rails (+5V, +1V2, etc.)
    // use the wider `power_trace_width` for current capacity. All other
    // nets use the default signal width.
    let effective_trace_width = |net_name: &str| -> f64 {
        if is_power_net(net_name) {
            config.power_trace_width
        } else {
            config.trace_width
        }
    };
    let effective_trace_inflate =
        |net_name: &str| -> f64 { effective_trace_width(net_name) / 2.0 + config.clearance };

    // Phase 8: diff pair lookup. Map "N net name" → ("P net name", gap_mm).
    // Used to (a) force the sort order so P routes first, and (b) trigger the
    // offset-twin shortcut when routing an N net whose P has already landed.
    let mut diff_pair_gap: std::collections::HashMap<String, (String, f64)> =
        std::collections::HashMap::new();
    for (p, n, gap) in &config.diff_pairs {
        diff_pair_gap.insert(n.clone(), (p.clone(), *gap));
    }
    let diff_pair_p_nets: std::collections::HashSet<String> = config
        .diff_pairs
        .iter()
        .map(|(p, _, _)| p.clone())
        .collect();

    // Phase 7.2: route BGA-source nets first so they claim escape lanes before
    // non-BGA nets arrive. Stable sort keeps relative order within each group.
    //
    // NOTE: Two priority attempts have been tried and reverted:
    // (1) Filter-island first (≤3 pins, ≤3mm pin span): hurt BGA escapes.
    // (2) Long-traversal first within BGA group (2 pins, >25mm span): fixed
    //     HDD_LED_N/RST_BTN_L/CSI_D0N/D1N/I2C_SCL but broke their partners
    //     (HDD_LED_P, HMID2N, I2C_SDA, +2V5, AVDD12_FILT) by net 1.
    // Reordering trades one set of failures for another on this dense
    // board. Real fix needs per-net layer/corridor assignment from a
    // constraint database (SOTA gap "Constraint System").
    let mut ordered_pins: Vec<(String, Vec<Point>)> = net_pins.to_vec();
    ordered_pins.sort_by(|(name_a, _), (name_b, _)| {
        let a_is_bga = config.bga_pad_nets.contains(name_a);
        let b_is_bga = config.bga_pad_nets.contains(name_b);
        b_is_bga.cmp(&a_is_bga)
    });

    // Phase 8 fix: ensure each P in a diff pair comes before its N partner.
    // This is a LOCALIZED swap — only N nets that are currently ahead of
    // their P partner get moved. Non-diff-pair nets keep their BGA-first
    // position untouched, avoiding the global-reorder regression from
    // Phase 8's initial landing.
    let n_to_p: std::collections::HashMap<String, String> = config
        .diff_pairs
        .iter()
        .map(|(p, n, _)| (n.clone(), p.clone()))
        .collect();
    // Mirror map: P → (N, gap). Used by the coupled diff-pair routing path
    // to discover the partner without scanning config.diff_pairs each time.
    let p_to_n: std::collections::HashMap<String, (String, f64)> = config
        .diff_pairs
        .iter()
        .map(|(p, n, gap)| (p.clone(), (n.clone(), *gap)))
        .collect();
    // Coupled diff-pair routing default OFF. The P-leader-with-twin-legality
    // path passes its synthetic tests but, in real BGA-escape pair routing
    // on the kehVM, the legality predicate over-constrains P (twin offset
    // assumption fails near pad endpoints) and the resulting P paths cause
    // more failures elsewhere than they solve. Tracked as Option B
    // (centerline A*) follow-up. Enable with ROUTER_COUPLED_DIFF_PAIR=1
    // to experiment.
    let coupled_diff_pair_enabled = std::env::var("ROUTER_COUPLED_DIFF_PAIR")
        .map(|v| v == "1")
        .unwrap_or(false);
    // Diff-pair coupling/strength sourced from RoutingConstraints
    // (env-overridable via DIFF_PAIR_COUPLING / DIFF_PAIR_COUPLING_STRENGTH
    // through apply_env_overrides).
    let diff_pair_coupling_enabled = config.constraints.diff_pair.coupling_enabled;
    let diff_pair_coupling_strength: f64 = config.constraints.diff_pair.coupling_strength;
    let hardening_guide_strength: f64 = std::env::var("ROUTER_HARDENING_GUIDE_STRENGTH")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(0.45);
    let enforce_diff_pair_order = |ordered: &mut Vec<(String, Vec<Point>)>| {
        let mut i = 0;
        while i < ordered.len() {
            let n_name = ordered[i].0.clone();
            if let Some(p_name) = n_to_p.get(&n_name) {
                if let Some(p_idx) = ordered.iter().position(|(name, _)| name == p_name) {
                    if p_idx > i {
                        // N is before P — move N to just after P. After
                        // removing index `i`, the P net sits at index
                        // `p_idx - 1`, so inserting at `p_idx` places N
                        // immediately after P.
                        let n_entry = ordered.remove(i);
                        ordered.insert(p_idx, n_entry);
                        continue;
                    }
                }
            }
            i += 1;
        }
    };
    enforce_diff_pair_order(&mut ordered_pins);

    // Track Route3D + emitted ViaResults per successfully routed P net so the
    // N-partner iteration can call offset_twin against the full P geometry
    // (segments AND vias). Multi-pin P nets concatenate segments across all
    // pin pairs; vias are accumulated per net.
    let mut routed_p_nets: std::collections::HashMap<String, (Route3D, Vec<ViaResult>)> =
        std::collections::HashMap::new();
    // Pre-routed N-side artefacts staged by `route_coupled_pair_3d` while
    // processing the P-side iteration. When the N net's iteration arrives,
    // its entry is drained and committed in place of the standard A* +
    // offset_twin path.
    let mut coupled_pair_pending: std::collections::HashMap<String, PreroutedNetCommit> =
        std::collections::HashMap::new();
    let mut diff_pair_twin_count: usize = 0;
    let mut diff_pair_fallback_count: usize = 0;
    let mut diff_pair_coupling_count: usize = 0;
    let mut diff_pair_coupled_count: usize = 0;
    if diff_pair_coupling_enabled && !config.diff_pairs.is_empty() {
        eprintln!(
            "  Diff pair coupling bias enabled (strength {:.2})",
            diff_pair_coupling_strength
        );
    }

    // Precompute a BGA-discounted copy of the cost model so route_one_net_3d
    // sees cheaper vias when routing a BGA-source net.
    let bga_cost_model: CostModel = {
        let mut m = config.cost_model.clone();
        let d = m.bga_via_discount;
        for row in m.via_cost.iter_mut() {
            for cell in row.iter_mut() {
                if cell.is_finite() {
                    *cell *= d;
                }
            }
        }
        m
    };

    // Precompute a diff-pair-aware cost model that DISCOUNTS the inner
    // signal layer for diff-pair nets. Topology-driven default: on boards
    // with three or more signal layers, controlled-impedance diff-pair
    // lanes prefer their long-traversal segments on the inner channel
    // (e.g., kehVM's In1.Cu), freeing B.Cu for cross-board single-ended
    // control nets that would otherwise lose the corridor battle.
    //
    // Discounting (vs. penalising F.Cu, which we tried and reverted)
    // doesn't disturb the BGA fanout pattern: A* still picks the cheap
    // microvia from the BGA pad to the inner layer; what changes is
    // whether the long traversal segment then escapes to B.Cu or stays
    // on the inner layer.
    let diff_pair_cost_model: CostModel = {
        let mut m = config.cost_model.clone();
        let layer_name = &config.constraints.layer_assignment.diff_pair_inner_layer;
        let discount = config.constraints.layer_assignment.diff_pair_inner_discount;
        if config.constraints.layer_assignment.auto_assign
            && discount > 0.0
            && (discount - 1.0).abs() > 1e-9
            && !layer_name.is_empty()
        {
            if let Some(idx) = config.signal_layers.iter().position(|n| n == layer_name) {
                if let Some(cell) = m.layer_trace_cost.get_mut(idx) {
                    *cell *= discount;
                }
            }
        }
        m
    };

    // Helper: convert a Route3D into RouteResult polylines (one per
    // same-layer run). Extracted so the offset-twin path can reuse it.
    fn route3d_to_results(
        route3d: &Route3D,
        net_name: &str,
        layer_name: &dyn Fn(u8) -> String,
    ) -> Vec<RouteResult> {
        let mut out: Vec<RouteResult> = Vec::new();
        let mut current_layer: Option<u8> = None;
        let mut current_points: Vec<(f64, f64)> = Vec::new();
        for seg in &route3d.segments {
            if Some(seg.layer) != current_layer {
                if current_points.len() >= 2 {
                    let finished_layer = current_layer.unwrap_or(0);
                    out.push(RouteResult {
                        net_name: net_name.to_string(),
                        points: std::mem::take(&mut current_points),
                        layer: layer_name(finished_layer),
                        width: route3d.width,
                    });
                }
                current_layer = Some(seg.layer);
                current_points.clear();
                current_points.push(seg.a);
                current_points.push(seg.b);
            } else {
                let last = current_points.last().copied();
                if last.map_or(true, |p| {
                    (p.0 - seg.a.0).abs() > 1e-9 || (p.1 - seg.a.1).abs() > 1e-9
                }) {
                    current_points.push(seg.a);
                }
                current_points.push(seg.b);
            }
        }
        if current_points.len() >= 2 {
            let finished_layer = current_layer.unwrap_or(0);
            out.push(RouteResult {
                net_name: net_name.to_string(),
                points: current_points,
                layer: layer_name(finished_layer),
                width: route3d.width,
            });
        }
        out
    }

    // Fix 4: Accumulate via-collision blocker candidates across the entire
    // routing session. Maps failed_net → [nets whose tracks/pads caused
    // via-on-track or via-on-pad collisions]. Passed to `targeted_ripup_phase`
    // so it tries these nets as blocker candidates FIRST — they're the
    // empirically observed blockers, not just bbox-proximity heuristics.
    let mut via_conflicts = seed_via_conflicts_from_escape_hints(config);
    if !via_conflicts.is_empty() {
        let seeded_blockers: usize = via_conflicts.values().map(|names| names.len()).sum();
        eprintln!(
            "  escape-site blocker seeds: {} nets, {} blockers",
            via_conflicts.len(),
            seeded_blockers,
        );
    }

    // These are populated by the best ordering attempt and used after the loop.
    #[allow(unused_assignments)]
    let mut best_committed_routes: std::collections::HashMap<String, Route3D> =
        std::collections::HashMap::new();
    #[allow(unused_assignments)]
    let mut pass_local_suppressed: std::collections::HashSet<String> =
        std::collections::HashSet::new();
    #[allow(unused_assignments, unused_mut)]
    let mut last_pass_index: usize = 0;

    // Shuffled net ordering: try multiple deterministic orderings and keep
    // the best result. Attempt 0 uses the existing BGA-first ordering;
    // subsequent attempts shuffle the non-escape-overridden nets.
    const ORDERING_ATTEMPTS: usize = 3;
    let mut best_overall_routes: Vec<RouteResult> = Vec::new();
    let mut best_overall_vias: Vec<ViaResult> = Vec::new();
    let mut best_overall_failed: Vec<String> = Vec::new();
    let mut best_overall_score: usize = usize::MAX;
    let mut best_overall_committed: std::collections::HashMap<String, Route3D> =
        std::collections::HashMap::new();
    let mut best_overall_suppressed: std::collections::HashSet<String> =
        std::collections::HashSet::new();

    // Count BGA nets at the front — these stay fixed in priority order.
    let escape_count = ordered_pins
        .iter()
        .take_while(|(name, _)| config.bga_pad_nets.contains(name))
        .count();
    let base_ordered_pins = ordered_pins.clone();
    let guide_base_obstacles = LayeredObstacles::new(initial_obstacles_vec.clone());
    let staged_guides_enabled = std::env::var("ROUTER_COARSE_PATCH")
        .map(|value| value != "0")
        .unwrap_or(true);
    let guide_first_enabled = std::env::var("ROUTER_GUIDE_FIRST")
        .map(|value| value != "0")
        .unwrap_or(true);
    let mut branch_guide_cache: std::collections::HashMap<BranchGuideKey, Vec<BranchGuide>> =
        std::collections::HashMap::new();
    let global_reservation_history: std::collections::HashMap<crate::congestion::CellKey, f64> =
        if staged_guides_enabled && global_capacity_reservation_enabled() {
            let reservation = build_global_guide_reservations(
                &base_ordered_pins,
                &guide_base_obstacles,
                &config.stackup,
                config,
                escape_overrides,
            );
            eprintln!(
                "  Global capacity: seeded {} branch plan(s), {} samples, {} history cells",
                reservation.branch_count,
                reservation.reserved_samples,
                reservation.history.len()
            );
            for (key, guides) in reservation.guides {
                branch_guide_cache.insert(key, guides);
            }
            reservation.history
        } else {
            std::collections::HashMap::new()
        };
    let mut generic_guide_attempts: usize = 0;
    let mut generic_guide_successes: usize = 0;
    let mut guide_first_attempts: usize = 0;
    let mut guide_first_successes: usize = 0;
    let mut guide_records: Vec<serde_json::Value> = Vec::new();
    // RescueBudget: accumulates across all ordering attempts.
    let mut all_rescue_budget_hits: Vec<String> = Vec::new();

    for ordering_attempt in 0..ORDERING_ATTEMPTS {
        // Restore ordering for each attempt
        ordered_pins = base_ordered_pins.clone();
        if ordering_attempt > 0 {
            // Fisher-Yates shuffle with deterministic seed (only non-escape nets)
            let shuffleable = &mut ordered_pins[escape_count..];
            let n = shuffleable.len();
            if n > 1 {
                let mut seed: u64 = 0xDEAD_BEEF_u64.wrapping_add(ordering_attempt as u64 * 7919);
                for i in (1..n).rev() {
                    seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
                    let j = (seed >> 33) as usize % (i + 1);
                    shuffleable.swap(i, j);
                }
            }
            if diff_pair_coupling_enabled {
                enforce_diff_pair_order(&mut ordered_pins);
            }
        }

        // RescueBudget: per-net via-collision-retry counter that resets with
        // each ordering attempt. Prevents a stuck net from consuming unlimited
        // rescue iterations across all pathfinder passes. When a net exceeds
        // max_per_net, it is added to rescue_budget_hits and the retry loop
        // breaks early (the net stays in `failed`).
        let mut rescue_retries_per_net: std::collections::HashMap<String, usize> =
            std::collections::HashMap::new();
        let mut ordering_rescue_budget_hits: Vec<String> = Vec::new();
        let mut ordering_total_rescue_iters: usize = 0;
        // Set to true when max_total fires; checked at end of each per-net
        // iteration to break the outer net loop and prevent subsequent nets
        // from burning wasted rescue cycles.
        let mut total_budget_exhausted: bool = false;

        // Pathfinder-style negotiated congestion loop. Each pass rips up all
        // routes (by rebuilding `obstacles` from the snapshot) and re-routes every
        // net with the congestion-aware soft penalty. History accumulates on
        // over-used cells; `p_fac` grows each pass to push convergence.
        //
        // We track the single BEST pass (lowest `failed + overuse`) and restore
        // its state at the end, since later passes' high congestion penalty can
        // actually break previously-routing nets.
        let mut congestion = crate::congestion::Congestion::new();
        let cell_size = congestion.cell_size; // typically 0.2
        let mut seeded = std::collections::HashMap::new();
        // Seed Pathfinder history from L-shape global router demand (when
        // provided by the caller). Each L-shape cell is 1mm; congestion
        // cells are 0.2mm — broadcast each L-shape demand value across
        // 5×5 = 25 congestion cells AND across all signal layers (the
        // L-shape estimate is layer-agnostic). The history bias makes
        // pass 0 already prefer corridors that L-shape predicts as
        // less-contested, instead of learning from scratch.
        if let Some(ref l_shape) = config.initial_l_shape_demand {
            let l_bin_size = 1.0; // L-shape uses 1mm bins
            let scale = l_bin_size / cell_size; // 5
                                                // Strength multiplier: L-shape demand is a relative signal;
                                                // scaling it amplifies A*'s avoidance of predicted hotspots.
                                                // Default 1.0 (no scaling). Empirical: LSHAPE_STRENGTH=2.0 gave
                                                // marginal best-case improvement (52→49) but introduced
                                                // catastrophic outliers in 1/3 runs. 1.0 is the reliable sweet
                                                // spot. Advanced users can override via LSHAPE_STRENGTH=N.
            let strength: f64 = std::env::var("LSHAPE_STRENGTH")
                .ok()
                .and_then(|s| s.parse().ok())
                .unwrap_or(1.0);
            for &((lx, ly), demand) in l_shape {
                // Distribute demand across the 25 fine cells, scaled by strength
                let per_cell = strength * demand / (scale * scale);
                for dy in 0..scale as i16 {
                    for dx in 0..scale as i16 {
                        let cx = lx * scale as i16 + dx;
                        let cy = ly * scale as i16 + dy;
                        for layer in 0..config.stackup.num_layers as u8 {
                            *seeded.entry((layer, cx, cy)).or_insert(0.0) += per_cell;
                        }
                    }
                }
            }
            eprintln!(
                "  pathfinder: seeded {} congestion history cells from L-shape demand",
                seeded.len()
            );
        }
        if !config.initial_layer_history.is_empty() {
            let mut added = 0usize;
            for &(layer, cx, cy, cost) in &config.initial_layer_history {
                if cost <= 0.0 {
                    continue;
                }
                *seeded.entry((layer, cx, cy)).or_insert(0.0) += cost;
                added += 1;
            }
            eprintln!(
                "  pathfinder: seeded {} layer-specific history cells",
                added
            );
        }
        if !global_reservation_history.is_empty() {
            let strength: f64 = std::env::var("ROUTER_GLOBAL_CAPACITY_STRENGTH")
                .ok()
                .and_then(|value| value.parse().ok())
                .unwrap_or(1.0);
            let mut added = 0usize;
            for (&(layer, cx, cy), &cost) in &global_reservation_history {
                if cost <= 0.0 {
                    continue;
                }
                *seeded.entry((layer, cx, cy)).or_insert(0.0) += cost * strength;
                added += 1;
            }
            eprintln!(
                "  pathfinder: seeded {} global guide reservation cells",
                added
            );
        }
        if !seeded.is_empty() {
            congestion = crate::congestion::Congestion::new_with_history(cell_size, seeded);
        }
        let mut p_fac: f64 = 0.5;
        const HIST_FAC: f64 = 0.5;
        // Soft-obstacle Pathfinder default ON (post-rewrite). Override with
        // SOFT_OBSTACLES=0 for legacy hard-obstacle single-pass mode.
        // Routes contribute a COST (p_fac × overuse), not hard blockage;
        // later passes converge contention. Final "hardening" pass re-routes
        // with hard obstacles to resolve remaining overlaps.
        let soft_obstacles = std::env::var("SOFT_OBSTACLES")
            .map(|v| v != "0")
            .unwrap_or(true);
        let max_passes: usize = std::env::var("PATHFINDER_PASSES")
            .ok()
            .and_then(|s| s.parse().ok())
            .unwrap_or(if soft_obstacles { 5 } else { 1 });
        if soft_obstacles {
            eprintln!(
                "  pathfinder: soft obstacles enabled, MAX_PASSES={}",
                max_passes
            );
        }
        const NO_IMPROVEMENT_LIMIT: usize = 4;
        let negotiation_multiplier = config.cost_model.negotiation_multiplier;

        let mut prev_score: Option<usize> = None;
        let mut no_improvement_count: usize = 0;
        let mut pass_local_suppressed: std::collections::HashSet<String> =
            std::collections::HashSet::new();
        let mut pathfinder_converged = false;
        let mut pathfinder_last_pass_index: usize = 0;

        // "Best-so-far" snapshot of routes/vias/failed across all passes. Used
        // to recover from a late pass whose high p_fac broke a previously-working
        // route.
        let mut best_routes: Vec<RouteResult> = Vec::new();
        let mut best_vias: Vec<ViaResult> = Vec::new();
        let mut best_failed: Vec<String> = Vec::new();
        let mut best_suppressed: std::collections::HashSet<String> =
            std::collections::HashSet::new();
        let mut best_committed_routes: std::collections::HashMap<String, Route3D> =
            std::collections::HashMap::new();
        let mut best_score: usize = usize::MAX;
        let mut best_pass_index: usize = 0;
        let mut best_soft_committed_routes_for_hardening: std::collections::HashMap<
            String,
            Route3D,
        > = std::collections::HashMap::new();
        let mut best_soft_score_for_hardening: usize = usize::MAX;

        // Track per-net difficulty across soft passes. Nets that succeed
        // in many soft passes get priority (route first) in the hardening
        // pass; nets that fail often get deferred (so the hard pass tries
        // them after easier nets have claimed their natural corridors).
        let mut net_soft_successes: std::collections::HashMap<String, usize> =
            std::collections::HashMap::new();

        for pass in 0..max_passes {
            pathfinder_last_pass_index = pass;
            // Hardening pass: when SOFT_OBSTACLES=1, the FINAL pass uses
            // hard obstacles to enforce no-overlap (routes in soft mode
            // can physically overlap). The hardening pass benefits from
            // the history accumulated across soft passes (high-cost cells
            // are avoided) AND uses an ordering derived from soft
            // difficulty (easy nets first, hard nets last).
            let is_hardening_pass = soft_obstacles && pass == max_passes - 1;
            let pass_uses_soft_obstacles = soft_obstacles && !is_hardening_pass;

            // Rip up: rebuild obstacles from initial snapshot. All per-net
            // accumulators from the previous pass are discarded.
            obstacles = LayeredObstacles::new(initial_obstacles_vec.clone());
            routes.clear();
            vias.clear();
            failed.clear();
            routed_p_nets.clear();
            coupled_pair_pending.clear();
            diff_pair_twin_count = 0;
            diff_pair_fallback_count = 0;
            diff_pair_coupling_count = 0;
            diff_pair_coupled_count = 0;
            pass_local_suppressed.clear();
            let mut pass_committed_routes: std::collections::HashMap<String, Route3D> =
                std::collections::HashMap::new();

            congestion = crate::congestion::Congestion::new_with_history(
                congestion.cell_size,
                congestion.take_history(),
            );

            // For the hardening pass, sort ordered_pins by soft difficulty:
            // nets that FAILED most often in soft passes go FIRST (they're
            // hard — give them the empty board to claim their tight
            // corridors). Nets that succeeded in soft go LAST (they're
            // flexible and can fit around the hard nets). This matches
            // SOTA ordering (FreeRouting, OpenROAD: hard nets first).
            if is_hardening_pass {
                // Default "hardest" — sort by soft difficulty so nets that
                // failed most often in soft passes go FIRST (they're hard;
                // give them the empty board to claim their tight corridors).
                // SOTA pattern (FreeRouting, OpenROAD).
                //
                // Empirically (kvm-board, 2026-05-03): on a benchmark where
                // "original" produced 0S/8U with 9 failed nets, switching to
                // "hardest" produced 0S/5U with 3 failed nets. The hardest-
                // first sort lets HDMI/CSI diff pairs claim corridors before
                // their downstream cleanup neighbors, breaking the pair-
                // cannibalisation pattern (HDMID1P winning the corridor
                // HDMID1N also needs).
                let hardening_order = std::env::var("ROUTER_HARDENING_ORDER")
                    .unwrap_or_else(|_| "hardest".to_string());
                match hardening_order.as_str() {
                    "original" => {
                        // Keep the ordering attempt's current order. Available
                        // for ablation experiments; not the default.
                    }
                    "easiest" => {
                        ordered_pins.sort_by(|a, b| {
                            let a_succ = net_soft_successes.get(&a.0).copied().unwrap_or(0);
                            let b_succ = net_soft_successes.get(&b.0).copied().unwrap_or(0);
                            b_succ.cmp(&a_succ).then_with(|| a.0.cmp(&b.0))
                        });
                    }
                    _ => {
                        // "hardest" (default) and any other value.
                        ordered_pins.sort_by(|a, b| {
                            let a_succ = net_soft_successes.get(&a.0).copied().unwrap_or(0);
                            let b_succ = net_soft_successes.get(&b.0).copied().unwrap_or(0);
                            a_succ.cmp(&b_succ).then_with(|| a.0.cmp(&b.0))
                        });
                    }
                }
                if diff_pair_coupling_enabled {
                    // Preserve pair reference availability after the hard-net-first
                    // difficulty sort. Without this, an N-side branch can route
                    // before its P-side reference and silently disable pair bias.
                    enforce_diff_pair_order(&mut ordered_pins);
                }
                eprintln!(
                    "  pathfinder HARDENING pass {} (hard obstacles, order={})",
                    pass, hardening_order,
                );
            } else {
                eprintln!(
                    "  pathfinder pass {}: p_fac={:.3}{}",
                    pass,
                    p_fac,
                    if pass_uses_soft_obstacles {
                        " (soft)"
                    } else {
                        ""
                    },
                );
            }

            for (net_name, pins_orig) in ordered_pins.iter() {
                if pins_orig.len() < 2 {
                    continue;
                }
                // Phase 1 Task 1.5: BGA fanout pre-pass override.
                // If this net has an escape override, substitute pin[0] (the BGA
                // pad) with the escape position on the inner layer. The microvia
                // + stub trace from the pad to the escape point were already
                // emitted into the result + obstacle set by the fanout pre-pass.
                let pins_owned: Vec<Point>;
                let escape_stacked_to: Option<u8>;
                let pins: &Vec<Point> = if let Some(&EscapeOverride {
                    x: ex,
                    y: ey,
                    inner_layer: il,
                    stacked_to_layer,
                }) = escape_overrides.get(net_name)
                {
                    let mut v: Vec<Point> = pins_orig.clone();
                    if !v.is_empty() {
                        v[0] = Point::with_layer(ex, ey, il);
                    }
                    pins_owned = v;
                    escape_stacked_to = stacked_to_layer;
                    &pins_owned
                } else {
                    escape_stacked_to = None;
                    pins_orig
                };

                // #4: Diff-pair offset-twin path is now applied AFTER mst_edges
                // is built (search for "twin_was_committed" below).
                //
                // The previous twin code (Phase 8 original) validated only
                // zero-width segment centerlines and emitted no twin vias,
                // which caused DRC shorts near BGA vias. The current
                // `offset_twin` (a) replicates each P-side via at the offset
                // position with the same padstack and (b) validates every
                // twin via through `via_fits_at`. Gated behind DIFF_PAIR_TWIN
                // (default off).
                if diff_pair_gap.get(net_name).is_some() {
                    diff_pair_fallback_count += 1;
                    // Fall through to standard routing below; the twin
                    // attempt happens after mst_edges is constructed and
                    // skips the per-branch loop on success.
                }

                // Per-net accumulators so we can throw everything away on failure.
                let mut net_routes: Vec<RouteResult> = Vec::new();
                let mut net_vias: Vec<ViaResult> = Vec::new();
                let mut net_obstacles: Vec<Obstacle> = Vec::new();
                // Fix 4: accumulate collider-net names across all branches of this net
                // so we can seed `targeted_ripup_phase`'s blocker candidates with the
                // real nets whose tracks/pads blocked our vias.
                let mut net_via_collision_nets: Vec<String> = Vec::new();
                // Per-net trace width: power rails get the wider width.
                let net_trace_width = effective_trace_width(net_name);
                let net_trace_inflate = effective_trace_inflate(net_name);
                // Phase 8: accumulate all segments for this net so P-net diff pair
                // partners can reference the full polyline when running offset_twin.
                let mut net_route3d_segments: Vec<Segment3D> = Vec::new();
                let mut net_route3d_width: f64 = net_trace_width;
                // Phase B: snapshot committed routes from THIS pass (excluding
                // self) so `inject_endpoint_pad_escape` can reject phantom vias
                // that would overlap a foreign track. Rebuilt per net so it
                // reflects whatever's been committed so far this pass.
                // Sort by key before collecting: HashMap::values() iterates in
                // randomized order per process, which changes which committed route
                // is reported as the via-collision "first hit" — that cascades into
                // different blacklist positions and retry outcomes, causing identical
                // inputs to produce different final routing.
                let mut pcr_sorted: Vec<&Route3D> = pass_committed_routes.values().collect();
                pcr_sorted.sort_by(|a, b| a.net_name.cmp(&b.net_name));
                let committed_routes_snapshot: Vec<Route3D> = pcr_sorted
                    .into_iter()
                    .filter(|r| r.net_name != *net_name)
                    .cloned()
                    .collect();
                let via_keepout_r = config.via_diameter * 0.5 + config.clearance;

                // Phase 4: iterate MST edges rather than consecutive pin pairs so
                // individual branches are independent. A failed branch no longer
                // dooms the whole net; we commit partial results and flag the net
                // for feedback in later passes.
                let mst_edges = rectilinear_mst_edges(pins);
                let mut branches_routed: usize = 0;
                let mut branches_failed: usize = 0;
                let mut escape_override_consumed = false;

                // #4: Diff-pair offset-twin attempt. If the twin succeeds (all
                // segments and replicated vias clear `via_fits_at` against the
                // current obstacle set), commit it and skip the per-branch A*
                // loop. Otherwise fall through to standard A*. Gated behind
                // DIFF_PAIR_TWIN env var (default off).
                let mut twin_was_committed = false;

                // Helper: convert a (Route3D, Vec<Via>) into a
                // PreroutedNetCommit using this net's commit context (layer
                // names, soft-obstacle setting, trace inflate). Used by the
                // coupled-pair commit path so both halves can be staged with
                // the same conversion that the per-branch loop uses.
                let build_prerouted = |route: &Route3D,
                                       vias_in: &[Via],
                                       commit_net_name: &str,
                                       commit_trace_inflate: f64|
                 -> PreroutedNetCommit {
                    let mut new_routes: Vec<RouteResult> =
                        route3d_to_results(route, commit_net_name, &layer_name);
                    let mut new_vias_out: Vec<ViaResult> = Vec::with_capacity(vias_in.len());
                    let mut new_obstacles: Vec<Obstacle> = Vec::new();
                    let via_r = config.via_diameter * 0.5 + config.clearance;
                    for via in vias_in {
                        let from_name = layer_name(via.from_layer);
                        let to_name = layer_name(via.to_layer);
                        let (l1, l2) = if via.from_layer <= via.to_layer {
                            (from_name, to_name)
                        } else {
                            (to_name, from_name)
                        };
                        let lo = via.from_layer.min(via.to_layer);
                        let hi = via.from_layer.max(via.to_layer);
                        let (diameter, drill, _, _) =
                            crate::layer_transition_vias::pick_padstack_for_span(
                                &config.stackup,
                                lo,
                                hi,
                                config.via_diameter,
                                config.via_drill,
                            )
                            .unwrap_or((
                                config.via_diameter,
                                config.via_drill,
                                l1.clone(),
                                l2.clone(),
                            ));
                        new_vias_out.push(ViaResult {
                            net_name: commit_net_name.to_string(),
                            x: via.x,
                            y: via.y,
                            diameter,
                            drill,
                            layers: (l1, l2),
                        });
                        new_obstacles.push(Obstacle {
                            x_min: via.x - via_r,
                            y_min: via.y - via_r,
                            x_max: via.x + via_r,
                            y_max: via.y + via_r,
                            net: commit_net_name.to_string(),
                            layer: crate::obstacles::LAYER_ALL,
                        });
                    }
                    if !pass_uses_soft_obstacles {
                        for seg in &route.segments {
                            new_obstacles.push(Obstacle::from_segment(
                                seg.a.0,
                                seg.a.1,
                                seg.b.0,
                                seg.b.1,
                                commit_trace_inflate,
                                commit_net_name,
                                if (seg.layer as usize) < config.stackup.num_layers {
                                    seg.layer
                                } else {
                                    crate::obstacles::LAYER_ALL
                                },
                            ));
                        }
                    }
                    // Layer-transition vias the per-branch loop adds via
                    // `add_missing_layer_transition_vias` are appended to a
                    // mutable RouteResult list; the coupled commit re-uses
                    // the same patcher when the per-net body resumes after
                    // twin_was_committed = true.
                    let _ = (&mut new_routes, &mut new_vias_out);
                    PreroutedNetCommit {
                        routes: new_routes,
                        vias: new_vias_out,
                        obstacles: new_obstacles,
                        route3d_segments: route.segments.clone(),
                        route3d_width: route.width,
                    }
                };

                // Drain a coupled commit staged by the partner P-net. The
                // partner already routed both halves; just install the N
                // result into this net's accumulators and skip the per-
                // branch A* loop.
                if coupled_diff_pair_enabled {
                    if let Some(pre) = coupled_pair_pending.remove(net_name) {
                        net_routes.extend(pre.routes);
                        net_vias.extend(pre.vias);
                        net_obstacles.extend(pre.obstacles);
                        net_route3d_segments = pre.route3d_segments;
                        net_route3d_width = pre.route3d_width;
                        branches_routed = mst_edges.len();
                        twin_was_committed = true;
                        diff_pair_coupled_count += 1;
                        eprintln!(
                            "  diff-pair-coupled: {} N-side committed from staged route ({} segs, {} vias)",
                            net_name,
                            net_route3d_segments.len(),
                            net_vias.len(),
                        );
                    }
                }

                // Try coupled diff-pair routing for 2-pin P nets whose
                // partner is also a 2-pin net. The legality predicate
                // rejects P-edges where neither perpendicular twin offset
                // would fit, so the chosen P path leaves room for N. On
                // success, the N-half is staged in `coupled_pair_pending`
                // and committed when the partner's iteration arrives.
                if coupled_diff_pair_enabled && !twin_was_committed {
                    if let Some((n_name, gap)) = p_to_n.get(net_name).cloned() {
                        if pins.len() == 2 {
                            let partner_pins_orig: Option<Vec<Point>> = ordered_pins
                                .iter()
                                .find(|(name, _)| name == &n_name)
                                .map(|(_, p)| p.clone());
                            if let Some(partner_pins_orig) = partner_pins_orig {
                                if partner_pins_orig.len() == 2 {
                                    // Apply the partner's escape override if
                                    // the fanout pre-pass committed one.
                                    let partner_escape_lock = escape_overrides
                                        .get(&n_name)
                                        .map(|eo| (eo.x, eo.y, eo.inner_layer));
                                    let partner_pins_effective: Vec<Point> =
                                        if let Some((ex, ey, il)) = partner_escape_lock {
                                            let mut v = partner_pins_orig.clone();
                                            if !v.is_empty() {
                                                v[0] = Point::with_layer(ex, ey, il);
                                            }
                                            v
                                        } else {
                                            partner_pins_orig.clone()
                                        };

                                    let p_src_pad = (pins[0].x, pins[0].y, pad_layer(&pins[0]));
                                    let p_tgt_pad = (pins[1].x, pins[1].y, pad_layer(&pins[1]));
                                    let n_src_pad = (
                                        partner_pins_effective[0].x,
                                        partner_pins_effective[0].y,
                                        pad_layer(&partner_pins_effective[0]),
                                    );
                                    let n_tgt_pad = (
                                        partner_pins_effective[1].x,
                                        partner_pins_effective[1].y,
                                        pad_layer(&partner_pins_effective[1]),
                                    );

                                    let p_src_locked = escape_overrides.contains_key(net_name);
                                    let p_tgt_locked = false;

                                    // BGA cost discount applies if P is a
                                    // BGA-source net (the typical case for
                                    // diff-pair partners on the kehVM).
                                    let cm_for_p = if config.bga_pad_nets.contains(net_name) {
                                        &bga_cost_model
                                    } else {
                                        &config.cost_model
                                    };

                                    let n_trace_width = effective_trace_width(&n_name);
                                    let n_trace_inflate = effective_trace_inflate(&n_name);

                                    let effective_gap = crate::coupled_pair::coupled_safe_offset(
                                        gap,
                                        net_trace_width,
                                    );
                                    let endpoint_tolerance = (effective_gap * 4.0).max(1.0);
                                    let n_src_xy = (n_src_pad.0, n_src_pad.1);
                                    let n_tgt_xy = (n_tgt_pad.0, n_tgt_pad.1);

                                    #[allow(clippy::type_complexity)]
                                    let mut best: Option<(
                                        f64,
                                        Route3D,
                                        Vec<Via>,
                                        Route3D,
                                        Vec<Via>,
                                        f64,
                                    )> = None;

                                    // Endpoint skip radius: within this distance of
                                    // P_src or P_tgt the legality predicate is bypassed.
                                    // BGA escape positions and FFC connector pads have
                                    // their own pad geometry that doesn't follow the
                                    // "twin = P + perpendicular(gap)" assumption — the
                                    // partner has its own pad nearby, not at offset gap.
                                    // 2.5 mm covers the BGA fanout transition zone
                                    // (5-ball pitch) and most connector-side fanouts.
                                    let endpoint_skip_r_sq = 2.5_f64 * 2.5_f64;
                                    let p_src_x = p_src_pad.0;
                                    let p_src_y = p_src_pad.1;
                                    let p_tgt_x = p_tgt_pad.0;
                                    let p_tgt_y = p_tgt_pad.1;
                                    for &sign in &[1.0_f64, -1.0_f64] {
                                        let n_name_for_legality = n_name.clone();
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
                                                    let d_src_sq = (mid_x - p_src_x).powi(2)
                                                        + (mid_y - p_src_y).powi(2);
                                                    let d_tgt_sq = (mid_x - p_tgt_x).powi(2)
                                                        + (mid_y - p_tgt_y).powi(2);
                                                    if d_src_sq < endpoint_skip_r_sq
                                                        || d_tgt_sq < endpoint_skip_r_sq
                                                    {
                                                        return true;
                                                    }
                                                    if let Some((oa, ob)) =
                                                        crate::coupled_pair::twin_segment(
                                                            ax,
                                                            ay,
                                                            bx,
                                                            by,
                                                            effective_gap,
                                                            sign,
                                                        )
                                                    {
                                                        !obstacles.blocks_segment_on_layer(
                                                            oa.0,
                                                            oa.1,
                                                            ob.0,
                                                            ob.1,
                                                            layer,
                                                            Some(&n_name_for_legality),
                                                        )
                                                    } else {
                                                        true
                                                    }
                                                }
                                                EdgeQuery::Via { .. } => true,
                                            }
                                        };

                                        let p_result = route_one_net_3d_with_locks_internal(
                                            net_name,
                                            p_src_pad,
                                            p_tgt_pad,
                                            &obstacles,
                                            &config.stackup,
                                            cm_for_p,
                                            net_trace_width,
                                            corner_inflate,
                                            p_src_locked,
                                            p_tgt_locked,
                                            Some(&congestion),
                                            p_fac,
                                            &committed_routes_snapshot,
                                            via_keepout_r,
                                            true,
                                            true,
                                            None,
                                            Some(&legality as LegalityPredicate),
                                        );
                                        let Some((p_route, p_vias)) = p_result else {
                                            continue;
                                        };
                                        // The legality predicate already
                                        // pruned A* edges where the twin
                                        // can't fit; we don't run a full
                                        // mirror validation here because
                                        // BGA escape pairs violate the
                                        // "twin = P + perpendicular(gap)"
                                        // assumption near endpoints.
                                        let p_len: f64 = p_route
                                            .segments
                                            .iter()
                                            .map(|s| {
                                                ((s.b.0 - s.a.0).powi(2) + (s.b.1 - s.a.1).powi(2))
                                                    .sqrt()
                                            })
                                            .sum();
                                        let score = p_len;
                                        let n_route_placeholder = Route3D {
                                            net_name: n_name.clone(),
                                            segments: Vec::new(),
                                            width: net_trace_width,
                                        };
                                        let n_vias_placeholder: Vec<Via> = Vec::new();
                                        if best
                                            .as_ref()
                                            .map_or(true, |(s, _, _, _, _, _)| score < *s)
                                        {
                                            best = Some((
                                                score,
                                                p_route,
                                                p_vias,
                                                n_route_placeholder,
                                                n_vias_placeholder,
                                                sign,
                                            ));
                                        }
                                    }
                                    let _ = endpoint_tolerance;
                                    let _ = n_src_xy;
                                    let _ = n_tgt_xy;

                                    if let Some((
                                        _score,
                                        p_route,
                                        p_vias,
                                        _n_route,
                                        _n_vias,
                                        sign,
                                    )) = best
                                    {
                                        let p_seg_count = p_route.segments.len();
                                        let p_via_count = p_vias.len();

                                        // Commit P inline. We DELIBERATELY do
                                        // not stash a mirrored N: BGA escape
                                        // pairs violate the "N = P + perpendicular(gap)"
                                        // assumption near pad endpoints, so the
                                        // mirror geometry would not match N's
                                        // actual escape geometry. Instead we
                                        // rely on the legality predicate to
                                        // shape P's path so N's standard
                                        // A* (which routes from N's escape /
                                        // pad position) finds a clear corridor
                                        // when its iteration arrives.
                                        let p_pre = build_prerouted(
                                            &p_route,
                                            &p_vias,
                                            net_name,
                                            net_trace_inflate,
                                        );
                                        net_routes.extend(p_pre.routes);
                                        net_vias.extend(p_pre.vias);
                                        net_obstacles.extend(p_pre.obstacles);
                                        net_route3d_segments = p_pre.route3d_segments;
                                        net_route3d_width = p_pre.route3d_width;
                                        branches_routed = mst_edges.len();
                                        twin_was_committed = true;
                                        diff_pair_coupled_count += 1;
                                        let _ = sign;
                                        let _ = n_trace_width;
                                        let _ = n_trace_inflate;
                                        eprintln!(
                                            "  diff-pair-coupled: {} P-side accepted (gap {:.3} mm, {} segs, {} vias)",
                                            net_name, gap, p_seg_count, p_via_count
                                        );
                                    }
                                }
                            }
                        }
                    }
                }

                // Twin gate sourced from RoutingConstraints (env-overridable
                // via DIFF_PAIR_TWIN through apply_env_overrides).
                let diff_pair_twin_enabled = config.constraints.diff_pair.twin_enabled;
                if diff_pair_twin_enabled && !twin_was_committed {
                    if let Some((p_name, gap)) = diff_pair_gap.get(net_name).cloned() {
                        if let Some((p_route, p_vias)) = routed_p_nets.get(&p_name).cloned() {
                            let n_first = pins.first().map(|p| (p.x, p.y));
                            let n_last = pins.last().map(|p| (p.x, p.y));
                            if let (Some(src), Some(tgt)) = (n_first, n_last) {
                                if let Some((twin_route, twin_vias)) = offset_twin(
                                    &p_route,
                                    &p_vias,
                                    gap,
                                    &obstacles,
                                    &config.stackup,
                                    net_name,
                                    src,
                                    tgt,
                                ) {
                                    let twin_layer_name = twin_route
                                        .segments
                                        .first()
                                        .map(|seg| {
                                            config
                                                .stackup
                                                .layer_names
                                                .get(seg.layer as usize)
                                                .cloned()
                                                .unwrap_or_else(|| format!("layer{}", seg.layer))
                                        })
                                        .unwrap_or_else(|| "F.Cu".to_string());
                                    let twin_seg_count = twin_route.segments.len();
                                    let twin_via_count = twin_vias.len();
                                    net_route3d_segments = twin_route.segments.clone();
                                    net_route3d_width = twin_route.width;
                                    net_routes.push(RouteResult {
                                        net_name: net_name.clone(),
                                        layer: twin_layer_name,
                                        points: twin_route
                                            .segments
                                            .iter()
                                            .flat_map(|seg| [seg.a, seg.b])
                                            .collect(),
                                        width: twin_route.width,
                                    });
                                    net_vias.extend(twin_vias);
                                    branches_routed = mst_edges.len();
                                    diff_pair_twin_count += 1;
                                    diff_pair_fallback_count =
                                        diff_pair_fallback_count.saturating_sub(1);
                                    twin_was_committed = true;
                                    eprintln!(
                                        "  diff-pair-twin: {} accepted (gap {:.3} mm, {} segs, {} vias)",
                                        net_name, gap, twin_seg_count, twin_via_count
                                    );
                                }
                            }
                        }
                    }
                }

                for &(src_idx, tgt_idx) in mst_edges.iter() {
                    if twin_was_committed {
                        break;
                    }
                    let src = &pins[src_idx];
                    let tgt = &pins[tgt_idx];
                    let src_layer = pad_layer(src);
                    let tgt_layer = pad_layer(tgt);

                    // Cost-model selection. Two layer-assignment heuristic
                    // experiments tried and reverted:
                    // (1) Penalise F.Cu for diff pairs: 0/24/8 -> 0/44/13
                    //     (broke BGA fanouts that need F.Cu microvias).
                    // (2) Discount In1.Cu for diff pairs: 0/24/8 -> 0/26/13
                    //     (didn't actually shift routes — the In1->B blind
                    //     via cost outweighs the per-cell trace discount,
                    //     so A* still escapes to B.Cu for long runs).
                    // Diagnostic: actual emitted geometry already does
                    // multi-via hop-overs freely (16 signal nets have
                    // >=3 vias), so layer hopping is NOT the bottleneck;
                    // every path through middle-board congestion is
                    // genuinely full and per-net layer cost knobs can't
                    // fix that. The diff_pair_cost_model is constructed
                    // above and remains available for region-aware future
                    // work; not selected here.
                    let _suppress_unused = &diff_pair_cost_model;
                    let effective_cost_model = if config.bga_pad_nets.contains(net_name) {
                        &bga_cost_model
                    } else {
                        &config.cost_model
                    };
                    let pair_reference_bias = if diff_pair_coupling_enabled {
                        diff_pair_gap
                            .get(net_name)
                            .and_then(|(p_name, gap)| {
                                routed_p_nets.get(p_name).map(|(route, _)| (route, *gap))
                            })
                            .map(|(route, gap)| ReferenceBias {
                                route,
                                gap,
                                strength: diff_pair_coupling_strength,
                            })
                    } else {
                        None
                    };
                    if pair_reference_bias.is_some() {
                        diff_pair_coupling_count += 1;
                    }
                    let hardening_reference_bias =
                        if is_hardening_pass && hardening_guide_strength > 0.0 {
                            best_soft_committed_routes_for_hardening
                                .get(net_name)
                                .map(|route| ReferenceBias {
                                    route,
                                    gap: (net_trace_width * 0.5).max(0.05),
                                    strength: hardening_guide_strength,
                                })
                        } else {
                            None
                        };
                    let route_reference_bias = pair_reference_bias.or(hardening_reference_bias);
                    // Escape override fires only on the FIRST MST edge that touches
                    // pin 0 (the BGA escape pin). Once fired, it is never re-armed
                    // for subsequent edges of the same net.
                    //
                    // If this edge carries the escape override, try routing with
                    // the src layer locked so A* can't immediately hop back to F.Cu
                    // via a phantom via at the escape node. The fanout pre-pass
                    // already emitted a real microvia there; we need the route to
                    // actually leave the escape point on the inner layer.
                    //
                    // If the locked route fails (no In1.Cu neighbours reachable from
                    // the escape node), fall back to an unlocked route AND mark the
                    // net for fanout-via suppression so the caller can strip the
                    // now-dangling fanout microvia + stub from the output.
                    let edge_touches_pin0 = src_idx == 0 || tgt_idx == 0;
                    let has_escape_override = !escape_override_consumed
                        && edge_touches_pin0
                        && escape_overrides.contains_key(net_name);
                    if has_escape_override {
                        escape_override_consumed = true;
                    }
                    // Dual-layer escape selection: when this edge carries the escape
                    // override and the fanout pre-pass found a viable stacked
                    // microvia (In1→B), try the normal inner-layer escape first.
                    // Only fall through to the deeper start when the inner channel
                    // cannot route; otherwise B.Cu gets consumed early just because
                    // the path is shorter, which starves later pair/rescue work.
                    let mut result: Option<(Route3D, Vec<Via>)> = None;
                    if has_escape_override {
                        let starting_layers: Vec<u8> = if let Some(stacked) = escape_stacked_to {
                            vec![src_layer, stacked]
                        } else {
                            vec![src_layer]
                        };
                        let mut best_layer: u8 = src_layer;
                        let mut picked_cost = f64::INFINITY;
                        let mut attempted_layers = Vec::new();
                        for &start_layer in &starting_layers {
                            attempted_layers.push(start_layer);
                            let mut r = None;
                            if staged_guides_enabled && guide_first_enabled {
                                let guide_candidates = cached_branch_guides(
                                    &mut branch_guide_cache,
                                    net_name,
                                    (src.x, src.y, start_layer),
                                    (tgt.x, tgt.y, tgt_layer),
                                    true,
                                    false,
                                    &guide_base_obstacles,
                                    &config.stackup,
                                );
                                if !guide_candidates.is_empty() {
                                    guide_first_attempts += 1;
                                    let candidate_count = guide_candidates.len();
                                    let best_candidate = guide_candidates.first().cloned();
                                    r = attempt_branch_guided_route(
                                        net_name,
                                        (src.x, src.y, start_layer),
                                        (tgt.x, tgt.y, tgt_layer),
                                        &guide_candidates,
                                        &obstacles,
                                        &config.stackup,
                                        effective_cost_model,
                                        net_trace_width,
                                        corner_inflate,
                                        true,
                                        false,
                                        Some(&congestion),
                                        p_fac,
                                        &committed_routes_snapshot,
                                        via_keepout_r,
                                    );
                                    if r.is_some() {
                                        guide_first_successes += 1;
                                    }
                                    guide_records.push(serde_json::json!({
                                        "net": net_name,
                                        "stage": "guide-first-escape-locked",
                                        "src": {"x": src.x, "y": src.y, "layer": start_layer},
                                        "tgt": {"x": tgt.x, "y": tgt.y, "layer": tgt_layer},
                                        "candidate_count": candidate_count,
                                        "best": best_candidate.as_ref().map(|guide| serde_json::json!({
                                            "mode": guide.mode,
                                            "score": guide.score,
                                            "waypoints": guide.waypoints.iter().map(|(x, y)| {
                                                serde_json::json!({"x": x, "y": y})
                                            }).collect::<Vec<_>>(),
                                        })),
                                        "outcome": if r.is_some() { "routed" } else { "fallback-direct" },
                                    }));
                                }
                            }
                            if r.is_none() {
                                r = route_one_net_3d_with_pair_reference(
                                    net_name,
                                    (src.x, src.y, start_layer),
                                    (tgt.x, tgt.y, tgt_layer),
                                    &obstacles,
                                    &config.stackup,
                                    effective_cost_model,
                                    net_trace_width,
                                    corner_inflate,
                                    true, // src_layer_locked
                                    false,
                                    Some(&congestion),
                                    p_fac,
                                    &committed_routes_snapshot,
                                    via_keepout_r,
                                    route_reference_bias,
                                );
                            }
                            let r = if r.is_none() && staged_guides_enabled {
                                let guide_candidates = cached_branch_guides(
                                    &mut branch_guide_cache,
                                    net_name,
                                    (src.x, src.y, start_layer),
                                    (tgt.x, tgt.y, tgt_layer),
                                    true,
                                    false,
                                    &guide_base_obstacles,
                                    &config.stackup,
                                );
                                attempt_branch_guided_route(
                                    net_name,
                                    (src.x, src.y, start_layer),
                                    (tgt.x, tgt.y, tgt_layer),
                                    &guide_candidates,
                                    &obstacles,
                                    &config.stackup,
                                    effective_cost_model,
                                    net_trace_width,
                                    corner_inflate,
                                    true,
                                    false,
                                    Some(&congestion),
                                    p_fac,
                                    &committed_routes_snapshot,
                                    via_keepout_r,
                                )
                            } else {
                                r
                            };
                            if let Some((route, vias)) = r {
                                picked_cost = route
                                    .segments
                                    .iter()
                                    .map(|s| {
                                        ((s.b.0 - s.a.0).powi(2) + (s.b.1 - s.a.1).powi(2)).sqrt()
                                    })
                                    .sum();
                                best_layer = start_layer;
                                result = Some((route, vias));
                                break;
                            }
                        }
                        if starting_layers.len() > 1 && result.is_some() {
                            eprintln!(
                        "    [dual-layer] {} picked start_layer={} (cost={:.3}, attempted={:?})",
                        net_name, best_layer, picked_cost, attempted_layers,
                    );
                        }
                    } else {
                        if staged_guides_enabled && guide_first_enabled {
                            let guide_candidates = cached_branch_guides(
                                &mut branch_guide_cache,
                                net_name,
                                (src.x, src.y, src_layer),
                                (tgt.x, tgt.y, tgt_layer),
                                false,
                                false,
                                &guide_base_obstacles,
                                &config.stackup,
                            );
                            if !guide_candidates.is_empty() {
                                guide_first_attempts += 1;
                                let candidate_count = guide_candidates.len();
                                let best_candidate = guide_candidates.first().cloned();
                                result = attempt_branch_guided_route(
                                    net_name,
                                    (src.x, src.y, src_layer),
                                    (tgt.x, tgt.y, tgt_layer),
                                    &guide_candidates,
                                    &obstacles,
                                    &config.stackup,
                                    effective_cost_model,
                                    net_trace_width,
                                    corner_inflate,
                                    false,
                                    false,
                                    Some(&congestion),
                                    p_fac,
                                    &committed_routes_snapshot,
                                    via_keepout_r,
                                );
                                if result.is_some() {
                                    guide_first_successes += 1;
                                }
                                guide_records.push(serde_json::json!({
                                    "net": net_name,
                                    "stage": "guide-first",
                                    "src": {"x": src.x, "y": src.y, "layer": src_layer},
                                    "tgt": {"x": tgt.x, "y": tgt.y, "layer": tgt_layer},
                                    "candidate_count": candidate_count,
                                    "best": best_candidate.as_ref().map(|guide| serde_json::json!({
                                        "mode": guide.mode,
                                        "score": guide.score,
                                        "waypoints": guide.waypoints.iter().map(|(x, y)| {
                                            serde_json::json!({"x": x, "y": y})
                                        }).collect::<Vec<_>>(),
                                    })),
                                    "outcome": if result.is_some() { "routed" } else { "fallback-direct" },
                                }));
                            }
                        }
                        if result.is_none() {
                            result = route_one_net_3d_with_pair_reference(
                                net_name,
                                (src.x, src.y, src_layer),
                                (tgt.x, tgt.y, tgt_layer),
                                &obstacles,
                                &config.stackup,
                                effective_cost_model,
                                net_trace_width,
                                corner_inflate,
                                false, // src_layer_locked
                                false,
                                Some(&congestion),
                                p_fac,
                                &committed_routes_snapshot,
                                via_keepout_r,
                                route_reference_bias,
                            );
                        }
                    }
                    if result.is_none() && has_escape_override {
                        eprintln!("    [diag] {} locked A* failed from ({:.3},{:.3}) layer={} → trying unlocked",
                    net_name, src.x, src.y, src_layer);
                        // Fallback 1: try unlocked from the escape point. The
                        // route can hop to any layer at the escape node. If A*
                        // chooses to stay on the inner layer, the fanout is used.
                        // If it hops to another layer (including F.Cu), the
                        // microvia landing pad still has the via barrel connecting
                        // it, so it's not truly orphaned — the via IS the trace
                        // endpoint on In1.Cu. Only suppress if this also fails.
                        if staged_guides_enabled && guide_first_enabled {
                            let guide_candidates = cached_branch_guides(
                                &mut branch_guide_cache,
                                net_name,
                                (src.x, src.y, src_layer),
                                (tgt.x, tgt.y, tgt_layer),
                                false,
                                false,
                                &guide_base_obstacles,
                                &config.stackup,
                            );
                            if !guide_candidates.is_empty() {
                                guide_first_attempts += 1;
                                let candidate_count = guide_candidates.len();
                                let best_candidate = guide_candidates.first().cloned();
                                result = attempt_branch_guided_route(
                                    net_name,
                                    (src.x, src.y, src_layer),
                                    (tgt.x, tgt.y, tgt_layer),
                                    &guide_candidates,
                                    &obstacles,
                                    &config.stackup,
                                    effective_cost_model,
                                    net_trace_width,
                                    corner_inflate,
                                    false,
                                    false,
                                    Some(&congestion),
                                    p_fac,
                                    &committed_routes_snapshot,
                                    via_keepout_r,
                                );
                                if result.is_some() {
                                    guide_first_successes += 1;
                                }
                                guide_records.push(serde_json::json!({
                                    "net": net_name,
                                    "stage": "guide-first-escape-unlocked",
                                    "src": {"x": src.x, "y": src.y, "layer": src_layer},
                                    "tgt": {"x": tgt.x, "y": tgt.y, "layer": tgt_layer},
                                    "candidate_count": candidate_count,
                                    "best": best_candidate.as_ref().map(|guide| serde_json::json!({
                                        "mode": guide.mode,
                                        "score": guide.score,
                                        "waypoints": guide.waypoints.iter().map(|(x, y)| {
                                            serde_json::json!({"x": x, "y": y})
                                        }).collect::<Vec<_>>(),
                                    })),
                                    "outcome": if result.is_some() { "routed" } else { "fallback-direct" },
                                }));
                            }
                        }
                        if result.is_none() {
                            result = route_one_net_3d_with_pair_reference(
                                net_name,
                                (src.x, src.y, src_layer),
                                (tgt.x, tgt.y, tgt_layer),
                                &obstacles,
                                &config.stackup,
                                effective_cost_model,
                                net_trace_width,
                                corner_inflate,
                                false, // unlocked
                                false,
                                Some(&congestion),
                                p_fac,
                                &committed_routes_snapshot,
                                via_keepout_r,
                                route_reference_bias,
                            );
                        }
                        if result.is_none() && staged_guides_enabled {
                            let guide_candidates = cached_branch_guides(
                                &mut branch_guide_cache,
                                net_name,
                                (src.x, src.y, src_layer),
                                (tgt.x, tgt.y, tgt_layer),
                                false,
                                false,
                                &guide_base_obstacles,
                                &config.stackup,
                            );
                            result = attempt_branch_guided_route(
                                net_name,
                                (src.x, src.y, src_layer),
                                (tgt.x, tgt.y, tgt_layer),
                                &guide_candidates,
                                &obstacles,
                                &config.stackup,
                                effective_cost_model,
                                net_trace_width,
                                corner_inflate,
                                false,
                                false,
                                Some(&congestion),
                                p_fac,
                                &committed_routes_snapshot,
                                via_keepout_r,
                            );
                        }
                    }
                    if result.is_none() && has_escape_override {
                        let bga_diag = &pins_orig[0];
                        eprintln!("    [diag] {} unlocked A* also failed → trying from BGA pad ({:.3},{:.3}) layer={} to tgt ({:.3},{:.3}) layer={}",
                    net_name, bga_diag.x, bga_diag.y, pad_layer(bga_diag), tgt.x, tgt.y, tgt_layer);
                        // Fallback 2: route from the BGA pad's native layer
                        // (F.Cu) instead of the fanout escape layer. The fanout
                        // microvia will be orphaned and must be suppressed.
                        pass_local_suppressed.insert(net_name.clone());
                        let bga_src = &pins_orig[0];
                        let bga_src_layer = pad_layer(bga_src);
                        if staged_guides_enabled && guide_first_enabled {
                            let guide_candidates = cached_branch_guides(
                                &mut branch_guide_cache,
                                net_name,
                                (bga_src.x, bga_src.y, bga_src_layer),
                                (tgt.x, tgt.y, tgt_layer),
                                false,
                                false,
                                &guide_base_obstacles,
                                &config.stackup,
                            );
                            if !guide_candidates.is_empty() {
                                guide_first_attempts += 1;
                                let candidate_count = guide_candidates.len();
                                let best_candidate = guide_candidates.first().cloned();
                                result = attempt_branch_guided_route(
                                    net_name,
                                    (bga_src.x, bga_src.y, bga_src_layer),
                                    (tgt.x, tgt.y, tgt_layer),
                                    &guide_candidates,
                                    &obstacles,
                                    &config.stackup,
                                    effective_cost_model,
                                    net_trace_width,
                                    corner_inflate,
                                    false,
                                    false,
                                    Some(&congestion),
                                    p_fac,
                                    &committed_routes_snapshot,
                                    via_keepout_r,
                                );
                                if result.is_some() {
                                    guide_first_successes += 1;
                                }
                                guide_records.push(serde_json::json!({
                                    "net": net_name,
                                    "stage": "guide-first-native-pad",
                                    "src": {"x": bga_src.x, "y": bga_src.y, "layer": bga_src_layer},
                                    "tgt": {"x": tgt.x, "y": tgt.y, "layer": tgt_layer},
                                    "candidate_count": candidate_count,
                                    "best": best_candidate.as_ref().map(|guide| serde_json::json!({
                                        "mode": guide.mode,
                                        "score": guide.score,
                                        "waypoints": guide.waypoints.iter().map(|(x, y)| {
                                            serde_json::json!({"x": x, "y": y})
                                        }).collect::<Vec<_>>(),
                                    })),
                                    "outcome": if result.is_some() { "routed" } else { "fallback-direct" },
                                }));
                            }
                        }
                        if result.is_none() {
                            result = route_one_net_3d_with_pair_reference(
                                net_name,
                                (bga_src.x, bga_src.y, bga_src_layer),
                                (tgt.x, tgt.y, tgt_layer),
                                &obstacles,
                                &config.stackup,
                                effective_cost_model,
                                net_trace_width,
                                corner_inflate,
                                false,
                                false,
                                Some(&congestion),
                                p_fac,
                                &committed_routes_snapshot,
                                via_keepout_r,
                                route_reference_bias,
                            );
                        }
                        if result.is_none() && staged_guides_enabled {
                            let guide_candidates = cached_branch_guides(
                                &mut branch_guide_cache,
                                net_name,
                                (bga_src.x, bga_src.y, bga_src_layer),
                                (tgt.x, tgt.y, tgt_layer),
                                false,
                                false,
                                &guide_base_obstacles,
                                &config.stackup,
                            );
                            result = attempt_branch_guided_route(
                                net_name,
                                (bga_src.x, bga_src.y, bga_src_layer),
                                (tgt.x, tgt.y, tgt_layer),
                                &guide_candidates,
                                &obstacles,
                                &config.stackup,
                                effective_cost_model,
                                net_trace_width,
                                corner_inflate,
                                false,
                                false,
                                Some(&congestion),
                                p_fac,
                                &committed_routes_snapshot,
                                via_keepout_r,
                            );
                        }
                    }
                    // Fallback 3: deep-thru escape. The N-side of a diff pair at
                    // a fine-pitch BGA can be unrouteable on F.Cu/In1.Cu when its
                    // P partner has claimed the natural escape corridor. HDMID2N
                    // empirically succeeds via a F.Cu→B.Cu thru-via at the BGA
                    // pad followed by traversal on B.Cu (uncongested). Force that
                    // path for any net stuck after Fallbacks 1 and 2 by explicitly
                    // starting A* on the last signal layer (B.Cu);
                    // route_one_net_3d will insert a thru-via at the BGA pad to
                    // bridge from the actual F.Cu pad to B.Cu.
                    if result.is_none() && has_escape_override {
                        let bga_src = &pins_orig[0];
                        let bga_pad_layer = pad_layer(bga_src);
                        let last_signal_layer = (config.num_signal_layers as u8).saturating_sub(1);
                        if last_signal_layer != bga_pad_layer && config.num_signal_layers >= 2 {
                            eprintln!(
                                "    [diag] {} F.Cu fallback also failed → trying B.Cu start (layer {}) deep-thru fallback",
                                net_name, last_signal_layer
                            );
                            // pass_local_suppressed already inserted by Fallback 2;
                            // do not insert twice.
                            let bga_src_layer = last_signal_layer;
                            if staged_guides_enabled && guide_first_enabled {
                                let guide_candidates = cached_branch_guides(
                                    &mut branch_guide_cache,
                                    net_name,
                                    (bga_src.x, bga_src.y, bga_src_layer),
                                    (tgt.x, tgt.y, tgt_layer),
                                    false,
                                    false,
                                    &guide_base_obstacles,
                                    &config.stackup,
                                );
                                if !guide_candidates.is_empty() {
                                    guide_first_attempts += 1;
                                    let candidate_count = guide_candidates.len();
                                    let best_candidate = guide_candidates.first().cloned();
                                    result = attempt_branch_guided_route(
                                        net_name,
                                        (bga_src.x, bga_src.y, bga_src_layer),
                                        (tgt.x, tgt.y, tgt_layer),
                                        &guide_candidates,
                                        &obstacles,
                                        &config.stackup,
                                        effective_cost_model,
                                        net_trace_width,
                                        corner_inflate,
                                        false,
                                        false,
                                        Some(&congestion),
                                        p_fac,
                                        &committed_routes_snapshot,
                                        via_keepout_r,
                                    );
                                    if result.is_some() {
                                        guide_first_successes += 1;
                                    }
                                    guide_records.push(serde_json::json!({
                                        "net": net_name,
                                        "stage": "guide-first-deep-thru",
                                        "src": {"x": bga_src.x, "y": bga_src.y, "layer": bga_src_layer},
                                        "tgt": {"x": tgt.x, "y": tgt.y, "layer": tgt_layer},
                                        "candidate_count": candidate_count,
                                        "best": best_candidate.as_ref().map(|guide| serde_json::json!({
                                            "mode": guide.mode,
                                            "score": guide.score,
                                            "waypoints": guide.waypoints.iter().map(|(x, y)| {
                                                serde_json::json!({"x": x, "y": y})
                                            }).collect::<Vec<_>>(),
                                        })),
                                        "outcome": if result.is_some() { "routed" } else { "fallback-direct" },
                                    }));
                                }
                            }
                            if result.is_none() {
                                result = route_one_net_3d_with_pair_reference(
                                    net_name,
                                    (bga_src.x, bga_src.y, bga_src_layer),
                                    (tgt.x, tgt.y, tgt_layer),
                                    &obstacles,
                                    &config.stackup,
                                    effective_cost_model,
                                    net_trace_width,
                                    corner_inflate,
                                    false,
                                    false,
                                    Some(&congestion),
                                    p_fac,
                                    &committed_routes_snapshot,
                                    via_keepout_r,
                                    route_reference_bias,
                                );
                            }
                            if result.is_none() && staged_guides_enabled {
                                let guide_candidates = cached_branch_guides(
                                    &mut branch_guide_cache,
                                    net_name,
                                    (bga_src.x, bga_src.y, bga_src_layer),
                                    (tgt.x, tgt.y, tgt_layer),
                                    false,
                                    false,
                                    &guide_base_obstacles,
                                    &config.stackup,
                                );
                                result = attempt_branch_guided_route(
                                    net_name,
                                    (bga_src.x, bga_src.y, bga_src_layer),
                                    (tgt.x, tgt.y, tgt_layer),
                                    &guide_candidates,
                                    &obstacles,
                                    &config.stackup,
                                    effective_cost_model,
                                    net_trace_width,
                                    corner_inflate,
                                    false,
                                    false,
                                    Some(&congestion),
                                    p_fac,
                                    &committed_routes_snapshot,
                                    via_keepout_r,
                                );
                            }
                        }
                    }
                    if result.is_none() && staged_guides_enabled && !has_escape_override {
                        let guide_candidates = cached_branch_guides(
                            &mut branch_guide_cache,
                            net_name,
                            (src.x, src.y, src_layer),
                            (tgt.x, tgt.y, tgt_layer),
                            false,
                            false,
                            &guide_base_obstacles,
                            &config.stackup,
                        );
                        if !guide_candidates.is_empty() {
                            generic_guide_attempts += 1;
                            let candidate_count = guide_candidates.len();
                            let best_candidate = guide_candidates.first().cloned();
                            result = attempt_branch_guided_route(
                                net_name,
                                (src.x, src.y, src_layer),
                                (tgt.x, tgt.y, tgt_layer),
                                &guide_candidates,
                                &obstacles,
                                &config.stackup,
                                effective_cost_model,
                                net_trace_width,
                                corner_inflate,
                                false,
                                false,
                                Some(&congestion),
                                p_fac,
                                &committed_routes_snapshot,
                                via_keepout_r,
                            );
                            if result.is_some() {
                                generic_guide_successes += 1;
                                eprintln!(
                                    "    [guide] {} generic fallback recovered branch ({:.3},{:.3}) -> ({:.3},{:.3})",
                                    net_name, src.x, src.y, tgt.x, tgt.y
                                );
                            }
                            guide_records.push(serde_json::json!({
                                "net": net_name,
                                "stage": "generic-fallback",
                                "src": {"x": src.x, "y": src.y, "layer": src_layer},
                                "tgt": {"x": tgt.x, "y": tgt.y, "layer": tgt_layer},
                                "candidate_count": candidate_count,
                                "best": best_candidate.as_ref().map(|guide| serde_json::json!({
                                    "mode": guide.mode,
                                    "score": guide.score,
                                    "waypoints": guide.waypoints.iter().map(|(x, y)| {
                                        serde_json::json!({"x": x, "y": y})
                                    }).collect::<Vec<_>>(),
                                })),
                                "outcome": if result.is_some() { "recovered" } else { "failed" },
                            }));
                        }
                    }

                    let (mut route3d, mut new_vias) = match result {
                        Some(pair) => pair,
                        None => {
                            // If all fallbacks failed and this was a suppressed escape,
                            // un-suppress: keep the fanout stub+via as a partial route
                            // rather than removing it (the stub connects the BGA pad to
                            // the escape point on the inner layer, which is useful).
                            if has_escape_override {
                                pass_local_suppressed.remove(net_name);
                            }
                            branches_failed += 1;
                            continue;
                        }
                    };

                    // Post-route safety check: reject the route if any via lands
                    // on a foreign pad position (via-on-pad short) or within
                    // clearance of a committed foreign track (via-on-track short).
                    // The VG can route through foreign-pad nodes as waypoints but
                    // placing a physical via there would short two nets.
                    //
                    // If a collision is detected, blacklist the offending via
                    // position(s) and retry routing once before giving up.
                    {
                        let via_pad_r_sq = (config.via_diameter * 0.5 + config.clearance).powi(2);
                        let via_track_r = config.via_diameter * 0.5 + config.clearance;

                        // Closure: check all vias for collisions, return first colliding
                        // (x, y, collider_net_name) or None. The collider name is used by
                        // Fix 4 to seed `targeted_ripup_phase`'s blocker-candidate list
                        // with the actual nets that blocked this net's vias.
                        let check_via_collisions =
                            |vias: &[Via],
                             pad_positions: &Option<
                                std::collections::HashMap<
                                    String,
                                    Vec<(f64, f64, f64, f64, u8, u8, f64)>,
                                >,
                            >,
                             committed: &[Route3D],
                             net: &str|
                             -> Option<(f64, f64, String, f64)> {
                                for via in vias {
                                    if let Some(ref pad_pos) = pad_positions {
                                        // Sort pad-net iteration so HashMap order (randomized
                                        // per process) doesn't decide which collider wins
                                        // ties — otherwise identical router output reports
                                        // different colliders across runs, which cascades
                                        // into different ripup/retry behavior.
                                        let mut pnet_sorted: Vec<_> = pad_pos.iter().collect();
                                        pnet_sorted.sort_by(|a, b| a.0.cmp(b.0));
                                        for (pnet, pads) in
                                            pnet_sorted.iter().map(|(k, v)| (*k, *v))
                                        {
                                            if pnet == net {
                                                continue;
                                            }
                                            // Skip synthetic obstacle-only nets (PTH, etc.)
                                            // but NOT __pad_obstacle__ which are real pads
                                            // that vias must not land on.
                                            if pnet.starts_with("__")
                                                && !pnet.starts_with("__pad_obstacle__")
                                            {
                                                continue;
                                            }
                                            for &(px, py, hw, hh, _layer, _shape, _rratio) in pads {
                                                if hw < 0.01 && hh < 0.01 {
                                                    continue;
                                                }
                                                let dx = via.x - px;
                                                let dy = via.y - py;
                                                if dx * dx + dy * dy < via_pad_r_sq {
                                                    let reserve_r = (hw * hw + hh * hh).sqrt()
                                                        + via_track_r
                                                        + 0.12;
                                                    eprintln!(
                                            "    via-on-pad collision: {} via ({:.3},{:.3}) hits {} pad ({:.3},{:.3})",
                                            net, via.x, via.y, pnet, px, py
                                        );
                                                    return Some((px, py, pnet.clone(), reserve_r));
                                                }
                                            }
                                        }
                                    }
                                    for croute in committed {
                                        let threshold = via_track_r + croute.width * 0.5;
                                        let threshold_sq = threshold * threshold;
                                        for seg in &croute.segments {
                                            // Only check tracks on layers the via actually spans.
                                            // A through-via (F.Cu→B.Cu) spans all layers; a blind
                                            // via (F.Cu→In1.Cu) only spans those two.
                                            let via_lo = via.from_layer.min(via.to_layer);
                                            let via_hi = via.from_layer.max(via.to_layer);
                                            if seg.layer < via_lo || seg.layer > via_hi {
                                                continue;
                                            }
                                            let dx = seg.b.0 - seg.a.0;
                                            let dy = seg.b.1 - seg.a.1;
                                            let len_sq = dx * dx + dy * dy;
                                            let dist_sq = if len_sq < 1e-20 {
                                                (via.x - seg.a.0).powi(2)
                                                    + (via.y - seg.a.1).powi(2)
                                            } else {
                                                let t = (((via.x - seg.a.0) * dx
                                                    + (via.y - seg.a.1) * dy)
                                                    / len_sq)
                                                    .clamp(0.0, 1.0);
                                                let qx = seg.a.0 + t * dx;
                                                let qy = seg.a.1 + t * dy;
                                                (via.x - qx).powi(2) + (via.y - qy).powi(2)
                                            };
                                            if dist_sq < threshold_sq {
                                                eprintln!(
                                        "    via-on-track collision: {} via ({:.3},{:.3}) hits {} track",
                                        net, via.x, via.y, croute.net_name
                                    );
                                                return Some((
                                                    via.x,
                                                    via.y,
                                                    croute.net_name.clone(),
                                                    via_track_r + croute.width * 0.5 + 0.12,
                                                ));
                                            }
                                        }
                                    }
                                }
                                None
                            };

                        // Fix 3: Multi-candidate via retry. Each iteration blacklists
                        // the colliding position and re-routes; the new path may find
                        // a different via location OR hit a different collision.
                        // Accumulate blacklist obstacles and pop all of them at the end.
                        // Fix 4: Track collider-net names so ripup can prioritize them
                        // as blocker candidates.
                        const MAX_VIA_RETRIES: usize = 6;
                        if let Some((col_x0, col_y0, first_collider, col_r0)) = check_via_collisions(
                            &new_vias,
                            &config.pad_positions,
                            &committed_routes_snapshot,
                            net_name,
                        ) {
                            let mut initial_collisions: Vec<String> = Vec::new();
                            initial_collisions.push(first_collider);
                            let default_blacklist_r =
                                config.via_diameter / 2.0 + config.clearance + 0.1;
                            let mut pushed_blacklists: usize = 0;
                            let site_key = |x: f64, y: f64| -> (i64, i64) {
                                ((x * 10_000.0).round() as i64, (y * 10_000.0).round() as i64)
                            };
                            let mut seen_collision_sites = std::collections::HashSet::new();
                            seen_collision_sites.insert(site_key(col_x0, col_y0));

                            // First blacklist
                            obstacles.push(Obstacle {
                                x_min: col_x0 - col_r0.max(default_blacklist_r),
                                y_min: col_y0 - col_r0.max(default_blacklist_r),
                                x_max: col_x0 + col_r0.max(default_blacklist_r),
                                y_max: col_y0 + col_r0.max(default_blacklist_r),
                                net: "___blacklist___".to_string(),
                                layer: crate::obstacles::LAYER_ALL,
                            });
                            pushed_blacklists += 1;
                            eprintln!(
                                "    via collision retry 1: blacklisting ({:.3},{:.3}) for {}",
                                col_x0, col_y0, net_name
                            );

                            let mut branch_ok = false;
                            for retry_iter in 1..=MAX_VIA_RETRIES {
                                // RescueBudget: cap per-net via-collision-retry
                                // attempts across all passes within this ordering
                                // attempt. Prevents a stuck net (e.g. CSI_D1P)
                                // from consuming unlimited retries when its escape
                                // corridor is structurally blocked.
                                let net_retry_count = rescue_retries_per_net
                                    .entry(net_name.to_string())
                                    .or_insert(0);
                                if config.rescue_budget.max_per_net > 0
                                    && *net_retry_count >= config.rescue_budget.max_per_net
                                {
                                    eprintln!(
                                        "rescue: budget hit for {} after {} retries — adding to failed set",
                                        net_name, net_retry_count
                                    );
                                    if !ordering_rescue_budget_hits.contains(&net_name.to_string())
                                    {
                                        ordering_rescue_budget_hits.push(net_name.to_string());
                                    }
                                    break;
                                }
                                *net_retry_count += 1;
                                ordering_total_rescue_iters += 1;
                                // RescueBudget: max_total cap — abort rescue phase globally.
                                if config.rescue_budget.max_total > 0
                                    && ordering_total_rescue_iters >= config.rescue_budget.max_total
                                {
                                    eprintln!(
                                        "rescue: total budget {} reached — exiting rescue phase",
                                        config.rescue_budget.max_total
                                    );
                                    // Record the current net as a budget-cap victim so it is
                                    // visible in rescue_budget_hits (not just max_per_net hits).
                                    if !ordering_rescue_budget_hits.contains(&net_name.to_string())
                                    {
                                        ordering_rescue_budget_hits.push(net_name.to_string());
                                    }
                                    // Signal the outer per-net loop to stop so subsequent nets
                                    // don't each burn one wasted retry before seeing the cap.
                                    total_budget_exhausted = true;
                                    break;
                                }
                                let retry = route_one_net_3d_with_pair_reference(
                                    net_name,
                                    (src.x, src.y, src_layer),
                                    (tgt.x, tgt.y, tgt_layer),
                                    &obstacles,
                                    &config.stackup,
                                    effective_cost_model,
                                    net_trace_width,
                                    corner_inflate,
                                    false,
                                    false,
                                    Some(&congestion),
                                    p_fac,
                                    &committed_routes_snapshot,
                                    via_keepout_r,
                                    route_reference_bias,
                                );
                                let (retry_route, retry_vias) = match retry {
                                    Some(x) => x,
                                    None => break,
                                };
                                match check_via_collisions(
                                    &retry_vias,
                                    &config.pad_positions,
                                    &committed_routes_snapshot,
                                    net_name,
                                ) {
                                    None => {
                                        route3d = retry_route;
                                        new_vias = retry_vias;
                                        branch_ok = true;
                                        break;
                                    }
                                    Some((cx, cy, collider_net, reserve_r)) => {
                                        initial_collisions.push(collider_net.clone());
                                        if retry_iter == MAX_VIA_RETRIES {
                                            break;
                                        }
                                        if !seen_collision_sites.insert(site_key(cx, cy)) {
                                            eprintln!(
                                                "    via collision retry stalled for {} at ({:.3},{:.3}); site already blacklisted",
                                                net_name, cx, cy
                                            );
                                            break;
                                        }
                                        obstacles.push(Obstacle {
                                            x_min: cx - reserve_r.max(default_blacklist_r),
                                            y_min: cy - reserve_r.max(default_blacklist_r),
                                            x_max: cx + reserve_r.max(default_blacklist_r),
                                            y_max: cy + reserve_r.max(default_blacklist_r),
                                            net: "___blacklist___".to_string(),
                                            layer: crate::obstacles::LAYER_ALL,
                                        });
                                        pushed_blacklists += 1;
                                        eprintln!("    via collision retry {}: blacklisting ({:.3},{:.3}) for {} (collider={})",
                                    retry_iter + 1, cx, cy, net_name, collider_net);
                                    }
                                }
                            }
                            if !branch_ok {
                                if staged_guides_enabled {
                                    let mut source_candidates: Vec<(
                                        (f64, f64, u8),
                                        bool,
                                        bool,
                                        &'static str,
                                    )> = Vec::new();
                                    if has_escape_override {
                                        source_candidates.push((
                                            (src.x, src.y, src_layer),
                                            true,
                                            false,
                                            "locked-escape",
                                        ));
                                        source_candidates.push((
                                            (src.x, src.y, src_layer),
                                            false,
                                            false,
                                            "unlocked-escape",
                                        ));
                                        if let Some(stacked) = escape_stacked_to {
                                            source_candidates.push((
                                                (src.x, src.y, stacked),
                                                true,
                                                false,
                                                "stacked-escape",
                                            ));
                                        }
                                        let bga_src = &pins_orig[0];
                                        source_candidates.push((
                                            (bga_src.x, bga_src.y, pad_layer(bga_src)),
                                            false,
                                            true,
                                            "native-pad",
                                        ));
                                    } else {
                                        source_candidates.push((
                                            (src.x, src.y, src_layer),
                                            false,
                                            false,
                                            "coarse",
                                        ));
                                    }

                                    let mut seen_sources = std::collections::HashSet::new();
                                    for (guided_src, src_locked, suppress_fanout, mode) in
                                        source_candidates
                                    {
                                        let source_key = (
                                            (guided_src.0 * 10_000.0).round() as i64,
                                            (guided_src.1 * 10_000.0).round() as i64,
                                            guided_src.2,
                                            src_locked,
                                        );
                                        if !seen_sources.insert(source_key) {
                                            continue;
                                        }

                                        let guide_candidates = build_coarse_branch_guides(
                                            net_name,
                                            guided_src,
                                            (tgt.x, tgt.y, tgt_layer),
                                            &obstacles,
                                            &config.stackup,
                                            Some(&congestion),
                                            p_fac,
                                        );
                                        let Some((guided_route, guided_vias)) =
                                            attempt_branch_guided_route(
                                                net_name,
                                                guided_src,
                                                (tgt.x, tgt.y, tgt_layer),
                                                &guide_candidates,
                                                &obstacles,
                                                &config.stackup,
                                                effective_cost_model,
                                                net_trace_width,
                                                corner_inflate,
                                                src_locked,
                                                false,
                                                Some(&congestion),
                                                p_fac,
                                                &committed_routes_snapshot,
                                                via_keepout_r,
                                            )
                                        else {
                                            continue;
                                        };

                                        match check_via_collisions(
                                            &guided_vias,
                                            &config.pad_positions,
                                            &committed_routes_snapshot,
                                            net_name,
                                        ) {
                                            None => {
                                                eprintln!(
                                                    "    via collision rescue: {} guided {} after {} blacklist site(s)",
                                                    net_name, mode, pushed_blacklists
                                                );
                                                route3d = guided_route;
                                                new_vias = guided_vias;
                                                if suppress_fanout {
                                                    pass_local_suppressed.insert(net_name.clone());
                                                } else if has_escape_override {
                                                    pass_local_suppressed.remove(net_name);
                                                }
                                                branch_ok = true;
                                                break;
                                            }
                                            Some((cx, cy, collider_net, _reserve_r)) => {
                                                initial_collisions.push(collider_net.clone());
                                                eprintln!(
                                                    "    via collision rescue rejected: {} guided {} still hits {} at ({:.3},{:.3})",
                                                    net_name, mode, collider_net, cx, cy
                                                );
                                            }
                                        }
                                    }
                                }
                            }

                            // Pop ALL blacklist obstacles we pushed.
                            for _ in 0..pushed_blacklists {
                                obstacles.pop();
                            }

                            if !branch_ok {
                                eprintln!("    via collision retry exhausted after {} attempts for {} (colliders: {:?})",
                            pushed_blacklists, net_name, initial_collisions);
                                // Fix 4: record the blocker candidates for ripup
                                for c in &initial_collisions {
                                    if !net_via_collision_nets.contains(c) {
                                        net_via_collision_nets.push(c.clone());
                                    }
                                }
                                if has_escape_override {
                                    pass_local_suppressed.remove(net_name);
                                }
                                branches_failed += 1;
                                continue;
                            }
                            // Branch succeeded — still record the colliders we saw (ripup
                            // may benefit from this info if this net later becomes stale).
                            for c in &initial_collisions {
                                if !net_via_collision_nets.contains(c) {
                                    net_via_collision_nets.push(c.clone());
                                }
                            }
                        }
                    }

                    // Accumulate segments for this net's cumulative Route3D (used by
                    // diff pair offset_twin against P nets with chained pin pairs).
                    net_route3d_width = route3d.width;
                    net_route3d_segments.extend(route3d.segments.iter().cloned());

                    // Convert Route3D → one RouteResult per consecutive same-layer
                    // run of segments. A path that changes layers N times produces
                    // N+1 RouteResults; the via points between them are emitted
                    // separately.
                    net_routes.extend(route3d_to_results(&route3d, net_name, &layer_name));

                    // Convert Via → ViaResult. Normalise (from, to) so from_layer ≤
                    // to_layer (matches the old engine's convention for through
                    // vias).
                    for via in &new_vias {
                        let from_name = layer_name(via.from_layer);
                        let to_name = layer_name(via.to_layer);
                        let (l1, l2) = if via.from_layer <= via.to_layer {
                            (from_name, to_name)
                        } else {
                            (to_name, from_name)
                        };
                        let lo = via.from_layer.min(via.to_layer);
                        let hi = via.from_layer.max(via.to_layer);
                        let (diameter, drill, _, _) =
                            crate::layer_transition_vias::pick_padstack_for_span(
                                &config.stackup,
                                lo,
                                hi,
                                config.via_diameter,
                                config.via_drill,
                            )
                            .unwrap_or((
                                config.via_diameter,
                                config.via_drill,
                                l1.clone(),
                                l2.clone(),
                            ));
                        net_vias.push(ViaResult {
                            net_name: net_name.clone(),
                            x: via.x,
                            y: via.y,
                            diameter,
                            drill,
                            layers: (l1, l2),
                        });
                        // Vias are all-layer obstacles for subsequent nets.
                        net_obstacles.push(Obstacle {
                            x_min: via.x - via_r,
                            y_min: via.y - via_r,
                            x_max: via.x + via_r,
                            y_max: via.y + via_r,
                            net: net_name.clone(),
                            layer: crate::obstacles::LAYER_ALL,
                        });
                    }

                    // Add all routed segments as per-layer obstacles so later nets
                    // don't cross this one. SKIPPED in soft-obstacle mode (the
                    // congestion.charge() call below prices these cells; A* pays
                    // soft cost via cost_at(p_fac)). The hardening pass at the
                    // end of the soft loop re-enables hard obstacles to enforce
                    // physical no-overlap.
                    if !pass_uses_soft_obstacles {
                        for seg in &route3d.segments {
                            net_obstacles.push(Obstacle::from_segment(
                                seg.a.0,
                                seg.a.1,
                                seg.b.0,
                                seg.b.1,
                                net_trace_inflate,
                                net_name,
                                if (seg.layer as usize) < config.stackup.num_layers {
                                    seg.layer
                                } else {
                                    crate::obstacles::LAYER_ALL
                                },
                            ));
                        }
                    }

                    // Branch succeeded — all per-branch accumulator writes above
                    // have completed.
                    branches_routed += 1;
                }

                // Phase 4 per-branch commit semantics:
                //   0 routed, ≥1 failed → full failure, drop partial artefacts.
                //   ≥1 routed, ≥1 failed → partial success: commit what routed AND
                //       flag net in `failed` so later passes boost it for rip-up.
                //   ≥1 routed, 0 failed → full success (today's behaviour).
                if branches_failed > 0 && branches_routed == 0 {
                    failed.push(net_name.clone());
                    event_records.push(RoutingEventRecord {
                        net_name: net_name.clone(),
                        kind: RoutingEventKind::MainRouteFailed,
                        stage: format!("pathfinder.order{:02}.pass{:02}", ordering_attempt, pass),
                        detail: format!("all {} branch(es) failed to route", branches_failed),
                        location: pins
                            .first()
                            .map(|point| (point.x, point.y, point.layer.unwrap_or(255))),
                        blockers: via_conflicts.get(net_name).cloned().unwrap_or_default(),
                    });
                    continue;
                }
                if branches_failed > 0 {
                    failed.push(net_name.clone());
                    event_records.push(RoutingEventRecord {
                        net_name: net_name.clone(),
                        kind: RoutingEventKind::PartialRouteFailed,
                        stage: format!("pathfinder.order{:02}.pass{:02}", ordering_attempt, pass),
                        detail: format!(
                            "{} branch(es) routed, {} branch(es) failed",
                            branches_routed, branches_failed
                        ),
                        location: pins
                            .first()
                            .map(|point| (point.x, point.y, point.layer.unwrap_or(255))),
                        blockers: via_conflicts.get(net_name).cloned().unwrap_or_default(),
                    });
                }

                // Per-net layer-transition via patch.
                //
                // ROOT CAUSE (from investigation 2026-04-28): when the
                // pad-extraction pipeline returns no entries for a net,
                // `route_design_v2_with_debug` falls back to
                // `collect_net_pins(design)` which emits footprint
                // **origins** (component centroids) as Point::new(x, y)
                // with layer = None.  pad_layer() then returns 255 (all
                // layers), so `pad_layers(255)` expands to every signal
                // layer and the per-edge A* picks an independent layer at
                // each pin.  Two MST edges that share an intermediate pin
                // can therefore exit/enter that pin on DIFFERENT signal
                // layers without either edge's path emitting the via that
                // would connect them — `path_to_route` only emits vias
                // for layer transitions WITHIN a single A* path, never at
                // pair boundaries.  The committed segments end up touching
                // at the same XY on different layers but the per-net
                // Vec<Via> has no entry there; KiCad DRC reports the two
                // copper stubs as unconnected.
                //
                // Defensive fix: scan the just-aggregated per-net routes
                // and inject vias at any (xy) where two endpoints touch
                // on different signal layers but no via exists.  Mirrors
                // the post-route validator (`add_missing_layer_transition_vias`)
                // but applied early so subsequent nets see the patched
                // vias as obstacles and the post-route pass becomes a
                // no-op assertion rather than load-bearing.
                let pre_patch_via_count = net_vias.len();
                add_missing_layer_transition_vias(&net_routes, &mut net_vias, config);
                if net_vias.len() > pre_patch_via_count {
                    let via_r_default = via_r;
                    for via in &net_vias[pre_patch_via_count..] {
                        let r = (via.diameter * 0.5 + config.clearance).max(via_r_default);
                        net_obstacles.push(Obstacle {
                            x_min: via.x - r,
                            y_min: via.y - r,
                            x_max: via.x + r,
                            y_max: via.y + r,
                            net: net_name.clone(),
                            layer: crate::obstacles::LAYER_ALL,
                        });
                    }
                    eprintln!(
                        "  pair-boundary patch: {} added {} via(s) at MST pin junctions",
                        net_name,
                        net_vias.len() - pre_patch_via_count
                    );
                }

                // Commit this net's artefacts (full or partial).
                routes.append(&mut net_routes);
                vias.append(&mut net_vias);
                for obs in net_obstacles {
                    obstacles.push(obs);
                }

                // Charge congestion with this net's cumulative Route3D so later nets
                // in the same pass see its cells as congested.
                if !net_route3d_segments.is_empty() {
                    let committed = Route3D {
                        net_name: net_name.clone(),
                        segments: net_route3d_segments.clone(),
                        width: net_route3d_width,
                    };
                    congestion.charge(&committed);
                    pass_committed_routes.insert(net_name.clone(), committed);
                    // Track full soft-pass success for hardening-pass ordering.
                    // Partial routes still need hardening priority because they
                    // already proved at least one branch had poor access.
                    if pass_uses_soft_obstacles && branches_failed == 0 {
                        *net_soft_successes.entry(net_name.clone()).or_insert(0) += 1;
                    }
                }

                // Phase 8 + #4: if this was a diff pair P net, stash both the
                // cumulative Route3D and the emitted ViaResults so the N
                // partner can offset_twin against the full P geometry.
                if diff_pair_p_nets.contains(net_name) && !net_route3d_segments.is_empty() {
                    routed_p_nets.insert(
                        net_name.clone(),
                        (
                            Route3D {
                                net_name: net_name.clone(),
                                segments: net_route3d_segments,
                                width: net_route3d_width,
                            },
                            net_vias.clone(),
                        ),
                    );
                }

                // Fix 4: Record any via-collision blockers observed while routing
                // this net. If this net later ends up in `failed`, ripup will try
                // these nets as PRIORITY blocker candidates. Merge with any prior
                // entries from earlier passes.
                if !net_via_collision_nets.is_empty() {
                    let entry = via_conflicts
                        .entry(net_name.clone())
                        .or_insert_with(Vec::new);
                    for c in net_via_collision_nets.drain(..) {
                        if !entry.contains(&c) {
                            entry.push(c);
                        }
                    }
                }

                // RescueBudget: if max_total fired during via-collision retries for
                // this net, stop iterating over further nets in this pass so they
                // don't each burn one wasted rescue cycle before seeing the cap.
                if total_budget_exhausted {
                    break;
                }
            }

            // Pathfinder pass convergence check.
            let overuse_count = congestion.total_overuse();
            // DRC-proxy score: count pairwise geometric conflicts between
            // committed routes and committed vias. This is the near-miss
            // geometry the actual DRC checker will catch, unlike the coarse
            // congestion-cell `overuse_count` that fires on harmless pad
            // coincidences as well as real shorts.
            let mut routes_this_pass: Vec<Route3D> =
                pass_committed_routes.values().cloned().collect();
            routes_this_pass.sort_by(|a, b| a.net_name.cmp(&b.net_name));
            let mut conflict_vias: Vec<crate::congestion::ConflictVia> =
                Vec::with_capacity(vias.len());
            for v in &vias {
                let (from_l, to_l) = (layer_index_of(&v.layers.0), layer_index_of(&v.layers.1));
                conflict_vias.push(crate::congestion::ConflictVia {
                    net_name: v.net_name.clone(),
                    x: v.x,
                    y: v.y,
                    pad_radius: v.diameter * 0.5,
                    from_layer: from_l,
                    to_layer: to_l,
                });
            }
            let drc_conflicts = crate::congestion::count_drc_conflicts(
                &routes_this_pass,
                &conflict_vias,
                config.clearance,
            );
            let force_hardening_best = std::env::var("ROUTER_FORCE_HARDENING_BEST")
                .map(|value| value != "0")
                .unwrap_or(true);
            let score = route_pass_selection_score(failed.len(), drc_conflicts);
            eprintln!(
            "  pathfinder pass {}: overuse_cells={} drc_conflicts={} routed={} failed={} score={}",
            pass, overuse_count, drc_conflicts, pass_committed_routes.len(), failed.len(), score
        );

            let routability_score = route_pass_selection_score(failed.len(), drc_conflicts);
            if pass_uses_soft_obstacles && routability_score < best_soft_score_for_hardening {
                best_soft_score_for_hardening = routability_score;
                best_soft_committed_routes_for_hardening = pass_committed_routes.clone();
            }

            let pick_this = if soft_obstacles && force_hardening_best {
                is_hardening_pass
            } else {
                score < best_score
            };
            if pick_this {
                best_score = score;
                best_pass_index = pass;
                best_routes = routes.clone();
                best_vias = vias.clone();
                best_failed = failed.clone();
                best_suppressed = pass_local_suppressed.clone();
                best_committed_routes = pass_committed_routes.clone();
            }

            if drc_conflicts == 0 && failed.is_empty() {
                eprintln!("  pathfinder converged at pass {}", pass);
                pathfinder_converged = true;
                break;
            }

            let improved = prev_score.map_or(true, |prev| score < prev);
            prev_score = Some(score);
            if !improved {
                no_improvement_count += 1;
                if no_improvement_count >= NO_IMPROVEMENT_LIMIT {
                    eprintln!(
                        "  pathfinder no improvement for {} passes, exiting at pass {}",
                        NO_IMPROVEMENT_LIMIT, pass
                    );
                    break;
                }
            } else {
                no_improvement_count = 0;
            }

            congestion.update_history(HIST_FAC);
            p_fac *= negotiation_multiplier;
        } // end pathfinder pass loop

        let _ = pathfinder_converged;

        // Restore the best-so-far snapshot. This guards against the final pass
        // being worse than an earlier one (can happen if p_fac grows large enough
        // to block a previously-working route).
        if best_score < usize::MAX {
            eprintln!(
                "  pathfinder selecting best pass {} (score={})",
                best_pass_index, best_score
            );
            routes = best_routes;
            vias = best_vias;
            failed = best_failed;
            pass_local_suppressed = best_suppressed;
        }

        // Track best across ordering attempts
        let ordering_score = failed.len() * 10_000 + best_score.min(9_999);
        eprintln!(
            "  ordering attempt {}: {} routed, {} failed, score {}",
            ordering_attempt,
            routes.len(),
            failed.len(),
            ordering_score
        );
        if ordering_score < best_overall_score {
            best_overall_score = ordering_score;
            best_overall_routes = routes.clone();
            best_overall_vias = vias.clone();
            best_overall_failed = failed.clone();
            best_overall_committed = best_committed_routes.clone();
            best_overall_suppressed = pass_local_suppressed.clone();
            last_pass_index = pathfinder_last_pass_index;
        }

        // Early exit if perfect
        if failed.is_empty() && best_score == 0 {
            eprintln!(
                "  ordering attempt {} is perfect, stopping early",
                ordering_attempt
            );
            // Merge budget hits from this (winning) ordering attempt.
            for hit in &ordering_rescue_budget_hits {
                if !all_rescue_budget_hits.contains(hit) {
                    all_rescue_budget_hits.push(hit.clone());
                }
            }
            break;
        }
        // Merge budget hits from this ordering attempt into the global set.
        for hit in &ordering_rescue_budget_hits {
            if !all_rescue_budget_hits.contains(hit) {
                all_rescue_budget_hits.push(hit.clone());
            }
        }
    } // end ordering attempt loop

    // Use the best ordering's result
    routes = best_overall_routes;
    vias = best_overall_vias;
    failed = best_overall_failed;
    best_committed_routes = best_overall_committed;
    pass_local_suppressed = best_overall_suppressed;
    // Restore original ordering for ripup phase pin lookups
    ordered_pins = base_ordered_pins;

    // ====================================================================
    // Iterative rip-up-reroute convergence. Each iteration tries to recover
    // still-failed nets by rip-and-reroute of blockers. With soft obstacles
    // (Phase 3) + per-branch commit (Phase 4), each iteration is bounded;
    // we exit early when nothing is recoverable or everything is done.
    // ====================================================================
    const MAX_RIPUP_ITERATIONS: usize = 6;
    eprintln!(
        "  ripup check: failed={} committed_routes={}",
        failed.len(),
        best_committed_routes.len()
    );
    let mut blocker_oracle =
        crate::blocker_oracle::BlockerOracle::from_event_records(&event_records);
    let mut total_recovered: usize = 0;
    for ripup_iter in 0..MAX_RIPUP_ITERATIONS {
        if failed.is_empty() {
            eprintln!("  ripup iter {}: all nets routed, stopping", ripup_iter);
            break;
        }
        eprintln!(
            "  ripup iter {}: {} failed nets to recover",
            ripup_iter,
            failed.len()
        );
        let ripup_result = targeted_ripup_phase(
            &failed,
            &mut best_committed_routes,
            &ordered_pins,
            &initial_obstacles_vec,
            config,
            escape_overrides,
            &bga_cost_model,
            corner_inflate,
            via_r,
            &effective_trace_width,
            &effective_trace_inflate,
            &layer_name,
            &via_conflicts,
            &blocker_oracle,
            ripup_iter,
        );
        for record in ripup_result.event_records.iter().cloned() {
            blocker_oracle.record_event(&record);
            event_records.push(record);
        }

        if ripup_result.recovered == 0 {
            eprintln!("  ripup iter {}: no nets recovered, stopping", ripup_iter);
            break;
        }
        total_recovered += ripup_result.recovered;

        // Rebuild routes/vias from the updated committed routes map.
        // (This block is the same logic as the old single-shot rebuild.)
        let mut new_routes: Vec<RouteResult> = Vec::new();
        let mut new_vias: Vec<ViaResult> = Vec::new();
        let committed_nets: std::collections::HashSet<String> =
            best_committed_routes.keys().cloned().collect();
        let mut committed_sorted: Vec<_> = best_committed_routes.iter().collect();
        committed_sorted.sort_by(|a, b| a.0.cmp(b.0));
        for (net_name, route3d) in committed_sorted {
            new_routes.extend(route3d_to_results(route3d, net_name, &layer_name));
        }
        for v in &vias {
            if !ripup_result.touched_nets.contains(&v.net_name) {
                new_vias.push(v.clone());
            }
        }
        for v in &ripup_result.new_vias {
            new_vias.push(v.clone());
        }
        for r in &routes {
            if !committed_nets.contains(&r.net_name)
                && !ripup_result.touched_nets.contains(&r.net_name)
            {
                new_routes.push(r.clone());
            }
        }
        routes = new_routes;
        vias = new_vias;
        failed = ripup_result.still_failed;

        eprintln!(
            "  ripup iter {} complete: recovered={} still_failed={}",
            ripup_iter,
            ripup_result.recovered,
            failed.len()
        );
    }
    if total_recovered > 0 {
        eprintln!(
            "  ripup TOTAL: {} recovered across {} iters, {} still failed",
            total_recovered,
            MAX_RIPUP_ITERATIONS,
            failed.len()
        );
    }

    if !failed.is_empty() && !config.diff_pairs.is_empty() {
        eprintln!(
            "  diff-pair rescue: attempting {} failed net(s) against declared pairs",
            failed.len()
        );
        let rescue_result = diff_pair_transaction_rescue_phase(
            &failed,
            &mut best_committed_routes,
            &ordered_pins,
            &initial_obstacles_vec,
            config,
            escape_overrides,
            &bga_cost_model,
            corner_inflate,
            &effective_trace_width,
            &effective_trace_inflate,
            &layer_name,
            &event_records,
            &blocker_oracle,
            &via_conflicts,
        );
        for record in rescue_result.event_records.iter().cloned() {
            blocker_oracle.record_event(&record);
            event_records.push(record);
        }
        if rescue_result.recovered > 0 {
            let mut new_routes: Vec<RouteResult> = Vec::new();
            let mut new_vias: Vec<ViaResult> = Vec::new();
            let committed_nets: std::collections::HashSet<String> =
                best_committed_routes.keys().cloned().collect();
            let mut committed_sorted: Vec<_> = best_committed_routes.iter().collect();
            committed_sorted.sort_by(|a, b| a.0.cmp(b.0));
            for (net_name, route3d) in committed_sorted {
                new_routes.extend(route3d_to_results(route3d, net_name, &layer_name));
            }
            for v in &vias {
                if !rescue_result.touched_nets.contains(&v.net_name) {
                    new_vias.push(v.clone());
                }
            }
            new_vias.extend(rescue_result.new_vias.iter().cloned());
            for r in &routes {
                if !committed_nets.contains(&r.net_name)
                    && !rescue_result.touched_nets.contains(&r.net_name)
                {
                    new_routes.push(r.clone());
                }
            }
            routes = new_routes;
            vias = new_vias;
            failed = rescue_result.still_failed;
            eprintln!(
                "  diff-pair rescue: recovered={} still_failed={}",
                rescue_result.recovered,
                failed.len()
            );
        } else {
            eprintln!("  diff-pair rescue: no pairs recovered");
        }
    }

    // Propagate any pass-local suppressed fanout nets to the caller's set.
    if let Some(set) = suppressed_fanout {
        for name in pass_local_suppressed.iter() {
            set.insert(name.clone());
        }
    }

    if !config.diff_pairs.is_empty() {
        eprintln!(
            "  Diff pairs: {} coupled-A* pairs, {} twins accepted, {} fell back to A*, {} coupling-biased branches",
            diff_pair_coupled_count,
            diff_pair_twin_count,
            diff_pair_fallback_count,
            diff_pair_coupling_count
        );
    }
    if staged_guides_enabled {
        eprintln!(
            "  Coarse guides: {} guide-first attempts, {} routed branches, {} generic fallback attempts, {} recovered branches, {} cached branch plans",
            guide_first_attempts,
            guide_first_successes,
            generic_guide_attempts,
            generic_guide_successes,
            branch_guide_cache.len()
        );
    }
    if let Some(debug_dir) = debug_dir {
        if !guide_records.is_empty() {
            if let Err(err) = std::fs::create_dir_all(debug_dir) {
                eprintln!(
                    "  guide telemetry: could not create {:?}: {}",
                    debug_dir, err
                );
            } else {
                let payload = serde_json::json!({
                    "guide_first_attempts": guide_first_attempts,
                    "guide_first_successes": guide_first_successes,
                    "generic_fallback_attempts": generic_guide_attempts,
                    "generic_fallback_successes": generic_guide_successes,
                    "cached_branch_plans": branch_guide_cache.len(),
                    "records": guide_records,
                });
                let path = debug_dir.join("route-guides.json");
                match serde_json::to_string_pretty(&payload) {
                    Ok(json) => {
                        if let Err(err) = std::fs::write(&path, json) {
                            eprintln!("  guide telemetry: could not write {:?}: {}", path, err);
                        }
                    }
                    Err(err) => {
                        eprintln!("  guide telemetry: could not serialize: {}", err);
                    }
                }
            }
        }
    }

    // Post-route dangling-track prune. Defensive cleanup for stranded
    // segments that ripup left behind: tracks whose free end doesn't
    // terminate at a pad or via on the same net. Runs after the last
    // hardening pass / via validator / diff-pair rescue and before any
    // kicad_pcb emission. See `crates/router/src/dangling_prune.rs`.
    let dangling_pruned =
        crate::dangling_prune::prune_dangling_tracks(&mut routes, &vias, &ordered_pins);
    if dangling_pruned > 0 {
        eprintln!(
            "  dangling-track prune: removed {} stranded segment(s)",
            dangling_pruned
        );
    }

    let mut result = RoutingResult {
        routes,
        vias,
        failed,
        iterations: last_pass_index + 1,
        fragment_index: NetFragmentIndex::default(),
        event_records,
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: all_rescue_budget_hits,
    };
    result.canonicalize_vias(config);
    result.dedup_vias_against_pth_and_clusters(config);
    result.refresh_fragment_index(config);
    result.rebuild_blocker_oracle_from_failures();
    result
}
