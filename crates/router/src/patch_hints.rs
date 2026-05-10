//! Guided + direct patch passes — post-routing helpers that fix failed
//! nets by stitching across the gap with extra geometry from
//! orchestrator-supplied hints, rather than re-running A*.
//!
//! - **Guided patch**: bridges across a gap by routing to/from manually
//!   identified guide points (e.g. an anchor pad), with optional
//!   debug visualization and synthetic-anchor handling.
//! - **Direct patch**: stitches across with offset traces and via
//!   handoffs, picking endpoints from existing committed vias when
//!   possible.
//!
//! The pipeline orchestrator calls `apply_guided_patch_hints` and
//! `apply_direct_patch_hints` between routing rounds when the previous
//! round left specific nets unrouted with hints attached.

use crate::collision_sweeps::*;
use crate::net_component_patch::{
    apply_net_component_patch_hints_excluding_with_physical_layers, build_net_patch_components,
    detailed_eco_max_blockers, detailed_eco_reroutable_net, detailed_eco_router_enabled,
    direct_patch_endpoints_joined, direct_patch_synthetic_endpoints_present,
};
use crate::obstacles::LayeredObstacles;
use crate::rescue::*;
use crate::router::{
    build_rescue_obstacles_with_physical_layers, committed_routes_from_result,
    effective_trace_width_for_net, extend_route_results_from_route3d, guided_dist_2d,
    project_point_onto_segment, remove_net_geometry, rescue_geometry_validation_enabled,
    route_one_net_3d, route_one_net_3d_with_locks, signal_layer_index, DirectPatchHint,
    GuidedRescueHint, GuidedRescueTargetKind, NetComponentPatchHint, NetFragmentIndex, RouteResult,
    RoutingConfig, RoutingResult, ViaResult,
};
use crate::routing_types::is_power_net;

#[derive(Debug, Clone, Copy)]
pub(crate) struct GuidedBridgeCandidate {
    pub(crate) kind_penalty: u8,
    pub(crate) target_error: f64,
    pub(crate) anchor_distance: f64,
    pub(crate) target: (f64, f64, u8),
    pub(crate) label: &'static str,
}

pub(crate) fn push_guided_bridge_candidate(
    candidates: &mut Vec<GuidedBridgeCandidate>,
    hint: &GuidedRescueHint,
    candidate_kind: GuidedRescueTargetKind,
    point: (f64, f64, u8),
    label: &'static str,
    max_target_error_mm: f64,
) {
    let anchor_distance = guided_dist_2d((point.0, point.1), (hint.anchor.0, hint.anchor.1));
    if anchor_distance < 1e-6 {
        return;
    }
    let target_error = hint
        .target
        .map(|target| guided_dist_2d((point.0, point.1), target))
        .unwrap_or(anchor_distance);
    let kind_penalty = if candidate_kind == hint.target_kind {
        0
    } else {
        1
    };
    let allowed_target_error = if kind_penalty == 0 {
        max_target_error_mm
    } else {
        max_target_error_mm + 1.5
    };
    let target_match = hint.target.is_some() && target_error <= allowed_target_error;
    if hint.target.is_some() && !target_match {
        return;
    }
    // Two repair modes:
    // 1. local stitch/bridge: candidate must stay near the failed anchor pad.
    // 2. exact endpoint reconnect: if a fragment matches the DRC target closely,
    //    allow it even when the anchor is far away (e.g. connector pad → BGA escape via).
    // Synthetic track/via anchors are already fragment-local, so keep them local
    // even when the target matches exactly; otherwise they turn into long ad hoc reroutes.
    if anchor_distance > hint.max_distance_mm
        && (!target_match || guided_hint_has_synthetic_anchor(hint))
    {
        return;
    }
    candidates.push(GuidedBridgeCandidate {
        kind_penalty,
        target_error,
        anchor_distance,
        target: point,
        label,
    });
}

pub(crate) fn collect_guided_bridge_candidates(
    net_name: &str,
    hint: &GuidedRescueHint,
    result: &RoutingResult,
    config: &RoutingConfig,
) -> Vec<GuidedBridgeCandidate> {
    const COORD_QUANT: f64 = 10_000.0;
    const MAX_TARGET_ERROR_MM: f64 = 2.5;

    let mut candidates: Vec<GuidedBridgeCandidate> = Vec::new();

    let owned_index;
    let fragment_index = if result.fragment_index.is_empty() {
        owned_index = NetFragmentIndex::from_routing_result(result, config);
        &owned_index
    } else {
        &result.fragment_index
    };

    if let Some(fragments) = fragment_index.by_net.get(net_name) {
        for fragment in &fragments.points {
            push_guided_bridge_candidate(
                &mut candidates,
                hint,
                fragment.kind,
                fragment.point,
                fragment.label,
                MAX_TARGET_ERROR_MM,
            );
        }

        for segment in &fragments.segments {
            if let Some(target) = hint
                .target
                .and_then(|target| project_point_onto_segment(target, segment.a, segment.b))
            {
                push_guided_bridge_candidate(
                    &mut candidates,
                    hint,
                    GuidedRescueTargetKind::Track,
                    (target.0, target.1, segment.layer),
                    "track-proj",
                    MAX_TARGET_ERROR_MM,
                );
            }
            if let Some(anchor_proj) =
                project_point_onto_segment((hint.anchor.0, hint.anchor.1), segment.a, segment.b)
            {
                push_guided_bridge_candidate(
                    &mut candidates,
                    hint,
                    GuidedRescueTargetKind::Track,
                    (anchor_proj.0, anchor_proj.1, segment.layer),
                    "track-proj",
                    MAX_TARGET_ERROR_MM,
                );
            }
        }
    }

    let mut seen = std::collections::HashSet::new();
    candidates.retain(|candidate| {
        seen.insert((
            (candidate.target.0 * COORD_QUANT).round() as i64,
            (candidate.target.1 * COORD_QUANT).round() as i64,
            candidate.target.2,
            candidate.label,
        ))
    });
    candidates.sort_by(|a, b| {
        a.kind_penalty
            .cmp(&b.kind_penalty)
            .then(
                a.target_error
                    .partial_cmp(&b.target_error)
                    .unwrap_or(std::cmp::Ordering::Equal),
            )
            .then(
                a.anchor_distance
                    .partial_cmp(&b.anchor_distance)
                    .unwrap_or(std::cmp::Ordering::Equal),
            )
    });
    candidates
}

pub(crate) fn guided_patch_debug_enabled() -> bool {
    std::env::var("GUIDED_PATCH_DEBUG")
        .map(|value| value != "0")
        .unwrap_or(false)
}

pub(crate) fn auto_component_patch_enabled() -> bool {
    std::env::var("KVM_AUTO_COMPONENT_PATCH")
        .map(|value| value != "0")
        .unwrap_or(true)
}

pub(crate) fn component_patch_allow_proxy_conflict_increase() -> bool {
    std::env::var("KVM_COMPONENT_PATCH_ALLOW_PROXY_CONFLICT_INCREASE")
        .map(|value| value != "0")
        .unwrap_or(false)
}

pub(crate) fn guided_hint_has_synthetic_anchor(hint: &GuidedRescueHint) -> bool {
    hint.anchor_ref.starts_with("track@") || hint.anchor_ref.starts_with("via@")
}

pub(crate) fn guided_hint_eligible_for_rescue(hint: &GuidedRescueHint) -> bool {
    !guided_hint_has_synthetic_anchor(hint)
}

pub(crate) fn attempt_guided_rescue(
    net_name: &str,
    hints: &[GuidedRescueHint],
    result: &RoutingResult,
    obstacles: &LayeredObstacles,
    config: &RoutingConfig,
) -> Option<(Vec<RouteResult>, Vec<ViaResult>)> {
    const MAX_CANDIDATES: usize = 6;
    let debug = guided_patch_debug_enabled();
    let committed_routes = committed_routes_from_result(result, config, net_name);
    let via_keepout = config.via_diameter * 0.5 + config.clearance;
    let trace_width = effective_trace_width_for_net(config, net_name);

    for hint in hints {
        let candidates = collect_guided_bridge_candidates(net_name, hint, result, config);
        if debug {
            let preview = candidates
                .iter()
                .take(3)
                .map(|candidate| {
                    format!(
                        "{}:{:.2}/{:.2}@L{}",
                        candidate.label,
                        candidate.target_error,
                        candidate.anchor_distance,
                        candidate.target.2
                    )
                })
                .collect::<Vec<_>>()
                .join(", ");
            eprintln!(
                "  guided-debug: {} {}.{} {} candidate(s) [{}]",
                net_name,
                hint.anchor_ref,
                hint.anchor_pad,
                candidates.len(),
                preview
            );
        }
        for candidate in candidates.into_iter().take(MAX_CANDIDATES) {
            let routed = route_one_net_3d_with_locks(
                net_name,
                hint.anchor,
                candidate.target,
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
            );
            let Some((route3d, vias)) = routed else {
                continue;
            };
            let mut route_results = Vec::new();
            let mut via_results = Vec::new();
            extend_route_results_from_route3d(
                net_name,
                &route3d,
                &vias,
                config,
                &mut route_results,
                &mut via_results,
            );
            if route_results.is_empty() {
                continue;
            }
            if let Some(reason) = rescue_geometry_validation_enabled()
                .then(|| candidate_geometry_collision(&route_results, &via_results, result, config))
                .flatten()
            {
                if debug {
                    eprintln!(
                        "  guided-debug: {} candidate rejected by geometry validation: {}",
                        net_name, reason
                    );
                }
                continue;
            }
            eprintln!(
                "  rescue: {} guided {} bridge from {} pad {} to {} (target {:.2} mm, anchor {:.2} mm)",
                net_name,
                match hint.target_kind {
                    GuidedRescueTargetKind::Via => "pad→via",
                    GuidedRescueTargetKind::Track => "pad→track",
                },
                hint.anchor_ref,
                hint.anchor_pad,
                candidate.label,
                candidate.target_error,
                candidate.anchor_distance,
            );
            return Some((route_results, via_results));
        }
        if debug {
            eprintln!(
                "  guided-debug: {} {}.{} had candidates but no successful local route",
                net_name, hint.anchor_ref, hint.anchor_pad
            );
        }
    }
    None
}

pub(crate) fn run_guided_patch_pass(
    result: &mut RoutingResult,
    all_layers: &[String],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) -> usize {
    if config.guided_rescue_hints.is_empty() {
        return 0;
    }
    result.refresh_fragment_index(config);

    const PATCH_CLEARANCE: f64 = 0.05;
    const MAX_PATCHES_PER_NET: usize = 2;
    const TARGET_QUANT: f64 = 10_000.0;

    let mut hints = config.guided_rescue_hints.clone();
    let debug = guided_patch_debug_enabled();
    hints.sort_by(|a, b| {
        a.net_name
            .cmp(&b.net_name)
            .then(a.anchor_ref.cmp(&b.anchor_ref))
            .then(a.anchor_pad.cmp(&b.anchor_pad))
            .then_with(|| match (a.target_kind, b.target_kind) {
                (GuidedRescueTargetKind::Via, GuidedRescueTargetKind::Track) => {
                    std::cmp::Ordering::Less
                }
                (GuidedRescueTargetKind::Track, GuidedRescueTargetKind::Via) => {
                    std::cmp::Ordering::Greater
                }
                _ => std::cmp::Ordering::Equal,
            })
    });
    if debug {
        eprintln!(
            "  guided-debug: patch pass starting with {} hint(s)",
            hints.len()
        );
    }

    let mut applied = 0usize;
    let mut patches_per_net: std::collections::HashMap<String, usize> =
        std::collections::HashMap::new();
    let mut seen = std::collections::HashSet::new();

    for hint in hints {
        let key = (
            hint.net_name.clone(),
            hint.anchor_ref.clone(),
            hint.anchor_pad.clone(),
            hint.target_kind,
            hint.target
                .map(|target| (target.0 * TARGET_QUANT).round() as i64)
                .unwrap_or(0),
            hint.target
                .map(|target| (target.1 * TARGET_QUANT).round() as i64)
                .unwrap_or(0),
        );
        if !seen.insert(key) {
            continue;
        }
        let max_patches_for_net = if guided_hint_eligible_for_rescue(&hint) {
            MAX_PATCHES_PER_NET
        } else {
            1
        };
        if patches_per_net.get(&hint.net_name).copied().unwrap_or(0) >= max_patches_for_net {
            continue;
        }

        let physical_layers = (!all_layers.is_empty()).then_some(all_layers);
        let obstacles = build_rescue_obstacles_with_physical_layers(
            &hint.net_name,
            result,
            pad_pos,
            config,
            PATCH_CLEARANCE,
            physical_layers,
        );
        if let Some((net_routes, net_vias)) = attempt_guided_rescue(
            hint.net_name.as_str(),
            std::slice::from_ref(&hint),
            result,
            &obstacles,
            config,
        ) {
            let pre = result.clone();
            let pre_failed: std::collections::HashSet<String> =
                pre.failed.iter().cloned().collect();
            let pre_failed_count = pre.failed.len();
            let pre_conflicts = routing_proxy_conflicts(&pre, config);

            eprintln!(
                "  patch: {} bridge added from {} pad {}",
                hint.net_name, hint.anchor_ref, hint.anchor_pad,
            );
            result.routes.extend(net_routes);
            result.vias.extend(net_vias);
            result.failed.retain(|failed| failed != &hint.net_name);
            result.refresh_fragment_index(config);
            let physical_layers = (!all_layers.is_empty()).then_some(all_layers);
            sweep_via_track_collisions_with_physical_layers(
                result,
                &config.stackup,
                physical_layers,
                "post-patch",
            );
            sweep_via_pad_collisions(result, &config.stackup, pad_pos, "post-patch");
            sweep_trace_pad_collisions(result, &config.stackup, pad_pos, "post-patch");
            sweep_trace_trace_collisions(result, &config.stackup, "post-patch");

            let post_failed_count = result.failed.len();
            let post_conflicts = routing_proxy_conflicts(result, config);
            let new_failures: Vec<String> = result
                .failed
                .iter()
                .filter(|failed| !pre_failed.contains(failed.as_str()))
                .cloned()
                .collect();
            let net_previously_failed = pre_failed.contains(hint.net_name.as_str());
            let net_cleared = net_previously_failed && !result.failed.contains(&hint.net_name);
            let accept = if !new_failures.is_empty() || post_failed_count > pre_failed_count {
                false
            } else if net_previously_failed {
                net_cleared && post_conflicts <= pre_conflicts
            } else {
                post_failed_count == pre_failed_count && post_conflicts < pre_conflicts
            };

            if accept {
                eprintln!(
                    "  patch: {} committed (failed {} -> {}, conflicts {} -> {})",
                    hint.net_name,
                    pre_failed_count,
                    post_failed_count,
                    pre_conflicts,
                    post_conflicts
                );
                *patches_per_net.entry(hint.net_name.clone()).or_insert(0) += 1;
                applied += 1;
            } else {
                eprintln!(
                    "  patch: {} reverted (new_failures={:?}, failed {} -> {}, conflicts {} -> {})",
                    hint.net_name,
                    new_failures,
                    pre_failed_count,
                    post_failed_count,
                    pre_conflicts,
                    post_conflicts
                );
                *result = pre;
            }
        } else if debug {
            eprintln!(
                "  guided-debug: {} {}.{} produced no patch",
                hint.net_name, hint.anchor_ref, hint.anchor_pad
            );
        }
    }

    if applied == 0 {
        if debug {
            eprintln!("  guided-debug: patch pass applied 0 bridge(s)");
        }
        return 0;
    }

    eprintln!("  patch: committed {} guided local bridge(s)", applied);
    result.refresh_fragment_index(config);
    applied
}

pub fn apply_guided_patch_hints(
    result: &mut RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) -> usize {
    run_guided_patch_pass(result, &[], pad_pos, config)
}

pub(crate) fn proposed_vias_fit_obstacles(
    net_name: &str,
    vias: &[ViaResult],
    obstacles: &LayeredObstacles,
    config: &RoutingConfig,
    clearance: f64,
) -> bool {
    vias.iter().all(|via| {
        let Some(from_layer) = signal_layer_index(&config.stackup, &via.layers.0) else {
            return false;
        };
        let Some(to_layer) = signal_layer_index(&config.stackup, &via.layers.1) else {
            return false;
        };
        let padstack = crate::geometry::ViaPadstack {
            from_layer,
            to_layer,
            pad_diameter: via.diameter,
            drill: via.drill,
            clearance,
        };
        obstacles.via_fits_at(via.x, via.y, &padstack, Some(net_name))
    })
}

#[derive(Debug, Clone)]
pub(crate) struct DirectPatchRouteCandidate {
    pub(crate) routes: Vec<RouteResult>,
    pub(crate) vias: Vec<ViaResult>,
    pub(crate) description: Option<String>,
}

type DirectPatchRouteKey = (String, i64, Vec<(i64, i64)>);
type DirectPatchViaKey = (i64, i64, i64, i64, String, String);

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
struct DirectPatchRejectedCandidateKey {
    net_name: String,
    routes: Vec<DirectPatchRouteKey>,
    vias: Vec<DirectPatchViaKey>,
}

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
struct DirectPatchRejectedEcoKey {
    candidate: DirectPatchRejectedCandidateKey,
    blockers: Vec<String>,
    clearance_um: i64,
}

fn direct_patch_quantized_mm(value: f64) -> i64 {
    const QUANT_MM: f64 = 0.001;
    (value / QUANT_MM).round() as i64
}

fn direct_patch_candidate_rejection_key(
    net_name: &str,
    candidate: &DirectPatchRouteCandidate,
) -> DirectPatchRejectedCandidateKey {
    let mut routes: Vec<DirectPatchRouteKey> = candidate
        .routes
        .iter()
        .map(|route| {
            let mut points: Vec<(i64, i64)> = route
                .points
                .iter()
                .map(|(x, y)| (direct_patch_quantized_mm(*x), direct_patch_quantized_mm(*y)))
                .collect();
            let mut reversed = points.clone();
            reversed.reverse();
            if reversed < points {
                points = reversed;
            }
            (
                route.layer.clone(),
                direct_patch_quantized_mm(route.width),
                points,
            )
        })
        .collect();
    routes.sort();

    let mut vias: Vec<DirectPatchViaKey> = candidate
        .vias
        .iter()
        .map(|via| {
            let (layer_a, layer_b) = if via.layers.0 <= via.layers.1 {
                (via.layers.0.clone(), via.layers.1.clone())
            } else {
                (via.layers.1.clone(), via.layers.0.clone())
            };
            (
                direct_patch_quantized_mm(via.x),
                direct_patch_quantized_mm(via.y),
                direct_patch_quantized_mm(via.diameter),
                direct_patch_quantized_mm(via.drill),
                layer_a,
                layer_b,
            )
        })
        .collect();
    vias.sort();

    DirectPatchRejectedCandidateKey {
        net_name: net_name.to_string(),
        routes,
        vias,
    }
}

fn direct_patch_rejected_eco_key(
    candidate_key: DirectPatchRejectedCandidateKey,
    blockers: &[String],
    patch_clearance: f64,
) -> DirectPatchRejectedEcoKey {
    let mut blockers = blockers.to_vec();
    blockers.sort();
    blockers.dedup();
    DirectPatchRejectedEcoKey {
        candidate: candidate_key,
        blockers,
        clearance_um: direct_patch_quantized_mm(patch_clearance),
    }
}

pub(crate) fn offset_layer_stitch_candidates(
    net_name: &str,
    a: (f64, f64, u8),
    b: (f64, f64, u8),
    obstacles: &LayeredObstacles,
    config: &RoutingConfig,
    patch_clearance: f64,
) -> Vec<DirectPatchRouteCandidate> {
    const MAX_OFFSET_STITCH_GAP_MM: f64 = 2.5;
    if a.2 == b.2 || guided_dist_2d((a.0, a.1), (b.0, b.1)) > MAX_OFFSET_STITCH_GAP_MM {
        return Vec::new();
    }

    let route_via_waypoint = |waypoint: (f64, f64, u8)| {
        let Some((route_to_offset, vias_to_offset)) = route_one_net_3d(
            net_name,
            a,
            waypoint,
            obstacles,
            &config.stackup,
            &config.cost_model,
            config.trace_width,
            patch_clearance,
        ) else {
            return None;
        };
        let Some((route_to_target, vias_to_target)) = route_one_net_3d(
            net_name,
            waypoint,
            b,
            obstacles,
            &config.stackup,
            &config.cost_model,
            config.trace_width,
            patch_clearance,
        ) else {
            return None;
        };

        let mut net_routes = Vec::new();
        let mut net_vias = Vec::new();
        extend_route_results_from_route3d(
            net_name,
            &route_to_offset,
            &vias_to_offset,
            config,
            &mut net_routes,
            &mut net_vias,
        );
        extend_route_results_from_route3d(
            net_name,
            &route_to_target,
            &vias_to_target,
            config,
            &mut net_routes,
            &mut net_vias,
        );
        if !proposed_vias_fit_obstacles(net_name, &net_vias, obstacles, config, patch_clearance) {
            return None;
        }
        if net_routes.is_empty() && net_vias.is_empty() {
            return None;
        }
        Some((net_routes, net_vias))
    };

    let route_via_xy = |xy: (f64, f64)| {
        let from_layer = a.2.min(b.2);
        let to_layer = a.2.max(b.2);
        let padstack = config
            .stackup
            .padstacks
            .iter()
            .filter(|padstack| {
                padstack.from_layer.min(padstack.to_layer) <= from_layer
                    && padstack.from_layer.max(padstack.to_layer) >= to_layer
            })
            .min_by(|a, b| a.pad_diameter.total_cmp(&b.pad_diameter))?;
        let via = ViaResult {
            net_name: net_name.to_string(),
            x: xy.0,
            y: xy.1,
            diameter: padstack.pad_diameter,
            drill: padstack.drill,
            layers: (
                config.stackup.layer_names[from_layer as usize].clone(),
                config.stackup.layer_names[to_layer as usize].clone(),
            ),
        };
        if !proposed_vias_fit_obstacles(
            net_name,
            std::slice::from_ref(&via),
            obstacles,
            config,
            patch_clearance,
        ) {
            return None;
        }

        let source_waypoint = (xy.0, xy.1, a.2);
        let target_waypoint = (xy.0, xy.1, b.2);
        let Some((route_to_offset, vias_to_offset)) = route_one_net_3d(
            net_name,
            a,
            source_waypoint,
            obstacles,
            &config.stackup,
            &config.cost_model,
            config.trace_width,
            patch_clearance,
        ) else {
            return None;
        };
        let Some((route_to_target, vias_to_target)) = route_one_net_3d(
            net_name,
            target_waypoint,
            b,
            obstacles,
            &config.stackup,
            &config.cost_model,
            config.trace_width,
            patch_clearance,
        ) else {
            return None;
        };

        let mut net_routes = Vec::new();
        let mut net_vias = Vec::new();
        extend_route_results_from_route3d(
            net_name,
            &route_to_offset,
            &vias_to_offset,
            config,
            &mut net_routes,
            &mut net_vias,
        );
        extend_route_results_from_route3d(
            net_name,
            &route_to_target,
            &vias_to_target,
            config,
            &mut net_routes,
            &mut net_vias,
        );
        net_vias.push(via);
        if !proposed_vias_fit_obstacles(net_name, &net_vias, obstacles, config, patch_clearance) {
            return None;
        }
        if net_routes.is_empty() && net_vias.is_empty() {
            return None;
        }
        Some((net_routes, net_vias))
    };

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
    const MAX_OFFSET_STITCH_CANDIDATES: usize = 48;

    let mut candidates = Vec::new();

    for radius in OFFSET_RADII_MM {
        for (dx, dy) in OFFSET_DIRS {
            let source_side = (a.0 + dx * radius, a.1 + dy * radius, b.2);
            if let Some((net_routes, net_vias)) = route_via_waypoint(source_side) {
                candidates.push(DirectPatchRouteCandidate {
                    routes: net_routes,
                    vias: net_vias,
                    description: Some(format!(
                        "  direct-patch: {} offset layer-stitch via candidate ({:.3},{:.3}) L{}→L{}",
                        net_name, source_side.0, source_side.1, a.2, b.2
                    )),
                });
                if candidates.len() >= MAX_OFFSET_STITCH_CANDIDATES {
                    return candidates;
                }
            }

            let target_side = (b.0 + dx * radius, b.1 + dy * radius);
            if let Some((net_routes, net_vias)) = route_via_xy(target_side) {
                candidates.push(DirectPatchRouteCandidate {
                    routes: net_routes,
                    vias: net_vias,
                    description: Some(format!(
                        "  direct-patch: {} target-offset layer-stitch via candidate ({:.3},{:.3}) L{}→L{}",
                        net_name, target_side.0, target_side.1, a.2, b.2
                    )),
                });
                if candidates.len() >= MAX_OFFSET_STITCH_CANDIDATES {
                    return candidates;
                }
            }
        }
    }

    candidates
}

pub(crate) fn existing_via_endpoint_candidates(
    net_name: &str,
    a: (f64, f64, u8),
    b: (f64, f64, u8),
    result: &RoutingResult,
    obstacles: &LayeredObstacles,
    config: &RoutingConfig,
    patch_clearance: f64,
) -> Vec<DirectPatchRouteCandidate> {
    const VIA_ENDPOINT_TOL_MM: f64 = 0.003;
    if a.2 == b.2 {
        return Vec::new();
    }

    let layer_index = |name: &str| {
        config
            .stackup
            .layer_names
            .iter()
            .position(|layer| layer == name)
            .map(|idx| idx as u8)
    };
    let via_spans = |via: &ViaResult, layer_a: u8, layer_b: u8| {
        let Some(via_a) = layer_index(&via.layers.0) else {
            return false;
        };
        let Some(via_b) = layer_index(&via.layers.1) else {
            return false;
        };
        let lo = via_a.min(via_b);
        let hi = via_a.max(via_b);
        lo <= layer_a.min(layer_b) && hi >= layer_a.max(layer_b)
    };
    let route_to_existing_via = |from: (f64, f64, u8),
                                 via: &ViaResult|
     -> Option<DirectPatchRouteCandidate> {
        let waypoint = (via.x, via.y, from.2);
        let (route3d, vias) = route_one_net_3d(
            net_name,
            from,
            waypoint,
            obstacles,
            &config.stackup,
            &config.cost_model,
            config.trace_width,
            patch_clearance,
        )?;
        let mut net_routes = Vec::new();
        let mut net_vias = Vec::new();
        extend_route_results_from_route3d(
            net_name,
            &route3d,
            &vias,
            config,
            &mut net_routes,
            &mut net_vias,
        );
        if net_routes.is_empty() && net_vias.is_empty() {
            return None;
        }
        if !proposed_vias_fit_obstacles(net_name, &net_vias, obstacles, config, patch_clearance) {
            return None;
        }
        Some(DirectPatchRouteCandidate {
            routes: net_routes,
            vias: net_vias,
            description: Some(format!(
                "  direct-patch: {} reuse existing via ({:.3},{:.3}) L{}→L{}",
                net_name, via.x, via.y, a.2, b.2
            )),
        })
    };

    let mut candidates = Vec::new();
    for via in &result.vias {
        if via.net_name != net_name || !via_spans(via, a.2, b.2) {
            continue;
        }
        let via_xy = (via.x, via.y);
        if guided_dist_2d((b.0, b.1), via_xy) <= VIA_ENDPOINT_TOL_MM {
            if let Some(candidate) = route_to_existing_via(a, via) {
                candidates.push(candidate);
            }
        }
        if guided_dist_2d((a.0, a.1), via_xy) <= VIA_ENDPOINT_TOL_MM {
            if let Some(candidate) = route_to_existing_via(b, via) {
                candidates.push(candidate);
            }
        }
    }
    candidates
}

pub(crate) fn pad_edge_access_candidates(
    net_name: &str,
    a: (f64, f64, u8),
    b: (f64, f64, u8),
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    obstacles: &LayeredObstacles,
    config: &RoutingConfig,
    patch_clearance: f64,
) -> Vec<DirectPatchRouteCandidate> {
    let Some(pads) = pad_pos.get(net_name) else {
        return Vec::new();
    };
    let layer_name = |layer: u8| config.stackup.layer_names.get(layer as usize).cloned();
    let directions = [
        (1.0, 0.0),
        (-1.0, 0.0),
        (0.0, 1.0),
        (0.0, -1.0),
        (
            std::f64::consts::FRAC_1_SQRT_2,
            std::f64::consts::FRAC_1_SQRT_2,
        ),
        (
            std::f64::consts::FRAC_1_SQRT_2,
            -std::f64::consts::FRAC_1_SQRT_2,
        ),
        (
            -std::f64::consts::FRAC_1_SQRT_2,
            std::f64::consts::FRAC_1_SQRT_2,
        ),
        (
            -std::f64::consts::FRAC_1_SQRT_2,
            -std::f64::consts::FRAC_1_SQRT_2,
        ),
    ];

    let mut candidates = Vec::new();
    let mut add_for_endpoint = |source: (f64, f64, u8),
                                target: (f64, f64, u8),
                                target_label: &'static str| {
        for (px, py, w, h, layer_start, layer_end, _rot) in pads {
            let pad_radius = 0.5 * w.max(*h);
            if guided_dist_2d((target.0, target.1), (*px, *py)) > pad_radius + 0.003 {
                continue;
            }
            if target.2 < (*layer_start).min(*layer_end)
                || target.2 > (*layer_start).max(*layer_end)
            {
                continue;
            }
            let access_radius =
                pad_radius + patch_clearance.max(config.clearance) + config.trace_width;
            for (dx, dy) in directions {
                let access = (px + dx * access_radius, py + dy * access_radius, target.2);
                if !obstacles.blocks_segment_on_layer(
                    access.0,
                    access.1,
                    target.0,
                    target.1,
                    target.2,
                    Some(net_name),
                ) {
                    let Some((route3d, vias)) = route_one_net_3d(
                        net_name,
                        source,
                        access,
                        obstacles,
                        &config.stackup,
                        &config.cost_model,
                        config.trace_width,
                        patch_clearance,
                    ) else {
                        continue;
                    };
                    let mut routes = Vec::new();
                    let mut via_results = Vec::new();
                    extend_route_results_from_route3d(
                        net_name,
                        &route3d,
                        &vias,
                        config,
                        &mut routes,
                        &mut via_results,
                    );
                    if !proposed_vias_fit_obstacles(
                        net_name,
                        &via_results,
                        obstacles,
                        config,
                        patch_clearance,
                    ) {
                        continue;
                    }
                    let Some(layer) = layer_name(target.2) else {
                        continue;
                    };
                    routes.push(RouteResult {
                        net_name: net_name.to_string(),
                        points: vec![(access.0, access.1), (target.0, target.1)],
                        layer,
                        width: config.trace_width,
                    });
                    candidates.push(DirectPatchRouteCandidate {
                            routes,
                            vias: via_results,
                            description: Some(format!(
                                "  direct-patch: {} pad-edge access candidate at {} endpoint ({:.3},{:.3})",
                                net_name, target_label, access.0, access.1
                            )),
                        });
                }
            }
        }
    };

    add_for_endpoint(a, b, "target");
    add_for_endpoint(b, a, "source");
    candidates
}

pub fn apply_direct_patch_hints(
    result: &mut RoutingResult,
    hints: &[DirectPatchHint],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) -> usize {
    apply_direct_patch_hints_with_options(
        result,
        hints,
        pad_pos,
        config,
        None,
        false,
        &std::collections::HashSet::new(),
    )
}

pub fn apply_direct_patch_hints_with_physical_layers(
    result: &mut RoutingResult,
    hints: &[DirectPatchHint],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    physical_layers: Option<&[String]>,
) -> usize {
    apply_direct_patch_hints_with_options(
        result,
        hints,
        pad_pos,
        config,
        physical_layers,
        false,
        &std::collections::HashSet::new(),
    )
}

pub fn apply_direct_patch_hints_exact_gated_with_physical_layers(
    result: &mut RoutingResult,
    hints: &[DirectPatchHint],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    physical_layers: Option<&[String]>,
) -> usize {
    apply_direct_patch_hints_with_options(
        result,
        hints,
        pad_pos,
        config,
        physical_layers,
        true,
        &std::collections::HashSet::new(),
    )
}

pub fn apply_direct_patch_hints_with_physical_layers_and_ignored_failures(
    result: &mut RoutingResult,
    hints: &[DirectPatchHint],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    physical_layers: Option<&[String]>,
    ignored_failure_nets: &std::collections::HashSet<String>,
) -> usize {
    apply_direct_patch_hints_with_options(
        result,
        hints,
        pad_pos,
        config,
        physical_layers,
        false,
        ignored_failure_nets,
    )
}

pub fn apply_direct_patch_hints_exact_gated_with_physical_layers_and_ignored_failures(
    result: &mut RoutingResult,
    hints: &[DirectPatchHint],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    physical_layers: Option<&[String]>,
    ignored_failure_nets: &std::collections::HashSet<String>,
) -> usize {
    apply_direct_patch_hints_with_options(
        result,
        hints,
        pad_pos,
        config,
        physical_layers,
        true,
        ignored_failure_nets,
    )
}

fn direct_patch_has_committed_geometry(result: &RoutingResult, net_name: &str) -> bool {
    result.routes.iter().any(|route| route.net_name == net_name)
        || result.vias.iter().any(|via| via.net_name == net_name)
}

fn direct_patch_eco_max_blockers() -> usize {
    std::env::var("KVM_DIRECT_PATCH_ECO_MAX_BLOCKERS")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or_else(|| detailed_eco_max_blockers().max(6))
        .min(recursive_shove_max_candidates().max(1))
}

fn direct_patch_eco_failed_attempt_budget() -> usize {
    std::env::var("KVM_DIRECT_PATCH_ECO_FAILED_ATTEMPT_BUDGET")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(8)
}

fn direct_patch_cluster_candidate_limit() -> usize {
    std::env::var("KVM_DIRECT_PATCH_CLUSTER_CANDIDATES")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(6)
        .max(1)
}

fn direct_patch_cluster_component_blockers_enabled() -> bool {
    std::env::var("KVM_DIRECT_PATCH_CLUSTER_COMPONENT_BLOCKERS")
        .ok()
        .is_some_and(|value| matches!(value.as_str(), "1" | "true" | "yes" | "on"))
}

fn direct_patch_push_blocker(
    blockers: &mut Vec<String>,
    blocker: &str,
    target_net: &str,
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    max_blockers: usize,
) {
    if blockers.len() >= max_blockers
        || !detailed_eco_reroutable_net(blocker, target_net, pad_pos)
        || !direct_patch_has_committed_geometry(result, blocker)
        || blockers.iter().any(|known| known == blocker)
    {
        return;
    }
    blockers.push(blocker.to_string());
}

fn direct_patch_prioritize_blocker(
    blockers: &mut Vec<String>,
    blocker: &str,
    target_net: &str,
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    insert_at: usize,
    max_blockers: usize,
) {
    if !detailed_eco_reroutable_net(blocker, target_net, pad_pos)
        || !direct_patch_has_committed_geometry(result, blocker)
    {
        return;
    }
    if let Some(existing) = blockers.iter().position(|known| known == blocker) {
        if existing <= insert_at {
            return;
        }
        blockers.remove(existing);
    }
    let idx = insert_at.min(blockers.len());
    blockers.insert(idx, blocker.to_string());
    blockers.truncate(max_blockers);
}

fn direct_patch_blocker_order_from_initial(
    result: &RoutingResult,
    target_net: &str,
    initial_blockers: &[String],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
) -> Vec<String> {
    let max_blockers = direct_patch_eco_max_blockers();
    let mut blockers = Vec::<String>::new();

    for initial_blocker in initial_blockers {
        direct_patch_push_blocker(
            &mut blockers,
            initial_blocker,
            target_net,
            result,
            pad_pos,
            max_blockers,
        );
    }

    for kind in [
        crate::blocker_oracle::BlockerKind::ValidationCollision,
        crate::blocker_oracle::BlockerKind::RecursiveShove,
    ] {
        for blocker in result
            .blocker_oracle
            .ranked_blockers_of_kind(target_net, kind)
        {
            direct_patch_push_blocker(
                &mut blockers,
                &blocker,
                target_net,
                result,
                pad_pos,
                max_blockers,
            );
        }
    }

    for blocker in result
        .blocker_oracle
        .blocker_closure(target_net, max_blockers)
    {
        direct_patch_push_blocker(
            &mut blockers,
            &blocker,
            target_net,
            result,
            pad_pos,
            max_blockers,
        );
    }
    for initial_blocker in initial_blockers {
        for blocker in result
            .blocker_oracle
            .blocker_closure(initial_blocker, max_blockers)
        {
            direct_patch_push_blocker(
                &mut blockers,
                &blocker,
                target_net,
                result,
                pad_pos,
                max_blockers,
            );
        }
    }

    result.blocker_oracle.apply_rebuild_precedence(&blockers)
}

fn direct_patch_candidate_still_blocked_by(
    target_net: &str,
    reason: &str,
    blockers: &mut Vec<String>,
    txn: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    next_index: usize,
) {
    let max_blockers = direct_patch_eco_max_blockers();
    if let Some(blocker) = validation_collision_blocker(reason, target_net, pad_pos) {
        direct_patch_prioritize_blocker(
            blockers,
            &blocker,
            target_net,
            txn,
            pad_pos,
            next_index,
            max_blockers,
        );
    }
}

fn direct_patch_diff_pair_partner(config: &RoutingConfig, net_name: &str) -> Option<String> {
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

fn direct_patch_partner_pad_anchor(
    partner_name: &str,
    near: (f64, f64, u8),
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    exclude: Option<(f64, f64, u8)>,
) -> Option<(f64, f64, u8)> {
    let pads = pad_pos.get(partner_name)?;
    let compatible_layer = |layer_start: u8, layer_end: u8| {
        if near.2 >= layer_start.min(layer_end) && near.2 <= layer_start.max(layer_end) {
            near.2
        } else {
            layer_start.min(layer_end)
        }
    };
    pads.iter()
        .filter_map(|(x, y, _w, _h, layer_start, layer_end, _rot)| {
            let anchor = (*x, *y, compatible_layer(*layer_start, *layer_end));
            if exclude.is_some_and(|excluded| {
                guided_dist_2d((excluded.0, excluded.1), (anchor.0, anchor.1)) <= 0.001
                    && excluded.2 == anchor.2
            }) {
                return None;
            }
            Some((
                guided_dist_2d((near.0, near.1), (anchor.0, anchor.1)),
                anchor,
            ))
        })
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, anchor)| anchor)
}

fn direct_patch_partner_hint(
    hint: &DirectPatchHint,
    partner_name: &str,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
) -> Option<DirectPatchHint> {
    let a = direct_patch_partner_pad_anchor(partner_name, hint.a, pad_pos, None)?;
    let b = direct_patch_partner_pad_anchor(partner_name, hint.b, pad_pos, Some(a))?;
    if guided_dist_2d((a.0, a.1), (b.0, b.1)) <= 0.001 && a.2 == b.2 {
        return None;
    }
    Some(DirectPatchHint {
        net_name: partner_name.to_string(),
        a_ref: format!("pair@{}", hint.a_ref),
        a_pad: hint.a_pad.clone(),
        a,
        b_ref: format!("pair@{}", hint.b_ref),
        b_pad: hint.b_pad.clone(),
        b,
        max_distance_mm: hint.max_distance_mm,
    })
}

fn direct_patch_two_pad_net_hint(
    net_name: &str,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
) -> Option<DirectPatchHint> {
    let pads = pad_pos.get(net_name)?;
    if pads.len() != 2 {
        return None;
    }
    let anchor = |pad: &(f64, f64, f64, f64, u8, u8, f64)| {
        let layer = pad.4.min(pad.5);
        (pad.0, pad.1, layer)
    };
    let a = anchor(&pads[0]);
    let b = anchor(&pads[1]);
    let distance = guided_dist_2d((a.0, a.1), (b.0, b.1));
    if distance <= 0.001 && a.2 == b.2 {
        return None;
    }
    Some(DirectPatchHint {
        net_name: net_name.to_string(),
        a_ref: "cluster".to_string(),
        a_pad: "A".to_string(),
        a,
        b_ref: "cluster".to_string(),
        b_pad: "B".to_string(),
        b,
        max_distance_mm: distance + 5.0,
    })
}

fn direct_patch_component_net_hint(
    net_name: &str,
    target_net: &str,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
) -> Option<NetComponentPatchHint> {
    if !detailed_eco_reroutable_net(net_name, target_net, pad_pos) {
        return None;
    }
    let pads = pad_pos.get(net_name)?;
    if pads.len() <= 2 {
        return None;
    }
    let mut max_span = 0.0f64;
    for (idx, a) in pads.iter().enumerate() {
        for b in pads.iter().skip(idx + 1) {
            max_span = max_span.max(guided_dist_2d((a.0, a.1), (b.0, b.1)));
        }
    }
    Some(NetComponentPatchHint {
        net_name: net_name.to_string(),
        evidence: Vec::new(),
        max_distance_mm: max_span + 5.0,
    })
}

fn direct_patch_route_candidates_for_hint(
    hint: &DirectPatchHint,
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    physical_layers: Option<&[String]>,
    patch_clearance: f64,
) -> Vec<DirectPatchRouteCandidate> {
    let obstacles = build_rescue_obstacles_with_physical_layers(
        &hint.net_name,
        result,
        pad_pos,
        config,
        patch_clearance,
        physical_layers,
    );
    let mut candidates = Vec::new();

    if hint.a.2 != hint.b.2 {
        candidates.extend(existing_via_endpoint_candidates(
            &hint.net_name,
            hint.a,
            hint.b,
            result,
            &obstacles,
            config,
            patch_clearance,
        ));
        candidates.extend(offset_layer_stitch_candidates(
            &hint.net_name,
            hint.a,
            hint.b,
            &obstacles,
            config,
            patch_clearance,
        ));
    }

    if let Some((route3d, vias)) = route_one_net_3d(
        &hint.net_name,
        hint.a,
        hint.b,
        &obstacles,
        &config.stackup,
        &config.cost_model,
        config.trace_width,
        patch_clearance,
    ) {
        let mut net_routes = Vec::new();
        let mut net_vias = Vec::new();
        extend_route_results_from_route3d(
            &hint.net_name,
            &route3d,
            &vias,
            config,
            &mut net_routes,
            &mut net_vias,
        );
        if !net_routes.is_empty() || !net_vias.is_empty() {
            candidates.push(DirectPatchRouteCandidate {
                routes: net_routes,
                vias: net_vias,
                description: None,
            });
        }
    }
    candidates.extend(pad_edge_access_candidates(
        &hint.net_name,
        hint.a,
        hint.b,
        pad_pos,
        &obstacles,
        config,
        patch_clearance,
    ));

    candidates
}

fn direct_patch_reroute_candidate_in_transaction(
    hint: &DirectPatchHint,
    txn: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    physical_layers: Option<&[String]>,
    patch_clearance: f64,
) -> Option<DirectPatchRouteCandidate> {
    let obstacles = build_rescue_obstacles_with_physical_layers(
        &hint.net_name,
        txn,
        pad_pos,
        config,
        patch_clearance,
        physical_layers,
    );
    let (route3d, vias) = route_one_net_3d(
        &hint.net_name,
        hint.a,
        hint.b,
        &obstacles,
        &config.stackup,
        &config.cost_model,
        config.trace_width,
        patch_clearance,
    )?;
    let mut routes = Vec::new();
    let mut via_results = Vec::new();
    extend_route_results_from_route3d(
        &hint.net_name,
        &route3d,
        &vias,
        config,
        &mut routes,
        &mut via_results,
    );
    if routes.is_empty() && via_results.is_empty() {
        return None;
    }
    Some(DirectPatchRouteCandidate {
        routes,
        vias: via_results,
        description: Some(format!(
            "  direct-patch-eco: {} rerouted bridge inside blocker transaction",
            hint.net_name
        )),
    })
}

fn direct_patch_transactional_eco(
    result: &mut RoutingResult,
    hint: &DirectPatchHint,
    candidate: &DirectPatchRouteCandidate,
    rejection_reason: &str,
    distance: f64,
    patch_clearance: f64,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    physical_layers: Option<&[String]>,
    allow_proxy_conflict_increase: bool,
    ignored_failure_nets: &std::collections::HashSet<String>,
) -> bool {
    let Some(initial_blocker) =
        validation_collision_blocker(rejection_reason, &hint.net_name, pad_pos)
    else {
        return false;
    };
    if direct_patch_diff_pair_partner(config, &hint.net_name).as_deref()
        == Some(initial_blocker.as_str())
        && direct_patch_pair_transactional_eco(
            result,
            hint,
            initial_blocker.as_str(),
            patch_clearance,
            pad_pos,
            config,
            physical_layers,
            allow_proxy_conflict_increase,
            ignored_failure_nets,
        )
    {
        return true;
    }
    let initial_blockers = [initial_blocker];
    direct_patch_transactional_eco_with_blockers(
        result,
        hint,
        candidate,
        &initial_blockers,
        distance,
        patch_clearance,
        pad_pos,
        config,
        physical_layers,
        allow_proxy_conflict_increase,
        ignored_failure_nets,
    )
}

fn direct_patch_pair_transactional_eco(
    result: &mut RoutingResult,
    hint: &DirectPatchHint,
    partner_name: &str,
    patch_clearance: f64,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    physical_layers: Option<&[String]>,
    allow_proxy_conflict_increase: bool,
    ignored_failure_nets: &std::collections::HashSet<String>,
) -> bool {
    let Some(partner_hint) = direct_patch_partner_hint(hint, partner_name, pad_pos) else {
        return false;
    };
    let pre = result.clone();
    let pre_failed: std::collections::HashSet<String> = pre.failed.iter().cloned().collect();
    let pre_effective_failed_count = pre
        .failed
        .iter()
        .filter(|failed| !ignored_failure_nets.contains(*failed))
        .count();
    let pre_conflicts = routing_proxy_conflicts(&pre, config);
    let pre_target_components =
        build_net_patch_components(&hint.net_name, &pre, pad_pos, config).len();
    let pre_partner_components =
        build_net_patch_components(partner_name, &pre, pad_pos, config).len();
    let net_previously_failed = pre_failed.contains(hint.net_name.as_str());
    let partner_previously_failed = pre_failed.contains(partner_name);

    let mut base = pre.clone();
    remove_net_geometry(&mut base, &hint.net_name);
    remove_net_geometry(&mut base, partner_name);
    base.failed
        .retain(|failed| failed != &hint.net_name && failed != partner_name);
    base.refresh_fragment_index(config);

    let try_order = |first_hint: &DirectPatchHint,
                     second_hint: &DirectPatchHint,
                     result: &mut RoutingResult|
     -> Option<RoutingResult> {
        let first_candidates = direct_patch_route_candidates_for_hint(
            first_hint,
            &base,
            pad_pos,
            config,
            physical_layers,
            patch_clearance,
        );
        for first in first_candidates {
            let mut txn = base.clone();
            if rescue_geometry_validation_enabled()
                && candidate_geometry_collision(&first.routes, &first.vias, &txn, config).is_some()
            {
                continue;
            }
            txn.routes.extend(first.routes);
            txn.vias.extend(first.vias);
            txn.failed.retain(|failed| failed != &first_hint.net_name);
            txn.refresh_fragment_index(config);

            let second_candidates = direct_patch_route_candidates_for_hint(
                second_hint,
                &txn,
                pad_pos,
                config,
                physical_layers,
                patch_clearance,
            );
            for second in second_candidates {
                let mut pair_txn = txn.clone();
                if rescue_geometry_validation_enabled()
                    && candidate_geometry_collision(&second.routes, &second.vias, &pair_txn, config)
                        .is_some()
                {
                    continue;
                }
                pair_txn.routes.extend(second.routes);
                pair_txn.vias.extend(second.vias);
                pair_txn
                    .failed
                    .retain(|failed| failed != &second_hint.net_name);
                pair_txn.refresh_fragment_index(config);

                sweep_via_track_collisions_with_physical_layers(
                    &mut pair_txn,
                    &config.stackup,
                    physical_layers,
                    "post-direct-patch-pair",
                );
                sweep_via_via_collisions_with_physical_layers(
                    &mut pair_txn,
                    &config.stackup,
                    physical_layers,
                    "post-direct-patch-pair",
                );
                sweep_via_pad_collisions(
                    &mut pair_txn,
                    &config.stackup,
                    pad_pos,
                    "post-direct-patch-pair",
                );
                sweep_trace_pad_collisions(
                    &mut pair_txn,
                    &config.stackup,
                    pad_pos,
                    "post-direct-patch-pair",
                );
                sweep_trace_trace_collisions(
                    &mut pair_txn,
                    &config.stackup,
                    "post-direct-patch-pair",
                );
                pair_txn.refresh_fragment_index(config);

                let post_target_components =
                    build_net_patch_components(&hint.net_name, &pair_txn, pad_pos, config).len();
                let post_partner_components =
                    build_net_patch_components(partner_name, &pair_txn, pad_pos, config).len();
                let target_joined = direct_patch_endpoints_joined(
                    &hint.net_name,
                    hint.a,
                    hint.b,
                    &pair_txn,
                    pad_pos,
                    config,
                );
                let partner_joined = direct_patch_endpoints_joined(
                    partner_name,
                    partner_hint.a,
                    partner_hint.b,
                    &pair_txn,
                    pad_pos,
                    config,
                );
                let new_failures: Vec<String> = pair_txn
                    .failed
                    .iter()
                    .filter(|failed| !pre_failed.contains(failed.as_str()))
                    .filter(|failed| !ignored_failure_nets.contains(*failed))
                    .cloned()
                    .collect();
                let post_effective_failed_count = pair_txn
                    .failed
                    .iter()
                    .filter(|failed| !ignored_failure_nets.contains(*failed))
                    .count();
                let post_conflicts = routing_proxy_conflicts(&pair_txn, config);
                let proxy_conflicts_ok =
                    allow_proxy_conflict_increase || post_conflicts <= pre_conflicts;
                let target_components_ok = post_target_components < pre_target_components
                    || (target_joined && post_target_components <= pre_target_components);
                let partner_components_ok = if partner_previously_failed {
                    post_partner_components < pre_partner_components
                        || (partner_joined && post_partner_components <= pre_partner_components)
                } else {
                    partner_joined && post_partner_components <= pre_partner_components
                };
                let target_failure_cleared =
                    !net_previously_failed || !pair_txn.failed.contains(&hint.net_name);
                let partner_failure_cleared = !partner_previously_failed
                    || !pair_txn.failed.iter().any(|f| f == partner_name);

                if new_failures.is_empty()
                    && proxy_conflicts_ok
                    && post_effective_failed_count <= pre_effective_failed_count
                    && target_joined
                    && partner_joined
                    && target_components_ok
                    && partner_components_ok
                    && target_failure_cleared
                    && partner_failure_cleared
                {
                    eprintln!(
                        "  direct-patch-pair: {} committed with partner {} order {}→{} (target components {} -> {}, partner components {} -> {}, failed {} -> {}, conflicts {} -> {})",
                        hint.net_name,
                        partner_name,
                        first_hint.net_name,
                        second_hint.net_name,
                        pre_target_components,
                        post_target_components,
                        pre_partner_components,
                        post_partner_components,
                        pre.failed.len(),
                        pair_txn.failed.len(),
                        pre_conflicts,
                        post_conflicts
                    );
                    *result = pair_txn.clone();
                    return Some(pair_txn);
                }
            }
        }
        None
    };

    let mut tmp = pre.clone();
    if try_order(&partner_hint, hint, &mut tmp).is_some() {
        *result = tmp;
        return true;
    }
    let mut tmp = pre.clone();
    if try_order(hint, &partner_hint, &mut tmp).is_some() {
        *result = tmp;
        return true;
    }

    eprintln!(
        "  direct-patch-pair: {} produced no legal coupled repair with partner {}",
        hint.net_name, partner_name
    );
    false
}

fn direct_patch_cluster_transactional_eco(
    result: &mut RoutingResult,
    hint: &DirectPatchHint,
    blocker_order: &[String],
    patch_clearance: f64,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    physical_layers: Option<&[String]>,
    allow_proxy_conflict_increase: bool,
    ignored_failure_nets: &std::collections::HashSet<String>,
) -> bool {
    if blocker_order.is_empty() {
        return false;
    }

    #[derive(Clone)]
    enum ClusterRouteStep {
        Direct(DirectPatchHint),
        Component(NetComponentPatchHint),
    }

    impl ClusterRouteStep {
        fn net_name(&self) -> &str {
            match self {
                ClusterRouteStep::Direct(hint) => &hint.net_name,
                ClusterRouteStep::Component(hint) => &hint.net_name,
            }
        }
    }

    let pre = result.clone();
    let pre_failed: std::collections::HashSet<String> = pre.failed.iter().cloned().collect();
    let pre_effective_failed_count = pre
        .failed
        .iter()
        .filter(|failed| !ignored_failure_nets.contains(*failed))
        .count();
    let pre_conflicts = routing_proxy_conflicts(&pre, config);
    let candidate_limit = direct_patch_cluster_candidate_limit();
    let max_blockers = direct_patch_eco_max_blockers().min(blocker_order.len());

    for blocker_count in 1..=max_blockers {
        let active_blockers = &blocker_order[..blocker_count];
        let mut route_steps = Vec::<ClusterRouteStep>::new();
        route_steps.push(ClusterRouteStep::Direct(hint.clone()));
        let mut all_blockers_have_steps = true;
        for blocker in active_blockers {
            if let Some(blocker_hint) = direct_patch_two_pad_net_hint(blocker, pad_pos) {
                route_steps.push(ClusterRouteStep::Direct(blocker_hint));
            } else if direct_patch_cluster_component_blockers_enabled() {
                if let Some(blocker_hint) =
                    direct_patch_component_net_hint(blocker, &hint.net_name, pad_pos)
                {
                    route_steps.push(ClusterRouteStep::Component(blocker_hint));
                } else {
                    all_blockers_have_steps = false;
                    break;
                }
            } else {
                all_blockers_have_steps = false;
                break;
            }
        }
        if !all_blockers_have_steps {
            continue;
        }

        let touched_nets: Vec<String> = route_steps
            .iter()
            .map(|route_step| route_step.net_name().to_string())
            .collect();
        let touched_set: std::collections::HashSet<String> = touched_nets.iter().cloned().collect();
        let pre_components: std::collections::HashMap<String, usize> = touched_nets
            .iter()
            .map(|net| {
                (
                    net.clone(),
                    build_net_patch_components(net, &pre, pad_pos, config).len(),
                )
            })
            .collect();

        let mut base = pre.clone();
        for net in &touched_nets {
            remove_net_geometry(&mut base, net);
        }
        base.failed.retain(|failed| !touched_set.contains(failed));
        base.refresh_fragment_index(config);

        let mut orders = Vec::<Vec<ClusterRouteStep>>::new();
        orders.push(route_steps.clone());
        let has_component_blocker = route_steps
            .iter()
            .skip(1)
            .any(|step| matches!(step, ClusterRouteStep::Component(_)));
        if !has_component_blocker {
            let blockers_first = route_steps
                .iter()
                .skip(1)
                .cloned()
                .chain(std::iter::once(route_steps[0].clone()))
                .collect::<Vec<_>>();
            orders.push(blockers_first);
            let mut reverse_blockers = route_steps.iter().skip(1).cloned().collect::<Vec<_>>();
            reverse_blockers.reverse();
            reverse_blockers.push(route_steps[0].clone());
            if reverse_blockers
                .iter()
                .map(|step| step.net_name())
                .ne(orders[1].iter().map(|step| step.net_name()))
            {
                orders.push(reverse_blockers);
            }
        }

        for order in orders {
            let mut states = vec![base.clone()];
            for route_step in &order {
                let mut next_states = Vec::<RoutingResult>::new();
                for state in states {
                    match route_step {
                        ClusterRouteStep::Direct(route_hint) => {
                            let candidates = direct_patch_route_candidates_for_hint(
                                route_hint,
                                &state,
                                pad_pos,
                                config,
                                physical_layers,
                                patch_clearance,
                            );
                            for candidate in candidates.into_iter().take(candidate_limit) {
                                if candidate.routes.is_empty() && candidate.vias.is_empty() {
                                    continue;
                                }
                                if rescue_geometry_validation_enabled()
                                    && candidate_geometry_collision(
                                        &candidate.routes,
                                        &candidate.vias,
                                        &state,
                                        config,
                                    )
                                    .is_some()
                                {
                                    continue;
                                }
                                let mut next = state.clone();
                                next.routes.extend(candidate.routes);
                                next.vias.extend(candidate.vias);
                                next.failed.retain(|failed| failed != &route_hint.net_name);
                                next.refresh_fragment_index(config);
                                next_states.push(next);
                                if next_states.len() >= candidate_limit {
                                    break;
                                }
                            }
                        }
                        ClusterRouteStep::Component(component_hint) => {
                            let mut next = state.clone();
                            let outcome =
                                apply_net_component_patch_hints_excluding_with_physical_layers(
                                    &mut next,
                                    std::slice::from_ref(component_hint),
                                    pad_pos,
                                    config,
                                    &std::collections::HashSet::new(),
                                    physical_layers,
                                );
                            next.refresh_fragment_index(config);
                            if outcome.applied > 0
                                || build_net_patch_components(
                                    &component_hint.net_name,
                                    &next,
                                    pad_pos,
                                    config,
                                )
                                .len()
                                    <= 1
                            {
                                next.failed
                                    .retain(|failed| failed != &component_hint.net_name);
                                next_states.push(next);
                            }
                        }
                    }
                    if next_states.len() >= candidate_limit {
                        break;
                    }
                }
                if next_states.is_empty() {
                    states = Vec::new();
                    break;
                }
                states = next_states;
            }

            for mut txn in states {
                sweep_via_track_collisions_with_physical_layers(
                    &mut txn,
                    &config.stackup,
                    physical_layers,
                    "post-direct-patch-cluster",
                );
                sweep_via_via_collisions_with_physical_layers(
                    &mut txn,
                    &config.stackup,
                    physical_layers,
                    "post-direct-patch-cluster",
                );
                sweep_via_pad_collisions(
                    &mut txn,
                    &config.stackup,
                    pad_pos,
                    "post-direct-patch-cluster",
                );
                sweep_trace_pad_collisions(
                    &mut txn,
                    &config.stackup,
                    pad_pos,
                    "post-direct-patch-cluster",
                );
                sweep_trace_trace_collisions(
                    &mut txn,
                    &config.stackup,
                    "post-direct-patch-cluster",
                );
                txn.refresh_fragment_index(config);

                let new_failures: Vec<String> = txn
                    .failed
                    .iter()
                    .filter(|failed| !pre_failed.contains(failed.as_str()))
                    .filter(|failed| !ignored_failure_nets.contains(*failed))
                    .cloned()
                    .collect();
                let unresolved_touched: Vec<String> = touched_nets
                    .iter()
                    .filter(|net| txn.failed.iter().any(|failed| failed == *net))
                    .cloned()
                    .collect();
                let post_effective_failed_count = txn
                    .failed
                    .iter()
                    .filter(|failed| !ignored_failure_nets.contains(*failed))
                    .count();
                let post_conflicts = routing_proxy_conflicts(&txn, config);
                let proxy_conflicts_ok =
                    allow_proxy_conflict_increase || post_conflicts <= pre_conflicts;
                let component_regressions =
                    touched_net_component_regressions(&pre, &txn, &touched_nets, pad_pos, config);
                let endpoints_joined = route_steps.iter().all(|route_step| match route_step {
                    ClusterRouteStep::Direct(route_hint) => direct_patch_endpoints_joined(
                        &route_hint.net_name,
                        route_hint.a,
                        route_hint.b,
                        &txn,
                        pad_pos,
                        config,
                    ),
                    ClusterRouteStep::Component(component_hint) => {
                        build_net_patch_components(&component_hint.net_name, &txn, pad_pos, config)
                            .len()
                            <= 1
                    }
                });
                let target_components =
                    build_net_patch_components(&hint.net_name, &txn, pad_pos, config).len();
                let pre_target_components = pre_components
                    .get(&hint.net_name)
                    .copied()
                    .unwrap_or(usize::MAX);
                let target_ok = target_components < pre_target_components
                    || (endpoints_joined && target_components <= pre_target_components);

                if new_failures.is_empty()
                    && unresolved_touched.is_empty()
                    && component_regressions.is_empty()
                    && proxy_conflicts_ok
                    && post_effective_failed_count <= pre_effective_failed_count
                    && endpoints_joined
                    && target_ok
                {
                    eprintln!(
                        "  direct-patch-cluster: {} committed with blockers {:?} order {:?} (failed {} -> {}, conflicts {} -> {})",
                        hint.net_name,
                        active_blockers,
                        order.iter().map(|step| step.net_name()).collect::<Vec<_>>(),
                        pre.failed.len(),
                        txn.failed.len(),
                        pre_conflicts,
                        post_conflicts
                    );
                    *result = txn;
                    return true;
                }
            }
        }
        eprintln!(
            "  direct-patch-cluster: {} produced no legal repair with blockers {:?}",
            hint.net_name, active_blockers
        );
    }

    false
}

fn direct_patch_cluster_transactional_eco_from_oracle(
    result: &mut RoutingResult,
    hint: &DirectPatchHint,
    patch_clearance: f64,
    phase: &str,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    physical_layers: Option<&[String]>,
    allow_proxy_conflict_increase: bool,
    ignored_failure_nets: &std::collections::HashSet<String>,
) -> bool {
    if !detailed_eco_router_enabled() {
        return false;
    }

    let blocker_order =
        direct_patch_blocker_order_from_initial(result, &hint.net_name, &[], pad_pos);
    if blocker_order.is_empty() {
        eprintln!(
            "  direct-patch-cluster: {} has no oracle blockers after {}",
            hint.net_name, phase
        );
        return false;
    }

    eprintln!(
        "  direct-patch-cluster: {} trying oracle blockers after {}: {:?}",
        hint.net_name, phase, blocker_order
    );
    direct_patch_cluster_transactional_eco(
        result,
        hint,
        &blocker_order,
        patch_clearance,
        pad_pos,
        config,
        physical_layers,
        allow_proxy_conflict_increase,
        ignored_failure_nets,
    )
}

fn direct_patch_transactional_eco_with_blockers(
    result: &mut RoutingResult,
    hint: &DirectPatchHint,
    candidate: &DirectPatchRouteCandidate,
    initial_blockers: &[String],
    distance: f64,
    patch_clearance: f64,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    physical_layers: Option<&[String]>,
    allow_proxy_conflict_increase: bool,
    ignored_failure_nets: &std::collections::HashSet<String>,
) -> bool {
    if !detailed_eco_router_enabled() || initial_blockers.is_empty() {
        return false;
    }
    let mut blocker_order =
        direct_patch_blocker_order_from_initial(result, &hint.net_name, initial_blockers, pad_pos);
    if blocker_order.is_empty() {
        return false;
    }
    if direct_patch_cluster_transactional_eco(
        result,
        hint,
        &blocker_order,
        patch_clearance,
        pad_pos,
        config,
        physical_layers,
        allow_proxy_conflict_increase,
        ignored_failure_nets,
    ) {
        return true;
    }

    let pre = result.clone();
    let pre_failed: std::collections::HashSet<String> = pre.failed.iter().cloned().collect();
    let pre_failed_count = pre.failed.len();
    let pre_effective_failed_count = pre
        .failed
        .iter()
        .filter(|failed| !ignored_failure_nets.contains(*failed))
        .count();
    let pre_conflicts = routing_proxy_conflicts(&pre, config);
    let pre_components = build_net_patch_components(&hint.net_name, &pre, pad_pos, config).len();
    let net_previously_failed = pre_failed.contains(hint.net_name.as_str());
    let max_blockers = direct_patch_eco_max_blockers();

    let mut blocker_count = 1usize;
    while blocker_count <= blocker_order.len().min(max_blockers) {
        let active_blockers: Vec<String> = blocker_order[..blocker_count].to_vec();
        let active_set: std::collections::HashSet<String> =
            active_blockers.iter().cloned().collect();
        let mut txn = pre.clone();
        for blocker in &active_blockers {
            remove_net_geometry(&mut txn, blocker);
        }
        txn.refresh_fragment_index(config);

        let eco_candidate = direct_patch_reroute_candidate_in_transaction(
            hint,
            &txn,
            pad_pos,
            config,
            physical_layers,
            patch_clearance,
        )
        .unwrap_or_else(|| candidate.clone());

        if let Some(reason) = rescue_geometry_validation_enabled()
            .then(|| {
                candidate_geometry_collision(
                    &eco_candidate.routes,
                    &eco_candidate.vias,
                    &txn,
                    config,
                )
            })
            .flatten()
        {
            eprintln!(
                "  direct-patch-eco: {} rejected with blockers {:?}: pre-commit geometry validation: {}",
                hint.net_name, active_blockers, reason
            );
            direct_patch_candidate_still_blocked_by(
                &hint.net_name,
                &reason,
                &mut blocker_order,
                &txn,
                pad_pos,
                blocker_count,
            );
            blocker_count += 1;
            continue;
        }

        if let Some(description) = eco_candidate.description.as_deref() {
            eprintln!("{}", description);
        }
        eprintln!(
            "  direct-patch-eco: {} bridge {}.{} → {}.{} ({:.2} mm, clearance {:.3}) moving {:?}",
            hint.net_name,
            hint.a_ref,
            hint.a_pad,
            hint.b_ref,
            hint.b_pad,
            distance,
            patch_clearance,
            active_blockers,
        );
        txn.routes.extend(eco_candidate.routes.clone());
        txn.vias.extend(eco_candidate.vias.clone());
        txn.failed.retain(|failed| failed != &hint.net_name);
        txn.refresh_fragment_index(config);

        let mut rerouted_all = true;
        for blocker in &active_blockers {
            let mut protected = std::collections::HashSet::from([hint.net_name.clone()]);
            let mut discovered_blockers = Vec::<String>::new();
            if repair_net_with_recursive_shove_collecting_blockers(
                blocker,
                &mut txn,
                pad_pos,
                config,
                0.05,
                physical_layers,
                recursive_shove_depth(),
                &mut protected,
                &mut discovered_blockers,
                &active_set,
            ) {
                txn.failed.retain(|failed| failed != blocker);
                txn.refresh_fragment_index(config);
            } else {
                for discovered in discovered_blockers {
                    direct_patch_push_blocker(
                        &mut blocker_order,
                        &discovered,
                        &hint.net_name,
                        &pre,
                        pad_pos,
                        max_blockers,
                    );
                }
                rerouted_all = false;
                eprintln!(
                    "  direct-patch-eco: {} blocker reroute failed for {} while moving {:?}",
                    hint.net_name, blocker, active_blockers
                );
                break;
            }
        }
        if !rerouted_all {
            blocker_count += 1;
            continue;
        }

        sweep_via_track_collisions_with_physical_layers(
            &mut txn,
            &config.stackup,
            physical_layers,
            "post-direct-patch-eco",
        );
        sweep_via_via_collisions_with_physical_layers(
            &mut txn,
            &config.stackup,
            physical_layers,
            "post-direct-patch-eco",
        );
        sweep_via_pad_collisions(&mut txn, &config.stackup, pad_pos, "post-direct-patch-eco");
        sweep_trace_pad_collisions(&mut txn, &config.stackup, pad_pos, "post-direct-patch-eco");
        sweep_trace_trace_collisions(&mut txn, &config.stackup, "post-direct-patch-eco");
        txn.refresh_fragment_index(config);

        let post_failed_count = txn.failed.len();
        let post_effective_failed_count = txn
            .failed
            .iter()
            .filter(|failed| !ignored_failure_nets.contains(*failed))
            .count();
        let post_conflicts = routing_proxy_conflicts(&txn, config);
        let post_components =
            build_net_patch_components(&hint.net_name, &txn, pad_pos, config).len();
        let post_endpoint_joined =
            direct_patch_endpoints_joined(&hint.net_name, hint.a, hint.b, &txn, pad_pos, config);
        let new_failures: Vec<String> = txn
            .failed
            .iter()
            .filter(|failed| !pre_failed.contains(failed.as_str()))
            .filter(|failed| !ignored_failure_nets.contains(*failed))
            .cloned()
            .collect();
        let touched_nets: Vec<String> = std::iter::once(hint.net_name.clone())
            .chain(active_blockers.iter().cloned())
            .collect();
        let unresolved_touched: Vec<String> = touched_nets
            .iter()
            .filter(|net| txn.failed.iter().any(|failed| failed == *net))
            .cloned()
            .collect();
        let component_regressions =
            touched_net_component_regressions(&pre, &txn, &touched_nets, pad_pos, config);
        let components_reduced = post_components < pre_components;
        let components_not_worse = post_components <= pre_components;
        let proxy_conflicts_ok = allow_proxy_conflict_increase || post_conflicts <= pre_conflicts;
        let accept = new_failures.is_empty()
            && unresolved_touched.is_empty()
            && component_regressions.is_empty()
            && proxy_conflicts_ok
            && post_effective_failed_count <= pre_effective_failed_count
            && if net_previously_failed {
                components_reduced || (post_endpoint_joined && components_not_worse)
            } else {
                components_reduced
            };

        if accept {
            eprintln!(
                "  direct-patch-eco: {} committed with blockers {:?} (components {} -> {}, endpoints_joined={}, failed {} -> {}, conflicts {} -> {})",
                hint.net_name,
                active_blockers,
                pre_components,
                post_components,
                post_endpoint_joined,
                pre_failed_count,
                post_failed_count,
                pre_conflicts,
                post_conflicts
            );
            *result = txn;
            return true;
        }

        eprintln!(
            "  direct-patch-eco: {} reverted blockers {:?} (components {} -> {}, endpoints_joined={}, unresolved={:?}, regressions={:?}, new_failures={:?}, failed {} -> {}, conflicts {} -> {})",
            hint.net_name,
            active_blockers,
            pre_components,
            post_components,
            post_endpoint_joined,
            unresolved_touched,
            component_regressions,
            new_failures,
            pre_failed_count,
            post_failed_count,
            pre_conflicts,
            post_conflicts
        );
        blocker_count += 1;
    }

    false
}

fn apply_direct_patch_hints_with_options(
    result: &mut RoutingResult,
    hints: &[DirectPatchHint],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    physical_layers: Option<&[String]>,
    allow_proxy_conflict_increase: bool,
    ignored_failure_nets: &std::collections::HashSet<String>,
) -> usize {
    if hints.is_empty() {
        return 0;
    }
    result.refresh_fragment_index(config);

    const PATCH_CLEARANCE_PASSES: [f64; 3] = [0.05, 0.025, 0.0];
    const MAX_DIRECT_PATCHES_PER_NET: usize = 3;
    const MAX_DIRECT_PATCHES_PER_RAIL_NET: usize = 8;
    const DIRECT_PATCH_QUANT: f64 = 10_000.0;

    let mut hints = hints.to_vec();
    hints.sort_by(|a, b| {
        a.net_name
            .cmp(&b.net_name)
            .then_with(|| a.max_distance_mm.total_cmp(&b.max_distance_mm))
            .then(a.a_ref.cmp(&b.a_ref))
            .then(a.a_pad.cmp(&b.a_pad))
            .then(a.b_ref.cmp(&b.b_ref))
            .then(a.b_pad.cmp(&b.b_pad))
    });

    let mut applied = 0usize;
    let mut patches_per_net: std::collections::HashMap<String, usize> =
        std::collections::HashMap::new();
    let mut seen = std::collections::HashSet::new();
    let mut rejected_eco_attempts_by_net = std::collections::HashMap::<
        String,
        std::collections::HashSet<DirectPatchRejectedEcoKey>,
    >::new();
    let mut failed_eco_attempts_by_net = std::collections::HashMap::<String, usize>::new();
    let failed_eco_attempt_budget = direct_patch_eco_failed_attempt_budget();

    for hint in hints {
        let max_patches_for_net = if is_power_net(&hint.net_name) {
            MAX_DIRECT_PATCHES_PER_RAIL_NET
        } else {
            MAX_DIRECT_PATCHES_PER_NET
        };
        if patches_per_net.get(&hint.net_name).copied().unwrap_or(0) >= max_patches_for_net {
            continue;
        }
        let distance = guided_dist_2d((hint.a.0, hint.a.1), (hint.b.0, hint.b.1));
        if distance > hint.max_distance_mm {
            continue;
        }

        let key = (
            hint.net_name.clone(),
            (hint.a.0 * DIRECT_PATCH_QUANT).round() as i64,
            (hint.a.1 * DIRECT_PATCH_QUANT).round() as i64,
            hint.a.2,
            (hint.b.0 * DIRECT_PATCH_QUANT).round() as i64,
            (hint.b.1 * DIRECT_PATCH_QUANT).round() as i64,
            hint.b.2,
        );
        if !seen.insert(key) {
            continue;
        }
        if !direct_patch_synthetic_endpoints_present(&hint, result, pad_pos, config) {
            eprintln!(
                "  direct-patch: {} skipped stale synthetic endpoint {}.{} → {}.{}",
                hint.net_name, hint.a_ref, hint.a_pad, hint.b_ref, hint.b_pad
            );
            continue;
        }

        let mut rejected_candidates =
            std::collections::HashSet::<DirectPatchRejectedCandidateKey>::new();

        'clearance_passes: for patch_clearance in PATCH_CLEARANCE_PASSES {
            let obstacles = build_rescue_obstacles_with_physical_layers(
                &hint.net_name,
                result,
                pad_pos,
                config,
                patch_clearance,
                physical_layers,
            );
            let mut candidates = Vec::new();

            if hint.a.2 != hint.b.2 {
                candidates.extend(existing_via_endpoint_candidates(
                    &hint.net_name,
                    hint.a,
                    hint.b,
                    result,
                    &obstacles,
                    config,
                    patch_clearance,
                ));
                candidates.extend(offset_layer_stitch_candidates(
                    &hint.net_name,
                    hint.a,
                    hint.b,
                    &obstacles,
                    config,
                    patch_clearance,
                ));
            }

            if let Some((route3d, vias)) = route_one_net_3d(
                &hint.net_name,
                hint.a,
                hint.b,
                &obstacles,
                &config.stackup,
                &config.cost_model,
                config.trace_width,
                patch_clearance,
            ) {
                let mut net_routes = Vec::new();
                let mut net_vias = Vec::new();
                extend_route_results_from_route3d(
                    &hint.net_name,
                    &route3d,
                    &vias,
                    config,
                    &mut net_routes,
                    &mut net_vias,
                );
                if !net_routes.is_empty() || !net_vias.is_empty() {
                    candidates.push(DirectPatchRouteCandidate {
                        routes: net_routes,
                        vias: net_vias,
                        description: None,
                    });
                }
            }
            candidates.extend(pad_edge_access_candidates(
                &hint.net_name,
                hint.a,
                hint.b,
                pad_pos,
                &obstacles,
                config,
                patch_clearance,
            ));

            let has_route_candidate = candidates
                .iter()
                .any(|candidate| !candidate.routes.is_empty() || !candidate.vias.is_empty());
            if !has_route_candidate {
                if direct_patch_cluster_transactional_eco_from_oracle(
                    result,
                    &hint,
                    patch_clearance,
                    "no direct bridge candidates",
                    pad_pos,
                    config,
                    physical_layers,
                    allow_proxy_conflict_increase,
                    ignored_failure_nets,
                ) {
                    *patches_per_net.entry(hint.net_name.clone()).or_insert(0) += 1;
                    applied += 1;
                    break 'clearance_passes;
                }
                continue;
            }

            for candidate in candidates {
                if candidate.routes.is_empty() && candidate.vias.is_empty() {
                    continue;
                }
                let rejected_key = direct_patch_candidate_rejection_key(&hint.net_name, &candidate);
                if rejected_candidates.contains(&rejected_key) {
                    continue;
                }
                if let Some(reason) = rescue_geometry_validation_enabled()
                    .then(|| {
                        candidate_geometry_collision(
                            &candidate.routes,
                            &candidate.vias,
                            result,
                            config,
                        )
                    })
                    .flatten()
                {
                    eprintln!(
                        "  direct-patch: {} candidate rejected by pre-commit geometry validation: {}",
                        hint.net_name, reason
                    );
                    if let Some(initial_blocker) =
                        validation_collision_blocker(&reason, &hint.net_name, pad_pos)
                    {
                        let eco_key = direct_patch_rejected_eco_key(
                            rejected_key.clone(),
                            &[initial_blocker],
                            patch_clearance,
                        );
                        let failed_eco_attempts = failed_eco_attempts_by_net
                            .get(&hint.net_name)
                            .copied()
                            .unwrap_or(0);
                        let already_rejected = rejected_eco_attempts_by_net
                            .get(&hint.net_name)
                            .is_some_and(|rejected| rejected.contains(&eco_key));
                        if failed_eco_attempts < failed_eco_attempt_budget && !already_rejected {
                            if direct_patch_transactional_eco(
                                result,
                                &hint,
                                &candidate,
                                &reason,
                                distance,
                                patch_clearance,
                                pad_pos,
                                config,
                                physical_layers,
                                allow_proxy_conflict_increase,
                                ignored_failure_nets,
                            ) {
                                *patches_per_net.entry(hint.net_name.clone()).or_insert(0) += 1;
                                applied += 1;
                                break 'clearance_passes;
                            }
                            *failed_eco_attempts_by_net
                                .entry(hint.net_name.clone())
                                .or_default() += 1;
                            rejected_eco_attempts_by_net
                                .entry(hint.net_name.clone())
                                .or_default()
                                .insert(eco_key);
                        } else if failed_eco_attempts >= failed_eco_attempt_budget {
                            eprintln!(
                                "  direct-patch: {} skipped ECO retry after {} failed transaction attempt(s) in this pass",
                                hint.net_name, failed_eco_attempts
                            );
                        }
                    }
                    rejected_candidates.insert(rejected_key);
                    continue;
                }

                let pre = result.clone();
                let pre_failed: std::collections::HashSet<String> =
                    pre.failed.iter().cloned().collect();
                let pre_failed_count = pre.failed.len();
                let pre_effective_failed_count = pre
                    .failed
                    .iter()
                    .filter(|failed| !ignored_failure_nets.contains(*failed))
                    .count();
                let pre_conflicts = routing_proxy_conflicts(&pre, config);
                let pre_components =
                    build_net_patch_components(&hint.net_name, &pre, pad_pos, config).len();

                if let Some(description) = candidate.description.as_deref() {
                    eprintln!("{}", description);
                }
                eprintln!(
                    "  direct-patch: {} bridge {}.{} → {}.{} ({:.2} mm, clearance {:.3})",
                    hint.net_name,
                    hint.a_ref,
                    hint.a_pad,
                    hint.b_ref,
                    hint.b_pad,
                    distance,
                    patch_clearance,
                );
                result.routes.extend(candidate.routes.clone());
                result.vias.extend(candidate.vias.clone());
                result.failed.retain(|failed| failed != &hint.net_name);
                result.refresh_fragment_index(config);
                sweep_via_track_collisions_with_physical_layers(
                    result,
                    &config.stackup,
                    physical_layers,
                    "post-direct-patch",
                );
                sweep_via_via_collisions_with_physical_layers(
                    result,
                    &config.stackup,
                    physical_layers,
                    "post-direct-patch",
                );
                sweep_via_pad_collisions(result, &config.stackup, pad_pos, "post-direct-patch");
                sweep_trace_pad_collisions(result, &config.stackup, pad_pos, "post-direct-patch");
                sweep_trace_trace_collisions(result, &config.stackup, "post-direct-patch");

                let post_failed_count = result.failed.len();
                let post_effective_failed_count = result
                    .failed
                    .iter()
                    .filter(|failed| !ignored_failure_nets.contains(*failed))
                    .count();
                let post_conflicts = routing_proxy_conflicts(result, config);
                let post_components =
                    build_net_patch_components(&hint.net_name, result, pad_pos, config).len();
                let post_endpoint_joined = direct_patch_endpoints_joined(
                    &hint.net_name,
                    hint.a,
                    hint.b,
                    result,
                    pad_pos,
                    config,
                );
                let new_failures: Vec<String> = result
                    .failed
                    .iter()
                    .filter(|failed| !pre_failed.contains(failed.as_str()))
                    .filter(|failed| !ignored_failure_nets.contains(*failed))
                    .cloned()
                    .collect();
                let net_previously_failed = pre_failed.contains(hint.net_name.as_str());
                let net_cleared = net_previously_failed && !result.failed.contains(&hint.net_name);
                let components_reduced = post_components < pre_components;
                let components_not_worse = post_components <= pre_components;
                let proxy_conflicts_ok =
                    allow_proxy_conflict_increase || post_conflicts <= pre_conflicts;
                let endpoint_repaired = post_endpoint_joined && components_not_worse;
                let accept = new_failures.is_empty()
                    && proxy_conflicts_ok
                    && post_effective_failed_count <= pre_effective_failed_count
                    && if net_previously_failed {
                        components_reduced || (net_cleared && endpoint_repaired)
                    } else {
                        components_reduced || endpoint_repaired
                    };

                if accept {
                    eprintln!(
                        "  direct-patch: {} committed (components {} -> {}, endpoints_joined={}, failed {} -> {}, conflicts {} -> {})",
                        hint.net_name,
                        pre_components,
                        post_components,
                        post_endpoint_joined,
                        pre_failed_count,
                        post_failed_count,
                        pre_conflicts,
                        post_conflicts
                    );
                    *patches_per_net.entry(hint.net_name.clone()).or_insert(0) += 1;
                    applied += 1;
                    break 'clearance_passes;
                } else {
                    let post_sweep_blockers = new_failures.clone();
                    let retry_post_sweep_blockers = !post_sweep_blockers.is_empty()
                        && (components_reduced || endpoint_repaired)
                        && components_not_worse;
                    if retry_post_sweep_blockers {
                        let eco_key = direct_patch_rejected_eco_key(
                            rejected_key.clone(),
                            &post_sweep_blockers,
                            patch_clearance,
                        );
                        let failed_eco_attempts = failed_eco_attempts_by_net
                            .get(&hint.net_name)
                            .copied()
                            .unwrap_or(0);
                        let already_rejected = rejected_eco_attempts_by_net
                            .get(&hint.net_name)
                            .is_some_and(|rejected| rejected.contains(&eco_key));
                        if failed_eco_attempts < failed_eco_attempt_budget && !already_rejected {
                            let mut retry_result = pre.clone();
                            if direct_patch_transactional_eco_with_blockers(
                                &mut retry_result,
                                &hint,
                                &candidate,
                                &post_sweep_blockers,
                                distance,
                                patch_clearance,
                                pad_pos,
                                config,
                                physical_layers,
                                allow_proxy_conflict_increase,
                                ignored_failure_nets,
                            ) {
                                *result = retry_result;
                                *patches_per_net.entry(hint.net_name.clone()).or_insert(0) += 1;
                                applied += 1;
                                break 'clearance_passes;
                            }
                            *failed_eco_attempts_by_net
                                .entry(hint.net_name.clone())
                                .or_default() += 1;
                            rejected_eco_attempts_by_net
                                .entry(hint.net_name.clone())
                                .or_default()
                                .insert(eco_key);
                        } else if failed_eco_attempts >= failed_eco_attempt_budget {
                            eprintln!(
                                "  direct-patch: {} skipped post-sweep ECO retry after {} failed transaction attempt(s) in this pass",
                                hint.net_name, failed_eco_attempts
                            );
                        }
                    }
                    eprintln!(
                        "  direct-patch: {} reverted (components {} -> {}, endpoints_joined={}, new_failures={:?}, failed {} -> {}, conflicts {} -> {})",
                        hint.net_name,
                        pre_components,
                        post_components,
                        post_endpoint_joined,
                        new_failures,
                        pre_failed_count,
                        post_failed_count,
                        pre_conflicts,
                        post_conflicts
                    );
                    *result = pre;
                    rejected_candidates.insert(rejected_key);
                }
            }

            if direct_patch_cluster_transactional_eco_from_oracle(
                result,
                &hint,
                patch_clearance,
                "direct bridge rejection",
                pad_pos,
                config,
                physical_layers,
                allow_proxy_conflict_increase,
                ignored_failure_nets,
            ) {
                *patches_per_net.entry(hint.net_name.clone()).or_insert(0) += 1;
                applied += 1;
                break 'clearance_passes;
            }
        }
    }

    if applied > 0 {
        eprintln!("  direct-patch: committed {} endpoint bridge(s)", applied);
        result.refresh_fragment_index(config);
    }
    applied
}

#[cfg(test)]
mod direct_patch_rejection_cache_tests {
    use super::*;

    fn route(points: Vec<(f64, f64)>) -> RouteResult {
        RouteResult {
            net_name: "N".to_string(),
            points,
            layer: "F.Cu".to_string(),
            width: 0.15,
        }
    }

    fn via(x: f64, y: f64, layers: (&str, &str)) -> ViaResult {
        ViaResult {
            net_name: "N".to_string(),
            x,
            y,
            diameter: 0.45,
            drill: 0.25,
            layers: (layers.0.to_string(), layers.1.to_string()),
        }
    }

    #[test]
    fn direct_patch_rejection_key_normalizes_route_and_via_order() {
        let forward = DirectPatchRouteCandidate {
            routes: vec![route(vec![(1.0, 2.0), (3.0, 4.0)])],
            vias: vec![via(2.0, 3.0, ("F.Cu", "B.Cu"))],
            description: None,
        };
        let reversed = DirectPatchRouteCandidate {
            routes: vec![route(vec![(3.0, 4.0), (1.0, 2.0)])],
            vias: vec![via(2.0, 3.0, ("B.Cu", "F.Cu"))],
            description: None,
        };

        assert_eq!(
            direct_patch_candidate_rejection_key("N", &forward),
            direct_patch_candidate_rejection_key("N", &reversed)
        );
    }

    #[test]
    fn direct_patch_rejection_key_coalesces_tiny_coordinate_jitter() {
        let base = DirectPatchRouteCandidate {
            routes: vec![route(vec![(38.9040, 44.8740), (39.4040, 45.3740)])],
            vias: vec![via(38.9040, 44.8740, ("F.Cu", "In1.Cu"))],
            description: None,
        };
        let jittered = DirectPatchRouteCandidate {
            routes: vec![route(vec![(38.9043, 44.8737), (39.4042, 45.3744)])],
            vias: vec![via(38.9043, 44.8737, ("F.Cu", "In1.Cu"))],
            description: None,
        };

        assert_eq!(
            direct_patch_candidate_rejection_key("N", &base),
            direct_patch_candidate_rejection_key("N", &jittered)
        );
    }

    #[test]
    fn direct_patch_eco_moves_validation_blocker_transactionally() {
        let mut config = RoutingConfig::default();
        config.stackup = crate::geometry::Stackup::synthetic_4layer();
        config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
        config.trace_width = 0.10;
        config.clearance = 0.05;
        let pad_pos = std::collections::HashMap::from([
            (
                "TARGET".to_string(),
                vec![
                    (0.0, 0.0, 0.10, 0.10, 0, 0, 0.0),
                    (4.0, 0.0, 0.10, 0.10, 0, 0, 0.0),
                ],
            ),
            (
                "BLOCKER".to_string(),
                vec![
                    (2.0, -1.0, 0.10, 0.10, 0, 0, 0.0),
                    (2.0, 1.0, 0.10, 0.10, 0, 0, 0.0),
                ],
            ),
        ]);
        let mut result = RoutingResult {
            routes: vec![RouteResult {
                net_name: "BLOCKER".to_string(),
                points: vec![(2.0, -1.0), (2.0, 1.0)],
                layer: "F.Cu".to_string(),
                width: 0.10,
            }],
            vias: Vec::new(),
            failed: vec!["TARGET".to_string()],
            iterations: 0,
            fragment_index: NetFragmentIndex::default(),
            event_records: Vec::new(),
            blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
            swapped_pairs: Vec::new(),
            rescue_budget_hits: Vec::new(),
        };
        let hint = DirectPatchHint {
            net_name: "TARGET".to_string(),
            a_ref: "A".to_string(),
            a_pad: "1".to_string(),
            a: (0.0, 0.0, 0),
            b_ref: "B".to_string(),
            b_pad: "1".to_string(),
            b: (4.0, 0.0, 0),
            max_distance_mm: 5.0,
        };
        let candidate = DirectPatchRouteCandidate {
            routes: vec![RouteResult {
                net_name: "TARGET".to_string(),
                points: vec![(0.0, 0.0), (4.0, 0.0)],
                layer: "F.Cu".to_string(),
                width: 0.10,
            }],
            vias: Vec::new(),
            description: None,
        };
        let reason =
            candidate_geometry_collision(&candidate.routes, &candidate.vias, &result, &config)
                .expect("candidate should initially hit blocker");

        let applied = direct_patch_transactional_eco(
            &mut result,
            &hint,
            &candidate,
            &reason,
            4.0,
            0.05,
            &pad_pos,
            &config,
            Some(&config.stackup.layer_names),
            false,
            &std::collections::HashSet::new(),
        );

        assert!(applied);
        assert_eq!(result.failed, Vec::<String>::new());
        assert!(result.routes.iter().any(|route| route.net_name == "TARGET"));
        assert!(result
            .routes
            .iter()
            .any(|route| route.net_name == "BLOCKER"));
        assert_eq!(routing_proxy_conflicts(&result, &config), 0);
    }
}
