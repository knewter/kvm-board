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
    build_net_patch_components, direct_patch_endpoints_joined,
    direct_patch_synthetic_endpoints_present,
};
use crate::obstacles::LayeredObstacles;
use crate::rescue::*;
use crate::router::{
    build_rescue_obstacles_with_physical_layers, committed_routes_from_result,
    effective_trace_width_for_net, extend_route_results_from_route3d, guided_dist_2d,
    project_point_onto_segment, rescue_geometry_validation_enabled, route_one_net_3d,
    route_one_net_3d_with_locks, signal_layer_index, DirectPatchHint, GuidedRescueHint,
    GuidedRescueTargetKind, NetFragmentIndex, RouteResult, RoutingConfig, RoutingResult, ViaResult,
};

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

#[derive(Debug)]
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

pub fn apply_direct_patch_hints(
    result: &mut RoutingResult,
    hints: &[DirectPatchHint],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) -> usize {
    apply_direct_patch_hints_with_options(result, hints, pad_pos, config, None, false)
}

pub fn apply_direct_patch_hints_with_physical_layers(
    result: &mut RoutingResult,
    hints: &[DirectPatchHint],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    physical_layers: Option<&[String]>,
) -> usize {
    apply_direct_patch_hints_with_options(result, hints, pad_pos, config, physical_layers, false)
}

pub fn apply_direct_patch_hints_exact_gated_with_physical_layers(
    result: &mut RoutingResult,
    hints: &[DirectPatchHint],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    physical_layers: Option<&[String]>,
) -> usize {
    apply_direct_patch_hints_with_options(result, hints, pad_pos, config, physical_layers, true)
}

fn apply_direct_patch_hints_with_options(
    result: &mut RoutingResult,
    hints: &[DirectPatchHint],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    physical_layers: Option<&[String]>,
    allow_proxy_conflict_increase: bool,
) -> usize {
    if hints.is_empty() {
        return 0;
    }
    result.refresh_fragment_index(config);

    const PATCH_CLEARANCE_PASSES: [f64; 3] = [0.05, 0.025, 0.0];
    const MAX_DIRECT_PATCHES_PER_NET: usize = 3;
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

    for hint in hints {
        if patches_per_net.get(&hint.net_name).copied().unwrap_or(0) >= MAX_DIRECT_PATCHES_PER_NET {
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
                    rejected_candidates.insert(rejected_key);
                    continue;
                }

                let pre = result.clone();
                let pre_failed: std::collections::HashSet<String> =
                    pre.failed.iter().cloned().collect();
                let pre_failed_count = pre.failed.len();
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
                result.routes.extend(candidate.routes);
                result.vias.extend(candidate.vias);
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
                    .cloned()
                    .collect();
                let net_previously_failed = pre_failed.contains(hint.net_name.as_str());
                let net_cleared = net_previously_failed && !result.failed.contains(&hint.net_name);
                let components_reduced = post_components < pre_components;
                let components_not_worse = post_components <= pre_components;
                let proxy_conflicts_ok =
                    allow_proxy_conflict_increase || post_conflicts <= pre_conflicts;
                let accept = new_failures.is_empty()
                    && proxy_conflicts_ok
                    && post_failed_count <= pre_failed_count
                    && if net_previously_failed {
                        components_reduced
                            || (net_cleared && post_endpoint_joined && components_not_worse)
                    } else {
                        components_reduced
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
}
