//! Net-component patch passes — post-routing helpers that diagnose
//! committed routes by partitioning each net's geometry into connected
//! components, then propose new traces / vias to bridge across the
//! component boundaries:
//!
//! - **Net patch components**: DSU-based connected-component analysis
//!   over each net's committed segments + vias.
//! - **Component patch candidates**: enumerates legal stitches between
//!   components (including pad-access endpoints) and scores them.
//! - **Auto-component-patch hints**: synthesises hint records from the
//!   diagnosis when the orchestrator hasn't supplied any.
//! - **Hole-clearance checks**: pre-commit guards that drop candidates
//!   whose vias would violate PTH/via-to-via clearances.
//! - **Detailed-ECO routing**: re-routes a single net through the patch
//!   region with relaxed obstacles when a candidate stitch is rejected
//!   by the standard router.
//! - **Pipeline entry points**: `apply_net_component_patch_hints*` and
//!   `drop_orphan_via_hints` exposed for the orchestrator.

use crate::collision_sweeps::*;
use crate::patch_hints::*;
use crate::rescue::*;
use crate::router::{
    build_rescue_obstacles_with_physical_layers, extend_route_results_from_route3d,
    guided_dist_2d, project_point_onto_segment, remove_net_geometry, rescue_geometry_validation_enabled,
    route_one_net_3d, signal_layer_index, via_signal_layers,
    DirectPatchHint, NetComponentPatchCandidateKey, NetComponentPatchHint,
    NetComponentPatchOutcome, OrphanCleanupHint, RoutingConfig, RoutingResult, ViaResult,
};

#[derive(Debug, Clone)]
pub(crate) struct NetPatchPoint {
    pub(crate) point: (f64, f64, u8),
    pub(crate) label: &'static str,
}

#[derive(Debug, Clone)]
pub(crate) struct NetPatchSegment {
    pub(crate) a: (f64, f64),
    pub(crate) b: (f64, f64),
    pub(crate) layer: u8,
}

#[derive(Debug, Clone, Default)]
pub(crate) struct NetPatchComponent {
    pub(crate) points: Vec<NetPatchPoint>,
}

#[derive(Debug, Default)]
pub(crate) struct NetPatchDsu {
    parent: Vec<usize>,
}

impl NetPatchDsu {
    pub(crate) fn push(&mut self) -> usize {
        let idx = self.parent.len();
        self.parent.push(idx);
        idx
    }

    pub(crate) fn find(&mut self, idx: usize) -> usize {
        let parent = self.parent[idx];
        if parent == idx {
            idx
        } else {
            let root = self.find(parent);
            self.parent[idx] = root;
            root
        }
    }

    pub(crate) fn union(&mut self, a: usize, b: usize) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra != rb {
            self.parent[rb] = ra;
        }
    }
}

#[derive(Debug, Clone)]
pub(crate) struct NetPatchCandidate {
    pub(crate) score: f64,
    pub(crate) distance: f64,
    pub(crate) a: (f64, f64, u8),
    pub(crate) a_label: &'static str,
    pub(crate) b: (f64, f64, u8),
    pub(crate) b_label: &'static str,
}

pub(crate) fn net_patch_quantized_point(point: (f64, f64, u8)) -> (i64, i64, u8) {
    const QUANT: f64 = 10_000.0;
    (
        (point.0 * QUANT).round() as i64,
        (point.1 * QUANT).round() as i64,
        point.2,
    )
}

pub(crate) fn net_patch_candidate_key(
    net_name: &str,
    candidate: &NetPatchCandidate,
) -> NetComponentPatchCandidateKey {
    NetComponentPatchCandidateKey::from_points(net_name, candidate.a, candidate.b)
}

pub(crate) fn net_patch_point_to_segment_distance(point: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    project_point_onto_segment(point, a, b)
        .map(|projected| guided_dist_2d(point, projected))
        .unwrap_or_else(|| guided_dist_2d(point, a))
}

pub(crate) fn net_patch_evidence_distance(point: (f64, f64, u8), hint: &NetComponentPatchHint) -> f64 {
    hint.evidence
        .iter()
        .map(|evidence| {
            let layer_penalty = if evidence.2 == point.2 { 0.0 } else { 0.25 };
            guided_dist_2d((point.0, point.1), (evidence.0, evidence.1)) + layer_penalty
        })
        .min_by(|a, b| a.total_cmp(b))
        .unwrap_or(0.0)
}

pub(crate) fn net_patch_pad_layers(layer: u8, config: &RoutingConfig) -> Vec<u8> {
    if layer == crate::obstacles::LAYER_ALL {
        (0..config.stackup.num_layers)
            .map(|idx| idx as u8)
            .collect()
    } else if (layer as usize) < config.stackup.num_layers {
        vec![layer]
    } else {
        Vec::new()
    }
}

pub(crate) fn net_patch_pad_access_points(x: f64, y: f64, hw: f64, hh: f64, layer: u8) -> Vec<(f64, f64, u8)> {
    const ACCESS_FRACTION: f64 = 0.75;
    const MAX_ACCESS_OFFSET_MM: f64 = 0.50;
    const MIN_ACCESS_OFFSET_MM: f64 = 0.03;

    let dx = (hw * ACCESS_FRACTION).min(MAX_ACCESS_OFFSET_MM);
    let dy = (hh * ACCESS_FRACTION).min(MAX_ACCESS_OFFSET_MM);
    let mut points = Vec::new();

    if dx >= MIN_ACCESS_OFFSET_MM {
        points.push((x + dx, y, layer));
        points.push((x - dx, y, layer));
    }
    if dy >= MIN_ACCESS_OFFSET_MM {
        points.push((x, y + dy, layer));
        points.push((x, y - dy, layer));
    }
    if dx >= MIN_ACCESS_OFFSET_MM && dy >= MIN_ACCESS_OFFSET_MM {
        let diag_x = dx * std::f64::consts::FRAC_1_SQRT_2;
        let diag_y = dy * std::f64::consts::FRAC_1_SQRT_2;
        points.push((x + diag_x, y + diag_y, layer));
        points.push((x + diag_x, y - diag_y, layer));
        points.push((x - diag_x, y + diag_y, layer));
        points.push((x - diag_x, y - diag_y, layer));
    }

    points
}

pub(crate) fn net_patch_legal_pad_access_points(
    net_name: &str,
    x: f64,
    y: f64,
    hw: f64,
    hh: f64,
    layer: u8,
    obstacles: &crate::obstacles::LayeredObstacles,
) -> Vec<(f64, f64, u8)> {
    let mut points = net_patch_pad_access_points(x, y, hw, hh, layer);
    points.retain(|&(ax, ay, access_layer)| {
        !obstacles.blocks_segment_on_layer(x, y, ax, ay, access_layer, Some(net_name))
            && !obstacles.blocks_segment_on_layer(ax, ay, ax, ay, access_layer, Some(net_name))
    });
    points
}

pub(crate) fn build_net_patch_components(
    net_name: &str,
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) -> Vec<NetPatchComponent> {
    const TOUCH_TOLERANCE_MM: f64 = 1e-4;

    let mut dsu = NetPatchDsu::default();
    let mut points = Vec::<NetPatchPoint>::new();
    let mut segments = Vec::<(usize, NetPatchSegment)>::new();

    let mut add_point = |point: (f64, f64, u8), label: &'static str, dsu: &mut NetPatchDsu| {
        let idx = dsu.push();
        points.push(NetPatchPoint { point, label });
        idx
    };

    for route in result
        .routes
        .iter()
        .filter(|route| route.net_name == net_name)
    {
        let Some(layer) = signal_layer_index(&config.stackup, &route.layer) else {
            continue;
        };
        for window in route.points.windows(2) {
            let a = add_point((window[0].0, window[0].1, layer), "track", &mut dsu);
            let b = add_point((window[1].0, window[1].1, layer), "track", &mut dsu);
            dsu.union(a, b);
            segments.push((
                a,
                NetPatchSegment {
                    a: window[0],
                    b: window[1],
                    layer,
                },
            ));
        }
    }

    for via in result.vias.iter().filter(|via| via.net_name == net_name) {
        let via_layers = via_signal_layers(via, 255, &config.stackup);
        let mut first_idx = None;
        for layer in via_layers {
            let idx = add_point((via.x, via.y, layer), "via", &mut dsu);
            if let Some(first) = first_idx {
                dsu.union(first, idx);
            } else {
                first_idx = Some(idx);
            }
        }
    }

    let pad_access_obstacles =
        build_rescue_obstacles_with_physical_layers(net_name, result, pad_pos, config, 0.05, None);

    if let Some(pads) = pad_pos.get(net_name) {
        for &(x, y, hw, hh, layer, _shape, _radius) in pads {
            let mut center_indices = Vec::new();
            for pad_layer in net_patch_pad_layers(layer, config) {
                let center_idx = add_point((x, y, pad_layer), "pad", &mut dsu);
                center_indices.push(center_idx);
                for access in net_patch_legal_pad_access_points(
                    net_name,
                    x,
                    y,
                    hw,
                    hh,
                    pad_layer,
                    &pad_access_obstacles,
                ) {
                    let access_idx = add_point(access, "pad-access", &mut dsu);
                    dsu.union(center_idx, access_idx);
                }
            }
            if layer == crate::obstacles::LAYER_ALL {
                // A through-hole pad is one plated barrel, not separate copper
                // islands on each signal layer. Keeping the barrel connected in
                // the component graph prevents ECO patching from adding vias
                // next to an already-conductive PTH just to stitch layers.
                for pair in center_indices.windows(2) {
                    dsu.union(pair[0], pair[1]);
                }
            }
        }
    }

    let mut by_coord = std::collections::HashMap::<(i64, i64, u8), usize>::new();
    for idx in 0..points.len() {
        let key = net_patch_quantized_point(points[idx].point);
        if let Some(prev) = by_coord.insert(key, idx) {
            dsu.union(prev, idx);
        }
    }

    for (seg_anchor_idx, segment) in &segments {
        for idx in 0..points.len() {
            let point = points[idx].point;
            if point.2 != segment.layer {
                continue;
            }
            let distance =
                net_patch_point_to_segment_distance((point.0, point.1), segment.a, segment.b);
            if distance <= TOUCH_TOLERANCE_MM {
                dsu.union(*seg_anchor_idx, idx);
            }
        }
    }

    let mut by_root = std::collections::HashMap::<usize, NetPatchComponent>::new();
    for (idx, point) in points.into_iter().enumerate() {
        let root = dsu.find(idx);
        let component = by_root.entry(root).or_default();
        component.points.push(point);
    }

    let mut components: Vec<NetPatchComponent> = by_root.into_values().collect();
    components.retain(|component| !component.points.is_empty());
    components.sort_by(|a, b| {
        let a_min = a
            .points
            .iter()
            .map(|point| net_patch_quantized_point(point.point))
            .min()
            .unwrap_or((0, 0, 0));
        let b_min = b
            .points
            .iter()
            .map(|point| net_patch_quantized_point(point.point))
            .min()
            .unwrap_or((0, 0, 0));
        a_min.cmp(&b_min)
    });
    components
}

pub(crate) fn net_patch_component_contains_point(
    component: &NetPatchComponent,
    point: (f64, f64, u8),
    tolerance_mm: f64,
) -> bool {
    component.points.iter().any(|candidate| {
        candidate.point.2 == point.2
            && guided_dist_2d((candidate.point.0, candidate.point.1), (point.0, point.1))
                <= tolerance_mm
    })
}

pub(crate) fn direct_patch_endpoints_joined(
    net_name: &str,
    a: (f64, f64, u8),
    b: (f64, f64, u8),
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) -> bool {
    const ENDPOINT_JOIN_TOLERANCE_MM: f64 = 0.01;
    build_net_patch_components(net_name, result, pad_pos, config)
        .iter()
        .any(|component| {
            net_patch_component_contains_point(component, a, ENDPOINT_JOIN_TOLERANCE_MM)
                && net_patch_component_contains_point(component, b, ENDPOINT_JOIN_TOLERANCE_MM)
        })
}

pub(crate) fn direct_patch_ref_is_synthetic(ref_name: &str, pad_name: &str) -> bool {
    let ref_lower = ref_name.to_ascii_lowercase();
    let pad_lower = pad_name.to_ascii_lowercase();
    ref_lower.starts_with("track@")
        || ref_lower.starts_with("via@")
        || ref_lower.starts_with("blind via@")
        || matches!(pad_lower.as_str(), "track" | "via" | "blind via")
}

pub(crate) fn direct_patch_synthetic_endpoints_present(
    hint: &DirectPatchHint,
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) -> bool {
    const SYNTHETIC_ENDPOINT_TOLERANCE_MM: f64 = 0.05;
    let needs_a = direct_patch_ref_is_synthetic(&hint.a_ref, &hint.a_pad);
    let needs_b = direct_patch_ref_is_synthetic(&hint.b_ref, &hint.b_pad);
    if !needs_a && !needs_b {
        return true;
    }
    let components = build_net_patch_components(&hint.net_name, result, pad_pos, config);
    let contains = |point| {
        components.iter().any(|component| {
            net_patch_component_contains_point(component, point, SYNTHETIC_ENDPOINT_TOLERANCE_MM)
        })
    };
    (!needs_a || contains(hint.a)) && (!needs_b || contains(hint.b))
}

pub(crate) fn sorted_component_patch_points(
    component: &NetPatchComponent,
    hint: &NetComponentPatchHint,
) -> Vec<NetPatchPoint> {
    const MAX_POINTS_PER_COMPONENT: usize = 10;

    let mut points = component.points.clone();
    points.sort_by(|a, b| {
        net_patch_evidence_distance(a.point, hint)
            .total_cmp(&net_patch_evidence_distance(b.point, hint))
            .then_with(|| {
                guided_dist_2d((a.point.0, a.point.1), (0.0, 0.0))
                    .total_cmp(&guided_dist_2d((b.point.0, b.point.1), (0.0, 0.0)))
            })
            .then(a.point.2.cmp(&b.point.2))
            .then(a.label.cmp(b.label))
    });

    let mut seen = std::collections::HashSet::new();
    points.retain(|point| seen.insert(net_patch_quantized_point(point.point)));
    points.truncate(MAX_POINTS_PER_COMPONENT);
    points
}

pub(crate) fn build_net_component_patch_candidates(
    components: &[NetPatchComponent],
    hint: &NetComponentPatchHint,
) -> Vec<NetPatchCandidate> {
    const MAX_COMPONENT_PATCH_CANDIDATES: usize = 48;

    let mut candidates = Vec::new();
    let mut seen = std::collections::HashSet::new();
    let point_sets: Vec<Vec<NetPatchPoint>> = components
        .iter()
        .map(|component| sorted_component_patch_points(component, hint))
        .collect();

    for i in 0..point_sets.len() {
        for j in (i + 1)..point_sets.len() {
            for a in &point_sets[i] {
                for b in &point_sets[j] {
                    let distance = guided_dist_2d((a.point.0, a.point.1), (b.point.0, b.point.1));
                    if distance < 1e-6 && a.point.2 == b.point.2 {
                        continue;
                    }
                    if distance > hint.max_distance_mm {
                        continue;
                    }
                    let a_key = net_patch_quantized_point(a.point);
                    let b_key = net_patch_quantized_point(b.point);
                    let key = if a_key <= b_key {
                        (a_key, b_key)
                    } else {
                        (b_key, a_key)
                    };
                    if !seen.insert(key) {
                        continue;
                    }

                    let evidence_score = net_patch_evidence_distance(a.point, hint)
                        .min(net_patch_evidence_distance(b.point, hint));
                    let layer_penalty = if a.point.2 == b.point.2 { 0.0 } else { 0.10 };
                    candidates.push(NetPatchCandidate {
                        score: distance + evidence_score * 0.25 + layer_penalty,
                        distance,
                        a: a.point,
                        a_label: a.label,
                        b: b.point,
                        b_label: b.label,
                    });
                }
            }
        }
    }

    candidates.sort_by(|a, b| {
        a.score
            .total_cmp(&b.score)
            .then_with(|| a.distance.total_cmp(&b.distance))
            .then(a.a.2.cmp(&b.a.2))
            .then(a.b.2.cmp(&b.b.2))
    });
    candidates.truncate(MAX_COMPONENT_PATCH_CANDIDATES);
    candidates
}

pub(crate) fn build_auto_net_component_patch_hints(
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) -> Vec<NetComponentPatchHint> {
    const MAX_AUTO_COMPONENT_HINTS_TOTAL: usize = 16;
    const MAX_AUTO_COMPONENT_BRIDGE_MM: f64 = 6.0;

    let max_distance_mm = std::env::var("KVM_AUTO_COMPONENT_PATCH_MAX_MM")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(MAX_AUTO_COMPONENT_BRIDGE_MM);

    let mut ranked: Vec<(f64, NetComponentPatchHint)> = Vec::new();
    let mut net_names: Vec<&String> = pad_pos
        .keys()
        .filter(|net| !net.starts_with("__"))
        .collect();
    net_names.sort();

    for net_name in net_names {
        let components = build_net_patch_components(net_name, result, pad_pos, config);
        if components.len() <= 1 {
            continue;
        }
        let hint = NetComponentPatchHint {
            net_name: net_name.clone(),
            evidence: Vec::new(),
            max_distance_mm,
        };
        let candidates = build_net_component_patch_candidates(&components, &hint);
        let Some(best) = candidates.first() else {
            continue;
        };
        ranked.push((best.distance, hint));
    }

    ranked.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.net_name.cmp(&b.1.net_name)));
    ranked.truncate(MAX_AUTO_COMPONENT_HINTS_TOTAL);
    ranked.into_iter().map(|(_, hint)| hint).collect()
}

pub(crate) fn component_patch_min_pth_hole_clearance_mm() -> f64 {
    std::env::var("KVM_COMPONENT_PATCH_MIN_PTH_HOLE_CLEARANCE_MM")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(0.65)
}

pub(crate) fn component_patch_min_via_hole_clearance_mm() -> f64 {
    std::env::var("KVM_COMPONENT_PATCH_MIN_VIA_HOLE_CLEARANCE_MM")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(0.25)
}

#[derive(Debug, Clone)]
pub(crate) struct HoleClearanceIssue {
    pub(crate) reason: String,
    pub(crate) blockers: Vec<String>,
    pub(crate) x: f64,
    pub(crate) y: f64,
    pub(crate) keepout_radius: f64,
}

pub(crate) fn component_patch_hole_clearance_issue(
    vias: &[ViaResult],
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
) -> Option<HoleClearanceIssue> {
    if vias.is_empty() {
        return None;
    }

    const SAME_NET_SAME_SITE_TOL_MM: f64 = 0.005;
    let same_net_same_site_sq = SAME_NET_SAME_SITE_TOL_MM * SAME_NET_SAME_SITE_TOL_MM;
    let min_via_clearance = component_patch_min_via_hole_clearance_mm();
    let min_via_clearance_sq = min_via_clearance * min_via_clearance;
    let min_pth_clearance = component_patch_min_pth_hole_clearance_mm();
    let min_pth_clearance_sq = min_pth_clearance * min_pth_clearance;

    for via in vias {
        for existing in &result.vias {
            let dx = via.x - existing.x;
            let dy = via.y - existing.y;
            let dist_sq = dx * dx + dy * dy;
            if via.net_name == existing.net_name && dist_sq <= same_net_same_site_sq {
                // Canonicalization will merge same-net same-site layer spans.
                continue;
            }
            if dist_sq < min_via_clearance_sq {
                return Some(HoleClearanceIssue {
                    reason: format!(
                        "via ({:.3},{:.3}) too close to existing via ({:.3},{:.3})",
                        via.x, via.y, existing.x, existing.y
                    ),
                    blockers: vec![existing.net_name.clone()],
                    x: via.x,
                    y: via.y,
                    keepout_radius: min_via_clearance,
                });
            }
        }

        for (pad_net, pads) in pad_pos {
            if pad_net.starts_with("__") && !pad_net.starts_with("__pth_obstacle__") {
                continue;
            }
            for &(px, py, phw, phh, pad_layer, _shape, _rratio) in pads {
                if pad_layer != crate::obstacles::LAYER_ALL || phw < 0.05 || phh < 0.05 {
                    continue;
                }
                let dx = via.x - px;
                let dy = via.y - py;
                if dx * dx + dy * dy < min_pth_clearance_sq {
                    let real = pad_net
                        .strip_prefix("__pth_obstacle__")
                        .unwrap_or(pad_net.as_str())
                        .to_string();
                    return Some(HoleClearanceIssue {
                        reason: format!(
                            "via ({:.3},{:.3}) too close to PTH pad {} ({:.3},{:.3})",
                            via.x, via.y, pad_net, px, py
                        ),
                        blockers: vec![real],
                        x: via.x,
                        y: via.y,
                        keepout_radius: min_pth_clearance,
                    });
                }
            }
        }
    }

    None
}

#[cfg(test)]
pub(crate) fn component_patch_hole_clearance_violation(
    vias: &[ViaResult],
    result: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
) -> Option<String> {
    component_patch_hole_clearance_issue(vias, result, pad_pos).map(|issue| issue.reason)
}

pub(crate) fn detailed_eco_router_enabled() -> bool {
    std::env::var("KVM_DETAILED_ECO_ROUTER")
        .map(|value| value != "0")
        .unwrap_or(true)
}

pub(crate) fn detailed_eco_max_blockers() -> usize {
    std::env::var("KVM_DETAILED_ECO_MAX_BLOCKERS")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(2)
}

pub(crate) fn detailed_eco_max_pins() -> usize {
    std::env::var("KVM_DETAILED_ECO_MAX_PINS")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(6)
}

pub(crate) fn detailed_eco_reroutable_net(
    net_name: &str,
    target_net: &str,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
) -> bool {
    if net_name == target_net || net_name.starts_with("__") {
        return false;
    }
    if net_name.starts_with("unconnected-(")
        || net_name.starts_with("nonet_")
        || net_name.starts_with("Net-(")
    {
        return false;
    }
    let Some(pins) = pad_pos.get(net_name) else {
        return false;
    };
    let max_pins = detailed_eco_max_pins();
    (2..=max_pins).contains(&pins.len())
}

pub(crate) fn detailed_eco_blockers_from_rejection(
    target_net: &str,
    pre_failed: &std::collections::HashSet<String>,
    pre_record_count: usize,
    rejected: &RoutingResult,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    extra_blockers: &[String],
) -> Vec<String> {
    let mut weights = std::collections::HashMap::<String, usize>::new();
    let mut order = Vec::<String>::new();
    let mut add = |net_name: &str, weight: usize| {
        if !detailed_eco_reroutable_net(net_name, target_net, pad_pos) {
            return;
        }
        if !weights.contains_key(net_name) {
            order.push(net_name.to_string());
        }
        *weights.entry(net_name.to_string()).or_insert(0) += weight;
    };

    for blocker in extra_blockers {
        add(blocker, 4);
    }
    for failed in &rejected.failed {
        if !pre_failed.contains(failed.as_str()) {
            add(failed, 3);
        }
    }
    for record in rejected.failure_records.iter().skip(pre_record_count) {
        if record.net_name != target_net {
            add(&record.net_name, 2);
        }
        for blocker in &record.blockers {
            add(blocker, 1);
        }
    }

    order.sort_by(|a, b| {
        weights
            .get(b)
            .unwrap_or(&0)
            .cmp(weights.get(a).unwrap_or(&0))
            .then(a.cmp(b))
    });
    order.truncate(detailed_eco_max_blockers());
    order
}

#[derive(Debug, Clone)]
pub(crate) struct DetailedEcoPatchCommit {
    pub(crate) blockers: Vec<String>,
    pub(crate) components_before: usize,
    pub(crate) components_after: usize,
    pub(crate) failed_before: usize,
    pub(crate) failed_after: usize,
    pub(crate) conflicts_before: usize,
    pub(crate) conflicts_after: usize,
}

pub(crate) fn run_component_patch_detailed_eco(
    pre: &RoutingResult,
    hint: &NetComponentPatchHint,
    candidate: &NetPatchCandidate,
    blockers: &[String],
    patch_clearance: f64,
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    physical_layers: Option<&[String]>,
) -> Option<(RoutingResult, DetailedEcoPatchCommit)> {
    if !detailed_eco_router_enabled() || blockers.is_empty() {
        return None;
    }

    let pre_components = build_net_patch_components(&hint.net_name, pre, pad_pos, config).len();
    if pre_components <= 1 {
        return None;
    }
    let pre_failed: std::collections::HashSet<String> = pre.failed.iter().cloned().collect();
    let pre_failed_count = pre.failed.len();
    let pre_conflicts = routing_proxy_conflicts(pre, config);

    for blocker_count in 1..=blockers.len().min(detailed_eco_max_blockers()) {
        let active_blockers = &blockers[..blocker_count];
        let mut txn = pre.clone();
        for blocker in active_blockers {
            remove_net_geometry(&mut txn, blocker);
        }
        txn.refresh_fragment_index(config);

        let obstacles = build_rescue_obstacles_with_physical_layers(
            &hint.net_name,
            &txn,
            pad_pos,
            config,
            patch_clearance,
            physical_layers,
        );
        let Some((route3d, vias)) = route_one_net_3d(
            &hint.net_name,
            candidate.a,
            candidate.b,
            &obstacles,
            &config.stackup,
            &config.cost_model,
            config.trace_width,
            patch_clearance,
        ) else {
            continue;
        };

        let mut patch_routes = Vec::new();
        let mut patch_vias = Vec::new();
        extend_route_results_from_route3d(
            &hint.net_name,
            &route3d,
            &vias,
            config,
            &mut patch_routes,
            &mut patch_vias,
        );
        if patch_routes.is_empty() && patch_vias.is_empty() {
            continue;
        }
        if let Some(reason) = rescue_geometry_validation_enabled()
            .then(|| candidate_geometry_collision(&patch_routes, &patch_vias, &txn, config))
            .flatten()
        {
            eprintln!(
                "  detailed-eco: {} rejected with blockers {:?}: pre-commit geometry validation: {}",
                hint.net_name, active_blockers, reason
            );
            continue;
        }
        if let Some(issue) = component_patch_hole_clearance_issue(&patch_vias, &txn, pad_pos) {
            eprintln!(
                "  detailed-eco: {} rejected with blockers {:?}: {}",
                hint.net_name, active_blockers, issue.reason
            );
            continue;
        }

        txn.routes.extend(patch_routes);
        txn.vias.extend(patch_vias);
        txn.refresh_fragment_index(config);

        let mut rerouted_all = true;
        for blocker in active_blockers {
            let mut protected = std::collections::HashSet::from([hint.net_name.clone()]);
            if repair_net_with_recursive_shove(
                blocker,
                &mut txn,
                pad_pos,
                config,
                0.05,
                physical_layers,
                recursive_shove_depth(),
                &mut protected,
            ) {
                txn.failed.retain(|failed| failed != blocker);
                txn.refresh_fragment_index(config);
            } else {
                rerouted_all = false;
                eprintln!(
                    "  detailed-eco: {} blocker reroute failed for {}",
                    hint.net_name, blocker
                );
                break;
            }
        }
        if !rerouted_all {
            continue;
        }

        sweep_via_track_collisions_with_physical_layers(
            &mut txn,
            &config.stackup,
            physical_layers,
            "detailed-eco",
        );
        sweep_via_via_collisions_with_physical_layers(
            &mut txn,
            &config.stackup,
            physical_layers,
            "detailed-eco",
        );
        sweep_via_pad_collisions(&mut txn, &config.stackup, pad_pos, "detailed-eco");
        sweep_trace_pad_collisions(&mut txn, &config.stackup, pad_pos, "detailed-eco");
        sweep_trace_trace_collisions(&mut txn, &config.stackup, "detailed-eco");
        txn.refresh_fragment_index(config);

        let post_components = build_net_patch_components(&hint.net_name, &txn, pad_pos, config)
            .len()
            .max(1);
        if post_components <= 1 {
            txn.failed.retain(|failed| failed != &hint.net_name);
        }
        let post_failed_count = txn.failed.len();
        let post_conflicts = routing_proxy_conflicts(&txn, config);
        let active: std::collections::HashSet<&str> =
            active_blockers.iter().map(|s| s.as_str()).collect();
        let new_failures: Vec<String> = txn
            .failed
            .iter()
            .filter(|failed| {
                !pre_failed.contains(failed.as_str())
                    && failed.as_str() != hint.net_name
                    && !active.contains(failed.as_str())
            })
            .cloned()
            .collect();
        let unresolved_touched: Vec<String> = std::iter::once(hint.net_name.as_str())
            .chain(active.iter().copied())
            .filter(|net| txn.failed.iter().any(|failed| failed == *net))
            .map(str::to_string)
            .collect();

        let accept = new_failures.is_empty()
            && unresolved_touched.is_empty()
            && post_failed_count <= pre_failed_count
            && post_components < pre_components
            && (component_patch_allow_proxy_conflict_increase() || post_conflicts <= pre_conflicts);

        if accept {
            return Some((
                txn,
                DetailedEcoPatchCommit {
                    blockers: active_blockers.to_vec(),
                    components_before: pre_components,
                    components_after: post_components,
                    failed_before: pre_failed_count,
                    failed_after: post_failed_count,
                    conflicts_before: pre_conflicts,
                    conflicts_after: post_conflicts,
                },
            ));
        }

        eprintln!(
            "  detailed-eco: {} reverted blockers {:?} (components {} -> {}, unresolved={:?}, new_failures={:?}, failed {} -> {}, conflicts {} -> {})",
            hint.net_name,
            active_blockers,
            pre_components,
            post_components,
            unresolved_touched,
            new_failures,
            pre_failed_count,
            post_failed_count,
            pre_conflicts,
            post_conflicts,
        );
    }

    None
}

pub fn apply_net_component_patch_hints(
    result: &mut RoutingResult,
    hints: &[NetComponentPatchHint],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) -> usize {
    apply_net_component_patch_hints_excluding(
        result,
        hints,
        pad_pos,
        config,
        &std::collections::HashSet::new(),
    )
    .applied
}

pub fn apply_net_component_patch_hints_excluding(
    result: &mut RoutingResult,
    hints: &[NetComponentPatchHint],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    rejected_candidates: &std::collections::HashSet<NetComponentPatchCandidateKey>,
) -> NetComponentPatchOutcome {
    apply_net_component_patch_hints_excluding_with_physical_layers(
        result,
        hints,
        pad_pos,
        config,
        rejected_candidates,
        None,
    )
}

pub(crate) fn apply_net_component_patch_hints_excluding_with_physical_layers(
    result: &mut RoutingResult,
    hints: &[NetComponentPatchHint],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
    rejected_candidates: &std::collections::HashSet<NetComponentPatchCandidateKey>,
    physical_layers: Option<&[String]>,
) -> NetComponentPatchOutcome {
    if hints.is_empty() {
        return NetComponentPatchOutcome::default();
    }
    result.refresh_fragment_index(config);

    const PATCH_CLEARANCE_PASSES: [f64; 3] = [0.05, 0.025, 0.0];
    const MAX_COMPONENT_PATCHES_PER_NET: usize = 3;
    const MAX_COMPONENT_PATCH_HOLE_RETRIES: usize = 4;
    // Total A*-based candidate attempts (across all candidates × clearances ×
    // hole-retries) for a single hint. The component-patch path is the
    // most expensive routing surface — each call rebuilds the product
    // graph with full pin-access oracle access-node injection, so a hint
    // with many candidates that all hit hole-spacing rejection can spend
    // ~10s per attempt. Cap the total at this budget to keep one
    // pathological hint from spending the whole route timeout (observed
    // empirically: AVDD33_FILT under hard filter-island reservation hit
    // 200+ component-patch attempts in 600s before timing out).
    const MAX_COMPONENT_PATCH_TOTAL_ATTEMPTS: usize = 24;

    let mut outcome = NetComponentPatchOutcome::default();
    let mut patches_per_net = std::collections::HashMap::<String, usize>::new();

    for hint in hints {
        if patches_per_net.get(&hint.net_name).copied().unwrap_or(0)
            >= MAX_COMPONENT_PATCHES_PER_NET
        {
            continue;
        }

        let components = build_net_patch_components(&hint.net_name, result, pad_pos, config);
        if components.len() <= 1 {
            result.failed.retain(|failed| failed != &hint.net_name);
            continue;
        }

        let candidates = build_net_component_patch_candidates(&components, hint);
        if candidates.is_empty() {
            continue;
        }
        let mut total_attempts: usize = 0;

        for candidate in candidates {
            if total_attempts >= MAX_COMPONENT_PATCH_TOTAL_ATTEMPTS {
                eprintln!(
                    "  component-patch: {} hint exhausted budget ({} attempts) — abandoning further candidates",
                    hint.net_name, total_attempts
                );
                break;
            }
            let candidate_key = net_patch_candidate_key(&hint.net_name, &candidate);
            if rejected_candidates.contains(&candidate_key) {
                continue;
            }

            let mut routed_patch = None;
            let mut rejected_hole_issue = None;
            'clearance_passes: for patch_clearance in PATCH_CLEARANCE_PASSES {
                let mut obstacles = build_rescue_obstacles_with_physical_layers(
                    &hint.net_name,
                    result,
                    pad_pos,
                    config,
                    patch_clearance,
                    physical_layers,
                );

                for _retry in 0..MAX_COMPONENT_PATCH_HOLE_RETRIES {
                    total_attempts += 1;
                    if total_attempts > MAX_COMPONENT_PATCH_TOTAL_ATTEMPTS {
                        break 'clearance_passes;
                    }
                    let Some((route3d, vias)) = route_one_net_3d(
                        &hint.net_name,
                        candidate.a,
                        candidate.b,
                        &obstacles,
                        &config.stackup,
                        &config.cost_model,
                        config.trace_width,
                        patch_clearance,
                    ) else {
                        break;
                    };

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
                    if net_routes.is_empty() && net_vias.is_empty() {
                        break;
                    }

                    if let Some(issue) =
                        component_patch_hole_clearance_issue(&net_vias, result, pad_pos)
                    {
                        rejected_hole_issue = Some((issue.clone(), patch_clearance));
                        obstacles.push(crate::obstacles::Obstacle::from_pad(
                            issue.x,
                            issue.y,
                            issue.keepout_radius,
                            issue.keepout_radius,
                            0.0,
                            "__component_patch_hole_keepout__",
                            crate::obstacles::LAYER_ALL,
                        ));
                        continue;
                    }

                    routed_patch = Some((net_routes, net_vias, patch_clearance));
                    break;
                }
                if routed_patch.is_some() {
                    break;
                }
            }
            let Some((net_routes, net_vias, patch_clearance)) = routed_patch else {
                if let Some((issue, patch_clearance)) = rejected_hole_issue {
                    eprintln!(
                        "  component-patch: {} candidate rejected by hole spacing: {}",
                        hint.net_name, issue.reason
                    );
                    let pre = result.clone();
                    let pre_failed: std::collections::HashSet<String> =
                        pre.failed.iter().cloned().collect();
                    let pre_record_count = pre.failure_records.len();
                    let blockers = detailed_eco_blockers_from_rejection(
                        &hint.net_name,
                        &pre_failed,
                        pre_record_count,
                        &pre,
                        pad_pos,
                        &issue.blockers,
                    );
                    if let Some((txn, eco)) = run_component_patch_detailed_eco(
                        &pre,
                        hint,
                        &candidate,
                        &blockers,
                        patch_clearance,
                        pad_pos,
                        config,
                        physical_layers,
                    ) {
                        eprintln!(
                            "  detailed-eco: {} committed by rerouting {:?} (components {} -> {}, failed {} -> {}, conflicts {} -> {})",
                            hint.net_name,
                            eco.blockers,
                            eco.components_before,
                            eco.components_after,
                            eco.failed_before,
                            eco.failed_after,
                            eco.conflicts_before,
                            eco.conflicts_after,
                        );
                        *result = txn;
                        *patches_per_net.entry(hint.net_name.clone()).or_insert(0) += 1;
                        outcome.applied += 1;
                        outcome.accepted_candidates.push(candidate_key.clone());
                        break;
                    }
                }
                continue;
            };

            let pre = result.clone();
            let pre_components = components.len();
            let pre_failed: std::collections::HashSet<String> =
                pre.failed.iter().cloned().collect();
            let pre_failed_count = pre.failed.len();
            let pre_conflicts = routing_proxy_conflicts(&pre, config);
            let pre_record_count = pre.failure_records.len();

            eprintln!(
                "  component-patch: {} bridge {} L{} → {} L{} ({:.2} mm, clearance {:.3}, {} component(s))",
                hint.net_name,
                candidate.a_label,
                candidate.a.2,
                candidate.b_label,
                candidate.b.2,
                candidate.distance,
                patch_clearance,
                pre_components,
            );
            result.routes.extend(net_routes);
            result.vias.extend(net_vias);
            result.refresh_fragment_index(config);

            sweep_via_track_collisions_with_physical_layers(
                result,
                &config.stackup,
                physical_layers,
                "post-component-patch",
            );
            sweep_via_via_collisions_with_physical_layers(
                result,
                &config.stackup,
                physical_layers,
                "post-component-patch",
            );
            sweep_via_pad_collisions(result, &config.stackup, pad_pos, "post-component-patch");
            sweep_trace_pad_collisions(result, &config.stackup, pad_pos, "post-component-patch");
            sweep_trace_trace_collisions(result, &config.stackup, "post-component-patch");

            let post_components =
                build_net_patch_components(&hint.net_name, result, pad_pos, config)
                    .len()
                    .max(1);
            if post_components <= 1 {
                result.failed.retain(|failed| failed != &hint.net_name);
            }

            let post_failed_count = result.failed.len();
            let post_conflicts = routing_proxy_conflicts(result, config);
            let new_failures: Vec<String> = result
                .failed
                .iter()
                .filter(|failed| !pre_failed.contains(failed.as_str()))
                .cloned()
                .collect();
            let accept = new_failures.is_empty()
                && post_failed_count <= pre_failed_count
                && post_components < pre_components
                && (component_patch_allow_proxy_conflict_increase()
                    || post_conflicts <= pre_conflicts);

            if accept {
                eprintln!(
                    "  component-patch: {} committed (components {} -> {}, failed {} -> {}, conflicts {} -> {})",
                    hint.net_name,
                    pre_components,
                    post_components,
                    pre_failed_count,
                    post_failed_count,
                    pre_conflicts,
                    post_conflicts,
                );
                *patches_per_net.entry(hint.net_name.clone()).or_insert(0) += 1;
                outcome.applied += 1;
                outcome.accepted_candidates.push(candidate_key);
                break;
            }

            let blockers = detailed_eco_blockers_from_rejection(
                &hint.net_name,
                &pre_failed,
                pre_record_count,
                result,
                pad_pos,
                &[],
            );
            if let Some((txn, eco)) = run_component_patch_detailed_eco(
                &pre,
                hint,
                &candidate,
                &blockers,
                patch_clearance,
                pad_pos,
                config,
                physical_layers,
            ) {
                eprintln!(
                    "  detailed-eco: {} committed by rerouting {:?} (components {} -> {}, failed {} -> {}, conflicts {} -> {})",
                    hint.net_name,
                    eco.blockers,
                    eco.components_before,
                    eco.components_after,
                    eco.failed_before,
                    eco.failed_after,
                    eco.conflicts_before,
                    eco.conflicts_after,
                );
                *result = txn;
                *patches_per_net.entry(hint.net_name.clone()).or_insert(0) += 1;
                outcome.applied += 1;
                outcome.accepted_candidates.push(candidate_key);
                break;
            }

            eprintln!(
                "  component-patch: {} reverted (components {} -> {}, new_failures={:?}, failed {} -> {}, conflicts {} -> {})",
                hint.net_name,
                pre_components,
                post_components,
                new_failures,
                pre_failed_count,
                post_failed_count,
                pre_conflicts,
                post_conflicts,
            );
            *result = pre;
        }
    }

    if outcome.applied > 0 {
        eprintln!(
            "  component-patch: committed {} net-level bridge(s)",
            outcome.applied
        );
        result.refresh_fragment_index(config);
    }
    outcome
}

pub fn drop_orphan_via_hints(
    result: &mut RoutingResult,
    hints: &[OrphanCleanupHint],
    pad_pos: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    config: &RoutingConfig,
) -> usize {
    if hints.is_empty() || result.vias.is_empty() {
        return 0;
    }

    let mut drop_indices = std::collections::HashSet::<usize>::new();

    for hint in hints {
        let components = build_net_patch_components(&hint.net_name, result, pad_pos, config);
        let Some(component) = components.iter().find(|component| {
            component.points.iter().any(|point| {
                point.label == "via"
                    && (hint.location.2 == crate::obstacles::LAYER_ALL
                        || point.point.2 == hint.location.2)
                    && guided_dist_2d(
                        (point.point.0, point.point.1),
                        (hint.location.0, hint.location.1),
                    ) <= hint.radius_mm
            })
        }) else {
            continue;
        };

        if component
            .points
            .iter()
            .any(|point| point.label == "pad" || point.label == "track")
        {
            continue;
        }

        for (idx, via) in result.vias.iter().enumerate() {
            if via.net_name != hint.net_name {
                continue;
            }
            if guided_dist_2d((via.x, via.y), (hint.location.0, hint.location.1)) <= hint.radius_mm
            {
                drop_indices.insert(idx);
            }
        }
    }

    if drop_indices.is_empty() {
        return 0;
    }

    let mut drops: Vec<_> = drop_indices.into_iter().collect();
    drops.sort_unstable();
    let dropped_count = drops.len();
    for idx in drops.into_iter().rev() {
        let via = result.vias.remove(idx);
        eprintln!(
            "  orphan-cleanup: drop isolated {} via ({:.3},{:.3}) {}↔{}",
            via.net_name, via.x, via.y, via.layers.0, via.layers.1
        );
    }

    result.refresh_fragment_index(config);
    dropped_count
}
