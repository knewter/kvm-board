//! Hint builders for multi-round routing feedback.
//!
//! Adapted from crates/pipeline/src/orchestrate.rs to work with pcb-detailed-router.
//! Phase 4.8 Layer B: adds DRC-driven guided rescue, short repair, direct patch,
//! and net-component patch hint builders.

use std::collections::{HashMap, HashSet};
use pcb_router::routing_types::{
    RoutingEventRecord, RoutingEventKind, EscapeSiteAvoidHint,
    GuidedRescueHint, GuidedRescueTargetKind, DirectPatchHint, NetComponentPatchHint, ShortRepairHint,
};
use pcb_router::geometry::Stackup;
use pcb_pipeline::feedback::{DrcResult, FailedEndpointKind};
use pcb_world::{SpatialWorld, WorldObject};

// ─── PadRefPosition ──────────────────────────────────────────────────────────

/// A pad position with net/ref/name metadata for use by hint builders.
#[derive(Debug, Clone)]
pub struct PadRefPosition {
    pub net_name: String,
    pub ref_name: String,
    pub pad_name: String,
    pub x: f64,
    pub y: f64,
    pub layer: u8,
}

/// Build pad_refs from world's Component + Pad objects.
///
/// Walks WorldObject::Pad, applies component rotation to the pad offset,
/// and emits one PadRefPosition per pad that has a net assignment.
pub fn pad_refs_from_world(world: &SpatialWorld, stackup: &Stackup) -> Vec<PadRefPosition> {
    use rustc_hash::FxHashMap;
    use pcb_world::RefDes;

    let layer_idx = |layer: &str| -> u8 {
        stackup.index_of(layer).unwrap_or(255)
    };

    // Build comp_pos lookup: ref_des -> (cx, cy, rotation_rad)
    let mut comp_pos: FxHashMap<RefDes, (f64, f64, f64)> = Default::default();
    for (_, e) in world.iter() {
        if let WorldObject::Component { ref_des, pos, rotation_rad, .. } = &e.object {
            comp_pos.insert(ref_des.clone(), (pos.0, pos.1, *rotation_rad));
        }
    }

    let mut out: Vec<PadRefPosition> = Vec::new();

    for (_, e) in world.iter() {
        if let WorldObject::Pad {
            component,
            name,
            net: Some(net),
            layer_set,
            offset,
            ..
        } = &e.object
        {
            let Some((cx, cy, theta)) = comp_pos.get(component).copied() else {
                continue;
            };

            // Apply rotation to pad offset
            let (s, c) = theta.sin_cos();
            let dx = c * offset.0 - s * offset.1;
            let dy = s * offset.0 + c * offset.1;
            let pad_x = cx + dx;
            let pad_y = cy + dy;

            // Layer index: use the first layer in the pad's layer_set
            let layer = layer_set.first().map(|l| layer_idx(l)).unwrap_or(255);

            out.push(PadRefPosition {
                net_name: net.as_str().to_string(),
                ref_name: component.as_str().to_string(),
                pad_name: name.clone(),
                x: pad_x,
                y: pad_y,
                layer,
            });
        }
    }

    // Sort for determinism
    out.sort_by(|a, b| {
        a.net_name.cmp(&b.net_name)
            .then(a.ref_name.cmp(&b.ref_name))
            .then(a.pad_name.cmp(&b.pad_name))
    });
    out
}

// ─── Internal helpers ─────────────────────────────────────────────────────────

fn bare_ref_name(reference: &str) -> &str {
    reference.rsplit('.').next().unwrap_or(reference)
}

#[derive(Debug, Clone)]
struct GuidedAnchorPoint {
    anchor_ref: String,
    anchor_pad: String,
    anchor: (f64, f64, u8),
}

fn guided_endpoint_signal_layers(
    endpoint: &pcb_pipeline::feedback::FailedConnectionEndpoint,
    stackup: &Stackup,
) -> Vec<u8> {
    let mut layers: Vec<u8> = endpoint
        .layers
        .iter()
        .filter_map(|layer_name| stackup.index_of(layer_name))
        .collect();
    layers.sort_unstable();
    layers.dedup();
    layers
}

fn guided_anchor_points(
    net_name: &str,
    endpoint: &pcb_pipeline::feedback::FailedConnectionEndpoint,
    pad_lookup: &HashMap<(String, String, String), &PadRefPosition>,
    stackup: &Stackup,
) -> Vec<GuidedAnchorPoint> {
    match endpoint.kind {
        FailedEndpointKind::Pad => {
            let (Some(ref_name), Some(pad_name)) =
                (endpoint.ref_name.as_deref(), endpoint.pad_name.as_deref())
            else {
                return Vec::new();
            };
            let bare_ref = bare_ref_name(ref_name).to_string();
            if let Some(pad) = pad_lookup.get(&(net_name.to_string(), bare_ref.clone(), pad_name.to_string())) {
                return vec![GuidedAnchorPoint {
                    anchor_ref: pad.ref_name.clone(),
                    anchor_pad: pad.pad_name.clone(),
                    anchor: (pad.x, pad.y, pad.layer),
                }];
            }
            let Some((x, y)) = endpoint.pos else {
                return Vec::new();
            };
            guided_endpoint_signal_layers(endpoint, stackup)
                .into_iter()
                .map(|layer| GuidedAnchorPoint {
                    anchor_ref: ref_name.to_string(),
                    anchor_pad: pad_name.to_string(),
                    anchor: (x, y, layer),
                })
                .collect()
        }
        FailedEndpointKind::Track | FailedEndpointKind::Via => {
            let Some((x, y)) = endpoint.pos else {
                return Vec::new();
            };
            let kind = match endpoint.kind {
                FailedEndpointKind::Track => "track",
                FailedEndpointKind::Via => "via",
                _ => unreachable!(),
            };
            guided_endpoint_signal_layers(endpoint, stackup)
                .into_iter()
                .filter_map(|layer| {
                    let layer_name = stackup.layer_name_at(layer)?;
                    Some(GuidedAnchorPoint {
                        anchor_ref: format!("{kind}@{x:.4},{y:.4}"),
                        anchor_pad: layer_name.to_string(),
                        anchor: (x, y, layer),
                    })
                })
                .collect()
        }
        _ => Vec::new(),
    }
}

// ─── Phase 4.8 hint builders ──────────────────────────────────────────────────

/// Build escape site avoid hints from routing event records.
///
/// Mirrors the legacy pipeline's multi-round feedback: when the router reports
/// via-track or via-pad collisions, we quantize the locations and create hints
/// for the next round to avoid those sites.
pub fn build_escape_site_avoid_hints(
    failure_records: &[RoutingEventRecord],
    stackup: &Stackup,
) -> Vec<EscapeSiteAvoidHint> {
    const MAX_HINTS_TOTAL: usize = 64;
    const MAX_HINTS_PER_NET: usize = 4;
    const SITE_QUANT: f64 = 10_000.0;
    const DEFAULT_ESCAPE_SITE_RADIUS_MM: f64 = 0.07;

    let mut hints = Vec::new();
    let mut seen = HashSet::<(String, i64, i64, u8)>::new();
    let mut per_net = HashMap::<String, usize>::new();

    for record in failure_records.iter().rev() {
        if !matches!(
            record.kind,
            RoutingEventKind::ViaTrackCollisionDrop | RoutingEventKind::ViaPadCollisionDrop
        ) {
            continue;
        }
        let Some((x, y, layer)) = record.location else {
            continue;
        };
        if (layer as usize) >= stackup.num_layers {
            continue;
        }
        let key = (
            record.net_name.clone(),
            (x * SITE_QUANT).round() as i64,
            (y * SITE_QUANT).round() as i64,
            layer,
        );
        if !seen.insert(key) {
            continue;
        }
        let count = per_net.entry(record.net_name.clone()).or_insert(0);
        if *count >= MAX_HINTS_PER_NET {
            continue;
        }
        *count += 1;
        hints.push(EscapeSiteAvoidHint {
            net_name: record.net_name.clone(),
            location: (x, y, layer),
            radius_mm: DEFAULT_ESCAPE_SITE_RADIUS_MM,
            blockers: record.blockers.clone(),
        });
        if hints.len() >= MAX_HINTS_TOTAL {
            break;
        }
    }

    hints.sort_by(|a, b| {
        a.net_name
            .cmp(&b.net_name)
            .then_with(|| a.location.2.cmp(&b.location.2))
            .then_with(|| a.location.0.total_cmp(&b.location.0))
            .then_with(|| a.location.1.total_cmp(&b.location.1))
    });
    hints
}

/// Build guided rescue hints from DRC unconnected violations.
///
/// For each unconnected pair, creates a hint that directs the router to connect
/// the dangling via/track endpoint to its pad anchor.
pub fn build_guided_rescue_hints(
    drc: &DrcResult,
    pad_refs: &[PadRefPosition],
    stackup: &Stackup,
) -> Vec<GuidedRescueHint> {
    const MAX_GUIDED_VIA_BRIDGE_MM: f64 = 4.0;
    const MAX_GUIDED_TRACK_BRIDGE_MM: f64 = 6.0;
    const TARGET_QUANT: f64 = 10_000.0;

    let mut pad_lookup: HashMap<(String, String, String), &PadRefPosition> = HashMap::new();
    for pad in pad_refs {
        pad_lookup
            .entry((
                pad.net_name.clone(),
                bare_ref_name(&pad.ref_name).to_string(),
                pad.pad_name.clone(),
            ))
            .or_insert(pad);
    }

    let mut seen = HashSet::<(String, String, String, GuidedRescueTargetKind, i64, i64)>::new();
    let mut hints = Vec::new();

    for connection in &drc.failed_connections {
        let net_name = connection.net_name.clone().or_else(|| {
            connection.endpoints.iter().find_map(|ep| ep.net_name.clone())
        });
        let Some(net_name) = net_name else { continue };

        for target_endpoint in &connection.endpoints {
            let target_kind = match target_endpoint.kind {
                FailedEndpointKind::Via => GuidedRescueTargetKind::Via,
                FailedEndpointKind::Track => GuidedRescueTargetKind::Track,
                _ => continue,
            };
            let Some(target) = target_endpoint.pos else { continue };
            let target_qx = (target.0 * TARGET_QUANT).round() as i64;
            let target_qy = (target.1 * TARGET_QUANT).round() as i64;

            for endpoint in &connection.endpoints {
                for anchor in guided_anchor_points(&net_name, endpoint, &pad_lookup, stackup) {
                    if anchor.anchor.0 == target.0
                        && anchor.anchor.1 == target.1
                        && matches!(endpoint.kind, FailedEndpointKind::Track | FailedEndpointKind::Via)
                    {
                        continue;
                    }
                    if !seen.insert((
                        net_name.clone(),
                        anchor.anchor_ref.clone(),
                        anchor.anchor_pad.clone(),
                        target_kind,
                        target_qx,
                        target_qy,
                    )) {
                        continue;
                    }
                    hints.push(GuidedRescueHint {
                        net_name: net_name.clone(),
                        anchor_ref: anchor.anchor_ref,
                        anchor_pad: anchor.anchor_pad,
                        anchor: anchor.anchor,
                        target_kind,
                        target: Some(target),
                        max_distance_mm: match target_kind {
                            GuidedRescueTargetKind::Via => MAX_GUIDED_VIA_BRIDGE_MM,
                            GuidedRescueTargetKind::Track => MAX_GUIDED_TRACK_BRIDGE_MM,
                        },
                    });
                }
            }
        }
    }

    hints.sort_by(|a, b| {
        a.net_name
            .cmp(&b.net_name)
            .then(a.anchor_ref.cmp(&b.anchor_ref))
            .then(a.anchor_pad.cmp(&b.anchor_pad))
            .then(match (a.target_kind, b.target_kind) {
                (GuidedRescueTargetKind::Via, GuidedRescueTargetKind::Track) => std::cmp::Ordering::Less,
                (GuidedRescueTargetKind::Track, GuidedRescueTargetKind::Via) => std::cmp::Ordering::Greater,
                _ => std::cmp::Ordering::Equal,
            })
    });
    hints
}

/// Build short repair hints from DRC short violations.
///
/// For each shorting via endpoint, creates a hint to remove or reroute the via.
pub fn build_short_repair_hints(drc: &DrcResult) -> Vec<ShortRepairHint> {
    const MAX_HINTS_TOTAL: usize = 16;
    const MAX_HINTS_PER_NET: usize = 2;
    const SITE_QUANT: f64 = 10_000.0;
    const DEFAULT_SHORT_SITE_RADIUS_MM: f64 = 0.10;

    let mut hints = Vec::new();
    let mut seen = HashSet::<(String, i64, i64, u8)>::new();
    let mut per_net = HashMap::<String, usize>::new();

    for short in &drc.shorting_items {
        let Some(via_endpoint) = short
            .endpoints
            .iter()
            .find(|ep| ep.kind == FailedEndpointKind::Via)
        else {
            continue;
        };
        let Some(net_name) = via_endpoint.net_name.clone() else { continue };
        let Some((x, y)) = via_endpoint.pos else { continue };

        let layer = pcb_router::obstacles::LAYER_ALL;
        let key = (
            net_name.clone(),
            (x * SITE_QUANT).round() as i64,
            (y * SITE_QUANT).round() as i64,
            layer,
        );
        if !seen.insert(key) {
            continue;
        }
        let count = per_net.entry(net_name.clone()).or_insert(0);
        if *count >= MAX_HINTS_PER_NET {
            continue;
        }
        *count += 1;

        let mut blockers: Vec<String> = short
            .net_names
            .iter()
            .filter(|name| *name != &net_name)
            .cloned()
            .collect();
        for endpoint in &short.endpoints {
            if let Some(ep_net) = &endpoint.net_name {
                if ep_net != &net_name && !blockers.contains(ep_net) {
                    blockers.push(ep_net.clone());
                }
            }
        }
        blockers.sort();

        hints.push(ShortRepairHint {
            net_name,
            location: (x, y, layer),
            radius_mm: DEFAULT_SHORT_SITE_RADIUS_MM,
            blockers,
        });
        if hints.len() >= MAX_HINTS_TOTAL {
            break;
        }
    }

    hints.sort_by(|a, b| {
        a.net_name
            .cmp(&b.net_name)
            .then_with(|| a.location.0.total_cmp(&b.location.0))
            .then_with(|| a.location.1.total_cmp(&b.location.1))
    });
    hints
}

/// Build direct patch hints from DRC unconnected violations.
///
/// Pairs unconnected endpoints and creates direct bridge hints for close pairs.
pub fn build_direct_patch_hints(
    drc: &DrcResult,
    pad_refs: &[PadRefPosition],
    stackup: &Stackup,
) -> Vec<DirectPatchHint> {
    const MAX_DIRECT_HINTS_TOTAL: usize = 48;
    const MAX_DIRECT_HINTS_PER_NET: usize = 4;
    const MAX_DIRECT_HINTS_PER_RAIL_NET: usize = 12;
    const MAX_DIRECT_ENDPOINT_BRIDGE_MM: f64 = 8.0;
    const MAX_DIRECT_ENDPOINT_BRIDGE_CAP_MM: f64 = 70.0;
    const TARGET_QUANT: f64 = 10_000.0;

    let mut pad_lookup: HashMap<(String, String, String), &PadRefPosition> = HashMap::new();
    for pad in pad_refs {
        pad_lookup
            .entry((
                pad.net_name.clone(),
                bare_ref_name(&pad.ref_name).to_string(),
                pad.pad_name.clone(),
            ))
            .or_insert(pad);
    }

    let mut hints = Vec::new();
    let mut seen = HashSet::<(String, i64, i64, u8, i64, i64, u8)>::new();
    let mut per_net = HashMap::<String, usize>::new();

    for connection in &drc.failed_connections {
        let net_name = connection.net_name.clone().or_else(|| {
            connection.endpoints.iter().find_map(|ep| ep.net_name.clone())
        });
        let Some(net_name) = net_name else { continue };

        for i in 0..connection.endpoints.len() {
            for j in (i + 1)..connection.endpoints.len() {
                let left = guided_anchor_points(&net_name, &connection.endpoints[i], &pad_lookup, stackup);
                let right = guided_anchor_points(&net_name, &connection.endpoints[j], &pad_lookup, stackup);

                for a in &left {
                    for b in &right {
                        let distance = ((a.anchor.0 - b.anchor.0).powi(2)
                            + (a.anchor.1 - b.anchor.1).powi(2))
                        .sqrt();
                        let is_exact_pad_to_pad = matches!(
                            (connection.endpoints[i].kind, connection.endpoints[j].kind),
                            (FailedEndpointKind::Pad, FailedEndpointKind::Pad)
                        );
                        let max_distance_mm = if is_exact_pad_to_pad {
                            MAX_DIRECT_ENDPOINT_BRIDGE_MM.max(distance * 1.10)
                        } else {
                            MAX_DIRECT_ENDPOINT_BRIDGE_MM
                                .max((distance * 1.10).min(MAX_DIRECT_ENDPOINT_BRIDGE_CAP_MM))
                        };
                        if distance > max_distance_mm
                            || (distance < 1e-6 && a.anchor.2 == b.anchor.2)
                        {
                            continue;
                        }
                        let a_key = (
                            (a.anchor.0 * TARGET_QUANT).round() as i64,
                            (a.anchor.1 * TARGET_QUANT).round() as i64,
                            a.anchor.2,
                        );
                        let b_key = (
                            (b.anchor.0 * TARGET_QUANT).round() as i64,
                            (b.anchor.1 * TARGET_QUANT).round() as i64,
                            b.anchor.2,
                        );
                        let key = if a_key <= b_key {
                            (net_name.clone(), a_key.0, a_key.1, a_key.2, b_key.0, b_key.1, b_key.2)
                        } else {
                            (net_name.clone(), b_key.0, b_key.1, b_key.2, a_key.0, a_key.1, a_key.2)
                        };
                        if !seen.insert(key) {
                            continue;
                        }
                        let count = per_net.entry(net_name.clone()).or_insert(0);
                        let max_hints_for_net = if is_power_net(&net_name) {
                            MAX_DIRECT_HINTS_PER_RAIL_NET
                        } else {
                            MAX_DIRECT_HINTS_PER_NET
                        };
                        if *count >= max_hints_for_net {
                            continue;
                        }
                        *count += 1;
                        hints.push(DirectPatchHint {
                            net_name: net_name.clone(),
                            a_ref: a.anchor_ref.clone(),
                            a_pad: a.anchor_pad.clone(),
                            a: a.anchor,
                            b_ref: b.anchor_ref.clone(),
                            b_pad: b.anchor_pad.clone(),
                            b: b.anchor,
                            max_distance_mm,
                        });
                        if hints.len() >= MAX_DIRECT_HINTS_TOTAL { break; }
                    }
                    if hints.len() >= MAX_DIRECT_HINTS_TOTAL { break; }
                }
                if hints.len() >= MAX_DIRECT_HINTS_TOTAL { break; }
            }
            if hints.len() >= MAX_DIRECT_HINTS_TOTAL { break; }
        }
        if hints.len() >= MAX_DIRECT_HINTS_TOTAL { break; }
    }

    hints.sort_by(|a, b| {
        a.net_name.cmp(&b.net_name)
            .then_with(|| {
                let da = ((a.a.0 - a.b.0).powi(2) + (a.a.1 - a.b.1).powi(2)).sqrt();
                let db = ((b.a.0 - b.b.0).powi(2) + (b.a.1 - b.b.1).powi(2)).sqrt();
                da.total_cmp(&db)
            })
            .then(a.a_ref.cmp(&b.a_ref))
            .then(a.a_pad.cmp(&b.a_pad))
    });
    hints
}

/// Build net-component patch hints from DRC unconnected violations.
///
/// Aggregates unconnected endpoints by net, then creates a hint for each net
/// that lists all evidence positions for the patcher to bridge.
pub fn build_net_component_patch_hints(
    drc: &DrcResult,
    pad_refs: &[PadRefPosition],
    stackup: &Stackup,
) -> Vec<NetComponentPatchHint> {
    const MAX_COMPONENT_HINTS_TOTAL: usize = 16;
    const MAX_EVIDENCE_PER_NET: usize = 12;
    const MAX_EVIDENCE_PER_RAIL_NET: usize = 24;
    const MAX_COMPONENT_BRIDGE_MM: f64 = 24.0;
    const MAX_COMPONENT_BRIDGE_CAP_MM: f64 = 70.0;
    const EVIDENCE_QUANT: f64 = 10_000.0;

    let mut pad_lookup: HashMap<(String, String, String), &PadRefPosition> = HashMap::new();
    for pad in pad_refs {
        pad_lookup
            .entry((
                pad.net_name.clone(),
                bare_ref_name(&pad.ref_name).to_string(),
                pad.pad_name.clone(),
            ))
            .or_insert(pad);
    }

    let mut by_net = HashMap::<String, Vec<(f64, f64, u8)>>::new();
    let mut seen = HashSet::<(String, i64, i64, u8)>::new();

    for connection in &drc.failed_connections {
        let net_name = connection.net_name.clone().or_else(|| {
            connection.endpoints.iter().find_map(|ep| ep.net_name.clone())
        });
        let Some(net_name) = net_name else { continue };

        for endpoint in &connection.endpoints {
            for anchor in guided_anchor_points(&net_name, endpoint, &pad_lookup, stackup) {
                let key = (
                    net_name.clone(),
                    (anchor.anchor.0 * EVIDENCE_QUANT).round() as i64,
                    (anchor.anchor.1 * EVIDENCE_QUANT).round() as i64,
                    anchor.anchor.2,
                );
                if !seen.insert(key) {
                    continue;
                }
                let evidence = by_net.entry(net_name.clone()).or_default();
                let max_evidence = if is_power_net(&net_name) {
                    MAX_EVIDENCE_PER_RAIL_NET
                } else {
                    MAX_EVIDENCE_PER_NET
                };
                if evidence.len() < max_evidence {
                    evidence.push(anchor.anchor);
                }
            }
        }
    }

    let mut hints: Vec<_> = by_net
        .into_iter()
        .map(|(net_name, mut evidence)| {
            evidence.sort_by(|a, b| {
                a.0.total_cmp(&b.0)
                    .then_with(|| a.1.total_cmp(&b.1))
                    .then(a.2.cmp(&b.2))
            });
            let evidence_span = evidence
                .iter()
                .enumerate()
                .flat_map(|(idx, a)| {
                    evidence
                        .iter()
                        .skip(idx + 1)
                        .map(move |b| ((a.0 - b.0).powi(2) + (a.1 - b.1).powi(2)).sqrt())
                })
                .fold(0.0, f64::max);
            let max_distance_mm = MAX_COMPONENT_BRIDGE_MM
                .max((evidence_span * 1.10).min(MAX_COMPONENT_BRIDGE_CAP_MM));
            NetComponentPatchHint {
                net_name,
                evidence,
                max_distance_mm,
            }
        })
        .collect();

    hints.sort_by(|a, b| a.net_name.cmp(&b.net_name));
    hints.truncate(MAX_COMPONENT_HINTS_TOTAL);
    hints
}

// ─── Phase 4.9.2: HintBudget + HintHistory + HintScorer ──────────────────────

/// Per-category cap on hints emitted to the legacy router. Defaults sized
/// against kvm: 60 total is more than the typical failed-net count but few
/// enough that the rescue phase can attempt all of them within budget.
#[derive(Debug, Clone, Copy)]
pub struct HintBudget {
    pub max_guided: usize,
    pub max_short: usize,
    pub max_direct: usize,
    pub max_net_comp: usize,
}

impl Default for HintBudget {
    fn default() -> Self {
        Self { max_guided: 20, max_short: 10, max_direct: 15, max_net_comp: 15 }
    }
}

/// Tracks `(net, position_quantized, layer)` keys of hints applied in prior
/// rounds. Used by HintScorer to deprioritize repeats.
#[derive(Debug, Default)]
pub struct HintHistory {
    pub seen: std::collections::HashSet<(String, i32, i32, String)>,
}

impl HintHistory {
    pub fn record_hint(&mut self, net: &str, pos: (f64, f64), layer: &str) {
        self.seen.insert((
            net.to_string(),
            (pos.0 * 100.0).round() as i32,
            (pos.1 * 100.0).round() as i32,
            layer.to_string(),
        ));
    }

    pub fn has_seen(&self, net: &str, pos: (f64, f64), layer: &str) -> bool {
        self.seen.contains(&(
            net.to_string(),
            (pos.0 * 100.0).round() as i32,
            (pos.1 * 100.0).round() as i32,
            layer.to_string(),
        ))
    }
}

/// Scores a candidate hint by `severity × density × novelty`.
pub struct HintScorer<'a> {
    pub history: &'a HintHistory,
}

/// Inputs to the hint scorer.
#[derive(Debug, Clone, Copy)]
pub struct ScoreInputs<'a> {
    pub severity: &'a str,
    pub net: &'a str,
    pub pos: (f64, f64),
    pub layer: &'a str,
    pub spatial_density: f64,
}

impl<'a> HintScorer<'a> {
    pub fn score(&self, inp: ScoreInputs<'_>) -> f64 {
        let severity = match inp.severity {
            "error" => 2.0,
            "warning" => 1.0,
            _ => 0.5,
        };
        let density = 1.0 + 0.1 * inp.spatial_density;
        let novelty = if self.history.has_seen(inp.net, inp.pos, inp.layer) { 0.3 } else { 1.0 };
        severity * density * novelty
    }
}

// ─── Phase 4.9.2: select_hints_with_budget ────────────────────────────────────

/// Output of `select_hints_with_budget`.
#[derive(Debug, Default)]
pub struct SelectedHints {
    pub guided: Vec<GuidedRescueHint>,
    pub short: Vec<ShortRepairHint>,
    pub direct: Vec<DirectPatchHint>,
    pub net_comp: Vec<NetComponentPatchHint>,
    /// Total candidates built before budget cap (guided).
    pub guided_emitted: usize,
    /// Total candidates built before budget cap (short).
    pub short_emitted: usize,
    /// Total candidates built before budget cap (direct).
    pub direct_emitted: usize,
    /// Total candidates built before budget cap (net_comp).
    pub net_comp_emitted: usize,
}

/// Single orchestrator: build all 4 hint categories, score each hint by
/// `severity × novelty`, take top-N per category (per `budget`), record
/// kept hints into `history`, and return the selected set with emitted counts.
///
/// `escape_site_avoid_hints` stays separate (internal-state, not DRC-derived)
/// and is NOT passed through this function.
pub fn select_hints_with_budget(
    drc: &pcb_pipeline::feedback::DrcResult,
    pad_refs: &[PadRefPosition],
    stackup: &pcb_router::geometry::Stackup,
    history: &mut HintHistory,
    budget: HintBudget,
) -> SelectedHints {
    // Build all candidates with the existing builders.
    let guided_all = build_guided_rescue_hints(drc, pad_refs, stackup);
    let short_all = build_short_repair_hints(drc);
    let direct_all = build_direct_patch_hints(drc, pad_refs, stackup);
    let net_comp_all = build_net_component_patch_hints(drc, pad_refs, stackup);

    let scorer = HintScorer { history };

    // ── Guided rescue hints ──────────────────────────────────────────────────
    let guided_emitted = guided_all.len();
    let mut guided_scored: Vec<(f64, GuidedRescueHint)> = guided_all
        .into_iter()
        .map(|h| {
            let layer_name = stackup
                .layer_name_at(h.anchor.2)
                .unwrap_or("unknown")
                .to_string();
            let score = scorer.score(ScoreInputs {
                severity: "error",
                net: &h.net_name,
                pos: (h.anchor.0, h.anchor.1),
                layer: &layer_name,
                spatial_density: 0.0,
            });
            (score, h)
        })
        .collect();
    guided_scored.sort_by(|a, b| b.0.total_cmp(&a.0));
    let guided: Vec<GuidedRescueHint> = guided_scored
        .into_iter()
        .take(budget.max_guided)
        .map(|(_, h)| h)
        .collect();

    // ── Short repair hints ───────────────────────────────────────────────────
    let short_emitted = short_all.len();
    let mut short_scored: Vec<(f64, ShortRepairHint)> = short_all
        .into_iter()
        .map(|h| {
            let layer_name = stackup
                .layer_name_at(h.location.2)
                .unwrap_or("unknown")
                .to_string();
            let score = scorer.score(ScoreInputs {
                severity: "error",
                net: &h.net_name,
                pos: (h.location.0, h.location.1),
                layer: &layer_name,
                spatial_density: 0.0,
            });
            (score, h)
        })
        .collect();
    short_scored.sort_by(|a, b| b.0.total_cmp(&a.0));
    let short: Vec<ShortRepairHint> = short_scored
        .into_iter()
        .take(budget.max_short)
        .map(|(_, h)| h)
        .collect();

    // ── Direct patch hints ───────────────────────────────────────────────────
    let direct_emitted = direct_all.len();
    let mut direct_scored: Vec<(f64, DirectPatchHint)> = direct_all
        .into_iter()
        .map(|h| {
            // Use midpoint of a and b as the representative position.
            let pos = ((h.a.0 + h.b.0) / 2.0, (h.a.1 + h.b.1) / 2.0);
            let layer_name = stackup
                .layer_name_at(h.a.2)
                .unwrap_or("unknown")
                .to_string();
            let score = scorer.score(ScoreInputs {
                severity: "error",
                net: &h.net_name,
                pos,
                layer: &layer_name,
                spatial_density: 0.0,
            });
            (score, h)
        })
        .collect();
    direct_scored.sort_by(|a, b| b.0.total_cmp(&a.0));
    let direct: Vec<DirectPatchHint> = direct_scored
        .into_iter()
        .take(budget.max_direct)
        .map(|(_, h)| h)
        .collect();

    // ── Net-component patch hints ────────────────────────────────────────────
    let net_comp_emitted = net_comp_all.len();
    let mut net_comp_scored: Vec<(f64, NetComponentPatchHint)> = net_comp_all
        .into_iter()
        .map(|h| {
            // Use first evidence point as representative position.
            let (pos, layer_name) = if let Some(&(ex, ey, el)) = h.evidence.first() {
                let ln = stackup.layer_name_at(el).unwrap_or("unknown").to_string();
                ((ex, ey), ln)
            } else {
                ((0.0, 0.0), "unknown".to_string())
            };
            let score = scorer.score(ScoreInputs {
                severity: "error",
                net: &h.net_name,
                pos,
                layer: &layer_name,
                spatial_density: 0.0,
            });
            (score, h)
        })
        .collect();
    net_comp_scored.sort_by(|a, b| b.0.total_cmp(&a.0));
    let net_comp: Vec<NetComponentPatchHint> = net_comp_scored
        .into_iter()
        .take(budget.max_net_comp)
        .map(|(_, h)| h)
        .collect();

    // ── Record kept hints into history ───────────────────────────────────────
    // We rebuild history entries from the kept (post-budget) hints only.
    for h in &guided {
        let layer_name = stackup.layer_name_at(h.anchor.2).unwrap_or("unknown");
        history.record_hint(&h.net_name, (h.anchor.0, h.anchor.1), layer_name);
    }
    for h in &short {
        let layer_name = stackup.layer_name_at(h.location.2).unwrap_or("unknown");
        history.record_hint(&h.net_name, (h.location.0, h.location.1), layer_name);
    }
    for h in &direct {
        let layer_name = stackup.layer_name_at(h.a.2).unwrap_or("unknown");
        let pos = ((h.a.0 + h.b.0) / 2.0, (h.a.1 + h.b.1) / 2.0);
        history.record_hint(&h.net_name, pos, layer_name);
    }
    for h in &net_comp {
        if let Some(&(ex, ey, el)) = h.evidence.first() {
            let layer_name = stackup.layer_name_at(el).unwrap_or("unknown");
            history.record_hint(&h.net_name, (ex, ey), layer_name);
        }
    }

    SelectedHints {
        guided,
        short,
        direct,
        net_comp,
        guided_emitted,
        short_emitted,
        direct_emitted,
        net_comp_emitted,
    }
}

/// Check if a net name is a power/rail net (e.g. GND, 3V3, 1V2, VDD).
fn is_power_net(name: &str) -> bool {
    let lower = name.to_lowercase();
    lower.contains("gnd") || lower.contains("vdd") || lower.contains("vcc")
        || lower.contains("vss") || lower.contains("3v3") || lower.contains("1v2")
        || lower.contains("v3") || lower.contains("v5") || lower.contains("pwr")
        || lower.contains("power")
}
