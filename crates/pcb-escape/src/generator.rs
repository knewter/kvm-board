//! Candidate generator: enumerates viable escape candidates for a single pad.
//!
//! For each pad, given its class and the world's current obstacles,
//! generates all viable escape candidates with their costs.

use designgraph::model::board::{layer_index_in, ViaPadstackSpec};
use pcb_world::{
    ids::PadId,
    object::Layer,
    query::query_via,
    SpatialWorld,
};

use crate::candidate::{CandidateCost, EscapeCandidate, EscapeKind};
use crate::classify::PadClass;

/// Configuration for candidate generation.
#[derive(Debug, Clone)]
pub struct GeneratorParams {
    /// Trace clearance to obstacles, mm.
    pub clearance: f64,
    /// Default trace width (for dogbone cost), mm.
    pub trace_width: f64,
    /// Dogbone offset from pad center, mm.
    pub dogbone_offset: f64,
    /// Maximum padstack diameter (mm) for an in-pad microvia. Padstacks larger
    /// than this won't be drilled into pads (would require HDI fab tier).
    pub microvia_max_diameter: f64,
    /// Board stackup (layer names, in order, with optional `:net` plane
    /// annotations). Used to compute via span depth without hardcoding layer
    /// names so the engine works for any board.
    pub stackup: Vec<String>,
}

impl Default for GeneratorParams {
    fn default() -> Self {
        Self {
            clearance: 0.10,
            trace_width: 0.15,
            dogbone_offset: 0.5,
            microvia_max_diameter: 0.30,
            stackup: Vec::new(),
        }
    }
}

/// Span depth between two layers in the configured stackup. Falls back to 0
/// if either layer is missing from the stackup.
fn span_depth(stackup: &[String], from: &str, to: &str) -> u8 {
    let a = layer_index_in(stackup, from).unwrap_or(0);
    let b = layer_index_in(stackup, to).unwrap_or(0);
    a.max(b) - a.min(b)
}

/// Pick the smallest catalog padstack whose `from` layer is `pad_layer`. Used
/// by Dogbone candidate generation to choose where to drop the via off-pad.
/// Returns None if no padstack starts at `pad_layer`.
fn smallest_padstack_from<'a>(
    catalog: &'a [ViaPadstackSpec],
    pad_layer: &str,
) -> Option<&'a ViaPadstackSpec> {
    catalog
        .iter()
        .filter(|ps| ps.from == pad_layer || ps.to == pad_layer)
        .min_by(|a, b| {
            a.pad_diameter
                .partial_cmp(&b.pad_diameter)
                .unwrap_or(std::cmp::Ordering::Equal)
        })
}

/// Resolve a padstack's destination layer, given that one end of the span is
/// `pad_layer`. (`from`/`to` direction is symmetric for via specs.)
fn other_end<'a>(spec: &'a ViaPadstackSpec, pad_layer: &str) -> &'a str {
    if spec.from == pad_layer {
        &spec.to
    } else {
        &spec.from
    }
}

/// Escape directions in degrees (8-point cardinal + diagonal).
const DIRS_DEG: [f64; 8] = [0.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0];

/// Unit vector for a direction in degrees.
fn dir_unit(deg: f64) -> (f64, f64) {
    let r = deg.to_radians();
    (r.cos(), r.sin())
}

/// Generate escape candidates for a single pad.
///
/// For each pad class, emits:
/// - `NoConnect` → single `NoEscape` candidate.
/// - `PlaneBacked { plane_layer }` → one `PlaneDrop` per padstack covering the span.
/// - `DiffPair { partner_net }` → dogbones in all 8 directions + in-pad microvia.
///   (Phase 2 stub: emits all directions; Phase 3+ will exclude directions toward partner.)
/// - `Signal` → 8 dogbone directions + in-pad microvia.
/// - `PowerNonPlane` → 8 dogbone directions, cardinals preferred.
pub fn generate_candidates_for_pad(
    world: &SpatialWorld,
    _pad_id: &PadId,
    pad_pos: (f64, f64),
    pad_layer: &Layer,
    pad_class: &PadClass,
    available_padstacks: &[ViaPadstackSpec],
    params: &GeneratorParams,
) -> Vec<EscapeCandidate> {
    match pad_class {
        PadClass::NoConnect => {
            vec![EscapeCandidate {
                kind: EscapeKind::NoEscape,
                layer: pad_layer.clone(),
                cost: CandidateCost::default(),
            }]
        }
        PadClass::PlaneBacked { plane_layer } => {
            generate_plane_drop_candidates(
                world,
                pad_pos,
                pad_layer,
                plane_layer,
                available_padstacks,
                params,
            )
        }
        PadClass::Signal => {
            let mut candidates = Vec::new();
            let dogbone_padstack = smallest_padstack_from(available_padstacks, pad_layer);

            // Emit 8 dogbone candidates using the smallest catalog padstack
            // that starts at this pad's layer.
            if let Some(padstack) = dogbone_padstack {
                let target = other_end(padstack, pad_layer);
                let via_span = (pad_layer.clone(), target.to_string());
                let depth = span_depth(&params.stackup, pad_layer, target);
                for &dir_deg in &DIRS_DEG {
                    let (dx, dy) = dir_unit(dir_deg);
                    let via_pos = (
                        pad_pos.0 + dx * params.dogbone_offset,
                        pad_pos.1 + dy * params.dogbone_offset,
                    );
                    let crossings = count_crossings(world, &via_span, via_pos, params.clearance);
                    candidates.push(EscapeCandidate {
                        kind: EscapeKind::Dogbone {
                            direction_deg: dir_deg,
                            via_span: via_span.clone(),
                            via_pos,
                        },
                        layer: pad_layer.clone(),
                        cost: CandidateCost {
                            length_mm: params.dogbone_offset,
                            crossings,
                            blocks_channel: 0.0,
                            via_span_depth: depth,
                        },
                    });
                }
            }

            // Emit in-pad microvia if a small enough padstack starts at this layer.
            if let Some(microvia) = available_padstacks
                .iter()
                .filter(|ps| (ps.from == *pad_layer || ps.to == *pad_layer)
                    && ps.pad_diameter <= params.microvia_max_diameter)
                .min_by(|a, b| a.pad_diameter.partial_cmp(&b.pad_diameter).unwrap_or(std::cmp::Ordering::Equal))
            {
                let target = other_end(microvia, pad_layer);
                candidates.push(EscapeCandidate {
                    kind: EscapeKind::InPadMicrovia {
                        via_span: (pad_layer.clone(), target.to_string()),
                    },
                    layer: pad_layer.clone(),
                    cost: CandidateCost {
                        length_mm: 0.0,
                        crossings: 0,
                        blocks_channel: 0.0,
                        via_span_depth: span_depth(&params.stackup, pad_layer, target),
                    },
                });
            }

            candidates
        }
        PadClass::DiffPair { .. } => {
            let mut candidates = Vec::new();
            let dogbone_padstack = smallest_padstack_from(available_padstacks, pad_layer);

            // Phase 2 stub: emit all 8 directions (Phase 3+ will be partner-aware).
            if let Some(padstack) = dogbone_padstack {
                let target = other_end(padstack, pad_layer);
                let via_span = (pad_layer.clone(), target.to_string());
                let depth = span_depth(&params.stackup, pad_layer, target);
                for &dir_deg in &DIRS_DEG {
                    let (dx, dy) = dir_unit(dir_deg);
                    let via_pos = (
                        pad_pos.0 + dx * params.dogbone_offset,
                        pad_pos.1 + dy * params.dogbone_offset,
                    );
                    let crossings = count_crossings(world, &via_span, via_pos, params.clearance);
                    candidates.push(EscapeCandidate {
                        kind: EscapeKind::Dogbone {
                            direction_deg: dir_deg,
                            via_span: via_span.clone(),
                            via_pos,
                        },
                        layer: pad_layer.clone(),
                        cost: CandidateCost {
                            length_mm: params.dogbone_offset,
                            crossings,
                            blocks_channel: 0.0,
                            via_span_depth: depth,
                        },
                    });
                }
            }

            // Emit in-pad microvia if a small enough padstack starts at this layer.
            if let Some(microvia) = available_padstacks
                .iter()
                .filter(|ps| (ps.from == *pad_layer || ps.to == *pad_layer)
                    && ps.pad_diameter <= params.microvia_max_diameter)
                .min_by(|a, b| a.pad_diameter.partial_cmp(&b.pad_diameter).unwrap_or(std::cmp::Ordering::Equal))
            {
                let target = other_end(microvia, pad_layer);
                candidates.push(EscapeCandidate {
                    kind: EscapeKind::InPadMicrovia {
                        via_span: (pad_layer.clone(), target.to_string()),
                    },
                    layer: pad_layer.clone(),
                    cost: CandidateCost {
                        length_mm: 0.0,
                        crossings: 0,
                        blocks_channel: 0.0,
                        via_span_depth: span_depth(&params.stackup, pad_layer, target),
                    },
                });
            }

            candidates
        }
        PadClass::PowerNonPlane => {
            let mut candidates = Vec::new();
            let dogbone_padstack = smallest_padstack_from(available_padstacks, pad_layer);
            let cardinal_bonus = 0.05;

            if let Some(padstack) = dogbone_padstack {
                let target = other_end(padstack, pad_layer);
                let via_span = (pad_layer.clone(), target.to_string());
                let depth = span_depth(&params.stackup, pad_layer, target);
                for &dir_deg in &DIRS_DEG {
                    let (dx, dy) = dir_unit(dir_deg);
                    let via_pos = (
                        pad_pos.0 + dx * params.dogbone_offset,
                        pad_pos.1 + dy * params.dogbone_offset,
                    );
                    let is_cardinal =
                        (dir_deg % 90.0).abs() < 1e-3 || ((dir_deg - 180.0) % 90.0).abs() < 1e-3;
                    let crossings = count_crossings(world, &via_span, via_pos, params.clearance);
                    let blocks_channel = if is_cardinal { -cardinal_bonus } else { 0.0 };
                    candidates.push(EscapeCandidate {
                        kind: EscapeKind::Dogbone {
                            direction_deg: dir_deg,
                            via_span: via_span.clone(),
                            via_pos,
                        },
                        layer: pad_layer.clone(),
                        cost: CandidateCost {
                            length_mm: params.dogbone_offset,
                            crossings,
                            blocks_channel,
                            via_span_depth: depth,
                        },
                    });
                }
            }

            candidates
        }
    }
}

/// Generate plane drop candidates for a plane-backed pad.
///
/// Emits one `PlaneDrop` candidate per padstack that covers `pad_layer..plane_layer`.
/// If no padstack covers the span, returns `vec![Deferred]`.
fn generate_plane_drop_candidates(
    _world: &SpatialWorld,
    via_pos: (f64, f64),
    pad_layer: &Layer,
    plane_layer: &Layer,
    available_padstacks: &[ViaPadstackSpec],
    params: &GeneratorParams,
) -> Vec<EscapeCandidate> {
    let matching_padstacks: Vec<_> = available_padstacks
        .iter()
        .filter(|ps| {
            (ps.from == *pad_layer && ps.to == *plane_layer)
                || (ps.from == *plane_layer && ps.to == *pad_layer)
        })
        .collect();

    if matching_padstacks.is_empty() {
        return vec![EscapeCandidate {
            kind: EscapeKind::Deferred,
            layer: pad_layer.clone(),
            cost: CandidateCost::default(),
        }];
    }

    let mut candidates = Vec::new();
    for padstack in matching_padstacks {
        let via_span = if padstack.from == *pad_layer {
            (pad_layer.clone(), plane_layer.clone())
        } else {
            (plane_layer.clone(), pad_layer.clone())
        };

        candidates.push(EscapeCandidate {
            kind: EscapeKind::PlaneDrop {
                plane_layer: plane_layer.clone(),
                via_span: via_span.clone(),
                via_pos,
            },
            layer: pad_layer.clone(),
            cost: CandidateCost {
                length_mm: 0.0,
                crossings: 0,
                blocks_channel: 0.0,
                via_span_depth: span_depth(&params.stackup, &via_span.0, &via_span.1),
            },
        });
    }

    candidates
}

/// Count the number of existing tracks/vias within clearance of a candidate via position.
fn count_crossings(world: &SpatialWorld, span: &(Layer, Layer), pos: (f64, f64), clearance: f64) -> u32 {
    let hits = query_via(world, span.clone(), pos, clearance);
    hits.len() as u32
}
