//! Candidate generator: enumerates viable escape candidates for a single pad.
//!
//! For each pad, given its class and the world's current obstacles,
//! generates all viable escape candidates with their costs.

use designgraph::model::board::ViaPadstackSpec;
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
    /// Default via padstack id (phase 2 stub: unused, we inspect available padstacks).
    pub default_padstack: String,
    /// Dogbone offset from pad center, mm.
    pub dogbone_offset: f64,
    /// Maximum padstack diameter for in-pad microvia, mm.
    pub microvia_max_diameter: f64,
}

impl Default for GeneratorParams {
    fn default() -> Self {
        Self {
            clearance: 0.10,
            trace_width: 0.15,
            default_padstack: "v0.45_d0.25".to_string(),
            dogbone_offset: 0.5,
            microvia_max_diameter: 0.30,
        }
    }
}

/// Layer index in the stackup (used for via span depth cost).
/// Returns 0-5 for standard KiCad layers, 5 as default for unknown.
fn layer_index(layer: &str) -> u8 {
    match layer {
        "F.Cu" => 0,
        "In1.Cu" => 1,
        "In2.Cu" => 2,
        "In3.Cu" => 3,
        "In4.Cu" => 4,
        "B.Cu" => 5,
        _ => 5,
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

            // Emit 8 dogbone candidates.
            for &dir_deg in &DIRS_DEG {
                let (dx, dy) = dir_unit(dir_deg);
                let via_pos = (
                    pad_pos.0 + dx * params.dogbone_offset,
                    pad_pos.1 + dy * params.dogbone_offset,
                );

                // Find the best padstack for this direction (prefer deep spans).
                if let Some(padstack) = available_padstacks.first() {
                    let crossings = count_crossings(world, &(pad_layer.clone(), padstack.to.clone()), via_pos, params.clearance);

                    candidates.push(EscapeCandidate {
                        kind: EscapeKind::Dogbone {
                            direction_deg: dir_deg,
                            via_span: (pad_layer.clone(), padstack.to.clone()),
                            via_pos,
                        },
                        layer: pad_layer.clone(),
                        cost: CandidateCost {
                            length_mm: params.dogbone_offset,
                            crossings,
                            blocks_channel: 0.0,
                            via_span_depth: layer_index(&padstack.to) - layer_index(pad_layer),
                        },
                    });
                }
            }

            // Emit in-pad microvia if a small enough padstack is available.
            if let Some(microvia_padstack) = available_padstacks
                .iter()
                .find(|ps| ps.pad_diameter <= params.microvia_max_diameter)
            {
                candidates.push(EscapeCandidate {
                    kind: EscapeKind::InPadMicrovia {
                        via_span: (pad_layer.clone(), microvia_padstack.to.clone()),
                    },
                    layer: pad_layer.clone(),
                    cost: CandidateCost {
                        length_mm: 0.0,
                        crossings: 0,
                        blocks_channel: 0.0,
                        via_span_depth: layer_index(&microvia_padstack.to) - layer_index(pad_layer),
                    },
                });
            }

            candidates
        }
        PadClass::DiffPair { .. } => {
            let mut candidates = Vec::new();

            // Phase 2 stub: emit all 8 directions (Phase 3+ will be partner-aware).
            for &dir_deg in &DIRS_DEG {
                let (dx, dy) = dir_unit(dir_deg);
                let via_pos = (
                    pad_pos.0 + dx * params.dogbone_offset,
                    pad_pos.1 + dy * params.dogbone_offset,
                );

                // Find the best padstack for this direction.
                if let Some(padstack) = available_padstacks.first() {
                    let crossings = count_crossings(world, &(pad_layer.clone(), padstack.to.clone()), via_pos, params.clearance);
                    let cost = CandidateCost {
                        length_mm: params.dogbone_offset,
                        crossings,
                        blocks_channel: 0.0,
                        via_span_depth: layer_index(&padstack.to) - layer_index(pad_layer),
                    };

                    candidates.push(EscapeCandidate {
                        kind: EscapeKind::Dogbone {
                            direction_deg: dir_deg,
                            via_span: (pad_layer.clone(), padstack.to.clone()),
                            via_pos,
                        },
                        layer: pad_layer.clone(),
                        cost,
                    });
                }
            }

            // Emit in-pad microvia if a small enough padstack is available.
            if let Some(microvia_padstack) = available_padstacks
                .iter()
                .find(|ps| ps.pad_diameter <= params.microvia_max_diameter)
            {
                candidates.push(EscapeCandidate {
                    kind: EscapeKind::InPadMicrovia {
                        via_span: (pad_layer.clone(), microvia_padstack.to.clone()),
                    },
                    layer: pad_layer.clone(),
                    cost: CandidateCost {
                        length_mm: 0.0,
                        crossings: 0,
                        blocks_channel: 0.0,
                        via_span_depth: layer_index(&microvia_padstack.to) - layer_index(pad_layer),
                    },
                });
            }

            candidates
        }
        PadClass::PowerNonPlane => {
            let mut candidates = Vec::new();

            // Emit 8 dogbone directions, prefer cardinals (N/E/S/W).
            let cardinal_bonus = 0.05; // Small cost reduction for cardinal directions.
            for &dir_deg in &DIRS_DEG {
                let (dx, dy) = dir_unit(dir_deg);
                let via_pos = (
                    pad_pos.0 + dx * params.dogbone_offset,
                    pad_pos.1 + dy * params.dogbone_offset,
                );

                // Check if this is a cardinal direction (0, 90, 180, 270).
                let is_cardinal = (dir_deg % 90.0).abs() < 1e-3 || ((dir_deg - 180.0) % 90.0).abs() < 1e-3;

                if let Some(padstack) = available_padstacks.first() {
                    let crossings = count_crossings(world, &(pad_layer.clone(), padstack.to.clone()), via_pos, params.clearance);
                    let blocks_channel = if is_cardinal { -cardinal_bonus } else { 0.0 };

                    candidates.push(EscapeCandidate {
                        kind: EscapeKind::Dogbone {
                            direction_deg: dir_deg,
                            via_span: (pad_layer.clone(), padstack.to.clone()),
                            via_pos,
                        },
                        layer: pad_layer.clone(),
                        cost: CandidateCost {
                            length_mm: params.dogbone_offset,
                            crossings,
                            blocks_channel,
                            via_span_depth: layer_index(&padstack.to) - layer_index(pad_layer),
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
    _params: &GeneratorParams,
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
                via_span_depth: layer_index(&via_span.1) - layer_index(&via_span.0),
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
