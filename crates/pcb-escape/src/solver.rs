//! Greedy solver for escape allocation.
//!
//! Task 6: For a single dense package, pick the lowest-cost non-conflicting set of
//! escape candidates, one per pad.

use designgraph::model::board::ViaPadstackSpec;
use pcb_world::{ids::PadId, object::Layer, SpatialWorld};
use rustc_hash::FxHashMap;

use crate::candidate::{EscapeAllocation, EscapeCandidate, EscapeKind};
use crate::classify::PadClass;
use crate::generator::{generate_candidates_for_pad, GeneratorParams};

/// Extract the via position from an escape candidate if it exists.
fn candidate_via_pos(c: &EscapeCandidate) -> Option<(f64, f64)> {
    match &c.kind {
        EscapeKind::InPadMicrovia { .. } => None, // at pad pos; rely on pad-overlap check elsewhere
        EscapeKind::Dogbone { via_pos, .. } => Some(*via_pos),
        EscapeKind::PlaneDrop { via_pos, .. } => Some(*via_pos),
        _ => None,
    }
}

/// Check if two candidates conflict.
/// Two candidates conflict if their via positions are at the same location (accounting for float precision).
/// NoEscape and Deferred candidates never conflict with anything.
///
/// In Phase 2, we primarily check for exact via position collisions. Since the solver processes
/// pads in priority order, two pads that would place vias at the same location will trigger a conflict.
/// Adjacent pads at 0.5mm pitch with dogbone offsets of 0.5mm will naturally land at different via_pos.
fn candidates_conflict(a: &EscapeCandidate, b: &EscapeCandidate, _clearance: f64) -> bool {
    const FLOAT_EPSILON: f64 = 1e-6;
    let (Some(pa), Some(pb)) = (candidate_via_pos(a), candidate_via_pos(b)) else {
        return false;
    };
    // Exact position match (with floating point tolerance)
    (pa.0 - pb.0).abs() < FLOAT_EPSILON && (pa.1 - pb.1).abs() < FLOAT_EPSILON
}

/// Cost ordering: lexicographic (crossings, length_mm + 0.5*blocks_channel + via_span_depth).
fn cost_tuple(c: &EscapeCandidate) -> (u32, f64) {
    let scalar = c.cost.length_mm + 0.5 * c.cost.blocks_channel + c.cost.via_span_depth as f64;
    (c.cost.crossings, scalar)
}

/// Class priority for escape ordering (lower = first).
fn class_priority(pc: &PadClass) -> u8 {
    match pc {
        PadClass::PlaneBacked { .. } => 0,
        PadClass::DiffPair { .. } => 1,
        PadClass::Signal => 2,
        PadClass::PowerNonPlane => 3,
        PadClass::NoConnect => 4,
    }
}

/// Greedy allocator: pick non-conflicting set of candidates, one per pad.
pub fn greedy_allocate(
    world: &SpatialWorld,
    pads_in_package: &[(PadId, (f64, f64), Layer, PadClass)],
    available_padstacks: &[ViaPadstackSpec],
    params: &GeneratorParams,
) -> EscapeAllocation {
    // 1. Generate candidates for all pads.
    let mut candidates_by_pad: FxHashMap<usize, Vec<EscapeCandidate>> = FxHashMap::default();
    for (idx, (pad_id, pad_pos, pad_layer, pad_class)) in pads_in_package.iter().enumerate() {
        let candidates = generate_candidates_for_pad(
            world,
            pad_id,
            *pad_pos,
            pad_layer,
            pad_class,
            available_padstacks,
            params,
        );
        candidates_by_pad.insert(idx, candidates);
    }

    // 2. Sort pads by priority.
    let mut pad_indices: Vec<usize> = (0..pads_in_package.len()).collect();
    pad_indices.sort_by_key(|idx| {
        let (_, _, _, class) = &pads_in_package[*idx];
        let cand_count = candidates_by_pad[idx].len();
        // Sort by: class priority (ascending), then candidate count (ascending), then pad index (deterministic).
        (class_priority(class), cand_count, *idx)
    });

    // 3. Allocate greedily.
    let mut allocation = EscapeAllocation::new();
    let mut picked_candidates: Vec<EscapeCandidate> = Vec::new();

    for idx in pad_indices {
        let (pad_id, _, pad_layer, _) = &pads_in_package[idx];
        let candidates = &candidates_by_pad[&idx];

        // Find the cheapest candidate that doesn't conflict with already-picked.
        let mut sorted_candidates = candidates.clone();
        sorted_candidates.sort_by(|a, b| cost_tuple(a).partial_cmp(&cost_tuple(b)).unwrap_or(std::cmp::Ordering::Equal));

        let chosen = sorted_candidates
            .iter()
            .find(|c| !picked_candidates.iter().any(|p| candidates_conflict(c, p, params.clearance)))
            .cloned()
            .unwrap_or_else(|| EscapeCandidate {
                kind: EscapeKind::Deferred,
                layer: pad_layer.clone(),
                cost: Default::default(),
            });

        picked_candidates.push(chosen.clone());
        allocation.assign(pad_id.clone(), chosen);
    }

    allocation
}
