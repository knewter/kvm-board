use serde::{Deserialize, Serialize};

use pcb_world::ids::PadId;
use rustc_hash::FxHashMap;

pub type Layer = String;

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct CandidateCost {
    pub length_mm: f64,
    pub crossings: u32,
    pub blocks_channel: f64,
    pub via_span_depth: u8,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum EscapeKind {
    /// Microvia in pad. Smallest, most expensive (HDI build).
    InPadMicrovia {
        via_span: (Layer, Layer),
    },
    /// Dogbone: short trace from pad to a via at offset.
    Dogbone {
        direction_deg: f64,
        via_span: (Layer, Layer),
        via_pos: (f64, f64),
    },
    /// Plane drop: via to internal plane layer.
    PlaneDrop {
        plane_layer: Layer,
        via_span: (Layer, Layer),
        via_pos: (f64, f64),
    },
    /// Surface-only escape: trace away from pad on its layer (no via).
    Surface {
        end_pos: (f64, f64),
    },
    /// Pad is a non-electrical / mounting / mechanical pad: no escape needed.
    NoEscape,
    /// Pad escape can't be solved locally: defer to detailed router.
    Deferred,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EscapeCandidate {
    pub kind: EscapeKind,
    pub layer: Layer,
    pub cost: CandidateCost,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct EscapeAllocation {
    /// PadId → chosen candidate. Sorted iteration order (BTreeMap-equivalent).
    assignments: FxHashMap<PadId, EscapeCandidate>,
}

impl EscapeAllocation {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn assign(&mut self, pad: PadId, candidate: EscapeCandidate) {
        self.assignments.insert(pad, candidate);
    }
    pub fn get(&self, pad: &PadId) -> Option<&EscapeCandidate> {
        self.assignments.get(pad)
    }
    pub fn iter(&self) -> impl Iterator<Item = (&PadId, &EscapeCandidate)> {
        // Sort by PadId for determinism.
        let mut items: Vec<_> = self.assignments.iter().collect();
        items.sort_by(|a, b| a.0.cmp(b.0));
        items.into_iter()
    }
    pub fn len(&self) -> usize {
        self.assignments.len()
    }
    pub fn is_empty(&self) -> bool {
        self.assignments.is_empty()
    }
}
