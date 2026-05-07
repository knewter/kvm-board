use crate::ids::{ObjectId, PadId};
use crate::object::{Layer, Point};
use crate::SpatialWorld;

#[derive(Debug, Clone, PartialEq)]
pub struct PadAccess {
    pub legal_escape_dirs: Vec<EscapeDir>,
    pub legal_via_spans: Vec<(Layer, Layer)>,
    pub blocked_by: Vec<ObjectId>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum EscapeDir {
    N,
    NE,
    E,
    SE,
    S,
    SW,
    W,
    NW,
}

const ALL_DIRS: [EscapeDir; 8] = [
    EscapeDir::N,
    EscapeDir::NE,
    EscapeDir::E,
    EscapeDir::SE,
    EscapeDir::S,
    EscapeDir::SW,
    EscapeDir::W,
    EscapeDir::NW,
];

pub fn query_pad_access(
    world: &SpatialWorld,
    _pad: &PadId,
    pad_pos: Point,
    layer: &Layer,
) -> PadAccess {
    // Phase 0: simple obstacle scan. Each direction is "legal" if a 0.5mm probe
    // segment in that direction does not collide with another committed track,
    // via, or keepout on the same layer.
    let probe_len = 0.5;
    let clearance = 0.10;
    let mut legal = Vec::new();
    let mut blocked = Vec::new();
    for d in ALL_DIRS {
        let (dx, dy) = dir_unit(d);
        let end = (pad_pos.0 + dx * probe_len, pad_pos.1 + dy * probe_len);
        let hits = crate::query::query_segment(world, (pad_pos, end), layer, clearance);
        if hits.is_empty() {
            legal.push(d);
        } else {
            for h in hits {
                blocked.push(match h {
                    crate::query::SegmentHit::Track { id, .. }
                    | crate::query::SegmentHit::Via { id, .. }
                    | crate::query::SegmentHit::Pad { id }
                    | crate::query::SegmentHit::Keepout { id } => id,
                });
            }
        }
    }
    PadAccess {
        legal_escape_dirs: legal,
        legal_via_spans: Vec::new(),
        blocked_by: blocked,
    }
}

fn dir_unit(d: EscapeDir) -> (f64, f64) {
    let s = std::f64::consts::FRAC_1_SQRT_2;
    match d {
        EscapeDir::N => (0.0, 1.0),
        EscapeDir::NE => (s, s),
        EscapeDir::E => (1.0, 0.0),
        EscapeDir::SE => (s, -s),
        EscapeDir::S => (0.0, -1.0),
        EscapeDir::SW => (-s, -s),
        EscapeDir::W => (-1.0, 0.0),
        EscapeDir::NW => (-s, s),
    }
}
