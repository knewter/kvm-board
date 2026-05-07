use pcb_escape::{CandidateCost, EscapeAllocation, EscapeCandidate, EscapeKind};
use pcb_world::{ids::PadId, RefDes};

#[test]
fn candidate_round_trips_serde() {
    let c = EscapeCandidate {
        kind: EscapeKind::Dogbone {
            direction_deg: 45.0,
            via_span: ("F.Cu".to_string(), "In1.Cu".to_string()),
            via_pos: (1.0, 1.0),
        },
        layer: "F.Cu".to_string(),
        cost: CandidateCost {
            length_mm: 0.7,
            crossings: 0,
            blocks_channel: 0.0,
            via_span_depth: 1,
        },
    };
    let s = serde_json::to_string(&c).unwrap();
    let _back: EscapeCandidate = serde_json::from_str(&s).unwrap();
}

#[test]
fn allocation_can_be_built_and_indexed_by_pad_id() {
    let mut alloc = EscapeAllocation::new();
    let pad = PadId {
        component: RefDes::from_str("U5"),
        pad_name: "A1".to_string(),
    };
    alloc.assign(
        pad.clone(),
        EscapeCandidate {
            kind: EscapeKind::Deferred,
            layer: "F.Cu".to_string(),
            cost: CandidateCost::default(),
        },
    );
    assert!(alloc.get(&pad).is_some());
    assert_eq!(alloc.len(), 1);
}
