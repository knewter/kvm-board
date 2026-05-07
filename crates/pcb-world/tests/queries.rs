use pcb_world::query::{query_segment, query_via, SegmentHit, ViaHit};
use pcb_world::{
    CommitState, NetId, Owner, SpatialWorld, Stage, WorldObject,
};

#[test]
fn segment_query_finds_intersecting_track_on_same_layer() {
    let mut world = SpatialWorld::new();
    world.insert(
        WorldObject::Track {
            net: NetId::from_str("A"),
            layer: "F.Cu".to_string(),
            polyline: vec![(0.0, 0.0), (10.0, 0.0)],
            width: 0.2,
        },
        Owner::Net(NetId::from_str("A")),
        Stage::DetailedRoute,
        CommitState::Committed,
    );
    let hits = query_segment(&world, ((5.0, -1.0), (5.0, 1.0)), &"F.Cu".to_string(), 0.05);
    assert!(hits.iter().any(|h| matches!(h, SegmentHit::Track { .. })));
}

#[test]
fn segment_query_ignores_other_layers() {
    let mut world = SpatialWorld::new();
    world.insert(
        WorldObject::Track {
            net: NetId::from_str("A"),
            layer: "B.Cu".to_string(),
            polyline: vec![(0.0, 0.0), (10.0, 0.0)],
            width: 0.2,
        },
        Owner::Net(NetId::from_str("A")),
        Stage::DetailedRoute,
        CommitState::Committed,
    );
    let hits = query_segment(&world, ((5.0, -1.0), (5.0, 1.0)), &"F.Cu".to_string(), 0.05);
    assert!(hits.is_empty());
}

#[test]
fn via_query_finds_overlapping_via_on_overlapping_span() {
    let mut world = SpatialWorld::new();
    world.insert(
        WorldObject::Via {
            net: NetId::from_str("A"),
            span: ("F.Cu".to_string(), "B.Cu".to_string()),
            pos: (1.0, 1.0),
            padstack_id: "v0.45".to_string(),
            drilled_pad: None,
        },
        Owner::Net(NetId::from_str("A")),
        Stage::DetailedRoute,
        CommitState::Committed,
    );
    let hits = query_via(
        &world,
        ("F.Cu".to_string(), "In1.Cu".to_string()),
        (1.0, 1.0),
        0.30,
    );
    assert!(hits.iter().any(|h| matches!(h, ViaHit::Via { .. })));
}

#[test]
fn via_query_ignores_far_via() {
    let mut world = SpatialWorld::new();
    world.insert(
        WorldObject::Via {
            net: NetId::from_str("A"),
            span: ("F.Cu".to_string(), "B.Cu".to_string()),
            pos: (5.0, 5.0),
            padstack_id: "v0.45".to_string(),
            drilled_pad: None,
        },
        Owner::Net(NetId::from_str("A")),
        Stage::DetailedRoute,
        CommitState::Committed,
    );
    let hits = query_via(
        &world,
        ("F.Cu".to_string(), "B.Cu".to_string()),
        (1.0, 1.0),
        0.30,
    );
    assert!(hits.is_empty());
}
