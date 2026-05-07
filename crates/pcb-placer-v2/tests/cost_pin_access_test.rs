use pcb_placer_v2::cost::{pin_access::PinAccessCost, CostFn};
use pcb_placer_v2::{ComponentState, PadOffset, PlaceState, RefDes};
use pcb_world::{
    CommitState, NetId, Owner, SpatialWorld, Stage, WorldObject, object::PadShape,
};

fn world_with_blocking_track(layer: &str, x: f64) -> SpatialWorld {
    let mut w = SpatialWorld::new();
    // A long track on F.Cu blocks all 8 escape directions on that layer.
    for d in -10..=10 {
        let dx = d as f64 * 0.1;
        w.insert(
            WorldObject::Track {
                net: NetId::from_str("/blocker"),
                layer: layer.to_string(),
                polyline: vec![(x + dx, -1.0), (x + dx, 1.0)],
                width: 0.2,
            },
            Owner::Net(NetId::from_str("/blocker")),
            Stage::DetailedRoute,
            CommitState::Committed,
        );
    }
    w
}

#[test]
fn pin_access_zero_when_unobstructed() {
    let w = SpatialWorld::new();
    let mut s = PlaceState::new();
    s.add_component(ComponentState {
        ref_des: RefDes::from_str("U1"),
        footprint_id: "test:R0402".to_string(),
        x: 0.0, y: 0.0, theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: false, mass: 1.0,
        pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
        courtyard: vec![],
    });
    let cost = PinAccessCost::new(&w, 2);
    assert!(cost.energy(&s).abs() < 1e-9);
}

#[test]
fn pin_access_positive_when_pad_surrounded() {
    let w = world_with_blocking_track("F.Cu", 0.0);
    let mut s = PlaceState::new();
    s.add_component(ComponentState {
        ref_des: RefDes::from_str("U1"),
        footprint_id: "test:R0402".to_string(),
        x: 0.0, y: 0.0, theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: false, mass: 1.0,
        pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
        courtyard: vec![],
    });
    let cost = PinAccessCost::new(&w, 2);
    assert!(cost.energy(&s) > 0.0);
}
