use pcb_placer_v2::{commit_to_world, ComponentState, PadOffset, PlaceState, RefDes, PinRef};
use pcb_world::{
    ids::PadId,
    SpatialWorld, WorldObject, object::PadShape, NetId,
};

#[test]
fn commit_writes_components_and_pads() {
    let mut s = PlaceState::new();
    s.add_component(ComponentState {
        ref_des: RefDes::from_str("U1"),
        footprint_id: "test:R0402".to_string(),
        x: 10.0, y: 20.0, theta: std::f64::consts::FRAC_PI_2,
        layer: "F.Cu".to_string(),
        rotation_free: true, mass: 1.0,
        pad_offsets: vec![
            PadOffset { name: "1".to_string(), dx: 1.0, dy: 0.0, shape: PadShape::Rect { w: 0.5, h: 0.4 } },
            PadOffset { name: "2".to_string(), dx: -1.0, dy: 0.0, shape: PadShape::Rect { w: 0.5, h: 0.4 } },
        ],
        courtyard: vec![(-1.5, -1.0), (1.5, -1.0), (1.5, 1.0), (-1.5, 1.0)],
    });
    let mut world = SpatialWorld::new();
    commit_to_world(&s, &mut world);

    let comp_count = world
        .iter()
        .filter(|(_, e)| matches!(e.object, WorldObject::Component { .. }))
        .count();
    let pad_count = world
        .iter()
        .filter(|(_, e)| matches!(e.object, WorldObject::Pad { .. }))
        .count();
    assert_eq!(comp_count, 1);
    assert_eq!(pad_count, 2);

    // Pad rotation: pad "1" with offset (1,0) at θ=π/2 should land at world (10, 21).
    // Pad world position is computed in commit (it does NOT live in WorldObject::Pad).
    // For this test we just verify the Pad object exists with the correct PadId metadata.
    let pad_ids: Vec<PadId> = world.iter().filter_map(|(_, e)| match &e.object {
        WorldObject::Pad { component, name, .. } => Some(PadId {
            component: component.clone(),
            pad_name: name.clone(),
        }),
        _ => None,
    }).collect();
    assert!(pad_ids.iter().any(|p| p.pad_name == "1"));
}

#[test]
fn commit_propagates_pad_net_from_place_state_nets() {
    let mut state = PlaceState::new();
    state.add_component(ComponentState {
        ref_des: RefDes::from_str("U1"),
        footprint_id: "test:R0402".to_string(),
        x: 0.0, y: 0.0, theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: false, mass: 1.0,
        pad_offsets: vec![
            PadOffset { name: "1".to_string(), dx: -0.5, dy: 0.0,
                        shape: PadShape::Rect { w: 0.5, h: 0.4 } },
            PadOffset { name: "2".to_string(), dx:  0.5, dy: 0.0,
                        shape: PadShape::Rect { w: 0.5, h: 0.4 } },
        ],
        courtyard: vec![],
    });
    state.add_net(NetId::from_str("/A"), vec![PinRef { component_idx: 0, pad_idx: 0 }]);
    state.add_net(NetId::from_str("/B"), vec![PinRef { component_idx: 0, pad_idx: 1 }]);

    let mut world = SpatialWorld::new();
    commit_to_world(&state, &mut world);

    let pad_nets: std::collections::BTreeMap<String, Option<NetId>> = world
        .iter()
        .filter_map(|(_, e)| match &e.object {
            WorldObject::Pad { name, net, .. } => Some((name.clone(), net.clone())),
            _ => None,
        })
        .collect();
    assert_eq!(pad_nets.len(), 2);
    assert_eq!(pad_nets["1"], Some(NetId::from_str("/A")));
    assert_eq!(pad_nets["2"], Some(NetId::from_str("/B")));
}
