use designgraph::model::board::ViaPadstackSpec;
use pcb_escape::{CandidateCost, EscapeAllocation, EscapeCandidate, EscapeKind};
use pcb_world::{
    ids::{NetId, PadId, PkgId, RefDes},
    object::{PadShape, WorldObject},
    CommitState, Owner, SpatialWorld, Stage,
};

/// Test padstack catalog — covers the layer spans the test fixtures use.
/// Mirrors a typical 6-layer kvm-style stackup (F.Cu / In1.Cu / In2-4.Cu planes / B.Cu)
/// without depending on any specific board's TOML.
fn test_catalog() -> Vec<ViaPadstackSpec> {
    vec![
        ViaPadstackSpec {
            from: "F.Cu".into(),
            to: "In1.Cu".into(),
            pad_diameter: 0.23,
            drill: 0.10,
            clearance: 0.07,
            name: Some("BGA microvia".into()),
        },
        ViaPadstackSpec {
            from: "F.Cu".into(),
            to: "B.Cu".into(),
            pad_diameter: 0.45,
            drill: 0.20,
            clearance: 0.15,
            name: Some("Through via".into()),
        },
        ViaPadstackSpec {
            from: "F.Cu".into(),
            to: "In2.Cu".into(),
            pad_diameter: 0.45,
            drill: 0.20,
            clearance: 0.15,
            name: Some("F→GND plane drop".into()),
        },
        ViaPadstackSpec {
            from: "In1.Cu".into(),
            to: "B.Cu".into(),
            pad_diameter: 0.25,
            drill: 0.15,
            clearance: 0.09,
            name: Some("Stacked microvia".into()),
        },
    ]
}

#[test]
fn commit_writes_via_for_in_pad_microvia_candidate() {
    let mut world = SpatialWorld::new();
    let comp = RefDes::from_str("U1");

    world.insert(
        WorldObject::Component {
            ref_des: comp.clone(),
            footprint_id: "test:R0402".to_string(),
            pos: (0.0, 0.0),
            rotation_rad: 0.0,
            layer: "F.Cu".to_string(),
            courtyard: vec![],
            pads: vec![],
        },
        Owner::Component(comp.clone()),
        Stage::Place,
        CommitState::Committed,
    );

    world.insert(
        WorldObject::Pad {
            component: comp.clone(),
            name: "1".to_string(),
            net: Some(NetId::from_str("/A")),
            layer_set: vec!["F.Cu".to_string()],
            shape: PadShape::Round { d: 0.25 },
            plane_drop_layer: None,
            offset: (0.0, 0.0),
        },
        Owner::Component(comp.clone()),
        Stage::Place,
        CommitState::Committed,
    );

    let pad_id = PadId {
        component: comp.clone(),
        pad_name: "1".to_string(),
    };

    let mut alloc = EscapeAllocation::new();
    alloc.assign(
        pad_id,
        EscapeCandidate {
            kind: EscapeKind::InPadMicrovia {
                via_span: ("F.Cu".to_string(), "In1.Cu".to_string()),
            },
            layer: "F.Cu".to_string(),
            cost: CandidateCost::default(),
        },
    );

    let pkg_id = PkgId(0);
    pcb_escape::commit_allocation(&mut world, pkg_id, &alloc, &test_catalog());

    let n_vias = world
        .iter()
        .filter(|(_, e)| matches!(e.object, WorldObject::Via { .. }))
        .count();
    assert_eq!(n_vias, 1, "InPadMicrovia should create exactly 1 via");
}

#[test]
fn commit_writes_via_and_track_for_dogbone_candidate() {
    let mut world = SpatialWorld::new();
    let comp = RefDes::from_str("U1");

    world.insert(
        WorldObject::Component {
            ref_des: comp.clone(),
            footprint_id: "test:R0402".to_string(),
            pos: (0.0, 0.0),
            rotation_rad: 0.0,
            layer: "F.Cu".to_string(),
            courtyard: vec![],
            pads: vec![],
        },
        Owner::Component(comp.clone()),
        Stage::Place,
        CommitState::Committed,
    );

    world.insert(
        WorldObject::Pad {
            component: comp.clone(),
            name: "1".to_string(),
            net: Some(NetId::from_str("/A")),
            layer_set: vec!["F.Cu".to_string()],
            shape: PadShape::Round { d: 0.25 },
            plane_drop_layer: None,
            offset: (0.0, 0.0),
        },
        Owner::Component(comp.clone()),
        Stage::Place,
        CommitState::Committed,
    );

    let pad_id = PadId {
        component: comp.clone(),
        pad_name: "1".to_string(),
    };

    let mut alloc = EscapeAllocation::new();
    alloc.assign(
        pad_id,
        EscapeCandidate {
            kind: EscapeKind::Dogbone {
                direction_deg: 0.0,
                via_span: ("F.Cu".to_string(), "B.Cu".to_string()),
                via_pos: (0.5, 0.0),
            },
            layer: "F.Cu".to_string(),
            cost: CandidateCost::default(),
        },
    );

    let pkg_id = PkgId(0);
    pcb_escape::commit_allocation(&mut world, pkg_id, &alloc, &test_catalog());

    let n_vias = world
        .iter()
        .filter(|(_, e)| matches!(e.object, WorldObject::Via { .. }))
        .count();
    let n_tracks = world
        .iter()
        .filter(|(_, e)| matches!(e.object, WorldObject::Track { .. }))
        .count();

    assert_eq!(n_vias, 1, "Dogbone should create exactly 1 via");
    assert_eq!(n_tracks, 1, "Dogbone should create exactly 1 track");
}

#[test]
fn commit_writes_via_and_planedrop_for_planedrop_candidate() {
    let mut world = SpatialWorld::new();
    let comp = RefDes::from_str("U1");

    world.insert(
        WorldObject::Component {
            ref_des: comp.clone(),
            footprint_id: "test:R0402".to_string(),
            pos: (0.0, 0.0),
            rotation_rad: 0.0,
            layer: "F.Cu".to_string(),
            courtyard: vec![],
            pads: vec![],
        },
        Owner::Component(comp.clone()),
        Stage::Place,
        CommitState::Committed,
    );

    world.insert(
        WorldObject::Pad {
            component: comp.clone(),
            name: "1".to_string(),
            net: Some(NetId::from_str("/GND")),
            layer_set: vec!["F.Cu".to_string()],
            shape: PadShape::Round { d: 0.25 },
            plane_drop_layer: None,
            offset: (0.0, 0.0),
        },
        Owner::Component(comp.clone()),
        Stage::Place,
        CommitState::Committed,
    );

    let pad_id = PadId {
        component: comp.clone(),
        pad_name: "1".to_string(),
    };

    let mut alloc = EscapeAllocation::new();
    alloc.assign(
        pad_id.clone(),
        EscapeCandidate {
            kind: EscapeKind::PlaneDrop {
                plane_layer: "In2.Cu".to_string(),
                via_span: ("F.Cu".to_string(), "In2.Cu".to_string()),
                via_pos: (0.0, 0.0),
            },
            layer: "F.Cu".to_string(),
            cost: CandidateCost::default(),
        },
    );

    let pkg_id = PkgId(0);
    pcb_escape::commit_allocation(&mut world, pkg_id, &alloc, &test_catalog());

    let n_vias = world
        .iter()
        .filter(|(_, e)| matches!(e.object, WorldObject::Via { .. }))
        .count();
    let n_drops = world
        .iter()
        .filter(|(_, e)| matches!(e.object, WorldObject::PlaneDrop { .. }))
        .count();

    assert_eq!(n_vias, 1, "PlaneDrop should create exactly 1 via");
    assert_eq!(n_drops, 1, "PlaneDrop should create exactly 1 PlaneDrop object");
}

#[test]
fn commit_writes_track_for_surface_candidate() {
    let mut world = SpatialWorld::new();
    let comp = RefDes::from_str("U1");

    world.insert(
        WorldObject::Component {
            ref_des: comp.clone(),
            footprint_id: "test:R0402".to_string(),
            pos: (0.0, 0.0),
            rotation_rad: 0.0,
            layer: "F.Cu".to_string(),
            courtyard: vec![],
            pads: vec![],
        },
        Owner::Component(comp.clone()),
        Stage::Place,
        CommitState::Committed,
    );

    world.insert(
        WorldObject::Pad {
            component: comp.clone(),
            name: "1".to_string(),
            net: Some(NetId::from_str("/A")),
            layer_set: vec!["F.Cu".to_string()],
            shape: PadShape::Round { d: 0.25 },
            plane_drop_layer: None,
            offset: (0.0, 0.0),
        },
        Owner::Component(comp.clone()),
        Stage::Place,
        CommitState::Committed,
    );

    let pad_id = PadId {
        component: comp.clone(),
        pad_name: "1".to_string(),
    };

    let mut alloc = EscapeAllocation::new();
    alloc.assign(
        pad_id,
        EscapeCandidate {
            kind: EscapeKind::Surface {
                end_pos: (1.0, 0.0),
            },
            layer: "F.Cu".to_string(),
            cost: CandidateCost::default(),
        },
    );

    let pkg_id = PkgId(0);
    pcb_escape::commit_allocation(&mut world, pkg_id, &alloc, &test_catalog());

    let n_tracks = world
        .iter()
        .filter(|(_, e)| matches!(e.object, WorldObject::Track { .. }))
        .count();
    let n_vias = world
        .iter()
        .filter(|(_, e)| matches!(e.object, WorldObject::Via { .. }))
        .count();

    assert_eq!(n_tracks, 1, "Surface should create exactly 1 track");
    assert_eq!(n_vias, 0, "Surface should create no vias");
}

#[test]
fn commit_no_op_for_no_escape() {
    let mut world = SpatialWorld::new();
    let comp = RefDes::from_str("U1");

    world.insert(
        WorldObject::Component {
            ref_des: comp.clone(),
            footprint_id: "test:R0402".to_string(),
            pos: (0.0, 0.0),
            rotation_rad: 0.0,
            layer: "F.Cu".to_string(),
            courtyard: vec![],
            pads: vec![],
        },
        Owner::Component(comp.clone()),
        Stage::Place,
        CommitState::Committed,
    );

    world.insert(
        WorldObject::Pad {
            component: comp.clone(),
            name: "1".to_string(),
            net: None,
            layer_set: vec!["F.Cu".to_string()],
            shape: PadShape::Round { d: 0.25 },
            plane_drop_layer: None,
            offset: (0.0, 0.0),
        },
        Owner::Component(comp.clone()),
        Stage::Place,
        CommitState::Committed,
    );

    let count_before_commit = world.len();
    let pad_id = PadId {
        component: comp.clone(),
        pad_name: "1".to_string(),
    };

    let mut alloc = EscapeAllocation::new();
    alloc.assign(
        pad_id,
        EscapeCandidate {
            kind: EscapeKind::NoEscape,
            layer: "F.Cu".to_string(),
            cost: CandidateCost::default(),
        },
    );

    let pkg_id = PkgId(0);
    pcb_escape::commit_allocation(&mut world, pkg_id, &alloc, &test_catalog());

    // NoEscape should not add any objects
    assert_eq!(world.len(), count_before_commit);
}

#[test]
fn commit_writes_reservation_for_deferred_candidate() {
    let mut world = SpatialWorld::new();
    let comp = RefDes::from_str("U1");

    world.insert(
        WorldObject::Component {
            ref_des: comp.clone(),
            footprint_id: "test:R0402".to_string(),
            pos: (0.0, 0.0),
            rotation_rad: 0.0,
            layer: "F.Cu".to_string(),
            courtyard: vec![],
            pads: vec![],
        },
        Owner::Component(comp.clone()),
        Stage::Place,
        CommitState::Committed,
    );

    world.insert(
        WorldObject::Pad {
            component: comp.clone(),
            name: "1".to_string(),
            net: Some(NetId::from_str("/A")),
            layer_set: vec!["F.Cu".to_string()],
            shape: PadShape::Round { d: 0.25 },
            plane_drop_layer: None,
            offset: (0.0, 0.0),
        },
        Owner::Component(comp.clone()),
        Stage::Place,
        CommitState::Committed,
    );

    let pad_id = PadId {
        component: comp.clone(),
        pad_name: "1".to_string(),
    };

    let mut alloc = EscapeAllocation::new();
    alloc.assign(
        pad_id,
        EscapeCandidate {
            kind: EscapeKind::Deferred,
            layer: "F.Cu".to_string(),
            cost: CandidateCost::default(),
        },
    );

    let pkg_id = PkgId(0);
    pcb_escape::commit_allocation(&mut world, pkg_id, &alloc, &test_catalog());

    let n_reservations = world
        .iter()
        .filter(|(_, e)| matches!(e.object, WorldObject::Reservation { .. }))
        .count();

    assert_eq!(
        n_reservations, 1,
        "Deferred should create exactly 1 Reservation"
    );
}

#[test]
fn commit_uses_correct_owner_and_stage() {
    let mut world = SpatialWorld::new();
    let comp = RefDes::from_str("U1");

    world.insert(
        WorldObject::Component {
            ref_des: comp.clone(),
            footprint_id: "test:R0402".to_string(),
            pos: (0.0, 0.0),
            rotation_rad: 0.0,
            layer: "F.Cu".to_string(),
            courtyard: vec![],
            pads: vec![],
        },
        Owner::Component(comp.clone()),
        Stage::Place,
        CommitState::Committed,
    );

    world.insert(
        WorldObject::Pad {
            component: comp.clone(),
            name: "1".to_string(),
            net: Some(NetId::from_str("/A")),
            layer_set: vec!["F.Cu".to_string()],
            shape: PadShape::Round { d: 0.25 },
            plane_drop_layer: None,
            offset: (0.0, 0.0),
        },
        Owner::Component(comp.clone()),
        Stage::Place,
        CommitState::Committed,
    );

    let pad_id = PadId {
        component: comp.clone(),
        pad_name: "1".to_string(),
    };

    let mut alloc = EscapeAllocation::new();
    alloc.assign(
        pad_id,
        EscapeCandidate {
            kind: EscapeKind::InPadMicrovia {
                via_span: ("F.Cu".to_string(), "In1.Cu".to_string()),
            },
            layer: "F.Cu".to_string(),
            cost: CandidateCost::default(),
        },
    );

    let pkg_id = PkgId(42);
    pcb_escape::commit_allocation(&mut world, pkg_id, &alloc, &test_catalog());

    for (_, entry) in world.iter() {
        if matches!(entry.object, WorldObject::Via { .. }) {
            assert_eq!(entry.owner, Owner::DensePackage(PkgId(42)));
            assert_eq!(entry.source, Stage::Escape);
            assert_eq!(entry.commit, CommitState::Committed);
        }
    }
}
