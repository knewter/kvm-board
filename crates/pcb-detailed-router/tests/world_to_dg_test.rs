use designgraph::DesignGraph;
use designgraph::model::{Board, Component, Net};
use indexmap::IndexMap;
use pcb_detailed_router::snapshot_to_designgraph;
use pcb_world::{CommitState, NetId, Owner, PadShape, RefDes, SpatialWorld, Stage, WorldObject};

fn template_dg() -> DesignGraph {
    DesignGraph {
        board: Board {
            name: "test".to_string(),
            description: None,
            revision: None,
            width: 50.0,
            height: 50.0,
            layers: 6,
            stackup: None,
            net_classes: vec![],
            stackup_vias: vec![],
        },
        components: vec![Component {
            ref_: "U1".to_string(),
            value: "TEST".to_string(),
            footprint: "test:R0402".to_string(),
            mpn: Some("RC0402-1k".to_string()),
            model: None,
            subcircuit: None,
            pins: IndexMap::new(),
            swappable_pad_groups: vec![],
        }],
        nets: vec![Net {
            name: "/A".to_string(),
            pins: vec![],
            port: Some("A".to_string()),
            class: Some("signal".to_string()),
        }],
        constraints: None,
        placement: None,
        routing: None,
        violations: vec![],
        routing_constraints: None,
    }
}

fn populate_world() -> SpatialWorld {
    let mut world = SpatialWorld::new();
    let r1 = RefDes::from_str("U1");
    let r2 = RefDes::from_str("U2");

    // Component U1 with one pad on /A.
    world.insert(
        WorldObject::Component {
            ref_des: r1.clone(),
            footprint_id: "test:R0402".to_string(),
            pos: (10.0, 5.0),
            rotation_rad: std::f64::consts::FRAC_PI_2, // 90 degrees
            layer: "F.Cu".to_string(),
            courtyard: vec![],
            pads: vec![],
        },
        Owner::Component(r1.clone()),
        Stage::Place,
        CommitState::Committed,
    );

    world.insert(
        WorldObject::Pad {
            component: r1.clone(),
            name: "1".to_string(),
            net: Some(NetId::from_str("/A")),
            layer_set: vec!["F.Cu".to_string()],
            shape: PadShape::Round { d: 0.25 },
            offset: (0.0, 0.0),
            plane_drop_layer: None,
        },
        Owner::Component(r1),
        Stage::Place,
        CommitState::Committed,
    );

    // Component U2 with one pad on /A.
    world.insert(
        WorldObject::Component {
            ref_des: r2.clone(),
            footprint_id: "test:R0402".to_string(),
            pos: (20.0, 5.0),
            rotation_rad: 0.0,
            layer: "F.Cu".to_string(),
            courtyard: vec![],
            pads: vec![],
        },
        Owner::Component(r2.clone()),
        Stage::Place,
        CommitState::Committed,
    );

    world.insert(
        WorldObject::Pad {
            component: r2.clone(),
            name: "1".to_string(),
            net: Some(NetId::from_str("/A")),
            layer_set: vec!["F.Cu".to_string()],
            shape: PadShape::Round { d: 0.25 },
            offset: (0.0, 0.0),
            plane_drop_layer: None,
        },
        Owner::Component(r2),
        Stage::Place,
        CommitState::Committed,
    );

    world
}

#[test]
fn snapshot_produces_components_with_pin_nets() {
    let template = template_dg();
    let world = populate_world();
    let dg = snapshot_to_designgraph(&world, &template);

    assert_eq!(dg.components.len(), 2);
    let u1 = dg.components.iter().find(|c| c.ref_ == "U1").unwrap();
    assert_eq!(u1.footprint, "test:R0402");
    assert_eq!(u1.pins.get("1").map(String::as_str), Some("/A"));
    // value is preserved from template for known components.
    assert_eq!(u1.value, "TEST");

    let u2 = dg.components.iter().find(|c| c.ref_ == "U2").unwrap();
    // U2 isn't in template; value should be empty default.
    assert_eq!(u2.value, "");
}

#[test]
fn snapshot_produces_placement_from_world_positions() {
    let template = template_dg();
    let world = populate_world();
    let dg = snapshot_to_designgraph(&world, &template);

    let placement = dg.placement.expect("placement");
    let u1_pos = placement.positions.get("U1").unwrap();
    assert!((u1_pos.x - 10.0).abs() < 1e-9);
    assert!((u1_pos.y - 5.0).abs() < 1e-9);
    // rotation_rad=PI/2 → 90 degrees
    assert!((u1_pos.rotation - 90.0).abs() < 1e-9);
}

#[test]
fn snapshot_produces_nets_with_pin_refs() {
    let template = template_dg();
    let world = populate_world();
    let dg = snapshot_to_designgraph(&world, &template);

    let net_a = dg.nets.iter().find(|n| n.name == "/A").unwrap();
    // 2 pin refs: "U1.1", "U2.1" — sorted.
    assert_eq!(net_a.pins, vec!["U1.1".to_string(), "U2.1".to_string()]);
    // port copied from template.
    assert_eq!(net_a.port, Some("A".to_string()));
    assert_eq!(net_a.class, Some("signal".to_string()));
}

#[test]
fn snapshot_is_deterministic() {
    let template = template_dg();
    let world = populate_world();
    let a = snapshot_to_designgraph(&world, &template);
    let b = snapshot_to_designgraph(&world, &template);
    // Compare component order + nets order + pin order.
    let a_refs: Vec<_> = a.components.iter().map(|c| c.ref_.as_str()).collect();
    let b_refs: Vec<_> = b.components.iter().map(|c| c.ref_.as_str()).collect();
    assert_eq!(a_refs, b_refs);
    let a_nets: Vec<_> = a.nets.iter().map(|n| n.name.as_str()).collect();
    let b_nets: Vec<_> = b.nets.iter().map(|n| n.name.as_str()).collect();
    assert_eq!(a_nets, b_nets);
}
