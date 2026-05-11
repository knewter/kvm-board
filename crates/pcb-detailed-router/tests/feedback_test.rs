use designgraph::DesignGraph;
use designgraph::model::{Board, Component, Net};
use designgraph::model::board::ViaPadstackSpec;
use indexmap::IndexMap;
use pcb_detailed_router::feedback_builder::build_feedback_from_result;
use pcb_router::routing_types::RoutingResult;
use pcb_world::{
    CommitState, Feedback, NetId, Owner, PadShape, RefDes, SpatialWorld, Stage, WorldObject,
};

fn empty_result() -> RoutingResult {
    RoutingResult {
        routes: vec![],
        vias: vec![],
        failed: vec![],
        iterations: 0,
        fragment_index: Default::default(),
        event_records: vec![],
        blocker_oracle: Default::default(),
        swapped_pairs: vec![],
        rescue_budget_hits: vec![],
    }
}

fn template_dg() -> DesignGraph {
    DesignGraph {
        board: Board {
            name: "test".to_string(),
            description: None,
            revision: None,
            width: 50.0,
            height: 50.0,
            layers: 6,
            stackup: Some(vec![
                "F.Cu".to_string(),
                "In1.Cu".to_string(),
                "In2.Cu:GND".to_string(),
                "In3.Cu:+3V3".to_string(),
                "In4.Cu:+1V2".to_string(),
                "B.Cu".to_string(),
            ]),
            net_classes: vec![],
            stackup_vias: vec![ViaPadstackSpec {
                from: "F.Cu".to_string(),
                to: "B.Cu".to_string(),
                pad_diameter: 0.45,
                drill: 0.25,
                clearance: 0.1,
                name: None,
            }],
        },
        components: vec![
            Component {
                ref_: "U1".to_string(),
                value: "TEST".to_string(),
                footprint: "test:R0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: {
                    let mut m: IndexMap<String, String> = IndexMap::new();
                    m.insert("1".to_string(), "/A".to_string());
                    m
                },
                swappable_pad_groups: vec![],
            },
            Component {
                ref_: "U2".to_string(),
                value: "TEST".to_string(),
                footprint: "test:R0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: {
                    let mut m: IndexMap<String, String> = IndexMap::new();
                    m.insert("1".to_string(), "/A".to_string());
                    m
                },
                swappable_pad_groups: vec![],
            },
        ],
        nets: vec![Net {
            name: "/A".to_string(),
            pins: vec!["U1.1".to_string(), "U2.1".to_string()],
            port: None,
            class: None,
        }],
        constraints: None,
        placement: None,
        routing: None,
        violations: vec![],
        routing_constraints: None,
    }
}

#[test]
fn empty_failed_produces_no_feedback() {
    let world = SpatialWorld::new();
    let dg = template_dg();
    let result = empty_result();
    let fb = build_feedback_from_result(&world, &dg, &result);
    assert!(fb.is_empty());
}

#[test]
fn one_failed_net_produces_respread_region_and_bump_history() {
    let mut world = SpatialWorld::new();

    let u1 = RefDes::from_str("U1");
    world.insert(
        WorldObject::Component {
            ref_des: u1.clone(),
            footprint_id: "test".to_string(),
            pos: (10.0, 10.0),
            rotation_rad: 0.0,
            layer: "F.Cu".to_string(),
            courtyard: vec![],
            pads: vec![],
        },
        Owner::Component(u1.clone()),
        Stage::Place,
        CommitState::Committed,
    );
    world.insert(
        WorldObject::Pad {
            component: u1.clone(),
            name: "1".to_string(),
            net: Some(NetId::from_str("/A")),
            layer_set: vec!["F.Cu".to_string()],
            shape: PadShape::Round { d: 0.25 },
            offset: (0.0, 0.0),
            plane_drop_layer: None,
        },
        Owner::Component(u1),
        Stage::Place,
        CommitState::Committed,
    );

    let u2 = RefDes::from_str("U2");
    world.insert(
        WorldObject::Component {
            ref_des: u2.clone(),
            footprint_id: "test".to_string(),
            pos: (20.0, 20.0),
            rotation_rad: 0.0,
            layer: "F.Cu".to_string(),
            courtyard: vec![],
            pads: vec![],
        },
        Owner::Component(u2.clone()),
        Stage::Place,
        CommitState::Committed,
    );
    world.insert(
        WorldObject::Pad {
            component: u2.clone(),
            name: "1".to_string(),
            net: Some(NetId::from_str("/A")),
            layer_set: vec!["F.Cu".to_string()],
            shape: PadShape::Round { d: 0.25 },
            offset: (0.0, 0.0),
            plane_drop_layer: None,
        },
        Owner::Component(u2),
        Stage::Place,
        CommitState::Committed,
    );

    let dg = template_dg();
    let mut result = empty_result();
    result.failed.push("/A".to_string());

    let fb = build_feedback_from_result(&world, &dg, &result);

    // Expect at least one RespreadRegion and one BumpHistory for the failed net.
    let respread_count = fb
        .iter()
        .filter(|f| matches!(f, Feedback::RespreadRegion { .. }))
        .count();
    let bump_count = fb
        .iter()
        .filter(|f| matches!(f, Feedback::BumpHistory { .. }))
        .count();

    assert_eq!(respread_count, 1, "Expected 1 RespreadRegion feedback");
    assert_eq!(bump_count, 1, "Expected 1 BumpHistory feedback");

    // Verify the RespreadRegion contains the bounding box of the two pads.
    if let Some(Feedback::RespreadRegion { bbox, urgency, reason }) =
        fb.iter().find(|f| matches!(f, Feedback::RespreadRegion { .. }))
    {
        assert_eq!(*urgency, 1.0);
        assert!(reason.contains("failed to route"));
        // The bbox should contain both pad positions with some padding.
        let ((min_x, min_y), (max_x, max_y)) = bbox;
        assert!(*min_x <= 10.0);
        assert!(*min_y <= 10.0);
        assert!(*max_x >= 20.0);
        assert!(*max_y >= 20.0);
    } else {
        panic!("Expected to find RespreadRegion feedback");
    }
}

#[test]
fn single_pad_bbox_gets_padded() {
    let mut world = SpatialWorld::new();

    let u1 = RefDes::from_str("U1");
    world.insert(
        WorldObject::Component {
            ref_des: u1.clone(),
            footprint_id: "test".to_string(),
            pos: (10.0, 10.0),
            rotation_rad: 0.0,
            layer: "F.Cu".to_string(),
            courtyard: vec![],
            pads: vec![],
        },
        Owner::Component(u1.clone()),
        Stage::Place,
        CommitState::Committed,
    );
    world.insert(
        WorldObject::Pad {
            component: u1.clone(),
            name: "1".to_string(),
            net: Some(NetId::from_str("/B")),
            layer_set: vec!["F.Cu".to_string()],
            shape: PadShape::Round { d: 0.25 },
            offset: (0.0, 0.0),
            plane_drop_layer: None,
        },
        Owner::Component(u1),
        Stage::Place,
        CommitState::Committed,
    );

    let dg = template_dg();
    let mut result = empty_result();
    result.failed.push("/B".to_string());

    let fb = build_feedback_from_result(&world, &dg, &result);

    // Expect one RespreadRegion.
    if let Some(Feedback::RespreadRegion { bbox, .. }) =
        fb.iter().find(|f| matches!(f, Feedback::RespreadRegion { .. }))
    {
        let ((min_x, min_y), (max_x, max_y)) = bbox;
        let width = max_x - min_x;
        let height = max_y - min_y;

        // For a single pad at (10, 10), the bbox should be padded by 1mm on each side,
        // resulting in a bbox width and height > 0.5.
        assert!(width > 0.5, "bbox width should be > 0.5 for padded single-pad case");
        assert!(height > 0.5, "bbox height should be > 0.5 for padded single-pad case");
    } else {
        panic!("Expected RespreadRegion feedback for single pad");
    }
}

#[test]
fn multiple_failed_nets_produce_multiple_feedback_items() {
    let mut world = SpatialWorld::new();

    // Net /A with U1 and U2
    let u1 = RefDes::from_str("U1");
    world.insert(
        WorldObject::Component {
            ref_des: u1.clone(),
            footprint_id: "test".to_string(),
            pos: (10.0, 10.0),
            rotation_rad: 0.0,
            layer: "F.Cu".to_string(),
            courtyard: vec![],
            pads: vec![],
        },
        Owner::Component(u1.clone()),
        Stage::Place,
        CommitState::Committed,
    );
    world.insert(
        WorldObject::Pad {
            component: u1.clone(),
            name: "1".to_string(),
            net: Some(NetId::from_str("/A")),
            layer_set: vec!["F.Cu".to_string()],
            shape: PadShape::Round { d: 0.25 },
            offset: (0.0, 0.0),
            plane_drop_layer: None,
        },
        Owner::Component(u1),
        Stage::Place,
        CommitState::Committed,
    );

    // Net /B with U3
    let u3 = RefDes::from_str("U3");
    world.insert(
        WorldObject::Component {
            ref_des: u3.clone(),
            footprint_id: "test".to_string(),
            pos: (30.0, 30.0),
            rotation_rad: 0.0,
            layer: "F.Cu".to_string(),
            courtyard: vec![],
            pads: vec![],
        },
        Owner::Component(u3.clone()),
        Stage::Place,
        CommitState::Committed,
    );
    world.insert(
        WorldObject::Pad {
            component: u3.clone(),
            name: "1".to_string(),
            net: Some(NetId::from_str("/B")),
            layer_set: vec!["F.Cu".to_string()],
            shape: PadShape::Round { d: 0.25 },
            offset: (0.0, 0.0),
            plane_drop_layer: None,
        },
        Owner::Component(u3),
        Stage::Place,
        CommitState::Committed,
    );

    let dg = template_dg();
    let mut result = empty_result();
    result.failed.push("/A".to_string());
    result.failed.push("/B".to_string());

    let fb = build_feedback_from_result(&world, &dg, &result);

    // Each failed net should generate at least 2 feedback items (RespreadRegion + BumpHistory).
    // So minimum is 4 (2 nets × 2 items each).
    assert!(
        fb.len() >= 4,
        "Expected at least 4 feedback items for 2 failed nets, got {}",
        fb.len()
    );

    let respread_count = fb
        .iter()
        .filter(|f| matches!(f, Feedback::RespreadRegion { .. }))
        .count();
    assert_eq!(respread_count, 2, "Expected 2 RespreadRegion items");
}
