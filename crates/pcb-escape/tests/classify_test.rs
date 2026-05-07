//! Integration tests for PadClassifier.

use designgraph::DesignGraph;
use pcb_escape::{DiffPairDetector, PadClass, PadClassifier};
use pcb_world::{
    ids::{PadId, RefDes},
    meta::{CommitState, Owner, Stage},
    object::{PadShape, WorldObject},
    NetId, SpatialWorld,
};

fn make_world_with_pads(
    pads: Vec<(RefDes, String, Option<NetId>, Vec<String>)>,
) -> SpatialWorld {
    let mut world = SpatialWorld::new();
    for (component, name, net, layers) in pads {
        let obj = WorldObject::Pad {
            component,
            name,
            net,
            layer_set: layers,
            shape: PadShape::Round { d: 0.5 },
            plane_drop_layer: None,
            offset: (0.0, 0.0),
        };
        world.insert(obj, Owner::Stage(Stage::Place), Stage::Place, CommitState::Committed);
    }
    world
}

fn make_dg_with_stackup(stackup: Vec<String>) -> DesignGraph {
    let mut board = designgraph::model::Board::default();
    board.stackup = Some(stackup);

    DesignGraph {
        board,
        components: vec![],
        nets: vec![],
        constraints: None,
        placement: None,
        routing: None,
        violations: vec![],
        routing_constraints: None,
    }
}

#[test]
fn classify_plane_backed_pad_with_slash_prefix() {
    let dg = make_dg_with_stackup(vec!["F.Cu".to_string(), "In2.Cu:GND".to_string()]);
    let detector = DiffPairDetector::default();
    let classifier = PadClassifier::new(&dg, &detector);

    let world = make_world_with_pads(vec![(
        RefDes::from_str("U5"),
        "A1".to_string(),
        Some(NetId::from_str("/GND")),
        vec!["F.Cu".to_string()],
    )]);

    let pad_id = PadId {
        component: RefDes::from_str("U5"),
        pad_name: "A1".to_string(),
    };

    match classifier.classify(&world, &pad_id) {
        PadClass::PlaneBacked { plane_layer } => {
            assert_eq!(plane_layer, "In2.Cu");
        }
        other => panic!("expected PlaneBacked, got {:?}", other),
    }
}

#[test]
fn classify_plane_backed_pad_bare_name() {
    let dg = make_dg_with_stackup(vec!["F.Cu".to_string(), "In2.Cu:GND".to_string()]);
    let detector = DiffPairDetector::default();
    let classifier = PadClassifier::new(&dg, &detector);

    let world = make_world_with_pads(vec![(
        RefDes::from_str("U5"),
        "A1".to_string(),
        Some(NetId::from_str("GND")),
        vec!["F.Cu".to_string()],
    )]);

    let pad_id = PadId {
        component: RefDes::from_str("U5"),
        pad_name: "A1".to_string(),
    };

    match classifier.classify(&world, &pad_id) {
        PadClass::PlaneBacked { plane_layer } => {
            assert_eq!(plane_layer, "In2.Cu");
        }
        other => panic!("expected PlaneBacked, got {:?}", other),
    }
}

#[test]
fn classify_diff_pair_pad() {
    let dg = make_dg_with_stackup(vec!["F.Cu".to_string()]);
    let detector = DiffPairDetector::with_partners(vec![(
        NetId::from_str("/HDMI_D0_P"),
        NetId::from_str("/HDMI_D0_N"),
    )]);
    let classifier = PadClassifier::new(&dg, &detector);

    let world = make_world_with_pads(vec![(
        RefDes::from_str("U5"),
        "B1".to_string(),
        Some(NetId::from_str("/HDMI_D0_P")),
        vec!["F.Cu".to_string()],
    )]);

    let pad_id = PadId {
        component: RefDes::from_str("U5"),
        pad_name: "B1".to_string(),
    };

    match classifier.classify(&world, &pad_id) {
        PadClass::DiffPair { partner_net } => {
            assert_eq!(partner_net, NetId::from_str("/HDMI_D0_N"));
        }
        other => panic!("expected DiffPair, got {:?}", other),
    }
}

#[test]
fn classify_signal_pad() {
    let dg = make_dg_with_stackup(vec!["F.Cu".to_string()]);
    let detector = DiffPairDetector::default();
    let classifier = PadClassifier::new(&dg, &detector);

    let world = make_world_with_pads(vec![(
        RefDes::from_str("U5"),
        "C1".to_string(),
        Some(NetId::from_str("/CLK_50MHz")),
        vec!["F.Cu".to_string()],
    )]);

    let pad_id = PadId {
        component: RefDes::from_str("U5"),
        pad_name: "C1".to_string(),
    };

    assert_eq!(classifier.classify(&world, &pad_id), PadClass::Signal);
}

#[test]
fn classify_no_connect_pad() {
    let dg = make_dg_with_stackup(vec!["F.Cu".to_string()]);
    let detector = DiffPairDetector::default();
    let classifier = PadClassifier::new(&dg, &detector);

    let world = make_world_with_pads(vec![(
        RefDes::from_str("U5"),
        "D1".to_string(),
        None,
        vec!["F.Cu".to_string()],
    )]);

    let pad_id = PadId {
        component: RefDes::from_str("U5"),
        pad_name: "D1".to_string(),
    };

    assert_eq!(classifier.classify(&world, &pad_id), PadClass::NoConnect);
}

#[test]
fn classify_plane_backed_priority_over_signal() {
    // If a pad is on both a plane and happens to match a signal pattern,
    // plane-backed takes priority.
    let dg = make_dg_with_stackup(vec!["F.Cu".to_string(), "In2.Cu:GND".to_string()]);
    let detector = DiffPairDetector::default();
    let classifier = PadClassifier::new(&dg, &detector);

    let world = make_world_with_pads(vec![(
        RefDes::from_str("U5"),
        "E1".to_string(),
        Some(NetId::from_str("/GND")),
        vec!["F.Cu".to_string()],
    )]);

    let pad_id = PadId {
        component: RefDes::from_str("U5"),
        pad_name: "E1".to_string(),
    };

    match classifier.classify(&world, &pad_id) {
        PadClass::PlaneBacked { plane_layer } => {
            assert_eq!(plane_layer, "In2.Cu");
        }
        other => panic!("expected PlaneBacked (priority), got {:?}", other),
    }
}
