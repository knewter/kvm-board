//! Phase 4.10.D.3 — Phase 2 emits PinSwap when a swappable pad goes Deferred.

use designgraph::model::{Board, Component, DesignGraph};
use indexmap::IndexMap;
use pcb_escape::Phase2EscapeStage;
use pcb_world::{
    object::KeepoutSource, CommitState, Feedback, NetId, Owner, PadShape, RefDes, SpatialWorld,
    Stage, StageOutcome, StageTrait, WorldObject,
};

fn make_dg_with_swappable_pads() -> DesignGraph {
    let mut pins = IndexMap::new();
    pins.insert("D1".to_string(), "HDMID0P".to_string());
    pins.insert("D2".to_string(), "HDMID0N".to_string());
    DesignGraph {
        board: Board {
            name: "swap-test".into(),
            description: None,
            revision: None,
            width: 10.0,
            height: 10.0,
            layers: 2,
            stackup: Some(vec!["F.Cu".into(), "B.Cu".into()]),
            net_classes: vec![],
            stackup_vias: vec![designgraph::model::board::ViaPadstackSpec {
                from: "F.Cu".into(),
                to: "B.Cu".into(),
                pad_diameter: 0.45,
                drill: 0.25,
                clearance: 0.1,
                name: None,
            }],
        },
        components: vec![Component {
            ref_: "U1".into(),
            value: "SYN_IC".into(),
            footprint: "Package_BGA:csBGA-2".into(),
            mpn: None,
            model: None,
            subcircuit: None,
            pins,
            swappable_pad_groups: vec![vec!["D1".into(), "D2".into()]],
        }],
        nets: vec![],
        constraints: None,
        placement: None,
        routing: None,
        violations: vec![],
        routing_constraints: None,
    }
}

fn make_world_with_one_blocked_pad() -> SpatialWorld {
    // Strategy: D1 lives on layer "In3.Cu" which no padstack covers,
    // so generate_candidates_for_pad returns an empty Vec and the solver
    // assigns Deferred to D1. D2 lives on F.Cu where the F.Cu→B.Cu
    // padstack matches, so D2 gets a Dogbone candidate. Only D1 emits
    // PinSwap feedback because only it is Deferred.
    let mut world = SpatialWorld::new();
    world.insert(
        WorldObject::Component {
            ref_des: RefDes::from_str("U1"),
            footprint_id: "Package_BGA:csBGA-2".into(),
            pos: (5.0, 5.0),
            rotation_rad: 0.0,
            layer: "F.Cu".into(),
            courtyard: vec![],
            pads: vec![],
        },
        Owner::Stage(Stage::Place),
        Stage::Place,
        CommitState::Committed,
    );
    for (name, net, offset, layer) in [
        ("D1", Some(NetId::from_str("/HDMID0P")), (-0.25, 0.0), "In3.Cu"),
        ("D2", Some(NetId::from_str("/HDMID0N")), (0.25, 0.0), "F.Cu"),
    ] {
        world.insert(
            WorldObject::Pad {
                component: RefDes::from_str("U1"),
                name: name.to_string(),
                net,
                layer_set: vec![layer.to_string()],
                shape: PadShape::Round { d: 0.25 },
                plane_drop_layer: None,
                offset,
            },
            Owner::Stage(Stage::Place),
            Stage::Place,
            CommitState::Committed,
        );
    }
    // Force dense-package detection on the tiny 2-pad cluster.
    world.detect_dense_packages(2, 5.0);
    let _ = KeepoutSource::UserConstraint; // silence unused import in this fixture
    world
}

#[test]
fn phase2_escape_emits_pinswap_when_swappable_pad_is_deferred() {
    let dg = make_dg_with_swappable_pads();
    let mut world = make_world_with_one_blocked_pad();
    let mut stage = Phase2EscapeStage::new(dg);
    let outcome = stage.run(&mut world);
    let feedback = match outcome {
        StageOutcome::NeedsRework(fb) => fb,
        other => panic!("expected NeedsRework, got {:?}", other),
    };
    // Should contain at least one PinSwap targeting (U1, D1, D2).
    let pin_swap = feedback.iter().find_map(|fb| match fb {
        Feedback::PinSwap {
            component,
            pad_a,
            pad_b,
            ..
        } => Some((component.clone(), pad_a.clone(), pad_b.clone())),
        _ => None,
    });
    assert!(
        pin_swap.is_some(),
        "expected at least one PinSwap; got {:?}",
        feedback
    );
    let (component, pad_a, pad_b) = pin_swap.unwrap();
    assert_eq!(component, RefDes::from_str("U1"));
    let mut pads = vec![pad_a, pad_b];
    pads.sort();
    assert_eq!(pads, vec!["D1".to_string(), "D2".to_string()]);
}
