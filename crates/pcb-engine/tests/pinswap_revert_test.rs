//! Phase 4.10.D.5 — orchestrator reverts a PinSwap if the post-swap score
//! doesn't strictly decrease.

use pcb_engine::{Orchestrator, PinSwapHistory};
use pcb_world::{
    CommitState, Feedback, NetId, Owner, PadShape, RefDes, SpatialWorld, Stage, WorldObject,
};

fn world_with_two_pads() -> SpatialWorld {
    let mut w = SpatialWorld::new();
    w.insert(
        WorldObject::Component {
            ref_des: RefDes::from_str("U1"),
            footprint_id: "test".into(),
            pos: (0.0, 0.0),
            rotation_rad: 0.0,
            layer: "F.Cu".into(),
            courtyard: vec![],
            pads: vec![],
        },
        Owner::Stage(Stage::Place),
        Stage::Place,
        CommitState::Committed,
    );
    for (name, net) in [("D1", "/A"), ("D2", "/B")] {
        w.insert(
            WorldObject::Pad {
                component: RefDes::from_str("U1"),
                name: name.to_string(),
                net: Some(NetId::from_str(net)),
                layer_set: vec!["F.Cu".into()],
                shape: PadShape::Round { d: 0.25 },
                plane_drop_layer: None,
                offset: (0.0, 0.0),
            },
            Owner::Stage(Stage::Place),
            Stage::Place,
            CommitState::Committed,
        );
    }
    w
}

fn pad_net(world: &SpatialWorld, pad: &str) -> String {
    world
        .iter()
        .find_map(|(_, e)| match &e.object {
            WorldObject::Pad { name, net, .. } if name == pad => Some(
                net.as_ref()
                    .map(|n| n.as_str().to_string())
                    .unwrap_or_default(),
            ),
            _ => None,
        })
        .unwrap_or_default()
}

#[test]
fn pinswap_reverts_when_score_does_not_strictly_decrease() {
    let mut world = world_with_two_pads();
    let mut history = PinSwapHistory::default();
    let fb = vec![Feedback::PinSwap {
        component: RefDes::from_str("U1"),
        pad_a: "D1".into(),
        pad_b: "D2".into(),
        reason: "test".into(),
    }];

    let prior_score = 100.0;
    // post_score == prior_score → no strict decrease → revert.
    let post_score_fn = |_w: &SpatialWorld| 100.0;
    let summary = Orchestrator::apply_pinswap_with_revert(
        &mut world,
        &fb,
        &mut history,
        prior_score,
        &post_score_fn,
    );
    assert_eq!(summary.pin_swaps_applied, 0);
    assert_eq!(summary.pin_swaps_reverted, 1);
    // Pad nets back to original.
    assert_eq!(pad_net(&world, "D1"), "/A");
    assert_eq!(pad_net(&world, "D2"), "/B");
    // History does NOT record reverted swaps (we want to be able to
    // try them again with a different score landscape).
    assert!(!history.already_applied(&RefDes::from_str("U1"), "D1", "D2"));
}

#[test]
fn pinswap_keeps_swap_when_score_strictly_decreases() {
    let mut world = world_with_two_pads();
    let mut history = PinSwapHistory::default();
    let fb = vec![Feedback::PinSwap {
        component: RefDes::from_str("U1"),
        pad_a: "D1".into(),
        pad_b: "D2".into(),
        reason: "test".into(),
    }];
    let prior_score = 100.0;
    let post_score_fn = |_w: &SpatialWorld| 50.0; // strict decrease
    let summary = Orchestrator::apply_pinswap_with_revert(
        &mut world,
        &fb,
        &mut history,
        prior_score,
        &post_score_fn,
    );
    assert_eq!(summary.pin_swaps_applied, 1);
    assert_eq!(summary.pin_swaps_reverted, 0);
    assert_eq!(pad_net(&world, "D1"), "/B");
    assert_eq!(pad_net(&world, "D2"), "/A");
    assert!(history.already_applied(&RefDes::from_str("U1"), "D1", "D2"));
}
