//! Phase 4.10.D.4 — Orchestrator::apply_feedback swaps pad nets in the world.

use pcb_engine::Orchestrator;
use pcb_world::{
    CommitState, Feedback, NetId, Owner, PadShape, RefDes, SpatialWorld, Stage, WorldObject,
};

fn world_with_two_pads(net_a: &str, net_b: &str) -> SpatialWorld {
    let mut world = SpatialWorld::new();
    world.insert(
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
    for (name, net) in [("D1", net_a), ("D2", net_b)] {
        world.insert(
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
    world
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
fn apply_feedback_pinswap_exchanges_pad_nets() {
    let mut world = world_with_two_pads("/HDMID0P", "/HDMID0N");
    assert_eq!(pad_net(&world, "D1"), "/HDMID0P");
    assert_eq!(pad_net(&world, "D2"), "/HDMID0N");

    let fb = vec![Feedback::PinSwap {
        component: RefDes::from_str("U1"),
        pad_a: "D1".to_string(),
        pad_b: "D2".to_string(),
        reason: "test".to_string(),
    }];
    let summary = Orchestrator::apply_feedback(&mut world, &fb);
    assert_eq!(summary.pin_swaps_applied, 1);

    // Nets exchanged.
    assert_eq!(pad_net(&world, "D1"), "/HDMID0N");
    assert_eq!(pad_net(&world, "D2"), "/HDMID0P");
}

#[test]
fn apply_feedback_pinswap_is_idempotent_under_history() {
    // Apply the same swap twice — second time should NOT swap (would
    // be a no-op A↔B↔A loop). Behavior is "applied if not already
    // recorded in history"; the history-aware variant is exercised
    // via apply_feedback_with_history.
    let mut world = world_with_two_pads("/HDMID0P", "/HDMID0N");
    let fb = vec![Feedback::PinSwap {
        component: RefDes::from_str("U1"),
        pad_a: "D1".to_string(),
        pad_b: "D2".to_string(),
        reason: "test".to_string(),
    }];
    let mut hist = pcb_engine::orchestrator::PinSwapHistory::default();
    let s1 = Orchestrator::apply_feedback_with_history(&mut world, &fb, &mut hist);
    let s2 = Orchestrator::apply_feedback_with_history(&mut world, &fb, &mut hist);
    assert_eq!(s1.pin_swaps_applied, 1);
    // Second pass: same swap is rejected by history.
    assert_eq!(s2.pin_swaps_applied, 0);
    assert_eq!(s2.pin_swaps_skipped_due_to_history, 1);
    // Nets stay as they were after first swap (not double-flipped).
    assert_eq!(pad_net(&world, "D1"), "/HDMID0N");
    assert_eq!(pad_net(&world, "D2"), "/HDMID0P");
}
