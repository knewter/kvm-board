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
        None::<&mut dyn FnMut(&mut SpatialWorld)>,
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
fn pinswap_keeps_swap_when_post_swap_action_improves_score() {
    // Issue #2 (Option A): when the post-swap action (e.g. Phase 2
    // re-run) lowers the score below prior, keep the swap.
    let mut world = world_with_two_pads();
    world.init_gcell_grid(4, 4, 1, 1.0, (0.0, 0.0));
    let coord = pcb_world::ids::GCellCoord { layer: 0, x: 0, y: 0 };
    // Seed pre-swap demand so prior_score is high; the post-swap
    // action then reduces demand back to 1.
    world.gcell_bump_demand(coord, 100);
    let mut history = PinSwapHistory::default();
    let fb = vec![Feedback::PinSwap {
        component: RefDes::from_str("U1"),
        pad_a: "D1".into(),
        pad_b: "D2".into(),
        reason: "test".into(),
    }];
    let mut action = |w: &mut SpatialWorld| {
        // "Re-run Phase 2" — pretend the swap unblocked the escape so
        // demand drops dramatically.
        w.gcell_bump_demand(coord, -99);
    };
    let prior_score = 100.0;
    let post_score_fn = |w: &SpatialWorld| {
        w.gcell_grid()
            .get(coord)
            .map(|s| s.demand as f64)
            .unwrap_or(0.0)
    };
    let summary = Orchestrator::apply_pinswap_with_revert(
        &mut world,
        &fb,
        &mut history,
        prior_score,
        &post_score_fn,
        Some(&mut action),
    );
    assert_eq!(summary.pin_swaps_applied, 1);
    assert_eq!(summary.pin_swaps_reverted, 0);
    // Demand reflects the post-swap action result, not the pre-swap baseline.
    assert_eq!(world.gcell_grid().get(coord).map(|s| s.demand).unwrap_or(0), 1);
    // Pad nets swapped.
    assert_eq!(pad_net(&world, "D1"), "/B");
    assert_eq!(pad_net(&world, "D2"), "/A");
    assert!(history.already_applied(&RefDes::from_str("U1"), "D1", "D2"));
}

#[test]
fn pinswap_post_swap_action_runs_before_scoring_and_is_reverted() {
    // Issue #2 regression test for Option A: the post-swap action
    // (e.g. re-running Phase 2 to re-measure overflow) must execute on
    // the swapped world *before* `post_score_fn` is consulted, and any
    // side-effects of that action (here: a gcell demand bump) must be
    // rolled back when the swap fails the strict-decrease gate.
    //
    // Without the post_swap_action plumbing — i.e. with the old
    // `apply_pinswap_with_revert(... &post_score_fn)` signature — the
    // gate could only ever see the pad-net rename, which is invisible
    // to a g-cell-overflow score. The test below would be impossible
    // to express, because there'd be no hook to inject the re-measure.
    let mut world = world_with_two_pads();
    // Give the world a tiny gcell grid so we can prove the action
    // side-effects flow through rollback.
    world.init_gcell_grid(4, 4, 1, 1.0, (0.0, 0.0));
    let mut history = PinSwapHistory::default();
    let fb = vec![Feedback::PinSwap {
        component: RefDes::from_str("U1"),
        pad_a: "D1".into(),
        pad_b: "D2".into(),
        reason: "test".into(),
    }];

    // The post_swap_action bumps demand on a g-cell — a stand-in for
    // "Phase 2 re-ran and committed something". The score fn reads the
    // g-cell demand back out and reports it as the score.
    let coord = pcb_world::ids::GCellCoord { layer: 0, x: 0, y: 0 };
    let mut action_invocations = 0u32;
    let mut action = |w: &mut SpatialWorld| {
        action_invocations += 1;
        w.gcell_bump_demand(coord, 100);
    };
    let prior_score = 50.0;
    // post_score reads the demand we just bumped — so post will be 100,
    // which is NOT a strict decrease vs prior 50. Swap should revert.
    let post_score_fn = |w: &SpatialWorld| {
        w.gcell_grid()
            .get(coord)
            .map(|s| s.demand as f64)
            .unwrap_or(0.0)
    };
    let summary = Orchestrator::apply_pinswap_with_revert(
        &mut world,
        &fb,
        &mut history,
        prior_score,
        &post_score_fn,
        Some(&mut action),
    );
    assert_eq!(action_invocations, 1, "post_swap_action must run exactly once");
    assert_eq!(summary.pin_swaps_reverted, 1);
    assert_eq!(summary.pin_swaps_applied, 0);
    // Rollback must have undone the gcell demand bump from the action.
    assert_eq!(
        world.gcell_grid().get(coord).map(|s| s.demand).unwrap_or(0),
        0,
        "rollback must undo post_swap_action side-effects"
    );
    // Pad nets back to original.
    assert_eq!(pad_net(&world, "D1"), "/A");
    assert_eq!(pad_net(&world, "D2"), "/B");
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
        None::<&mut dyn FnMut(&mut SpatialWorld)>,
    );
    assert_eq!(summary.pin_swaps_applied, 1);
    assert_eq!(summary.pin_swaps_reverted, 0);
    assert_eq!(pad_net(&world, "D1"), "/B");
    assert_eq!(pad_net(&world, "D2"), "/A");
    assert!(history.already_applied(&RefDes::from_str("U1"), "D1", "D2"));
}
