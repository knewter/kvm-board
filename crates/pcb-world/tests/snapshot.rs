use pcb_world::{
    CommitState, NetId, Owner, SpatialWorld, Stage, WorldObject,
};

fn make_via(net: &str) -> WorldObject {
    WorldObject::Via {
        net: NetId::from_str(net),
        span: ("F.Cu".to_string(), "B.Cu".to_string()),
        pos: (0.0, 0.0),
        padstack_id: "v".to_string(),
        drilled_pad: None,
    }
}

#[test]
fn snapshot_then_rollback_restores_arena() {
    let mut world = SpatialWorld::new();
    let id_a = world.insert(
        make_via("A"),
        Owner::Stage(Stage::DetailedRoute),
        Stage::DetailedRoute,
        CommitState::Committed,
    );
    let snap = world.snapshot();

    let _ = world.insert(
        make_via("B"),
        Owner::Stage(Stage::DetailedRoute),
        Stage::DetailedRoute,
        CommitState::Provisional,
    );
    assert_eq!(world.len(), 2);

    world.rollback(snap).expect("rollback");
    assert_eq!(world.len(), 1);
    assert!(world.get(id_a).is_some());
}

#[test]
fn rollback_with_invalid_snapshot_id_returns_error() {
    let mut world = SpatialWorld::new();
    let snap = world.snapshot();
    let _ = world.insert(
        make_via("A"),
        Owner::Stage(Stage::DetailedRoute),
        Stage::DetailedRoute,
        CommitState::Committed,
    );
    let later = world.snapshot();

    // Rolling back to `snap` first, then trying again with `later` (now stale) errs.
    world.rollback(snap).unwrap();
    let res = world.rollback(later);
    assert!(res.is_err());
}
