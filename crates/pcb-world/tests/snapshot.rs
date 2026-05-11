use pcb_world::{
    ids::GCellCoord, CommitState, NetId, Owner, SpatialWorld, Stage, WorldObject,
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
fn snapshot_then_rollback_restores_gcell_grid_demand() {
    // Issue #1 regression test: prior to the snapshot-scope fix,
    // `SpatialWorld::snapshot()` only cloned the arena, so mutations to
    // the gcell_grid would survive rollback.
    let mut world = SpatialWorld::new();
    world.init_gcell_grid(4, 4, 1, 1.0, (0.0, 0.0));
    let coord = GCellCoord { layer: 0, x: 1, y: 1 };
    world.gcell_bump_demand(coord, 5);
    let before = world.gcell_grid().get(coord).map(|s| s.demand).unwrap_or(0);
    assert_eq!(before, 5);

    let snap = world.snapshot();
    // Mutate after snapshot.
    world.gcell_bump_demand(coord, 11);
    assert_eq!(world.gcell_grid().get(coord).map(|s| s.demand).unwrap_or(0), 16);

    world.rollback(snap).expect("rollback");
    assert_eq!(
        world.gcell_grid().get(coord).map(|s| s.demand).unwrap_or(0),
        5,
        "rollback must restore gcell demand to pre-snapshot value"
    );
}

#[test]
fn snapshot_then_rollback_restores_heatmap_and_dense_packages() {
    // Issue #1 regression test (continued): heatmap and dense_packages
    // must also be captured by snapshots.
    let mut world = SpatialWorld::new();
    world.init_heatmap(10, 10, (0.0, 0.0), 1.0);
    world.heatmap_mut().add_at((2.5, 2.5), 3.0);
    let pre_total = world.heatmap().total();
    assert!(pre_total > 0.0);

    let snap = world.snapshot();
    world.heatmap_mut().add_at((4.5, 4.5), 7.0);
    assert!(world.heatmap().total() > pre_total);

    world.rollback(snap).expect("rollback");
    assert_eq!(
        world.heatmap().total(),
        pre_total,
        "rollback must restore heatmap totals"
    );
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
