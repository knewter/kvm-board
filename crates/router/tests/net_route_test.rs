use pcb_router::net_route::{NetRoute, RouteSegment, RouteVia, RouteBranch};
use pcb_router::spatial::SpatialOracle;

#[test]
fn empty_net_route_commits_nothing() {
    let mut oracle = SpatialOracle::new();
    let nr = NetRoute::new("TEST");
    let ids = nr.commit(&mut oracle);
    assert_eq!(ids.len(), 0);
}

#[test]
fn commit_then_rollback_leaves_oracle_empty() {
    let mut oracle = SpatialOracle::new();
    let mut nr = NetRoute::new("TEST");
    nr.add_branch(RouteBranch {
        segments: vec![RouteSegment { a: (0.0, 0.0), b: (10.0, 0.0), layer: 0, half_w: 0.05 }],
        vias: vec![],
    });
    let ids = nr.commit(&mut oracle);
    assert_eq!(ids.len(), 1);

    // Verify oracle saw the commit
    assert_eq!(oracle.query_bbox(0, (-1.0, -1.0, 11.0, 1.0), None).len(), 1);

    // Rollback
    nr.rollback(&mut oracle, &ids);
    assert_eq!(oracle.query_bbox(0, (-1.0, -1.0, 11.0, 1.0), None).len(), 0);
}

#[test]
fn fanout_artifact_rolled_back_with_net() {
    // The bug we're fixing: BGA fanout pre-pass commits a microvia,
    // main routing fails, microvia stays as orphan. NetRoute fixes this:
    // the pre-pass artifact is part of the same NetRoute and rolls back
    // when the net's routing fails.
    let mut oracle = SpatialOracle::new();
    let mut nr = NetRoute::new("AVDD33_FILT");
    nr.add_fanout_artifact(RouteVia { x: 38.5, y: 47.3, top_layer: 0, bot_layer: 1, radius: 0.125 });
    let ids = nr.commit(&mut oracle);
    assert_eq!(oracle.query_bbox(0, (38.0, 47.0, 39.0, 47.5), None).len(), 1,
               "fanout via committed");
    nr.rollback(&mut oracle, &ids);
    assert_eq!(oracle.query_bbox(0, (38.0, 47.0, 39.0, 47.5), None).len(), 0,
               "fanout via gone after rollback");
}
