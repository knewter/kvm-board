use pcb_router::net_route::{NetRoute, RouteBranch, RouteSegment, RouteVia};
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
        segments: vec![RouteSegment {
            a: (0.0, 0.0),
            b: (10.0, 0.0),
            layer: 0,
            half_w: 0.05,
        }],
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
    nr.add_fanout_artifact(RouteVia {
        x: 38.5,
        y: 47.3,
        top_layer: 0,
        bot_layer: 1,
        radius: 0.125,
    });
    let ids = nr.commit(&mut oracle);
    assert_eq!(
        oracle.query_bbox(0, (38.0, 47.0, 39.0, 47.5), None).len(),
        1,
        "fanout via committed"
    );
    nr.rollback(&mut oracle, &ids);
    assert_eq!(
        oracle.query_bbox(0, (38.0, 47.0, 39.0, 47.5), None).len(),
        0,
        "fanout via gone after rollback"
    );
}

use pcb_router::geometry::Point;
use pcb_router::router::rectilinear_mst_edges;

#[test]
fn mst_chain_independence_across_branches() {
    // Star topology: one BGA pin + 3 cap pads in a tight cluster.
    // MST should produce 3 edges.
    let pins = vec![
        Point::new(40.0, 48.0), // BGA
        Point::new(10.0, 50.0),
        Point::new(10.0, 51.0),
        Point::new(10.0, 52.0),
    ];
    let edges = rectilinear_mst_edges(&pins);
    assert_eq!(edges.len(), 3, "3-pin tree has 3 edges");
    // BGA is far from the cluster, so MST connects it once; the other two
    // edges are between cluster pins. The edge involving pin 0 should be
    // exactly one of the three.
    let pin0_edges: Vec<_> = edges.iter().filter(|(a, b)| *a == 0 || *b == 0).collect();
    assert_eq!(pin0_edges.len(), 1, "pin 0 has exactly one MST edge");
}
