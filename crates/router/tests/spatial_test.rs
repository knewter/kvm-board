use pcb_router::spatial::{SpatialOracle, LayerObject, ObjectKind};

#[test]
fn empty_oracle_finds_nothing() {
    let oracle = SpatialOracle::new();
    let hits = oracle.query_bbox(0, (0.0, 0.0, 10.0, 10.0), None);
    assert_eq!(hits.len(), 0);
}

#[test]
fn track_via_collision_is_symmetric() {
    let mut oracle = SpatialOracle::new();
    // Insert a track on layer 0
    oracle.insert(LayerObject {
        id: 1, net: "TRACK".into(),
        kind: ObjectKind::Track { half_w: 0.05 },
        layers: vec![0],
        bbox: (5.0, 5.0, 15.0, 5.0),
    });
    // Query: does a hypothetical via at (10, 5) on layer 0 collide?
    let via_hits = oracle.query_circle(0, (10.0, 5.0), 0.3, Some("VIA"));
    assert_eq!(via_hits.len(), 1, "via must see the track");
    assert_eq!(via_hits[0].net, "TRACK");

    // Now insert the via and query the inverse
    oracle.insert(LayerObject {
        id: 2, net: "VIA".into(),
        kind: ObjectKind::Via { radius: 0.225 },
        layers: vec![0, 1, 2],
        bbox: (9.775, 4.775, 10.225, 5.225),
    });
    let track_hits = oracle.query_segment(0, (5.0, 5.0), (15.0, 5.0), 0.05, Some("TRACK"));
    assert_eq!(track_hits.len(), 1, "track must see the via — collision is symmetric");
    assert_eq!(track_hits[0].net, "VIA");
}
