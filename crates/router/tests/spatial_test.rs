use pcb_router::spatial::{LayerObject, ObjectKind, SpatialOracle};

// F.Cu = layer index 0 in synthetic 4-layer stackup
const F_CU: u8 = 0;

#[test]
fn empty_oracle_finds_nothing() {
    let oracle = SpatialOracle::new();
    let hits = oracle.query_bbox(0, (0.0, 0.0, 10.0, 10.0), None);
    assert_eq!(hits.len(), 0);
}

#[test]
fn track_via_collision_is_symmetric() {
    let mut oracle = SpatialOracle::new();
    // Insert BOTH objects up front so the queries reflect the same state.
    let track_id = oracle.insert(LayerObject {
        id: 0,
        net: "TRACK".into(),
        kind: ObjectKind::Track { half_w: 0.05 },
        layers: vec![0],
        bbox: (5.0, 5.0, 15.0, 5.0),
    });
    let via_id = oracle.insert(LayerObject {
        id: 0,
        net: "VIA".into(),
        kind: ObjectKind::Via { radius: 0.225 },
        layers: vec![0, 1, 2],
        bbox: (9.775, 4.775, 10.225, 5.225),
    });

    // From the via's perspective: query track shape, ignore VIA — must see TRACK.
    let via_hits = oracle.query_circle(0, (10.0, 5.0), 0.3, Some("VIA"));
    assert_eq!(via_hits.len(), 1, "via must see the track");
    assert_eq!(via_hits[0].net, "TRACK");
    assert_eq!(via_hits[0].id, track_id);

    // From the track's perspective: query track shape, ignore TRACK — must see VIA.
    let track_hits = oracle.query_segment(0, (5.0, 5.0), (15.0, 5.0), 0.05, Some("TRACK"));
    assert_eq!(
        track_hits.len(),
        1,
        "track must see the via — collision is symmetric"
    );
    assert_eq!(track_hits[0].net, "VIA");
    assert_eq!(track_hits[0].id, via_id);
}

use pcb_router::obstacles::{LayeredObstacles, Obstacle};

#[test]
fn layered_obstacles_snapshot_into_spatial_oracle() {
    let lo = LayeredObstacles::new(vec![
        Obstacle {
            x_min: 0.0,
            y_min: 0.0,
            x_max: 1.0,
            y_max: 1.0,
            net: "A".into(),
            layer: F_CU,
        },
        Obstacle {
            x_min: 5.0,
            y_min: 5.0,
            x_max: 6.0,
            y_max: 6.0,
            net: "B".into(),
            layer: 1,
        },
    ]);
    let oracle = lo.snapshot_oracle();
    let on_fcu = oracle.query_bbox(F_CU, (-1.0, -1.0, 10.0, 10.0), None);
    let on_in1 = oracle.query_bbox(1, (-1.0, -1.0, 10.0, 10.0), None);
    assert_eq!(on_fcu.len(), 1);
    assert_eq!(on_fcu[0].net, "A");
    assert_eq!(on_in1.len(), 1);
    assert_eq!(on_in1[0].net, "B");
}
