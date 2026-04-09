use pcb_router::geometry::{CostModel, Stackup};
use pcb_router::obstacles::{LayeredObstacles, Obstacle, LAYER_F_CU};
use pcb_router::router::{offset_twin, route_one_net_3d, Route3D, Segment3D};

fn rect(x_min: f64, y_min: f64, x_max: f64, y_max: f64, net: &str, layer: u8) -> Obstacle {
    Obstacle { x_min, y_min, x_max, y_max, net: net.to_string(), layer }
}

#[test]
fn route_one_net_3d_basic_two_pin() {
    let obstacles = LayeredObstacles::new(vec![
        rect(0.0, 0.0, 1.0, 1.0, "MY", LAYER_F_CU),
        rect(9.0, 0.0, 10.0, 1.0, "MY", LAYER_F_CU),
    ]);
    let stackup = Stackup::default_4layer();
    let cm = CostModel::default_4layer();
    let result = route_one_net_3d(
        "MY",
        (0.5, 0.5, LAYER_F_CU),
        (9.5, 0.5, LAYER_F_CU),
        &obstacles, &stackup, &cm, 0.20, 0.05,
    );
    let (route, vias) = result.expect("route should succeed");
    assert_eq!(route.net_name, "MY");
    assert!(!route.segments.is_empty());
    assert_eq!(vias.len(), 0, "self-net obstacles ignored, no via needed");
}

#[test]
fn route_one_net_3d_uses_via_for_blocked_layer() {
    let obstacles = LayeredObstacles::new(vec![
        // Wall on F.Cu blocks direct path
        rect(4.0, -1000.0, 6.0, 1000.0, "WALL", LAYER_F_CU),
    ]);
    let stackup = Stackup::default_4layer();
    let cm = CostModel::default_4layer();
    let result = route_one_net_3d(
        "MY",
        (0.0, 0.0, LAYER_F_CU),
        (10.0, 0.0, LAYER_F_CU),
        &obstacles, &stackup, &cm, 0.20, 0.05,
    );
    let (route, vias) = result.expect("route should succeed");
    assert_eq!(route.net_name, "MY");
    assert!(!route.segments.is_empty());
    assert!(vias.len() >= 2, "must dip down and back up: at least 2 vias");
}

#[test]
fn offset_twin_parallel_to_p_in_open_area() {
    let obstacles = LayeredObstacles::new(vec![]);
    let p = Route3D {
        net_name: "P".to_string(),
        segments: vec![Segment3D { a: (0.0, 0.0), b: (10.0, 0.0), layer: LAYER_F_CU }],
        width: 0.20,
    };
    // N pads are at y=+0.25, matching the +90° CCW offset direction.
    let n = offset_twin(&p, 0.25, &obstacles, "N", (0.0, 0.25), (10.0, 0.25))
        .expect("twin should fit");
    assert_eq!(n.net_name, "N");
    assert_eq!(n.segments.len(), 1);
    let seg = &n.segments[0];
    // Offset perpendicular +90° CCW: P along +X → N shifts +Y by 0.25
    assert!((seg.a.1 - 0.25).abs() < 1e-9, "expected y=0.25, got {}", seg.a.1);
    assert!((seg.b.1 - 0.25).abs() < 1e-9, "expected y=0.25, got {}", seg.b.1);
    assert!((seg.a.0 - 0.0).abs() < 1e-9);
    assert!((seg.b.0 - 10.0).abs() < 1e-9);
    assert_eq!(seg.layer, LAYER_F_CU);
}

#[test]
fn offset_twin_blocked_by_obstacle() {
    // Block BOTH perpendicular directions (above and below P) so neither
    // candidate direction can be used.
    let obstacles = LayeredObstacles::new(vec![
        Obstacle {
            x_min: 4.0, y_min: 0.20, x_max: 6.0, y_max: 0.30,
            net: "X".to_string(), layer: LAYER_F_CU,
        },
        Obstacle {
            x_min: 4.0, y_min: -0.30, x_max: 6.0, y_max: -0.20,
            net: "X".to_string(), layer: LAYER_F_CU,
        },
    ]);
    let p = Route3D {
        net_name: "P".to_string(),
        segments: vec![Segment3D { a: (0.0, 0.0), b: (10.0, 0.0), layer: LAYER_F_CU }],
        width: 0.20,
    };
    assert!(offset_twin(&p, 0.25, &obstacles, "N", (0.0, 0.25), (10.0, 0.25)).is_none());
}

#[test]
fn offset_twin_picks_correct_direction() {
    // Open board, no obstacles. N's pads are on the -Y side of P. The
    // bidirectional twin should pick the -90° direction so the offset
    // polyline lands near N's pads, not the wrong side.
    let obstacles = LayeredObstacles::new(vec![]);
    let p = Route3D {
        net_name: "P".to_string(),
        segments: vec![Segment3D { a: (0.0, 0.0), b: (10.0, 0.0), layer: LAYER_F_CU }],
        width: 0.20,
    };
    let n = offset_twin(&p, 0.25, &obstacles, "N", (0.0, -0.25), (10.0, -0.25))
        .expect("twin should fit");
    assert_eq!(n.segments.len(), 1);
    let seg = &n.segments[0];
    assert!(
        (seg.a.1 - (-0.25)).abs() < 1e-9,
        "expected N offset below P (y=-0.25), got y={}",
        seg.a.1
    );
    assert!(
        (seg.b.1 - (-0.25)).abs() < 1e-9,
        "expected N offset below P (y=-0.25), got y={}",
        seg.b.1
    );
}
