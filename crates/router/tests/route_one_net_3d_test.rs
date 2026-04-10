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
        &obstacles, &stackup, &cm, 0.20, 0.05, None,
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
        &obstacles, &stackup, &cm, 0.20, 0.05, None,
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

#[test]
fn bga_fanout_pass_emits_escape_for_bga_pad() {
    use pcb_router::obstacles::{LayeredObstacles, LAYER_F_CU};
    use pcb_router::geometry::Stackup;
    use pcb_router::router::bga_fanout_pass;
    use std::collections::{HashMap, HashSet};

    let mut pad_positions: HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>> = HashMap::new();
    pad_positions.insert("SIG1".into(), vec![
        (10.0, 10.0, 0.15, 0.15, LAYER_F_CU, 0, 0.0),
        (50.0, 10.0, 0.50, 0.50, LAYER_F_CU, 0, 0.0),
    ]);
    let mut bga_pad_nets = HashSet::new();
    bga_pad_nets.insert("SIG1".to_string());
    let mut obstacles = LayeredObstacles::new(vec![]);
    let stackup = Stackup::default_4layer();
    let plane_map: HashMap<String, String> = HashMap::new();

    let result = bga_fanout_pass(&pad_positions, &bga_pad_nets, &mut obstacles, &stackup, &plane_map, 0.10, 0.09);
    assert_eq!(result.escapes.len(), 1);
    let escape = &result.escapes[0];
    // F3: with no blocking neighbors, POFV is chosen first (zero-length stub).
    let dx = escape.escape_position.0 - escape.pad_position.0;
    let dy = escape.escape_position.1 - escape.pad_position.1;
    let dist = (dx*dx + dy*dy).sqrt();
    assert!(dist < 1e-6, "expected POFV (zero-length stub), got dist={dist}");
}

#[test]
fn bga_fanout_pass_skips_plane_nets() {
    use pcb_router::obstacles::{LayeredObstacles, LAYER_F_CU};
    use pcb_router::geometry::Stackup;
    use pcb_router::router::bga_fanout_pass;
    use std::collections::{HashMap, HashSet};

    let mut pad_positions: HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>> = HashMap::new();
    pad_positions.insert("GND".into(), vec![(10.0, 10.0, 0.15, 0.15, LAYER_F_CU, 0, 0.0)]);
    let mut bga_pad_nets = HashSet::new();
    bga_pad_nets.insert("GND".to_string());
    let mut obstacles = LayeredObstacles::new(vec![]);
    let stackup = Stackup::default_4layer();
    let mut plane_map = HashMap::new();
    plane_map.insert("GND".to_string(), "In2.Cu".to_string());

    let result = bga_fanout_pass(&pad_positions, &bga_pad_nets, &mut obstacles, &stackup, &plane_map, 0.10, 0.09);
    assert_eq!(result.escapes.len(), 0);
}

#[test]
fn bga_fanout_pass_pofv_at_interior_ball() {
    use pcb_router::obstacles::{LayeredObstacles, Obstacle, LAYER_F_CU};
    use pcb_router::geometry::Stackup;
    use pcb_router::router::bga_fanout_pass;
    use std::collections::{HashMap, HashSet};

    // Simulate interior BGA ball: neighbors in all 4 cardinal directions at 0.5mm pitch.
    // Lateral escape at 0.4mm is blocked by the neighbor keepouts.
    let mut obstacles_vec = Vec::new();
    for (nx, ny) in [(10.5, 10.0), (9.5, 10.0), (10.0, 10.5), (10.0, 9.5)] {
        obstacles_vec.push(Obstacle {
            x_min: nx - 0.24, y_min: ny - 0.24,
            x_max: nx + 0.24, y_max: ny + 0.24,
            net: "NEIGHBOR".to_string(),
            layer: LAYER_F_CU,
        });
    }
    let mut obstacles = LayeredObstacles::new(obstacles_vec);

    let mut pad_positions: HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>> = HashMap::new();
    pad_positions.insert("INTERIOR_SIG".into(), vec![
        (10.0, 10.0, 0.15, 0.15, LAYER_F_CU, 0, 0.0),  // interior BGA ball
        (20.0, 10.0, 0.50, 0.50, LAYER_F_CU, 0, 0.0),  // destination
    ]);
    let mut bga_pad_nets = HashSet::new();
    bga_pad_nets.insert("INTERIOR_SIG".to_string());
    let stackup = Stackup::default_4layer();
    let plane_map: HashMap<String, String> = HashMap::new();

    let result = bga_fanout_pass(&pad_positions, &bga_pad_nets, &mut obstacles, &stackup, &plane_map, 0.10, 0.09);

    assert_eq!(result.escapes.len(), 1, "interior BGA should still get an escape (via POFV)");
    let escape = &result.escapes[0];
    // POFV: escape position == pad position (zero lateral offset).
    assert!((escape.escape_position.0 - escape.pad_position.0).abs() < 1e-9,
        "POFV escape x should match pad x");
    assert!((escape.escape_position.1 - escape.pad_position.1).abs() < 1e-9,
        "POFV escape y should match pad y");
}

#[test]
fn route_one_net_3d_respects_preferred_layer() {
    use pcb_router::obstacles::LAYER_IN1;

    // Both pads are PTH (layer 255), prefer In1.Cu. No obstacles anywhere
    // so that F.Cu is just as valid as In1.Cu — the only reason to land
    // on In1.Cu is the preferred_layer directive.
    let obstacles = LayeredObstacles::new(vec![]);
    let stackup = Stackup::default_4layer();
    let cm = CostModel::default_4layer();

    let result = route_one_net_3d(
        "SIG1",
        (0.0, 0.0, 255),
        (10.0, 0.0, 255),
        &obstacles, &stackup, &cm, 0.10, 0.05,
        Some(LAYER_IN1),
    );

    let (route, _vias) = result.expect("should route on preferred layer");
    // At least one segment should be on LAYER_IN1 (1)
    let on_in1 = route.segments.iter().any(|s| s.layer == LAYER_IN1);
    assert!(
        on_in1,
        "route should use preferred layer In1.Cu: {:?}",
        route.segments.iter().map(|s| s.layer).collect::<Vec<_>>()
    );
}
