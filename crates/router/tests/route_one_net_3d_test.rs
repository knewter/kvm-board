mod common;
use pcb_router::obstacles::{LayeredObstacles, Obstacle};
use pcb_router::router::{offset_twin, route_one_net_3d, Route3D, Segment3D};

// Layer indices for the synthetic 4-layer stackup (F.Cu=0, In1.Cu=1, In2.Cu=2, B.Cu=3)
const F_CU: u8 = 0;

fn rect(x_min: f64, y_min: f64, x_max: f64, y_max: f64, net: &str, layer: u8) -> Obstacle {
    Obstacle {
        x_min,
        y_min,
        x_max,
        y_max,
        net: net.to_string(),
        layer,
    }
}

#[test]
fn route_one_net_3d_basic_two_pin() {
    let obstacles = LayeredObstacles::new(vec![
        rect(0.0, 0.0, 1.0, 1.0, "MY", F_CU),
        rect(9.0, 0.0, 10.0, 1.0, "MY", F_CU),
    ]);
    let stackup = common::synthetic_4layer_stackup();
    let cm = common::synthetic_4layer_cost_model();
    let result = route_one_net_3d(
        "MY",
        (0.5, 0.5, F_CU),
        (9.5, 0.5, F_CU),
        &obstacles,
        &stackup,
        &cm,
        0.20,
        0.05,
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
        rect(4.0, -1000.0, 6.0, 1000.0, "WALL", F_CU),
    ]);
    let stackup = common::synthetic_4layer_stackup();
    let cm = common::synthetic_4layer_cost_model();
    let result = route_one_net_3d(
        "MY",
        (0.0, 0.0, F_CU),
        (10.0, 0.0, F_CU),
        &obstacles,
        &stackup,
        &cm,
        0.20,
        0.05,
    );
    let (route, vias) = result.expect("route should succeed");
    assert_eq!(route.net_name, "MY");
    assert!(!route.segments.is_empty());
    assert!(
        vias.len() >= 2,
        "must dip down and back up: at least 2 vias"
    );
}

#[test]
fn offset_twin_parallel_to_p_in_open_area() {
    let obstacles = LayeredObstacles::new(vec![]);
    let stackup = common::synthetic_4layer_stackup();
    let p = Route3D {
        net_name: "P".to_string(),
        segments: vec![Segment3D {
            a: (0.0, 0.0),
            b: (10.0, 0.0),
            layer: F_CU,
        }],
        width: 0.20,
    };
    // N pads are at y=+0.25, matching the +90° CCW offset direction.
    let (n, _twin_vias) = offset_twin(
        &p,
        &[],
        0.25,
        &obstacles,
        &stackup,
        "N",
        (0.0, 0.25),
        (10.0, 0.25),
    )
    .expect("twin should fit");
    assert_eq!(n.net_name, "N");
    assert_eq!(n.segments.len(), 1);
    let seg = &n.segments[0];
    // Offset perpendicular +90° CCW: P along +X → N shifts +Y. The actual
    // offset is max(gap, obstacle-safe-separation): for trace_w=0.20 with
    // clearance 0.05 on each side, safe = 0.15 + 0.15 + 0.01 = 0.31, which
    // wins over the requested 0.25. The configured gap is a soft target.
    assert!(
        seg.a.1 >= 0.25 && seg.a.1 < 0.5,
        "expected twin offset on +Y side (>=gap, <0.5mm), got {}",
        seg.a.1
    );
    assert!(
        (seg.b.1 - seg.a.1).abs() < 1e-9,
        "expected parallel offset, got a.y={} b.y={}",
        seg.a.1,
        seg.b.1
    );
    assert!((seg.a.0 - 0.0).abs() < 1e-9);
    assert!((seg.b.0 - 10.0).abs() < 1e-9);
    assert_eq!(seg.layer, F_CU);
}

#[test]
fn offset_twin_blocked_by_obstacle() {
    // Block BOTH perpendicular directions (above and below P) so neither
    // candidate direction can be used. Span up to 0.5mm out so the safe_offset
    // (>= obstacle_safe_separation, currently ~0.31 for trace_w=0.20) still
    // lands inside the blocking rectangle.
    let obstacles = LayeredObstacles::new(vec![
        Obstacle {
            x_min: 4.0,
            y_min: 0.20,
            x_max: 6.0,
            y_max: 0.50,
            net: "X".to_string(),
            layer: F_CU,
        },
        Obstacle {
            x_min: 4.0,
            y_min: -0.50,
            x_max: 6.0,
            y_max: -0.20,
            net: "X".to_string(),
            layer: F_CU,
        },
    ]);
    let stackup = common::synthetic_4layer_stackup();
    let p = Route3D {
        net_name: "P".to_string(),
        segments: vec![Segment3D {
            a: (0.0, 0.0),
            b: (10.0, 0.0),
            layer: F_CU,
        }],
        width: 0.20,
    };
    assert!(offset_twin(
        &p,
        &[],
        0.25,
        &obstacles,
        &stackup,
        "N",
        (0.0, 0.25),
        (10.0, 0.25)
    )
    .is_none());
}

#[test]
fn offset_twin_picks_correct_direction() {
    // Open board, no obstacles. N's pads are on the -Y side of P. The
    // bidirectional twin should pick the -90° direction so the offset
    // polyline lands near N's pads, not the wrong side.
    let obstacles = LayeredObstacles::new(vec![]);
    let stackup = common::synthetic_4layer_stackup();
    let p = Route3D {
        net_name: "P".to_string(),
        segments: vec![Segment3D {
            a: (0.0, 0.0),
            b: (10.0, 0.0),
            layer: F_CU,
        }],
        width: 0.20,
    };
    let (n, _twin_vias) = offset_twin(
        &p,
        &[],
        0.25,
        &obstacles,
        &stackup,
        "N",
        (0.0, -0.25),
        (10.0, -0.25),
    )
    .expect("twin should fit");
    assert_eq!(n.segments.len(), 1);
    let seg = &n.segments[0];
    // safe_offset clamps the actual offset above the requested gap; verify
    // the twin landed on the -Y side, not exact magnitude.
    assert!(
        seg.a.1 <= -0.25 && seg.a.1 > -0.5,
        "expected N offset on -Y side (<=-gap, >-0.5mm), got y={}",
        seg.a.1
    );
    assert!(
        (seg.b.1 - seg.a.1).abs() < 1e-9,
        "expected parallel offset, got a.y={} b.y={}",
        seg.a.1,
        seg.b.1
    );
}

#[test]
fn bga_fanout_pass_emits_escape_for_bga_pad() {
    use pcb_router::obstacles::LayeredObstacles;
    use pcb_router::router::bga_fanout_pass;
    use std::collections::{HashMap, HashSet};

    let mut pad_positions: HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>> = HashMap::new();
    pad_positions.insert(
        "SIG1".into(),
        vec![
            (10.0, 10.0, 0.15, 0.15, F_CU, 0, 0.0),
            (50.0, 10.0, 0.50, 0.50, F_CU, 0, 0.0),
        ],
    );
    let mut bga_pad_nets = HashSet::new();
    bga_pad_nets.insert("SIG1".to_string());
    let mut obstacles = LayeredObstacles::new(vec![]);
    let stackup = common::synthetic_4layer_stackup();
    let plane_map: HashMap<String, String> = HashMap::new();

    let result = bga_fanout_pass(
        &pad_positions,
        &bga_pad_nets,
        &mut obstacles,
        &stackup,
        &plane_map,
        &[],
        0.10,
        0.09,
    );
    assert_eq!(result.escapes.len(), 1);
    let escape = &result.escapes[0];
    // F3: with no blocking neighbors, POFV is chosen first (zero-length stub).
    let dx = escape.escape_position.0 - escape.pad_position.0;
    let dy = escape.escape_position.1 - escape.pad_position.1;
    let dist = (dx * dx + dy * dy).sqrt();
    assert!(
        dist < 1e-6,
        "expected POFV (zero-length stub), got dist={dist}"
    );
}

#[test]
fn bga_fanout_pass_skips_plane_nets() {
    use pcb_router::obstacles::LayeredObstacles;
    use pcb_router::router::bga_fanout_pass;
    use std::collections::{HashMap, HashSet};

    let mut pad_positions: HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>> = HashMap::new();
    pad_positions.insert("GND".into(), vec![(10.0, 10.0, 0.15, 0.15, F_CU, 0, 0.0)]);
    let mut bga_pad_nets = HashSet::new();
    bga_pad_nets.insert("GND".to_string());
    let mut obstacles = LayeredObstacles::new(vec![]);
    let stackup = common::synthetic_4layer_stackup();
    let mut plane_map = HashMap::new();
    plane_map.insert("GND".to_string(), "In2.Cu".to_string());

    let result = bga_fanout_pass(
        &pad_positions,
        &bga_pad_nets,
        &mut obstacles,
        &stackup,
        &plane_map,
        &[],
        0.10,
        0.09,
    );
    assert_eq!(result.escapes.len(), 0);
}

#[test]
fn bga_fanout_pass_pofv_at_interior_ball() {
    use pcb_router::obstacles::{LayeredObstacles, Obstacle};
    use pcb_router::router::bga_fanout_pass;
    use std::collections::{HashMap, HashSet};

    // Simulate interior BGA ball: neighbors in all 4 cardinal directions at 0.5mm pitch.
    // Lateral escape at 0.4mm is blocked by the neighbor keepouts.
    let mut obstacles_vec = Vec::new();
    for (nx, ny) in [(10.5, 10.0), (9.5, 10.0), (10.0, 10.5), (10.0, 9.5)] {
        obstacles_vec.push(Obstacle {
            x_min: nx - 0.24,
            y_min: ny - 0.24,
            x_max: nx + 0.24,
            y_max: ny + 0.24,
            net: "NEIGHBOR".to_string(),
            layer: F_CU,
        });
    }
    let mut obstacles = LayeredObstacles::new(obstacles_vec);

    let mut pad_positions: HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>> = HashMap::new();
    pad_positions.insert(
        "INTERIOR_SIG".into(),
        vec![
            (10.0, 10.0, 0.15, 0.15, F_CU, 0, 0.0), // interior BGA ball
            (20.0, 10.0, 0.50, 0.50, F_CU, 0, 0.0), // destination
        ],
    );
    let mut bga_pad_nets = HashSet::new();
    bga_pad_nets.insert("INTERIOR_SIG".to_string());
    let stackup = common::synthetic_4layer_stackup();
    let plane_map: HashMap<String, String> = HashMap::new();

    let result = bga_fanout_pass(
        &pad_positions,
        &bga_pad_nets,
        &mut obstacles,
        &stackup,
        &plane_map,
        &[],
        0.10,
        0.09,
    );

    assert_eq!(
        result.escapes.len(),
        1,
        "interior BGA should still get an escape (via POFV)"
    );
    let escape = &result.escapes[0];
    // POFV: escape position == pad position (zero lateral offset).
    assert!(
        (escape.escape_position.0 - escape.pad_position.0).abs() < 1e-9,
        "POFV escape x should match pad x"
    );
    assert!(
        (escape.escape_position.1 - escape.pad_position.1).abs() < 1e-9,
        "POFV escape y should match pad y"
    );
}

/// Reproduces the observed bug where HDMICN routes from its BGA pad
/// directly through a GND BGA pad position. GND pad obstacles are
/// registered as `__pad_obstacle__GND` and should block foreign nets
/// from crossing them.
#[test]
fn route_does_not_cross_foreign_power_pad() {
    // HDMICN source at C2 (38.545, 47.311), target at HDMI connector.
    // GND pad at A2 (38.545, 46.311) two rows north — foreign-net pad
    // that must block any HDMICN route passing through (38.545, 46.311).
    let inflate = 0.15; // trace_hw(0.05) + clearance(0.10)
    let gnd_x = 38.5448;
    let gnd_y = 46.3113;
    let gnd_hw = 0.175;
    let obstacles = LayeredObstacles::new(vec![
        // GND pad obstacle on F.Cu (how the pipeline registers plane-backed pads)
        Obstacle {
            x_min: gnd_x - gnd_hw - inflate,
            y_min: gnd_y - gnd_hw - inflate,
            x_max: gnd_x + gnd_hw + inflate,
            y_max: gnd_y + gnd_hw + inflate,
            net: "__pad_obstacle__GND".to_string(),
            layer: F_CU,
        },
    ]);
    let stackup = common::synthetic_4layer_stackup();
    let cm = common::synthetic_4layer_cost_model();
    let result = route_one_net_3d(
        "HDMICN",
        (38.5448, 47.3113, F_CU),
        (24.75, 10.795, F_CU),
        &obstacles,
        &stackup,
        &cm,
        0.10,
        0.05,
    );
    let (route, _vias) = match result {
        Some(r) => r,
        None => return, // no path is an acceptable outcome
    };

    // Route must not pass through the GND pad center.
    let pad_body_hw = gnd_hw;
    for seg in &route.segments {
        let (ax, ay) = seg.a;
        let (bx, by) = seg.b;
        // Does the segment cross through the GND pad body (not just the
        // inflated clearance ring, but the copper rectangle itself)?
        let pad_obs = Obstacle {
            x_min: gnd_x - pad_body_hw,
            y_min: gnd_y - pad_body_hw,
            x_max: gnd_x + pad_body_hw,
            y_max: gnd_y + pad_body_hw,
            net: "__pad_obstacle__GND".to_string(),
            layer: F_CU,
        };
        assert!(
            !pad_obs.blocks_segment(ax, ay, bx, by),
            "HDMICN segment ({:.3},{:.3})→({:.3},{:.3}) on layer {} crosses GND pad at ({:.3},{:.3})",
            ax, ay, bx, by, seg.layer, gnd_x, gnd_y
        );
    }
}
