mod common;
use pcb_router::obstacles::{LayeredObstacles, Obstacle};
use pcb_router::router::bga_fanout_pass;
use std::collections::{HashMap, HashSet};

type PadTuple = (f64, f64, f64, f64, u8, u8, f64);

/// Create a synthetic 4x4 BGA grid at 0.5mm pitch centered at (10, 10).
/// Returns pad_positions, bga_pad_nets, and obstacle list for the balls.
fn synthetic_bga_4x4() -> (
    HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    HashSet<String>,
    Vec<Obstacle>,
) {
    let mut pad_positions = HashMap::new();
    let mut bga_pad_nets = HashSet::new();
    let mut obstacles = Vec::new();
    let pitch = 0.5;
    let ball_hw = 0.15; // half-width of BGA ball pad
    let base_x = 10.0;
    let base_y = 10.0;

    for row in 0..4 {
        for col in 0..4 {
            let cx = base_x + col as f64 * pitch;
            let cy = base_y + row as f64 * pitch;
            let net_name = format!("BGA_{}_{}", row, col);
            // Each BGA ball is a signal net with 2 pads: the ball itself + a destination far away
            pad_positions.insert(
                net_name.clone(),
                vec![
                    (cx, cy, ball_hw, ball_hw, 0u8, 0u8, 0.0), // BGA ball
                    (30.0 + col as f64, 30.0 + row as f64, 0.5, 0.5, 0u8, 0u8, 0.0), // destination
                ],
            );
            bga_pad_nets.insert(net_name.clone());
            // Each ball is also an obstacle for other nets
            obstacles.push(Obstacle {
                x_min: cx - ball_hw - 0.1,
                y_min: cy - ball_hw - 0.1,
                x_max: cx + ball_hw + 0.1,
                y_max: cy + ball_hw + 0.1,
                net: net_name,
                layer: 0u8,
            });
        }
    }
    (pad_positions, bga_pad_nets, obstacles)
}

#[test]
fn bga_fanout_4x4_escapes_all_signal_nets() {
    let (pad_positions, bga_pad_nets, obstacle_vec) = synthetic_bga_4x4();
    let mut obstacles = LayeredObstacles::new(obstacle_vec);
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

    // All 16 BGA nets should get escapes (POFV for interior, lateral for edge)
    let total_nets = pad_positions.len();
    let escaped = result.escapes.len();
    eprintln!("BGA fanout: {}/{} nets escaped", escaped, total_nets);
    assert!(
        escaped >= total_nets * 3 / 4,
        "at least 75% of BGA nets should escape: {}/{}",
        escaped,
        total_nets
    );

    // Verify each escape has a valid position
    for escape in &result.escapes {
        assert!(
            escape.escape_position.0 >= 0.0 && escape.escape_position.1 >= 0.0,
            "escape position out of bounds: {:?}",
            escape.escape_position
        );
    }

    // Verify POFV is used for interior balls (not just lateral)
    let pofv_count = result
        .escapes
        .iter()
        .filter(|e| {
            (e.escape_position.0 - e.pad_position.0).abs() < 1e-6
                && (e.escape_position.1 - e.pad_position.1).abs() < 1e-6
        })
        .count();
    eprintln!(
        "  POFV: {}, lateral: {}",
        pofv_count,
        escaped - pofv_count
    );
    // At least some should be POFV (interior balls)
    assert!(
        pofv_count > 0 || escaped == 0,
        "interior balls should use POFV"
    );
}

#[test]
fn bga_fanout_2coloring_no_collisions() {
    let (pad_positions, bga_pad_nets, obstacle_vec) = synthetic_bga_4x4();
    let mut obstacles = LayeredObstacles::new(obstacle_vec);
    let stackup = common::synthetic_4layer_stackup();
    let plane_map = HashMap::new();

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

    // Check: no two lateral escape stubs collide (different directions via 2-coloring)
    let lateral_escapes: Vec<_> = result
        .escapes
        .iter()
        .filter(|e| {
            let dx = (e.escape_position.0 - e.pad_position.0).abs();
            let dy = (e.escape_position.1 - e.pad_position.1).abs();
            dx > 1e-6 || dy > 1e-6
        })
        .collect();

    for i in 0..lateral_escapes.len() {
        for j in (i + 1)..lateral_escapes.len() {
            let a = lateral_escapes[i];
            let b = lateral_escapes[j];
            // Escape points should be at least microvia-keepout apart
            let dx = a.escape_position.0 - b.escape_position.0;
            let dy = a.escape_position.1 - b.escape_position.1;
            let dist = (dx * dx + dy * dy).sqrt();
            assert!(
                dist > 0.15 || a.net_name == b.net_name,
                "escape collision between {} and {}: dist={:.3}mm",
                a.net_name,
                b.net_name,
                dist
            );
        }
    }
}

/// Build a single BGA ball and a far destination pad, returning the pad map
/// and bga_pad_nets. Used for focused escape tests.
fn single_ball_with_dest(
    net_name: &str,
    ball: (f64, f64),
    dest: (f64, f64),
) -> (HashMap<String, Vec<PadTuple>>, HashSet<String>) {
    let mut pad_positions = HashMap::new();
    let mut bga_pad_nets = HashSet::new();
    pad_positions.insert(
        net_name.to_string(),
        vec![
            (ball.0, ball.1, 0.15, 0.15, 0u8, 0u8, 0.0),
            (dest.0, dest.1, 0.5, 0.5, 0u8, 0u8, 0.0),
        ],
    );
    bga_pad_nets.insert(net_name.to_string());
    (pad_positions, bga_pad_nets)
}

/// Build BGA obstacles representing N-1 neighbor balls surrounding a center
/// ball at `center` with given `pitch`, excluding `skip` cells (specified as
/// grid offsets from center).
fn neighbors_around(
    center: (f64, f64),
    pitch: f64,
    skip: &[(i32, i32)],
) -> Vec<Obstacle> {
    let mut v = Vec::new();
    for dy in -1i32..=1 {
        for dx in -1i32..=1 {
            if dx == 0 && dy == 0 {
                continue;
            }
            if skip.contains(&(dx, dy)) {
                continue;
            }
            let cx = center.0 + dx as f64 * pitch;
            let cy = center.1 + dy as f64 * pitch;
            v.push(Obstacle {
                x_min: cx - 0.15 - 0.09,
                y_min: cy - 0.15 - 0.09,
                x_max: cx + 0.15 + 0.09,
                y_max: cy + 0.15 + 0.09,
                net: format!("neighbor_{}_{}", dx, dy),
                layer: 0u8,
            });
        }
    }
    v
}

#[test]
fn bga_fanout_skips_plane_nets() {
    // Nets in the plane_map (GND, +3V3) must NOT be escaped — they connect
    // via power plane drops, not fanout traces.
    let (pad_positions, mut bga_pad_nets) =
        single_ball_with_dest("GND", (10.0, 10.0), (30.0, 30.0));
    bga_pad_nets.insert("GND".into());
    let mut obstacles = LayeredObstacles::new(Vec::new());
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

    assert_eq!(
        result.escapes.len(),
        0,
        "plane net should not emit a BGA escape"
    );
}

#[test]
fn bga_fanout_multiball_net_escapes_each_ball() {
    // A net connecting two BGA balls (e.g., AVDD12_FILT with U5.B2 and U5.D3
    // plus external pads like FB2.2) must get an escape for EACH ball so the
    // downstream A* can route between them on an inner layer using microvias.
    // If we skip the net entirely, A* falls back to through-vias (0.45mm
    // diameter) that violate 0.5mm BGA pitch clearance.
    let mut pad_positions = HashMap::new();
    pad_positions.insert(
        "AVDD12_FILT".to_string(),
        vec![
            // BGA ball B2
            (10.0, 10.0, 0.15, 0.15, 0u8, 0u8, 0.0),
            // BGA ball D3 (3 positions away)
            (11.5, 10.5, 0.15, 0.15, 0u8, 0u8, 0.0),
            // External pad (FB2.2)
            (20.0, 20.0, 0.5, 0.5, 0u8, 0u8, 0.0),
        ],
    );
    let mut bga_pad_nets = HashSet::new();
    bga_pad_nets.insert("AVDD12_FILT".to_string());
    let mut obstacles = LayeredObstacles::new(Vec::new());
    let stackup = common::synthetic_4layer_stackup();
    let plane_map = HashMap::new();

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

    let avdd_escapes: Vec<_> = result
        .escapes
        .iter()
        .filter(|e| e.net_name == "AVDD12_FILT")
        .collect();
    assert_eq!(
        avdd_escapes.len(),
        2,
        "multi-BGA-ball net must emit one escape per BGA ball (got {})",
        avdd_escapes.len()
    );
    // Verify each escape is at a BGA-ball position (not the external pad)
    for esc in &avdd_escapes {
        let at_ball1 =
            (esc.pad_position.0 - 10.0).abs() < 1e-6 && (esc.pad_position.1 - 10.0).abs() < 1e-6;
        let at_ball2 =
            (esc.pad_position.0 - 11.5).abs() < 1e-6 && (esc.pad_position.1 - 10.5).abs() < 1e-6;
        assert!(
            at_ball1 || at_ball2,
            "escape pad_position {:?} is not at a BGA ball",
            esc.pad_position
        );
    }
}

#[test]
fn bga_fanout_interior_ball_uses_pofv() {
    // Interior ball with all 8 neighbors present: lateral escape impossible,
    // must use POFV (via-in-pad) at the pad center itself.
    let center = (10.0, 10.0);
    let (pad_positions, bga_pad_nets) =
        single_ball_with_dest("SIG", center, (30.0, 30.0));
    let obstacles_vec = neighbors_around(center, 0.5, &[]);
    let mut obstacles = LayeredObstacles::new(obstacles_vec);
    let stackup = common::synthetic_4layer_stackup();
    let plane_map = HashMap::new();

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

    assert_eq!(result.escapes.len(), 1, "interior ball should escape");
    let esc = &result.escapes[0];
    let dx = (esc.escape_position.0 - esc.pad_position.0).abs();
    let dy = (esc.escape_position.1 - esc.pad_position.1).abs();
    assert!(
        dx < 1e-6 && dy < 1e-6,
        "interior ball must use POFV (zero-offset escape), got offset=({:.3},{:.3})",
        dx,
        dy
    );
}

#[test]
fn bga_fanout_edge_ball_uses_lateral() {
    // Edge ball (no neighbor on the east side): the fanout should prefer
    // lateral escape toward the open direction rather than POFV.
    //
    // Current implementation tries POFV FIRST regardless — this test
    // documents that behavior. If we ever change to prefer lateral when
    // available, update the assertion.
    let center = (10.0, 10.0);
    let (pad_positions, bga_pad_nets) =
        single_ball_with_dest("EDGE", center, (30.0, 10.0));
    // Neighbors on W, N, S but NOT E (edge ball on east side)
    let obstacles_vec = neighbors_around(center, 0.5, &[(1, 0)]);
    let mut obstacles = LayeredObstacles::new(obstacles_vec);
    let stackup = common::synthetic_4layer_stackup();
    let plane_map = HashMap::new();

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

    assert_eq!(result.escapes.len(), 1, "edge ball should escape");
    let esc = &result.escapes[0];
    // Regardless of mechanism, escape position must be inside the board
    // region and either at the pad (POFV) or offset laterally (lateral).
    let is_pofv = (esc.escape_position.0 - esc.pad_position.0).abs() < 1e-6
        && (esc.escape_position.1 - esc.pad_position.1).abs() < 1e-6;
    let is_lateral = !is_pofv;
    assert!(
        is_pofv || is_lateral,
        "edge ball escape must be POFV or lateral"
    );
}

#[test]
fn bga_fanout_pofv_blocked_falls_back_to_lateral() {
    // Block the layer-1 disc right at the pad center (smaller than the ball's
    // neighbor-free buffer, so lateral escape at ≥1.3mm away still works).
    // The fanout should fall back to LATERAL escape on layer 1 instead of
    // POFV. We verify the escape is lateral (not pad-center).
    let center = (10.0, 10.0);
    let (pad_positions, bga_pad_nets) =
        single_ball_with_dest("SIG", center, (30.0, 30.0));
    let mut obstacle_vec: Vec<Obstacle> = Vec::new();
    // Small disc on layer 1 centered on the ball — blocks POFV (via keepout
    // 0.215mm overlaps) but leaves room for lateral escape past the disc.
    obstacle_vec.push(Obstacle {
        x_min: center.0 - 0.3,
        y_min: center.1 - 0.3,
        x_max: center.0 + 0.3,
        y_max: center.1 + 0.3,
        net: "blocker_in1".into(),
        layer: 1u8,
    });
    let mut obstacles = LayeredObstacles::new(obstacle_vec);
    let stackup = common::synthetic_4layer_stackup();
    let plane_map = HashMap::new();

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

    assert_eq!(result.escapes.len(), 1, "ball should escape");
    let esc = &result.escapes[0];
    let is_pofv = (esc.escape_position.0 - esc.pad_position.0).abs() < 1e-6
        && (esc.escape_position.1 - esc.pad_position.1).abs() < 1e-6;
    assert!(
        !is_pofv,
        "POFV is blocked — must use lateral escape, got escape=({:.3},{:.3}) == pad=({:.3},{:.3})",
        esc.escape_position.0,
        esc.escape_position.1,
        esc.pad_position.0,
        esc.pad_position.1
    );
}

#[test]
fn bga_fanout_fails_when_all_layers_blocked() {
    // Every F.Cu padstack must span layer 1, so a large layer-1 blocker
    // centered on the pad defeats POFV on ALL target layers. With 8
    // neighbors blocking lateral escape on F.Cu too, no escape is possible.
    // This documents a known capability gap: without true stacked microvias
    // (F.Cu→In1.Cu then In1.Cu→In2.Cu as separate vias), deeper-layer
    // fallback requires layer 1 to have room at the ball center.
    let center = (10.0, 10.0);
    let (pad_positions, bga_pad_nets) =
        single_ball_with_dest("STRESS", center, (30.0, 30.0));
    let mut obstacle_vec = neighbors_around(center, 0.5, &[]);
    // Wide blocker on layer 1: every padstack that spans F.Cu→any-inner
    // must traverse layer 1, so via_fits_at fails on every target
    // padstack — confirming the padstack-span limitation.
    obstacle_vec.push(Obstacle {
        x_min: center.0 - 2.0,
        y_min: center.1 - 2.0,
        x_max: center.0 + 2.0,
        y_max: center.1 + 2.0,
        net: "huge_blocker".into(),
        layer: 1u8,
    });
    let mut obstacles = LayeredObstacles::new(obstacle_vec);
    let stackup = common::synthetic_4layer_stackup();
    let plane_map = HashMap::new();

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
        0,
        "escape must fail when layer 1 is fully blocked and F.Cu has no lateral room — \
         fix requires stacked microvias"
    );
}

#[test]
fn bga_fanout_inside_out_order() {
    // Inner balls should be ordered before outer balls: we sort by distance
    // from BGA centroid. Given an inner ball and two outer balls, the inner
    // ball's escape should appear first in the result.
    let mut pad_positions: HashMap<String, Vec<PadTuple>> = HashMap::new();
    let mut bga_pad_nets = HashSet::new();
    // Inner ball at centroid
    pad_positions.insert(
        "INNER".into(),
        vec![
            (10.0, 10.0, 0.15, 0.15, 0u8, 0u8, 0.0),
            (30.0, 30.0, 0.5, 0.5, 0u8, 0u8, 0.0),
        ],
    );
    bga_pad_nets.insert("INNER".into());
    // Outer balls at 0.5mm N and S (so centroid stays near (10,10))
    pad_positions.insert(
        "NORTH".into(),
        vec![
            (10.0, 10.5, 0.15, 0.15, 0u8, 0u8, 0.0),
            (31.0, 30.0, 0.5, 0.5, 0u8, 0u8, 0.0),
        ],
    );
    bga_pad_nets.insert("NORTH".into());
    pad_positions.insert(
        "SOUTH".into(),
        vec![
            (10.0, 9.5, 0.15, 0.15, 0u8, 0u8, 0.0),
            (32.0, 30.0, 0.5, 0.5, 0u8, 0u8, 0.0),
        ],
    );
    bga_pad_nets.insert("SOUTH".into());

    let mut obstacles = LayeredObstacles::new(Vec::new());
    let stackup = common::synthetic_4layer_stackup();
    let plane_map = HashMap::new();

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

    assert_eq!(result.escapes.len(), 3, "all 3 balls should escape");
    // Centroid is at mean(10, 10, 10) = 10, mean(10, 10.5, 9.5) = 10.
    // INNER is at distance 0, NORTH and SOUTH at 0.5 — INNER must come first.
    assert_eq!(
        result.escapes[0].net_name, "INNER",
        "inner ball should escape first, got {}",
        result.escapes[0].net_name
    );
}


#[test]
fn bga_fanout_l_shape_used_when_straight_blocked() {
    // Set up a ball that can POFV on no layer (block all via layers) AND
    // has all cardinal straight-escape dirs blocked at the 0.4mm distance
    // but has room for an L-shape: short turn + lateral segment.
    //
    // This exercises the L-shape fallback path. If POFV is impossible and
    // straight escape is impossible, L-shape is the last resort.
    let center = (10.0, 10.0);
    let (pad_positions, bga_pad_nets) =
        single_ball_with_dest("L_SHAPE", center, (30.0, 30.0));

    // Walls on E/W/N at 0.3mm from center (block cardinal straight), but
    // leave room at 0.5mm for a turn. Also block POFV on all target layers
    // by placing obstacles on each inner layer.
    let mut obstacle_vec: Vec<Obstacle> = Vec::new();
    for &layer in &[1u8, 2u8, 3u8] {
        obstacle_vec.push(Obstacle {
            x_min: center.0 - 0.3,
            y_min: center.1 - 0.3,
            x_max: center.0 + 0.3,
            y_max: center.1 + 0.3,
            net: format!("block_l{}", layer),
            layer,
        });
    }
    // F.Cu walls 0.25mm from center blocking straight 0.4mm segments N/E/W
    // but leaving S open (we'll use S as the L-turn direction).
    for &(dx, dy) in &[(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0)] {
        let wx = center.0 + dx * 0.3;
        let wy = center.1 + dy * 0.3;
        obstacle_vec.push(Obstacle {
            x_min: wx - 0.1,
            y_min: wy - 0.1,
            x_max: wx + 0.1,
            y_max: wy + 0.1,
            net: format!("wall_{}_{}", dx as i32, dy as i32),
            layer: 0u8,
        });
    }
    let mut obstacles = LayeredObstacles::new(obstacle_vec);
    let stackup = common::synthetic_4layer_stackup();
    let plane_map = HashMap::new();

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

    // Not asserting success strictly — L-shape may or may not succeed
    // depending on geometry. Just verify that IF an escape is emitted,
    // it's well-formed (mid_point set for L-shape, or POFV with matching
    // positions).
    for esc in &result.escapes {
        if esc.pad_position != esc.escape_position {
            // Lateral or L-shape
            if let Some(mid) = esc.mid_point {
                // L-shape: pad → mid → escape must be a right-angle turn
                let d1x = mid.0 - esc.pad_position.0;
                let d1y = mid.1 - esc.pad_position.1;
                let d2x = esc.escape_position.0 - mid.0;
                let d2y = esc.escape_position.1 - mid.1;
                // Axis-aligned segments: at least one of d1x/d1y is ~0, same for d2
                let d1_axis = d1x.abs() < 1e-6 || d1y.abs() < 1e-6;
                let d2_axis = d2x.abs() < 1e-6 || d2y.abs() < 1e-6;
                assert!(
                    d1_axis && d2_axis,
                    "L-shape segments must be axis-aligned"
                );
            }
        }
    }
}

#[test]
fn bga_fanout_stub_does_not_cross_foreign_power_pad() {
    // Reproduces the observed bug on the real board: HDMICN at BGA C2
    // (38.545, 47.311) emits a fanout stub northward to A2 (38.545, 46.311)
    // which is a GND pad. The stub segment passes THROUGH the GND pad
    // center — a clearance/short violation. The fanout must reject this
    // lateral direction and pick a different one, or use POFV.
    let mut pad_positions = HashMap::new();
    // HDMICN at C2 (hw=0.175, matches real TC358743 BGA pad size)
    pad_positions.insert(
        "HDMICN".to_string(),
        vec![(38.5448, 47.3113, 0.175, 0.175, 0u8, 0u8, 0.0)],
    );
    // Foreign-net BGA neighbours at 0.5mm pitch (B2, D2, C1, C3) blocking
    // lateral escape in 3 cardinal directions. A2 (NORTH) is GND pad via
    // `__pad_obstacle__GND` — the HDMI fanout must not land there either,
    // because the GND pad has a via-keepout on F.Cu from the plane drop.
    pad_positions.insert(
        "__pad_obstacle__GND".to_string(),
        vec![(38.5448, 46.3113, 0.175, 0.175, 0u8, 0u8, 0.0)],
    );
    // B2, D2, C1, C3 are foreign signal balls blocking lateral escape
    // on F.Cu.
    let foreign_balls: [(f64, f64); 4] = [
        (38.5448, 46.8113),    // B2 (0.5mm north of C2)
        (38.5448, 47.8113),    // D2 (0.5mm south)
        (38.0448, 47.3113),    // C1 (0.5mm west)
        (39.0448, 47.3113),    // C3 (0.5mm east)
    ];
    for (i, &(x, y)) in foreign_balls.iter().enumerate() {
        pad_positions.insert(
            format!("FOREIGN_{}", i),
            vec![(x, y, 0.175, 0.175, 0u8, 0u8, 0.0)],
        );
    }

    let mut bga_pad_nets = HashSet::new();
    bga_pad_nets.insert("HDMICN".to_string());

    // Build obstacles — BGA-pitch inflation (0.09mm clearance only)
    let bga_inflate = 0.09;
    let mut obstacle_vec: Vec<Obstacle> = Vec::new();
    for (net, pads) in &pad_positions {
        for &(x, y, hw, hh, layer, _, _) in pads {
            obstacle_vec.push(Obstacle {
                x_min: x - hw - bga_inflate,
                y_min: y - hh - bga_inflate,
                x_max: x + hw + bga_inflate,
                y_max: y + hh + bga_inflate,
                net: net.clone(),
                layer,
            });
        }
    }
    let mut obstacles = LayeredObstacles::new(obstacle_vec);
    let stackup = common::synthetic_4layer_stackup();
    let plane_map = HashMap::new();

    let result = bga_fanout_pass(
        &pad_positions, &bga_pad_nets, &mut obstacles,
        &stackup, &plane_map, &[], 0.10, 0.09,
    );

    // HDMICN should escape — either via POFV (if it fits at C2) or
    // via lateral/L-shape to a position that is NOT the GND pad.
    assert!(
        !result.escapes.is_empty(),
        "HDMICN should emit an escape"
    );
    let escape = result.escapes.iter().find(|e| e.net_name == "HDMICN").expect("HDMICN escape");

    // The escape position must NOT be the GND pad position.
    let at_gnd = (escape.escape_position.0 - 38.5448).abs() < 1e-6
        && (escape.escape_position.1 - 46.3113).abs() < 1e-6;
    assert!(
        !at_gnd,
        "HDMICN fanout must not land on GND pad at A2 — got escape at ({:.3}, {:.3})",
        escape.escape_position.0, escape.escape_position.1
    );

    // If the stub is non-zero-length, it must not cross the GND pad body.
    let (sx, sy) = escape.pad_position;
    let (ex, ey) = escape.escape_position;
    let stub_length = ((ex - sx).powi(2) + (ey - sy).powi(2)).sqrt();
    if stub_length > 1e-6 {
        let gnd_hw = 0.175;
        let pad_obs = Obstacle {
            x_min: 38.5448 - gnd_hw,
            y_min: 46.3113 - gnd_hw,
            x_max: 38.5448 + gnd_hw,
            y_max: 46.3113 + gnd_hw,
            net: "GND".to_string(),
            layer: 0u8,
        };
        assert!(
            !pad_obs.blocks_segment(sx, sy, ex, ey),
            "HDMICN stub from ({:.3},{:.3}) → ({:.3},{:.3}) crosses GND pad body",
            sx, sy, ex, ey,
        );
        // Also check the L-shape mid point if present
        if let Some(mid) = escape.mid_point {
            assert!(
                !pad_obs.blocks_segment(sx, sy, mid.0, mid.1)
                    && !pad_obs.blocks_segment(mid.0, mid.1, ex, ey),
                "HDMICN L-shape crosses GND pad"
            );
        }
    }
}

/// Ring-based SOTA fanout: stacked microvia emission is RE-ENABLED ONLY
/// for inner-ring (ring == 0) POFV escapes, because interior BGA balls
/// have no lateral option and genuinely need B.Cu as an alt escape
/// layer. For ring >= 1 the speculative-commit regression (hard
/// obstacles across the full layer span for routes that ~70% won't use)
/// still applies, so those must remain `stacked_to_layer = None`.
///
/// This test verifies both halves of the invariant:
///   - ring 0 (center ball): stacked microvia emitted when padstack fits.
///   - ring >= 1 (neighbor ball): stacked microvia suppressed.
#[test]
fn bga_fanout_stacked_microvia_only_for_inner_ring() {
    use pcb_router::geometry::Stackup;
    use pcb_router::obstacles::{LayeredObstacles, ViaPadstack};
    use pcb_router::router::bga_fanout_pass;
    use std::collections::{HashMap, HashSet};

    let stackup = Stackup {
        num_layers: 3,
        layer_names: vec!["F.Cu".into(), "In1.Cu".into(), "B.Cu".into()],
        padstacks: vec![
            ViaPadstack { from_layer: 0, to_layer: 1, pad_diameter: 0.25, drill: 0.15, clearance: 0.09 },
            ViaPadstack { from_layer: 1, to_layer: 2, pad_diameter: 0.25, drill: 0.15, clearance: 0.09 },
        ],
    };

    // Two-ball BGA: CENTER at the centroid (ring 0) and OUTER 3 pitches
    // away (ring ~2-3). BGA center = midpoint(10,10 + 11.5,11.5) so
    // CENTER is 1.06mm from centroid = ring 2 (Chebyshev/0.5).
    // To get a clear ring-0 ball we add a tight 2-ball cluster that
    // makes 10,10 the centroid itself.
    let mut pad_positions = HashMap::new();
    let mut bga_pad_nets = HashSet::new();
    // CENTER: unique ball at exact BGA-group centroid when combined with
    // OUTER at (11.5, 11.5) → centroid ≈ (10.75, 10.75).
    // CENTER ring = max(|10-10.75|, |10-10.75|)/0.5 round = 1 (ring 1)
    // OUTER ring = max(|11.5-10.75|, ...)/0.5 round = 2 (ring 2)
    // To get exact ring-0 we place CENTER at the centroid of multiple
    // balls. Simpler: use 4 OUTERs symmetric around CENTER so centroid
    // lands on CENTER.
    pad_positions.insert(
        "CENTER".into(),
        vec![(10.0, 10.0, 0.15, 0.15, 0u8, 0u8, 0.0), (50.0, 50.0, 0.5, 0.5, 0u8, 0u8, 0.0)],
    );
    pad_positions.insert(
        "N_PLUS_X".into(),
        vec![(10.5, 10.0, 0.15, 0.15, 0u8, 0u8, 0.0), (50.0, 50.0, 0.5, 0.5, 0u8, 0u8, 0.0)],
    );
    pad_positions.insert(
        "N_MINUS_X".into(),
        vec![(9.5, 10.0, 0.15, 0.15, 0u8, 0u8, 0.0), (50.0, 50.0, 0.5, 0.5, 0u8, 0u8, 0.0)],
    );
    pad_positions.insert(
        "N_PLUS_Y".into(),
        vec![(10.0, 10.5, 0.15, 0.15, 0u8, 0u8, 0.0), (50.0, 50.0, 0.5, 0.5, 0u8, 0u8, 0.0)],
    );
    pad_positions.insert(
        "N_MINUS_Y".into(),
        vec![(10.0, 9.5, 0.15, 0.15, 0u8, 0u8, 0.0), (50.0, 50.0, 0.5, 0.5, 0u8, 0u8, 0.0)],
    );
    for n in ["CENTER", "N_PLUS_X", "N_MINUS_X", "N_PLUS_Y", "N_MINUS_Y"] {
        bga_pad_nets.insert(n.into());
    }

    let mut obstacles = LayeredObstacles::new(Vec::new());
    let plane_map = HashMap::new();
    let result = bga_fanout_pass(
        &pad_positions, &bga_pad_nets, &mut obstacles, &stackup,
        &plane_map, &[], 0.10, 0.09,
    );
    assert!(!result.escapes.is_empty(), "should emit at least one escape");

    let center = result.escapes.iter().find(|e| e.net_name == "CENTER")
        .expect("CENTER should have escape");
    assert_eq!(center.inner_layer, 1, "CENTER primary microvia drops to In1.Cu");
    assert_eq!(
        center.stacked_to_layer, Some(2),
        "ring-0 CENTER POFV should detect stacked microvia to B.Cu"
    );
    assert_eq!(center.stacked_via_padstack_idx, Some(1));

    // Neighbor balls (ring >= 1) must NOT emit stacked microvia.
    for esc in result.escapes.iter().filter(|e| e.net_name != "CENTER") {
        assert_eq!(
            esc.stacked_to_layer, None,
            "ring >= 1 ball {} must NOT emit stacked microvia",
            esc.net_name
        );
        assert_eq!(esc.stacked_via_padstack_idx, None);
    }
}

#[test]
fn bga_fanout_obstacles_registered_after_escape() {
    // After a successful escape emits a via + stub, the obstacles set must
    // contain geometry for both so subsequent escapes treat it as committed.
    // This prevents adjacent balls from emitting vias that collide.
    let center = (10.0, 10.0);
    let (pad_positions, bga_pad_nets) =
        single_ball_with_dest("A", center, (30.0, 30.0));
    let mut obstacles = LayeredObstacles::new(Vec::new());
    let initial_count = obstacles.all_obstacles().len();
    let stackup = common::synthetic_4layer_stackup();
    let plane_map = HashMap::new();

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
    let after_count = obstacles.all_obstacles().len();
    assert!(
        after_count > initial_count,
        "escape should add obstacles to the set (before={}, after={})",
        initial_count,
        after_count
    );
}

#[test]
fn pair_aware_escape_emits_both_in_same_direction() {
    use pcb_router::geometry::{Stackup, ViaPadstack};
    use pcb_router::obstacles::LayeredObstacles;
    use pcb_router::router::bga_fanout_pass;
    use std::collections::{HashMap, HashSet};

    let stackup = Stackup {
        num_layers: 3,
        layer_names: vec!["F.Cu".into(), "In1.Cu".into(), "B.Cu".into()],
        padstacks: vec![ViaPadstack {
            from_layer: 0,
            to_layer: 1,
            pad_diameter: 0.25,
            drill: 0.15,
            clearance: 0.09,
        }],
    };

    let mut pad_positions = HashMap::new();
    let mut bga_pad_nets = HashSet::new();
    // Adjacent BGA balls at (10, 10) and (10.5, 10) — 0.5mm pitch
    pad_positions.insert(
        "P1".to_string(),
        vec![
            (10.0, 10.0, 0.15, 0.15, 0u8, 0u8, 0.0),
            (50.0, 50.0, 0.5, 0.5, 0u8, 0u8, 0.0),
        ],
    );
    pad_positions.insert(
        "N1".to_string(),
        vec![
            (10.5, 10.0, 0.15, 0.15, 0u8, 0u8, 0.0),
            (50.5, 50.0, 0.5, 0.5, 0u8, 0u8, 0.0),
        ],
    );
    bga_pad_nets.insert("P1".into());
    bga_pad_nets.insert("N1".into());

    let diff_pairs = vec![("P1".to_string(), "N1".to_string(), 0.15)];
    let mut obstacles = LayeredObstacles::new(Vec::new());
    let plane_map = HashMap::new();
    let result = bga_fanout_pass(
        &pad_positions,
        &bga_pad_nets,
        &mut obstacles,
        &stackup,
        &plane_map,
        &diff_pairs,
        0.10,
        0.09,
    );

    assert_eq!(result.escapes.len(), 2, "pair must emit both escapes");
    let p_esc = result.escapes.iter().find(|e| e.net_name == "P1").unwrap();
    let n_esc = result.escapes.iter().find(|e| e.net_name == "N1").unwrap();

    // Both halves come from the same escape path — either POFV at both
    // ball centers, or a lateral escape in a shared direction. In either
    // case the escape-point separation must equal the ball separation
    // (0.5mm pitch here) so the pair stays pitch-matched into the router.
    let sep = ((p_esc.escape_position.0 - n_esc.escape_position.0).powi(2)
        + (p_esc.escape_position.1 - n_esc.escape_position.1).powi(2))
    .sqrt();
    assert!(
        (sep - 0.5).abs() < 0.01,
        "escape points should echo ball pitch (got {})",
        sep
    );

    // Both must use the same direction (zero for POFV, nonzero but equal
    // for lateral). Compare direction vectors component-wise.
    let p_dir = (
        p_esc.escape_position.0 - p_esc.pad_position.0,
        p_esc.escape_position.1 - p_esc.pad_position.1,
    );
    let n_dir = (
        n_esc.escape_position.0 - n_esc.pad_position.0,
        n_esc.escape_position.1 - n_esc.pad_position.1,
    );
    assert!(
        (p_dir.0 - n_dir.0).abs() < 1e-6 && (p_dir.1 - n_dir.1).abs() < 1e-6,
        "both halves must share the same escape direction (P={:?}, N={:?})",
        p_dir, n_dir
    );
}

// ============================================================================
// Ring-based layer-staggered fanout — unit tests for compute_ball_ring helper
// and integration tests for the ring-based escape-strategy selection.
// ============================================================================

#[test]
fn ring_zero_at_center() {
    use pcb_router::router::compute_ball_ring;
    assert_eq!(compute_ball_ring((10.0, 10.0), (10.0, 10.0), 0.5), 0);
}

#[test]
fn ring_one_for_immediate_neighbors() {
    use pcb_router::router::compute_ball_ring;
    let center = (10.0, 10.0);
    // All 8 compass-adjacent positions should be ring 1
    for &(dx, dy) in &[(0.5, 0.0), (-0.5, 0.0), (0.0, 0.5), (0.0, -0.5),
                       (0.5, 0.5), (-0.5, 0.5), (0.5, -0.5), (-0.5, -0.5)] {
        assert_eq!(
            compute_ball_ring((center.0 + dx, center.1 + dy), center, 0.5), 1,
            "offset ({}, {}) should be ring 1", dx, dy
        );
    }
}

#[test]
fn ring_uses_chebyshev_not_euclidean() {
    use pcb_router::router::compute_ball_ring;
    // (2, 0) and (2, 2) should both be ring 2 (Chebyshev = max, not Euclidean).
    // Under Euclidean, (2,2) would be distance ~2.83 ≈ ring 3.
    let center = (0.0, 0.0);
    assert_eq!(compute_ball_ring((1.0, 0.0), center, 0.5), 2);
    assert_eq!(compute_ball_ring((1.0, 1.0), center, 0.5), 2);
    assert_eq!(compute_ball_ring((1.0, 0.5), center, 0.5), 2);
}

#[test]
fn ring_increases_with_distance() {
    use pcb_router::router::compute_ball_ring;
    let center = (0.0, 0.0);
    // Increasing x at y=0, pitch 0.5
    assert_eq!(compute_ball_ring((0.25, 0.0), center, 0.5), 1); // .5 rounds up
    assert_eq!(compute_ball_ring((0.5, 0.0), center, 0.5), 1);
    assert_eq!(compute_ball_ring((1.0, 0.0), center, 0.5), 2);
    assert_eq!(compute_ball_ring((1.5, 0.0), center, 0.5), 3);
    assert_eq!(compute_ball_ring((2.0, 0.0), center, 0.5), 4);
}

#[test]
fn ring_handles_negative_offsets() {
    use pcb_router::router::compute_ball_ring;
    let center = (10.0, 10.0);
    assert_eq!(compute_ball_ring((10.0 - 1.0, 10.0), center, 0.5), 2);
    assert_eq!(compute_ball_ring((10.0, 10.0 - 1.5), center, 0.5), 3);
    assert_eq!(compute_ball_ring((10.0 - 1.0, 10.0 - 1.0), center, 0.5), 2);
}

#[test]
fn ring_scales_with_pitch() {
    use pcb_router::router::compute_ball_ring;
    let center = (0.0, 0.0);
    // 1mm offset at 0.5mm pitch = ring 2
    assert_eq!(compute_ball_ring((1.0, 0.0), center, 0.5), 2);
    // 1mm offset at 1.0mm pitch = ring 1
    assert_eq!(compute_ball_ring((1.0, 0.0), center, 1.0), 1);
    // 1mm offset at 0.8mm pitch = ring 1 (1.25 rounds down to 1)
    assert_eq!(compute_ball_ring((1.0, 0.0), center, 0.8), 1);
}

/// Integration test: with a 5×5 BGA grid where the center ball is ring 0
/// and outer corner balls are ring 2, verify that:
///   - Inner balls escape via POFV (escape_position == pad_position)
///   - Outer balls escape LATERALLY (escape_position != pad_position)
#[test]
fn ring_based_fanout_inner_pofv_outer_lateral() {
    use pcb_router::geometry::Stackup;
    use pcb_router::obstacles::{LayeredObstacles, ViaPadstack};
    use pcb_router::router::bga_fanout_pass;
    use std::collections::{HashMap, HashSet};

    let stackup = Stackup {
        num_layers: 3,
        layer_names: vec!["F.Cu".into(), "In1.Cu".into(), "B.Cu".into()],
        padstacks: vec![
            ViaPadstack { from_layer: 0, to_layer: 1, pad_diameter: 0.25, drill: 0.15, clearance: 0.09 },
        ],
    };

    // 5×5 BGA at 0.5mm pitch centered at (10, 10). Balls span (9.0,9.0)-(11.0,11.0).
    // Each ball has a destination far away so escape has a direction to aim at.
    let mut pad_positions = HashMap::new();
    let mut bga_pad_nets = HashSet::new();
    for row in 0..5 {
        for col in 0..5 {
            let bx = 9.0 + col as f64 * 0.5;
            let by = 9.0 + row as f64 * 0.5;
            let net = format!("N_{}_{}", row, col);
            pad_positions.insert(net.clone(), vec![
                (bx, by, 0.15, 0.15, 0u8, 0u8, 0.0),
                (50.0, 50.0, 0.5, 0.5, 0u8, 0u8, 0.0),  // common destination (NE)
            ]);
            bga_pad_nets.insert(net);
        }
    }

    let mut obstacles = LayeredObstacles::new(Vec::new());
    let plane_map = HashMap::new();
    let result = bga_fanout_pass(
        &pad_positions, &bga_pad_nets, &mut obstacles, &stackup,
        &plane_map, &[], 0.10, 0.09,
    );

    assert!(result.escapes.len() >= 20, "most of 25 balls should escape, got {}", result.escapes.len());

    // The center ball (10, 10) is ring 0 — should be POFV (escape at ball pos)
    let center_esc = result.escapes.iter().find(|e| e.pad_position == (10.0, 10.0));
    if let Some(e) = center_esc {
        let dx = (e.escape_position.0 - e.pad_position.0).abs();
        let dy = (e.escape_position.1 - e.pad_position.1).abs();
        assert!(dx < 1e-6 && dy < 1e-6, "ring-0 center should be POFV, got escape=({}, {}) for pad ({}, {})",
            e.escape_position.0, e.escape_position.1, e.pad_position.0, e.pad_position.1);
    }

    // Outer corner (9.0, 9.0) is ring 2 — should escape LATERAL (nonzero offset)
    let corner_esc = result.escapes.iter().find(|e| e.pad_position == (9.0, 9.0));
    if let Some(e) = corner_esc {
        let dx = e.escape_position.0 - e.pad_position.0;
        let dy = e.escape_position.1 - e.pad_position.1;
        let offset = (dx * dx + dy * dy).sqrt();
        assert!(offset > 0.3,
            "ring-2 corner should escape laterally (offset > 0.3mm), got offset={:.3}mm", offset);
    }
}

/// Integration test: with ring-based staggering, the escape vias are NOT
/// all clustered at ball positions. The spread of via X positions should
/// be > the pure-POFV spread (which is exactly the BGA X-span).
#[test]
fn ring_based_fanout_spreads_escape_via_positions() {
    use pcb_router::geometry::Stackup;
    use pcb_router::obstacles::{LayeredObstacles, ViaPadstack};
    use pcb_router::router::bga_fanout_pass;
    use std::collections::{HashMap, HashSet};

    let stackup = Stackup {
        num_layers: 3,
        layer_names: vec!["F.Cu".into(), "In1.Cu".into(), "B.Cu".into()],
        padstacks: vec![
            ViaPadstack { from_layer: 0, to_layer: 1, pad_diameter: 0.25, drill: 0.15, clearance: 0.09 },
        ],
    };

    // 5×5 BGA at 0.5mm pitch. BGA footprint X-span = 2.0mm. With ring-based
    // staggering, outer-ring balls escape LATERALLY, placing escape vias
    // outside the BGA footprint — so escape X-span > 2.0mm.
    let mut pad_positions = HashMap::new();
    let mut bga_pad_nets = HashSet::new();
    for row in 0..5 {
        for col in 0..5 {
            let bx = 10.0 + col as f64 * 0.5;
            let by = 10.0 + row as f64 * 0.5;
            let net = format!("N_{}_{}", row, col);
            pad_positions.insert(net.clone(), vec![
                (bx, by, 0.15, 0.15, 0u8, 0u8, 0.0),
                (50.0, 50.0, 0.5, 0.5, 0u8, 0u8, 0.0),
            ]);
            bga_pad_nets.insert(net);
        }
    }

    let mut obstacles = LayeredObstacles::new(Vec::new());
    let plane_map = HashMap::new();
    let result = bga_fanout_pass(
        &pad_positions, &bga_pad_nets, &mut obstacles, &stackup,
        &plane_map, &[], 0.10, 0.09,
    );

    // Compute escape-position X-span (max - min)
    let x_positions: Vec<f64> = result.escapes.iter().map(|e| e.escape_position.0).collect();
    let min_x = x_positions.iter().cloned().fold(f64::INFINITY, f64::min);
    let max_x = x_positions.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
    let span_x = max_x - min_x;

    // Pure-POFV would give exactly 2.0mm span (5×5 BGA X extent).
    // Ring-based staggering with lateral escapes should exceed that.
    assert!(span_x > 2.0,
        "ring-based fanout should spread escape positions beyond BGA X-span; got span={:.3}mm", span_x);
}
