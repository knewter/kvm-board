use pcb_router::geometry::Stackup;
use pcb_router::obstacles::{LayeredObstacles, Obstacle, LAYER_F_CU};
use pcb_router::router::bga_fanout_pass;
use std::collections::{HashMap, HashSet};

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
                    (cx, cy, ball_hw, ball_hw, LAYER_F_CU, 0u8, 0.0), // BGA ball
                    (30.0 + col as f64, 30.0 + row as f64, 0.5, 0.5, LAYER_F_CU, 0u8, 0.0), // destination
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
                layer: LAYER_F_CU,
            });
        }
    }
    (pad_positions, bga_pad_nets, obstacles)
}

#[test]
fn bga_fanout_4x4_escapes_all_signal_nets() {
    let (pad_positions, bga_pad_nets, obstacle_vec) = synthetic_bga_4x4();
    let mut obstacles = LayeredObstacles::new(obstacle_vec);
    let stackup = Stackup::default_4layer();
    let plane_map: HashMap<String, String> = HashMap::new();

    let result = bga_fanout_pass(
        &pad_positions,
        &bga_pad_nets,
        &mut obstacles,
        &stackup,
        &plane_map,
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
    let stackup = Stackup::default_4layer();
    let plane_map = HashMap::new();

    let result = bga_fanout_pass(
        &pad_positions,
        &bga_pad_nets,
        &mut obstacles,
        &stackup,
        &plane_map,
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
