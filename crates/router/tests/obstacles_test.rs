#![allow(deprecated)]
use pcb_router::obstacles::{LayeredObstacles, Obstacle, ViaPadstack, LAYER_F_CU, LAYER_B_CU, LAYER_IN1, LAYER_IN2, LAYER_ALL};

fn rect(x_min: f64, y_min: f64, x_max: f64, y_max: f64, net: &str, layer: u8) -> Obstacle {
    Obstacle {
        x_min, y_min, x_max, y_max,
        net: net.to_string(),
        layer,
    }
}

#[test]
fn segment_blocked_on_specific_layer_only() {
    let lo = LayeredObstacles::new(vec![rect(10.0, 0.0, 20.0, 10.0, "VCC", LAYER_F_CU)]);
    // Segment crosses on F.Cu
    assert!(lo.blocks_segment_on_layer(5.0, 5.0, 25.0, 5.0, LAYER_F_CU, None));
    // Same segment unblocked on B.Cu (no obstacle there)
    assert!(!lo.blocks_segment_on_layer(5.0, 5.0, 25.0, 5.0, LAYER_B_CU, None));
}

#[test]
fn all_layer_obstacle_blocks_every_layer() {
    let lo = LayeredObstacles::new(vec![rect(10.0, 0.0, 20.0, 10.0, "PTH", LAYER_ALL)]);
    assert!(lo.blocks_segment_on_layer(5.0, 5.0, 25.0, 5.0, LAYER_F_CU, None));
    assert!(lo.blocks_segment_on_layer(5.0, 5.0, 25.0, 5.0, LAYER_B_CU, None));
}

#[test]
fn ignore_net_hides_self_obstacles() {
    let lo = LayeredObstacles::new(vec![rect(10.0, 0.0, 20.0, 10.0, "MY_NET", LAYER_F_CU)]);
    // Without ignore: blocked
    assert!(lo.blocks_segment_on_layer(5.0, 5.0, 25.0, 5.0, LAYER_F_CU, None));
    // With ignore_net=MY_NET: unblocked
    assert!(!lo.blocks_segment_on_layer(5.0, 5.0, 25.0, 5.0, LAYER_F_CU, Some("MY_NET")));
    // ignore=DIFFERENT_NET: still blocked
    assert!(lo.blocks_segment_on_layer(5.0, 5.0, 25.0, 5.0, LAYER_F_CU, Some("OTHER")));
}

#[test]
fn segment_clear_of_all_obstacles() {
    let lo = LayeredObstacles::new(vec![
        rect(10.0, 10.0, 20.0, 20.0, "X", LAYER_F_CU),
        rect(30.0, 30.0, 40.0, 40.0, "Y", LAYER_F_CU),
    ]);
    assert!(!lo.blocks_segment_on_layer(0.0, 0.0, 5.0, 5.0, LAYER_F_CU, None));
}

#[test]
fn obstacles_on_layer_includes_all_layer_obstacles() {
    let lo = LayeredObstacles::new(vec![
        rect(0.0, 0.0, 1.0, 1.0, "A", LAYER_F_CU),
        rect(2.0, 2.0, 3.0, 3.0, "B", LAYER_B_CU),
        rect(4.0, 4.0, 5.0, 5.0, "C", LAYER_ALL),
    ]);
    let f_cu_count = lo.obstacles_on_layer(LAYER_F_CU).count();
    assert_eq!(f_cu_count, 2, "should include the F.Cu obstacle and the all-layer obstacle");
    let b_cu_count = lo.obstacles_on_layer(LAYER_B_CU).count();
    assert_eq!(b_cu_count, 2, "should include the B.Cu obstacle and the all-layer obstacle");
}

#[test]
fn push_adds_to_correct_index() {
    let mut lo = LayeredObstacles::new(vec![]);
    lo.push(rect(0.0, 0.0, 10.0, 10.0, "X", LAYER_F_CU));
    lo.push(rect(20.0, 0.0, 30.0, 10.0, "Y", LAYER_B_CU));
    lo.push(rect(40.0, 0.0, 50.0, 10.0, "Z", LAYER_ALL));
    // F.Cu segment hits X but not Y or Z (Z is at 40-50, segment 0-15 doesn't reach it)
    assert!(lo.blocks_segment_on_layer(0.0, 5.0, 15.0, 5.0, LAYER_F_CU, None));
    assert!(!lo.blocks_segment_on_layer(0.0, 5.0, 15.0, 5.0, LAYER_B_CU, None));
    // All layers see Z
    assert!(lo.blocks_segment_on_layer(35.0, 5.0, 55.0, 5.0, LAYER_F_CU, None));
    assert!(lo.blocks_segment_on_layer(35.0, 5.0, 55.0, 5.0, LAYER_B_CU, None));
}

fn through_via() -> ViaPadstack {
    ViaPadstack {
        from_layer: LAYER_F_CU,
        to_layer: LAYER_B_CU,
        pad_diameter: 0.45,
        drill: 0.20,
        clearance: 0.15,
    }
}

#[test]
fn via_fits_in_open_area() {
    let lo = LayeredObstacles::new(vec![rect(10.0, 10.0, 11.0, 11.0, "X", LAYER_F_CU)]);
    assert!(lo.via_fits_at(50.0, 50.0, &through_via(), None));
}

#[test]
fn via_collides_with_obstacle_on_one_spanned_layer() {
    // Through via spans F.Cu..B.Cu so it touches In1
    let lo = LayeredObstacles::new(vec![rect(0.0, 0.0, 1.0, 1.0, "X", LAYER_IN1)]);
    assert!(!lo.via_fits_at(0.5, 0.5, &through_via(), None));
}

#[test]
fn via_clear_when_obstacle_only_on_unspanned_layer() {
    // Make a F.Cu→In1 blind via (doesn't span In2 or B.Cu)
    let blind = ViaPadstack {
        from_layer: LAYER_F_CU,
        to_layer: LAYER_IN1,
        pad_diameter: 0.30,
        drill: 0.15,
        clearance: 0.15,
    };
    // Obstacle on B.Cu — blind via doesn't span B.Cu so should fit
    let lo = LayeredObstacles::new(vec![rect(0.0, 0.0, 1.0, 1.0, "X", LAYER_B_CU)]);
    assert!(blind.spans(LAYER_F_CU));
    assert!(blind.spans(LAYER_IN1));
    assert!(!blind.spans(LAYER_IN2));
    assert!(lo.via_fits_at(0.5, 0.5, &blind, None));
}

#[test]
fn via_ignores_self_net() {
    let lo = LayeredObstacles::new(vec![rect(0.0, 0.0, 1.0, 1.0, "MY_NET", LAYER_F_CU)]);
    assert!(!lo.via_fits_at(0.5, 0.5, &through_via(), None));
    assert!(lo.via_fits_at(0.5, 0.5, &through_via(), Some("MY_NET")));
}

#[test]
fn filtered_to_bbox_keeps_only_overlapping_obstacles() {
    let lo = LayeredObstacles::new(vec![
        rect(0.0, 0.0, 1.0, 1.0, "near", LAYER_F_CU),       // inside bbox
        rect(50.0, 50.0, 51.0, 51.0, "far", LAYER_F_CU),     // way outside
        rect(9.0, 9.0, 11.0, 11.0, "edge", LAYER_F_CU),      // straddles
    ]);
    // bbox = (0,0)..(10,10), margin = 0.5
    let filtered = lo.filtered_to_bbox(0.0, 0.0, 10.0, 10.0, 0.5);
    let nets: std::collections::HashSet<&str> = filtered.all_obstacles()
        .iter().map(|o| o.net.as_str()).collect();
    assert!(nets.contains("near"));
    assert!(nets.contains("edge"));
    assert!(!nets.contains("far"));
}
