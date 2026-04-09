use pcb_router::geometry::{CostModel, Stackup};
use pcb_router::obstacles::{LayeredObstacles, Obstacle, LAYER_F_CU};
use pcb_router::router::route_one_net_3d;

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
