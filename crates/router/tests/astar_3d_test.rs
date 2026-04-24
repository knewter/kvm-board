mod common;
use pcb_router::astar_3d::{
    coupling_reservoir, heuristic, octilinear_distance, pack, path_to_route, search, state_layer,
    state_node, unpack,
};
use pcb_router::geometry::{CostModel, Point, Stackup};
use pcb_router::obstacles::{LayeredObstacles, Obstacle};
use pcb_router::router::{Route3D, Segment3D};
use pcb_router::vg_3d::ProductGraph;

// Layer indices for the synthetic 4-layer stackup (F.Cu=0, In1.Cu=1, In2.Cu=2, B.Cu=3)
const F_CU: u8 = 0;

#[test]
fn pack_unpack_roundtrip() {
    for node in [0u32, 1, 100, 1000, 100_000, (1 << 29) - 1] {
        for layer in 0u8..4 {
            let s = pack(node, layer);
            let (n, l) = unpack(s);
            assert_eq!(n, node);
            assert_eq!(l, layer);
            assert_eq!(state_node(s), node);
            assert_eq!(state_layer(s), layer);
        }
    }
}

#[test]
fn pack_distinct_states_distinct() {
    let s1 = pack(5, 0);
    let s2 = pack(5, 1);
    let s3 = pack(6, 0);
    assert_ne!(s1, s2);
    assert_ne!(s1, s3);
    assert_ne!(s2, s3);
}

#[test]
fn heuristic_returns_zero_at_goal() {
    let nodes = vec![Point::new(5.0, 5.0)];
    let cm = common::synthetic_4layer_cost_model();
    assert_eq!(heuristic(pack(0, 0), 0, 0, &nodes, &cm), 0.0);
}

#[test]
fn heuristic_layer_change_adds_via_cost() {
    let nodes = vec![Point::new(0.0, 0.0), Point::new(0.0, 0.0)];
    let cm = common::synthetic_4layer_cost_model();
    let same = heuristic(pack(0, 0), 1, 0, &nodes, &cm);
    let diff = heuristic(pack(0, 0), 1, 1, &nodes, &cm);
    assert!(diff > same);
    assert!((diff - cm.via_cost[0][1]).abs() < 1e-9);
}

#[test]
fn heuristic_admissible_lower_bound() {
    let nodes = vec![Point::new(0.0, 0.0), Point::new(10.0, 5.0)];
    let cm = common::synthetic_4layer_cost_model();
    let h = heuristic(pack(0, 0), 1, 0, &nodes, &cm);
    let true_lower = octilinear_distance(nodes[0], nodes[1]) * 1.0;
    assert!(h <= true_lower + 1e-9);
}

#[test]
fn heuristic_admissible_against_bound_per_layer() {
    let cm = common::synthetic_4layer_cost_model();
    let nodes = vec![Point::new(0.0, 0.0), Point::new(20.0, 30.0)];
    for goal_layer in 0u8..4 {
        let h = heuristic(pack(0, 0), 1, goal_layer, &nodes, &cm);
        let min_layer_mult = cm
            .layer_trace_cost
            .iter()
            .cloned()
            .fold(f64::INFINITY, f64::min);
        let octi = octilinear_distance(nodes[0], nodes[1]);
        let best_actual = octi * min_layer_mult + cm.via_cost[0][goal_layer as usize];
        assert!(h <= best_actual + 1e-9);
    }
}

#[test]
fn search_finds_direct_path_in_open_area() {
    let obstacles = LayeredObstacles::new(vec![]);
    let stackup = common::synthetic_4layer_stackup();
    let cm = common::synthetic_4layer_cost_model();
    let g = ProductGraph::build(
        Point::new(0.0, 0.0),
        Point::new(10.0, 0.0),
        &obstacles,
        &stackup,
        None,
        &cm,
        0.05,
    );
    let path = search(&g, 0, F_CU, 1, F_CU, &cm, None, 0.0).expect("path");
    assert_eq!(path.states.first(), Some(&pack(0, F_CU)));
    assert_eq!(path.states.last(), Some(&pack(1, F_CU)));
    assert!(path.g_cost > 0.0);
}

#[test]
fn search_uses_via_when_required() {
    // Wall on F.Cu blocks direct path AND any detour around it; B.Cu is clear
    let obstacles = LayeredObstacles::new(vec![Obstacle {
        x_min: 4.0,
        y_min: -1000.0,
        x_max: 6.0,
        y_max: 1000.0,
        net: "WALL".into(),
        layer: F_CU,
    }]);
    let stackup = common::synthetic_4layer_stackup();
    let cm = common::synthetic_4layer_cost_model();
    let g = ProductGraph::build(
        Point::new(0.0, 0.0),
        Point::new(10.0, 0.0),
        &obstacles,
        &stackup,
        None,
        &cm,
        0.05,
    );
    let path = search(&g, 0, F_CU, 1, F_CU, &cm, None, 0.0).expect("path with via");
    let touched_layers: std::collections::HashSet<u8> =
        path.states.iter().map(|&s| state_layer(s)).collect();
    assert!(
        touched_layers.len() >= 2,
        "should change layers, touched: {:?}",
        touched_layers
    );
}

#[test]
fn search_returns_none_when_no_path() {
    // Box the target inside an all-layer obstacle ring so no segment can reach it
    // and no via can land near it.
    let obstacles = LayeredObstacles::new(vec![
        // Box around tgt at (10, 0): four walls forming a tight enclosure
        Obstacle {
            x_min: 9.0,
            y_min: -2.0,
            x_max: 11.0,
            y_max: -0.5,
            net: "PTH".into(),
            layer: 255,
        },
        Obstacle {
            x_min: 9.0,
            y_min: 0.5,
            x_max: 11.0,
            y_max: 2.0,
            net: "PTH".into(),
            layer: 255,
        },
        Obstacle {
            x_min: 8.5,
            y_min: -2.0,
            x_max: 9.0,
            y_max: 2.0,
            net: "PTH".into(),
            layer: 255,
        },
        Obstacle {
            x_min: 11.0,
            y_min: -2.0,
            x_max: 11.5,
            y_max: 2.0,
            net: "PTH".into(),
            layer: 255,
        },
    ]);
    let stackup = common::synthetic_4layer_stackup();
    let cm = common::synthetic_4layer_cost_model();
    let g = ProductGraph::build(
        Point::new(0.0, 0.0),
        Point::new(10.0, 0.0),
        &obstacles,
        &stackup,
        None,
        &cm,
        0.05,
    );
    assert!(search(&g, 0, F_CU, 1, F_CU, &cm, None, 0.0).is_none());
}

#[test]
fn path_to_route_emits_segments() {
    let obstacles = LayeredObstacles::new(vec![]);
    let stackup = common::synthetic_4layer_stackup();
    let cm = common::synthetic_4layer_cost_model();
    let g = ProductGraph::build(
        Point::new(0.0, 0.0),
        Point::new(10.0, 0.0),
        &obstacles,
        &stackup,
        None,
        &cm,
        0.05,
    );
    let path = search(&g, 0, F_CU, 1, F_CU, &cm, None, 0.0).unwrap();
    let (route, vias) = path_to_route(&path, &g, "TEST", 0.20);
    assert_eq!(route.net_name, "TEST");
    assert!(!route.segments.is_empty());
    assert_eq!(vias.len(), 0); // direct path needs no via
}

#[test]
fn search_direct_path_no_unnecessary_bends() {
    let obstacles = LayeredObstacles::new(vec![]);
    let stackup = common::synthetic_4layer_stackup();
    let cm = common::synthetic_4layer_cost_model();
    let g = ProductGraph::build(
        Point::new(0.0, 0.0),
        Point::new(20.0, 0.0),
        &obstacles,
        &stackup,
        None,
        &cm,
        0.05,
    );
    let path = search(&g, 0, F_CU, 1, F_CU, &cm, None, 0.0).unwrap();
    // Direct path should be just src -> tgt = 2 states
    assert_eq!(path.states.len(), 2);
}

#[test]
fn coupling_reservoir_zero_when_paths_far_apart() {
    let obstacles = LayeredObstacles::new(vec![]);
    let stackup = common::synthetic_4layer_stackup();
    let cm = common::synthetic_4layer_cost_model();
    let g = ProductGraph::build(
        Point::new(0.0, 0.0),
        Point::new(10.0, 0.0),
        &obstacles,
        &stackup,
        None,
        &cm,
        0.05,
    );
    let path = search(&g, 0, F_CU, 1, F_CU, &cm, None, 0.0).unwrap();
    let p_route = Route3D {
        net_name: "P".into(),
        segments: vec![Segment3D {
            a: (0.0, 100.0),
            b: (10.0, 100.0),
            layer: F_CU,
        }],
        width: 0.20,
    };
    assert_eq!(coupling_reservoir(&path, &g, &p_route, 0.15, &cm), 0.0);
}

#[test]
fn coupling_reservoir_positive_when_paths_close() {
    let obstacles = LayeredObstacles::new(vec![]);
    let stackup = common::synthetic_4layer_stackup();
    let cm = common::synthetic_4layer_cost_model();
    let g = ProductGraph::build(
        Point::new(0.0, 0.0),
        Point::new(10.0, 0.0),
        &obstacles,
        &stackup,
        None,
        &cm,
        0.05,
    );
    let path = search(&g, 0, F_CU, 1, F_CU, &cm, None, 0.0).unwrap();
    let p_route = Route3D {
        net_name: "P".into(),
        segments: vec![Segment3D {
            a: (0.0, 0.2),
            b: (10.0, 0.2),
            layer: F_CU,
        }],
        width: 0.20,
    };
    assert!(coupling_reservoir(&path, &g, &p_route, 0.15, &cm) > 0.0);
}

#[test]
fn heuristic_never_overestimates_actual_path_cost() {
    use rand::rngs::StdRng;
    use rand::{Rng, SeedableRng};
    let mut rng = StdRng::seed_from_u64(42);
    let cm = common::synthetic_4layer_cost_model();
    let stackup = common::synthetic_4layer_stackup();

    for _ in 0..50 {
        let src = Point::new(rng.gen_range(0.0..50.0), rng.gen_range(0.0..50.0));
        let tgt = Point::new(rng.gen_range(50.0..100.0), rng.gen_range(0.0..50.0));
        let mut obstacles = Vec::new();
        for _ in 0..rng.gen_range(0..10) {
            let cx = rng.gen_range(0.0..100.0);
            let cy = rng.gen_range(0.0..50.0);
            obstacles.push(Obstacle {
                x_min: cx - 1.0,
                y_min: cy - 1.0,
                x_max: cx + 1.0,
                y_max: cy + 1.0,
                net: "X".into(),
                layer: rng.gen_range(0..4),
            });
        }
        let lo = LayeredObstacles::new(obstacles);
        let g = ProductGraph::build(src, tgt, &lo, &stackup, None, &cm, 0.05);
        let goal_layer = rng.gen_range(0..4);
        if let Some(path) = search(&g, 0, 0, 1, goal_layer, &cm, None, 0.0) {
            let h = heuristic(pack(0, 0), 1, goal_layer, &g.nodes, &cm);
            assert!(
                h <= path.g_cost + 1e-6,
                "h={} > g_cost={} (admissibility violated)",
                h,
                path.g_cost,
            );
        }
    }
}
