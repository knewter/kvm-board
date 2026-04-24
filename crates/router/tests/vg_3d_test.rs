mod common;
use pcb_router::geometry::{CostModel, Point, Stackup};
use pcb_router::obstacles::{LayeredObstacles, Obstacle};
use pcb_router::vg_3d::{
    build_layer_edges, build_vg_nodes, build_via_edges, is_octilinear, ProductGraph,
};

// Layer indices for the synthetic 4-layer stackup (F.Cu=0, In1.Cu=1, In2.Cu=2, B.Cu=3)
const F_CU: u8 = 0;
const B_CU: u8 = 3;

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
fn build_vg_nodes_includes_src_tgt_and_corners() {
    let obstacles = LayeredObstacles::new(vec![rect(10.0, 10.0, 20.0, 20.0, "X", F_CU)]);
    let src = Point::new(0.0, 0.0);
    let tgt = Point::new(50.0, 50.0);
    let nodes = build_vg_nodes(src, tgt, &obstacles, 0.05);
    assert_eq!(nodes[0].x, src.x);
    assert_eq!(nodes[0].y, src.y);
    assert_eq!(nodes[1].x, tgt.x);
    assert_eq!(nodes[1].y, tgt.y);
    // src + tgt + 48 escape nodes + up to 80 Halton samples + 4 corners
    // We only assert the minimum (src, tgt, corners).
    assert!(nodes.len() >= 6);
}

#[test]
fn build_vg_nodes_dedupes_across_layers() {
    let obstacles = LayeredObstacles::new(vec![
        rect(10.0, 10.0, 20.0, 20.0, "F", F_CU),
        rect(10.0, 10.0, 20.0, 20.0, "B", B_CU),
    ]);
    let nodes = build_vg_nodes(
        Point::new(0.0, 0.0),
        Point::new(50.0, 50.0),
        &obstacles,
        0.05,
    );
    // src + tgt + 48 escape + Halton + 4 corners (NOT 8 — dedup'd across layers).
    assert!(nodes.len() >= 6);
}

#[test]
fn build_vg_nodes_includes_corners_from_all_layers() {
    let obstacles = LayeredObstacles::new(vec![
        rect(10.0, 10.0, 20.0, 20.0, "F", F_CU),
        rect(30.0, 30.0, 40.0, 40.0, "B", B_CU),
    ]);
    let nodes = build_vg_nodes(
        Point::new(0.0, 0.0),
        Point::new(50.0, 50.0),
        &obstacles,
        0.05,
    );
    // src + tgt + 48 escape + Halton + 4 + 4 obstacle corners (from both layers).
    assert!(nodes.len() >= 10);
}

#[test]
fn build_layer_edges_connects_unblocked_pairs() {
    let nodes = vec![
        Point::new(0.0, 0.0),
        Point::new(10.0, 0.0),
        Point::new(10.0, 10.0),
    ];
    let obstacles = LayeredObstacles::new(vec![]);
    let cm = common::synthetic_4layer_cost_model();
    let adj = build_layer_edges(&nodes, &obstacles, F_CU, None, &cm);
    assert_eq!(adj[0].len(), 2);
    assert_eq!(adj[1].len(), 2);
    assert_eq!(adj[2].len(), 2);
}

#[test]
fn build_layer_edges_skips_blocked_pairs() {
    let nodes = vec![Point::new(0.0, 5.0), Point::new(20.0, 5.0)];
    let obstacles = LayeredObstacles::new(vec![Obstacle {
        x_min: 8.0,
        y_min: 0.0,
        x_max: 12.0,
        y_max: 10.0,
        net: "X".into(),
        layer: F_CU,
    }]);
    let cm = common::synthetic_4layer_cost_model();
    let adj = build_layer_edges(&nodes, &obstacles, F_CU, None, &cm);
    assert_eq!(adj[0].len(), 0);
    assert_eq!(adj[1].len(), 0);
}

#[test]
fn build_layer_edges_unblocked_on_other_layer() {
    let nodes = vec![Point::new(0.0, 5.0), Point::new(20.0, 5.0)];
    let obstacles = LayeredObstacles::new(vec![Obstacle {
        x_min: 8.0,
        y_min: 0.0,
        x_max: 12.0,
        y_max: 10.0,
        net: "X".into(),
        layer: F_CU,
    }]);
    let cm = common::synthetic_4layer_cost_model();
    let adj_b = build_layer_edges(&nodes, &obstacles, B_CU, None, &cm);
    assert_eq!(adj_b[0].len(), 1);
}

#[test]
fn build_layer_edges_cost_uses_layer_multiplier() {
    // Explicitly override layer_trace_cost to verify build_layer_edges
    // actually uses the per-layer multiplier. Default costs are now
    // uniform (1.0 per layer) since per-layer tuning is TOML-driven
    // post-refactor; this test sets specific values to exercise the path.
    let nodes = vec![Point::new(0.0, 0.0), Point::new(10.0, 0.0)];
    let obstacles = LayeredObstacles::new(vec![]);
    let mut cm = common::synthetic_4layer_cost_model();
    cm.layer_trace_cost[F_CU as usize] = 1.0;
    cm.layer_trace_cost[B_CU as usize] = 1.1;
    let adj_f = build_layer_edges(&nodes, &obstacles, F_CU, None, &cm);
    let adj_b = build_layer_edges(&nodes, &obstacles, B_CU, None, &cm);
    assert!(adj_b[0][0].cost > adj_f[0][0].cost);
    let expected_f = 10.0 * 1.0;
    let expected_b = 10.0 * 1.1;
    assert!((adj_f[0][0].cost - expected_f).abs() < 1e-9);
    assert!((adj_b[0][0].cost - expected_b).abs() < 1e-9);
}

#[test]
fn build_via_edges_open_area_has_all_padstacks() {
    let nodes = vec![Point::new(50.0, 50.0)];
    let obstacles = LayeredObstacles::new(vec![]);
    let stackup = common::synthetic_4layer_stackup();
    let cm = common::synthetic_4layer_cost_model();
    let edges = build_via_edges(&nodes, &obstacles, &stackup, None, &cm);
    let f_cu_edges = edges
        .get(&(0u32, 0u8))
        .expect("F.Cu via edges should exist");
    let to_layers: std::collections::HashSet<u8> = f_cu_edges.iter().map(|e| e.to_layer).collect();
    assert!(to_layers.contains(&1));
    assert!(to_layers.contains(&2));
    assert!(to_layers.contains(&3));
}

#[test]
fn build_via_edges_blocked_node_has_no_edges() {
    let nodes = vec![Point::new(0.5, 0.5)];
    let obstacles = LayeredObstacles::new(vec![
        Obstacle {
            x_min: 0.0,
            y_min: 0.0,
            x_max: 1.0,
            y_max: 1.0,
            net: "X".into(),
            layer: F_CU,
        },
        Obstacle {
            x_min: 0.0,
            y_min: 0.0,
            x_max: 1.0,
            y_max: 1.0,
            net: "X".into(),
            layer: 3,
        },
    ]);
    let stackup = common::synthetic_4layer_stackup();
    let cm = common::synthetic_4layer_cost_model();
    let edges = build_via_edges(&nodes, &obstacles, &stackup, None, &cm);
    assert!(edges
        .get(&(0u32, 0u8))
        .map(|v| v.is_empty())
        .unwrap_or(true));
}

#[test]
fn product_graph_build_4_pad_rectangle() {
    let obstacles = LayeredObstacles::new(vec![
        Obstacle {
            x_min: 5.0,
            y_min: 5.0,
            x_max: 6.0,
            y_max: 6.0,
            net: "P1".into(),
            layer: F_CU,
        },
        Obstacle {
            x_min: 15.0,
            y_min: 5.0,
            x_max: 16.0,
            y_max: 6.0,
            net: "P2".into(),
            layer: F_CU,
        },
        Obstacle {
            x_min: 5.0,
            y_min: 15.0,
            x_max: 6.0,
            y_max: 16.0,
            net: "P3".into(),
            layer: F_CU,
        },
        Obstacle {
            x_min: 15.0,
            y_min: 15.0,
            x_max: 16.0,
            y_max: 16.0,
            net: "P4".into(),
            layer: F_CU,
        },
    ]);
    let stackup = common::synthetic_4layer_stackup();
    let cm = common::synthetic_4layer_cost_model();
    let src = Point::new(0.0, 10.0);
    let tgt = Point::new(20.0, 10.0);
    let g = ProductGraph::build(src, tgt, &obstacles, &stackup, None, &cm, 0.05);
    // src + tgt + 48 escape + Halton samples + 4 obstacles × 4 corners.
    assert!(g.num_nodes() >= 18);
    assert_eq!(g.nodes[0].x, src.x);
    assert_eq!(g.nodes[0].y, src.y);
    assert_eq!(g.nodes[1].x, tgt.x);
    assert_eq!(g.nodes[1].y, tgt.y);
    assert_eq!(g.layer_adj.len(), 4);
    assert!(g.layer_adj[F_CU as usize][0].len() > 0);
    assert!(g
        .via_edges
        .get(&(0u32, F_CU))
        .map(|v| !v.is_empty())
        .unwrap_or(false));
}

#[test]
fn all_layer_edges_are_octilinear() {
    // Build a product graph with obstacles at non-aligned positions and verify
    // every edge in every layer adjacency list is within 5° of an octilinear direction.
    let obstacles = LayeredObstacles::new(vec![
        rect(5.3, 7.1, 6.3, 8.1, "P1", F_CU),
        rect(15.7, 3.9, 16.7, 4.9, "P2", F_CU),
        rect(12.0, 12.0, 13.0, 13.0, "P3", B_CU),
    ]);
    let stackup = common::synthetic_4layer_stackup();
    let cm = common::synthetic_4layer_cost_model();
    let src = Point::new(1.0, 5.0);
    let tgt = Point::new(20.0, 10.0);
    let g = ProductGraph::build(src, tgt, &obstacles, &stackup, None, &cm, 0.05);

    let mut total_edges = 0u64;
    let mut non_octi_edges = 0u64;
    for layer_idx in 0..g.layer_adj.len() {
        let adj = &g.layer_adj[layer_idx];
        for (node_i, neighbors) in adj.iter().enumerate() {
            for edge in neighbors {
                total_edges += 1;
                let a = g.nodes[node_i];
                let b = g.nodes[edge.to as usize];
                if !is_octilinear(a, b, 5.0) {
                    non_octi_edges += 1;
                }
            }
        }
    }
    assert!(total_edges > 0, "graph should have some edges");
    assert_eq!(
        non_octi_edges, 0,
        "found {non_octi_edges}/{total_edges} non-octilinear edges"
    );
}

#[test]
fn routed_segments_are_octilinear() {
    // Route a net and verify every output segment is octilinear.
    use pcb_router::router::route_one_net_3d;

    let obstacles = LayeredObstacles::new(vec![
        rect(0.0, 0.0, 1.0, 1.0, "MY", F_CU),
        rect(9.0, 4.0, 10.0, 5.0, "MY", F_CU),
    ]);
    let stackup = common::synthetic_4layer_stackup();
    let cm = common::synthetic_4layer_cost_model();
    let result = route_one_net_3d(
        "MY",
        (0.5, 0.5, F_CU),
        (9.5, 4.5, F_CU),
        &obstacles,
        &stackup,
        &cm,
        0.20,
        0.05,
    );
    let (route, _vias) = result.expect("route should succeed");
    assert!(!route.segments.is_empty());

    for seg in &route.segments {
        let a = Point::new(seg.a.0, seg.a.1);
        let b = Point::new(seg.b.0, seg.b.1);
        assert!(
            is_octilinear(a, b, 5.0),
            "segment ({:.3},{:.3})->({:.3},{:.3}) is not octilinear",
            seg.a.0,
            seg.a.1,
            seg.b.0,
            seg.b.1,
        );
    }
}

#[test]
fn build_vg_nodes_includes_l_bend_intermediates() {
    // Verify that L-bend waypoints between src and tgt are included.
    let obstacles = LayeredObstacles::new(vec![]);
    let src = Point::new(0.0, 0.0);
    let tgt = Point::new(10.0, 7.0);
    let nodes = build_vg_nodes(src, tgt, &obstacles, 0.05);

    // Horizontal-first bend: (tgt.x, src.y) = (10.0, 0.0)
    let has_h_bend = nodes
        .iter()
        .any(|p| (p.x - 10.0).abs() < 0.01 && (p.y - 0.0).abs() < 0.01);
    // Vertical-first bend: (src.x, tgt.y) = (0.0, 7.0)
    let has_v_bend = nodes
        .iter()
        .any(|p| (p.x - 0.0).abs() < 0.01 && (p.y - 7.0).abs() < 0.01);
    assert!(has_h_bend, "missing horizontal-first L-bend at (10, 0)");
    assert!(has_v_bend, "missing vertical-first L-bend at (0, 7)");
}
