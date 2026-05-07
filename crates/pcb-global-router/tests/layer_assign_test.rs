use pcb_global_router::{assign_layers, EdgeDir, GCellEdgeGrid, GCellEdgeId, NetPath};
use pcb_world::ids::{GCellCoord, NetId};

fn straight_path(layer: u8, len: u16) -> Vec<GCellCoord> {
    (0..len)
        .map(|x| GCellCoord { layer, x, y: 0 })
        .collect()
}

#[test]
fn layer_assign_no_op_when_no_overflow() {
    let mut grid = GCellEdgeGrid::new(5, 1, 2, 4);
    let mut paths = vec![NetPath {
        net: NetId::from_str("/A"),
        edge_paths: vec![straight_path(0, 5)],
    }];
    // No demand committed; nothing should move.
    assign_layers(&mut grid, &mut paths, &[0, 1]);
    assert_eq!(paths[0].edge_paths[0][0].layer, 0);
}

#[test]
fn layer_assign_moves_path_off_overloaded_layer() {
    // 5-cell path on layer 0. Manually overload layer 0 along this path; layer 1 is empty.
    let mut grid = GCellEdgeGrid::new(5, 1, 2, 4);
    // Pump demand on layer 0 east edges to overflow them.
    for x in 0..4 {
        let edge = GCellEdgeId {
            from: GCellCoord { layer: 0, x, y: 0 },
            dir: EdgeDir::East,
        };
        grid.bump_demand(edge, 0, 100); // way over capacity
    }
    let mut paths = vec![NetPath {
        net: NetId::from_str("/A"),
        edge_paths: vec![straight_path(0, 5)],
    }];
    // Track the path on layer 0 (add to grid).
    for x in 0..4 {
        let edge = GCellEdgeId {
            from: GCellCoord { layer: 0, x, y: 0 },
            dir: EdgeDir::East,
        };
        grid.bump_demand(edge, 0, 1);
    }
    assign_layers(&mut grid, &mut paths, &[0, 1]);
    // Should have moved to layer 1.
    assert_eq!(
        paths[0].edge_paths[0][0].layer, 1,
        "expected layer reassignment from 0 to 1"
    );
}

#[test]
fn layer_assign_is_deterministic() {
    let mut g1 = GCellEdgeGrid::new(5, 1, 2, 4);
    let mut g2 = GCellEdgeGrid::new(5, 1, 2, 4);
    let mut p1 = vec![NetPath {
        net: NetId::from_str("/A"),
        edge_paths: vec![straight_path(0, 5)],
    }];
    let mut p2 = p1.clone();
    assign_layers(&mut g1, &mut p1, &[0, 1]);
    assign_layers(&mut g2, &mut p2, &[0, 1]);
    // Check that both assignments resulted in the same layer.
    assert_eq!(p1[0].edge_paths[0][0].layer, p2[0].edge_paths[0][0].layer);
}

#[test]
fn layer_assign_picks_least_loaded_layer() {
    // Set up a path on layer 0 with moderate overflow.
    // Layer 1 has less overflow, layer 2 has even less.
    let mut grid = GCellEdgeGrid::new(5, 1, 3, 4);

    // Load layer 0 edges with 3 units over capacity (capacity=4, demand=7).
    for x in 0..4 {
        let edge = GCellEdgeId {
            from: GCellCoord { layer: 0, x, y: 0 },
            dir: EdgeDir::East,
        };
        grid.bump_demand(edge, 0, 7);
    }

    // Load layer 1 edges with 1 unit over capacity (capacity=4, demand=5).
    for x in 0..4 {
        let edge = GCellEdgeId {
            from: GCellCoord { layer: 1, x, y: 0 },
            dir: EdgeDir::East,
        };
        grid.bump_demand(edge, 1, 5);
    }

    // Leave layer 2 empty.

    let mut paths = vec![NetPath {
        net: NetId::from_str("/A"),
        edge_paths: vec![straight_path(0, 5)],
    }];

    // Commit the path on layer 0.
    for x in 0..4 {
        let edge = GCellEdgeId {
            from: GCellCoord { layer: 0, x, y: 0 },
            dir: EdgeDir::East,
        };
        grid.bump_demand(edge, 0, 1);
    }

    assign_layers(&mut grid, &mut paths, &[0, 1, 2]);

    // Should move to layer 2 (no overflow).
    assert_eq!(
        paths[0].edge_paths[0][0].layer, 2,
        "expected path to move to least-loaded layer 2"
    );
}

#[test]
fn layer_assign_updates_grid_demand() {
    let mut grid = GCellEdgeGrid::new(5, 1, 2, 4);

    // Overload layer 0.
    for x in 0..4 {
        let edge = GCellEdgeId {
            from: GCellCoord { layer: 0, x, y: 0 },
            dir: EdgeDir::East,
        };
        grid.bump_demand(edge, 0, 100);
    }

    let mut paths = vec![NetPath {
        net: NetId::from_str("/A"),
        edge_paths: vec![straight_path(0, 5)],
    }];

    // Commit the path on layer 0.
    for x in 0..4 {
        let edge = GCellEdgeId {
            from: GCellCoord { layer: 0, x, y: 0 },
            dir: EdgeDir::East,
        };
        grid.bump_demand(edge, 0, 1);
    }

    // Record demand before assignment.
    let layer0_demand_before = grid
        .get(
            GCellEdgeId {
                from: GCellCoord { layer: 0, x: 0, y: 0 },
                dir: EdgeDir::East,
            },
            0,
        )
        .unwrap()
        .demand;
    let layer1_demand_before = grid
        .get(
            GCellEdgeId {
                from: GCellCoord { layer: 1, x: 0, y: 0 },
                dir: EdgeDir::East,
            },
            1,
        )
        .unwrap()
        .demand;

    assign_layers(&mut grid, &mut paths, &[0, 1]);

    // Check that demand was decremented on layer 0 and incremented on layer 1.
    let layer0_demand_after = grid
        .get(
            GCellEdgeId {
                from: GCellCoord { layer: 0, x: 0, y: 0 },
                dir: EdgeDir::East,
            },
            0,
        )
        .unwrap()
        .demand;
    let layer1_demand_after = grid
        .get(
            GCellEdgeId {
                from: GCellCoord { layer: 1, x: 0, y: 0 },
                dir: EdgeDir::East,
            },
            1,
        )
        .unwrap()
        .demand;

    // Layer 0 demand should have decreased by the path length.
    assert_eq!(layer0_demand_after, layer0_demand_before - 1);

    // Layer 1 demand should have increased by the path length.
    assert_eq!(layer1_demand_after, layer1_demand_before + 1);
}

#[test]
fn layer_assign_skips_empty_paths() {
    let mut grid = GCellEdgeGrid::new(5, 1, 2, 4);
    let mut paths = vec![NetPath {
        net: NetId::from_str("/A"),
        edge_paths: vec![vec![]],
    }];
    // Should not panic or crash.
    assign_layers(&mut grid, &mut paths, &[0, 1]);
}

#[test]
fn layer_assign_multiple_paths_in_net() {
    let mut grid = GCellEdgeGrid::new(5, 1, 2, 4);

    // Overload layer 0.
    for x in 0..4 {
        let edge = GCellEdgeId {
            from: GCellCoord { layer: 0, x, y: 0 },
            dir: EdgeDir::East,
        };
        grid.bump_demand(edge, 0, 100);
    }

    // Create a net with two edge_paths.
    let mut paths = vec![NetPath {
        net: NetId::from_str("/A"),
        edge_paths: vec![straight_path(0, 5), straight_path(0, 3)],
    }];

    // Commit both paths on layer 0.
    for x in 0..4 {
        let edge = GCellEdgeId {
            from: GCellCoord { layer: 0, x, y: 0 },
            dir: EdgeDir::East,
        };
        grid.bump_demand(edge, 0, 2);
    }

    assign_layers(&mut grid, &mut paths, &[0, 1]);

    // Both paths should move to layer 1.
    assert_eq!(paths[0].edge_paths[0][0].layer, 1);
    assert_eq!(paths[0].edge_paths[1][0].layer, 1);
}
