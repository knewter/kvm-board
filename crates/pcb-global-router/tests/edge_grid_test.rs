use pcb_global_router::{EdgeDir, GCellEdgeGrid, GCellEdgeId};
use pcb_world::ids::GCellCoord;

#[test]
fn edge_grid_round_trips_demand() {
    let mut g = GCellEdgeGrid::new(5, 5, 1, 4);
    let e = GCellEdgeId {
        from: GCellCoord {
            layer: 0,
            x: 2,
            y: 2,
        },
        dir: EdgeDir::East,
    };
    g.bump_demand(e, 0, 3);
    assert_eq!(g.get(e, 0).unwrap().demand, 3);
}

#[test]
fn edge_grid_iter_overflowed_returns_only_over_capacity() {
    let mut g = GCellEdgeGrid::new(3, 3, 1, 1);
    let e_over = GCellEdgeId {
        from: GCellCoord {
            layer: 0,
            x: 0,
            y: 0,
        },
        dir: EdgeDir::East,
    };
    let e_under = GCellEdgeId {
        from: GCellCoord {
            layer: 0,
            x: 1,
            y: 0,
        },
        dir: EdgeDir::East,
    };
    g.bump_demand(e_over, 0, 5); // overflow (demand 5 > capacity 1)
    g.bump_demand(e_under, 0, 1); // not overflowed (demand 1 == capacity 1)
    let v: Vec<_> = g.iter_overflowed().collect();
    assert_eq!(v.len(), 1);
    assert_eq!(v[0].0, e_over);
}

#[test]
fn edge_grid_history_bumps_accumulate() {
    let mut g = GCellEdgeGrid::new(3, 3, 1, 1);
    let e = GCellEdgeId {
        from: GCellCoord {
            layer: 0,
            x: 0,
            y: 0,
        },
        dir: EdgeDir::East,
    };
    g.bump_history(e, 0, 0.5);
    g.bump_history(e, 0, 0.25);
    assert!((g.get(e, 0).unwrap().history - 0.75).abs() < 1e-9);
}

#[test]
fn edge_grid_oob_get_returns_none() {
    let g = GCellEdgeGrid::new(3, 3, 1, 1);
    let oob = GCellEdgeId {
        from: GCellCoord {
            layer: 0,
            x: 99,
            y: 99,
        },
        dir: EdgeDir::East,
    };
    assert!(g.get(oob, 0).is_none());
}

#[test]
fn edge_grid_demand_clamps_at_zero() {
    let mut g = GCellEdgeGrid::new(3, 3, 1, 1);
    let e = GCellEdgeId {
        from: GCellCoord {
            layer: 0,
            x: 0,
            y: 0,
        },
        dir: EdgeDir::East,
    };
    g.bump_demand(e, 0, -5);
    assert_eq!(g.get(e, 0).unwrap().demand, 0);
}
