use pcb_global_router::{maze_route, GCellEdgeGrid};
use pcb_global_router::{EdgeDir, GCellEdgeId};
use pcb_world::ids::GCellCoord;

#[test]
fn maze_finds_straight_path_unobstructed() {
    let g = GCellEdgeGrid::new(5, 5, 1, 4);
    let path = maze_route(
        &g,
        GCellCoord {
            layer: 0,
            x: 0,
            y: 0,
        },
        GCellCoord {
            layer: 0,
            x: 4,
            y: 0,
        },
        |_, _| 1.0,
    )
    .expect("path exists");
    assert_eq!(path.first().unwrap().x, 0);
    assert_eq!(path.last().unwrap().x, 4);
    assert_eq!(path.len(), 5);
}

#[test]
fn maze_routes_around_high_cost_edge() {
    let g = GCellEdgeGrid::new(5, 5, 1, 4);
    let blocker = GCellEdgeId {
        from: GCellCoord {
            layer: 0,
            x: 2,
            y: 0,
        },
        dir: EdgeDir::East,
    };
    let path = maze_route(
        &g,
        GCellCoord {
            layer: 0,
            x: 0,
            y: 0,
        },
        GCellCoord {
            layer: 0,
            x: 4,
            y: 0,
        },
        |edge, _| {
            if edge == blocker {
                1000.0
            } else {
                1.0
            }
        },
    )
    .expect("path exists");
    // Must detour — touches a cell with y > 0.
    assert!(
        path.iter().any(|c| c.y > 0),
        "expected detour, got {:?}",
        path
    );
}

#[test]
fn maze_returns_none_when_layers_differ() {
    let g = GCellEdgeGrid::new(5, 5, 2, 4);
    let path = maze_route(
        &g,
        GCellCoord {
            layer: 0,
            x: 0,
            y: 0,
        },
        GCellCoord {
            layer: 1,
            x: 0,
            y: 0,
        },
        |_, _| 1.0,
    );
    assert!(path.is_none());
}

#[test]
fn maze_start_equals_end_returns_single_cell() {
    let g = GCellEdgeGrid::new(5, 5, 1, 4);
    let c = GCellCoord {
        layer: 0,
        x: 2,
        y: 2,
    };
    let path = maze_route(&g, c, c, |_, _| 1.0).unwrap();
    assert_eq!(path, vec![c]);
}

#[test]
fn maze_is_deterministic() {
    let g = GCellEdgeGrid::new(5, 5, 1, 4);
    let p1 = maze_route(
        &g,
        GCellCoord {
            layer: 0,
            x: 0,
            y: 0,
        },
        GCellCoord {
            layer: 0,
            x: 4,
            y: 4,
        },
        |_, _| 1.0,
    )
    .unwrap();
    let p2 = maze_route(
        &g,
        GCellCoord {
            layer: 0,
            x: 0,
            y: 0,
        },
        GCellCoord {
            layer: 0,
            x: 4,
            y: 4,
        },
        |_, _| 1.0,
    )
    .unwrap();
    assert_eq!(p1, p2);
}
