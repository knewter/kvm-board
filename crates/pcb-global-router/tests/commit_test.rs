use pcb_global_router::{commit_global_routes, CommitConfig, GCellEdgeGrid, NetPath};
use pcb_world::{SpatialWorld, WorldObject, CommitState, Stage};
use pcb_world::ids::{GCellCoord, NetId};

fn straight_path(layer: u8, len: u16) -> Vec<GCellCoord> {
    (0..len)
        .map(|x| GCellCoord { layer, x, y: 0 })
        .collect()
}

#[test]
fn commit_writes_provisional_tracks_per_path_segment() {
    let mut world = SpatialWorld::new();
    world.init_gcell_grid(5, 5, 1, 1.0, (0.0, 0.0));
    let grid = GCellEdgeGrid::new(5, 5, 1, 4);
    let paths = vec![NetPath {
        net: NetId::from_str("/A"),
        edge_paths: vec![straight_path(0, 5)],
    }];
    let cfg = CommitConfig {
        grid_origin: (0.0, 0.0),
        pitch_mm: 1.0,
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string()],
        track_width: 0.15,
    };
    commit_global_routes(&mut world, &paths, &grid, &cfg);

    let n_tracks = world
        .iter()
        .filter(|(_, e)| {
            matches!(&e.object, WorldObject::Track { .. })
                && matches!(e.source, Stage::GlobalRoute)
                && matches!(e.commit, CommitState::Provisional)
        })
        .count();
    // 5-cell path = 4 segments.
    assert_eq!(n_tracks, 4);
}

#[test]
fn commit_bumps_per_cell_demand() {
    let mut world = SpatialWorld::new();
    world.init_gcell_grid(5, 5, 1, 1.0, (0.0, 0.0));
    let grid = GCellEdgeGrid::new(5, 5, 1, 4);
    let paths = vec![NetPath {
        net: NetId::from_str("/A"),
        edge_paths: vec![straight_path(0, 5)],
    }];
    let cfg = CommitConfig {
        grid_origin: (0.0, 0.0),
        pitch_mm: 1.0,
        layer_names: vec!["F.Cu".to_string()],
        track_width: 0.15,
    };
    commit_global_routes(&mut world, &paths, &grid, &cfg);
    // Each of 5 cells touched once → demand=1 per cell.
    let s = world
        .gcell_grid()
        .get(GCellCoord { layer: 0, x: 2, y: 0 })
        .unwrap();
    assert_eq!(s.demand, 1);
}

#[test]
fn commit_no_op_for_empty_paths() {
    let mut world = SpatialWorld::new();
    world.init_gcell_grid(5, 5, 1, 1.0, (0.0, 0.0));
    let grid = GCellEdgeGrid::new(5, 5, 1, 4);
    let paths: Vec<NetPath> = vec![];
    let cfg = CommitConfig {
        grid_origin: (0.0, 0.0),
        pitch_mm: 1.0,
        layer_names: vec!["F.Cu".to_string()],
        track_width: 0.15,
    };
    commit_global_routes(&mut world, &paths, &grid, &cfg);
    let n_tracks = world.iter().count();
    assert_eq!(n_tracks, 0);
}
