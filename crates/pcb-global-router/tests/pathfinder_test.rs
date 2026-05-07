use pcb_global_router::{
    pathfinder_route, build_topology, GCellEdgeGrid, NetTopology, PathFinderConfig,
};
use pcb_world::ids::NetId;

fn make_topology(net: &str, pin_pairs: Vec<(f64, f64)>) -> NetTopology {
    let pin_positions: Vec<(f64, f64, u8)> = pin_pairs.iter().map(|(x, y)| (*x, *y, 0)).collect();
    build_topology(NetId::from_str(net), pin_positions, (0.0, 0.0), 1.0)
}

#[test]
fn pathfinder_converges_on_3_nets_with_disjoint_paths() {
    // 5x5 grid, 3 nets that don't conflict.
    let mut grid = GCellEdgeGrid::new(5, 5, 1, 4);
    let topos = vec![
        make_topology("/A", vec![(0.0, 0.0), (4.0, 0.0)]),
        make_topology("/B", vec![(0.0, 2.0), (4.0, 2.0)]),
        make_topology("/C", vec![(0.0, 4.0), (4.0, 4.0)]),
    ];
    let cfg = PathFinderConfig::default();
    let result = pathfinder_route(&mut grid, &topos, &cfg);
    assert!(result.converged, "should converge with disjoint paths");
    assert_eq!(result.final_overflow, 0);
    assert_eq!(result.paths.len(), 3);
}

#[test]
fn pathfinder_halts_when_overcapacity() {
    // 5x5 grid, capacity = 1. 4 nets all want to cross the same 1-wide channel.
    // The router must NOT loop forever.
    let mut grid = GCellEdgeGrid::new(5, 5, 1, 1);
    let topos = vec![
        make_topology("/A", vec![(0.0, 2.0), (4.0, 2.0)]),
        make_topology("/B", vec![(0.0, 2.0), (4.0, 2.0)]),
        make_topology("/C", vec![(0.0, 2.0), (4.0, 2.0)]),
        make_topology("/D", vec![(0.0, 2.0), (4.0, 2.0)]),
    ];
    let cfg = PathFinderConfig {
        max_iters: 5,  // small for the test
        ..Default::default()
    };
    let result = pathfinder_route(&mut grid, &topos, &cfg);
    assert!(result.iters_run <= 5);
    // overflow may or may not be 0 — depends on whether the router can find detours.
    // The point is: no panic, no infinite loop.
    assert!(result.final_overflow != u32::MAX);  // sanity
}

#[test]
fn pathfinder_is_deterministic() {
    let topos = vec![
        make_topology("/A", vec![(0.0, 0.0), (4.0, 0.0), (4.0, 4.0)]),
        make_topology("/B", vec![(0.0, 4.0), (4.0, 4.0)]),
    ];
    let cfg = PathFinderConfig::default();

    let mut g1 = GCellEdgeGrid::new(5, 5, 1, 4);
    let r1 = pathfinder_route(&mut g1, &topos, &cfg);
    let mut g2 = GCellEdgeGrid::new(5, 5, 1, 4);
    let r2 = pathfinder_route(&mut g2, &topos, &cfg);

    // Compare path geometries.
    assert_eq!(r1.paths.len(), r2.paths.len());
    for (a, b) in r1.paths.iter().zip(r2.paths.iter()) {
        assert_eq!(a.net, b.net);
        assert_eq!(a.edge_paths, b.edge_paths);
    }
}
