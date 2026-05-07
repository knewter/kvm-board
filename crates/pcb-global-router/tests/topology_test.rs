use pcb_global_router::build_topology;
use pcb_world::ids::NetId;

#[test]
fn topology_two_pin_net_has_one_mst_edge() {
    let topo = build_topology(
        NetId::from_str("/A"),
        vec![(0.0, 0.0, 0), (10.0, 0.0, 0)],
        (0.0, 0.0),
        1.0,
    );
    assert_eq!(topo.pins.len(), 2);
    assert_eq!(topo.mst_edges.len(), 1);
    // Pin grid coords: (0, 0) and (10, 0).
    assert_eq!(topo.pins[0].x, 0);
    assert_eq!(topo.pins[1].x, 10);
}

#[test]
fn topology_three_pin_net_has_two_mst_edges() {
    let topo = build_topology(
        NetId::from_str("/A"),
        vec![(0.0, 0.0, 0), (5.0, 0.0, 0), (10.0, 0.0, 0)],
        (0.0, 0.0),
        1.0,
    );
    assert_eq!(topo.pins.len(), 3);
    assert_eq!(topo.mst_edges.len(), 2);
    // Optimal MST: (0)-(1) and (1)-(2), each Manhattan distance 5.
    let total_cost: i32 = topo
        .mst_edges
        .iter()
        .map(|(a, b)| {
            let pa = topo.pins[*a];
            let pb = topo.pins[*b];
            (pa.x as i32 - pb.x as i32).abs() + (pa.y as i32 - pb.y as i32).abs()
        })
        .sum();
    assert_eq!(total_cost, 10);
}

#[test]
fn topology_one_pin_net_has_no_edges() {
    let topo = build_topology(
        NetId::from_str("/A"),
        vec![(5.0, 5.0, 0)],
        (0.0, 0.0),
        1.0,
    );
    assert_eq!(topo.pins.len(), 1);
    assert_eq!(topo.mst_edges.len(), 0);
}

#[test]
fn topology_is_deterministic() {
    let a = build_topology(
        NetId::from_str("/A"),
        vec![(0.0, 0.0, 0), (5.0, 0.0, 0), (10.0, 0.0, 0), (5.0, 5.0, 0)],
        (0.0, 0.0),
        1.0,
    );
    let b = build_topology(
        NetId::from_str("/A"),
        vec![(5.0, 5.0, 0), (10.0, 0.0, 0), (0.0, 0.0, 0), (5.0, 0.0, 0)],
        (0.0, 0.0),
        1.0,
    );
    assert_eq!(a.pins, b.pins); // sorted
    assert_eq!(a.mst_edges, b.mst_edges); // also sorted
}

#[test]
fn topology_mst_minimizes_total_distance() {
    // 4 pins at corners of a 10×10 square. MST should be 3 edges each of length 10.
    let topo = build_topology(
        NetId::from_str("/A"),
        vec![(0.0, 0.0, 0), (10.0, 0.0, 0), (0.0, 10.0, 0), (10.0, 10.0, 0)],
        (0.0, 0.0),
        1.0,
    );
    assert_eq!(topo.mst_edges.len(), 3);
    let total_cost: i32 = topo
        .mst_edges
        .iter()
        .map(|(a, b)| {
            let pa = topo.pins[*a];
            let pb = topo.pins[*b];
            (pa.x as i32 - pb.x as i32).abs() + (pa.y as i32 - pb.y as i32).abs()
        })
        .sum();
    assert_eq!(total_cost, 30, "expected 3 edges of length 10");
}
