use pcb_world::query::{query_edge_slack, query_edge_sdf, query_gcell, query_pad_access, query_segment, query_via, PadAccess, SegmentHit, ViaHit};
use pcb_world::{
    CommitState, GCellCoord, GCellState, NetId, Owner, PadId, PadShape, RefDes, SegmentId, SpatialWorld, Stage, WorldObject,
};

#[test]
fn segment_query_finds_intersecting_track_on_same_layer() {
    let mut world = SpatialWorld::new();
    world.insert(
        WorldObject::Track {
            net: NetId::from_str("A"),
            layer: "F.Cu".to_string(),
            polyline: vec![(0.0, 0.0), (10.0, 0.0)],
            width: 0.2,
        },
        Owner::Net(NetId::from_str("A")),
        Stage::DetailedRoute,
        CommitState::Committed,
    );
    let hits = query_segment(&world, ((5.0, -1.0), (5.0, 1.0)), &"F.Cu".to_string(), 0.05);
    assert!(hits.iter().any(|h| matches!(h, SegmentHit::Track { .. })));
}

#[test]
fn segment_query_ignores_other_layers() {
    let mut world = SpatialWorld::new();
    world.insert(
        WorldObject::Track {
            net: NetId::from_str("A"),
            layer: "B.Cu".to_string(),
            polyline: vec![(0.0, 0.0), (10.0, 0.0)],
            width: 0.2,
        },
        Owner::Net(NetId::from_str("A")),
        Stage::DetailedRoute,
        CommitState::Committed,
    );
    let hits = query_segment(&world, ((5.0, -1.0), (5.0, 1.0)), &"F.Cu".to_string(), 0.05);
    assert!(hits.is_empty());
}

#[test]
fn via_query_finds_overlapping_via_on_overlapping_span() {
    let mut world = SpatialWorld::new();
    world.insert(
        WorldObject::Via {
            net: NetId::from_str("A"),
            span: ("F.Cu".to_string(), "B.Cu".to_string()),
            pos: (1.0, 1.0),
            padstack_id: "v0.45".to_string(),
            drilled_pad: None,
        },
        Owner::Net(NetId::from_str("A")),
        Stage::DetailedRoute,
        CommitState::Committed,
    );
    let hits = query_via(
        &world,
        ("F.Cu".to_string(), "In1.Cu".to_string()),
        (1.0, 1.0),
        0.30,
    );
    assert!(hits.iter().any(|h| matches!(h, ViaHit::Via { .. })));
}

#[test]
fn via_query_ignores_far_via() {
    let mut world = SpatialWorld::new();
    world.insert(
        WorldObject::Via {
            net: NetId::from_str("A"),
            span: ("F.Cu".to_string(), "B.Cu".to_string()),
            pos: (5.0, 5.0),
            padstack_id: "v0.45".to_string(),
            drilled_pad: None,
        },
        Owner::Net(NetId::from_str("A")),
        Stage::DetailedRoute,
        CommitState::Committed,
    );
    let hits = query_via(
        &world,
        ("F.Cu".to_string(), "B.Cu".to_string()),
        (1.0, 1.0),
        0.30,
    );
    assert!(hits.is_empty());
}

#[test]
fn pad_access_reports_legal_directions() {
    let mut world = SpatialWorld::new();
    let pad_id = PadId {
        component: RefDes::from_str("U5"),
        pad_name: "A1".to_string(),
    };
    world.insert(
        WorldObject::Pad {
            component: pad_id.component.clone(),
            name: pad_id.pad_name.clone(),
            net: Some(NetId::from_str("A")),
            layer_set: vec!["F.Cu".to_string()],
            shape: PadShape::Round { d: 0.25 },
            plane_drop_layer: None,
        },
        Owner::Component(pad_id.component.clone()),
        Stage::Place,
        CommitState::Committed,
    );
    // No obstacles: all 8 directions feasible.
    let access: PadAccess = query_pad_access(&world, &pad_id, (0.0, 0.0), &"F.Cu".to_string());
    assert_eq!(access.legal_escape_dirs.len(), 8);
}

#[test]
fn edge_sdf_negative_outside_positive_inside() {
    use geo_types::{Coord, LineString, Polygon};
    let outer = LineString(vec![
        Coord { x: 0.0, y: 0.0 },
        Coord { x: 100.0, y: 0.0 },
        Coord { x: 100.0, y: 80.0 },
        Coord { x: 0.0, y: 80.0 },
        Coord { x: 0.0, y: 0.0 },
    ]);
    let poly = Polygon::new(outer, vec![]);
    let mut world = SpatialWorld::new();
    world.set_board_edge(poly);

    assert!(query_edge_sdf(&world, (50.0, 40.0)) > 0.0); // inside
    assert!(query_edge_sdf(&world, (-1.0, 40.0)) < 0.0); // outside
}

#[test]
fn edge_slack_reports_per_segment() {
    use geo_types::{Coord, LineString, Polygon};
    let outer = LineString(vec![
        Coord { x: 0.0, y: 0.0 },
        Coord { x: 100.0, y: 0.0 },
        Coord { x: 100.0, y: 80.0 },
        Coord { x: 0.0, y: 80.0 },
        Coord { x: 0.0, y: 0.0 },
    ]);
    let poly = Polygon::new(outer, vec![]);
    let mut world = SpatialWorld::new();
    world.set_board_edge(poly);
    world.insert(
        WorldObject::Track {
            net: NetId::from_str("A"),
            layer: "F.Cu".to_string(),
            polyline: vec![(50.0, 78.0), (60.0, 78.0)],
            width: 0.2,
        },
        Owner::Net(NetId::from_str("A")),
        Stage::DetailedRoute,
        CommitState::Committed,
    );

    let slacks: Vec<(SegmentId, f64)> = query_edge_slack(&world);
    // 4 edge segments — bottom, right, top, left
    assert_eq!(slacks.len(), 4);
    let min = slacks
        .iter()
        .min_by(|a, b| a.1.partial_cmp(&b.1).unwrap())
        .unwrap();
    assert!(min.1 < 5.0);
}

#[test]
fn gcell_demand_and_history_track() {
    let mut world = SpatialWorld::new();
    world.init_gcell_grid(10, 8, 1, 1.0);
    let coord = GCellCoord { layer: 0, x: 3, y: 5 };

    world.gcell_bump_demand(coord, 2);
    world.gcell_bump_history(coord, 0.5);

    let s: GCellState = query_gcell(&world, coord).unwrap();
    assert_eq!(s.demand, 2);
    assert!((s.history - 0.5).abs() < 1e-9);
    assert!(s.capacity > 0);
}
