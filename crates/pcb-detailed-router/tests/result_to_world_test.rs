use pcb_detailed_router::apply_result_to_world;
use pcb_router::routing_types::{RouteResult, RoutingResult, ViaResult};
use pcb_world::{NetId, SpatialWorld, Stage, WorldObject};

fn empty_result() -> RoutingResult {
    RoutingResult {
        routes: vec![],
        vias: vec![],
        failed: vec![],
        iterations: 0,
        fragment_index: Default::default(),
        event_records: vec![],
        blocker_oracle: Default::default(),
        swapped_pairs: vec![],
        rescue_budget_hits: vec![],
    }
}

#[test]
fn apply_result_writes_tracks_and_vias() {
    let mut world = SpatialWorld::new();
    let mut result = empty_result();
    result.routes.push(RouteResult {
        net_name: "/A".to_string(),
        points: vec![(0.0, 0.0), (10.0, 0.0)],
        layer: "F.Cu".to_string(),
        width: 0.15,
    });
    result.vias.push(ViaResult {
        net_name: "/A".to_string(),
        x: 5.0,
        y: 0.0,
        diameter: 0.45,
        drill: 0.2,
        layers: ("F.Cu".to_string(), "B.Cu".to_string()),
    });

    apply_result_to_world(&mut world, &result);

    let n_tracks = world
        .iter()
        .filter(|(_, e)| {
            matches!(&e.object, WorldObject::Track { .. })
                && matches!(e.source, Stage::DetailedRoute)
        })
        .count();
    let n_vias = world
        .iter()
        .filter(|(_, e)| {
            matches!(&e.object, WorldObject::Via { .. })
                && matches!(e.source, Stage::DetailedRoute)
        })
        .count();
    assert_eq!(n_tracks, 1);
    assert_eq!(n_vias, 1);
}

#[test]
fn apply_result_preserves_track_geometry() {
    let mut world = SpatialWorld::new();
    let mut result = empty_result();
    result.routes.push(RouteResult {
        net_name: "/X".to_string(),
        points: vec![(1.0, 2.0), (3.0, 4.0), (5.0, 6.0)],
        layer: "B.Cu".to_string(),
        width: 0.2,
    });
    apply_result_to_world(&mut world, &result);

    let track = world
        .iter()
        .find_map(|(_, e)| match &e.object {
            WorldObject::Track {
                polyline,
                layer,
                width,
                net,
            } => Some((polyline.clone(), layer.clone(), *width, net.clone())),
            _ => None,
        })
        .expect("track committed");
    assert_eq!(track.0, vec![(1.0, 2.0), (3.0, 4.0), (5.0, 6.0)]);
    assert_eq!(track.1, "B.Cu");
    assert!((track.2 - 0.2).abs() < 1e-9);
    assert_eq!(track.3, NetId::from_str("/X"));
}

#[test]
fn apply_result_preserves_via_geometry() {
    let mut world = SpatialWorld::new();
    let mut result = empty_result();
    result.vias.push(ViaResult {
        net_name: "/VIA_NET".to_string(),
        x: 3.5,
        y: 4.5,
        diameter: 0.5,
        drill: 0.25,
        layers: ("In1.Cu".to_string(), "B.Cu".to_string()),
    });
    apply_result_to_world(&mut world, &result);

    let via = world
        .iter()
        .find_map(|(_, e)| match &e.object {
            WorldObject::Via {
                net,
                span,
                pos,
                padstack_id,
                ..
            } => Some((net.clone(), span.clone(), *pos, padstack_id.clone())),
            _ => None,
        })
        .expect("via committed");

    assert_eq!(via.0, NetId::from_str("/VIA_NET"));
    assert_eq!(via.1, ("In1.Cu".to_string(), "B.Cu".to_string()));
    assert!((via.2.0 - 3.5).abs() < 1e-9);
    assert!((via.2.1 - 4.5).abs() < 1e-9);
    // padstack_id format: "v<diameter>_d<drill>"
    assert!(via.3.contains("0.5"));
    assert!(via.3.contains("0.25"));
}

#[test]
fn apply_result_multiple_routes_and_vias() {
    let mut world = SpatialWorld::new();
    let mut result = empty_result();

    // Two routes
    result.routes.push(RouteResult {
        net_name: "/NET1".to_string(),
        points: vec![(0.0, 0.0), (5.0, 0.0)],
        layer: "F.Cu".to_string(),
        width: 0.15,
    });
    result.routes.push(RouteResult {
        net_name: "/NET2".to_string(),
        points: vec![(10.0, 0.0), (15.0, 0.0)],
        layer: "B.Cu".to_string(),
        width: 0.2,
    });

    // Three vias
    result.vias.push(ViaResult {
        net_name: "/NET1".to_string(),
        x: 5.0,
        y: 5.0,
        diameter: 0.45,
        drill: 0.2,
        layers: ("F.Cu".to_string(), "B.Cu".to_string()),
    });
    result.vias.push(ViaResult {
        net_name: "/NET2".to_string(),
        x: 10.0,
        y: 10.0,
        diameter: 0.45,
        drill: 0.2,
        layers: ("F.Cu".to_string(), "B.Cu".to_string()),
    });
    result.vias.push(ViaResult {
        net_name: "/NET2".to_string(),
        x: 15.0,
        y: 15.0,
        diameter: 0.45,
        drill: 0.2,
        layers: ("F.Cu".to_string(), "B.Cu".to_string()),
    });

    apply_result_to_world(&mut world, &result);

    let n_tracks = world
        .iter()
        .filter(|(_, e)| {
            matches!(&e.object, WorldObject::Track { .. })
                && matches!(e.source, Stage::DetailedRoute)
        })
        .count();
    let n_vias = world
        .iter()
        .filter(|(_, e)| {
            matches!(&e.object, WorldObject::Via { .. })
                && matches!(e.source, Stage::DetailedRoute)
        })
        .count();
    assert_eq!(n_tracks, 2);
    assert_eq!(n_vias, 3);
}
