use designgraph::model::Board;
use geo_types::{Coord, LineString, Polygon};
use pcb_global_router::Phase3GlobalRouteStage;
use pcb_world::{
    CommitState, NetId, Owner, PadShape, RefDes, SpatialWorld, Stage, StageOutcome, StageTrait,
    WorldObject,
};

fn synth_dg() -> designgraph::DesignGraph {
    designgraph::DesignGraph {
        board: Board {
            name: "smoke".to_string(),
            description: None,
            revision: None,
            width: 5.0,
            height: 5.0,
            layers: 6,
            stackup: None,
            net_classes: vec![],
            stackup_vias: vec![],
        },
        components: vec![],
        nets: vec![],
        constraints: None,
        placement: None,
        routing: None,
        violations: vec![],
        routing_constraints: None,
    }
}

fn populate_world(world: &mut SpatialWorld, comps: &[(&str, f64, f64, &str)]) {
    let outer = LineString(vec![
        Coord { x: 0.0, y: 0.0 },
        Coord { x: 5.0, y: 0.0 },
        Coord { x: 5.0, y: 5.0 },
        Coord { x: 0.0, y: 5.0 },
        Coord { x: 0.0, y: 0.0 },
    ]);
    world.set_board_edge(Polygon::new(outer, vec![]));

    for (refdes, x, y, net) in comps {
        let r = RefDes::from_str(refdes);
        world.insert(
            WorldObject::Pad {
                component: r.clone(),
                name: "1".to_string(),
                net: Some(NetId::from_str(net)),
                layer_set: vec!["F.Cu".to_string()],
                shape: PadShape::Round { d: 0.25 },
                offset: (0.0, 0.0),
                plane_drop_layer: None,
            },
            Owner::Stage(Stage::Place),
            Stage::Place,
            CommitState::Committed,
        );

        world.insert(
            WorldObject::Component {
                ref_des: r.clone(),
                footprint_id: "test".to_string(),
                pos: (*x, *y),
                rotation_rad: 0.0,
                layer: "F.Cu".to_string(),
                courtyard: vec![],
                pads: vec![],
            },
            Owner::Stage(Stage::Place),
            Stage::Place,
            CommitState::Committed,
        );
    }
}

#[test]
fn phase3_5x5_three_disjoint_nets_commits_tracks() {
    let comps = [
        // Net /A: spans x=0 to x=4 at y=0
        ("U_A1", 0.5, 0.5, "/A"),
        ("U_A2", 4.5, 0.5, "/A"),
        // Net /B: spans x=0 to x=4 at y=2
        ("U_B1", 0.5, 2.5, "/B"),
        ("U_B2", 4.5, 2.5, "/B"),
        // Net /C: spans x=0 to x=4 at y=4
        ("U_C1", 0.5, 4.5, "/C"),
        ("U_C2", 4.5, 4.5, "/C"),
    ];
    let mut world = SpatialWorld::new();
    populate_world(&mut world, &comps);

    let dg = synth_dg();

    let mut stage = Phase3GlobalRouteStage::new(dg);
    let outcome = stage.run(&mut world);
    assert!(matches!(outcome, StageOutcome::Committed));

    let n_global_tracks = world
        .iter()
        .filter(|(_, e)| {
            matches!(&e.object, WorldObject::Track { .. })
                && matches!(e.source, Stage::GlobalRoute)
        })
        .count();
    println!("disjoint 3-net test: {n_global_tracks} global-route tracks");
    assert!(
        n_global_tracks >= 3,
        "expected ≥3 tracks (1 per net), got {n_global_tracks}"
    );
}

#[test]
fn phase3_5x5_overcapacity_does_not_loop_forever() {
    // 4 nets all crossing the middle of the grid.
    let comps = [
        ("U_A1", 0.5, 2.5, "/A"),
        ("U_A2", 4.5, 2.5, "/A"),
        ("U_B1", 0.5, 2.5, "/B"),
        ("U_B2", 4.5, 2.5, "/B"),
        ("U_C1", 0.5, 2.5, "/C"),
        ("U_C2", 4.5, 2.5, "/C"),
        ("U_D1", 0.5, 2.5, "/D"),
        ("U_D2", 4.5, 2.5, "/D"),
    ];
    let mut world = SpatialWorld::new();
    populate_world(&mut world, &comps);

    let dg = synth_dg();

    let mut stage = Phase3GlobalRouteStage::new(dg);
    let start = std::time::Instant::now();
    let outcome = stage.run(&mut world);
    let elapsed = start.elapsed();
    assert!(
        elapsed.as_secs() < 30,
        "stage took too long: {:?}",
        elapsed
    );
    assert!(matches!(outcome, StageOutcome::Committed));

    let n_global_tracks = world
        .iter()
        .filter(|(_, e)| {
            matches!(&e.object, WorldObject::Track { .. })
                && matches!(e.source, Stage::GlobalRoute)
        })
        .count();
    println!(
        "overcapacity 4-net test: {n_global_tracks} global-route tracks in {:?}",
        elapsed
    );
}
