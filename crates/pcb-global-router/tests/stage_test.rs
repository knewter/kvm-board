use designgraph::model::Board;
use geo_types::{Coord, LineString, Polygon};
use pcb_global_router::Phase3GlobalRouteStage;
use pcb_world::{
    CommitState, NetId, Owner, PadShape, RefDes, SpatialWorld, Stage, StageOutcome, StageTrait,
    WorldObject,
};

#[test]
fn phase3_global_route_stage_emits_tracks_for_two_pin_nets() {
    let mut world = SpatialWorld::new();

    // Set board outline: 10×10 mm square
    let outer = LineString(vec![
        Coord { x: 0.0, y: 0.0 },
        Coord { x: 10.0, y: 0.0 },
        Coord { x: 10.0, y: 10.0 },
        Coord { x: 0.0, y: 10.0 },
        Coord { x: 0.0, y: 0.0 },
    ]);
    world.set_board_edge(Polygon::new(outer, vec![]));

    // Two components, each with two pads
    let comps = vec![("U1", 1.0, 1.0), ("U2", 8.0, 1.0)];
    for (refdes, x, y) in comps {
        let comp = RefDes::from_str(refdes);

        // Component object
        world.insert(
            WorldObject::Component {
                ref_des: comp.clone(),
                footprint_id: "test".to_string(),
                pos: (x, y),
                rotation_rad: 0.0,
                layer: "F.Cu".to_string(),
                courtyard: vec![],
                pads: vec![],
            },
            Owner::Stage(Stage::Place),
            Stage::Place,
            CommitState::Committed,
        );

        // Pad on net /A
        world.insert(
            WorldObject::Pad {
                component: comp.clone(),
                name: "1".to_string(),
                net: Some(NetId::from_str("/A")),
                layer_set: vec!["F.Cu".to_string()],
                shape: PadShape::Round { d: 0.25 },
                offset: (0.0, 0.0),
                plane_drop_layer: None,
            },
            Owner::Stage(Stage::Place),
            Stage::Place,
            CommitState::Committed,
        );

        // Pad on net /B
        world.insert(
            WorldObject::Pad {
                component: comp.clone(),
                name: "2".to_string(),
                net: Some(NetId::from_str("/B")),
                layer_set: vec!["F.Cu".to_string()],
                shape: PadShape::Round { d: 0.25 },
                offset: (0.5, 0.0),
                plane_drop_layer: None,
            },
            Owner::Stage(Stage::Place),
            Stage::Place,
            CommitState::Committed,
        );
    }

    // Create DesignGraph
    let dg = designgraph::DesignGraph {
        board: Board {
            name: "smoke".to_string(),
            description: None,
            revision: None,
            width: 10.0,
            height: 10.0,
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
    };

    let mut stage = Phase3GlobalRouteStage::new(dg);
    let outcome = stage.run(&mut world);
    assert!(matches!(outcome, StageOutcome::Committed));

    // Count global-route tracks
    let n_global_tracks = world
        .iter()
        .filter(|(_, e)| {
            matches!(&e.object, WorldObject::Track { .. })
                && matches!(e.source, Stage::GlobalRoute)
        })
        .count();
    assert!(
        n_global_tracks >= 1,
        "expected ≥1 global-route track, got {n_global_tracks}"
    );
}
