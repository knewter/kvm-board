use designgraph::DesignGraph;
use designgraph::model::{Board, Component, Net};
use designgraph::model::board::ViaPadstackSpec;
use geo_types::{Coord, LineString, Polygon};
use indexmap::IndexMap;
use pcb_detailed_router::Phase4DetailedRouterStage;
use pcb_world::{
    CommitState, NetId, Owner, PadShape, RefDes,
    SpatialWorld, Stage, StageOutcome, StageTrait, WorldObject,
};

fn template_dg() -> DesignGraph {
    DesignGraph {
        board: Board {
            name: "test".to_string(),
            description: None,
            revision: None,
            width: 50.0,
            height: 50.0,
            layers: 6,
            stackup: Some(vec![
                "F.Cu".to_string(),
                "In1.Cu".to_string(),
                "In2.Cu:GND".to_string(),
                "In3.Cu:+3V3".to_string(),
                "In4.Cu:+1V2".to_string(),
                "B.Cu".to_string(),
            ]),
            net_classes: vec![],
            stackup_vias: vec![ViaPadstackSpec {
                from: "F.Cu".to_string(),
                to: "B.Cu".to_string(),
                pad_diameter: 0.45,
                drill: 0.25,
                clearance: 0.1,
                name: None,
            }],
        },
        components: vec![
            Component {
                ref_: "U1".to_string(),
                value: "TEST".to_string(),
                footprint: "test:R0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: {
                    let mut m: IndexMap<String, String> = IndexMap::new();
                    m.insert("1".to_string(), "/A".to_string());
                    m
                },
                swappable_pad_groups: vec![],
            },
            Component {
                ref_: "U2".to_string(),
                value: "TEST".to_string(),
                footprint: "test:R0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: {
                    let mut m: IndexMap<String, String> = IndexMap::new();
                    m.insert("1".to_string(), "/A".to_string());
                    m
                },
                swappable_pad_groups: vec![],
            },
        ],
        nets: vec![Net {
            name: "/A".to_string(),
            pins: vec!["U1.1".to_string(), "U2.1".to_string()],
            port: None,
            class: None,
        }],
        constraints: None,
        placement: None,
        routing: None,
        violations: vec![],
        routing_constraints: None,
    }
}

#[test]
fn phase4_stage_runs_to_completion_on_synthetic_world() {
    let mut world = SpatialWorld::new();
    let outer = LineString(vec![
        Coord { x: 0.0, y: 0.0 },
        Coord { x: 50.0, y: 0.0 },
        Coord { x: 50.0, y: 50.0 },
        Coord { x: 0.0, y: 50.0 },
        Coord { x: 0.0, y: 0.0 },
    ]);
    world.set_board_edge(Polygon::new(outer, vec![]));

    for (refdes, x, y) in &[("U1", 10.0, 25.0), ("U2", 40.0, 25.0)] {
        let r = RefDes::from_str(refdes);
        world.insert(
            WorldObject::Pad {
                component: r.clone(),
                name: "1".to_string(),
                net: Some(NetId::from_str("/A")),
                layer_set: vec!["F.Cu".to_string()],
                shape: PadShape::Round { d: 0.25 },
                offset: (0.0, 0.0),
                plane_drop_layer: None,
            },
            Owner::Component(r.clone()),
            Stage::Place,
            CommitState::Committed,
        );
        world.insert(
            WorldObject::Component {
                ref_des: r.clone(),
                footprint_id: "test:R0402".to_string(),
                pos: (*x, *y),
                rotation_rad: 0.0,
                layer: "F.Cu".to_string(),
                courtyard: vec![],
                pads: vec![],
            },
            Owner::Component(r),
            Stage::Place,
            CommitState::Committed,
        );
    }

    let mut stage = Phase4DetailedRouterStage::new(template_dg());
    let outcome = stage.run(&mut world);

    // Either Committed or NeedsRework — both are acceptable for a synthetic test.
    // The legacy router may fail on tiny/synthetic boards; what matters is that the
    // stage didn't panic and returned a structured outcome.
    match outcome {
        StageOutcome::Committed => {
            // Look for DetailedRoute tracks.
            let n_tracks = world
                .iter()
                .filter(|(_, e)| {
                    matches!(&e.object, WorldObject::Track { .. })
                        && matches!(e.source, Stage::DetailedRoute)
                })
                .count();
            eprintln!("phase4 synth: {n_tracks} detailed-route tracks");
        }
        StageOutcome::NeedsRework(fb) => {
            eprintln!("phase4 synth: NeedsRework with {} feedback items", fb.len());
        }
        StageOutcome::HardFailure(reason) => {
            panic!("unexpected HardFailure: {reason}");
        }
    }
}
