use designgraph::model::board::ViaPadstackSpec;
use pcb_escape::Phase2EscapeStage;
use pcb_world::{
    ids::RefDes,
    meta::{Owner, Stage},
    object::{PadShape, WorldObject},
    CommitState, NetId, SpatialWorld, StageTrait, StageOutcome,
};

#[test]
fn phase2_plane_backed_pads_drop_to_correct_plane_layer() {
    let mut world = SpatialWorld::new();
    let comp = RefDes::from_str("U_PWR");

    // Add component to world first
    world.insert(
        WorldObject::Component {
            ref_des: comp.clone(),
            footprint_id: "test:PWR-9".to_string(),
            pos: (10.0, 10.0),
            rotation_rad: 0.0,
            layer: "F.Cu".to_string(),
            courtyard: vec![],
            pads: vec![],
        },
        Owner::Stage(Stage::Place),
        Stage::Place,
        CommitState::Committed,
    );

    // 9 pads: 3 on /GND, 3 on /+3V3, 3 on /+1V2. Arrange in 3x3 grid at 0.5mm pitch.
    // This ensures we hit min_pads=8 threshold.
    // Net names must match the stackup annotations (e.g., "In3.Cu:+3V3" → net "/+3V3").
    let pad_specs: Vec<(usize, &str)> = vec![
        (1, "/GND"),
        (2, "/GND"),
        (3, "/GND"),
        (4, "/+3V3"),
        (5, "/+3V3"),
        (6, "/+3V3"),
        (7, "/+1V2"),
        (8, "/+1V2"),
        (9, "/+1V2"),
    ];

    for (i, (idx, net)) in pad_specs.iter().enumerate() {
        let r = i / 3;
        let c = i % 3;
        let offset = ((c as f64 - 1.0) * 0.5, (r as f64 - 1.0) * 0.5);
        world.insert(
            WorldObject::Pad {
                component: comp.clone(),
                name: format!("{}", idx),
                net: Some(NetId::from_str(net)),
                layer_set: vec!["F.Cu".to_string()],
                shape: PadShape::Round { d: 0.25 },
                offset,
                plane_drop_layer: None,
            },
            Owner::Stage(Stage::Place),
            Stage::Place,
            CommitState::Committed,
        );
    }

    // DesignGraph: stackup names planes; component pins reference the same nets so
    // DiffPairDetector finds nothing relevant. Padstacks span F.Cu→In2/3/4.Cu.
    let dg = designgraph::DesignGraph {
        board: designgraph::Board {
            name: "plane_backed_fixture".to_string(),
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
            stackup_vias: vec![
                ViaPadstackSpec {
                    from: "F.Cu".to_string(),
                    to: "In2.Cu".to_string(),
                    pad_diameter: 0.45,
                    drill: 0.25,
                    clearance: 0.1,
                    name: None,
                },
                ViaPadstackSpec {
                    from: "F.Cu".to_string(),
                    to: "In3.Cu".to_string(),
                    pad_diameter: 0.45,
                    drill: 0.25,
                    clearance: 0.1,
                    name: None,
                },
                ViaPadstackSpec {
                    from: "F.Cu".to_string(),
                    to: "In4.Cu".to_string(),
                    pad_diameter: 0.45,
                    drill: 0.25,
                    clearance: 0.1,
                    name: None,
                },
                ViaPadstackSpec {
                    from: "F.Cu".to_string(),
                    to: "B.Cu".to_string(),
                    pad_diameter: 0.45,
                    drill: 0.25,
                    clearance: 0.1,
                    name: None,
                },
            ],
        },
        components: vec![],
        nets: vec![],
        constraints: None,
        placement: None,
        routing: None,
        violations: vec![],
        routing_constraints: None,
    };

    let mut stage = Phase2EscapeStage::new(dg);
    let outcome = stage.run(&mut world);
    assert!(matches!(outcome, StageOutcome::Committed));

    // Count PlaneDrop objects by plane layer.
    let n_planedrops = world
        .iter()
        .filter(|(_, e)| matches!(e.object, WorldObject::PlaneDrop { .. }))
        .count();
    let drops_to_in2 = world
        .iter()
        .filter(|(_, e)| {
            matches!(&e.object, WorldObject::PlaneDrop { plane_layer, .. } if plane_layer == "In2.Cu")
        })
        .count();
    let drops_to_in3 = world
        .iter()
        .filter(|(_, e)| {
            matches!(&e.object, WorldObject::PlaneDrop { plane_layer, .. } if plane_layer == "In3.Cu")
        })
        .count();
    let drops_to_in4 = world
        .iter()
        .filter(|(_, e)| {
            matches!(&e.object, WorldObject::PlaneDrop { plane_layer, .. } if plane_layer == "In4.Cu")
        })
        .count();

    println!(
        "plane-backed: {n_planedrops} drops total — In2.Cu={drops_to_in2}, In3.Cu={drops_to_in3}, In4.Cu={drops_to_in4}"
    );

    assert_eq!(
        n_planedrops, 9,
        "expected 9 PlaneDrops total, got {n_planedrops}"
    );
    assert_eq!(
        drops_to_in2, 3,
        "expected 3 drops to In2.Cu (GND), got {drops_to_in2}"
    );
    assert_eq!(
        drops_to_in3, 3,
        "expected 3 drops to In3.Cu (+3V3), got {drops_to_in3}"
    );
    assert_eq!(
        drops_to_in4, 3,
        "expected 3 drops to In4.Cu (+1V2), got {drops_to_in4}"
    );
}
