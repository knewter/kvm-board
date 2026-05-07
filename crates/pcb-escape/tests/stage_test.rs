use designgraph::DesignGraph;
use designgraph::model::board::ViaPadstackSpec;
use pcb_escape::Phase2EscapeStage;
use pcb_world::{
    ids::RefDes,
    meta::{Owner, Stage},
    object::{PadShape, WorldObject},
    CommitState, NetId, SpatialWorld, StageTrait, StageOutcome,
};

#[test]
fn phase2_escape_stage_commits_for_synthetic_4x4_bga() {
    let mut world = SpatialWorld::new();
    let comp = RefDes::from_str("U_BGA");

    // Add component to world first
    world.insert(
        WorldObject::Component {
            ref_des: comp.clone(),
            footprint_id: "test:BGA-16".to_string(),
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

    // 4x4 BGA at 0.5mm pitch, F.Cu, distinct nets per pad.
    for r in 0..4 {
        for c in 0..4 {
            world.insert(
                WorldObject::Pad {
                    component: comp.clone(),
                    name: format!("{}{}", (b'A' + r) as char, c + 1),
                    net: Some(NetId::from_str(&format!("/N{}{}", r, c))),
                    layer_set: vec!["F.Cu".to_string()],
                    shape: PadShape::Round { d: 0.25 },
                    plane_drop_layer: None,
                    offset: (c as f64 * 0.5, r as f64 * 0.5),
                },
                Owner::Stage(Stage::Place),
                Stage::Place,
                CommitState::Committed,
            );
        }
    }

    // Build a minimal DesignGraph
    let dg = DesignGraph {
        board: designgraph::Board {
            name: "smoke".to_string(),
            description: None,
            revision: None,
            width: 50.0,
            height: 50.0,
            layers: 6,
            stackup: Some(vec![
                "F.Cu".to_string(),
                "In1.Cu".to_string(),
                "In2.Cu:GND".to_string(),
                "In3.Cu".to_string(),
                "In4.Cu".to_string(),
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

    let n_vias = world
        .iter()
        .filter(|(_, e)| matches!(e.object, WorldObject::Via { .. }))
        .count();
    let n_tracks = world
        .iter()
        .filter(|(_, e)| matches!(e.object, WorldObject::Track { .. }))
        .count();
    // 16 pads, expect at least some vias + tracks committed.
    assert!(n_vias >= 1, "expected ≥1 via, got {n_vias}");
    println!("phase2 stage smoke: {n_vias} vias, {n_tracks} tracks");
}
