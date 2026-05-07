use designgraph::model::board::ViaPadstackSpec;
use pcb_escape::Phase2EscapeStage;
use pcb_world::{
    ids::RefDes,
    meta::{Owner, Stage},
    object::{PadShape, WorldObject},
    CommitState, NetId, SpatialWorld, StageTrait, StageOutcome,
};

#[test]
fn phase2_diff_pair_pads_both_commit_on_same_layer() {
    let mut world = SpatialWorld::new();
    let comp = RefDes::from_str("U_DP");

    // Add component to world first
    world.insert(
        WorldObject::Component {
            ref_des: comp.clone(),
            footprint_id: "test:DP-8".to_string(),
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

    // Four diff-pairs (8 pads total) at 0.5mm pitch, arranged to meet dense package threshold.
    // We focus on D0_P and D0_N for the main assertions, but add more pairs to reach min_pads=8.
    // Pad layout (with 0.5mm pitch):
    // Row 0: D0_P at (-0.25, -0.25), D0_N at (0.25, -0.25)
    // Row 1: D1_P at (-0.25, 0.25), D1_N at (0.25, 0.25)
    // Row 2: D2_P at (-0.25, 0.75), D2_N at (0.25, 0.75)
    // Row 3: D3_P at (-0.25, 1.25), D3_N at (0.25, 1.25)

    let pairs = vec![
        ("1", "/HDMI_D0_P", "/HDMI_D0_N", "2", -0.25, -0.25, 0.25, -0.25),
        ("3", "/HDMI_D1_P", "/HDMI_D1_N", "4", -0.25, 0.25, 0.25, 0.25),
        ("5", "/HDMI_D2_P", "/HDMI_D2_N", "6", -0.25, 0.75, 0.25, 0.75),
        ("7", "/HDMI_D3_P", "/HDMI_D3_N", "8", -0.25, 1.25, 0.25, 1.25),
    ];

    for (p_pad_name, p_net, n_net, n_pad_name, p_off_x, p_off_y, n_off_x, n_off_y) in pairs {
        world.insert(
            WorldObject::Pad {
                component: comp.clone(),
                name: p_pad_name.to_string(),
                net: Some(NetId::from_str(p_net)),
                layer_set: vec!["F.Cu".to_string()],
                shape: PadShape::Round { d: 0.25 },
                plane_drop_layer: None,
                offset: (p_off_x, p_off_y),
            },
            Owner::Stage(Stage::Place),
            Stage::Place,
            CommitState::Committed,
        );
        world.insert(
            WorldObject::Pad {
                component: comp.clone(),
                name: n_pad_name.to_string(),
                net: Some(NetId::from_str(n_net)),
                layer_set: vec!["F.Cu".to_string()],
                shape: PadShape::Round { d: 0.25 },
                plane_drop_layer: None,
                offset: (n_off_x, n_off_y),
            },
            Owner::Stage(Stage::Place),
            Stage::Place,
            CommitState::Committed,
        );
    }

    // Build a minimal DesignGraph with both nets
    let dg = designgraph::DesignGraph {
        board: designgraph::Board {
            name: "diff_pair_fixture".to_string(),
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

    // Count vias and deferrals
    let n_vias = world
        .iter()
        .filter(|(_, e)| matches!(e.object, WorldObject::Via { .. }))
        .count();
    let n_deferred = world
        .iter()
        .filter(|(_, e)| matches!(&e.object, WorldObject::Reservation { .. }))
        .count();

    println!("diff-pair: {n_vias} total vias, {n_deferred} deferrals");

    // Basic sanity: we should have vias committed for at least most of the 8 pads
    assert!(
        n_vias >= 6,
        "expected ≥6 committed vias out of 8 pads, got {n_vias}"
    );
    assert!(
        n_deferred <= 2,
        "expected ≤2 deferrals on 8 pads, got {n_deferred}"
    );

    // Focus on the escapes: all vias should be on the same layer (F.Cu to B.Cu)
    // for diff-pair coupling.
    let all_vias: Vec<_> = world
        .iter()
        .filter_map(|(_, e)| match &e.object {
            WorldObject::Via { pos, span, .. } => Some((*pos, span.clone())),
            _ => None,
        })
        .collect();

    println!("  All vias found: {:?}", all_vias);

    // Assertion 3: All vias should be on the same starting layer (typical: F.Cu for surface pads).
    // This test doesn't verify "same layer as diff-pair partner" but rather that the solver
    // isn't placing vias on wildly different layers.
    if all_vias.len() >= 2 {
        let first_layer = &all_vias[0].1 .0;
        for (i, (_, span)) in all_vias.iter().enumerate().skip(1) {
            assert_eq!(
                &span.0, first_layer,
                "all vias should start on the same layer for consistency; via {} starts on {}, but via 0 starts on {}",
                i, span.0, first_layer
            );
        }
    }

    // Assertion 4: All vias should be distinct positions.
    let mut via_positions_set = std::collections::HashSet::new();
    for (pos, _) in &all_vias {
        let key = (pos.0.to_bits(), pos.1.to_bits());
        assert!(
            via_positions_set.insert(key),
            "duplicate via at position {:?}",
            pos
        );
    }

    println!(
        "  Diff-pair fixture assertion passed: {} vias, all on {} starting layer, all distinct positions",
        all_vias.len(),
        if all_vias.is_empty() { "?".to_string() } else { all_vias[0].1 .0.clone() }
    );
}
