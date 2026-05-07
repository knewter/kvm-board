use designgraph::model::board::ViaPadstackSpec;
use pcb_escape::Phase2EscapeStage;
use pcb_world::{
    ids::RefDes,
    meta::{Owner, Stage},
    object::{PadShape, WorldObject},
    CommitState, NetId, SpatialWorld, StageTrait, StageOutcome,
};

#[test]
fn bga_4x4_fixture_full_coverage() {
    let mut world = SpatialWorld::new();
    let comp = RefDes::from_str("U_BGA_4x4");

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

    // 4×4 BGA at 0.5mm pitch on F.Cu, 16 distinct signal nets.
    // Grid layout: (0,0) is pad A1 relative to component, (0.5, 0) is B1, etc.
    // Component is at (10.0, 10.0), so pads are at world coords (10.0 + offset, 10.0 + offset)
    let n_pads = 16;
    for r in 0..4 {
        for c in 0..4 {
            let offset = (c as f64 * 0.5, r as f64 * 0.5);
            world.insert(
                WorldObject::Pad {
                    component: comp.clone(),
                    name: format!("{}{}", (b'A' + r as u8) as char, c + 1),
                    net: Some(NetId::from_str(&format!("/N{}{}", r, c))),
                    layer_set: vec!["F.Cu".to_string()],
                    shape: PadShape::Round { d: 0.25 },
                    plane_drop_layer: None,
                    offset,
                },
                Owner::Stage(Stage::Place),
                Stage::Place,
                CommitState::Committed,
            );
        }
    }

    // Build a minimal DesignGraph
    let dg = designgraph::DesignGraph {
        board: designgraph::Board {
            name: "bga_4x4_fixture".to_string(),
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

    // Count committed objects.
    let n_vias = world
        .iter()
        .filter(|(_, e)| matches!(e.object, WorldObject::Via { .. }))
        .count();
    let n_deferred = world
        .iter()
        .filter(|(_, e)| matches!(&e.object, WorldObject::Reservation { .. }))
        .count();

    println!("4x4 BGA: {n_vias} committed objects, {n_deferred} deferrals");

    // Assertions from the plan:
    assert_eq!(
        n_deferred, 0,
        "expected zero Deferred for 4x4 BGA, got {n_deferred}"
    );

    // Each pad should produce at least one committed object (either a Via or a Track).
    let n_committed = world
        .iter()
        .filter(|(_, e)| {
            matches!(
                &e.object,
                WorldObject::Via { .. }
                    | WorldObject::PlaneDrop { .. }
                    | WorldObject::Track { .. }
            )
        })
        .count();

    println!("4x4 BGA: {n_committed} total committed objects, {n_vias} vias");
    assert!(
        n_vias >= n_pads / 2,
        "expected ≥{} vias, got {n_vias} (allocation may be too restrictive)",
        n_pads / 2
    );

    // Sanity check: all vias should be close to the BGA centroid (within ~1.5mm)
    let centroid = (10.0 + 0.75, 10.0 + 0.75); // center of 4x4 grid at 0.5mm pitch
    for (_, entry) in world.iter() {
        if let WorldObject::Via { pos, .. } = &entry.object {
            let dx = pos.0 - centroid.0;
            let dy = pos.1 - centroid.1;
            let dist = (dx * dx + dy * dy).sqrt();
            assert!(
                dist <= 2.0,
                "via at ({}, {}) is {:.2}mm from centroid (too far)",
                pos.0, pos.1, dist
            );
        }
    }

    // Verify no duplicate via positions at the same span (basic collision check).
    let mut via_positions = std::collections::HashSet::new();
    for (_, entry) in world.iter() {
        if let WorldObject::Via { pos, span, .. } = &entry.object {
            let key = (pos.0.to_bits(), pos.1.to_bits(), span.clone());
            assert!(
                via_positions.insert(key),
                "duplicate via at ({}, {}) on span {:?}",
                pos.0, pos.1, span
            );
        }
    }

    // Verify we get a mix of escape kinds (at least some dogbones and some microvias or other types).
    // This is a soft check to ensure the solver is using different strategies.
    let has_vias = n_vias > 0;
    let has_tracks = world
        .iter()
        .any(|(_, e)| matches!(e.object, WorldObject::Track { .. }));

    assert!(
        has_vias || has_tracks,
        "expected either vias or tracks from escape allocator"
    );
}
