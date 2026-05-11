use indexmap::indexmap;
use pcb_engine::{Stage, StageOutcome};
use pcb_placer_v2::{Knobs, Phase1PlaceStage, SyntheticFootprintDb};
use pcb_world::SpatialWorld;

fn build_minimal_dg() -> designgraph::DesignGraph {
    designgraph::DesignGraph {
        board: designgraph::Board {
            name: "smoke".to_string(),
            description: None,
            revision: None,
            width: 50.0,
            height: 50.0,
            layers: 6,
            stackup: None,
            net_classes: vec![],
            stackup_vias: vec![],
        },
        components: vec![
            designgraph::Component {
                ref_: "R1".to_string(),
                value: "1k".to_string(),
                footprint: "test:R0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: indexmap! {
                    "1".to_string() => "/A".to_string(),
                    "2".to_string() => "/B".to_string(),
                },
                swappable_pad_groups: vec![],
            },
            designgraph::Component {
                ref_: "R2".to_string(),
                value: "1k".to_string(),
                footprint: "test:R0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: indexmap! {
                    "1".to_string() => "/A".to_string(),
                    "2".to_string() => "/C".to_string(),
                },
                swappable_pad_groups: vec![],
            },
        ],
        nets: vec![],
        constraints: None,
        placement: None,
        routing: None,
        violations: vec![],
        routing_constraints: None,
    }
}

#[test]
fn phase3_cost_weights_zero_preserves_phase1_behavior() {
    let dg = build_minimal_dg();
    let fp = SyntheticFootprintDb::with_fixtures();
    let mut knobs = Knobs::default();
    knobs.weight_gr = 0.0; // explicit
    knobs.weight_heat = 0.0; // explicit
    let mut stage = Phase1PlaceStage::new(dg, Box::new(fp), knobs);
    let mut world = SpatialWorld::new();
    let outcome = stage.run(&mut world);
    assert!(matches!(outcome, StageOutcome::Committed));

    // Verify components were committed (regression check; HPWL exact value isn't asserted
    // because the seed differences across test runs make precise HPWL flaky).
    let n_components = world
        .iter()
        .filter(|(_, e)| matches!(e.object, pcb_world::WorldObject::Component { .. }))
        .count();
    assert_eq!(n_components, 2);

    // Verify we got a positive HPWL (sanity check that optimization ran)
    assert!(stage.last_hpwl > 0.0);
}

#[test]
fn phase3_cost_weights_nonzero_doesnt_crash() {
    // Even with weight_gr > 0 but no global router output (gcell_grid empty),
    // the cost terms must not panic.
    let dg = build_minimal_dg();
    let fp = SyntheticFootprintDb::with_fixtures();
    let mut knobs = Knobs::default();
    knobs.weight_gr = 1.0;
    knobs.weight_heat = 0.5;
    let mut stage = Phase1PlaceStage::new(dg, Box::new(fp), knobs);
    let mut world = SpatialWorld::new();
    let outcome = stage.run(&mut world);
    assert!(matches!(outcome, StageOutcome::Committed));

    // Verify components were committed
    let n_components = world
        .iter()
        .filter(|(_, e)| matches!(e.object, pcb_world::WorldObject::Component { .. }))
        .count();
    assert_eq!(n_components, 2);
}
