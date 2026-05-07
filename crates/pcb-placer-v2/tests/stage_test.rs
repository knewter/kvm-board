use pcb_engine::{Stage, StageOutcome};
use pcb_placer_v2::{Phase1PlaceStage, SyntheticFootprintDb};
use pcb_world::SpatialWorld;

#[test]
fn phase1_stage_runs_to_committed_on_synthetic_input() {
    // Build a tiny DesignGraph inline.
    let dg = designgraph::DesignGraph {
        board: designgraph::Board::default(),
        components: vec![
            designgraph::Component {
                ref_: "R1".to_string(),
                value: "TEST".to_string(),
                footprint: "test:R0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: indexmap::indexmap! {
                    "1".to_string() => "/A".to_string(),
                    "2".to_string() => "/B".to_string(),
                },
            },
            designgraph::Component {
                ref_: "R2".to_string(),
                value: "TEST".to_string(),
                footprint: "test:R0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: indexmap::indexmap! {
                    "1".to_string() => "/A".to_string(),
                    "2".to_string() => "/C".to_string(),
                },
            },
        ],
        nets: vec![],
        constraints: None,
        placement: None,
        routing: None,
        violations: vec![],
        routing_constraints: None,
    };

    let fp = SyntheticFootprintDb::with_fixtures();
    let mut stage = Phase1PlaceStage::new(dg, Box::new(fp), pcb_placer_v2::Knobs::default());
    let mut world = SpatialWorld::new();
    let outcome = stage.run(&mut world);
    assert!(matches!(outcome, StageOutcome::Committed));
    let comp_count = world
        .iter()
        .filter(|(_, e)| matches!(e.object, pcb_world::WorldObject::Component { .. }))
        .count();
    assert_eq!(comp_count, 2);
}
