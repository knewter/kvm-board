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
                swappable_pad_groups: vec![],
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
                swappable_pad_groups: vec![],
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

#[test]
fn phase1_stage_sets_board_edge_from_designgraph() {
    use pcb_world::StageTrait;

    let dg = designgraph::DesignGraph {
        board: designgraph::Board {
            name: "test".to_string(),
            description: None,
            revision: None,
            width: 50.0,
            height: 30.0,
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
                pins: indexmap::indexmap! {
                    "1".to_string() => "/A".to_string(),
                    "2".to_string() => "/B".to_string(),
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
    };

    let fp = SyntheticFootprintDb::with_fixtures();
    let mut stage = Phase1PlaceStage::new(dg, Box::new(fp), pcb_placer_v2::Knobs::default());
    let mut world = SpatialWorld::new();
    let outcome = stage.run(&mut world);
    assert!(matches!(outcome, StageOutcome::Committed));

    // Board edge should be a 50×30 rectangle at origin.
    let polygon = world.board_edge().polygon.as_ref().expect("board edge set");
    let pts: Vec<(f64, f64)> = polygon.exterior().points().map(|p| (p.x(), p.y())).collect();
    let xs: Vec<f64> = pts.iter().map(|p| p.0).collect();
    let ys: Vec<f64> = pts.iter().map(|p| p.1).collect();
    let max_x = xs.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
    let max_y = ys.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
    assert!((max_x - 50.0).abs() < 0.01);
    assert!((max_y - 30.0).abs() < 0.01);
}
