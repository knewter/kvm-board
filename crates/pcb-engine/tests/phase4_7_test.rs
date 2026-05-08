// Phase 4.7: round-loop driver with cross-stage feedback test.

use pcb_engine::run_phase4_7_with_feedback;
use pcb_placer_v2::Knobs;
use pcb_world::SpatialWorld;
use designgraph::DesignGraph;
use designgraph::model::Board;

#[test]
fn phase4_7_runs_at_least_one_round_on_minimal_input() {
    let dg = DesignGraph {
        board: Board {
            name: "t".to_string(),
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
    let mut world = SpatialWorld::new();
    let knobs = Knobs::default();
    let report = run_phase4_7_with_feedback(&mut world, &dg, &[], &knobs, 2);

    // Expect at least one round result (round 0 always executes).
    // Empty DG → Phase 1 places 0 components → no nets → coverage 0/0 = 0.0
    // → Phase 4 produces 0 routes → no Feedback → converged = true (0 failed).
    assert!(!report.round_results.is_empty());
    assert_eq!(report.round_results[0].round, 0);
}
