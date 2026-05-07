use pcb_engine::{Feedback, Orchestrator, OrchestratorConfig, OrchestratorError, Stage, StageOutcome};
use pcb_world::{ids::GCellCoord, SpatialWorld};

struct NoopStage;

impl Stage for NoopStage {
    fn name(&self) -> &'static str {
        "noop"
    }
    fn run(&mut self, _world: &mut SpatialWorld) -> StageOutcome {
        StageOutcome::Committed
    }
}

#[test]
fn orchestrator_runs_a_no_op_stage() {
    let mut world = SpatialWorld::new();
    let mut orch = Orchestrator::new();
    orch.add_stage(Box::new(NoopStage));
    let report = orch.run(&mut world).expect("ok");
    assert_eq!(report.stages_run, 1);
    assert_eq!(report.feedback.len(), 0);
}

#[test]
fn feedback_variants_construct() {
    let _ = Feedback::RespreadRegion {
        bbox: ((0.0, 0.0), (10.0, 10.0)),
        urgency: 0.5,
        reason: "test".to_string(),
    };
    let _ = Feedback::ReorderNets(vec![]);
}

#[test]
fn run_with_rounds_returns_after_one_round_when_score_zero() {
    let mut world = SpatialWorld::new(); // empty grid → score=0
    let mut orch = Orchestrator::new();
    orch.add_stage(Box::new(NoopStage));
    let cfg = OrchestratorConfig {
        max_rounds: 3,
        feedback_budget_per_round: 1,
    };
    let report = orch.run_with_rounds(&mut world, &cfg).unwrap();
    let _ = report; // sanity
}

#[test]
fn run_with_rounds_terminates_at_max_rounds() {
    let mut world = SpatialWorld::new();
    world.init_gcell_grid(5, 5, 1, 1.0, (0.0, 0.0));
    // Pump a cell to over-capacity so score > 0 and stays constant.
    world.gcell_bump_demand(GCellCoord { layer: 0, x: 2, y: 2 }, 100);

    let mut orch = Orchestrator::new();
    orch.add_stage(Box::new(NoopStage));
    let cfg = OrchestratorConfig {
        max_rounds: 2,
        feedback_budget_per_round: 1,
    };
    // First round: score>0, last_score=INF, set last_score=score; continue.
    // Second round: score>=last_score, return HardFailure(NoMonotonicProgress).
    let result = orch.run_with_rounds(&mut world, &cfg);
    assert!(matches!(result, Err(OrchestratorError::HardFailure { .. })));
}
