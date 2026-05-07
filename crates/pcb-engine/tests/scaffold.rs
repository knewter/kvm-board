use pcb_engine::{Feedback, Orchestrator, Stage, StageOutcome};
use pcb_world::SpatialWorld;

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
