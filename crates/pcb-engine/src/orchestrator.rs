use pcb_world::SpatialWorld;
use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::feedback::Feedback;
use crate::stage::{Stage, StageOutcome};

pub struct Orchestrator {
    stages: Vec<Box<dyn Stage>>,
}

#[derive(Debug, Default, Serialize, Deserialize)]
pub struct OrchestratorReport {
    pub stages_run: usize,
    pub feedback: Vec<Feedback>,
}

#[derive(Debug, Error)]
pub enum OrchestratorError {
    #[error("stage {stage} hard failure: {reason}")]
    HardFailure { stage: String, reason: String },
}

impl Orchestrator {
    pub fn new() -> Self {
        Self { stages: Vec::new() }
    }

    pub fn add_stage(&mut self, stage: Box<dyn Stage>) {
        self.stages.push(stage);
    }

    pub fn run(&mut self, world: &mut SpatialWorld) -> Result<OrchestratorReport, OrchestratorError> {
        let mut report = OrchestratorReport::default();
        for stage in self.stages.iter_mut() {
            match stage.run(world) {
                StageOutcome::Committed => report.stages_run += 1,
                StageOutcome::NeedsRework(_fb_strings) => {
                    report.stages_run += 1;
                    // Phase 1: string feedback is logged but not converted to Feedback enums.
                    // TODO: integrate feedback from stages into the orchestrator report.
                }
                StageOutcome::HardFailure(reason) => {
                    return Err(OrchestratorError::HardFailure {
                        stage: stage.name().to_string(),
                        reason,
                    });
                }
            }
        }
        Ok(report)
    }
}

impl Default for Orchestrator {
    fn default() -> Self {
        Self::new()
    }
}
