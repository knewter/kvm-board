use pcb_world::{ids::GCellCoord, SpatialWorld};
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

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OrchestratorConfig {
    pub max_rounds: usize,
    pub feedback_budget_per_round: usize,
}

impl Default for OrchestratorConfig {
    fn default() -> Self {
        Self {
            max_rounds: 1,
            feedback_budget_per_round: 3,
        }
    }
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
                StageOutcome::NeedsRework(feedback) => {
                    report.stages_run += 1;
                    report.feedback.extend(feedback);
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

    /// Run the orchestrator with up to `cfg.max_rounds` rounds. Each round runs all
    /// stages once. After each round, computes a monotone score (sum of squared overflow
    /// across all g-cells); if the score doesn't improve from one round to the next,
    /// returns HardFailure with reason "no monotonic progress". Returns the most-recent
    /// OrchestratorReport.
    pub fn run_with_rounds(
        &mut self,
        world: &mut SpatialWorld,
        cfg: &OrchestratorConfig,
    ) -> Result<OrchestratorReport, OrchestratorError> {
        let mut last_score = f64::INFINITY;
        let mut last_report: Option<OrchestratorReport> = None;
        for round in 0..cfg.max_rounds {
            let r = self.run(world)?;
            let score = world_score(world);
            if score < 1e-9 {
                return Ok(r); // converged
            }
            if round > 0 && score >= last_score {
                return Err(OrchestratorError::HardFailure {
                    stage: "orchestrator".to_string(),
                    reason: format!(
                        "no monotonic progress: round {round} score={score:.3} >= prev {last_score:.3}"
                    ),
                });
            }
            last_score = score;
            last_report = Some(r);
        }
        Ok(last_report.unwrap_or_default())
    }
}

/// Scoring proxy: sum of squared overflow across all g-cells.
fn world_score(world: &SpatialWorld) -> f64 {
    let grid = world.gcell_grid();
    let mut total = 0.0;
    for layer in 0..grid.layers {
        for y in 0..grid.height {
            for x in 0..grid.width {
                let c = GCellCoord {
                    layer,
                    x,
                    y,
                };
                if let Some(s) = grid.get(c) {
                    let over = (s.demand as f64 - s.capacity as f64).max(0.0);
                    total += over * over;
                }
            }
        }
    }
    total
}

impl Default for Orchestrator {
    fn default() -> Self {
        Self::new()
    }
}
