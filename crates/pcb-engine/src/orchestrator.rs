use pcb_world::{ids::GCellCoord, Feedback, Owner, SpatialWorld, Stage as WorldStage, WorldObject};
use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::stage::{Stage, StageOutcome};

pub struct Orchestrator {
    stages: Vec<Box<dyn Stage>>,
}

#[derive(Debug, Default, Serialize, Deserialize)]
pub struct OrchestratorReport {
    pub stages_run: usize,
    pub feedback: Vec<Feedback>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct AppliedSummary {
    pub respread_regions: usize,
    pub respread_clusters: usize,
    pub reescape_packages: usize,
    pub history_bumps: usize,
    pub heatmap_total_added: f64,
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

    /// Apply feedback to the world, modifying heatmaps, escape allocations, and g-cell history.
    /// Returns an AppliedSummary with counts of each feedback type applied.
    pub fn apply_feedback(
        world: &mut SpatialWorld,
        feedback: &[Feedback],
    ) -> AppliedSummary {
        let mut summary = AppliedSummary::default();
        let mut total_added = 0.0;

        // Initialize the world's heatmap if it hasn't been initialized yet.
        // Pick the heatmap grid from the board polygon's bbox + a 1mm pitch.
        if world.heatmap().pitch_mm <= 0.0 {
            if let Some(poly) = world.board_edge().polygon.as_ref() {
                let xs: Vec<f64> = poly
                    .exterior()
                    .points()
                    .map(|p| p.x())
                    .collect();
                let ys: Vec<f64> = poly
                    .exterior()
                    .points()
                    .map(|p| p.y())
                    .collect();
                let min_x = xs.iter().cloned().fold(f64::INFINITY, f64::min);
                let min_y = ys.iter().cloned().fold(f64::INFINITY, f64::min);
                let max_x = xs.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
                let max_y = ys.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
                let w = ((max_x - min_x).ceil() as u16).max(1);
                let h = ((max_y - min_y).ceil() as u16).max(1);
                world.init_heatmap(w, h, (min_x, min_y), 1.0);
            }
        }

        for fb in feedback {
            match fb {
                Feedback::RespreadRegion {
                    bbox,
                    urgency,
                    reason: _,
                } => {
                    // Deposit heat over the bbox at amplitude `urgency`.
                    // For Phase 4.7 MVP: constant-fill the bbox.
                    let pitch = world.heatmap().pitch_mm.max(0.5);
                    let x_steps = ((bbox.1.0 - bbox.0.0) / pitch).ceil() as i32;
                    let y_steps = ((bbox.1.1 - bbox.0.1) / pitch).ceil() as i32;
                    for ix in 0..=x_steps {
                        for iy in 0..=y_steps {
                            let x = bbox.0.0 + (ix as f64) * pitch;
                            let y = bbox.0.1 + (iy as f64) * pitch;
                            world.heatmap_mut().add_at((x, y), *urgency);
                            total_added += *urgency;
                        }
                    }
                    summary.respread_regions += 1;
                }
                Feedback::RespreadCluster {
                    components,
                    min_separation: _,
                    reason: _,
                } => {
                    // For Phase 4.7 MVP: deposit heat at each component's centroid
                    // so they show up as repulsive on next placer iter.
                    let component_positions: Vec<(f64, f64)> = world
                        .iter()
                        .filter_map(|(_, e)| match &e.object {
                            WorldObject::Component {
                                ref_des,
                                pos,
                                ..
                            } if components.iter().any(|c| c == ref_des) => Some(*pos),
                            _ => None,
                        })
                        .collect();
                    for pos in component_positions {
                        world.heatmap_mut().add_at(pos, 0.5);
                        total_added += 0.5;
                    }
                    summary.respread_clusters += 1;
                }
                Feedback::ReescapePackage {
                    pkg,
                    forbidden_dirs: _,
                    reason: _,
                } => {
                    // Clear escape allocations for this package: remove any
                    // WorldObject::{Via,Track,PlaneDrop,Reservation} with
                    // Source=Stage::Escape and Owner=DensePackage(pkg_id).
                    let target_pkg = pcb_world::ids::PkgId(*pkg);
                    let _removed = world.remove_where(|_, e| {
                        matches!(e.source, WorldStage::Escape)
                            && matches!(e.owner, Owner::DensePackage(pid) if pid == target_pkg)
                    });
                    summary.reescape_packages += 1;
                }
                Feedback::BumpHistory {
                    region,
                    layer: _,
                    amount,
                } => {
                    // Bump g-cell history values within the region.
                    // Phase 4.7 MVP: walk the gcell grid; bump cells whose
                    // world-position centers fall within the region.
                    let grid = world.gcell_grid();
                    let pitch = grid.pitch_mm.max(0.5);
                    let origin = grid.origin;
                    let width = grid.width;
                    let height = grid.height;
                    let layers = grid.layers;
                    let mut to_bump: Vec<pcb_world::ids::GCellCoord> = Vec::new();
                    for layer in 0..layers {
                        for y in 0..height {
                            for x in 0..width {
                                let wx = origin.0 + (x as f64 + 0.5) * pitch;
                                let wy = origin.1 + (y as f64 + 0.5) * pitch;
                                if wx >= region.0.0
                                    && wx <= region.1.0
                                    && wy >= region.0.1
                                    && wy <= region.1.1
                                {
                                    to_bump.push(pcb_world::ids::GCellCoord { layer, x, y });
                                }
                            }
                        }
                    }
                    for c in to_bump {
                        world.gcell_bump_history(c, *amount);
                    }
                    summary.history_bumps += 1;
                }
                Feedback::ReorderNets(_) | Feedback::PinSwap { .. } => {
                    // Deferred: not applied in Phase 4.7 MVP.
                }
            }
        }

        summary.heatmap_total_added = total_added;
        summary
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
