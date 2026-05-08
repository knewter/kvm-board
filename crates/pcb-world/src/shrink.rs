//! ShrinkBudget and ShrinkMode types for Phase 5 board-size optimization.

use serde::{Deserialize, Serialize};

/// Shrink strategy: how the board polygon is insetted.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum ShrinkMode {
    /// Uniform offset inward on all sides.
    UniformOffset,
    /// Per-axis slack-driven shrinking (requires slack diagnostics from validator).
    PerEdgeSlack,
    /// Phase 5.5+: non-rectangular polygon shrinkwrap via Clipper2 / true inset.
    WrapToPlacement,
}

/// Configuration knobs for the shrink-loop optimizer.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ShrinkBudget {
    /// Smallest mm a single shrink step may advance. Stop when this is hit.
    pub min_step_mm: f64,
    /// Initial step size; the shrinker may bisect to smaller steps after rollback.
    pub initial_step_mm: f64,
    /// Lower bound: never shrink past this bbox.
    pub min_bbox: (f64, f64),
    /// Shrink mode: UniformOffset, PerEdgeSlack, WrapToPlacement (5.5+).
    pub mode: ShrinkMode,
    /// Maximum total shrink attempts.
    pub max_attempts: usize,
}

impl Default for ShrinkBudget {
    fn default() -> Self {
        Self {
            min_step_mm: 0.1,
            initial_step_mm: 1.0,
            min_bbox: (50.0, 50.0),
            mode: ShrinkMode::PerEdgeSlack,
            max_attempts: 20,
        }
    }
}
