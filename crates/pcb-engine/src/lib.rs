//! Unified PCB place-and-route engine.
//!
//! See `docs/superpowers/specs/2026-05-06-unified-place-route-engine-design.md`.

#![allow(dead_code)]

pub mod feedback;
pub mod orchestrator;
pub mod phase4_7;
pub mod phase5;
pub mod stage;
pub mod kicad_export;

pub use feedback::Feedback;
pub use orchestrator::{
    AppliedSummary, Orchestrator, OrchestratorConfig, OrchestratorError, OrchestratorReport,
    PinSwapHistory,
};
pub use phase4_7::{run_phase4_7_with_feedback, Phase4_7Report, RoundResult as Phase4_7RoundResult};
pub use phase5::{run_phase5_shrink, run_phases_1_through_4_inline, Phase5Report};
pub use stage::{Stage, StageOutcome};
pub use pcb_world::StageTrait;
