//! Unified PCB place-and-route engine.
//!
//! See `docs/superpowers/specs/2026-05-06-unified-place-route-engine-design.md`.

#![allow(dead_code)]

pub mod feedback;
pub mod orchestrator;
pub mod stage;
pub mod kicad_export;

pub use feedback::Feedback;
pub use orchestrator::{Orchestrator, OrchestratorConfig, OrchestratorError, OrchestratorReport};
pub use stage::{Stage, StageOutcome};
pub use pcb_world::StageTrait;
