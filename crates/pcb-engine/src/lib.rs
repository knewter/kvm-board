//! Unified PCB place-and-route engine.
//!
//! See `docs/superpowers/specs/2026-05-06-unified-place-route-engine-design.md`.

#![allow(dead_code)]

pub mod feedback;
pub mod orchestrator;
pub mod stage;

// Re-exports added by later tasks:
// pub use feedback::Feedback;
// pub use orchestrator::Orchestrator;
// pub use stage::{Stage, StageOutcome};
