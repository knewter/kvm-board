//! Adapter wiring legacy pcb-router into the unified PCB engine.
//!
//! See `docs/superpowers/specs/2026-05-06-unified-place-route-engine-design.md`
//! and `docs/superpowers/plans/2026-05-07-pcb-engine-phase4-detailed-router.md`.

#![allow(dead_code)]

pub mod config;
pub mod drc;
pub mod feedback_builder;
pub mod hint_builders;
pub mod result_to_world;
pub mod round_summary;
pub mod stage;
pub mod world_to_designgraph;

// Re-exports added by later tasks:
pub use world_to_designgraph::snapshot_to_designgraph;
pub use config::{build_routing_config, Knobs};
pub use result_to_world::apply_result_to_world;
pub use stage::Phase4DetailedRouterStage;
pub use feedback_builder::build_feedback_from_result;
