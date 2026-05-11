//! Routability-aware analytical placer for the unified PCB engine.
//!
//! See `docs/superpowers/specs/2026-05-06-unified-place-route-engine-design.md`
//! and `docs/superpowers/plans/2026-05-06-pcb-engine-phase1-placer.md`.

#![allow(dead_code)] // Phase 1 scaffold: re-exports come online task-by-task.

pub mod commit;
pub mod constraints;
pub mod cost;
pub mod footprint;
pub mod ingest;
pub mod knobs;
pub mod legalize;
pub mod optimizer;
pub mod stage;
pub mod state;

// Re-exports added by later tasks:
pub use knobs::Knobs;
pub use state::{ComponentState, PadOffset, PinRef, PlaceState};
pub use footprint::{FootprintDatabase, FootprintInfo, FootprintLoadError, KicadModFootprintDb, SyntheticFootprintDb};
pub use ingest::{ingest_designgraph, IngestError};
pub use cost::CostFn;
pub use cost::global_route::GlobalRouteOverflowCost;
pub use cost::failure_heatmap::FailureHeatmapCost;
pub use pcb_world::{NetId, RefDes};  // convenience re-exports for tests
pub use optimizer::{NesterovOptimizer, OptimizerReport, OverflowProbe, PlacerStream, StepReport};
pub use legalize::{legalize, legalize_with_bounds};
pub use commit::commit_to_world;
pub use stage::Phase1PlaceStage;
