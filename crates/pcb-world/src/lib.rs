//! Shared spatial world model for the unified PCB place-and-route engine.
//!
//! See `docs/superpowers/specs/2026-05-06-unified-place-route-engine-design.md`.

#![allow(dead_code)] // Phase 0 scaffold: not all symbols are wired up yet.

pub mod arena;
pub mod dense_package;
pub mod gcell;
pub mod heatmap;
pub mod ids;
pub mod meta;
pub mod object;
pub mod polygon;
pub mod query;
pub mod rng;
pub mod shrink;
pub mod snapshot;
pub mod world;

// Re-exports added by later tasks:
pub use arena::{Arena, ArenaEntry};
pub use dense_package::{DensePackage, EscapeState};
pub use gcell::{GCellGrid, GCellState};
pub use heatmap::FailureHeatmap;
pub use ids::{GCellCoord, NetId, ObjectId, PadId, PkgId, RefDes, SegmentId};
pub use meta::{CommitState, Feedback, Owner, Stage, StageOutcome, StageTrait};
pub use object::{KeepoutSource, PadShape, ReservationKind, WorldObject};
pub use rng::WorldRng;
pub use shrink::{polygon_bbox, propose_axis_shrink, propose_uniform_shrink, ShrinkBudget, ShrinkMode};
pub use snapshot::{Snapshot, SnapshotError};
pub use world::SpatialWorld;
