//! Coordinated escape allocator for the unified PCB engine.
//!
//! See `docs/superpowers/specs/2026-05-06-unified-place-route-engine-design.md`
//! and `docs/superpowers/plans/2026-05-06-pcb-engine-phase2-escape.md`.

#![allow(dead_code)]

pub mod candidate;
pub mod classify;
pub mod commit;
pub mod diff_pair;
pub mod generator;
pub mod solver;
pub mod stage;

// Re-exports added by later tasks:
// pub use candidate::{CandidateCost, EscapeAllocation, EscapeCandidate, EscapeKind};
// pub use classify::{classify_pad, PadClass, PadClassifier};
// pub use diff_pair::{DiffPairDetector, DiffPairKind};
// pub use generator::generate_candidates_for_pad;
// pub use solver::greedy_allocate;
// pub use commit::commit_allocation;
// pub use stage::Phase2EscapeStage;
