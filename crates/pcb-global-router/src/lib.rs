//! FastRoute/PathFinder-style global router for the unified PCB engine.
//!
//! See `docs/superpowers/specs/2026-05-06-unified-place-route-engine-design.md`
//! and `docs/superpowers/plans/2026-05-07-pcb-engine-phase3-global-router.md`.

#![allow(dead_code)]

pub mod commit;
pub mod edge_grid;
pub mod layer_assign;
pub mod maze;
pub mod pathfinder;
pub mod stage;
pub mod topology;

// Re-exports added by later tasks:
// pub use edge_grid::{EdgeDir, EdgeState, GCellEdgeGrid, GCellEdgeId};
// pub use topology::{build_topology, NetTopology};
// pub use maze::maze_route;
// pub use pathfinder::{pathfinder_route, NetPath, PathFinderConfig, PathFinderResult};
// pub use layer_assign::assign_layers;
// pub use commit::commit_global_routes;
// pub use stage::Phase3GlobalRouteStage;
