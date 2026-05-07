//! Commit global routes to SpatialWorld as provisional tracks.
//!
//! Each NetPath's edge_paths are converted to WorldObject::Track segments
//! (one per g-cell-to-g-cell hop). Each track is marked as Provisional
//! from the GlobalRoute stage.
//!
//! Also bumps per-cell demand in SpatialWorld's GCellGrid to reflect
//! global-router state, so subsequent placer iterations can read congestion.

use crate::edge_grid::GCellEdgeGrid;
use crate::pathfinder::NetPath;
use pcb_world::ids::GCellCoord;
use pcb_world::object::Layer;
use pcb_world::{CommitState, Owner, SpatialWorld, Stage, WorldObject};

/// Configuration for committing global routes to a world.
pub struct CommitConfig {
    /// World coordinates of the g-cell grid origin (typically board's bottom-left).
    pub grid_origin: (f64, f64),
    /// G-cell pitch in mm — same value used to build the grid.
    pub pitch_mm: f64,
    /// Stackup layer names indexed by GCellCoord.layer.
    /// E.g. ["F.Cu", "In1.Cu", "B.Cu"]
    pub layer_names: Vec<Layer>,
    /// Track width for emitted segments in mm.
    pub track_width: f64,
}

/// Commit all global routes to SpatialWorld as provisional tracks.
///
/// For each path, emits WorldObject::Track segments (one per adjacent pair of g-cells).
/// Also bumps per-cell demand in world.gcell_grid() for each cell touched by any path.
pub fn commit_global_routes(
    world: &mut SpatialWorld,
    paths: &[NetPath],
    _grid: &GCellEdgeGrid,
    config: &CommitConfig,
) {
    // For each path in the result:
    for net_path in paths {
        // For each edge_path (Vec<GCellCoord>) in this net:
        for edge_path in &net_path.edge_paths {
            // For each adjacent pair (a, b):
            for window in edge_path.windows(2) {
                let a = window[0];
                let b = window[1];

                // Compute world positions (cell center).
                let world_pos_a = gcell_to_world(a, config.grid_origin, config.pitch_mm);
                let world_pos_b = gcell_to_world(b, config.grid_origin, config.pitch_mm);

                // Resolve layer name.
                let layer_idx = (a.layer as usize).min(config.layer_names.len() - 1);
                let layer = config.layer_names[layer_idx].clone();

                // Insert Track object.
                let track_obj = WorldObject::Track {
                    net: net_path.net.clone(),
                    layer,
                    polyline: vec![world_pos_a, world_pos_b],
                    width: config.track_width,
                };

                world.insert(
                    track_obj,
                    Owner::Net(net_path.net.clone()),
                    Stage::GlobalRoute,
                    CommitState::Provisional,
                );
            }

            // Bump per-cell demand for each cell touched by this path.
            for cell in edge_path {
                world.gcell_bump_demand(*cell, 1);
            }
        }
    }
}

/// Convert a g-cell coordinate to world position (cell center).
fn gcell_to_world(cell: GCellCoord, origin: (f64, f64), pitch: f64) -> (f64, f64) {
    (
        origin.0 + (cell.x as f64 + 0.5) * pitch,
        origin.1 + (cell.y as f64 + 0.5) * pitch,
    )
}
