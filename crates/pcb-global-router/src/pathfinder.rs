use pcb_world::ids::{NetId, GCellCoord};
use serde::{Deserialize, Serialize};

use crate::edge_grid::{EdgeDir, GCellEdgeGrid, GCellEdgeId};
use crate::maze::maze_route;
use crate::topology::NetTopology;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PathFinderConfig {
    pub max_iters: usize,
    pub history_bump: f64,
    pub present_factor_start: f64,
    pub present_factor_end: f64,
}

impl Default for PathFinderConfig {
    fn default() -> Self {
        Self {
            max_iters: 50,
            history_bump: 0.1,
            present_factor_start: 1.0,
            present_factor_end: 100.0,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NetPath {
    pub net: NetId,
    /// One path per MST edge in the net's topology. Each path is a Vec of GCellCoords
    /// from one tree-edge endpoint to the other (inclusive).
    pub edge_paths: Vec<Vec<GCellCoord>>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PathFinderResult {
    pub paths: Vec<NetPath>,
    pub iters_run: usize,
    pub final_overflow: u32,
    pub converged: bool,
}

/// PathFinder: iterative negotiated-congestion rip-up/reroute loop.
///
/// For each iteration:
/// 1. Route each net's tree edges using maze_route with a cost function that includes history and present demand.
/// 2. Identify overflowed edges.
/// 3. If no overflow, converge.
/// 4. Otherwise, bump history on overflowed edges and repeat.
pub fn pathfinder_route(
    grid: &mut GCellEdgeGrid,
    topologies: &[NetTopology],
    config: &PathFinderConfig,
) -> PathFinderResult {
    // Initialize: allocate one NetPath per topology.
    let mut paths: Vec<NetPath> = topologies
        .iter()
        .map(|topo| NetPath {
            net: topo.net.clone(),
            edge_paths: vec![vec![]; topo.mst_edges.len()],
        })
        .collect();

    let mut iters_run = 0;

    for iter in 0..config.max_iters {
        iters_run = iter + 1;

        // Compute present_factor for this iteration.
        let present_factor = if config.max_iters <= 1 {
            config.present_factor_start
        } else {
            let t = iter as f64 / (config.max_iters - 1) as f64;
            lerp(config.present_factor_start, config.present_factor_end, t)
        };

        // Route all nets.
        for (topo_idx, topo) in topologies.iter().enumerate() {
            let path = &mut paths[topo_idx];

            // For each MST edge in this net:
            for (edge_idx, &(pin_a_idx, pin_b_idx)) in topo.mst_edges.iter().enumerate() {
                let pin_a = topo.pins[pin_a_idx];
                let pin_b = topo.pins[pin_b_idx];

                // Rip up the previous path (if any).
                if !path.edge_paths[edge_idx].is_empty() {
                    decrement_path_demand(grid, &path.edge_paths[edge_idx]);
                }

                // Route new path.
                let new_path = maze_route(grid, pin_a, pin_b, |edge, layer| {
                    pathfinder_edge_cost(grid, edge, layer, present_factor, config.history_bump)
                });

                if let Some(new_path) = new_path {
                    // Commit new path.
                    increment_path_demand(grid, &new_path);
                    path.edge_paths[edge_idx] = new_path;
                } else {
                    // No path found: leave edge_paths empty or with a marker.
                    path.edge_paths[edge_idx] = vec![];
                }
            }
        }

        // Collect overflowed edges.
        let overflowed_edges: Vec<(GCellEdgeId, u8)> =
            grid.iter_overflowed().map(|(e, l, _)| (e, l)).collect();

        // Compute final overflow.
        let final_overflow: u32 = grid.iter_overflowed().map(|(_, _, s)| {
            s.demand.saturating_sub(s.capacity)
        }).sum();

        // Check for convergence.
        if overflowed_edges.is_empty() {
            return PathFinderResult {
                paths,
                iters_run,
                final_overflow,
                converged: true,
            };
        }

        // Bump history on overflowed edges for next iteration.
        for (edge, layer) in overflowed_edges {
            grid.bump_history(edge, layer, config.history_bump);
        }
    }

    // Compute final overflow.
    let final_overflow: u32 = grid.iter_overflowed().map(|(_, _, s)| {
        s.demand.saturating_sub(s.capacity)
    }).sum();

    PathFinderResult {
        paths,
        iters_run,
        final_overflow,
        converged: false,
    }
}

/// Compute the cost of traversing an edge.
///
/// cost = base + history * α + present_factor * max(0, demand - capacity)
fn pathfinder_edge_cost(
    grid: &GCellEdgeGrid,
    edge: GCellEdgeId,
    layer: u8,
    present_factor: f64,
    history_alpha: f64,
) -> f64 {
    let base = 1.0; // Small base cost to prefer shorter paths.

    let state = match grid.get(edge, layer) {
        Some(s) => s,
        None => return f64::INFINITY,
    };

    let dem_over = (state.demand as i64 - state.capacity as i64).max(0) as f64;
    base + state.history * history_alpha + present_factor * dem_over
}

/// Increment demand for all edges in a path.
fn increment_path_demand(grid: &mut GCellEdgeGrid, path: &[GCellCoord]) {
    let edges = path_edges(path);
    for (edge, layer) in edges {
        grid.bump_demand(edge, layer, 1);
    }
}

/// Decrement demand for all edges in a path.
fn decrement_path_demand(grid: &mut GCellEdgeGrid, path: &[GCellCoord]) {
    let edges = path_edges(path);
    for (edge, layer) in edges {
        grid.bump_demand(edge, layer, -1);
    }
}

/// Extract edges from a path.
///
/// For each pair of adjacent coordinates in the path, determine the edge between them.
fn path_edges(path: &[GCellCoord]) -> Vec<(GCellEdgeId, u8)> {
    let mut out = Vec::new();
    for w in path.windows(2) {
        let a = w[0];
        let b = w[1];

        // Layer transitions are not routed in this pass.
        if a.layer != b.layer {
            continue;
        }

        let layer = a.layer;

        // Determine which edge and direction.
        if b.x == a.x + 1 && b.y == a.y {
            // Moving East
            out.push((GCellEdgeId { from: a, dir: EdgeDir::East }, layer));
        } else if a.x == b.x + 1 && a.y == b.y {
            // Moving West
            out.push((GCellEdgeId { from: b, dir: EdgeDir::East }, layer));
        } else if b.y == a.y + 1 && b.x == a.x {
            // Moving North
            out.push((GCellEdgeId { from: a, dir: EdgeDir::North }, layer));
        } else if a.y == b.y + 1 && a.x == b.x {
            // Moving South
            out.push((GCellEdgeId { from: b, dir: EdgeDir::North }, layer));
        }
    }
    out
}

/// Linear interpolation between two values.
fn lerp(start: f64, end: f64, t: f64) -> f64 {
    start + (end - start) * t.clamp(0.0, 1.0)
}
