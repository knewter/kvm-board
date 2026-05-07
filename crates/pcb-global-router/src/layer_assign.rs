use pcb_world::ids::GCellCoord;
use crate::edge_grid::{GCellEdgeGrid, GCellEdgeId, EdgeDir};
use crate::pathfinder::NetPath;

/// For each NetPath, if any of its edges is overflowed on its current layer, try moving
/// the path to a less-loaded alternate layer. Mutates `paths` in place; updates
/// `grid` demand accordingly.
///
/// `available_layers` are the signal-layer indices the router may assign to.
pub fn assign_layers(
    grid: &mut GCellEdgeGrid,
    paths: &mut Vec<NetPath>,
    available_layers: &[u8],
) {
    for path in paths.iter_mut() {
        for edge_path in &mut path.edge_paths {
            if edge_path.is_empty() {
                continue;
            }

            // Look at the path's first cell layer.
            let current_layer = edge_path[0].layer;

            // Compute total overflow on this path's current layer.
            let current_overflow = compute_path_overflow(grid, edge_path, current_layer);

            // If no overflow on current layer, nothing to do.
            if current_overflow == 0 {
                continue;
            }

            // Try each alternate layer.
            let mut best_layer = current_layer;
            let mut best_overflow = current_overflow;

            for &alt_layer in available_layers {
                if alt_layer == current_layer {
                    continue;
                }

                // Compute hypothetical overflow if we moved the path to alt_layer.
                let hyp_overflow = compute_path_overflow(grid, edge_path, alt_layer);

                if hyp_overflow < best_overflow {
                    best_overflow = hyp_overflow;
                    best_layer = alt_layer;
                }
            }

            // If we found a better layer, move the path and update the grid.
            if best_layer != current_layer {
                // Decrement demand on current layer.
                decrement_path_demand(grid, edge_path, current_layer);

                // Rewrite the path's GCellCoords to use the new layer.
                for coord in edge_path.iter_mut() {
                    coord.layer = best_layer;
                }

                // Increment demand on new layer.
                increment_path_demand(grid, edge_path, best_layer);
            }
        }
    }
}

/// Compute total overflow on a path's edges for a given layer.
/// overflow = sum of max(0, demand - capacity) along the path's edges.
fn compute_path_overflow(grid: &GCellEdgeGrid, path: &[GCellCoord], layer: u8) -> u32 {
    let edges = path_edges(path, layer);
    edges
        .iter()
        .map(|&(edge, _)| {
            if let Some(state) = grid.get(edge, layer) {
                state.demand.saturating_sub(state.capacity)
            } else {
                0
            }
        })
        .sum()
}

/// Extract edges from a path, all on the specified layer.
fn path_edges(path: &[GCellCoord], layer: u8) -> Vec<(GCellEdgeId, u8)> {
    let mut out = Vec::new();
    for w in path.windows(2) {
        let a = GCellCoord {
            layer,
            x: w[0].x,
            y: w[0].y,
        };
        let b = GCellCoord {
            layer,
            x: w[1].x,
            y: w[1].y,
        };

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

/// Increment demand for all edges in a path.
fn increment_path_demand(grid: &mut GCellEdgeGrid, path: &[GCellCoord], layer: u8) {
    let edges = path_edges(path, layer);
    for (edge, _) in edges {
        grid.bump_demand(edge, layer, 1);
    }
}

/// Decrement demand for all edges in a path.
fn decrement_path_demand(grid: &mut GCellEdgeGrid, path: &[GCellCoord], layer: u8) {
    let edges = path_edges(path, layer);
    for (edge, _) in edges {
        grid.bump_demand(edge, layer, -1);
    }
}
