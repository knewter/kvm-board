use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};

use pcb_world::ids::GCellCoord;

use crate::edge_grid::{EdgeDir, GCellEdgeGrid, GCellEdgeId};

/// A* on a g-cell grid. The `edge_cost` callback returns the cost of traversing
/// a given edge on a given layer. Heuristic is Manhattan distance.
///
/// Returns the path as a Vec<GCellCoord> from `start` to `end` (inclusive), or None
/// if no path exists.
pub fn maze_route(
    grid: &GCellEdgeGrid,
    start: GCellCoord,
    end: GCellCoord,
    edge_cost: impl Fn(GCellEdgeId, u8) -> f64,
) -> Option<Vec<GCellCoord>> {
    // Layer transitions are out of scope for this task.
    if start.layer != end.layer {
        return None;
    }

    if start == end {
        return Some(vec![start]);
    }

    let layer = start.layer;

    // Manhattan distance heuristic (in grid cells)
    let h = |c: GCellCoord| -> f64 {
        ((c.x as i32 - end.x as i32).abs() + (c.y as i32 - end.y as i32).abs()) as f64
    };

    // g_score: best cost found so far to reach a cell
    let mut g_score: HashMap<GCellCoord, f64> = HashMap::new();
    g_score.insert(start, 0.0);

    // prev: backtrack map for path reconstruction
    let mut prev: HashMap<GCellCoord, GCellCoord> = HashMap::new();

    // Heap: priority queue of (f_score (fixed-point), x, y) for deterministic tiebreaking
    let mut heap: BinaryHeap<Reverse<(u64, u16, u16)>> = BinaryHeap::new();

    let f0 = h(start) * 1_000_000.0;
    heap.push(Reverse(((f0.floor() as u64), start.x, start.y)));

    while let Some(Reverse((_, x, y))) = heap.pop() {
        let cur = GCellCoord { layer, x, y };

        // Goal check
        if cur == end {
            // Reconstruct path by walking backward from end to start
            let mut path = vec![cur];
            let mut p = cur;
            while let Some(&pp) = prev.get(&p) {
                path.push(pp);
                p = pp;
                if pp == start {
                    break;
                }
            }
            path.reverse();
            return Some(path);
        }

        let cur_g = *g_score.get(&cur).unwrap_or(&f64::INFINITY);

        // Explore 4 cardinal neighbors
        let candidates: [(i32, i32, EdgeDir); 4] = [
            (1, 0, EdgeDir::East),   // East
            (-1, 0, EdgeDir::East),  // West (edge from (x-1,y) going East)
            (0, 1, EdgeDir::North),  // North
            (0, -1, EdgeDir::North), // South (edge from (x,y-1) going North)
        ];

        for (dx, dy, dir) in candidates {
            let nx = x as i32 + dx;
            let ny = y as i32 + dy;

            // Bounds check
            if nx < 0 || ny < 0 || nx >= grid.width as i32 || ny >= grid.height as i32 {
                continue;
            }

            let next = GCellCoord {
                layer,
                x: nx as u16,
                y: ny as u16,
            };

            // Determine which cell the edge starts from
            let edge = match (dx, dy, dir) {
                (1, 0, EdgeDir::East) => GCellEdgeId {
                    from: cur,
                    dir: EdgeDir::East,
                },
                (-1, 0, EdgeDir::East) => GCellEdgeId {
                    from: next,
                    dir: EdgeDir::East,
                },
                (0, 1, EdgeDir::North) => GCellEdgeId {
                    from: cur,
                    dir: EdgeDir::North,
                },
                (0, -1, EdgeDir::North) => GCellEdgeId {
                    from: next,
                    dir: EdgeDir::North,
                },
                _ => unreachable!(),
            };

            // Check if edge exists in grid
            if grid.get(edge, layer).is_none() {
                continue;
            }

            // Get edge cost
            let cost = edge_cost(edge, layer);
            if !cost.is_finite() {
                continue;
            }

            // Tentative g_score
            let tentative_g = cur_g + cost;
            let prev_g = *g_score.get(&next).unwrap_or(&f64::INFINITY);

            // Only proceed if we found a better path
            if tentative_g < prev_g {
                g_score.insert(next, tentative_g);
                prev.insert(next, cur);

                let f = tentative_g + h(next);
                let f_score_fp = (f * 1_000_000.0).floor() as u64;
                heap.push(Reverse((f_score_fp, next.x, next.y)));
            }
        }
    }

    // No path found
    None
}
