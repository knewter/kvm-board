//! Rectilinear minimum spanning tree over a net's pin positions.
//!
//! Used by the per-net router to decide the order in which pin pairs are
//! routed: starting from pin 0 (the BGA escape pin or first pad), Prim's
//! algorithm grows the tree edge-by-edge so the locked-A* logic can fire
//! correctly on the edge that touches pin 0.

use crate::geometry::Point;

/// Compute the Rectilinear Minimum Spanning Tree (RMST) edge list for a
/// set of pin points. Each returned edge is (idx_a, idx_b) where the
/// indices reference into `pins` and the edges form a tree (n-1 edges
/// for n pins). Used by the multi-pin router as a Steiner-tree
/// approximation: instead of a daisy-chain (which requires every pair
/// to route or the whole net is lost), an MST gives proper tree
/// topology so individual edges are independent.
///
/// Pin 0 is always treated as the tree root for ordering — when the
/// caller has applied a BGA escape override (pin 0 is on an inner
/// layer), we want the edge originating at pin 0 to be processed first
/// so the locked-A* logic can fire correctly. We achieve this by
/// running Prim's MST starting from pin 0 and emitting edges in BFS
/// order from the root.
///
/// Distance metric: Manhattan (rectilinear), matching what the router
/// will actually emit. Single-pin nets return an empty Vec.
pub fn rectilinear_mst_edges(pins: &[Point]) -> Vec<(usize, usize)> {
    let n = pins.len();
    if n < 2 {
        return Vec::new();
    }
    // Prim's algorithm starting at pin 0. `parent[i]` = parent index in
    // the growing tree, set when pin `i` is added. `in_tree[i]` true
    // when pin `i` has been added.
    let mut in_tree = vec![false; n];
    let mut parent: Vec<Option<usize>> = vec![None; n];
    let mut min_dist: Vec<f64> = vec![f64::INFINITY; n];
    in_tree[0] = true;
    for j in 1..n {
        let dx = (pins[j].x - pins[0].x).abs();
        let dy = (pins[j].y - pins[0].y).abs();
        min_dist[j] = dx + dy;
        parent[j] = Some(0);
    }
    let mut edges: Vec<(usize, usize)> = Vec::with_capacity(n - 1);
    for _ in 1..n {
        // Pick the unvisited pin with smallest distance to the tree.
        let mut best_j: Option<usize> = None;
        let mut best_d = f64::INFINITY;
        for j in 0..n {
            if in_tree[j] {
                continue;
            }
            if min_dist[j] < best_d {
                best_d = min_dist[j];
                best_j = Some(j);
            }
        }
        let j = match best_j {
            Some(j) => j,
            None => break,
        };
        in_tree[j] = true;
        if let Some(p) = parent[j] {
            edges.push((p, j));
        }
        // Update distances of remaining unvisited pins.
        for k in 0..n {
            if in_tree[k] {
                continue;
            }
            let dx = (pins[k].x - pins[j].x).abs();
            let dy = (pins[k].y - pins[j].y).abs();
            let d = dx + dy;
            if d < min_dist[k] {
                min_dist[k] = d;
                parent[k] = Some(j);
            }
        }
    }
    edges
}
