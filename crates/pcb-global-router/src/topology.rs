use pcb_world::ids::{GCellCoord, NetId};
use serde::{Deserialize, Serialize};
use std::collections::BinaryHeap;
use std::cmp::Ordering;

/// Represents a net's topology: its pin set and minimum spanning tree edges.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NetTopology {
    /// The net this topology represents.
    pub net: NetId,
    /// Pin g-cells, one per pin in the net. Sorted by (layer, y, x) for determinism.
    pub pins: Vec<GCellCoord>,
    /// MST edges: pairs of indices into `pins`. Sorted by (lo, hi) for determinism.
    pub mst_edges: Vec<(usize, usize)>,
}

/// Build a minimum spanning tree from pin world positions.
///
/// # Arguments
/// * `net` - The net ID
/// * `pin_positions` - List of (x_world_mm, y_world_mm, layer_idx) positions
/// * `grid_origin` - The grid origin in world coordinates
/// * `pitch_mm` - The g-cell pitch in millimeters
///
/// # Returns
/// A `NetTopology` with pins sorted by (layer, y, x) and MST edges normalized and sorted.
pub fn build_topology(
    net: NetId,
    pin_positions: Vec<(f64, f64, u8)>,
    grid_origin: (f64, f64),
    pitch_mm: f64,
) -> NetTopology {
    // Convert world positions to g-cell coordinates.
    let mut pins: Vec<GCellCoord> = pin_positions
        .iter()
        .map(|(x, y, layer)| {
            let gx = (((x - grid_origin.0) / pitch_mm).floor().max(0.0)) as u16;
            let gy = (((y - grid_origin.1) / pitch_mm).floor().max(0.0)) as u16;
            GCellCoord {
                layer: *layer,
                x: gx,
                y: gy,
            }
        })
        .collect();

    // Sort pins by (layer, y, x) for determinism.
    pins.sort_by(|a, b| {
        a.layer
            .cmp(&b.layer)
            .then_with(|| a.y.cmp(&b.y))
            .then_with(|| a.x.cmp(&b.x))
    });

    // Build MST using Prim's algorithm with Manhattan distance + layer transition cost.
    let mst_edges = build_mst(&pins);

    NetTopology { net, pins, mst_edges }
}

/// Compute Manhattan distance between two g-cell coordinates.
///
/// Layer transitions cost +2 to discourage them in the topology.
fn manhattan_distance(a: &GCellCoord, b: &GCellCoord) -> u32 {
    let dx = (a.x as i32 - b.x as i32).abs() as u32;
    let dy = (a.y as i32 - b.y as i32).abs() as u32;
    let layer_cost = if a.layer != b.layer { 2 } else { 0 };
    dx + dy + layer_cost
}

/// Build minimum spanning tree using Prim's algorithm.
fn build_mst(pins: &[GCellCoord]) -> Vec<(usize, usize)> {
    if pins.len() <= 1 {
        return Vec::new();
    }

    let n = pins.len();
    let mut in_tree = vec![false; n];
    let mut mst_edges = Vec::new();
    let mut edges_added = 0;

    // Start with pin 0.
    in_tree[0] = true;

    // Priority queue: (distance, from_idx, to_idx)
    // We use std::cmp::Reverse to make it a min-heap.
    let mut heap: BinaryHeap<std::cmp::Reverse<PrimEdge>> = BinaryHeap::new();

    // Add all edges from pin 0 to other pins.
    for j in 1..n {
        let dist = manhattan_distance(&pins[0], &pins[j]);
        heap.push(std::cmp::Reverse(PrimEdge {
            distance: dist,
            from: 0,
            to: j,
        }));
    }

    // Prim's algorithm.
    while edges_added < n - 1 && !heap.is_empty() {
        let std::cmp::Reverse(edge) = heap.pop().unwrap();

        if in_tree[edge.to] {
            continue; // Skip if target is already in tree.
        }

        // Add edge to MST.
        in_tree[edge.to] = true;
        let normalized = (edge.from.min(edge.to), edge.from.max(edge.to));
        mst_edges.push(normalized);
        edges_added += 1;

        // Add all edges from the newly-added pin to pins not yet in tree.
        for j in 0..n {
            if !in_tree[j] {
                let dist = manhattan_distance(&pins[edge.to], &pins[j]);
                heap.push(std::cmp::Reverse(PrimEdge {
                    distance: dist,
                    from: edge.to,
                    to: j,
                }));
            }
        }
    }

    // Sort edges by (lo, hi) for determinism.
    mst_edges.sort();

    mst_edges
}

/// Helper struct for Prim's algorithm priority queue.
#[derive(Debug, Clone, Copy, Eq, PartialEq)]
struct PrimEdge {
    distance: u32,
    from: usize,
    to: usize,
}

impl Ord for PrimEdge {
    fn cmp(&self, other: &Self) -> Ordering {
        // For use with std::cmp::Reverse, implement natural ordering (ascending distance).
        // Reverse will flip it to create a min-heap.
        // Tiebreak by (from, to) for determinism.
        self.distance
            .cmp(&other.distance)
            .then_with(|| self.from.cmp(&other.from))
            .then_with(|| self.to.cmp(&other.to))
    }
}

impl PartialOrd for PrimEdge {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}
