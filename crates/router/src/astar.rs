use std::collections::{BinaryHeap, HashMap};
use std::cmp::Ordering;

use ordered_float::OrderedFloat;

use crate::visibility::VisibilityGraph;

/// A node in the A* open set, ordered by f = g + h (min-heap via Reverse).
#[derive(Debug)]
struct AStarNode {
    index: usize,
    f_score: f64,
}

impl PartialEq for AStarNode {
    fn eq(&self, other: &Self) -> bool {
        OrderedFloat(self.f_score) == OrderedFloat(other.f_score)
    }
}

impl Eq for AStarNode {}

impl PartialOrd for AStarNode {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for AStarNode {
    fn cmp(&self, other: &Self) -> Ordering {
        // Reverse ordering for min-heap (BinaryHeap is max-heap by default)
        OrderedFloat(other.f_score).cmp(&OrderedFloat(self.f_score))
    }
}

/// Normalize an edge key so that the smaller index comes first.
fn edge_key(a: usize, b: usize) -> (usize, usize) {
    if a <= b { (a, b) } else { (b, a) }
}

/// A* shortest path on a visibility graph with optional congestion costs.
///
/// - `graph`: the visibility graph to search
/// - `start`: index of the start node
/// - `goal`: index of the goal node
/// - `congestion_costs`: additional cost penalties per edge `(min(a,b), max(a,b)) -> penalty`
///
/// Returns `Some((path, total_cost))` where `path` is a vector of node indices
/// from start to goal (inclusive), or `None` if no path exists.
pub fn astar(
    graph: &VisibilityGraph,
    start: usize,
    goal: usize,
    congestion_costs: &HashMap<(usize, usize), f64>,
) -> Option<(Vec<usize>, f64)> {
    if start == goal {
        return Some((vec![start], 0.0));
    }

    let goal_point = &graph.nodes[goal];

    let mut g_score: HashMap<usize, f64> = HashMap::new();
    let mut came_from: HashMap<usize, usize> = HashMap::new();
    let mut open = BinaryHeap::new();

    g_score.insert(start, 0.0);
    let h = graph.nodes[start].distance_to(goal_point);
    open.push(AStarNode { index: start, f_score: h });

    while let Some(current) = open.pop() {
        let current_idx = current.index;

        if current_idx == goal {
            // Reconstruct path
            let total_cost = g_score[&goal];
            let mut path = vec![goal];
            let mut node = goal;
            while let Some(&prev) = came_from.get(&node) {
                path.push(prev);
                node = prev;
            }
            path.reverse();
            return Some((path, total_cost));
        }

        let current_g = match g_score.get(&current_idx) {
            Some(&g) => g,
            None => continue,
        };

        // Skip stale entries (we may have pushed multiple entries for the same node)
        if current.f_score > current_g + graph.nodes[current_idx].distance_to(goal_point) + 1e-10 {
            continue;
        }

        for (neighbor, base_dist) in graph.neighbors(current_idx) {
            let key = edge_key(current_idx, neighbor);
            let congestion_penalty = congestion_costs.get(&key).copied().unwrap_or(0.0);
            let tentative_g = current_g + base_dist + congestion_penalty;

            let existing_g = g_score.get(&neighbor).copied().unwrap_or(f64::INFINITY);
            if tentative_g < existing_g {
                g_score.insert(neighbor, tentative_g);
                came_from.insert(neighbor, current_idx);
                let h = graph.nodes[neighbor].distance_to(goal_point);
                open.push(AStarNode {
                    index: neighbor,
                    f_score: tentative_g + h,
                });
            }
        }
    }

    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::Point;
    use crate::visibility::VisibilityGraph;

    fn simple_graph() -> VisibilityGraph {
        // Two nodes connected by one edge
        VisibilityGraph {
            nodes: vec![Point::new(0.0, 0.0), Point::new(10.0, 0.0)],
            edges: vec![(0, 1, 10.0)],
            node_labels: vec!["A".into(), "B".into()],
        }
    }

    #[test]
    fn direct_path_two_nodes() {
        let graph = simple_graph();
        let costs = HashMap::new();
        let result = astar(&graph, 0, 1, &costs);
        assert!(result.is_some());
        let (path, cost) = result.unwrap();
        assert_eq!(path, vec![0, 1]);
        assert!((cost - 10.0).abs() < 1e-10);
    }

    #[test]
    fn no_path_disconnected() {
        // Three nodes, 0-1 connected, 2 isolated
        let graph = VisibilityGraph {
            nodes: vec![
                Point::new(0.0, 0.0),
                Point::new(10.0, 0.0),
                Point::new(50.0, 50.0),
            ],
            edges: vec![(0, 1, 10.0)],
            node_labels: vec!["A".into(), "B".into(), "C".into()],
        };
        let costs = HashMap::new();
        let result = astar(&graph, 0, 2, &costs);
        assert!(result.is_none());
    }

    #[test]
    fn congestion_avoidance() {
        // Diamond graph:
        //     1
        //    / \
        //   0   3
        //    \ /
        //     2
        //
        // 0->1->3 distance = 10+10 = 20
        // 0->2->3 distance = 15+15 = 30
        // Without congestion, takes 0->1->3 (shorter)
        // With heavy congestion on (0,1), takes 0->2->3
        let graph = VisibilityGraph {
            nodes: vec![
                Point::new(0.0, 0.0),
                Point::new(5.0, 5.0),
                Point::new(5.0, -5.0),
                Point::new(10.0, 0.0),
            ],
            edges: vec![
                (0, 1, 10.0),
                (1, 3, 10.0),
                (0, 2, 15.0),
                (2, 3, 15.0),
            ],
            node_labels: vec!["S".into(), "top".into(), "bot".into(), "G".into()],
        };

        // Without congestion: should take top path (cost 20)
        let no_congestion = HashMap::new();
        let (path, cost) = astar(&graph, 0, 3, &no_congestion).unwrap();
        assert_eq!(path, vec![0, 1, 3]);
        assert!((cost - 20.0).abs() < 1e-10);

        // With heavy congestion on edge (0,1): should take bottom path
        let mut congested = HashMap::new();
        congested.insert(edge_key(0, 1), 100.0);
        let (path2, cost2) = astar(&graph, 0, 3, &congested).unwrap();
        assert_eq!(path2, vec![0, 2, 3]);
        assert!((cost2 - 30.0).abs() < 1e-10);
    }
}
