//! Multi-layer routing support.
//!
//! Extends the single-layer visibility-graph router to support routing on
//! multiple signal layers (F.Cu, B.Cu) with via transitions between them.
//!
//! The key idea: each graph node becomes (x, y, layer). A via is an edge from
//! (x, y, layer_a) to (x, y, layer_b) with a configurable via cost penalty.

use std::collections::HashMap;

use crate::geometry::Point;
use crate::obstacles::{BoardBounds, Obstacle, TraceSegmentObstacle};
use crate::visibility::{build_visibility_graph_full, PinLocation, VisibilityGraph};

/// PCB signal layer identifiers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Layer {
    Front, // F.Cu
    Back,  // B.Cu
}

impl Layer {
    /// KiCad layer name.
    pub fn name(&self) -> &'static str {
        match self {
            Layer::Front => "F.Cu",
            Layer::Back => "B.Cu",
        }
    }

    /// All signal layers.
    pub fn all() -> &'static [Layer] {
        &[Layer::Front, Layer::Back]
    }

    /// Index for array lookups (0 = Front, 1 = Back).
    pub fn index(&self) -> usize {
        match self {
            Layer::Front => 0,
            Layer::Back => 1,
        }
    }
}

/// Via placement constraints.
#[derive(Debug, Clone)]
pub struct ViaConstraints {
    /// Via pad diameter in mm.
    pub diameter: f64,
    /// Via drill diameter in mm.
    pub drill: f64,
    /// Minimum clearance from via edge to other copper in mm.
    pub clearance: f64,
}

impl Default for ViaConstraints {
    fn default() -> Self {
        ViaConstraints {
            diameter: 0.2,
            drill: 0.1,
            clearance: 0.15,
        }
    }
}

/// A via placed during routing.
#[derive(Debug, Clone)]
pub struct ViaPlacement {
    /// X coordinate in mm.
    pub x: f64,
    /// Y coordinate in mm.
    pub y: f64,
    /// From layer.
    pub from_layer: Layer,
    /// To layer.
    pub to_layer: Layer,
    /// Via diameter.
    pub diameter: f64,
    /// Via drill size.
    pub drill: f64,
}

/// A multi-layer visibility graph.
///
/// Contains per-layer visibility graphs plus inter-layer via edges.
/// Nodes are addressed by a global index. Nodes 0..N_front are on F.Cu,
/// nodes N_front..N_front+N_back are on B.Cu.
#[derive(Debug, Clone)]
pub struct MultiLayerGraph {
    /// All nodes: (point, layer).
    pub nodes: Vec<(Point, Layer)>,
    /// All edges: (from_global, to_global, distance).
    /// Includes both intra-layer visibility edges and inter-layer via edges.
    pub edges: Vec<(usize, usize, f64)>,
    /// Human-readable labels for each node.
    pub node_labels: Vec<String>,
    /// Global index offset for each layer (nodes[layer_offsets[i]..layer_offsets[i+1]] are on layer i).
    pub layer_offsets: Vec<usize>,
    /// Indices of via edges within `edges` (for identifying vias in the result).
    pub via_edge_indices: Vec<usize>,
}

impl MultiLayerGraph {
    /// Get all neighbours of a node as (neighbour_global_index, distance).
    pub fn neighbors(&self, node: usize) -> Vec<(usize, f64)> {
        let mut result = Vec::new();
        for &(a, b, d) in &self.edges {
            if a == node {
                result.push((b, d));
            } else if b == node {
                result.push((a, d));
            }
        }
        result
    }

    /// Get the 2D point for a global node index.
    pub fn point(&self, idx: usize) -> &Point {
        &self.nodes[idx].0
    }

    /// Get the layer for a global node index.
    pub fn layer(&self, idx: usize) -> Layer {
        self.nodes[idx].1
    }

    /// Check if an edge (by index into self.edges) is a via transition.
    pub fn is_via_edge(&self, edge_idx: usize) -> bool {
        self.via_edge_indices.contains(&edge_idx)
    }
}

/// Build a multi-layer visibility graph.
///
/// For each layer, builds a separate visibility graph with that layer's obstacles,
/// then merges them into a single graph. Via transition edges are added at every
/// pin and obstacle-corner node, connecting the same (x, y) position across layers.
///
/// Via cost is added as additional edge weight (not baked into the graph distances)
/// so the A* caller can control it.
pub fn build_multilayer_graph(
    pins: &[PinLocation],
    obstacles_per_layer: &HashMap<Layer, Vec<Obstacle>>,
    bounds: &BoardBounds,
    clearance: f64,
    via_cost: f64,
    via_constraints: &ViaConstraints,
) -> MultiLayerGraph {
    build_multilayer_graph_with_grid(
        pins,
        obstacles_per_layer,
        bounds,
        clearance,
        via_cost,
        via_constraints,
        None,
        &[],
    )
}

/// Build a multi-layer visibility graph with optional grid points.
pub fn build_multilayer_graph_with_grid(
    pins: &[PinLocation],
    obstacles_per_layer: &HashMap<Layer, Vec<Obstacle>>,
    bounds: &BoardBounds,
    clearance: f64,
    via_cost: f64,
    _via_constraints: &ViaConstraints,
    grid_step: Option<f64>,
    trace_obstacles: &[TraceSegmentObstacle],
) -> MultiLayerGraph {
    let layers = Layer::all();
    let mut all_nodes: Vec<(Point, Layer)> = Vec::new();
    let mut all_edges: Vec<(usize, usize, f64)> = Vec::new();
    let mut all_labels: Vec<String> = Vec::new();
    let mut layer_offsets = Vec::new();
    let mut via_edge_indices = Vec::new();

    // Per-layer graphs, storing the single-layer graph + its global offset.
    let mut per_layer_graphs: Vec<(Layer, VisibilityGraph, usize)> = Vec::new();

    for &layer in layers {
        let offset = all_nodes.len();
        layer_offsets.push(offset);

        let empty_obs = Vec::new();
        let layer_obstacles = obstacles_per_layer.get(&layer).unwrap_or(&empty_obs);

        // Filter trace obstacles for this layer
        let layer_trace_obs: Vec<TraceSegmentObstacle> = trace_obstacles.iter()
            .filter(|t| t.layer == layer.name())
            .cloned()
            .collect();
        let graph = build_visibility_graph_full(
            pins, layer_obstacles, bounds, clearance, grid_step, &layer_trace_obs);

        // Add nodes with layer annotation.
        for (i, point) in graph.nodes.iter().enumerate() {
            all_nodes.push((*point, layer));
            all_labels.push(format!("{}@{}", graph.node_labels[i], layer.name()));
        }

        // Add intra-layer edges with global indices.
        for &(a, b, dist) in &graph.edges {
            all_edges.push((a + offset, b + offset, dist));
        }

        per_layer_graphs.push((layer, graph, offset));
    }

    // Final offset sentinel (total node count).
    layer_offsets.push(all_nodes.len());

    // Add via transition edges between layers at matching (x, y) positions.
    // For each node on one layer, find matching nodes on other layers (same x, y).
    // Since both layers were built from the same pin set, pin nodes will match
    // at corresponding indices.
    if per_layer_graphs.len() == 2 {
        let (_, ref graph_a, offset_a) = per_layer_graphs[0];
        let (_, ref graph_b, offset_b) = per_layer_graphs[1];

        // Pin nodes: same order in both graphs (they come first, before corners).
        // The first `pins.len()` nodes in each graph correspond to the same pins.
        let shared_count = pins.len().min(graph_a.nodes.len()).min(graph_b.nodes.len());

        for i in 0..shared_count {
            let pa = &graph_a.nodes[i];
            let pb = &graph_b.nodes[i];
            // Verify they match spatially (they should, since built from same pin list).
            if pa.distance_to(pb) < 1e-6 {
                let edge_idx = all_edges.len();
                all_edges.push((offset_a + i, offset_b + i, via_cost));
                via_edge_indices.push(edge_idx);
            }
        }

        // Also add via transitions at obstacle corner nodes that exist on both layers.
        // Corner nodes start after pin nodes in each graph.
        // We match them by spatial position since obstacle sets may differ per layer.
        let corners_a_start = pins.len().min(graph_a.nodes.len());
        let corners_b_start = pins.len().min(graph_b.nodes.len());

        for ia in corners_a_start..graph_a.nodes.len() {
            let pa = &graph_a.nodes[ia];
            for ib in corners_b_start..graph_b.nodes.len() {
                let pb = &graph_b.nodes[ib];
                if pa.distance_to(pb) < 1e-6 {
                    let edge_idx = all_edges.len();
                    all_edges.push((offset_a + ia, offset_b + ib, via_cost));
                    via_edge_indices.push(edge_idx);
                }
            }
        }
    }

    MultiLayerGraph {
        nodes: all_nodes,
        edges: all_edges,
        node_labels: all_labels,
        layer_offsets,
        via_edge_indices,
    }
}

/// Extract via placements from a routed path through a multi-layer graph.
///
/// Scans consecutive node pairs in the path. When adjacent nodes are on
/// different layers, that transition is a via.
pub fn extract_vias_from_path(
    graph: &MultiLayerGraph,
    path: &[usize],
    via_constraints: &ViaConstraints,
) -> Vec<ViaPlacement> {
    let mut vias = Vec::new();
    for pair in path.windows(2) {
        let (_, layer_a) = graph.nodes[pair[0]];
        let (point_b, layer_b) = graph.nodes[pair[1]];
        if layer_a != layer_b {
            vias.push(ViaPlacement {
                x: point_b.x,
                y: point_b.y,
                from_layer: layer_a,
                to_layer: layer_b,
                diameter: via_constraints.diameter,
                drill: via_constraints.drill,
            });
        }
    }
    vias
}

/// Convert a MultiLayerGraph into a VisibilityGraph for use with the existing
/// A* implementation. The A* only needs nodes (as Points) and edges — the layer
/// information is tracked externally via the MultiLayerGraph.
pub fn as_visibility_graph(mlg: &MultiLayerGraph) -> VisibilityGraph {
    let nodes: Vec<Point> = mlg.nodes.iter().map(|(p, _)| *p).collect();
    let labels = mlg.node_labels.clone();
    VisibilityGraph {
        nodes,
        edges: mlg.edges.clone(),
        node_labels: labels,
    }
}

/// Split a multi-layer path into per-layer segments.
///
/// Returns a list of (layer, points) where each entry is a contiguous run of
/// points on the same layer. Via transitions create segment boundaries.
pub fn split_path_by_layer(
    graph: &MultiLayerGraph,
    path: &[usize],
) -> Vec<(Layer, Vec<(f64, f64)>)> {
    if path.is_empty() {
        return Vec::new();
    }

    let mut segments = Vec::new();
    let mut current_layer = graph.layer(path[0]);
    let mut current_points: Vec<(f64, f64)> = Vec::new();

    for (path_pos, &idx) in path.iter().enumerate() {
        let layer = graph.layer(idx);
        let p = graph.point(idx);

        if layer != current_layer {
            // Layer transition — close current segment and start new one.
            // The via point belongs to both segments.
            if !current_points.is_empty() {
                segments.push((current_layer, current_points.clone()));
            }
            current_points.clear();
            // The via point starts the new segment at the same (x,y).
            // Use the last point from the previous segment since it's the same location.
            if path_pos > 0 {
                let prev_p = graph.point(path[path_pos - 1]);
                current_points.push((prev_p.x, prev_p.y));
            }
            current_layer = layer;
        }

        current_points.push((p.x, p.y));
    }

    if current_points.len() >= 1 {
        segments.push((current_layer, current_points));
    }

    segments
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::Point;
    use crate::obstacles::{BoardBounds, Obstacle};
    use crate::geometry::Rect;

    fn pin(x: f64, y: f64, label: &str) -> PinLocation {
        PinLocation {
            point: Point::new(x, y),
            label: label.to_string(),
        }
    }

    #[test]
    fn multilayer_graph_has_both_layers() {
        let pins = vec![pin(10.0, 10.0, "A"), pin(90.0, 10.0, "B")];
        let mut obstacles = HashMap::new();
        obstacles.insert(Layer::Front, Vec::new());
        obstacles.insert(Layer::Back, Vec::new());
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 100.0, 80.0);
        let via_c = ViaConstraints::default();

        let mlg = build_multilayer_graph(&pins, &obstacles, &bounds, 0.3, 5.0, &via_c);

        // Should have nodes on both layers: at least 2 pins x 2 layers = 4 nodes.
        assert!(mlg.nodes.len() >= 4);

        // Should have via edges connecting pin A on front to pin A on back, etc.
        assert!(!mlg.via_edge_indices.is_empty(), "should have via edges");

        // Check layer distribution.
        let front_count = mlg.nodes.iter().filter(|(_, l)| *l == Layer::Front).count();
        let back_count = mlg.nodes.iter().filter(|(_, l)| *l == Layer::Back).count();
        assert!(front_count >= 2);
        assert!(back_count >= 2);
    }

    #[test]
    fn via_edges_connect_same_positions() {
        let pins = vec![pin(50.0, 40.0, "P1")];
        let obstacles = HashMap::new();
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 100.0, 80.0);
        let via_c = ViaConstraints::default();

        let mlg = build_multilayer_graph(&pins, &obstacles, &bounds, 0.3, 10.0, &via_c);

        // There should be at least one via edge.
        assert!(!mlg.via_edge_indices.is_empty());

        for &ei in &mlg.via_edge_indices {
            let (a, b, cost) = mlg.edges[ei];
            let pa = mlg.point(a);
            let pb = mlg.point(b);
            // Via edges connect the same spatial position.
            assert!(
                pa.distance_to(pb) < 1e-6,
                "via edge should connect same (x,y), got {:?} and {:?}",
                pa,
                pb
            );
            // Via edges should have the via cost.
            assert!((cost - 10.0).abs() < 1e-6);
            // Via edges connect different layers.
            assert_ne!(mlg.layer(a), mlg.layer(b));
        }
    }

    #[test]
    fn astar_through_via_when_blocked_on_front() {
        // Obstacle blocks the direct path on F.Cu but not on B.Cu.
        let pins = vec![pin(5.0, 25.0, "left"), pin(95.0, 25.0, "right")];

        let blocking_obstacle = Obstacle {
            id: 0,
            rect: Rect::new(40.0, 0.0, 20.0, 80.0), // Full-height wall on F.Cu
            component_ref: "WALL".to_string(),
            layer: "F.Cu".to_string(),
        };

        let mut obstacles = HashMap::new();
        obstacles.insert(Layer::Front, vec![blocking_obstacle]);
        obstacles.insert(Layer::Back, Vec::new()); // B.Cu is clear

        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 100.0, 80.0);
        let via_c = ViaConstraints::default();
        let via_cost = 5.0;

        let mlg = build_multilayer_graph(&pins, &obstacles, &bounds, 0.3, via_cost, &via_c);
        let vg = as_visibility_graph(&mlg);

        // Find the pin nodes: pin "left" on Front layer is node 0, on Back is at offset.
        let front_left = 0; // First pin on front layer
        let front_right = 1; // Second pin on front layer

        let congestion = HashMap::new();
        let result = crate::astar::astar(&vg, front_left, front_right, &congestion);

        // On F.Cu alone, the wall blocks the path. But via B.Cu, there's a route.
        // The path may go: front_left -> via to back -> route on back -> via to front -> front_right
        // OR: front_left -> via to back_left -> back_right -> via to front_right
        // Either way, it should find a path.
        assert!(result.is_some(), "should find a path through via + back copper");

        let (path, _cost) = result.unwrap();
        assert!(path.len() >= 2);

        // Verify that the path uses at least one via (crosses layers).
        let uses_via = path.windows(2).any(|pair| {
            mlg.layer(pair[0]) != mlg.layer(pair[1])
        });
        assert!(uses_via, "path should use at least one via to cross layers");

        // Extract vias.
        let vias = extract_vias_from_path(&mlg, &path, &via_c);
        assert!(!vias.is_empty(), "should have placed at least one via");
    }

    #[test]
    fn prefers_single_layer_when_no_obstacle() {
        // No obstacles on either layer — router should prefer staying on F.Cu (no via cost).
        let pins = vec![pin(10.0, 40.0, "A"), pin(90.0, 40.0, "B")];

        let obstacles = HashMap::new();
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 100.0, 80.0);
        let via_c = ViaConstraints::default();
        let via_cost = 20.0; // High via cost to discourage layer changes.

        let mlg = build_multilayer_graph(&pins, &obstacles, &bounds, 0.3, via_cost, &via_c);
        let vg = as_visibility_graph(&mlg);

        let front_a = 0;
        let front_b = 1;

        let congestion = HashMap::new();
        let (path, _cost) = crate::astar::astar(&vg, front_a, front_b, &congestion).unwrap();

        // Path should stay on front layer (no vias).
        let uses_via = path.windows(2).any(|pair| {
            mlg.layer(pair[0]) != mlg.layer(pair[1])
        });
        assert!(!uses_via, "should NOT use vias when direct path is available");
    }

    #[test]
    fn split_path_by_layer_basic() {
        // Manually construct a small multi-layer graph to test path splitting.
        let mlg = MultiLayerGraph {
            nodes: vec![
                (Point::new(0.0, 0.0), Layer::Front),
                (Point::new(5.0, 0.0), Layer::Front),
                (Point::new(5.0, 0.0), Layer::Back),
                (Point::new(10.0, 0.0), Layer::Back),
                (Point::new(10.0, 0.0), Layer::Front),
                (Point::new(15.0, 0.0), Layer::Front),
            ],
            edges: vec![
                (0, 1, 5.0),
                (1, 2, 5.0), // via
                (2, 3, 5.0),
                (3, 4, 5.0), // via
                (4, 5, 5.0),
            ],
            node_labels: (0..6).map(|i| format!("n{}", i)).collect(),
            layer_offsets: vec![0, 2, 4], // not exactly right but not used by split
            via_edge_indices: vec![1, 3],
        };

        let path = vec![0, 1, 2, 3, 4, 5];
        let segments = split_path_by_layer(&mlg, &path);

        assert_eq!(segments.len(), 3, "should have 3 segments: front, back, front");
        assert_eq!(segments[0].0, Layer::Front);
        assert_eq!(segments[1].0, Layer::Back);
        assert_eq!(segments[2].0, Layer::Front);
    }

    #[test]
    fn via_constraints_default_values() {
        let vc = ViaConstraints::default();
        assert!((vc.diameter - 0.2).abs() < 1e-6);
        assert!((vc.drill - 0.1).abs() < 1e-6);
        assert!((vc.clearance - 0.15).abs() < 1e-6);
    }

    #[test]
    fn layer_names() {
        assert_eq!(Layer::Front.name(), "F.Cu");
        assert_eq!(Layer::Back.name(), "B.Cu");
        assert_eq!(Layer::Front.index(), 0);
        assert_eq!(Layer::Back.index(), 1);
    }
}
