# Topological Router (Phase 3) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a Rust PCB router that operates on the DesignGraph, replacing KiCadRoutingTools with a visibility-graph-based router using negotiation-based ripup-and-reroute.

**Architecture:** Three-phase approach: (1) build obstacle/visibility graph from DesignGraph, (2) route nets sequentially with A* on the visibility graph, using congestion heatmap feedback and negotiation-based ripup-and-reroute, (3) realize geometry with design rule compliance. Multi-layer support via layer assignment + via cost. Starts simpler than full topological (no homotopy augmentation in v1) — gets 80% quality with 10% of the complexity, then iterates.

**Tech Stack:** Rust, DesignGraph crate (Phase 1), PyO3 for Python integration.

---

### Task 1: Router Crate Scaffold

**Files:**
- Create: `crates/router/Cargo.toml`
- Create: `crates/router/src/lib.rs`
- Create: `crates/router/src/geometry.rs`
- Modify: `Cargo.toml` (workspace members)

- [ ] **Step 1: Add router crate to workspace**

Add `"crates/router"` to workspace members in root `Cargo.toml`.

- [ ] **Step 2: Create crate**

```toml
# crates/router/Cargo.toml
[package]
name = "pcb-router"
version = "0.1.0"
edition = "2021"

[dependencies]
designgraph = { path = "../designgraph" }
ordered-float = "4"
thiserror = "2"

[dev-dependencies]
tempfile = "3"
```

- [ ] **Step 3: Create geometry primitives**

Create `crates/router/src/geometry.rs`:

```rust
use ordered_float::OrderedFloat;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point {
    pub x: f64,
    pub y: f64,
}

impl Point {
    pub fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    pub fn distance_to(&self, other: &Point) -> f64 {
        ((self.x - other.x).powi(2) + (self.y - other.y).powi(2)).sqrt()
    }
}

impl Eq for Point {}
impl std::hash::Hash for Point {
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        OrderedFloat(self.x).hash(state);
        OrderedFloat(self.y).hash(state);
    }
}

#[derive(Debug, Clone)]
pub struct Segment {
    pub p1: Point,
    pub p2: Point,
}

impl Segment {
    pub fn new(p1: Point, p2: Point) -> Self {
        Self { p1, p2 }
    }

    /// Check if two segments intersect (excluding endpoints).
    pub fn intersects(&self, other: &Segment) -> bool {
        let d1 = cross_product_sign(&self.p1, &self.p2, &other.p1);
        let d2 = cross_product_sign(&self.p1, &self.p2, &other.p2);
        let d3 = cross_product_sign(&other.p1, &other.p2, &self.p1);
        let d4 = cross_product_sign(&other.p1, &other.p2, &self.p2);

        if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0))
            && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0))
        {
            return true;
        }
        false
    }
}

/// Cross product of vectors (b-a) × (c-a).
fn cross_product_sign(a: &Point, b: &Point, c: &Point) -> f64 {
    (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
}

#[derive(Debug, Clone)]
pub struct Rect {
    pub x: f64,
    pub y: f64,
    pub w: f64,
    pub h: f64,
}

impl Rect {
    pub fn corners(&self) -> [Point; 4] {
        [
            Point::new(self.x, self.y),
            Point::new(self.x + self.w, self.y),
            Point::new(self.x + self.w, self.y + self.h),
            Point::new(self.x, self.y + self.h),
        ]
    }

    pub fn edges(&self) -> [Segment; 4] {
        let c = self.corners();
        [
            Segment::new(c[0], c[1]),
            Segment::new(c[1], c[2]),
            Segment::new(c[2], c[3]),
            Segment::new(c[3], c[0]),
        ]
    }

    pub fn contains(&self, p: &Point) -> bool {
        p.x >= self.x && p.x <= self.x + self.w
            && p.y >= self.y && p.y <= self.y + self.h
    }

    pub fn expanded(&self, margin: f64) -> Rect {
        Rect {
            x: self.x - margin,
            y: self.y - margin,
            w: self.w + 2.0 * margin,
            h: self.h + 2.0 * margin,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_segment_intersects() {
        let s1 = Segment::new(Point::new(0.0, 0.0), Point::new(10.0, 10.0));
        let s2 = Segment::new(Point::new(0.0, 10.0), Point::new(10.0, 0.0));
        assert!(s1.intersects(&s2));
    }

    #[test]
    fn test_segment_no_intersect() {
        let s1 = Segment::new(Point::new(0.0, 0.0), Point::new(5.0, 5.0));
        let s2 = Segment::new(Point::new(6.0, 6.0), Point::new(10.0, 10.0));
        assert!(!s1.intersects(&s2));
    }

    #[test]
    fn test_rect_contains() {
        let r = Rect { x: 0.0, y: 0.0, w: 10.0, h: 10.0 };
        assert!(r.contains(&Point::new(5.0, 5.0)));
        assert!(!r.contains(&Point::new(15.0, 5.0)));
    }
}
```

- [ ] **Step 4: Create lib.rs**

```rust
// crates/router/src/lib.rs
pub mod geometry;
pub mod obstacles;
pub mod visibility;
pub mod astar;
pub mod router;
pub mod heatmap;
```

Create empty stubs for each module:

```rust
// obstacles.rs, visibility.rs, astar.rs, router.rs, heatmap.rs
// Each: pub fn placeholder() {}
```

- [ ] **Step 5: Verify build**

```bash
cargo build -p pcb-router
cargo test -p pcb-router
```

- [ ] **Step 6: Commit**

```bash
git add Cargo.toml crates/router/
git commit -m "feat: pcb-router crate scaffold with geometry primitives"
```

---

### Task 2: Obstacle Extraction from DesignGraph

**Files:**
- Modify: `crates/router/src/obstacles.rs`

Extract component pads and board boundaries as rectangular obstacles from the DesignGraph.

- [ ] **Step 1: Implement obstacle extraction**

```rust
// crates/router/src/obstacles.rs
use crate::geometry::{Point, Rect};
use designgraph::DesignGraph;

/// An obstacle that traces must route around.
#[derive(Debug, Clone)]
pub struct Obstacle {
    pub id: usize,
    pub rect: Rect,
    pub component_ref: String,
    pub layer: String,
}

/// Board boundary — traces must stay inside.
#[derive(Debug, Clone)]
pub struct BoardBounds {
    pub origin: Point,
    pub width: f64,
    pub height: f64,
}

impl BoardBounds {
    pub fn contains(&self, p: &Point) -> bool {
        p.x >= self.origin.x && p.x <= self.origin.x + self.width
            && p.y >= self.origin.y && p.y <= self.origin.y + self.height
    }
}

/// Extract obstacles from placed components in the DesignGraph.
/// Each component becomes a rectangular obstacle at its placed position.
pub fn extract_obstacles(design: &DesignGraph) -> (Vec<Obstacle>, BoardBounds) {
    let mut obstacles = Vec::new();

    for (i, comp) in design.components.iter().enumerate() {
        if let Some(pos) = design.placement.positions.get(&comp.ref_) {
            // Estimate component size from footprint name.
            // In a real implementation, this would read the footprint library.
            let (w, h) = estimate_footprint_size(&comp.footprint);

            obstacles.push(Obstacle {
                id: i,
                rect: Rect {
                    x: pos.x - w / 2.0,
                    y: pos.y - h / 2.0,
                    w,
                    h,
                },
                component_ref: comp.ref_.clone(),
                layer: "F.Cu".to_string(),
            });
        }
    }

    let bounds = BoardBounds {
        origin: Point::new(0.0, 0.0),
        width: design.board.width,
        height: design.board.height,
    };

    (obstacles, bounds)
}

/// Rough size estimate from footprint name.
fn estimate_footprint_size(footprint: &str) -> (f64, f64) {
    let fp = footprint.to_lowercase();
    if fp.contains("0402") { (1.0, 0.5) }
    else if fp.contains("0603") { (1.6, 0.8) }
    else if fp.contains("0805") { (2.0, 1.25) }
    else if fp.contains("1206") { (3.2, 1.6) }
    else if fp.contains("sot-223") || fp.contains("sot223") { (6.5, 3.5) }
    else if fp.contains("bga") { (5.0, 5.0) }
    else if fp.contains("qfn") { (6.0, 6.0) }
    else if fp.contains("soic") || fp.contains("sop") { (5.0, 4.0) }
    else if fp.contains("pinheader") || fp.contains("conn") { (5.0, 30.0) }
    else { (3.0, 3.0) } // default
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_estimate_footprint_size() {
        let (w, h) = estimate_footprint_size("Resistor_SMD:R_0402_1005Metric");
        assert!(w > 0.0 && h > 0.0);
        assert!(w < 2.0); // 0402 is tiny
    }

    #[test]
    fn test_board_bounds() {
        let b = BoardBounds { origin: Point::new(0.0, 0.0), width: 120.0, height: 92.0 };
        assert!(b.contains(&Point::new(60.0, 46.0)));
        assert!(!b.contains(&Point::new(200.0, 46.0)));
    }
}
```

- [ ] **Step 2: Commit**

```bash
git add crates/router/
git commit -m "feat: obstacle extraction from DesignGraph"
```

---

### Task 3: Visibility Graph Construction

**Files:**
- Modify: `crates/router/src/visibility.rs`

Build a visibility graph: nodes are pin locations + obstacle corners (expanded by clearance). Edges connect pairs with line-of-sight.

- [ ] **Step 1: Implement visibility graph**

```rust
// crates/router/src/visibility.rs
use crate::geometry::{Point, Segment};
use crate::obstacles::{Obstacle, BoardBounds};

/// A visibility graph for routing.
#[derive(Debug)]
pub struct VisibilityGraph {
    pub nodes: Vec<Point>,
    pub edges: Vec<(usize, usize, f64)>, // (from, to, distance)
    pub node_labels: Vec<String>,         // debug: what each node represents
}

/// Build the visibility graph from obstacles and pin locations.
pub fn build_visibility_graph(
    pins: &[(Point, String)],  // (location, net_name)
    obstacles: &[Obstacle],
    bounds: &BoardBounds,
    clearance: f64,
) -> VisibilityGraph {
    let mut nodes = Vec::new();
    let mut labels = Vec::new();

    // Add pin locations as nodes
    for (point, name) in pins {
        nodes.push(*point);
        labels.push(name.clone());
    }

    // Add expanded obstacle corners as nodes
    for obs in obstacles {
        let expanded = obs.rect.expanded(clearance);
        for (i, corner) in expanded.corners().iter().enumerate() {
            if bounds.contains(corner) {
                nodes.push(*corner);
                labels.push(format!("{}_c{}", obs.component_ref, i));
            }
        }
    }

    // Build obstacle segments for intersection testing
    let obstacle_segments: Vec<Segment> = obstacles.iter()
        .flat_map(|obs| {
            let expanded = obs.rect.expanded(clearance * 0.5);
            expanded.edges().to_vec()
        })
        .collect();

    // Check visibility between all pairs
    let mut edges = Vec::new();
    for i in 0..nodes.len() {
        for j in i + 1..nodes.len() {
            let seg = Segment::new(nodes[i], nodes[j]);
            let blocked = obstacle_segments.iter()
                .any(|obs_seg| seg.intersects(obs_seg));

            if !blocked {
                let dist = nodes[i].distance_to(&nodes[j]);
                edges.push((i, j, dist));
            }
        }
    }

    VisibilityGraph {
        nodes,
        edges,
        node_labels: labels,
    }
}

impl VisibilityGraph {
    /// Get all neighbors of a node with their distances.
    pub fn neighbors(&self, node: usize) -> Vec<(usize, f64)> {
        let mut result = Vec::new();
        for &(a, b, dist) in &self.edges {
            if a == node {
                result.push((b, dist));
            } else if b == node {
                result.push((a, dist));
            }
        }
        result
    }

    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    pub fn edge_count(&self) -> usize {
        self.edges.len()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::obstacles::Obstacle;
    use crate::geometry::Rect;

    #[test]
    fn test_visibility_no_obstacles() {
        let pins = vec![
            (Point::new(10.0, 10.0), "A".into()),
            (Point::new(50.0, 50.0), "B".into()),
        ];
        let bounds = BoardBounds {
            origin: Point::new(0.0, 0.0), width: 100.0, height: 100.0,
        };

        let graph = build_visibility_graph(&pins, &[], &bounds, 0.2);
        assert_eq!(graph.node_count(), 2);
        assert_eq!(graph.edge_count(), 1); // direct line of sight
    }

    #[test]
    fn test_visibility_with_obstacle() {
        let pins = vec![
            (Point::new(10.0, 50.0), "A".into()),
            (Point::new(90.0, 50.0), "B".into()),
        ];
        let obstacles = vec![
            Obstacle {
                id: 0,
                rect: Rect { x: 45.0, y: 40.0, w: 10.0, h: 20.0 },
                component_ref: "U1".into(),
                layer: "F.Cu".into(),
            },
        ];
        let bounds = BoardBounds {
            origin: Point::new(0.0, 0.0), width: 100.0, height: 100.0,
        };

        let graph = build_visibility_graph(&pins, &obstacles, &bounds, 0.5);
        // Should have pins + 4 obstacle corners = 6 nodes
        assert!(graph.node_count() >= 6);
        // Direct path blocked, but paths around obstacle exist
        assert!(graph.edge_count() > 0);
    }
}
```

- [ ] **Step 2: Commit**

```bash
git add crates/router/
git commit -m "feat: visibility graph construction from obstacles"
```

---

### Task 4: A* Shortest Path

**Files:**
- Modify: `crates/router/src/astar.rs`

- [ ] **Step 1: Implement A***

```rust
// crates/router/src/astar.rs
use std::collections::{BinaryHeap, HashMap};
use std::cmp::Ordering;
use crate::geometry::Point;
use crate::visibility::VisibilityGraph;

#[derive(Debug, Clone)]
struct State {
    node: usize,
    cost: f64,
}

impl PartialEq for State {
    fn eq(&self, other: &Self) -> bool {
        self.cost == other.cost
    }
}
impl Eq for State {}

impl Ord for State {
    fn cmp(&self, other: &Self) -> Ordering {
        other.cost.partial_cmp(&self.cost).unwrap_or(Ordering::Equal)
    }
}
impl PartialOrd for State {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// Find shortest path from start to goal on the visibility graph using A*.
/// Returns (path as node indices, total cost) or None.
pub fn astar(
    graph: &VisibilityGraph,
    start: usize,
    goal: usize,
    congestion_costs: &HashMap<(usize, usize), f64>,
) -> Option<(Vec<usize>, f64)> {
    let goal_point = &graph.nodes[goal];

    let mut open = BinaryHeap::new();
    let mut g_score: HashMap<usize, f64> = HashMap::new();
    let mut came_from: HashMap<usize, usize> = HashMap::new();

    g_score.insert(start, 0.0);
    let h = graph.nodes[start].distance_to(goal_point);
    open.push(State { node: start, cost: h });

    while let Some(State { node, .. }) = open.pop() {
        if node == goal {
            let mut path = vec![goal];
            let mut current = goal;
            while let Some(&prev) = came_from.get(&current) {
                path.push(prev);
                current = prev;
            }
            path.reverse();
            return Some((path, g_score[&goal]));
        }

        let current_g = g_score[&node];

        for (neighbor, base_dist) in graph.neighbors(node) {
            // Add congestion cost
            let edge_key = if node < neighbor { (node, neighbor) } else { (neighbor, node) };
            let congestion = congestion_costs.get(&edge_key).copied().unwrap_or(0.0);
            let edge_cost = base_dist + congestion;

            let tentative_g = current_g + edge_cost;

            if tentative_g < g_score.get(&neighbor).copied().unwrap_or(f64::INFINITY) {
                came_from.insert(neighbor, node);
                g_score.insert(neighbor, tentative_g);
                let h = graph.nodes[neighbor].distance_to(goal_point);
                open.push(State { node: neighbor, cost: tentative_g + h });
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

    #[test]
    fn test_astar_direct_path() {
        let graph = VisibilityGraph {
            nodes: vec![Point::new(0.0, 0.0), Point::new(10.0, 0.0)],
            edges: vec![(0, 1, 10.0)],
            node_labels: vec!["A".into(), "B".into()],
        };
        let result = astar(&graph, 0, 1, &HashMap::new());
        assert!(result.is_some());
        let (path, cost) = result.unwrap();
        assert_eq!(path, vec![0, 1]);
        assert!((cost - 10.0).abs() < 0.01);
    }

    #[test]
    fn test_astar_no_path() {
        let graph = VisibilityGraph {
            nodes: vec![Point::new(0.0, 0.0), Point::new(10.0, 0.0)],
            edges: vec![], // no edges
            node_labels: vec!["A".into(), "B".into()],
        };
        let result = astar(&graph, 0, 1, &HashMap::new());
        assert!(result.is_none());
    }

    #[test]
    fn test_astar_with_congestion() {
        let graph = VisibilityGraph {
            nodes: vec![
                Point::new(0.0, 0.0),
                Point::new(5.0, 5.0),
                Point::new(5.0, -5.0),
                Point::new(10.0, 0.0),
            ],
            edges: vec![
                (0, 1, 7.07), (1, 3, 7.07),  // upper path
                (0, 2, 7.07), (2, 3, 7.07),  // lower path
            ],
            node_labels: vec!["S".into(), "U".into(), "L".into(), "G".into()],
        };
        // Without congestion, both paths equal
        let (path1, _) = astar(&graph, 0, 3, &HashMap::new()).unwrap();

        // Add congestion to upper path
        let mut congestion = HashMap::new();
        congestion.insert((0, 1), 100.0);
        let (path2, _) = astar(&graph, 0, 3, &congestion).unwrap();

        // Path should avoid congested upper route
        assert!(path2.contains(&2)); // should take lower path
    }
}
```

- [ ] **Step 2: Commit**

```bash
git add crates/router/
git commit -m "feat: A* shortest path with congestion costs"
```

---

### Task 5: Congestion Heatmap

**Files:**
- Modify: `crates/router/src/heatmap.rs`

- [ ] **Step 1: Implement heatmap**

```rust
// crates/router/src/heatmap.rs

/// Grid-based congestion heatmap for routing feedback.
#[derive(Debug, Clone)]
pub struct Heatmap {
    grid: Vec<Vec<f64>>,
    pub resolution: f64,  // mm per cell
    pub cols: usize,
    pub rows: usize,
    origin_x: f64,
    origin_y: f64,
}

impl Heatmap {
    pub fn new(width: f64, height: f64, resolution: f64) -> Self {
        let cols = (width / resolution).ceil() as usize + 1;
        let rows = (height / resolution).ceil() as usize + 1;
        Heatmap {
            grid: vec![vec![0.0; cols]; rows],
            resolution,
            cols,
            rows,
            origin_x: 0.0,
            origin_y: 0.0,
        }
    }

    pub fn add_trace(&mut self, points: &[(f64, f64)], weight: f64) {
        for pair in points.windows(2) {
            let (x1, y1) = pair[0];
            let (x2, y2) = pair[1];
            self.add_segment(x1, y1, x2, y2, weight);
        }
    }

    fn add_segment(&mut self, x1: f64, y1: f64, x2: f64, y2: f64, weight: f64) {
        let steps = ((x2 - x1).abs().max((y2 - y1).abs()) / self.resolution).ceil() as usize;
        let steps = steps.max(1);
        for i in 0..=steps {
            let t = i as f64 / steps as f64;
            let x = x1 + t * (x2 - x1);
            let y = y1 + t * (y2 - y1);
            let col = ((x - self.origin_x) / self.resolution) as usize;
            let row = ((y - self.origin_y) / self.resolution) as usize;
            if row < self.rows && col < self.cols {
                self.grid[row][col] += weight;
            }
        }
    }

    pub fn cost_at(&self, x: f64, y: f64) -> f64 {
        let col = ((x - self.origin_x) / self.resolution) as usize;
        let row = ((y - self.origin_y) / self.resolution) as usize;
        if row < self.rows && col < self.cols {
            self.grid[row][col]
        } else {
            0.0
        }
    }

    pub fn max_congestion(&self) -> f64 {
        self.grid.iter()
            .flat_map(|row| row.iter())
            .copied()
            .fold(0.0_f64, f64::max)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_heatmap_add_trace() {
        let mut hm = Heatmap::new(100.0, 100.0, 1.0);
        hm.add_trace(&[(10.0, 10.0), (20.0, 10.0)], 1.0);
        assert!(hm.cost_at(15.0, 10.0) > 0.0);
        assert!(hm.cost_at(50.0, 50.0) == 0.0);
    }
}
```

- [ ] **Step 2: Commit**

```bash
git add crates/router/
git commit -m "feat: congestion heatmap for routing feedback"
```

---

### Task 6: Sequential Router with Negotiation

**Files:**
- Modify: `crates/router/src/router.rs`

The main router: route nets sequentially on the visibility graph, with negotiation-based ripup-and-reroute over multiple iterations.

- [ ] **Step 1: Implement the router**

```rust
// crates/router/src/router.rs
use std::collections::HashMap;
use crate::geometry::Point;
use crate::obstacles::{extract_obstacles, BoardBounds, Obstacle};
use crate::visibility::{build_visibility_graph, VisibilityGraph};
use crate::astar;
use crate::heatmap::Heatmap;
use designgraph::DesignGraph;

#[derive(Debug, Clone)]
pub struct RouteResult {
    pub net_name: String,
    pub points: Vec<(f64, f64)>,
    pub layer: String,
    pub width: f64,
}

#[derive(Debug)]
pub struct RoutingResult {
    pub routes: Vec<RouteResult>,
    pub failed: Vec<String>,
    pub iterations: usize,
}

#[derive(Debug, Clone)]
pub struct RoutingConfig {
    pub clearance: f64,
    pub trace_width: f64,
    pub via_cost: f64,
    pub max_iterations: usize,
    pub congestion_exponent: f64,
}

impl Default for RoutingConfig {
    fn default() -> Self {
        Self {
            clearance: 0.2,
            trace_width: 0.2,
            via_cost: 20.0,
            max_iterations: 10,
            congestion_exponent: 2.0,
        }
    }
}

/// Route all nets in the DesignGraph.
pub fn route_design(design: &DesignGraph, config: &RoutingConfig) -> RoutingResult {
    let (obstacles, bounds) = extract_obstacles(design);

    // Collect pin locations for each net
    let net_pins = collect_net_pins(design);

    // Build visibility graph with all pins + obstacle corners
    let all_pins: Vec<(Point, String)> = net_pins.iter()
        .flat_map(|(net, pins)| {
            pins.iter().map(move |p| (*p, net.clone()))
        })
        .collect();

    let vis_graph = build_visibility_graph(&all_pins, &obstacles, &bounds, config.clearance);

    // Negotiation loop
    let mut congestion_costs: HashMap<(usize, usize), f64> = HashMap::new();
    let mut best_routes: Vec<RouteResult> = Vec::new();
    let mut best_failed: Vec<String> = Vec::new();
    let mut best_failed_count = usize::MAX;

    for iteration in 0..config.max_iterations {
        let mut routes = Vec::new();
        let mut failed = Vec::new();
        let mut heatmap = Heatmap::new(bounds.width, bounds.height, 1.0);

        for (net_name, pins) in &net_pins {
            if pins.len() < 2 { continue; }

            // Find node indices for this net's pins
            let pin_indices: Vec<usize> = pins.iter()
                .filter_map(|pin| {
                    vis_graph.nodes.iter().position(|n|
                        (n.x - pin.x).abs() < 0.01 && (n.y - pin.y).abs() < 0.01
                    )
                })
                .collect();

            if pin_indices.len() < 2 {
                failed.push(net_name.clone());
                continue;
            }

            // Route point-to-point between consecutive pins
            let mut net_points = Vec::new();
            let mut success = true;

            for pair in pin_indices.windows(2) {
                match astar::astar(&vis_graph, pair[0], pair[1], &congestion_costs) {
                    Some((path, _)) => {
                        for &idx in &path {
                            let p = &vis_graph.nodes[idx];
                            net_points.push((p.x, p.y));
                        }
                    }
                    None => {
                        success = false;
                        break;
                    }
                }
            }

            if success && !net_points.is_empty() {
                heatmap.add_trace(&net_points, 1.0);
                routes.push(RouteResult {
                    net_name: net_name.clone(),
                    points: net_points,
                    layer: "F.Cu".to_string(),
                    width: config.trace_width,
                });
            } else {
                failed.push(net_name.clone());
            }
        }

        // Update congestion costs for next iteration
        if failed.len() < best_failed_count {
            best_failed_count = failed.len();
            best_routes = routes.clone();
            best_failed = failed.clone();
        }

        if failed.is_empty() {
            return RoutingResult {
                routes,
                failed,
                iterations: iteration + 1,
            };
        }

        // Increase congestion on used edges
        for route in &routes {
            for pair in route.points.windows(2) {
                // Find closest edge in visibility graph
                // Simplified: add congestion to the general area
                let mx = (pair[0].0 + pair[1].0) / 2.0;
                let my = (pair[0].1 + pair[1].1) / 2.0;
                let congestion = heatmap.cost_at(mx, my);
                if congestion > 1.0 {
                    // Find edge index and increase cost
                    for &(a, b, _) in &vis_graph.edges {
                        let ea = &vis_graph.nodes[a];
                        let eb = &vis_graph.nodes[b];
                        let emx = (ea.x + eb.x) / 2.0;
                        let emy = (ea.y + eb.y) / 2.0;
                        if (emx - mx).abs() < 2.0 && (emy - my).abs() < 2.0 {
                            let key = if a < b { (a, b) } else { (b, a) };
                            let cost = congestion_costs.entry(key).or_insert(0.0);
                            *cost += congestion * config.congestion_exponent;
                        }
                    }
                }
            }
        }
    }

    RoutingResult {
        routes: best_routes,
        failed: best_failed,
        iterations: config.max_iterations,
    }
}

/// Extract pin positions for each net from the DesignGraph.
fn collect_net_pins(design: &DesignGraph) -> Vec<(String, Vec<Point>)> {
    let mut net_pins = Vec::new();

    for net in &design.nets {
        let mut pins = Vec::new();
        for pin_ref in &net.pins {
            // pin_ref format: "alias.REF.pinN"
            let parts: Vec<&str> = pin_ref.rsplitn(2, '.').collect();
            if parts.len() < 2 { continue; }
            let comp_ref = parts[1]; // everything before last dot

            if let Some(pos) = design.placement.positions.get(comp_ref) {
                pins.push(Point::new(pos.x, pos.y));
            }
        }
        if !pins.is_empty() {
            net_pins.push((net.name.clone(), pins));
        }
    }

    net_pins
}

#[cfg(test)]
mod tests {
    use super::*;
    use designgraph::model::{
        DesignGraph, board::Board, component::Component, net::Net,
        constraint::Constraints, placement::{Placement, Position}, routing::Routing,
    };

    fn test_design() -> DesignGraph {
        let mut design = DesignGraph {
            board: Board {
                name: "test".into(), description: None, revision: None,
                width: 50.0, height: 40.0, layers: 2,
                stackup: vec!["F.Cu".into(), "B.Cu".into()],
            },
            components: vec![
                Component { ref_: "R1".into(), value: "10k".into(),
                    footprint: "R_0402".into(), mpn: None,
                    subcircuit: None, pins: Default::default() },
                Component { ref_: "R2".into(), value: "10k".into(),
                    footprint: "R_0402".into(), mpn: None,
                    subcircuit: None, pins: Default::default() },
            ],
            nets: vec![
                Net { name: "VCC".into(),
                    pins: vec!["R1.pin1".into(), "R2.pin1".into()],
                    port: None, class: None },
            ],
            constraints: Constraints::default(),
            placement: Placement::default(),
            routing: Routing::default(),
            violations: vec![],
        };

        design.placement.positions.insert("R1".into(),
            Position { x: 10.0, y: 20.0, rotation: 0.0 });
        design.placement.positions.insert("R2".into(),
            Position { x: 40.0, y: 20.0, rotation: 0.0 });

        design
    }

    #[test]
    fn test_route_simple_design() {
        let design = test_design();
        let config = RoutingConfig::default();
        let result = route_design(&design, &config);

        assert!(result.failed.is_empty(),
            "Expected 0 failed nets, got {:?}", result.failed);
        assert_eq!(result.routes.len(), 1);
        assert_eq!(result.routes[0].net_name, "VCC");
        assert!(result.routes[0].points.len() >= 2);
    }
}
```

- [ ] **Step 2: Run all tests**

```bash
cargo test -p pcb-router
```

- [ ] **Step 3: Commit**

```bash
git add crates/router/
git commit -m "feat: sequential router with negotiation-based congestion feedback"
```

---

### Task 7: DesignGraph Integration + CLI

**Files:**
- Modify: `crates/router/src/lib.rs`
- Create: `crates/router/src/bin/route.rs`
- Modify: `mise.toml`

- [ ] **Step 1: Add public API**

Update `crates/router/src/lib.rs`:

```rust
pub mod geometry;
pub mod obstacles;
pub mod visibility;
pub mod astar;
pub mod router;
pub mod heatmap;

pub use router::{route_design, RoutingConfig, RoutingResult};
```

- [ ] **Step 2: Create CLI binary**

Create `crates/router/src/bin/route.rs`:

```rust
use std::path::Path;
use designgraph::load_design;
use pcb_router::{route_design, RoutingConfig};

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let toml_path = args.get(1).expect("Usage: route <design.toml> [output.kicad_pcb]");
    let output_path = args.get(2).map(|s| s.as_str()).unwrap_or("routed.kicad_pcb");

    println!("Loading design from {}...", toml_path);
    let mut design = load_design(Path::new(toml_path)).unwrap();

    println!("Components: {}, Nets: {}", design.components.len(), design.nets.len());

    let config = RoutingConfig::default();
    println!("Routing with config: clearance={}mm, trace_width={}mm, max_iter={}",
        config.clearance, config.trace_width, config.max_iterations);

    let result = route_design(&design, &config);

    println!("Routed: {} nets, Failed: {} nets, Iterations: {}",
        result.routes.len(), result.failed.len(), result.iterations);

    if !result.failed.is_empty() {
        println!("Failed nets:");
        for net in &result.failed {
            println!("  - {}", net);
        }
    }

    // Write routes back to DesignGraph and export
    for route in &result.routes {
        design.routing.traces.push(designgraph::model::routing::Trace {
            net: route.net_name.clone(),
            layer: route.layer.clone(),
            width: route.width,
            points: route.points.clone(),
        });
    }

    let pcb = design.to_kicad_pcb();
    std::fs::write(output_path, &pcb).unwrap();
    println!("Written to {}", output_path);
}
```

- [ ] **Step 3: Add mise task**

Add to `mise.toml`:

```toml
[tasks."designgraph:route"]
description = "Route the design using the Rust topological router"
run = "cargo run -p pcb-router --bin route -- hardware/design/kehvm.toml hardware/kvm-carrier-routed.kicad_pcb"
```

- [ ] **Step 4: Build and verify**

```bash
cargo build -p pcb-router
cargo test -p pcb-router
```

- [ ] **Step 5: Commit**

```bash
git add crates/router/ mise.toml
git commit -m "feat: router CLI + DesignGraph integration + mise task"
```
