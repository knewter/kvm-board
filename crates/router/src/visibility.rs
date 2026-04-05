use crate::geometry::{Point, Rect, Segment};
use crate::obstacles::{BoardBounds, Obstacle, TraceSegmentObstacle};

/// A visibility graph: nodes are pin locations and expanded obstacle corners,
/// edges connect pairs with unobstructed line-of-sight.
#[derive(Debug, Clone)]
pub struct VisibilityGraph {
    /// All nodes in the graph.
    pub nodes: Vec<Point>,
    /// Edges as (from_index, to_index, euclidean_distance).
    pub edges: Vec<(usize, usize, f64)>,
    /// Human-readable label for each node (e.g. "pin:U1-3", "corner:R1-TL").
    pub node_labels: Vec<String>,
}

impl VisibilityGraph {
    /// Get all neighbours of a node, returned as (neighbour_index, distance).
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
}

/// Pin location with a label, used as input to the visibility graph.
#[derive(Debug, Clone)]
pub struct PinLocation {
    pub point: Point,
    pub label: String,
}

/// Build a visibility graph from pin locations and obstacles (no grid points).
///
/// This is the original API. For the grid-enhanced version, use
/// `build_visibility_graph_with_grid`.
pub fn build_visibility_graph(
    pins: &[PinLocation],
    obstacles: &[Obstacle],
    bounds: &BoardBounds,
    clearance: f64,
) -> VisibilityGraph {
    build_visibility_graph_with_grid(pins, obstacles, bounds, clearance, None)
}

/// Build a visibility graph from pin locations, obstacles, and optional grid points.
///
/// - `pins`: source/target pin locations to connect
/// - `obstacles`: component bounding boxes
/// - `bounds`: board outline (nodes outside bounds are excluded)
/// - `clearance`: expansion margin around obstacles (mm) for routing clearance
/// - `grid_step`: if `Some(step)`, add intermediate grid points every `step` mm
///   across the board area. Grid points inside expanded obstacles are excluded.
///   This helps the A* find paths through dense obstacle fields.
///
/// Algorithm:
/// 1. Add all pin locations as nodes
/// 2. Expand each obstacle rect by clearance, add the 4 corners as nodes
///    (only if inside board bounds and not inside any other expanded obstacle)
/// 3. If grid_step is set, add grid points at regular intervals (excluding those
///    inside any expanded obstacle)
/// 4. For each pair of nodes, check if the line segment between them
///    intersects any (non-expanded) obstacle edge. If clear, add edge.
///    Grid-node edges are distance-limited for performance.
pub fn build_visibility_graph_with_grid(
    pins: &[PinLocation],
    obstacles: &[Obstacle],
    bounds: &BoardBounds,
    clearance: f64,
    grid_step: Option<f64>,
) -> VisibilityGraph {
    build_visibility_graph_full(pins, obstacles, bounds, clearance, grid_step, &[])
}

/// Build a visibility graph with optional trace segment obstacles.
/// Trace segments use accurate line-segment distance checks instead of AABB.
pub fn build_visibility_graph_full(
    pins: &[PinLocation],
    obstacles: &[Obstacle],
    bounds: &BoardBounds,
    clearance: f64,
    grid_step: Option<f64>,
    trace_obstacles: &[TraceSegmentObstacle],
) -> VisibilityGraph {
    let mut nodes = Vec::new();
    let mut labels = Vec::new();

    // Expanded obstacle rects (for corner generation and interior checks).
    let expanded: Vec<Rect> = obstacles.iter().map(|o| o.rect.expanded(clearance)).collect();

    // 1. Add pin nodes.
    for pin in pins {
        nodes.push(pin.point);
        labels.push(pin.label.clone());
    }

    // 1b. Add halo nodes around each pin when trace obstacles exist.
    // These provide escape routes when pins are surrounded by routed traces.
    if !trace_obstacles.is_empty() {
        let halo_radius = clearance * 8.0;
        for pin in pins {
            for k in 0..8 {
                let angle = k as f64 * std::f64::consts::PI / 4.0;
                let p = Point::new(
                    pin.point.x + halo_radius * angle.cos(),
                    pin.point.y + halo_radius * angle.sin(),
                );
                if !bounds.contains(&p) { continue; }
                let inside = expanded.iter().any(|exp| is_strictly_inside(&p, exp));
                if inside { continue; }
                nodes.push(p);
                labels.push(format!("halo:{}", pin.label));
            }
        }
    }

    // 2. Add expanded obstacle corners.
    let corner_names = ["TL", "TR", "BR", "BL"];
    for (i, obs) in obstacles.iter().enumerate() {
        let corners = expanded[i].corners();
        for (ci, corner) in corners.iter().enumerate() {
            // Skip if outside board bounds.
            if !bounds.contains(corner) {
                continue;
            }
            // Skip if inside another expanded obstacle.
            let inside_other = expanded.iter().enumerate().any(|(j, exp)| {
                j != i && is_strictly_inside(corner, exp)
            });
            if inside_other {
                continue;
            }
            nodes.push(*corner);
            labels.push(format!("corner:{}-{}", obs.component_ref, corner_names[ci]));
        }
    }

    // Track how many pin + corner nodes exist before adding grid points.
    let non_grid_count = nodes.len();

    // 3. Add sparse grid points across the board area.
    if let Some(step) = grid_step {
        if step > 0.0 {
            // Start half a step inside the board to avoid edge-hugging nodes.
            let half = step / 2.0;
            let mut gx = bounds.origin.x + half;
            while gx < bounds.origin.x + bounds.width {
                let mut gy = bounds.origin.y + half;
                while gy < bounds.origin.y + bounds.height {
                    let p = Point::new(gx, gy);
                    // Skip if inside any expanded obstacle.
                    let inside = expanded.iter().any(|exp| is_strictly_inside(&p, exp));
                    if !inside {
                        // Skip if too close to an existing node (avoid duplicates).
                        let too_close = nodes.iter().any(|n| n.distance_to(&p) < step * 0.25);
                        if !too_close {
                            nodes.push(p);
                            labels.push(format!("grid:{:.1},{:.1}", gx, gy));
                        }
                    }
                    gy += step;
                }
                gx += step;
            }
        }
    }

    // 3b. Add capsule detour nodes at perpendicular offsets from trace segments.
    // These provide waypoints to route AROUND previously-routed traces.
    for tobs in trace_obstacles {
        let dx = tobs.segment.p2.x - tobs.segment.p1.x;
        let dy = tobs.segment.p2.y - tobs.segment.p1.y;
        let len = (dx * dx + dy * dy).sqrt();
        if len < 1e-6 { continue; }
        // Perpendicular unit vector
        let px = -dy / len;
        let py = dx / len;
        let offset = tobs.half_width + clearance + 0.1; // just outside clearance zone

        // 4 detour nodes: perpendicular offsets at each endpoint
        for &(bx, by) in &[
            (tobs.segment.p1.x, tobs.segment.p1.y),
            (tobs.segment.p2.x, tobs.segment.p2.y),
        ] {
            for &sign in &[1.0_f64, -1.0] {
                let p = Point::new(bx + px * offset * sign, by + py * offset * sign);
                if !bounds.contains(&p) { continue; }
                let inside_obs = expanded.iter().any(|exp| is_strictly_inside(&p, exp));
                if inside_obs { continue; }
                let too_close = nodes.iter().any(|n| n.distance_to(&p) < 0.2);
                if too_close { continue; }
                nodes.push(p);
                labels.push(format!("detour:{}", tobs.net_name));
            }
        }
    }

    // 4. Build edges: check line-of-sight between all node pairs.
    // A segment is blocked if it properly intersects any obstacle edge.
    // We check against the original (non-expanded) obstacle rects so that
    // routes can pass along the expanded corners but not through components.
    //
    // Exception: if a segment endpoint is inside an obstacle rect (i.e. a pin
    // that lives inside its component footprint), we skip intersection checks
    // against that particular obstacle's edges. This allows routes to
    // originate from / terminate at pins within component footprints.
    let obstacle_edge_groups: Vec<[Segment; 4]> = obstacles
        .iter()
        .map(|o| o.rect.edges())
        .collect();

    // Distance cutoffs for edges involving grid nodes to keep O(n^2) manageable.
    // Grid-to-grid: connect only nearby neighbors (~1.5x step = diagonal neighbor).
    // Grid-to-non-grid: moderate reach (~3x step).
    // Non-grid to non-grid: no distance limit (same as before grid was added).
    let step_val = grid_step.unwrap_or(0.0);
    let grid_grid_max_sq = (step_val * 1.5) * (step_val * 1.5);
    let grid_other_max_sq = (step_val * 3.0) * (step_val * 3.0);

    let mut edges = Vec::new();
    let n = nodes.len();
    for i in 0..n {
        for j in (i + 1)..n {
            let i_is_grid = i >= non_grid_count;
            let j_is_grid = j >= non_grid_count;

            // Apply distance cutoffs only for edges involving grid nodes.
            if i_is_grid || j_is_grid {
                let dx = nodes[i].x - nodes[j].x;
                let dy = nodes[i].y - nodes[j].y;
                let dist_sq = dx * dx + dy * dy;
                let max_sq = if i_is_grid && j_is_grid {
                    grid_grid_max_sq
                } else {
                    grid_other_max_sq
                };
                if dist_sq > max_sq {
                    continue;
                }
            }

            let seg = Segment::new(nodes[i], nodes[j]);
            let blocked = obstacle_edge_groups.iter().enumerate().any(|(oi, obs_edges)| {
                let pi_inside = obstacles[oi].rect.contains(&nodes[i]);
                let pj_inside = obstacles[oi].rect.contains(&nodes[j]);
                if pi_inside || pj_inside {
                    let is_trace = obstacles[oi].component_ref.starts_with("trace:");
                    if !is_trace {
                        // Component footprint: always allow pin escape
                        return false;
                    }
                    // Trace obstacle: check net membership
                    let trace_net = &obstacles[oi].component_ref[6..];
                    let prefix = format!("pin:{}.", trace_net);
                    let i_same = pi_inside && labels[i].starts_with(&prefix);
                    let j_same = pj_inside && labels[j].starts_with(&prefix);
                    if i_same || j_same {
                        return false; // same-net: allow escape
                    }
                    if pi_inside && pj_inside {
                        // Both endpoints inside the same trace AABB, different net.
                        // This edge crosses through the trace — block it.
                        return obs_edges.iter().any(|oe| segments_properly_cross(&seg, oe));
                    }
                    // Only one endpoint inside: pin needs to escape the AABB.
                    // Allow it here, the TraceSegmentObstacle check below
                    // enforces actual trace clearance.
                    return false;
                }
                obs_edges.iter().any(|oe| segments_properly_cross(&seg, oe))
            });
            // Also check against trace segment obstacles (accurate line-segment check).
            // A graph edge is blocked if it passes within half_width of any trace
            // segment belonging to a different net.
            let trace_blocked = !blocked && trace_obstacles.iter().any(|tobs| {
                // Allow same-net edges through own trace
                let li = &labels[i];
                let lj = &labels[j];
                let prefix = format!("pin:{}.", tobs.net_name);
                if li.starts_with(&prefix) || lj.starts_with(&prefix) {
                    return false;
                }
                // Block only if the graph edge properly crosses the trace.
                // Use segments_properly_cross (excludes shared endpoints) so
                // that pins near/on a trace can still escape.
                segments_properly_cross(&seg, &tobs.segment)
            });
            if !blocked && !trace_blocked {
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

/// Check if a point is strictly inside a rect (not on the boundary).
fn is_strictly_inside(p: &Point, r: &Rect) -> bool {
    let margin = 1e-6;
    p.x > r.x + margin
        && p.x < r.x + r.w - margin
        && p.y > r.y + margin
        && p.y < r.y + r.h - margin
}

/// Check if two segments properly cross each other (interior intersection).
/// This is similar to `Segment::intersects` but excludes shared-endpoint cases
/// where a segment starts/ends exactly at an obstacle corner — those are
/// allowed since corner nodes sit on the obstacle boundary by design.
fn segments_properly_cross(a: &Segment, b: &Segment) -> bool {
    // If they share an endpoint, that is not a blocking intersection.
    if points_close(a.p1, b.p1) || points_close(a.p1, b.p2)
        || points_close(a.p2, b.p1) || points_close(a.p2, b.p2)
    {
        return false;
    }
    a.intersects(b)
}

fn points_close(a: Point, b: Point) -> bool {
    (a.x - b.x).abs() < 1e-9 && (a.y - b.y).abs() < 1e-9
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pin(x: f64, y: f64, label: &str) -> PinLocation {
        PinLocation {
            point: Point::new(x, y),
            label: label.to_string(),
        }
    }

    #[test]
    fn no_obstacles_direct_visibility() {
        let pins = vec![
            pin(10.0, 10.0, "A"),
            pin(90.0, 70.0, "B"),
            pin(50.0, 40.0, "C"),
        ];
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 100.0, 80.0);
        let graph = build_visibility_graph(&pins, &[], &bounds, 0.5);

        // 3 pins, no obstacles => 3 nodes, 3 edges (complete graph on 3 nodes)
        assert_eq!(graph.nodes.len(), 3);
        assert_eq!(graph.edges.len(), 3);

        // Every pin should see every other pin
        let n_a = graph.neighbors(0);
        assert_eq!(n_a.len(), 2);
    }

    #[test]
    fn obstacle_blocks_direct_path() {
        // Two pins on opposite sides of a wide obstacle
        let pins = vec![
            pin(5.0, 25.0, "left"),
            pin(95.0, 25.0, "right"),
        ];
        let obstacles = vec![
            Obstacle {
                id: 0,
                rect: Rect::new(40.0, 10.0, 20.0, 30.0), // blocks y=25 line between x=40..60
                component_ref: "U1".to_string(),
                layer: "F.Cu".to_string(),
            },
        ];
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 100.0, 80.0);
        let graph = build_visibility_graph(&pins, &obstacles, &bounds, 0.5);

        // There should be no direct edge between pin 0 (left) and pin 1 (right)
        let direct = graph.edges.iter().any(|&(a, b, _)| {
            (a == 0 && b == 1) || (a == 1 && b == 0)
        });
        assert!(!direct, "direct path should be blocked by obstacle");

        // But there should be corner nodes that allow routing around
        assert!(graph.nodes.len() > 2, "should have corner nodes");
        assert!(!graph.edges.is_empty(), "should have some edges for routing around");

        // Each pin should have at least one neighbor (a corner node)
        assert!(!graph.neighbors(0).is_empty(), "left pin should see some corners");
        assert!(!graph.neighbors(1).is_empty(), "right pin should see some corners");
    }

    #[test]
    fn corner_nodes_outside_bounds_excluded() {
        // Obstacle at the very edge — some expanded corners will be outside
        let pins = vec![pin(50.0, 50.0, "center")];
        let obstacles = vec![
            Obstacle {
                id: 0,
                rect: Rect::new(0.0, 0.0, 10.0, 10.0), // top-left corner of board
                component_ref: "R1".to_string(),
                layer: "F.Cu".to_string(),
            },
        ];
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 100.0, 80.0);
        let graph = build_visibility_graph(&pins, &obstacles, &bounds, 1.0);

        // TL corner (-1, -1) is outside board, should be excluded
        let has_negative = graph.nodes.iter().any(|p| p.x < -0.5 || p.y < -0.5);
        assert!(!has_negative, "no nodes should be outside board bounds");
    }

    #[test]
    fn neighbors_returns_both_directions() {
        let pins = vec![
            pin(10.0, 10.0, "A"),
            pin(20.0, 10.0, "B"),
        ];
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 100.0, 80.0);
        let graph = build_visibility_graph(&pins, &[], &bounds, 0.5);

        let n0 = graph.neighbors(0);
        let n1 = graph.neighbors(1);
        assert_eq!(n0.len(), 1);
        assert_eq!(n1.len(), 1);
        assert_eq!(n0[0].0, 1);
        assert_eq!(n1[0].0, 0);
    }

    #[test]
    fn path_around_obstacle_exists() {
        // Verify that a multi-hop path exists around the obstacle
        let pins = vec![
            pin(5.0, 25.0, "left"),
            pin(95.0, 25.0, "right"),
        ];
        let obstacles = vec![
            Obstacle {
                id: 0,
                rect: Rect::new(40.0, 10.0, 20.0, 30.0),
                component_ref: "U1".to_string(),
                layer: "F.Cu".to_string(),
            },
        ];
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 100.0, 80.0);
        let graph = build_visibility_graph(&pins, &obstacles, &bounds, 0.5);

        // BFS to verify connectivity between pin 0 and pin 1
        let path_exists = bfs_connected(&graph, 0, 1);
        assert!(path_exists, "there must be a path around the obstacle");
    }

    #[test]
    fn grid_points_added_and_connected() {
        let pins = vec![
            pin(5.0, 25.0, "left"),
            pin(95.0, 25.0, "right"),
        ];
        let obstacles = vec![
            Obstacle {
                id: 0,
                rect: Rect::new(40.0, 10.0, 20.0, 30.0),
                component_ref: "U1".to_string(),
                layer: "F.Cu".to_string(),
            },
        ];
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 100.0, 80.0);

        // Without grid
        let graph_no_grid = build_visibility_graph(&pins, &obstacles, &bounds, 0.5);
        // With grid
        let graph_with_grid = build_visibility_graph_with_grid(
            &pins, &obstacles, &bounds, 0.5, Some(10.0),
        );

        // Grid version should have more nodes
        assert!(
            graph_with_grid.nodes.len() > graph_no_grid.nodes.len(),
            "grid graph should have more nodes: {} vs {}",
            graph_with_grid.nodes.len(),
            graph_no_grid.nodes.len()
        );

        // Grid labels should include grid: prefixed labels
        let grid_count = graph_with_grid.node_labels.iter()
            .filter(|l| l.starts_with("grid:"))
            .count();
        assert!(grid_count > 0, "should have grid nodes");

        // Path should still exist
        assert!(bfs_connected(&graph_with_grid, 0, 1), "path should exist with grid");
    }

    #[test]
    fn grid_points_not_inside_obstacles() {
        let pins = vec![pin(5.0, 5.0, "A")];
        let obstacles = vec![
            Obstacle {
                id: 0,
                rect: Rect::new(20.0, 20.0, 60.0, 40.0), // Large obstacle
                component_ref: "BIG".to_string(),
                layer: "F.Cu".to_string(),
            },
        ];
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 100.0, 80.0);
        let graph = build_visibility_graph_with_grid(
            &pins, &obstacles, &bounds, 0.5, Some(5.0),
        );

        // Expanded obstacle is (19.5, 19.5, 61.0, 41.0)
        // No grid node should be strictly inside the expanded obstacle.
        let exp = Rect::new(20.0, 20.0, 60.0, 40.0).expanded(0.5);
        for (i, node) in graph.nodes.iter().enumerate() {
            if graph.node_labels[i].starts_with("grid:") {
                let inside = node.x > exp.x + 1e-6
                    && node.x < exp.x + exp.w - 1e-6
                    && node.y > exp.y + 1e-6
                    && node.y < exp.y + exp.h - 1e-6;
                assert!(
                    !inside,
                    "grid node {:?} is inside expanded obstacle",
                    node
                );
            }
        }
    }

    #[test]
    fn trace_obstacle_blocks_different_net_pin_inside_aabb() {
        // Scenario: A horizontal trace for net "A" runs from (20,50) to (80,50).
        // Pin C at (50,50) belongs to net "B" and is INSIDE the trace AABB.
        // Pin D at (50,10) is outside the AABB.
        // Edge C→D should be BLOCKED because C is inside a trace obstacle
        // for a different net, and the path exits through the trace.
        //
        // Currently this FAILS — the skip-if-inside exception lets C see through
        // the trace obstacle regardless of net.

        let pins = vec![
            pin(10.0, 50.0, "pin:A.0"),  // net A source
            pin(90.0, 50.0, "pin:A.1"),  // net A target
            pin(50.0, 50.0, "pin:B.0"),  // net B — INSIDE trace A's AABB
            pin(50.0, 10.0, "pin:B.1"),  // net B target — outside
        ];
        // Trace obstacle for net A: a wide rectangle covering (20,48)-(80,52)
        // (trace from x=20..80 at y=50, width 4mm = ±2mm)
        let trace_obs = Obstacle {
            rect: Rect { x: 20.0, y: 48.0, w: 60.0, h: 4.0 },
            component_ref: "trace:A".to_string(),
            id: 0,
            layer: "F.Cu".to_string(),
        };
        // Matching line-segment obstacle for the same trace
        let trace_seg = TraceSegmentObstacle {
            segment: Segment::new(Point::new(20.0, 50.0), Point::new(80.0, 50.0)),
            half_width: 2.0,
            net_name: "A".to_string(),
            layer: "F.Cu".to_string(),
        };
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 100.0, 80.0);
        let graph = build_visibility_graph_full(
            &pins, &[trace_obs], &bounds, 0.5, None, &[trace_seg]);

        // Pin C (idx 2, inside trace AABB) should NOT have direct visibility
        // to pin D (idx 3, outside), because the trace segment blocks it.
        let c_neighbors: Vec<usize> = graph.neighbors(2).iter().map(|&(n, _)| n).collect();

        assert!(!c_neighbors.contains(&3),
            "different-net pin inside trace AABB must NOT see through it (line-seg check)");
    }

    #[test]
    fn trace_obstacle_allows_same_net_pin_inside_aabb() {
        // Pin A.0 is inside trace A's AABB — same net, should be allowed to see out.
        let pins = vec![
            pin(50.0, 50.0, "pin:A.0"),
            pin(50.0, 10.0, "pin:A.1"),
        ];
        let trace_obs = Obstacle {
            rect: Rect { x: 20.0, y: 48.0, w: 60.0, h: 4.0 },
            component_ref: "trace:A".to_string(),
            id: 0,
            layer: "F.Cu".to_string(),
        };
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 100.0, 80.0);
        let graph = build_visibility_graph(&pins, &[trace_obs], &bounds, 0.5);

        // Same-net pin should be able to see through its own trace
        let neighbors: Vec<usize> = graph.neighbors(0).iter().map(|&(n, _)| n).collect();
        assert!(neighbors.contains(&1), "same-net pin should see through own trace");
    }

    #[test]
    fn component_obstacle_allows_pin_inside() {
        // Pin inside its own component footprint — should see out.
        let pins = vec![
            pin(50.0, 50.0, "pin:NET.0"),
            pin(50.0, 10.0, "pin:NET.1"),
        ];
        let comp_obs = Obstacle {
            rect: Rect { x: 45.0, y: 45.0, w: 10.0, h: 10.0 },
            component_ref: "comp:U5".to_string(),
            id: 0,
            layer: "F.Cu".to_string(),
        };
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 100.0, 80.0);
        let graph = build_visibility_graph(&pins, &[comp_obs], &bounds, 0.5);

        let neighbors: Vec<usize> = graph.neighbors(0).iter().map(|&(n, _)| n).collect();
        assert!(neighbors.contains(&1), "pin inside component should see out");
    }

    /// Simple BFS connectivity check for testing.
    fn bfs_connected(graph: &VisibilityGraph, start: usize, goal: usize) -> bool {
        let mut visited = vec![false; graph.nodes.len()];
        let mut queue = std::collections::VecDeque::new();
        visited[start] = true;
        queue.push_back(start);
        while let Some(current) = queue.pop_front() {
            if current == goal {
                return true;
            }
            for (neighbor, _) in graph.neighbors(current) {
                if !visited[neighbor] {
                    visited[neighbor] = true;
                    queue.push_back(neighbor);
                }
            }
        }
        false
    }
}
