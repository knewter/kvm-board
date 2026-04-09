//! WASM bindings for the PCB visibility-graph router.
//!
//! Exposes a minimal API for interactive route visualization:
//! - Add axis-aligned rectangle obstacles
//! - Route between two points using visibility-graph A*
//! - Returns the path as a JSON array of [x, y] pairs
//!
//! This crate intentionally does NOT depend on the main `pcb-router` crate
//! to keep the WASM binary small and avoid pulling in rayon/designgraph.
//! The core VG routing algorithm is reimplemented here in a minimal form.

use rstar::{RTreeObject, AABB};
use serde::{Deserialize, Serialize};
use std::cmp::Ordering;
use std::collections::BinaryHeap;
use wasm_bindgen::prelude::*;

// ---------------------------------------------------------------------------
// Obstacle
// ---------------------------------------------------------------------------

#[derive(Clone, Debug)]
struct Obstacle {
    x_min: f64,
    y_min: f64,
    x_max: f64,
    y_max: f64,
    net: String,
}

impl RTreeObject for Obstacle {
    type Envelope = AABB<[f64; 2]>;
    fn envelope(&self) -> Self::Envelope {
        AABB::from_corners([self.x_min, self.y_min], [self.x_max, self.y_max])
    }
}

impl Obstacle {
    fn corners(&self) -> [(f64, f64); 4] {
        [
            (self.x_min, self.y_min),
            (self.x_max, self.y_min),
            (self.x_max, self.y_max),
            (self.x_min, self.y_max),
        ]
    }

    fn contains_strict(&self, x: f64, y: f64) -> bool {
        x > self.x_min && x < self.x_max && y > self.y_min && y < self.y_max
    }
}

// ---------------------------------------------------------------------------
// A* on visibility graph
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct AStarNode {
    x: f64,
    y: f64,
    g: f64,
    f: f64,
    #[allow(dead_code)]
    parent: Option<usize>,
}

impl PartialEq for AStarNode {
    fn eq(&self, other: &Self) -> bool {
        self.f == other.f
    }
}
impl Eq for AStarNode {}

impl Ord for AStarNode {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f
            .partial_cmp(&self.f)
            .unwrap_or(Ordering::Equal)
    }
}
impl PartialOrd for AStarNode {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

fn dist(x1: f64, y1: f64, x2: f64, y2: f64) -> f64 {
    ((x1 - x2).powi(2) + (y1 - y2).powi(2)).sqrt()
}

/// Check if a line segment from (x1,y1) to (x2,y2) intersects an obstacle.
fn segment_intersects_obstacle(
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
    obs: &Obstacle,
) -> bool {
    // Quick AABB check for the segment
    let seg_xmin = x1.min(x2);
    let seg_xmax = x1.max(x2);
    let seg_ymin = y1.min(y2);
    let seg_ymax = y1.max(y2);

    if seg_xmax < obs.x_min || seg_xmin > obs.x_max || seg_ymax < obs.y_min || seg_ymin > obs.y_max
    {
        return false;
    }

    // Check if the segment passes through the interior of the obstacle.
    // Use the separating-axis approach for segment vs AABB.
    let dx = x2 - x1;
    let dy = y2 - y1;
    let cx = (obs.x_min + obs.x_max) / 2.0;
    let cy = (obs.y_min + obs.y_max) / 2.0;
    let hw = (obs.x_max - obs.x_min) / 2.0;
    let hh = (obs.y_max - obs.y_min) / 2.0;

    let mx = (x1 + x2) / 2.0 - cx;
    let my = (y1 + y2) / 2.0 - cy;

    let adx = dx.abs() / 2.0;
    let ady = dy.abs() / 2.0;

    if mx.abs() > hw + adx {
        return false;
    }
    if my.abs() > hh + ady {
        return false;
    }

    let eps = 1e-9;
    if (dx * my - dy * mx).abs() > hw * ady + hh * adx + eps {
        return false;
    }

    true
}

/// Route between two points avoiding obstacles for a given net.
fn route_vg(
    src: (f64, f64),
    tgt: (f64, f64),
    obstacles: &[Obstacle],
    net: &str,
) -> Option<Vec<(f64, f64)>> {
    let relevant: Vec<&Obstacle> = obstacles.iter().filter(|o| o.net != net).collect();

    // Build node list: src + obstacle corners + tgt
    let mut nodes: Vec<(f64, f64)> = vec![src];
    for obs in &relevant {
        for c in obs.corners() {
            // Only add corners that are not inside another obstacle
            let inside = relevant
                .iter()
                .any(|o| o.contains_strict(c.0, c.1));
            if !inside {
                nodes.push(c);
            }
        }
    }
    let tgt_idx = nodes.len();
    nodes.push(tgt);

    // A* search
    let mut open = BinaryHeap::new();
    let mut best_g = vec![f64::INFINITY; nodes.len()];
    let mut closed = vec![false; nodes.len()];
    let mut parents = vec![None::<usize>; nodes.len()];

    best_g[0] = 0.0;
    open.push(AStarNode {
        x: src.0,
        y: src.1,
        g: 0.0,
        f: dist(src.0, src.1, tgt.0, tgt.1),
        parent: None,
    });

    while let Some(cur) = open.pop() {
        // Find which node this is
        let cur_idx = nodes
            .iter()
            .position(|n| (n.0 - cur.x).abs() < 1e-9 && (n.1 - cur.y).abs() < 1e-9)?;

        if cur_idx == tgt_idx {
            // Reconstruct path
            let mut path = vec![tgt];
            let mut idx = cur_idx;
            while let Some(p) = parents[idx] {
                path.push(nodes[p]);
                idx = p;
            }
            path.reverse();
            return Some(path);
        }

        if closed[cur_idx] {
            continue;
        }
        closed[cur_idx] = true;

        for (ni, node) in nodes.iter().enumerate() {
            if closed[ni] {
                continue;
            }

            // Check visibility: segment must not intersect any relevant obstacle interior
            let blocked = relevant
                .iter()
                .any(|o| segment_intersects_obstacle(cur.x, cur.y, node.0, node.1, o));

            if blocked {
                continue;
            }

            let g = cur.g + dist(cur.x, cur.y, node.0, node.1);
            if g < best_g[ni] {
                best_g[ni] = g;
                parents[ni] = Some(cur_idx);
                open.push(AStarNode {
                    x: node.0,
                    y: node.1,
                    g,
                    f: g + dist(node.0, node.1, tgt.0, tgt.1),
                    parent: Some(cur_idx),
                });
            }
        }
    }

    None
}

// ---------------------------------------------------------------------------
// WASM API
// ---------------------------------------------------------------------------

#[derive(Serialize, Deserialize)]
struct ObstacleInput {
    x_min: f64,
    y_min: f64,
    x_max: f64,
    y_max: f64,
    net: String,
}

#[derive(Serialize, Deserialize)]
struct RouteRequest {
    src: [f64; 2],
    tgt: [f64; 2],
    net: String,
}

#[derive(Serialize, Deserialize)]
struct RouteResponse {
    path: Option<Vec<[f64; 2]>>,
    nodes_explored: usize,
}

/// The WASM-exposed router instance.
/// Holds obstacles and provides routing.
#[wasm_bindgen]
pub struct WasmRouter {
    obstacles: Vec<Obstacle>,
}

#[wasm_bindgen]
impl WasmRouter {
    /// Create a new empty router.
    #[wasm_bindgen(constructor)]
    pub fn new() -> Self {
        Self {
            obstacles: Vec::new(),
        }
    }

    /// Add an axis-aligned rectangle obstacle.
    /// `net` is the net name that owns this obstacle (will not block routes for the same net).
    #[wasm_bindgen]
    pub fn add_obstacle(
        &mut self,
        x_min: f64,
        y_min: f64,
        x_max: f64,
        y_max: f64,
        net: &str,
    ) {
        self.obstacles.push(Obstacle {
            x_min,
            y_min,
            x_max,
            y_max,
            net: net.to_string(),
        });
    }

    /// Clear all obstacles.
    #[wasm_bindgen]
    pub fn clear(&mut self) {
        self.obstacles.clear();
    }

    /// Number of obstacles currently stored.
    #[wasm_bindgen]
    pub fn obstacle_count(&self) -> usize {
        self.obstacles.len()
    }

    /// Route between two points, returning the path as a JSON string.
    ///
    /// Input: `{"src": [x1, y1], "tgt": [x2, y2], "net": "NET_NAME"}`
    /// Output: `{"path": [[x1,y1], [x2,y2], ...], "nodes_explored": N}`
    ///
    /// If no path exists, `path` will be `null`.
    #[wasm_bindgen]
    pub fn route(&self, request_json: &str) -> String {
        let req: RouteRequest = match serde_json::from_str(request_json) {
            Ok(r) => r,
            Err(e) => {
                return serde_json::to_string(&RouteResponse {
                    path: None,
                    nodes_explored: 0,
                })
                .unwrap_or_else(|_| format!("{{\"error\": \"{}\"}}", e));
            }
        };

        let result = route_vg(
            (req.src[0], req.src[1]),
            (req.tgt[0], req.tgt[1]),
            &self.obstacles,
            &req.net,
        );

        let response = RouteResponse {
            path: result.map(|pts| pts.into_iter().map(|(x, y)| [x, y]).collect()),
            nodes_explored: 0, // Could track this if needed
        };

        serde_json::to_string(&response).unwrap_or_else(|_| "{}".to_string())
    }

    /// Get all obstacles as a JSON array for visualization.
    #[wasm_bindgen]
    pub fn obstacles_json(&self) -> String {
        let obs: Vec<ObstacleInput> = self
            .obstacles
            .iter()
            .map(|o| ObstacleInput {
                x_min: o.x_min,
                y_min: o.y_min,
                x_max: o.x_max,
                y_max: o.y_max,
                net: o.net.clone(),
            })
            .collect();
        serde_json::to_string(&obs).unwrap_or_else(|_| "[]".to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_route_no_obstacles() {
        let router = WasmRouter::new();
        let result = router.route(r#"{"src": [0, 0], "tgt": [10, 10], "net": "test"}"#);
        let resp: RouteResponse = serde_json::from_str(&result).unwrap();
        assert!(resp.path.is_some());
        let path = resp.path.unwrap();
        assert_eq!(path.len(), 2); // Direct line
        assert_eq!(path[0], [0.0, 0.0]);
        assert_eq!(path[1], [10.0, 10.0]);
    }

    #[test]
    fn test_route_around_obstacle() {
        let mut router = WasmRouter::new();
        router.add_obstacle(3.0, 3.0, 7.0, 7.0, "blocker");
        let result = router.route(r#"{"src": [0, 5], "tgt": [10, 5], "net": "signal"}"#);
        let resp: RouteResponse = serde_json::from_str(&result).unwrap();
        assert!(resp.path.is_some());
        let path = resp.path.unwrap();
        assert!(path.len() > 2); // Must go around the obstacle
    }

    #[test]
    fn test_own_net_passes_through() {
        let mut router = WasmRouter::new();
        router.add_obstacle(3.0, 3.0, 7.0, 7.0, "mynet");
        let result = router.route(r#"{"src": [0, 5], "tgt": [10, 5], "net": "mynet"}"#);
        let resp: RouteResponse = serde_json::from_str(&result).unwrap();
        assert!(resp.path.is_some());
        let path = resp.path.unwrap();
        // Own-net obstacle doesn't block, so direct path
        assert_eq!(path.len(), 2);
    }
}
