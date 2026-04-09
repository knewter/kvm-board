//! WASM bindings for the PCB visibility-graph router.
//!
//! Uses the ACTUAL `pcb_router::router_engine` code — not a reimplementation.
//! This ensures the browser visualization matches the pipeline exactly.

use serde::{Deserialize, Serialize};
use wasm_bindgen::prelude::*;

// Re-use the actual router engine types
use pcb_router::router_engine::{Obstacle, route_vg};

#[derive(Serialize, Deserialize)]
struct RouteResponse {
    path: Option<Vec<[f64; 2]>>,
    segments: usize,
}

/// WASM-exposed router using the real VG engine.
#[wasm_bindgen]
pub struct WasmRouter {
    obstacles: Vec<Obstacle>,
}

#[wasm_bindgen]
impl WasmRouter {
    #[wasm_bindgen(constructor)]
    pub fn new() -> Self {
        Self { obstacles: Vec::new() }
    }

    /// Add an axis-aligned rectangle obstacle.
    #[wasm_bindgen]
    pub fn add_obstacle(&mut self, x_min: f64, y_min: f64, x_max: f64, y_max: f64, net: &str, layer: u8) {
        self.obstacles.push(Obstacle {
            x_min, y_min, x_max, y_max,
            net: net.to_string(),
            layer,
        });
    }

    #[wasm_bindgen]
    pub fn clear(&mut self) {
        self.obstacles.clear();
    }

    #[wasm_bindgen]
    pub fn obstacle_count(&self) -> usize {
        self.obstacles.len()
    }

    /// Route between two points using the real VG A* engine.
    /// Returns JSON: {"path": [[x1,y1], [x2,y2], ...], "segments": N}
    #[wasm_bindgen]
    pub fn route(&self, src_x: f64, src_y: f64, tgt_x: f64, tgt_y: f64, net: &str, layer: u8) -> String {
        let result = route_vg(
            (src_x, src_y),
            (tgt_x, tgt_y),
            &self.obstacles,
            net,
            layer,
        );

        let response = RouteResponse {
            segments: result.as_ref().map_or(0, |p| p.len().saturating_sub(1)),
            path: result.map(|pts| pts.into_iter().map(|(x, y)| [x, y]).collect()),
        };

        serde_json::to_string(&response).unwrap_or_else(|_| "{}".to_string())
    }

    /// Get obstacles as JSON for visualization.
    #[wasm_bindgen]
    pub fn obstacles_json(&self) -> String {
        let obs: Vec<serde_json::Value> = self.obstacles.iter().map(|o| {
            serde_json::json!({
                "x_min": o.x_min, "y_min": o.y_min,
                "x_max": o.x_max, "y_max": o.y_max,
                "net": o.net
            })
        }).collect();
        serde_json::to_string(&obs).unwrap_or_else(|_| "[]".to_string())
    }
}
