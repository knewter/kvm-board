//! WASM bindings for the PCB router and SA placer.
//!
//! Uses the ACTUAL `pcb_router` code — not a reimplementation.
//! This ensures the browser visualization matches the pipeline exactly.
//!
//! The router exposure is a thin wrapper over `route_one_net_3d` — the same
//! entry point the production pipeline uses. Task 6.4 re-wired this from the
//! old 2D VG stub to the 3D product-graph path.

use serde::{Deserialize, Serialize};
use wasm_bindgen::prelude::*;

// Re-use the actual router engine types
use pcb_router::geometry::{CostModel, Stackup};
use pcb_router::obstacles::{LayeredObstacles, Obstacle};
use pcb_router::placer::{place_sa_impl, Component, Pin};
use pcb_router::router::route_one_net_3d;

// ---------------------------------------------------------------------------
// Router
// ---------------------------------------------------------------------------

#[derive(Serialize, Deserialize)]
struct RouteSegmentJson {
    ax: f64,
    ay: f64,
    bx: f64,
    by: f64,
    layer: u8,
}

#[derive(Serialize, Deserialize)]
struct RouteViaJson {
    x: f64,
    y: f64,
    from_layer: u8,
    to_layer: u8,
}

#[derive(Serialize, Deserialize)]
struct RouteResponse {
    /// Legacy 2D polyline (F.Cu-only, kept for older demos).
    path: Option<Vec<[f64; 2]>>,
    segments: usize,
    /// Full 3D segment list (x,y,layer per segment).
    segments_3d: Vec<RouteSegmentJson>,
    /// Via drops emitted by the 3D router.
    vias: Vec<RouteViaJson>,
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
        Self {
            obstacles: Vec::new(),
        }
    }

    /// Add an axis-aligned rectangle obstacle.
    #[wasm_bindgen]
    pub fn add_obstacle(
        &mut self,
        x_min: f64,
        y_min: f64,
        x_max: f64,
        y_max: f64,
        net: &str,
        layer: u8,
    ) {
        self.obstacles.push(Obstacle {
            x_min,
            y_min,
            x_max,
            y_max,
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

    /// Route between two points using the 3D product-graph router.
    ///
    /// The `layer` argument sets BOTH the source and target pad layer; the
    /// interactive demo does not currently expose independent per-endpoint
    /// layers. A value of 255 means PTH (A* picks the cheapest entry layer).
    ///
    /// Returns JSON: {path, segments, segments_3d, vias}. `path` is a
    /// backward-compatible 2D polyline (layer 0 only) for older demos; new
    /// code should consume `segments_3d` + `vias`.
    #[wasm_bindgen]
    pub fn route(
        &self,
        src_x: f64,
        src_y: f64,
        tgt_x: f64,
        tgt_y: f64,
        net: &str,
        layer: u8,
    ) -> String {
        // Build a per-call LayeredObstacles (cheap for demo-scale inputs).
        let layered = LayeredObstacles::new(self.obstacles.clone());
        let stackup = Stackup::synthetic_4layer();
        let cost_model = CostModel::from_stackup(&stackup);

        // Demo-scale widths and inflate; match production router defaults.
        let width = 0.2_f64;
        let corner_inflate = 0.1_f64;

        let result = route_one_net_3d(
            net,
            (src_x, src_y, layer),
            (tgt_x, tgt_y, layer),
            &layered,
            &stackup,
            &cost_model,
            width,
            corner_inflate,
        );

        let response = match result {
            Some((route, vias)) => {
                let segments_3d: Vec<RouteSegmentJson> = route
                    .segments
                    .iter()
                    .map(|s| RouteSegmentJson {
                        ax: s.a.0,
                        ay: s.a.1,
                        bx: s.b.0,
                        by: s.b.1,
                        layer: s.layer,
                    })
                    .collect();

                // Build a 2D polyline from F.Cu (layer 0) segments only, for
                // backward-compatible clients that don't know about layers.
                let mut polyline: Vec<[f64; 2]> = Vec::new();
                for s in route.segments.iter().filter(|s| s.layer == 0) {
                    if polyline.is_empty() {
                        polyline.push([s.a.0, s.a.1]);
                    }
                    polyline.push([s.b.0, s.b.1]);
                }

                let vias_json: Vec<RouteViaJson> = vias
                    .iter()
                    .map(|v| RouteViaJson {
                        x: v.x,
                        y: v.y,
                        from_layer: v.from_layer,
                        to_layer: v.to_layer,
                    })
                    .collect();

                RouteResponse {
                    segments: segments_3d.len(),
                    path: if polyline.len() >= 2 {
                        Some(polyline)
                    } else {
                        None
                    },
                    segments_3d,
                    vias: vias_json,
                }
            }
            None => RouteResponse {
                segments: 0,
                path: None,
                segments_3d: Vec::new(),
                vias: Vec::new(),
            },
        };

        serde_json::to_string(&response).unwrap_or_else(|_| "{}".to_string())
    }

    /// Get obstacles as JSON for visualization.
    #[wasm_bindgen]
    pub fn obstacles_json(&self) -> String {
        let obs: Vec<serde_json::Value> = self
            .obstacles
            .iter()
            .map(|o| {
                serde_json::json!({
                    "x_min": o.x_min, "y_min": o.y_min,
                    "x_max": o.x_max, "y_max": o.y_max,
                    "net": o.net
                })
            })
            .collect();
        serde_json::to_string(&obs).unwrap_or_else(|_| "[]".to_string())
    }
}

// ---------------------------------------------------------------------------
// Placer
// ---------------------------------------------------------------------------

/// JSON input for a component to place.
#[derive(Serialize, Deserialize)]
struct JsComponent {
    ref_: String,
    width: f64,
    height: f64,
    #[serde(default)]
    fixed: bool,
    #[serde(default)]
    fixed_x: Option<f64>,
    #[serde(default)]
    fixed_y: Option<f64>,
    #[serde(default)]
    pins: Vec<JsPin>,
}

#[derive(Serialize, Deserialize)]
struct JsPin {
    name: String,
    net: String,
    offset_x: f64,
    offset_y: f64,
}

/// JSON output for a placed component.
#[derive(Serialize, Deserialize)]
struct JsPlacedComponent {
    ref_: String,
    x: f64,
    y: f64,
    rotation: f64,
}

/// SA placement result including cost metrics.
#[derive(Serialize, Deserialize)]
struct PlacerResponse {
    placements: Vec<JsPlacedComponent>,
    wirelength: f64,
}

/// WASM-exposed SA placer using the real engine.
#[wasm_bindgen]
pub struct WasmPlacer;

#[wasm_bindgen]
impl WasmPlacer {
    #[wasm_bindgen(constructor)]
    pub fn new() -> Self {
        Self
    }

    /// Run SA placement.
    ///
    /// `components_json`: JSON array of components (see JsComponent).
    /// `board_w`, `board_h`: board dimensions.
    /// `max_iters`: SA iteration count.
    ///
    /// Returns JSON: {"placements": [...], "wirelength": f64}
    #[wasm_bindgen]
    pub fn place(
        &self,
        components_json: &str,
        board_w: f64,
        board_h: f64,
        max_iters: usize,
    ) -> String {
        let js_comps: Vec<JsComponent> = match serde_json::from_str(components_json) {
            Ok(c) => c,
            Err(e) => return format!("{{\"error\":\"{}\"}}", e),
        };

        let components: Vec<Component> = js_comps
            .iter()
            .map(|jc| Component {
                ref_: jc.ref_.clone(),
                width: jc.width,
                height: jc.height,
                fixed: jc.fixed,
                fixed_x: jc.fixed_x,
                fixed_y: jc.fixed_y,
                pins: jc
                    .pins
                    .iter()
                    .map(|jp| Pin {
                        name: jp.name.clone(),
                        net: jp.net.clone(),
                        offset_x: jp.offset_x,
                        offset_y: jp.offset_y,
                    })
                    .collect(),
            })
            .collect();

        let net_weights = std::collections::HashMap::new();
        let result = place_sa_impl(&components, board_w, board_h, &net_weights, max_iters);

        // Compute HPWL from result for display
        let mut net_map: std::collections::HashMap<String, Vec<(f64, f64)>> =
            std::collections::HashMap::new();
        for (i, placed) in result.iter().enumerate() {
            for pin in &components[i].pins {
                net_map
                    .entry(pin.net.clone())
                    .or_default()
                    .push((placed.x + pin.offset_x, placed.y + pin.offset_y));
            }
        }
        let mut wirelength = 0.0;
        for (_net, pins) in &net_map {
            if pins.len() < 2 {
                continue;
            }
            let (mut min_x, mut max_x) = (f64::MAX, f64::MIN);
            let (mut min_y, mut max_y) = (f64::MAX, f64::MIN);
            for &(px, py) in pins {
                if px < min_x {
                    min_x = px;
                }
                if px > max_x {
                    max_x = px;
                }
                if py < min_y {
                    min_y = py;
                }
                if py > max_y {
                    max_y = py;
                }
            }
            wirelength += (max_x - min_x) + (max_y - min_y);
        }

        let placements: Vec<JsPlacedComponent> = result
            .into_iter()
            .map(|p| JsPlacedComponent {
                ref_: p.ref_,
                x: p.x,
                y: p.y,
                rotation: p.rotation,
            })
            .collect();

        let response = PlacerResponse {
            placements,
            wirelength,
        };
        serde_json::to_string(&response).unwrap_or_else(|_| "{}".to_string())
    }
}
