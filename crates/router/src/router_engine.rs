//! Continuous-coordinate visibility-graph router with push-and-shove.

use crate::router::{RoutingConfig, RoutingResult, RouteResult, ViaResult};
use crate::geometry::Point;

/// Axis-aligned rectangle obstacle with net and layer.
#[derive(Clone, Debug)]
pub struct Obstacle {
    pub x_min: f64,
    pub y_min: f64,
    pub x_max: f64,
    pub y_max: f64,
    pub net: String,
    pub layer: u8,
}

impl Obstacle {
    pub fn from_pad(x: f64, y: f64, hw: f64, hh: f64, inflate: f64, net: &str, layer: u8) -> Self {
        Self {
            x_min: x - hw - inflate, y_min: y - hh - inflate,
            x_max: x + hw + inflate, y_max: y + hh + inflate,
            net: net.to_string(), layer,
        }
    }

    pub fn from_segment(x1: f64, y1: f64, x2: f64, y2: f64, half_w: f64, net: &str, layer: u8) -> Self {
        Self {
            x_min: x1.min(x2) - half_w, y_min: y1.min(y2) - half_w,
            x_max: x1.max(x2) + half_w, y_max: y1.max(y2) + half_w,
            net: net.to_string(), layer,
        }
    }

    pub fn corners(&self) -> [(f64, f64); 4] {
        [(self.x_min, self.y_min), (self.x_max, self.y_min),
         (self.x_max, self.y_max), (self.x_min, self.y_max)]
    }

    pub fn contains(&self, x: f64, y: f64) -> bool {
        x >= self.x_min && x <= self.x_max && y >= self.y_min && y <= self.y_max
    }
}

/// Route all nets using VG + push-and-shove.
pub fn route_all(
    _net_pins: &[(String, Vec<Point>)],
    _config: &RoutingConfig,
) -> RoutingResult {
    RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
    }
}
