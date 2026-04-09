//! Obstacle representation and per-layer spatial indexing.
//!
//! This module owns:
//! - The `Obstacle` AABB type (with net + layer tags)
//! - Constructors `from_pad`, `from_segment`
//! - Cohen-Sutherland segment clipping (`blocks_segment`)
//! - Capsule clearance (`blocks_capsule`)
//! - `RTreeObject` impl (so callers can drop it into an R-tree)
//!
//! Future tasks will add `LayeredObstacles` (per-layer R-tree wrapper) and
//! `ViaPadstack` + `via_fits_at`. For now this is the minimum extract.
//!
//! It knows nothing about A*, visibility graphs, or pads.

use rstar::{RTreeObject, AABB};

/// Number of copper layers in the standard 4-layer stackup.
/// Scaffolding for the upcoming 3D router refactor.
pub const NUM_LAYERS: usize = 4;
/// F.Cu (top signal layer).
pub const LAYER_F_CU: u8 = 0;
/// In1.Cu (inner layer 1, typically GND plane).
pub const LAYER_IN1: u8 = 1;
/// In2.Cu (inner layer 2, typically +3V3 plane).
pub const LAYER_IN2: u8 = 2;
/// B.Cu (bottom signal layer).
pub const LAYER_B_CU: u8 = 3;
/// Sentinel meaning "obstacle blocks all layers" (e.g. PTH pads, vias).
pub const LAYER_ALL: u8 = 255;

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

    /// Strict containment (point must be INSIDE, not on boundary).
    pub fn contains_strict(&self, x: f64, y: f64) -> bool {
        x > self.x_min && x < self.x_max && y > self.y_min && y < self.y_max
    }
}

impl RTreeObject for Obstacle {
    type Envelope = AABB<[f64; 2]>;
    fn envelope(&self) -> Self::Envelope {
        AABB::from_corners([self.x_min, self.y_min], [self.x_max, self.y_max])
    }
}

impl Obstacle {
    /// Cohen-Sutherland segment-vs-rectangle intersection test.
    pub fn blocks_segment(&self, ax: f64, ay: f64, bx: f64, by: f64) -> bool {
        let mut x0 = ax; let mut y0 = ay;
        let mut x1 = bx; let mut y1 = by;
        for _ in 0..4 {
            let c0 = self.outcode(x0, y0);
            let c1 = self.outcode(x1, y1);
            if c0 & c1 != 0 { return false; }
            if c0 == 0 && c1 == 0 { return true; }
            let c = if c0 != 0 { c0 } else { c1 };
            let dx = x1 - x0; let dy = y1 - y0;
            let (nx, ny);
            if c & 1 != 0 { let t = (self.x_min - x0) / dx; nx = self.x_min; ny = y0 + t * dy; }
            else if c & 2 != 0 { let t = (self.x_max - x0) / dx; nx = self.x_max; ny = y0 + t * dy; }
            else if c & 4 != 0 { let t = (self.y_min - y0) / dy; nx = x0 + t * dx; ny = self.y_min; }
            else { let t = (self.y_max - y0) / dy; nx = x0 + t * dx; ny = self.y_max; }
            if c == self.outcode(x0, y0) { x0 = nx; y0 = ny; }
            else { x1 = nx; y1 = ny; }
        }
        true
    }

    fn outcode(&self, x: f64, y: f64) -> u8 {
        let mut c = 0u8;
        if x < self.x_min { c |= 1; }
        if x > self.x_max { c |= 2; }
        if y < self.y_min { c |= 4; }
        if y > self.y_max { c |= 8; }
        c
    }

    /// Check if a trace segment (with half-width) violates clearance from this obstacle.
    /// This is the capsule-vs-rectangle check: does any point on the segment come
    /// within `half_width` of the obstacle boundary?
    pub fn blocks_capsule(&self, ax: f64, ay: f64, bx: f64, by: f64, half_width: f64) -> bool {
        // Expand obstacle by half_width and check zero-width line intersection
        let expanded = Obstacle {
            x_min: self.x_min - half_width,
            y_min: self.y_min - half_width,
            x_max: self.x_max + half_width,
            y_max: self.y_max + half_width,
            net: self.net.clone(),
            layer: self.layer,
        };
        expanded.blocks_segment(ax, ay, bx, by)
    }
}

