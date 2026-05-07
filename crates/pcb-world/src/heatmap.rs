use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct FailureHeatmap {
    pub width: u16,
    pub height: u16,
    pub origin: (f64, f64),
    pub pitch_mm: f64,
    /// Row-major: index = y * width + x.
    pub values: Vec<f64>,
}

impl FailureHeatmap {
    pub fn new(width: u16, height: u16, origin: (f64, f64), pitch_mm: f64) -> Self {
        Self {
            width,
            height,
            origin,
            pitch_mm,
            values: vec![0.0; width as usize * height as usize],
        }
    }

    fn idx(&self, x: u16, y: u16) -> Option<usize> {
        if x >= self.width || y >= self.height {
            return None;
        }
        Some(y as usize * self.width as usize + x as usize)
    }

    fn world_to_grid(&self, world_pos: (f64, f64)) -> Option<(u16, u16)> {
        if self.pitch_mm <= 0.0 || self.width == 0 || self.height == 0 {
            return None;
        }
        let gx = ((world_pos.0 - self.origin.0) / self.pitch_mm).floor();
        let gy = ((world_pos.1 - self.origin.1) / self.pitch_mm).floor();
        if gx < 0.0 || gy < 0.0 {
            return None;
        }
        let (gx, gy) = (gx as u32, gy as u32);
        if gx >= self.width as u32 || gy >= self.height as u32 {
            return None;
        }
        Some((gx as u16, gy as u16))
    }

    /// Add `weight` at the cell containing `world_pos`. No-op if out of bounds.
    pub fn add_at(&mut self, world_pos: (f64, f64), weight: f64) {
        if let Some((x, y)) = self.world_to_grid(world_pos) {
            if let Some(i) = self.idx(x, y) {
                self.values[i] += weight;
            }
        }
    }

    /// Sample the heatmap at `world_pos`. Returns 0.0 for out-of-bounds (no penalty).
    pub fn sample(&self, world_pos: (f64, f64)) -> f64 {
        let Some((x, y)) = self.world_to_grid(world_pos) else {
            return 0.0;
        };
        self.idx(x, y).map(|i| self.values[i]).unwrap_or(0.0)
    }

    /// Multiply every cell by `factor` (typical: 0.5 between rounds).
    pub fn decay(&mut self, factor: f64) {
        for v in self.values.iter_mut() {
            *v *= factor;
        }
    }

    /// Sum of all cell values — useful for "is the heatmap empty" checks.
    pub fn total(&self) -> f64 {
        self.values.iter().sum()
    }
}
