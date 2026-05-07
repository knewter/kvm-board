use serde::{Deserialize, Serialize};

use crate::ids::GCellCoord;

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct GCellState {
    pub capacity: u32,
    pub demand: u32,
    pub history: f64,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct GCellGrid {
    pub width: u16,
    pub height: u16,
    pub layers: u8,
    pub pitch_mm: f64,
    pub origin: (f64, f64),
    /// Indexed by layer * (w*h) + y*w + x.
    pub cells: Vec<GCellState>,
}

impl GCellGrid {
    pub fn new(width: u16, height: u16, layers: u8, pitch_mm: f64) -> Self {
        Self::with_origin(width, height, layers, pitch_mm, (0.0, 0.0))
    }

    pub fn with_origin(
        width: u16,
        height: u16,
        layers: u8,
        pitch_mm: f64,
        origin: (f64, f64),
    ) -> Self {
        let n = width as usize * height as usize * layers as usize;
        let cells = vec![
            GCellState {
                capacity: estimate_capacity(pitch_mm),
                demand: 0,
                history: 0.0,
            };
            n
        ];
        Self {
            width,
            height,
            layers,
            pitch_mm,
            origin,
            cells,
        }
    }

    pub fn idx(&self, c: GCellCoord) -> Option<usize> {
        if c.layer >= self.layers || c.x >= self.width || c.y >= self.height {
            return None;
        }
        Some(
            (c.layer as usize) * (self.width as usize * self.height as usize)
                + (c.y as usize) * (self.width as usize)
                + (c.x as usize),
        )
    }

    pub fn get(&self, c: GCellCoord) -> Option<&GCellState> {
        self.idx(c).map(|i| &self.cells[i])
    }

    pub fn bump_demand(&mut self, c: GCellCoord, amount: i32) {
        if let Some(i) = self.idx(c) {
            let cur = self.cells[i].demand as i64 + amount as i64;
            self.cells[i].demand = cur.max(0) as u32;
        }
    }

    pub fn bump_history(&mut self, c: GCellCoord, amount: f64) {
        if let Some(i) = self.idx(c) {
            self.cells[i].history += amount;
        }
    }
}

fn estimate_capacity(pitch_mm: f64) -> u32 {
    // 1 trace per pitch as a rough Phase-0 estimate.
    (pitch_mm.max(0.1) * 4.0) as u32
}
