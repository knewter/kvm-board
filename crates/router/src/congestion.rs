//! Pathfinder-style negotiated congestion for the 3D router.
//!
//! Tracks per-cell occupancy and historical congestion across rip-up passes.
//! Edge cost in A* is extended with:
//!     soft_penalty(cell) = (history[cell] + p_fac * overuse[cell]) * edge_length
//!
//! Cells are a coarse 3D grid (layer × x × y) at cell_size ≈ 0.4 mm.

use crate::router::Route3D;
use std::collections::HashMap;

const DEFAULT_CELL_SIZE: f64 = 0.2;
pub type CellKey = (u8, i16, i16);

pub struct Congestion {
    pub cell_size: f64,
    occupancy: HashMap<CellKey, u16>,
    history: HashMap<CellKey, f64>,
}

impl Default for Congestion {
    fn default() -> Self {
        Self::new()
    }
}

impl Congestion {
    pub fn new() -> Self {
        Self::with_cell_size(DEFAULT_CELL_SIZE)
    }

    pub fn with_cell_size(cell_size: f64) -> Self {
        Congestion {
            cell_size,
            occupancy: HashMap::new(),
            history: HashMap::new(),
        }
    }

    /// Construct a new congestion map with a given (persisted) history.
    /// Used between Pathfinder passes to reset occupancy without losing the
    /// accumulated historical congestion.
    pub fn new_with_history(cell_size: f64, history: HashMap<CellKey, f64>) -> Self {
        Congestion {
            cell_size,
            occupancy: HashMap::new(),
            history,
        }
    }

    /// Move the history out so the caller can hand it to a fresh
    /// `new_with_history`. Leaves `self` with an empty history.
    pub fn take_history(&mut self) -> HashMap<CellKey, f64> {
        std::mem::take(&mut self.history)
    }

    fn cell_of(&self, x: f64, y: f64, layer: u8) -> CellKey {
        (
            layer,
            (x / self.cell_size).floor() as i16,
            (y / self.cell_size).floor() as i16,
        )
    }

    pub fn charge(&mut self, route: &Route3D) {
        for seg in &route.segments {
            let dx = seg.b.0 - seg.a.0;
            let dy = seg.b.1 - seg.a.1;
            let len = (dx * dx + dy * dy).sqrt();
            let steps = ((len / self.cell_size).ceil() as usize).max(1);
            for i in 0..=steps {
                let t = i as f64 / steps as f64;
                let x = seg.a.0 + dx * t;
                let y = seg.a.1 + dy * t;
                let key = self.cell_of(x, y, seg.layer);
                *self.occupancy.entry(key).or_insert(0) += 1;
            }
        }
    }

    pub fn discharge(&mut self, route: &Route3D) {
        for seg in &route.segments {
            let dx = seg.b.0 - seg.a.0;
            let dy = seg.b.1 - seg.a.1;
            let len = (dx * dx + dy * dy).sqrt();
            let steps = ((len / self.cell_size).ceil() as usize).max(1);
            for i in 0..=steps {
                let t = i as f64 / steps as f64;
                let x = seg.a.0 + dx * t;
                let y = seg.a.1 + dy * t;
                let key = self.cell_of(x, y, seg.layer);
                if let Some(cnt) = self.occupancy.get_mut(&key) {
                    *cnt = cnt.saturating_sub(1);
                }
            }
        }
    }

    pub fn overuse(&self, cell: CellKey) -> u16 {
        self.occupancy.get(&cell).copied().unwrap_or(0).saturating_sub(1)
    }

    pub fn cost_at(&self, x: f64, y: f64, layer: u8, p_fac: f64) -> f64 {
        let key = self.cell_of(x, y, layer);
        let hist = self.history.get(&key).copied().unwrap_or(0.0);
        let overuse = self.overuse(key) as f64;
        hist + p_fac * overuse
    }

    pub fn overused_cells(&self) -> Vec<(CellKey, u16)> {
        self.occupancy
            .iter()
            .filter_map(|(&k, &cnt)| {
                let overuse = cnt.saturating_sub(1);
                if overuse > 0 {
                    Some((k, overuse))
                } else {
                    None
                }
            })
            .collect()
    }

    pub fn update_history(&mut self, hist_fac: f64) -> bool {
        let overused = self.overused_cells();
        let any = !overused.is_empty();
        for (cell, overuse) in overused {
            *self.history.entry(cell).or_insert(0.0) += hist_fac * overuse as f64;
        }
        any
    }

    pub fn total_overuse(&self) -> usize {
        self.overused_cells().len()
    }
}
