//! Pathfinder-style negotiated congestion for the 3D router.
//!
//! Tracks per-cell occupancy and historical congestion across rip-up passes.
//! Edge cost in A* is extended with:
//!     soft_penalty(cell) = (history[cell] + p_fac * overuse[cell]) * edge_length
//!
//! Cells are a coarse 3D grid (layer × x × y) at cell_size ≈ 0.4 mm.

use crate::router::Route3D;
use crate::obstacles::NUM_LAYERS;
use std::collections::HashMap;

const DEFAULT_CELL_SIZE: f64 = 0.2;
pub type CellKey = (u8, i16, i16);

/// Sentinel layer used for vias, which occupy all copper layers at once.
/// Stored separately from per-layer track occupancy so via collisions with
/// tracks are scored against tracks on every layer the via spans.
const VIA_LAYER: u8 = 255;

/// Effective "length" used when scoring a via against the congestion grid.
/// Vias are point objects, but the per-cell penalty is multiplied by an
/// edge length to match the per-segment penalty dimensionally. Using a
/// value comparable to the via pad diameter keeps via penalties in the
/// same magnitude as a short track step.
pub const VIA_PENALTY_LENGTH: f64 = 0.6;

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

    /// Charge a via at (x, y) into the congestion grid. A via contributes
    /// occupancy to EVERY copper layer cell at its position so a track on
    /// any layer passing through the same cell registers as overused.
    /// This lets the Pathfinder loop learn to avoid placing vias on top
    /// of existing tracks in later passes.
    pub fn charge_via(&mut self, x: f64, y: f64) {
        for layer in 0..NUM_LAYERS as u8 {
            let key = self.cell_of(x, y, layer);
            *self.occupancy.entry(key).or_insert(0) += 1;
        }
        // Also charge the synthetic VIA_LAYER so via-vs-via collisions
        // register independently of per-layer track occupancy.
        let key = self.cell_of(x, y, VIA_LAYER);
        *self.occupancy.entry(key).or_insert(0) += 1;
    }

    /// Discharge a via at (x, y). Mirror of `charge_via`.
    #[allow(dead_code)]
    pub fn discharge_via(&mut self, x: f64, y: f64) {
        for layer in 0..NUM_LAYERS as u8 {
            let key = self.cell_of(x, y, layer);
            if let Some(cnt) = self.occupancy.get_mut(&key) {
                *cnt = cnt.saturating_sub(1);
            }
        }
        let key = self.cell_of(x, y, VIA_LAYER);
        if let Some(cnt) = self.occupancy.get_mut(&key) {
            *cnt = cnt.saturating_sub(1);
        }
    }

    /// Soft-penalty cost for placing a via at (x, y). Sums the per-cell
    /// (history + p_fac * overuse) across every layer the via spans, so
    /// A* sees a higher via cost at locations where existing tracks cross
    /// on any layer. Multiplied by `VIA_PENALTY_LENGTH` so the dimensional
    /// scale matches the per-segment `cost_at * edge_length` term.
    pub fn via_cost_at(&self, x: f64, y: f64, p_fac: f64) -> f64 {
        let mut total = 0.0;
        for layer in 0..NUM_LAYERS as u8 {
            let key = self.cell_of(x, y, layer);
            let hist = self.history.get(&key).copied().unwrap_or(0.0);
            let overuse = self.overuse(key) as f64;
            total += hist + p_fac * overuse;
        }
        // Include the VIA_LAYER contribution so via-vs-via congestion
        // feeds back into the cost.
        let key = self.cell_of(x, y, VIA_LAYER);
        let hist = self.history.get(&key).copied().unwrap_or(0.0);
        let overuse = self.overuse(key) as f64;
        total += hist + p_fac * overuse;
        total * VIA_PENALTY_LENGTH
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
