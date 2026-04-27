//! Pathfinder-style negotiated congestion for the 3D router.
//!
//! Tracks per-cell occupancy and historical congestion across rip-up passes.
//! Edge cost in A* is extended with:
//!     soft_penalty(cell) = (history[cell] + p_fac * overuse[cell]) * edge_length
//!
//! Cells are a coarse 3D grid (layer × x × y) at cell_size ≈ 0.4 mm.

use crate::router::Route3D;
use std::collections::HashMap;

/// Lightweight via descriptor for DRC-proxy conflict counting. Independent
/// of `Via` / `ViaResult` so callers can build it from either representation.
#[derive(Debug, Clone)]
pub struct ConflictVia {
    pub net_name: String,
    pub x: f64,
    pub y: f64,
    /// Pad radius in mm (pad diameter / 2).
    pub pad_radius: f64,
    /// Inclusive layer span.
    pub from_layer: u8,
    pub to_layer: u8,
}

/// Squared distance from a point to a 2D line segment.
fn point_to_segment_distance_sq(px: f64, py: f64, a: (f64, f64), b: (f64, f64)) -> f64 {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let len_sq = dx * dx + dy * dy;
    if len_sq < 1e-20 {
        let ex = px - a.0;
        let ey = py - a.1;
        return ex * ex + ey * ey;
    }
    let t = ((px - a.0) * dx + (py - a.1) * dy) / len_sq;
    let t = t.clamp(0.0, 1.0);
    let qx = a.0 + t * dx;
    let qy = a.1 + t * dy;
    let ex = px - qx;
    let ey = py - qy;
    ex * ex + ey * ey
}

/// True iff closed segments `(p1→p2)` and `(p3→p4)` cross strictly.
/// Collinear overlaps return false (they're handled by track-vs-track
/// capsule checks elsewhere if needed).
fn segments_cross(p1: (f64, f64), p2: (f64, f64), p3: (f64, f64), p4: (f64, f64)) -> bool {
    fn orient(a: (f64, f64), b: (f64, f64), c: (f64, f64)) -> f64 {
        (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
    }
    let d1 = orient(p3, p4, p1);
    let d2 = orient(p3, p4, p2);
    let d3 = orient(p1, p2, p3);
    let d4 = orient(p1, p2, p4);
    ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0))
        && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0))
}

/// Count DRC-style conflicts between committed routes and vias.
///
/// Counts three categories:
///   1. Track-vs-via: a segment on a layer that the via spans passes within
///      `(trace_half_width + via_pad_radius + clearance)` of the via center.
///   2. Track-vs-track: two segments from different nets on the same layer
///      whose centerlines strictly cross.
///   3. Via-vs-via: two via centres on layers with overlapping spans whose
///      keepout circles overlap.
///
/// This is a proxy for DRC shorts used by the Pathfinder "best pass"
/// selector. It tracks actual near-miss geometry, unlike the coarse
/// congestion-cell `overuse_cells` count.
pub fn count_drc_conflicts(routes: &[Route3D], vias: &[ConflictVia], clearance: f64) -> usize {
    let mut conflicts = 0usize;

    // Track-vs-via
    for route in routes {
        let half_w = route.width * 0.5;
        for seg in &route.segments {
            for via in vias {
                if via.net_name == route.net_name {
                    continue;
                }
                let via_lo = via.from_layer.min(via.to_layer);
                let via_hi = via.from_layer.max(via.to_layer);
                if seg.layer < via_lo || seg.layer > via_hi {
                    continue;
                }
                let threshold = half_w + via.pad_radius + clearance;
                let dist_sq = point_to_segment_distance_sq(via.x, via.y, seg.a, seg.b);
                if dist_sq < threshold * threshold {
                    conflicts += 1;
                }
            }
        }
    }

    // Track-vs-track
    for i in 0..routes.len() {
        for j in (i + 1)..routes.len() {
            if routes[i].net_name == routes[j].net_name {
                continue;
            }
            for seg_a in &routes[i].segments {
                for seg_b in &routes[j].segments {
                    if seg_a.layer != seg_b.layer {
                        continue;
                    }
                    if segments_cross(seg_a.a, seg_a.b, seg_b.a, seg_b.b) {
                        conflicts += 1;
                    }
                }
            }
        }
    }

    // Via-vs-via
    for i in 0..vias.len() {
        for j in (i + 1)..vias.len() {
            let a = &vias[i];
            let b = &vias[j];
            if a.net_name == b.net_name {
                continue;
            }
            let a_lo = a.from_layer.min(a.to_layer);
            let a_hi = a.from_layer.max(a.to_layer);
            let b_lo = b.from_layer.min(b.to_layer);
            let b_hi = b.from_layer.max(b.to_layer);
            if a_hi < b_lo || b_hi < a_lo {
                continue;
            }
            let dx = a.x - b.x;
            let dy = a.y - b.y;
            let threshold = a.pad_radius + b.pad_radius + clearance;
            if dx * dx + dy * dy < threshold * threshold {
                conflicts += 1;
            }
        }
    }

    conflicts
}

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

    pub fn add_history_at(&mut self, x: f64, y: f64, layer: u8, cost: f64) {
        if cost <= 0.0 || !cost.is_finite() {
            return;
        }
        let key = self.cell_of(x, y, layer);
        *self.history.entry(key).or_insert(0.0) += cost;
    }

    pub fn history_len(&self) -> usize {
        self.history.len()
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
        self.occupancy
            .get(&cell)
            .copied()
            .unwrap_or(0)
            .saturating_sub(1)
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

    pub fn charge_net_route(&mut self, nr: &crate::net_route::NetRoute) {
        for branch in &nr.branches {
            for s in &branch.segments {
                let dx = s.b.0 - s.a.0;
                let dy = s.b.1 - s.a.1;
                let len = (dx * dx + dy * dy).sqrt();
                let steps = ((len / self.cell_size).ceil() as usize).max(1);
                for i in 0..=steps {
                    let t = i as f64 / steps as f64;
                    let x = s.a.0 + dx * t;
                    let y = s.a.1 + dy * t;
                    let key = self.cell_of(x, y, s.layer);
                    *self.occupancy.entry(key).or_insert(0) += 1;
                }
            }
        }
    }
}

#[cfg(test)]
mod drc_proxy_tests {
    use super::*;
    use crate::router::{Route3D, Segment3D};

    fn seg(ax: f64, ay: f64, bx: f64, by: f64, layer: u8) -> Segment3D {
        Segment3D {
            a: (ax, ay),
            b: (bx, by),
            layer,
        }
    }

    #[test]
    fn no_conflicts_on_empty_inputs() {
        assert_eq!(count_drc_conflicts(&[], &[], 0.15), 0);
    }

    #[test]
    fn tracks_crossing_different_nets_same_layer_counted() {
        let a = Route3D {
            net_name: "A".into(),
            segments: vec![seg(0.0, 0.0, 10.0, 0.0, 0)],
            width: 0.2,
        };
        let b = Route3D {
            net_name: "B".into(),
            segments: vec![seg(5.0, -5.0, 5.0, 5.0, 0)],
            width: 0.2,
        };
        assert_eq!(count_drc_conflicts(&[a, b], &[], 0.15), 1);
    }

    #[test]
    fn tracks_same_net_not_counted() {
        let a = Route3D {
            net_name: "SAME".into(),
            segments: vec![seg(0.0, 0.0, 10.0, 0.0, 0)],
            width: 0.2,
        };
        let b = Route3D {
            net_name: "SAME".into(),
            segments: vec![seg(5.0, -5.0, 5.0, 5.0, 0)],
            width: 0.2,
        };
        assert_eq!(count_drc_conflicts(&[a, b], &[], 0.15), 0);
    }

    #[test]
    fn tracks_different_layers_not_counted() {
        let a = Route3D {
            net_name: "A".into(),
            segments: vec![seg(0.0, 0.0, 10.0, 0.0, 0)],
            width: 0.2,
        };
        let b = Route3D {
            net_name: "B".into(),
            segments: vec![seg(5.0, -5.0, 5.0, 5.0, 1)],
            width: 0.2,
        };
        assert_eq!(count_drc_conflicts(&[a, b], &[], 0.15), 0);
    }

    #[test]
    fn via_on_foreign_track_counted() {
        let route = Route3D {
            net_name: "A".into(),
            segments: vec![seg(0.0, 0.0, 10.0, 0.0, 0)],
            width: 0.2,
        };
        let via = ConflictVia {
            net_name: "B".into(),
            x: 5.0,
            y: 0.05, // sits right on the trace
            pad_radius: 0.225,
            from_layer: 0,
            to_layer: 3,
        };
        assert_eq!(count_drc_conflicts(&[route], &[via], 0.15), 1);
    }

    #[test]
    fn via_on_own_net_track_not_counted() {
        let route = Route3D {
            net_name: "A".into(),
            segments: vec![seg(0.0, 0.0, 10.0, 0.0, 0)],
            width: 0.2,
        };
        let via = ConflictVia {
            net_name: "A".into(),
            x: 5.0,
            y: 0.05,
            pad_radius: 0.225,
            from_layer: 0,
            to_layer: 3,
        };
        assert_eq!(count_drc_conflicts(&[route], &[via], 0.15), 0);
    }

    #[test]
    fn via_on_non_spanning_layer_not_counted() {
        let route = Route3D {
            net_name: "A".into(),
            segments: vec![seg(0.0, 0.0, 10.0, 0.0, 3)],
            width: 0.2,
        };
        let via = ConflictVia {
            net_name: "B".into(),
            x: 5.0,
            y: 0.0,
            pad_radius: 0.225,
            from_layer: 0,
            to_layer: 1, // doesn't span layer 3
        };
        assert_eq!(count_drc_conflicts(&[route], &[via], 0.15), 0);
    }

    #[test]
    fn overlapping_vias_different_nets_counted() {
        let a = ConflictVia {
            net_name: "A".into(),
            x: 0.0,
            y: 0.0,
            pad_radius: 0.225,
            from_layer: 0,
            to_layer: 3,
        };
        let b = ConflictVia {
            net_name: "B".into(),
            x: 0.3,
            y: 0.0,
            pad_radius: 0.225,
            from_layer: 0,
            to_layer: 3,
        };
        assert_eq!(count_drc_conflicts(&[], &[a, b], 0.15), 1);
    }

    #[test]
    fn separated_vias_not_counted() {
        let a = ConflictVia {
            net_name: "A".into(),
            x: 0.0,
            y: 0.0,
            pad_radius: 0.225,
            from_layer: 0,
            to_layer: 3,
        };
        let b = ConflictVia {
            net_name: "B".into(),
            x: 2.0,
            y: 0.0,
            pad_radius: 0.225,
            from_layer: 0,
            to_layer: 3,
        };
        assert_eq!(count_drc_conflicts(&[], &[a, b], 0.15), 0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn charge_net_route_loads_track_segment_cells() {
        use crate::net_route::{NetRoute, RouteBranch, RouteSegment};
        let mut c = Congestion::new();
        let mut nr = NetRoute::new("X");
        nr.add_branch(RouteBranch {
            segments: vec![RouteSegment {
                a: (0.0, 0.0),
                b: (1.0, 0.0),
                layer: 0,
                half_w: 0.05,
            }],
            vias: vec![],
        });
        c.charge_net_route(&nr);
        let cost = c.cost_at(0.5, 0.0, 0, 1.0);
        assert!(
            cost > 0.0,
            "charged cell must have non-zero cost, got {}",
            cost
        );
    }
}
