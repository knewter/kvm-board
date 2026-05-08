//! ShrinkBudget and ShrinkMode types for Phase 5 board-size optimization.
//! Also provides bbox-shrink helpers for rectangular board polygons.

use geo_types::{Coord, LineString, Polygon};
use serde::{Deserialize, Serialize};

/// Shrink strategy: how the board polygon is insetted.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum ShrinkMode {
    /// Uniform offset inward on all sides.
    UniformOffset,
    /// Per-axis slack-driven shrinking (requires slack diagnostics from validator).
    PerEdgeSlack,
    /// Phase 5.5+: non-rectangular polygon shrinkwrap via Clipper2 / true inset.
    WrapToPlacement,
}

/// Configuration knobs for the shrink-loop optimizer.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ShrinkBudget {
    /// Smallest mm a single shrink step may advance. Stop when this is hit.
    pub min_step_mm: f64,
    /// Initial step size; the shrinker may bisect to smaller steps after rollback.
    pub initial_step_mm: f64,
    /// Lower bound: never shrink past this bbox.
    pub min_bbox: (f64, f64),
    /// Shrink mode: UniformOffset, PerEdgeSlack, WrapToPlacement (5.5+).
    pub mode: ShrinkMode,
    /// Maximum total shrink attempts.
    pub max_attempts: usize,
}

impl Default for ShrinkBudget {
    fn default() -> Self {
        Self {
            min_step_mm: 0.1,
            initial_step_mm: 1.0,
            min_bbox: (50.0, 50.0),
            mode: ShrinkMode::PerEdgeSlack,
            max_attempts: 20,
        }
    }
}

/// Compute the bounding box of a polygon's exterior.
/// Returns (min, max) where min = (min_x, min_y) and max = (max_x, max_y).
/// If the polygon is empty, returns ((0.0, 0.0), (0.0, 0.0)).
pub fn polygon_bbox(p: &Polygon<f64>) -> ((f64, f64), (f64, f64)) {
    let mut min = (f64::INFINITY, f64::INFINITY);
    let mut max = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    for pt in p.exterior().points() {
        let x = pt.x();
        let y = pt.y();
        if x < min.0 {
            min.0 = x;
        }
        if y < min.1 {
            min.1 = y;
        }
        if x > max.0 {
            max.0 = x;
        }
        if y > max.1 {
            max.1 = y;
        }
    }
    if !min.0.is_finite() {
        return ((0.0, 0.0), (0.0, 0.0));
    }
    (min, max)
}

/// Helper: construct a rectangular polygon from min and max coordinates.
fn rect_polygon(min: (f64, f64), max: (f64, f64)) -> Polygon<f64> {
    let pts = vec![
        Coord { x: min.0, y: min.1 },
        Coord { x: max.0, y: min.1 },
        Coord { x: max.0, y: max.1 },
        Coord { x: min.0, y: max.1 },
        Coord { x: min.0, y: min.1 },
    ];
    Polygon::new(LineString(pts), vec![])
}

/// Shrink the polygon's bbox by `step_mm` on the specified axis.
/// `axis = 0` shrinks width (decreases max_x), `axis = 1` shrinks height (decreases max_y).
/// Reduces max coordinate only (origin stays at min).
/// Returns None if the new bbox would violate `min_bbox` or if axis is invalid.
pub fn propose_axis_shrink(
    current: &Polygon<f64>,
    step_mm: f64,
    axis: u8,
    min_bbox: (f64, f64),
) -> Option<Polygon<f64>> {
    let (min, mut max) = polygon_bbox(current);
    match axis {
        0 => max.0 -= step_mm,
        1 => max.1 -= step_mm,
        _ => return None,
    }
    let w = max.0 - min.0;
    let h = max.1 - min.1;
    if w < min_bbox.0 || h < min_bbox.1 {
        return None;
    }
    Some(rect_polygon(min, max))
}

/// Shrink the polygon's bbox uniformly by `step_mm` on both axes (inset).
/// Reduces both max coordinates. Origin stays at min.
/// Returns None if the new bbox would violate `min_bbox`.
pub fn propose_uniform_shrink(
    current: &Polygon<f64>,
    step_mm: f64,
    min_bbox: (f64, f64),
) -> Option<Polygon<f64>> {
    let (min, max) = polygon_bbox(current);
    let new_max = (max.0 - step_mm, max.1 - step_mm);
    let w = new_max.0 - min.0;
    let h = new_max.1 - min.1;
    if w < min_bbox.0 || h < min_bbox.1 {
        return None;
    }
    Some(rect_polygon(min, new_max))
}
