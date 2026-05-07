use crate::PlaceState;

/// Iteratively shove pairs of components apart until none overlap (or `max_iters`).
/// Each pair's correction is split equally between the two components, keeping centroid
/// drift minimal. Heavy-mass components could resist motion via mass-weighted splits;
/// Phase 1 keeps it simple and equal-weighted.
///
/// NOTE: This function modifies components in-place during legalization. If the caller
/// has applied boundary clamping before calling legalize, the second legalize pass should
/// use `legalize_with_bounds` instead to ensure components don't get pushed back outside.
pub fn legalize(state: &mut PlaceState, clearance: f64, max_iters: usize) {
    legalize_with_bounds(state, clearance, max_iters, None);
}

/// Like `legalize` but with optional board bounds. Components pushed by overlap resolution
/// are re-clamped to stay within the bounds after each move, preventing them from escaping.
pub fn legalize_with_bounds(
    state: &mut PlaceState,
    clearance: f64,
    max_iters: usize,
    bounds: Option<(f64, f64)>, // (width, height) if present
) {
    for _ in 0..max_iters {
        let mut moved = false;
        let n = state.components.len();
        for i in 0..n {
            for j in (i + 1)..n {
                let (a_lo, a_hi) = courtyard_bbox(&state.components[i]);
                let (b_lo, b_hi) = courtyard_bbox(&state.components[j]);
                let (overlap_x, overlap_y) = (
                    (a_hi.0 - b_lo.0).min(b_hi.0 - a_lo.0),
                    (a_hi.1 - b_lo.1).min(b_hi.1 - a_lo.1),
                );
                if overlap_x <= clearance || overlap_y <= clearance {
                    continue;
                }
                // Resolve along the smaller-overlap axis (cheaper).
                if overlap_x < overlap_y {
                    let push = (overlap_x - clearance) * 0.5 + 1e-3;
                    let dir = if state.components[i].x < state.components[j].x { -1.0 } else { 1.0 };
                    state.components[i].x += dir * push;
                    state.components[j].x -= dir * push;
                } else {
                    let push = (overlap_y - clearance) * 0.5 + 1e-3;
                    let dir = if state.components[i].y < state.components[j].y { -1.0 } else { 1.0 };
                    state.components[i].y += dir * push;
                    state.components[j].y -= dir * push;
                }

                // If bounds are specified, re-clamp to prevent escape
                if let Some((w, h)) = bounds {
                    state.components[i].x = state.components[i].x.clamp(0.0, w);
                    state.components[i].y = state.components[i].y.clamp(0.0, h);
                    state.components[j].x = state.components[j].x.clamp(0.0, w);
                    state.components[j].y = state.components[j].y.clamp(0.0, h);
                }

                moved = true;
            }
        }
        if !moved {
            return;
        }
    }
}

fn courtyard_bbox(c: &crate::ComponentState) -> ((f64, f64), (f64, f64)) {
    if c.courtyard.is_empty() {
        return ((c.x, c.y), (c.x, c.y));
    }
    let (s, cs) = c.theta.sin_cos();
    let mut min = (f64::INFINITY, f64::INFINITY);
    let mut max = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    for &(dx, dy) in &c.courtyard {
        let x = c.x + cs * dx - s * dy;
        let y = c.y + s * dx + cs * dy;
        if x < min.0 { min.0 = x; }
        if y < min.1 { min.1 = y; }
        if x > max.0 { max.0 = x; }
        if y > max.1 { max.1 = y; }
    }
    (min, max)
}
