//! Push-apart overlap removal (legalization).
//!
//! Iteratively finds overlapping component pairs (AABB test), pushes them
//! apart along the minimum-overlap axis, and clamps to board bounds.
//! Port of `scripts/kicad/placer/legalize.py:295-400`.

use crate::types::{Component, PlacerInput, PlacerOutput};

/// Result of a legalization pass.
#[derive(Debug, Clone)]
pub struct LegalizeResult {
    pub ok: bool,
    pub iterations: usize,
    pub total_displacement: f64,
}

/// Extra separation beyond exact contact (mm).
/// Must exceed the maximum pad overhang beyond body edge so pads from
/// neighbouring components don't overlap. Typical 0805 passives overhang
/// ~0.5mm; SOT-223 tab overhang is ~0.3mm; SOT-23 / SOT-353 thermal-pad
/// footprints can overhang ~0.8mm. 1.5mm ensures courtyard clearance for
/// all standard footprints on this board.
const NUDGE: f64 = 1.5;

/// Find all overlapping pairs by O(n^2) AABB test.
/// Returns indices (i, j) with i < j.
fn find_overlaps(positions: &[(f64, f64)], components: &[Component]) -> Vec<(usize, usize)> {
    let n = positions.len();
    let mut pairs = Vec::new();
    for i in 0..n {
        let (ax, ay) = positions[i];
        let aw = components[i].width;
        let ah = components[i].height;
        for j in (i + 1)..n {
            let (bx, by) = positions[j];
            let bw = components[j].width;
            let bh = components[j].height;
            // AABB centered at position: rect spans [x - w/2, x + w/2]
            let a_left = ax - aw / 2.0;
            let a_right = ax + aw / 2.0;
            let a_top = ay - ah / 2.0;
            let a_bottom = ay + ah / 2.0;
            let b_left = bx - bw / 2.0;
            let b_right = bx + bw / 2.0;
            let b_top = by - bh / 2.0;
            let b_bottom = by + bh / 2.0;
            if a_left < b_right && a_right > b_left && a_top < b_bottom && a_bottom > b_top {
                pairs.push((i, j));
            }
        }
    }
    pairs
}

/// Push two overlapping components apart along the minimum-overlap axis.
/// Returns displacement applied.
fn push_apart(
    i: usize,
    j: usize,
    positions: &mut [(f64, f64)],
    components: &[Component],
    board_w: f64,
    board_h: f64,
) -> f64 {
    let (ax, ay) = positions[i];
    let (bx, by) = positions[j];
    let aw = components[i].width;
    let ah = components[i].height;
    let bw = components[j].width;
    let bh = components[j].height;

    // Overlap amounts on each axis (center-based AABB)
    let ox = (aw / 2.0 + bw / 2.0) - (bx - ax).abs();
    let oy = (ah / 2.0 + bh / 2.0) - (by - ay).abs();

    if ox <= 0.0 || oy <= 0.0 {
        return 0.0; // no actual overlap
    }

    let a_fixed = components[i].fixed;
    let b_fixed = components[j].fixed;
    if a_fixed && b_fixed {
        return 0.0;
    }

    let total_shift = ox.min(oy) + NUDGE;
    let mut displacement = 0.0;

    if ox <= oy {
        // Push on X axis
        if a_fixed {
            let dir = if bx >= ax { 1.0 } else { -1.0 };
            let new_bx = clamp_x(bx + dir * total_shift, bw, board_w);
            displacement = (new_bx - bx).abs();
            positions[j].0 = new_bx;
        } else if b_fixed {
            let dir = if ax <= bx { -1.0 } else { 1.0 };
            let new_ax = clamp_x(ax + dir * total_shift, aw, board_w);
            displacement = (new_ax - ax).abs();
            positions[i].0 = new_ax;
        } else {
            let half = total_shift / 2.0;
            let (new_ax, new_bx) = if ax < bx {
                (clamp_x(ax - half, aw, board_w), clamp_x(bx + half, bw, board_w))
            } else {
                (clamp_x(ax + half, aw, board_w), clamp_x(bx - half, bw, board_w))
            };
            displacement = (new_ax - ax).abs() + (new_bx - bx).abs();
            positions[i].0 = new_ax;
            positions[j].0 = new_bx;
        }
    } else {
        // Push on Y axis
        if a_fixed {
            let dir = if by >= ay { 1.0 } else { -1.0 };
            let new_by = clamp_y(by + dir * total_shift, bh, board_h);
            displacement = (new_by - by).abs();
            positions[j].1 = new_by;
        } else if b_fixed {
            let dir = if ay <= by { -1.0 } else { 1.0 };
            let new_ay = clamp_y(ay + dir * total_shift, ah, board_h);
            displacement = (new_ay - ay).abs();
            positions[i].1 = new_ay;
        } else {
            let half = total_shift / 2.0;
            let (new_ay, new_by) = if ay < by {
                (clamp_y(ay - half, ah, board_h), clamp_y(by + half, bh, board_h))
            } else {
                (clamp_y(ay + half, ah, board_h), clamp_y(by - half, bh, board_h))
            };
            displacement = (new_ay - ay).abs() + (new_by - by).abs();
            positions[i].1 = new_ay;
            positions[j].1 = new_by;
        }
    }

    displacement
}

/// Clamp center X so the component stays within [0, board_w].
#[inline]
fn clamp_x(cx: f64, w: f64, board_w: f64) -> f64 {
    cx.max(w / 2.0).min(board_w - w / 2.0)
}

/// Clamp center Y so the component stays within [0, board_h].
#[inline]
fn clamp_y(cy: f64, h: f64, board_h: f64) -> f64 {
    cy.max(h / 2.0).min(board_h - h / 2.0)
}

/// Run iterative push-apart legalization on placement output.
///
/// Modifies `output.positions` in place to resolve all AABB overlaps.
/// Returns `LegalizeResult` with `ok = true` if all overlaps resolved.
pub fn legalize(
    output: &mut PlacerOutput,
    input: &PlacerInput,
    max_iterations: usize,
) -> LegalizeResult {
    let mut total_displacement = 0.0;

    // Fast path
    let overlaps = find_overlaps(&output.positions, &input.components);
    if overlaps.is_empty() {
        return LegalizeResult {
            ok: true,
            iterations: 0,
            total_displacement: 0.0,
        };
    }

    for iteration in 1..=max_iterations {
        let overlaps = find_overlaps(&output.positions, &input.components);
        if overlaps.is_empty() {
            return LegalizeResult {
                ok: true,
                iterations: iteration - 1,
                total_displacement,
            };
        }

        for (i, j) in &overlaps {
            total_displacement += push_apart(
                *i,
                *j,
                &mut output.positions,
                &input.components,
                input.board_width,
                input.board_height,
            );
        }
    }

    // Check final state
    let overlaps = find_overlaps(&output.positions, &input.components);
    LegalizeResult {
        ok: overlaps.is_empty(),
        iterations: max_iterations,
        total_displacement,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn no_overlap_is_noop() {
        let input = PlacerInput {
            board_width: 100.0,
            board_height: 100.0,
            components: vec![
                Component { ref_name: "U1".into(), width: 10.0, height: 10.0, fixed: false },
                Component { ref_name: "U2".into(), width: 10.0, height: 10.0, fixed: false },
            ],
            netlist: Default::default(),
            near_pairs: vec![],
            module_pairs: vec![],
            exclusion_zones: vec![],
            bga_indices: vec![],
            bga_radii: vec![],
            initial_positions: None,
            net_weights: None,
        };
        let mut output = PlacerOutput {
            positions: vec![(20.0, 50.0), (80.0, 50.0)],
            rotations: vec![0.0; 2],
            diagnostics: crate::types::PlacerDiagnostics {
                iterations: 0, final_wl: 0.0, final_overflow: 0.0, final_loss: 0.0,
            },
        };
        let result = legalize(&mut output, &input, 100);
        assert!(result.ok);
        assert_eq!(result.iterations, 0);
    }
}
