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

    let displacement = if ox <= oy {
        // Push on X axis
        if a_fixed {
            let dir = if bx >= ax { 1.0 } else { -1.0 };
            let new_bx = clamp_x(bx + dir * total_shift, bw, board_w);
            positions[j].0 = new_bx;
            (new_bx - bx).abs()
        } else if b_fixed {
            let dir = if ax <= bx { -1.0 } else { 1.0 };
            let new_ax = clamp_x(ax + dir * total_shift, aw, board_w);
            positions[i].0 = new_ax;
            (new_ax - ax).abs()
        } else {
            let half = total_shift / 2.0;
            let (new_ax, new_bx) = if ax < bx {
                (
                    clamp_x(ax - half, aw, board_w),
                    clamp_x(bx + half, bw, board_w),
                )
            } else {
                (
                    clamp_x(ax + half, aw, board_w),
                    clamp_x(bx - half, bw, board_w),
                )
            };
            positions[i].0 = new_ax;
            positions[j].0 = new_bx;
            (new_ax - ax).abs() + (new_bx - bx).abs()
        }
    } else {
        // Push on Y axis
        if a_fixed {
            let dir = if by >= ay { 1.0 } else { -1.0 };
            let new_by = clamp_y(by + dir * total_shift, bh, board_h);
            positions[j].1 = new_by;
            (new_by - by).abs()
        } else if b_fixed {
            let dir = if ay <= by { -1.0 } else { 1.0 };
            let new_ay = clamp_y(ay + dir * total_shift, ah, board_h);
            positions[i].1 = new_ay;
            (new_ay - ay).abs()
        } else {
            let half = total_shift / 2.0;
            let (new_ay, new_by) = if ay < by {
                (
                    clamp_y(ay - half, ah, board_h),
                    clamp_y(by + half, bh, board_h),
                )
            } else {
                (
                    clamp_y(ay + half, ah, board_h),
                    clamp_y(by - half, bh, board_h),
                )
            };
            positions[i].1 = new_ay;
            positions[j].1 = new_by;
            (new_ay - ay).abs() + (new_by - by).abs()
        }
    };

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

/// Check if any movable component overlaps an exclusion zone.
fn has_exclusion_zone_violation(
    positions: &[(f64, f64)],
    components: &[Component],
    exclusion_zones: &[crate::types::Rect],
) -> bool {
    for (i, comp) in components.iter().enumerate() {
        if comp.fixed {
            continue;
        }
        let (cx, cy) = positions[i];
        let hw = comp.width / 2.0;
        let hh = comp.height / 2.0;
        for zone in exclusion_zones {
            let ox = ((cx + hw).min(zone.x + zone.w) - (cx - hw).max(zone.x)).max(0.0);
            let oy = ((cy + hh).min(zone.y + zone.h) - (cy - hh).max(zone.y)).max(0.0);
            if ox > 0.0 && oy > 0.0 {
                return true;
            }
        }
    }
    false
}

/// Push movable components out of exclusion zones. Returns displacement.
fn enforce_exclusion_zones(output: &mut PlacerOutput, input: &PlacerInput) -> f64 {
    let mut disp = 0.0;
    let n = input.components.len();
    for i in 0..n {
        if input.components[i].fixed {
            continue;
        }
        let (cx, cy) = output.positions[i];
        let hw = input.components[i].width / 2.0;
        let hh = input.components[i].height / 2.0;

        for zone in &input.exclusion_zones {
            let comp_left = cx - hw;
            let comp_right = cx + hw;
            let comp_top = cy - hh;
            let comp_bottom = cy + hh;

            let zone_right = zone.x + zone.w;
            let zone_bottom = zone.y + zone.h;

            let ox = (comp_right.min(zone_right) - comp_left.max(zone.x)).max(0.0);
            let oy = (comp_bottom.min(zone_bottom) - comp_top.max(zone.y)).max(0.0);

            if ox > 0.0 && oy > 0.0 {
                if ox <= oy {
                    if cx < zone.x + zone.w / 2.0 {
                        output.positions[i].0 = zone.x - hw - NUDGE;
                    } else {
                        output.positions[i].0 = zone_right + hw + NUDGE;
                    }
                } else {
                    if cy < zone.y + zone.h / 2.0 {
                        output.positions[i].1 = zone.y - hh - NUDGE;
                    } else {
                        output.positions[i].1 = zone_bottom + hh + NUDGE;
                    }
                }
                output.positions[i].0 = output.positions[i].0.clamp(hw, input.board_width - hw);
                output.positions[i].1 = output.positions[i].1.clamp(hh, input.board_height - hh);
                disp += ox.min(oy) + NUDGE;
            }
        }
    }
    disp
}

/// Run iterative push-apart legalization on placement output.
///
/// Modifies `output.positions` in place to resolve all AABB overlaps
/// and exclusion zone violations.
/// Returns `LegalizeResult` with `ok = true` if all overlaps resolved.
pub fn legalize(
    output: &mut PlacerOutput,
    input: &PlacerInput,
    max_iterations: usize,
) -> LegalizeResult {
    let mut total_displacement = 0.0;

    // Fast path: no overlaps AND no exclusion zone violations
    let overlaps = find_overlaps(&output.positions, &input.components);
    let has_ez =
        has_exclusion_zone_violation(&output.positions, &input.components, &input.exclusion_zones);
    if overlaps.is_empty() && !has_ez {
        return LegalizeResult {
            ok: true,
            iterations: 0,
            total_displacement: 0.0,
        };
    }

    for iteration in 1..=max_iterations {
        let overlaps = find_overlaps(&output.positions, &input.components);
        let has_ez = has_exclusion_zone_violation(
            &output.positions,
            &input.components,
            &input.exclusion_zones,
        );
        if overlaps.is_empty() && !has_ez {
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

        // Exclusion zone enforcement: push movable components out of zones.
        total_displacement += enforce_exclusion_zones(output, input);
    }

    // Check final state
    let overlaps = find_overlaps(&output.positions, &input.components);
    let has_ez =
        has_exclusion_zone_violation(&output.positions, &input.components, &input.exclusion_zones);
    LegalizeResult {
        ok: overlaps.is_empty() && !has_ez,
        iterations: max_iterations,
        total_displacement,
    }
}

/// Post-legalization clearance nudge: for pairs of components whose AABBs
/// are within `min_clearance` of each other (but not overlapping), apply
/// the minimum separation push to bring them to exactly `min_clearance`
/// apart. Preserves the placement topology; only corrects pairs that
/// would otherwise fail DRC.
///
/// Unlike the main legalize loop, this does NOT inflate AABBs globally,
/// so it only disturbs the too-close pair.
pub fn clearance_nudge(
    output: &mut PlacerOutput,
    input: &PlacerInput,
    min_clearance: f64,
    max_iterations: usize,
) -> f64 {
    let n = input.components.len();
    let mut total_displacement = 0.0;

    for _ in 0..max_iterations {
        let mut any_nudge = false;
        for i in 0..n {
            let (ax, ay) = output.positions[i];
            let aw = input.components[i].width;
            let ah = input.components[i].height;
            for j in (i + 1)..n {
                let (bx, by) = output.positions[j];
                let bw = input.components[j].width;
                let bh = input.components[j].height;
                let dx = (bx - ax).abs();
                let dy = (by - ay).abs();
                let gap_x = dx - (aw + bw) / 2.0;
                let gap_y = dy - (ah + bh) / 2.0;
                if gap_x >= min_clearance || gap_y >= min_clearance {
                    continue;
                }
                let deficit_x = min_clearance - gap_x;
                let deficit_y = min_clearance - gap_y;
                let deficit = deficit_x.min(deficit_y);
                if deficit <= 0.0 {
                    continue;
                }
                let a_fixed = input.components[i].fixed;
                let b_fixed = input.components[j].fixed;
                if a_fixed && b_fixed {
                    continue;
                }
                let push_x = deficit_x < deficit_y;
                let shift = deficit;
                if push_x {
                    let dir = if bx >= ax { 1.0 } else { -1.0 };
                    if a_fixed {
                        let new_bx = clamp_x(bx + dir * shift, bw, input.board_width);
                        total_displacement += (new_bx - bx).abs();
                        output.positions[j].0 = new_bx;
                    } else if b_fixed {
                        let new_ax = clamp_x(ax - dir * shift, aw, input.board_width);
                        total_displacement += (new_ax - ax).abs();
                        output.positions[i].0 = new_ax;
                    } else {
                        let half = shift * 0.5;
                        let new_ax = clamp_x(ax - dir * half, aw, input.board_width);
                        let new_bx = clamp_x(bx + dir * half, bw, input.board_width);
                        total_displacement += (new_ax - ax).abs() + (new_bx - bx).abs();
                        output.positions[i].0 = new_ax;
                        output.positions[j].0 = new_bx;
                    }
                } else {
                    let dir = if by >= ay { 1.0 } else { -1.0 };
                    if a_fixed {
                        let new_by = clamp_y(by + dir * shift, bh, input.board_height);
                        total_displacement += (new_by - by).abs();
                        output.positions[j].1 = new_by;
                    } else if b_fixed {
                        let new_ay = clamp_y(ay - dir * shift, ah, input.board_height);
                        total_displacement += (new_ay - ay).abs();
                        output.positions[i].1 = new_ay;
                    } else {
                        let half = shift * 0.5;
                        let new_ay = clamp_y(ay - dir * half, ah, input.board_height);
                        let new_by = clamp_y(by + dir * half, bh, input.board_height);
                        total_displacement += (new_ay - ay).abs() + (new_by - by).abs();
                        output.positions[i].1 = new_ay;
                        output.positions[j].1 = new_by;
                    }
                }
                any_nudge = true;
            }
        }
        if !any_nudge {
            break;
        }
    }
    total_displacement
}

/// SA refinement: short annealing pass that swaps pairs of movable components
/// with similar footprint sizes. Swap-based SA preserves placement structure
/// (no new overlaps) while allowing HPWL reduction. Only strict improvements
/// or Boltzmann-accepted small regressions are kept.
pub fn sa_refine(output: &mut PlacerOutput, input: &PlacerInput, iterations: usize) -> f64 {
    use std::collections::HashSet;

    let n = input.components.len();
    if n < 2 {
        return 0.0;
    }

    let mut rng_state: u64 = input.board_width.to_bits() ^ input.board_height.to_bits();
    let mut rng = || -> f64 {
        rng_state = rng_state
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (rng_state >> 33) as f64 / (1u64 << 31) as f64
    };

    let fixed: HashSet<usize> = input
        .components
        .iter()
        .enumerate()
        .filter(|(_, c)| c.fixed)
        .map(|(i, _)| i)
        .collect();

    // Build list of movable component indices
    let movable: Vec<usize> = (0..n).filter(|i| !fixed.contains(i)).collect();
    if movable.len() < 2 {
        return 0.0;
    }

    // HPWL cost function — applies per-component rotation when computing
    // pin world positions so rotation candidates are scored faithfully.
    let hpwl = |positions: &[(f64, f64)], rotations: &[f64]| -> f64 {
        let mut total = 0.0;
        for net in &input.netlist.nets {
            if net.pins.len() < 2 {
                continue;
            }
            let (mut xn, mut xx, mut yn, mut yx) = (
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::INFINITY,
                f64::NEG_INFINITY,
            );
            for pin in &net.pins {
                let (cx, cy) = positions[pin.comp_idx];
                let rot_deg = rotations[pin.comp_idx];
                let (px, py) = if rot_deg.abs() < 1e-9 {
                    (cx + pin.offset_x, cy + pin.offset_y)
                } else {
                    let r = rot_deg.to_radians();
                    let c = r.cos();
                    let s = r.sin();
                    (
                        cx + pin.offset_x * c - pin.offset_y * s,
                        cy + pin.offset_x * s + pin.offset_y * c,
                    )
                };
                xn = xn.min(px);
                xx = xx.max(px);
                yn = yn.min(py);
                yx = yx.max(py);
            }
            total += (xx - xn) + (yx - yn);
        }
        total
    };

    let initial_cost = hpwl(&output.positions, &output.rotations);
    let mut current_cost = initial_cost;
    let t0 = current_cost * 0.005; // moderate initial temperature
    let mut accepted = 0;
    let nm = movable.len();

    for iter in 0..iterations {
        let t = t0 * (1.0 - iter as f64 / iterations as f64);

        // Pick two random movable components
        let ai = (rng() * nm as f64) as usize % nm;
        let mut bi = (rng() * (nm - 1) as f64) as usize % (nm - 1);
        if bi >= ai {
            bi += 1;
        }
        let a = movable[ai];
        let b = movable[bi];

        // Only swap if components have similar sizes (within 2x)
        let (wa, ha) = (input.components[a].width, input.components[a].height);
        let (wb, hb) = (input.components[b].width, input.components[b].height);
        let area_a = wa * ha;
        let area_b = wb * hb;
        if area_a > 2.0 * area_b || area_b > 2.0 * area_a {
            continue;
        }

        // Swap positions
        output.positions.swap(a, b);

        // Check that the swapped components don't overlap with neighbors
        // (since sizes may differ slightly, overlap is possible after swap)
        let overlap_a = input.components.iter().enumerate().any(|(j, cj)| {
            if j == a {
                return false;
            }
            let (xj, yj) = output.positions[j];
            let (xa, ya) = output.positions[a];
            (xa - xj).abs() < (wa + cj.width) / 2.0 + 0.3
                && (ya - yj).abs() < (ha + cj.height) / 2.0 + 0.3
        });
        let overlap_b = !overlap_a
            && input.components.iter().enumerate().any(|(j, cj)| {
                if j == b || j == a {
                    return false;
                }
                let (xj, yj) = output.positions[j];
                let (xb, yb) = output.positions[b];
                (xb - xj).abs() < (wb + cj.width) / 2.0 + 0.3
                    && (yb - yj).abs() < (hb + cj.height) / 2.0 + 0.3
            });

        if overlap_a || overlap_b {
            output.positions.swap(a, b); // undo
            continue;
        }

        let new_cost = hpwl(&output.positions, &output.rotations);
        let delta = new_cost - current_cost;

        if delta < 0.0 || (t > 1e-6 && rng() < (-delta / t).exp()) {
            current_cost = new_cost;
            accepted += 1;
        } else {
            output.positions.swap(a, b); // undo
        }
    }

    // Discrete rotation refinement: greedy try-each per movable component.
    //
    // For every component whose rotation_constraint exposes a finite
    // discrete candidate set (Discrete(set) or SnapStep with step ≥ 5°),
    // probe every candidate, keep the one with the lowest HPWL.
    //
    // Components whose `discrete_set()` returns `None` are skipped:
    //   * Fixed(angle) is not optimizable.
    //   * SnapStep with step < 5° is too dense to enumerate; the
    //     continuous gradient (Task 5) handles those.
    //
    // Default-orthogonal components (SnapStep(90°)) enumerate the
    // implicit grid [0°, 90°, 180°, 270°] — same set the previous
    // hardcoded enumeration would have used.
    let mut rot_accepted = 0;
    for &idx in &movable {
        let constraint = &input.components[idx].rotation_constraint;
        let candidates: Vec<f64> = match constraint.discrete_set() {
            Some(set) => set,
            None => continue, // Fixed or continuous (gradient handles)
        };
        if candidates.is_empty() {
            continue;
        }
        let original_rot = output.rotations[idx];
        let mut best_rot = original_rot;
        let mut best_cost = current_cost;
        for cand in &candidates {
            // Sanity: candidate must be in the discrete set (debug only).
            debug_assert!(
                candidates.iter().any(|c| (c - cand).abs() < 1e-9),
                "rotation candidate {cand} not in discrete_set"
            );
            output.rotations[idx] = *cand;
            let c = hpwl(&output.positions, &output.rotations);
            if c < best_cost {
                best_cost = c;
                best_rot = *cand;
            }
        }
        output.rotations[idx] = best_rot;
        if (best_rot - original_rot).abs() > 1e-9 {
            rot_accepted += 1;
            current_cost = best_cost;
        }
    }

    eprintln!(
        "  SA refine: {} swaps + {} rotations accepted of {} iterations, HPWL {:.1} -> {:.1}",
        accepted, rot_accepted, iterations, initial_cost, current_cost
    );
    current_cost
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::RotationConstraint;

    #[test]
    fn no_overlap_is_noop() {
        let input = PlacerInput {
            board_width: 100.0,
            board_height: 100.0,
            components: vec![
                Component {
                    ref_name: "U1".into(),
                    width: 10.0,
                    height: 10.0,
                    fixed: false,
                    rotation_constraint: RotationConstraint::default_orthogonal(),
                },
                Component {
                    ref_name: "U2".into(),
                    width: 10.0,
                    height: 10.0,
                    fixed: false,
                    rotation_constraint: RotationConstraint::default_orthogonal(),
                },
            ],
            netlist: Default::default(),
            near_pairs: vec![],
            module_pairs: vec![],
            exclusion_zones: vec![],
            bga_indices: vec![],
            bga_radii: vec![],
            initial_positions: None,
            net_weights: None,
            rotation_hints: std::collections::HashMap::new(),
            routing_failure_heatmap: None,
            default_rotation_constraint: RotationConstraint::default_orthogonal(),
        };
        let mut output = PlacerOutput {
            positions: vec![(20.0, 50.0), (80.0, 50.0)],
            rotations: vec![0.0; 2],
            diagnostics: crate::types::PlacerDiagnostics {
                iterations: 0,
                final_wl: 0.0,
                final_overflow: 0.0,
                final_loss: 0.0,
            },
        };
        let result = legalize(&mut output, &input, 100);
        assert!(result.ok);
        assert_eq!(result.iterations, 0);
    }

    #[test]
    fn exclusion_zone_pushes_component_out() {
        use crate::types::Rect;
        let input = PlacerInput {
            board_width: 100.0,
            board_height: 100.0,
            components: vec![Component {
                ref_name: "R1".into(),
                width: 4.0,
                height: 2.0,
                fixed: false,
                rotation_constraint: RotationConstraint::default_orthogonal(),
            }],
            netlist: Default::default(),
            near_pairs: vec![],
            module_pairs: vec![],
            exclusion_zones: vec![Rect {
                x: 40.0,
                y: 40.0,
                w: 20.0,
                h: 20.0,
            }],
            bga_indices: vec![],
            bga_radii: vec![],
            initial_positions: None,
            net_weights: None,
            rotation_hints: std::collections::HashMap::new(),
            routing_failure_heatmap: None,
            default_rotation_constraint: RotationConstraint::default_orthogonal(),
        };
        // Place R1 right inside the exclusion zone
        let mut output = PlacerOutput {
            positions: vec![(50.0, 50.0)],
            rotations: vec![0.0],
            diagnostics: crate::types::PlacerDiagnostics {
                iterations: 0,
                final_wl: 0.0,
                final_overflow: 0.0,
                final_loss: 0.0,
            },
        };
        let result = legalize(&mut output, &input, 100);
        assert!(result.ok);
        // Component should have been pushed outside the zone
        let (cx, cy) = output.positions[0];
        let hw = 2.0;
        let hh = 1.0;
        let inside_x = cx - hw < 60.0 && cx + hw > 40.0;
        let inside_y = cy - hh < 60.0 && cy + hh > 40.0;
        assert!(
            !(inside_x && inside_y),
            "Component should be pushed out of exclusion zone, but at ({cx}, {cy})"
        );
    }

    /// Build a 2-component PlacerInput where rotating component 0 by
    /// some angle measurably reduces the single-net HPWL.
    ///
    /// Geometry:
    ///   - Comp 0 at (10, 5), one pin at offset (5, 0). At rotation 0° the
    ///     pin world position is (15, 5); at 180° it is (5, 5).
    ///   - Comp 1 at (20, 5), one pin at offset (-5, 0). World position
    ///     (15, 5).
    ///
    /// Net 0 connects both pins. With comp 0 at rotation=180° the HPWL
    /// is 10 mm; at 0° the HPWL is 0. SA refine should find the win.
    fn make_rotation_test_input(rot_constraint: RotationConstraint) -> (PlacerInput, PlacerOutput) {
        use crate::types::{NetPins, Netlist, PinInfo};
        let components = vec![
            Component {
                ref_name: "C0".into(),
                width: 10.0,
                height: 5.0,
                fixed: false,
                rotation_constraint: rot_constraint,
            },
            Component {
                ref_name: "C1".into(),
                width: 10.0,
                height: 5.0,
                fixed: false,
                rotation_constraint: RotationConstraint::SnapStep(90.0),
            },
        ];
        let netlist = Netlist {
            nets: vec![NetPins {
                name: "N".into(),
                pins: vec![
                    PinInfo {
                        comp_idx: 0,
                        offset_x: 5.0,
                        offset_y: 0.0,
                    },
                    PinInfo {
                        comp_idx: 1,
                        offset_x: -5.0,
                        offset_y: 0.0,
                    },
                ],
            }],
        };
        let input = PlacerInput {
            board_width: 50.0,
            board_height: 20.0,
            components,
            netlist,
            near_pairs: Vec::new(),
            module_pairs: Vec::new(),
            exclusion_zones: Vec::new(),
            bga_indices: Vec::new(),
            bga_radii: Vec::new(),
            initial_positions: Some(vec![(10.0, 5.0), (20.0, 5.0)]),
            net_weights: None,
            rotation_hints: std::collections::HashMap::new(),
            routing_failure_heatmap: None,
            default_rotation_constraint: RotationConstraint::default_orthogonal(),
        };
        // Start C0 rotated 180° — pin at (5, 5), 10 mm from C1's pin.
        let output = PlacerOutput {
            positions: vec![(10.0, 5.0), (20.0, 5.0)],
            rotations: vec![180.0, 0.0],
            diagnostics: crate::types::PlacerDiagnostics {
                iterations: 0,
                final_wl: 0.0,
                final_overflow: 0.0,
                final_loss: 0.0,
            },
        };
        (input, output)
    }

    #[test]
    fn sa_refine_picks_rotation_in_discrete_set() {
        // Discrete([0, 45, 90]) — must end up at 0 (the only one of
        // these that fully aligns the pin to (15, 5)).
        let (input, mut output) =
            make_rotation_test_input(RotationConstraint::Discrete(vec![0.0, 45.0, 90.0]));
        sa_refine(&mut output, &input, 50);
        let r = output.rotations[0];
        assert!(
            (r - 0.0).abs() < 1e-9 || (r - 45.0).abs() < 1e-9 || (r - 90.0).abs() < 1e-9,
            "rotation should be in discrete set {{0, 45, 90}}, got {r}"
        );
        // Greedy search should find 0° as the minimum.
        assert!(
            (r - 0.0).abs() < 1e-9,
            "expected 0° (HPWL minimum), got {r}"
        );
    }

    #[test]
    fn sa_refine_does_not_move_fixed_rotation() {
        // Fixed(135.0) — sa_refine must not touch the rotation. Seed the
        // output rotation at 135° so the pre-condition matches the
        // constraint, then verify SA leaves it unchanged even though 0°
        // would reduce HPWL.
        let (input, mut output) = make_rotation_test_input(RotationConstraint::Fixed(135.0));
        output.rotations[0] = 135.0;
        sa_refine(&mut output, &input, 50);
        assert!(
            (output.rotations[0] - 135.0).abs() < 1e-9,
            "Fixed(135°) component must not be rotated, got {}",
            output.rotations[0]
        );
    }
}
