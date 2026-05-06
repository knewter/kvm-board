//! Push-apart overlap removal (legalization).
//!
//! Iteratively finds overlapping component pairs (AABB test), pushes them
//! apart along the minimum-overlap axis, and clamps to board bounds.
//! Port of `scripts/kicad/placer/legalize.py:295-400`.

use crate::types::{Component, PlacerInput, PlacerOutput, RotationConstraint};

#[derive(Debug, Clone, Copy)]
struct Aabb {
    cx: f64,
    cy: f64,
    hx: f64,
    hy: f64,
}

impl Aabb {
    fn left(self) -> f64 {
        self.cx - self.hx
    }

    fn right(self) -> f64 {
        self.cx + self.hx
    }

    fn top(self) -> f64 {
        self.cy - self.hy
    }

    fn bottom(self) -> f64 {
        self.cy + self.hy
    }
}

/// World-space AABB half-extents of a component, accounting for its
/// `rotation_constraint`. For `Fixed(angle)` rotations the AABB grows
/// in both axes per `(|cos|·w + |sin|·h)/2`; at 45° on a square it's
/// sqrt(2)/2 ≈ 0.707× larger than the unrotated half-extent. For
/// non-Fixed (default-orthogonal etc.), the rotation is treated as 0°
/// for legalization — those components either stay axis-aligned or are
/// SA-refined later. Caller passes the unrotated `width`/`height` from
/// the Component; this helper returns the world-space half-extents.
pub(crate) fn rotated_half_extents(comp: &Component) -> (f64, f64) {
    let rot_deg = match comp.rotation_constraint {
        RotationConstraint::Fixed(a) => a,
        _ => 0.0,
    };
    if rot_deg.abs() < 1e-9
        || (rot_deg - 90.0).abs() < 1e-9
        || (rot_deg - 180.0).abs() < 1e-9
        || (rot_deg - 270.0).abs() < 1e-9
    {
        // Orthogonal: AABB is axis-aligned (and 90/270 swap w/h).
        let swap = (rot_deg - 90.0).abs() < 1e-9 || (rot_deg - 270.0).abs() < 1e-9;
        let (w, h) = if swap {
            (comp.height, comp.width)
        } else {
            (comp.width, comp.height)
        };
        return (w * 0.5, h * 0.5);
    }
    let r = rot_deg.to_radians();
    let c = r.cos().abs();
    let s = r.sin().abs();
    let hx = (c * comp.width + s * comp.height) * 0.5;
    let hy = (s * comp.width + c * comp.height) * 0.5;
    (hx, hy)
}

fn rotation_degrees(comp: &Component) -> f64 {
    match comp.rotation_constraint {
        RotationConstraint::Fixed(angle) => angle,
        _ => 0.0,
    }
}

fn rotated_origin_offset(offset: (f64, f64), rot_deg: f64) -> (f64, f64) {
    if rot_deg.abs() < 1e-9 {
        return offset;
    }
    let r = rot_deg.to_radians();
    let c = r.cos();
    let s = r.sin();
    // KiCad footprint local coordinates use screen-style positive-Y-down
    // rotation. This matches pcb_io.rs edge packing and final placement.
    (offset.0 * c + offset.1 * s, -offset.0 * s + offset.1 * c)
}

fn component_origin_offset(input: &PlacerInput, idx: usize) -> (f64, f64) {
    input
        .component_origin_offsets
        .get(idx)
        .copied()
        .unwrap_or((0.0, 0.0))
}

fn component_aabb(input: &PlacerInput, positions: &[(f64, f64)], idx: usize) -> Aabb {
    let comp = &input.components[idx];
    let (x, y) = positions[idx];
    let (hx, hy) = rotated_half_extents(comp);
    let offset = rotated_origin_offset(component_origin_offset(input, idx), rotation_degrees(comp));
    Aabb {
        cx: x + offset.0,
        cy: y + offset.1,
        hx,
        hy,
    }
}

fn aabbs_overlap_with_margin(a: Aabb, b: Aabb, margin: f64) -> bool {
    a.left() < b.right() + margin
        && a.right() > b.left() - margin
        && a.top() < b.bottom() + margin
        && a.bottom() > b.top() - margin
}

/// Result of a legalization pass.
#[derive(Debug, Clone)]
pub struct LegalizeResult {
    pub ok: bool,
    pub iterations: usize,
    pub total_displacement: f64,
    pub issues: Vec<String>,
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
fn find_overlaps(positions: &[(f64, f64)], input: &PlacerInput) -> Vec<(usize, usize)> {
    let n = positions.len();
    let mut pairs = Vec::new();
    for i in 0..n {
        let a = component_aabb(input, positions, i);
        for j in (i + 1)..n {
            let b = component_aabb(input, positions, j);
            if a.left() < b.right()
                && a.right() > b.left()
                && a.top() < b.bottom()
                && a.bottom() > b.top()
            {
                pairs.push((i, j));
            }
        }
    }
    pairs
}

fn overlap_amount(
    positions: &[(f64, f64)],
    input: &PlacerInput,
    i: usize,
    j: usize,
) -> Option<(f64, f64)> {
    let a = component_aabb(input, positions, i);
    let b = component_aabb(input, positions, j);
    let ox = (a.hx + b.hx) - (b.cx - a.cx).abs();
    let oy = (a.hy + b.hy) - (b.cy - a.cy).abs();
    if ox > 0.0 && oy > 0.0 {
        Some((ox, oy))
    } else {
        None
    }
}

fn collect_legalize_issues(
    positions: &[(f64, f64)],
    input: &PlacerInput,
    limit: usize,
) -> Vec<String> {
    let mut issues = Vec::new();
    for (i, j) in find_overlaps(positions, input) {
        if issues.len() >= limit {
            break;
        }
        let Some((ox, oy)) = overlap_amount(positions, input, i, j) else {
            continue;
        };
        let (ax, ay) = positions[i];
        let (bx, by) = positions[j];
        issues.push(format!(
            "overlap {}{} @ ({:.2},{:.2}) vs {}{} @ ({:.2},{:.2}): ox={:.2} oy={:.2}",
            input.components[i].ref_name,
            if input.components[i].fixed {
                "[fixed]"
            } else {
                ""
            },
            ax,
            ay,
            input.components[j].ref_name,
            if input.components[j].fixed {
                "[fixed]"
            } else {
                ""
            },
            bx,
            by,
            ox,
            oy,
        ));
    }

    'outer: for (i, comp) in input.components.iter().enumerate() {
        if comp.fixed {
            continue;
        }
        let aabb = component_aabb(input, positions, i);
        for (zone_idx, zone) in input.exclusion_zones.iter().enumerate() {
            let ox = (aabb.right().min(zone.x + zone.w) - aabb.left().max(zone.x)).max(0.0);
            let oy = (aabb.bottom().min(zone.y + zone.h) - aabb.top().max(zone.y)).max(0.0);
            if ox > 0.0 && oy > 0.0 {
                if issues.len() >= limit {
                    break 'outer;
                }
                issues.push(format!(
                    "exclusion {} @ ({:.2},{:.2}) vs zone#{} ({:.2},{:.2}) {:.2}x{:.2}: ox={:.2} oy={:.2}",
                    comp.ref_name, positions[i].0, positions[i].1, zone_idx, zone.x, zone.y, zone.w, zone.h, ox, oy,
                ));
            }
        }
    }
    issues
}

/// Push two overlapping components apart along the minimum-overlap axis.
/// Returns displacement applied.
fn push_apart(i: usize, j: usize, positions: &mut [(f64, f64)], input: &PlacerInput) -> f64 {
    let (ax, ay) = positions[i];
    let (bx, by) = positions[j];
    let a = component_aabb(input, positions, i);
    let b = component_aabb(input, positions, j);
    let a_off = rotated_origin_offset(
        component_origin_offset(input, i),
        rotation_degrees(&input.components[i]),
    );
    let b_off = rotated_origin_offset(
        component_origin_offset(input, j),
        rotation_degrees(&input.components[j]),
    );

    // Overlap amounts on each axis (center-based AABB, rotation-aware)
    let ox = (a.hx + b.hx) - (b.cx - a.cx).abs();
    let oy = (a.hy + b.hy) - (b.cy - a.cy).abs();

    if ox <= 0.0 || oy <= 0.0 {
        return 0.0; // no actual overlap
    }

    let a_fixed = input.components[i].fixed;
    let b_fixed = input.components[j].fixed;
    if a_fixed && b_fixed {
        return 0.0;
    }

    let total_shift = ox.min(oy) + NUDGE;

    let displacement = if ox <= oy {
        // Push on X axis
        if a_fixed {
            let dir = if b.cx >= a.cx { 1.0 } else { -1.0 };
            let new_bx = clamp_origin_x(bx + dir * total_shift, b.hx, b_off.0, input.board_width);
            positions[j].0 = new_bx;
            (new_bx - bx).abs()
        } else if b_fixed {
            let dir = if a.cx <= b.cx { -1.0 } else { 1.0 };
            let new_ax = clamp_origin_x(ax + dir * total_shift, a.hx, a_off.0, input.board_width);
            positions[i].0 = new_ax;
            (new_ax - ax).abs()
        } else {
            let half = total_shift / 2.0;
            let (new_ax, new_bx) = if a.cx < b.cx {
                (
                    clamp_origin_x(ax - half, a.hx, a_off.0, input.board_width),
                    clamp_origin_x(bx + half, b.hx, b_off.0, input.board_width),
                )
            } else {
                (
                    clamp_origin_x(ax + half, a.hx, a_off.0, input.board_width),
                    clamp_origin_x(bx - half, b.hx, b_off.0, input.board_width),
                )
            };
            positions[i].0 = new_ax;
            positions[j].0 = new_bx;
            (new_ax - ax).abs() + (new_bx - bx).abs()
        }
    } else {
        // Push on Y axis
        if a_fixed {
            let dir = if b.cy >= a.cy { 1.0 } else { -1.0 };
            let new_by = clamp_origin_y(by + dir * total_shift, b.hy, b_off.1, input.board_height);
            positions[j].1 = new_by;
            (new_by - by).abs()
        } else if b_fixed {
            let dir = if a.cy <= b.cy { -1.0 } else { 1.0 };
            let new_ay = clamp_origin_y(ay + dir * total_shift, a.hy, a_off.1, input.board_height);
            positions[i].1 = new_ay;
            (new_ay - ay).abs()
        } else {
            let half = total_shift / 2.0;
            let (new_ay, new_by) = if a.cy < b.cy {
                (
                    clamp_origin_y(ay - half, a.hy, a_off.1, input.board_height),
                    clamp_origin_y(by + half, b.hy, b_off.1, input.board_height),
                )
            } else {
                (
                    clamp_origin_y(ay + half, a.hy, a_off.1, input.board_height),
                    clamp_origin_y(by - half, b.hy, b_off.1, input.board_height),
                )
            };
            positions[i].1 = new_ay;
            positions[j].1 = new_by;
            (new_ay - ay).abs() + (new_by - by).abs()
        }
    };

    displacement
}

#[inline]
fn clamp_origin_x(origin_x: f64, hx: f64, origin_to_center_x: f64, board_w: f64) -> f64 {
    let min = hx - origin_to_center_x;
    let max = board_w - hx - origin_to_center_x;
    if min <= max {
        origin_x.clamp(min, max)
    } else {
        (min + max) * 0.5
    }
}

#[inline]
fn clamp_origin_y(origin_y: f64, hy: f64, origin_to_center_y: f64, board_h: f64) -> f64 {
    let min = hy - origin_to_center_y;
    let max = board_h - hy - origin_to_center_y;
    if min <= max {
        origin_y.clamp(min, max)
    } else {
        (min + max) * 0.5
    }
}

/// Check if any movable component overlaps an exclusion zone.
fn has_exclusion_zone_violation(positions: &[(f64, f64)], input: &PlacerInput) -> bool {
    for (i, comp) in input.components.iter().enumerate() {
        if comp.fixed {
            continue;
        }
        let aabb = component_aabb(input, positions, i);
        for zone in &input.exclusion_zones {
            let ox = (aabb.right().min(zone.x + zone.w) - aabb.left().max(zone.x)).max(0.0);
            let oy = (aabb.bottom().min(zone.y + zone.h) - aabb.top().max(zone.y)).max(0.0);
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
        let aabb = component_aabb(input, &output.positions, i);
        let origin_offset = rotated_origin_offset(
            component_origin_offset(input, i),
            rotation_degrees(&input.components[i]),
        );

        for zone in &input.exclusion_zones {
            let zone_right = zone.x + zone.w;
            let zone_bottom = zone.y + zone.h;

            let ox = (aabb.right().min(zone_right) - aabb.left().max(zone.x)).max(0.0);
            let oy = (aabb.bottom().min(zone_bottom) - aabb.top().max(zone.y)).max(0.0);

            if ox > 0.0 && oy > 0.0 {
                if ox <= oy {
                    if aabb.cx < zone.x + zone.w / 2.0 {
                        output.positions[i].0 = zone.x - aabb.hx - origin_offset.0 - NUDGE;
                    } else {
                        output.positions[i].0 = zone_right + aabb.hx - origin_offset.0 + NUDGE;
                    }
                } else {
                    if aabb.cy < zone.y + zone.h / 2.0 {
                        output.positions[i].1 = zone.y - aabb.hy - origin_offset.1 - NUDGE;
                    } else {
                        output.positions[i].1 = zone_bottom + aabb.hy - origin_offset.1 + NUDGE;
                    }
                }
                output.positions[i].0 = clamp_origin_x(
                    output.positions[i].0,
                    aabb.hx,
                    origin_offset.0,
                    input.board_width,
                );
                output.positions[i].1 = clamp_origin_y(
                    output.positions[i].1,
                    aabb.hy,
                    origin_offset.1,
                    input.board_height,
                );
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
    let overlaps = find_overlaps(&output.positions, input);
    let has_ez = has_exclusion_zone_violation(&output.positions, input);
    if overlaps.is_empty() && !has_ez {
        return LegalizeResult {
            ok: true,
            iterations: 0,
            total_displacement: 0.0,
            issues: Vec::new(),
        };
    }

    for iteration in 1..=max_iterations {
        let overlaps = find_overlaps(&output.positions, input);
        let has_ez = has_exclusion_zone_violation(&output.positions, input);
        if overlaps.is_empty() && !has_ez {
            return LegalizeResult {
                ok: true,
                iterations: iteration - 1,
                total_displacement,
                issues: Vec::new(),
            };
        }

        for (i, j) in &overlaps {
            total_displacement += push_apart(*i, *j, &mut output.positions, input);
        }

        // Exclusion zone enforcement: push movable components out of zones.
        total_displacement += enforce_exclusion_zones(output, input);
    }

    // Check final state
    let overlaps = find_overlaps(&output.positions, input);
    let has_ez = has_exclusion_zone_violation(&output.positions, input);
    let ok = overlaps.is_empty() && !has_ez;
    let issues = if ok {
        Vec::new()
    } else {
        collect_legalize_issues(&output.positions, input, 32)
    };
    LegalizeResult {
        ok,
        iterations: max_iterations,
        total_displacement,
        issues,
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
            let a = component_aabb(input, &output.positions, i);
            let a_off = rotated_origin_offset(
                component_origin_offset(input, i),
                rotation_degrees(&input.components[i]),
            );
            for j in (i + 1)..n {
                let (bx, by) = output.positions[j];
                let b = component_aabb(input, &output.positions, j);
                let b_off = rotated_origin_offset(
                    component_origin_offset(input, j),
                    rotation_degrees(&input.components[j]),
                );
                let dx = (b.cx - a.cx).abs();
                let dy = (b.cy - a.cy).abs();
                let gap_x = dx - (a.hx + b.hx);
                let gap_y = dy - (a.hy + b.hy);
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
                    let dir = if b.cx >= a.cx { 1.0 } else { -1.0 };
                    if a_fixed {
                        let new_bx =
                            clamp_origin_x(bx + dir * shift, b.hx, b_off.0, input.board_width);
                        total_displacement += (new_bx - bx).abs();
                        output.positions[j].0 = new_bx;
                    } else if b_fixed {
                        let new_ax =
                            clamp_origin_x(ax - dir * shift, a.hx, a_off.0, input.board_width);
                        total_displacement += (new_ax - ax).abs();
                        output.positions[i].0 = new_ax;
                    } else {
                        let half = shift * 0.5;
                        let new_ax =
                            clamp_origin_x(ax - dir * half, a.hx, a_off.0, input.board_width);
                        let new_bx =
                            clamp_origin_x(bx + dir * half, b.hx, b_off.0, input.board_width);
                        total_displacement += (new_ax - ax).abs() + (new_bx - bx).abs();
                        output.positions[i].0 = new_ax;
                        output.positions[j].0 = new_bx;
                    }
                } else {
                    let dir = if b.cy >= a.cy { 1.0 } else { -1.0 };
                    if a_fixed {
                        let new_by =
                            clamp_origin_y(by + dir * shift, b.hy, b_off.1, input.board_height);
                        total_displacement += (new_by - by).abs();
                        output.positions[j].1 = new_by;
                    } else if b_fixed {
                        let new_ay =
                            clamp_origin_y(ay - dir * shift, a.hy, a_off.1, input.board_height);
                        total_displacement += (new_ay - ay).abs();
                        output.positions[i].1 = new_ay;
                    } else {
                        let half = shift * 0.5;
                        let new_ay =
                            clamp_origin_y(ay - dir * half, a.hy, a_off.1, input.board_height);
                        let new_by =
                            clamp_origin_y(by + dir * half, b.hy, b_off.1, input.board_height);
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

    // HPWL cost function
    let hpwl = |positions: &[(f64, f64)]| -> f64 {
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
                let (px, py) = (cx + pin.offset_x, cy + pin.offset_y);
                xn = xn.min(px);
                xx = xx.max(px);
                yn = yn.min(py);
                yx = yx.max(py);
            }
            total += (xx - xn) + (yx - yn);
        }
        total
    };

    let initial_cost = hpwl(&output.positions);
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
        let a_aabb = component_aabb(input, &output.positions, a);
        let b_aabb = component_aabb(input, &output.positions, b);
        let overlap_a = input.components.iter().enumerate().any(|(j, _cj)| {
            if j == a {
                return false;
            }
            aabbs_overlap_with_margin(a_aabb, component_aabb(input, &output.positions, j), 0.3)
        });
        let overlap_b = !overlap_a
            && input.components.iter().enumerate().any(|(j, _cj)| {
                if j == b || j == a {
                    return false;
                }
                aabbs_overlap_with_margin(b_aabb, component_aabb(input, &output.positions, j), 0.3)
            });

        if overlap_a || overlap_b {
            output.positions.swap(a, b); // undo
            continue;
        }

        let new_cost = hpwl(&output.positions);
        let delta = new_cost - current_cost;

        if delta < 0.0 || (t > 1e-6 && rng() < (-delta / t).exp()) {
            current_cost = new_cost;
            accepted += 1;
        } else {
            output.positions.swap(a, b); // undo
        }
    }

    eprintln!(
        "  SA refine: {} accepted of {} iterations, HPWL {:.1} -> {:.1}",
        accepted, iterations, initial_cost, current_cost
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
            component_origin_offsets: vec![],
            initial_positions: None,
            position_anchors: vec![],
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
            component_origin_offsets: vec![],
            initial_positions: None,
            position_anchors: vec![],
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
}
