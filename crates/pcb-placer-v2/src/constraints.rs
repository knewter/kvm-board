//! Apply DesignGraph placement constraints to a PlaceState.
//!
//! Reads `dg.constraints.edge` and `dg.constraints.fixed` and pre-positions
//! the relevant components so the optimizer starts with edge connectors
//! near the board edges.  After optimization the same constraints are
//! re-applied as a hard snap so that momentum drift cannot push
//! edge-connected footprints off the board.
//!
//! # Edge connector placement
//!
//! Edge connectors are snapped to the board edge such that the footprint
//! body sits just inside the board boundary with a small margin.  The
//! perpendicular offset is derived from the courtyard half-extent on the
//! edge-facing side; when no courtyard is available a conservative 3 mm
//! default is used.  The along-edge coordinate is distributed evenly among
//! connectors on the same side when no explicit offset is given.
//!
//! # Fixed constraints
//!
//! Fixed components are placed at the exact (x, y) given in the constraint
//! and are NOT moved by the optimizer (they are re-snapped after every
//! optimizer call via `apply_fixed_snap`).

use std::collections::HashMap;

use designgraph::DesignGraph;

use crate::state::{ComponentState, PlaceState};

// ── Side ──────────────────────────────────────────────────────────────────────

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Side {
    Top,
    Bottom,
    Left,
    Right,
}

fn parse_side(s: &str) -> Side {
    match s.to_ascii_lowercase().as_str() {
        "bottom" => Side::Bottom,
        "left" => Side::Left,
        "right" => Side::Right,
        _ => Side::Top, // "top" or anything unknown defaults to Top
    }
}

// ── Pinned component record ───────────────────────────────────────────────────

/// Describes one component whose position must be fixed throughout optimisation.
#[derive(Debug, Clone)]
pub struct PinnedComponent {
    pub comp_idx: usize,
    pub x: f64,
    pub y: f64,
}

// ── Helpers ───────────────────────────────────────────────────────────────────

/// Build a lookup from bare ref (last segment after last `.`) and full ref
/// to component index in `state`.
fn build_ref_map(state: &PlaceState) -> HashMap<String, usize> {
    let mut map = HashMap::new();
    for (i, c) in state.components.iter().enumerate() {
        let full = c.ref_des.as_str().to_string();
        map.entry(full).or_insert(i);
        // Also index by bare ref (last segment after last dot).
        if let Some(dot) = c.ref_des.as_str().rfind('.') {
            let bare = c.ref_des.as_str()[dot + 1..].to_string();
            map.entry(bare).or_insert(i);
        }
    }
    map
}

/// Estimate the half-extent of a component perpendicular to the given side,
/// using its courtyard polygon (local offsets from the component origin).
/// Returns the maximum absolute value in the relevant axis direction.
/// Falls back to 3.0 mm if the courtyard is empty.
fn courtyard_half_extent_toward_edge(comp: &ComponentState, side: Side) -> f64 {
    if comp.courtyard.is_empty() {
        return 3.0;
    }
    let values: Vec<f64> = comp
        .courtyard
        .iter()
        .map(|&(dx, dy)| match side {
            Side::Top => -dy, // toward top edge (y=0): negative dy matters
            Side::Bottom => dy, // toward bottom edge (y=h): positive dy matters
            Side::Left => -dx, // toward left edge (x=0): negative dx matters
            Side::Right => dx, // toward right edge (x=w): positive dx matters
        })
        .collect();
    values
        .iter()
        .cloned()
        .fold(0.0_f64, f64::max)
        .max(1.0) // at least 1 mm
}

/// Compute the perpendicular (into-board) position for a component
/// snapped to `side`, given board dimensions and `pcb_edge_offset`
/// (extra inward offset from the board edge for connectors that
/// physically overhang, e.g. HDMI with `pcb_edge_offset = 3.5`).
fn edge_perp_position(
    side: Side,
    board_w: f64,
    board_h: f64,
    half_extent: f64,
    extra_inward: f64,
) -> f64 {
    // minimum margin from edge to component origin so the courtyard stays inside
    let margin = 0.5;
    let inward = half_extent + margin + extra_inward;
    match side {
        Side::Top => inward,
        Side::Bottom => board_h - inward,
        Side::Left => inward,
        Side::Right => board_w - inward,
    }
}

// ── Public API ────────────────────────────────────────────────────────────────

/// Parse `dg.constraints` and compute fixed positions for every edge-constrained
/// and fixed-constrained component.  Returns a list of `PinnedComponent` records.
///
/// The caller should:
///   1. Apply the returned pins BEFORE running the optimizer (initial positions).
///   2. Apply them AGAIN after the optimizer + legalize (hard re-snap).
pub fn build_pinned_components(
    dg: &DesignGraph,
    state: &PlaceState,
    board_w: f64,
    board_h: f64,
) -> Vec<PinnedComponent> {
    let ref_map = build_ref_map(state);
    let mut pins: Vec<PinnedComponent> = Vec::new();
    // Track which component indices have already been pinned so that
    // [[fixed]] constraints don't double-count edge-constrained components.
    let mut pinned_set: std::collections::HashSet<usize> = std::collections::HashSet::new();

    let Some(constraints) = &dg.constraints else {
        return pins;
    };

    // ── [[edge]] constraints ──────────────────────────────────────────────────
    if let Some(edges) = &constraints.edge {
        // Group connectors by side so we can spread them evenly.
        let mut by_side: HashMap<Side, Vec<&designgraph::model::constraint::EdgeConstraint>> =
            HashMap::new();
        for ec in edges {
            let side = parse_side(&ec.side);
            by_side.entry(side).or_default().push(ec);
        }

        for (side, ecs) in &by_side {
            let n = ecs.len();
            // Along-edge spread: divide the board dimension into (n+1) equal slots.
            let board_along = match side {
                Side::Top | Side::Bottom => board_w,
                Side::Left | Side::Right => board_h,
            };

            for (slot, ec) in ecs.iter().enumerate() {
                let Some(&comp_idx) = ref_map.get(&ec.ref_) else {
                    // Try bare ref (e.g. constraint says "J6", component named "conn.J6")
                    let bare = ec.ref_.rfind('.').map(|p| &ec.ref_[p + 1..]).unwrap_or(&ec.ref_);
                    let Some(&ci) = ref_map.get(bare) else {
                        eprintln!(
                            "  [constraints] WARNING: edge constraint ref '{}' not found in state",
                            ec.ref_
                        );
                        continue;
                    };
                    // Process with ci
                    let comp = &state.components[ci];
                    let half_ext = courtyard_half_extent_toward_edge(comp, *side);
                    let extra_inward = ec.pcb_edge_offset.unwrap_or(0.0);
                    let perp = edge_perp_position(*side, board_w, board_h, half_ext, extra_inward);
                    let along = board_along * (slot + 1) as f64 / (n + 1) as f64;
                    let (x, y) = match side {
                        Side::Top | Side::Bottom => (along, perp),
                        Side::Left | Side::Right => (perp, along),
                    };
                    eprintln!(
                        "  [constraints] edge-snap {}: ({:.1}, {:.1}) side={:?}",
                        comp.ref_des.as_str(), x, y, side
                    );
                    pinned_set.insert(ci);
                    pins.push(PinnedComponent { comp_idx: ci, x, y });
                    continue;
                };

                let comp = &state.components[comp_idx];
                let half_ext = courtyard_half_extent_toward_edge(comp, *side);
                let extra_inward = ec.pcb_edge_offset.unwrap_or(0.0);
                let perp = edge_perp_position(*side, board_w, board_h, half_ext, extra_inward);
                let along = board_along * (slot + 1) as f64 / (n + 1) as f64;
                let (x, y) = match side {
                    Side::Top | Side::Bottom => (along, perp),
                    Side::Left | Side::Right => (perp, along),
                };
                eprintln!(
                    "  [constraints] edge-snap {}: ({:.1}, {:.1}) side={:?}",
                    comp.ref_des.as_str(), x, y, side
                );
                pinned_set.insert(comp_idx);
                pins.push(PinnedComponent { comp_idx, x, y });
            }
        }
    }

    // ── [[fixed]] constraints ─────────────────────────────────────────────────
    if let Some(fixed_list) = &constraints.fixed {
        for fc in fixed_list {
            let ci = match ref_map.get(&fc.ref_) {
                Some(&ci) => ci,
                None => {
                    let bare =
                        fc.ref_.rfind('.').map(|p| &fc.ref_[p + 1..]).unwrap_or(&fc.ref_);
                    match ref_map.get(bare) {
                        Some(&ci) => ci,
                        None => {
                            eprintln!(
                                "  [constraints] WARNING: fixed constraint ref '{}' not found",
                                fc.ref_
                            );
                            continue;
                        }
                    }
                }
            };
            if pinned_set.contains(&ci) {
                // Already pinned by an edge constraint; edge constraint wins.
                continue;
            }
            let x = fc.x.clamp(0.5, board_w - 0.5);
            let y = fc.y.clamp(0.5, board_h - 0.5);
            eprintln!(
                "  [constraints] fixed {} at ({:.1}, {:.1})",
                state.components[ci].ref_des.as_str(), x, y
            );
            pinned_set.insert(ci);
            pins.push(PinnedComponent { comp_idx: ci, x, y });
        }
    }

    pins
}

/// Apply pinned positions to a PlaceState (pre-position or re-snap).
pub fn apply_pinned(state: &mut PlaceState, pins: &[PinnedComponent]) {
    for p in pins {
        if p.comp_idx < state.components.len() {
            state.components[p.comp_idx].x = p.x;
            state.components[p.comp_idx].y = p.y;
        }
    }
}

/// Apply initial position hints derived from [[near]] and [[groups]] constraints.
///
/// For each component referenced in a `near` constraint, if its target has a
/// pinned position (from edge/fixed constraints), nudge the component's initial
/// position toward the midpoint between its current position and the target.
/// This prevents BGA components from starting far from their HDMI/CSI connectors
/// when the optimizer needs to minimize HPWL.
///
/// Also: components in a `[[groups]]` with `zone = "center"` are nudged toward
/// the board center.
pub fn apply_near_hints(
    state: &mut PlaceState,
    dg: &DesignGraph,
    pins: &[PinnedComponent],
    board_w: f64,
    board_h: f64,
) {
    let ref_map = build_ref_map(state);
    // Build map: comp_idx → pinned (x, y)
    let pin_map: std::collections::HashMap<usize, (f64, f64)> =
        pins.iter().map(|p| (p.comp_idx, (p.x, p.y))).collect();

    let Some(constraints) = &dg.constraints else {
        return;
    };

    // --- [[near]] constraints: nudge comp toward target ---
    if let Some(nears) = &constraints.near {
        for nc in nears {
            let Some(&ci) = ref_map.get(&nc.ref_)
                .or_else(|| nc.ref_.rfind('.').and_then(|p| ref_map.get(&nc.ref_[p+1..])))
            else { continue };
            let Some(&ti) = ref_map.get(&nc.target)
                .or_else(|| nc.target.rfind('.').and_then(|p| ref_map.get(&nc.target[p+1..])))
            else { continue };
            // If the target is pinned, use its pinned position; otherwise current.
            let (tx, ty) = pin_map.get(&ti).copied().unwrap_or_else(|| {
                (state.components[ti].x, state.components[ti].y)
            });
            // Nudge comp halfway toward target.
            state.components[ci].x = (state.components[ci].x + tx) * 0.5;
            state.components[ci].y = (state.components[ci].y + ty) * 0.5;
        }
    }

    // --- [[groups]] with zone="center": nudge toward board center ---
    if let Some(groups) = &constraints.group {
        let cx = board_w * 0.5;
        let cy = board_h * 0.5;
        for gc in groups {
            let zone = gc.zone.as_deref().unwrap_or("");
            if !zone.eq_ignore_ascii_case("center") { continue; }
            for r in &gc.refs {
                let Some(&ci) = ref_map.get(r)
                    .or_else(|| r.rfind('.').and_then(|p| ref_map.get(&r[p+1..])))
                else { continue };
                // Only move non-pinned components.
                if pin_map.contains_key(&ci) { continue; }
                state.components[ci].x = (state.components[ci].x + cx) * 0.5;
                state.components[ci].y = (state.components[ci].y + cy) * 0.5;
            }
        }
    }
}

/// Hard-clamp pad world positions to the board polygon.
///
/// For each pad in each component, if the pad's world position is outside
/// [margin, board_w-margin] × [margin, board_h-margin], move the **component
/// centroid** inward by the minimum amount to bring the offending pad inside.
/// This is a correctness backstop against HDMI-TX pads landing at x < 0.
pub fn clamp_pads_to_board(state: &mut PlaceState, board_w: f64, board_h: f64, margin: f64) {
    for c in state.components.iter_mut() {
        let mut dx_fix = 0.0_f64;
        let mut dy_fix = 0.0_f64;
        for pad in &c.pad_offsets {
            let (s, cos) = c.theta.sin_cos();
            let wx = c.x + cos * pad.dx - s * pad.dy;
            let wy = c.y + s * pad.dx + cos * pad.dy;

            // Compute required shift to bring pad inside [margin, board_w-margin] × [margin, board_h-margin]
            let needed_dx = if wx < margin {
                margin - wx
            } else if wx > board_w - margin {
                (board_w - margin) - wx
            } else {
                0.0
            };
            let needed_dy = if wy < margin {
                margin - wy
            } else if wy > board_h - margin {
                (board_h - margin) - wy
            } else {
                0.0
            };

            // Take the extreme correction across all pads.
            if needed_dx.abs() > dx_fix.abs() {
                dx_fix = needed_dx;
            }
            if needed_dy.abs() > dy_fix.abs() {
                dy_fix = needed_dy;
            }
        }
        if dx_fix.abs() > 1e-9 || dy_fix.abs() > 1e-9 {
            c.x += dx_fix;
            c.y += dy_fix;
            // Also clamp centroid itself.
            c.x = c.x.clamp(margin, board_w - margin);
            c.y = c.y.clamp(margin, board_h - margin);
        }
    }
}

// ── Tests ─────────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::{ComponentState, PadOffset, PlaceState};
    use pcb_world::{object::PadShape, RefDes};

    fn make_component(ref_des: &str, x: f64, y: f64, pads: Vec<(f64, f64)>) -> ComponentState {
        ComponentState {
            ref_des: RefDes::from_str(ref_des),
            footprint_id: "test:test".to_string(),
            x,
            y,
            theta: 0.0,
            layer: "F.Cu".to_string(),
            rotation_free: true,
            mass: 1.0,
            pad_offsets: pads
                .into_iter()
                .enumerate()
                .map(|(i, (dx, dy))| PadOffset {
                    name: format!("{}", i + 1),
                    dx,
                    dy,
                    shape: PadShape::Round { d: 0.25 },
                })
                .collect(),
            courtyard: vec![(-5.0, -2.5), (5.0, -2.5), (5.0, 2.5), (-5.0, 2.5)],
        }
    }

    #[test]
    fn clamp_pads_brings_offboard_pad_inside() {
        // Component at x=1 with a pad at offset (-3, 0): pad world x = 1 + (-3) = -2 (outside board)
        let mut state = PlaceState::new();
        state.add_component(make_component("J6", 1.0, 50.0, vec![(-3.0, 0.0)]));

        let board_w = 100.0;
        let board_h = 100.0;
        let margin = 0.5;

        clamp_pads_to_board(&mut state, board_w, board_h, margin);

        let c = &state.components[0];
        let pad_wx = c.x + c.pad_offsets[0].dx; // theta=0, so no rotation
        assert!(
            pad_wx >= margin,
            "pad world x={:.3} should be >= margin={:.3}",
            pad_wx, margin
        );
    }

    #[test]
    fn clamp_pads_no_op_when_inside() {
        let mut state = PlaceState::new();
        state.add_component(make_component("U1", 50.0, 50.0, vec![(1.0, 0.0), (-1.0, 0.0)]));

        clamp_pads_to_board(&mut state, 100.0, 100.0, 0.5);

        let c = &state.components[0];
        assert!((c.x - 50.0).abs() < 1e-9, "should not move U1");
        assert!((c.y - 50.0).abs() < 1e-9, "should not move U1");
    }

    #[test]
    fn apply_pinned_sets_position() {
        let mut state = PlaceState::new();
        state.add_component(make_component("J6", 10.0, 10.0, vec![]));

        apply_pinned(
            &mut state,
            &[PinnedComponent { comp_idx: 0, x: 51.35, y: 4.5 }],
        );

        assert!((state.components[0].x - 51.35).abs() < 1e-9);
        assert!((state.components[0].y - 4.5).abs() < 1e-9);
    }
}
