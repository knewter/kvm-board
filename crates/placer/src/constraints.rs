//! Post-placement constraint application: edge snapping, module pair
//! alignment, and BGA exclusion zone generation.

use crate::types::{PlacerInput, PlacerOutput, Rect, RotationConstraint};

/// Which board edge a component should be snapped to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    Top,
    Bottom,
    Left,
    Right,
}

/// Snap a component to a board edge at a given offset along that edge.
#[derive(Debug, Clone)]
pub struct EdgeConstraint {
    /// Component reference designator (e.g. "J1").
    pub ref_name: String,
    /// Which edge to snap to.
    pub side: Side,
    /// Offset along the edge (mm from the edge's start corner).
    /// For Top/Bottom: X offset from the left.
    /// For Left/Right: Y offset from the top.
    pub offset: f64,
}

/// A pair of components that should be placed close together with
/// optional alignment.
#[derive(Debug, Clone)]
pub struct ModulePairConstraint {
    /// First component ref.
    pub ref_a: String,
    /// Second component ref.
    pub ref_b: String,
    /// Maximum allowed center-to-center distance (mm).
    pub max_distance: f64,
}

/// Collection of all placement constraints.
#[derive(Debug, Clone, Default)]
pub struct ConstraintSet {
    pub edge_constraints: Vec<EdgeConstraint>,
    pub module_pairs: Vec<ModulePairConstraint>,
}

fn norm_deg(angle: f64) -> f64 {
    angle.rem_euclid(360.0)
}

fn world_dims(w: f64, h: f64, rot: f64) -> (f64, f64) {
    let rot = norm_deg(rot);
    if (rot - 90.0).abs() < 1e-9 || (rot - 270.0).abs() < 1e-9 {
        (h, w)
    } else {
        (w, h)
    }
}

fn rotated_origin_offset(origin_to_center_x: f64, origin_to_center_y: f64, rot: f64) -> (f64, f64) {
    let rad = rot.to_radians();
    let cos = rad.cos();
    let sin = rad.sin();
    (
        origin_to_center_x * cos + origin_to_center_y * sin,
        -origin_to_center_x * sin + origin_to_center_y * cos,
    )
}

fn component_rotation(input: &PlacerInput, idx: usize) -> f64 {
    input.rotation_hints.get(&idx).copied().unwrap_or_else(|| {
        if let RotationConstraint::Fixed(angle) = input.components[idx].rotation_constraint {
            angle
        } else {
            0.0
        }
    })
}

/// Apply edge constraints to placement output.
///
/// For each edge constraint, finds the component by ref_name and snaps
/// its position to the specified board edge at the given offset.
pub fn apply_constraints(
    output: &mut PlacerOutput,
    input: &PlacerInput,
    constraints: &ConstraintSet,
) {
    for ec in &constraints.edge_constraints {
        // Find component index by ref_name
        let idx = match input
            .components
            .iter()
            .position(|c| c.ref_name == ec.ref_name)
        {
            Some(i) => i,
            None => continue,
        };

        // Skip components that were already fixed at precise positions
        // (e.g. by build_placer_input with origin-offset-aware edge positioning).
        // The optimizer preserves their positions, so re-snapping here with the
        // simpler center-based formula would undo the origin offset correction.
        if input.components[idx].fixed {
            continue;
        }

        let rot = component_rotation(input, idx);
        let (w, h) = world_dims(
            input.components[idx].width,
            input.components[idx].height,
            rot,
        );
        let (origin_offset_x, origin_offset_y) = input
            .component_origin_offsets
            .get(idx)
            .copied()
            .unwrap_or((0.0, 0.0));
        let (eox, eoy) = rotated_origin_offset(origin_offset_x, origin_offset_y, rot);

        let preserve_along = !ec.offset.is_finite();
        let (x, y) = match ec.side {
            Side::Top => {
                let along = if preserve_along {
                    output.positions[idx].0
                } else {
                    ec.offset
                };
                (
                    along.clamp(w / 2.0 - eox, input.board_width - w / 2.0 - eox),
                    h / 2.0 - eoy,
                )
            }
            Side::Bottom => {
                let along = if preserve_along {
                    output.positions[idx].0
                } else {
                    ec.offset
                };
                (
                    along.clamp(w / 2.0 - eox, input.board_width - w / 2.0 - eox),
                    input.board_height - h / 2.0 - eoy,
                )
            }
            Side::Left => {
                let along = if preserve_along {
                    output.positions[idx].1
                } else {
                    ec.offset
                };
                (
                    w / 2.0 - eox,
                    along.clamp(h / 2.0 - eoy, input.board_height - h / 2.0 - eoy),
                )
            }
            Side::Right => {
                let along = if preserve_along {
                    output.positions[idx].1
                } else {
                    ec.offset
                };
                (
                    input.board_width - w / 2.0 - eox,
                    along.clamp(h / 2.0 - eoy, input.board_height - h / 2.0 - eoy),
                )
            }
        };

        output.positions[idx] = (x, y);
    }

    // Module pair enforcement: if pair members are farther than max_distance,
    // pull the non-fixed one (or both) closer.
    for mp in &constraints.module_pairs {
        let idx_a = input.components.iter().position(|c| c.ref_name == mp.ref_a);
        let idx_b = input.components.iter().position(|c| c.ref_name == mp.ref_b);
        let (ia, ib) = match (idx_a, idx_b) {
            (Some(a), Some(b)) => (a, b),
            _ => continue,
        };

        let (ax, ay) = output.positions[ia];
        let (bx, by) = output.positions[ib];
        let dx = bx - ax;
        let dy = by - ay;
        let dist = (dx * dx + dy * dy).sqrt();

        if dist <= mp.max_distance || dist < 1e-9 {
            continue;
        }

        let excess = dist - mp.max_distance;
        let ux = dx / dist;
        let uy = dy / dist;

        let a_fixed = input.components[ia].fixed;
        let b_fixed = input.components[ib].fixed;

        if a_fixed && b_fixed {
            continue;
        } else if a_fixed {
            // Move B toward A
            output.positions[ib] = (bx - ux * excess, by - uy * excess);
        } else if b_fixed {
            // Move A toward B
            output.positions[ia] = (ax + ux * excess, ay + uy * excess);
        } else {
            // Split
            let half = excess / 2.0;
            output.positions[ia] = (ax + ux * half, ay + uy * half);
            output.positions[ib] = (bx - ux * half, by - uy * half);
        }
    }
}

/// Generate BGA exclusion zone rectangles.
///
/// Each BGA component gets a square exclusion zone centered on its position
/// with the given radius (half-side-length). These zones can be fed into
/// the placer as obstacles that other components must avoid.
pub fn bga_exclusion_zones(
    positions: &[(f64, f64)],
    bga_indices: &[usize],
    bga_radii: &[f64],
) -> Vec<Rect> {
    assert_eq!(
        bga_indices.len(),
        bga_radii.len(),
        "bga_indices and bga_radii must have same length"
    );

    bga_indices
        .iter()
        .zip(bga_radii.iter())
        .map(|(&idx, &radius)| {
            let (cx, cy) = positions[idx];
            Rect {
                x: cx - radius,
                y: cy - radius,
                w: radius * 2.0,
                h: radius * 2.0,
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::*;

    fn make_input(components: Vec<Component>) -> PlacerInput {
        PlacerInput {
            board_width: 120.0,
            board_height: 92.0,
            components,
            netlist: Netlist::default(),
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
        }
    }

    fn make_output(positions: Vec<(f64, f64)>) -> PlacerOutput {
        let n = positions.len();
        PlacerOutput {
            positions,
            rotations: vec![0.0; n],
            diagnostics: PlacerDiagnostics {
                iterations: 0,
                final_wl: 0.0,
                final_overflow: 0.0,
                final_loss: 0.0,
            },
        }
    }

    #[test]
    fn edge_snap_top() {
        let input = make_input(vec![Component {
            ref_name: "J1".into(),
            width: 20.0,
            height: 5.0,
            fixed: false,
            rotation_constraint: RotationConstraint::default_orthogonal(),
        }]);
        let mut output = make_output(vec![(60.0, 46.0)]);

        let cs = ConstraintSet {
            edge_constraints: vec![EdgeConstraint {
                ref_name: "J1".into(),
                side: Side::Top,
                offset: 60.0,
            }],
            module_pairs: vec![],
        };

        apply_constraints(&mut output, &input, &cs);

        assert!((output.positions[0].0 - 60.0).abs() < 1e-9);
        assert!((output.positions[0].1 - 2.5).abs() < 1e-9); // h/2 = 2.5
    }

    #[test]
    fn edge_snap_can_preserve_optimized_along_edge_coordinate() {
        let input = PlacerInput {
            board_width: 100.0,
            board_height: 50.0,
            components: vec![Component {
                ref_name: "J1".to_string(),
                width: 10.0,
                height: 4.0,
                fixed: false,
                rotation_constraint: RotationConstraint::default_orthogonal(),
            }],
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
            positions: vec![(37.0, 25.0)],
            rotations: vec![0.0],
            diagnostics: PlacerDiagnostics {
                iterations: 0,
                final_wl: 0.0,
                final_overflow: 0.0,
                final_loss: 0.0,
            },
        };
        let cs = ConstraintSet {
            edge_constraints: vec![EdgeConstraint {
                ref_name: "J1".to_string(),
                side: Side::Bottom,
                offset: f64::NAN,
            }],
            module_pairs: vec![],
        };
        apply_constraints(&mut output, &input, &cs);
        assert_eq!(output.positions[0], (37.0, 48.0));
    }

    #[test]
    fn edge_snap_right() {
        let input = make_input(vec![Component {
            ref_name: "J2".into(),
            width: 8.0,
            height: 6.0,
            fixed: false,
            rotation_constraint: RotationConstraint::default_orthogonal(),
        }]);
        let mut output = make_output(vec![(50.0, 50.0)]);

        let cs = ConstraintSet {
            edge_constraints: vec![EdgeConstraint {
                ref_name: "J2".into(),
                side: Side::Right,
                offset: 40.0,
            }],
            module_pairs: vec![],
        };

        apply_constraints(&mut output, &input, &cs);

        assert!((output.positions[0].0 - 116.0).abs() < 1e-9); // 120 - 8/2
        assert!((output.positions[0].1 - 40.0).abs() < 1e-9);
    }

    #[test]
    fn bga_exclusion_zone_generation() {
        let positions = vec![(30.0, 40.0), (80.0, 50.0)];
        let zones = bga_exclusion_zones(&positions, &[0, 1], &[10.0, 15.0]);

        assert_eq!(zones.len(), 2);
        assert!((zones[0].x - 20.0).abs() < 1e-9);
        assert!((zones[0].y - 30.0).abs() < 1e-9);
        assert!((zones[0].w - 20.0).abs() < 1e-9);
        assert!((zones[1].w - 30.0).abs() < 1e-9);
    }

    #[test]
    fn module_pair_pulls_together() {
        let input = make_input(vec![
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
        ]);
        // Place 60mm apart on X
        let mut output = make_output(vec![(30.0, 46.0), (90.0, 46.0)]);

        let cs = ConstraintSet {
            edge_constraints: vec![],
            module_pairs: vec![ModulePairConstraint {
                ref_a: "U1".into(),
                ref_b: "U2".into(),
                max_distance: 20.0,
            }],
        };

        apply_constraints(&mut output, &input, &cs);

        let (ax, ay) = output.positions[0];
        let (bx, by) = output.positions[1];
        let dist = ((bx - ax).powi(2) + (by - ay).powi(2)).sqrt();
        assert!(
            dist <= 20.0 + 1e-6,
            "pair should be within max_distance: dist={dist}"
        );
    }
}
