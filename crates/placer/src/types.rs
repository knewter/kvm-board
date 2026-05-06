#[derive(Debug, Clone)]
pub struct Component {
    pub ref_name: String,
    pub width: f64,  // mm
    pub height: f64, // mm
    pub fixed: bool,
    /// Rotation constraint for this component. Default: orthogonal
    /// 90° snap. Set explicitly via TOML or via edge-connector
    /// constraint logic in pcb_io.rs.
    pub rotation_constraint: RotationConstraint,
}

#[derive(Debug, Clone)]
pub struct PinInfo {
    pub comp_idx: usize,
    pub offset_x: f64, // mm from comp center
    pub offset_y: f64,
}

#[derive(Debug, Clone)]
pub struct NetPins {
    pub name: String,
    pub pins: Vec<PinInfo>,
}

#[derive(Debug, Clone, Default)]
pub struct Netlist {
    pub nets: Vec<NetPins>,
}

#[derive(Debug, Clone, Copy)]
pub struct Rect {
    pub x: f64,
    pub y: f64,
    pub w: f64,
    pub h: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct PositionAnchor {
    pub comp_idx: usize,
    pub x: f64,
    pub y: f64,
    pub weight: f64,
}

#[derive(Debug, Clone)]
pub struct PlacerInput {
    pub board_width: f64,
    pub board_height: f64,
    pub components: Vec<Component>,
    pub netlist: Netlist,
    pub near_pairs: Vec<(usize, usize, f64)>,
    pub module_pairs: Vec<(usize, usize, f64)>,
    pub exclusion_zones: Vec<Rect>,
    pub bga_indices: Vec<usize>,
    pub bga_radii: Vec<f64>,
    /// Per-component offset from footprint origin to the physical
    /// bounding-box center, in local footprint coordinates. Positions in
    /// this placer are footprint origins because KiCad places footprints
    /// by origin, not by courtyard center.
    pub component_origin_offsets: Vec<(f64, f64)>,
    pub initial_positions: Option<Vec<(f64, f64)>>,
    /// Soft placement anchors in mm. These preserve useful generated
    /// seeds such as edge-packed connector slots without making them
    /// fixed coordinates; HPWL and routing feedback can still move them.
    pub position_anchors: Vec<PositionAnchor>,
    pub net_weights: Option<Vec<f64>>,
    /// Optional per-component rotation in degrees. The placer applies
    /// these when computing pin world positions (via rotation feedback
    /// from a previous round). Components not in the map keep
    /// rotation 0°. Edge connectors with constrained rotations have
    /// their hint set here too — the placer treats it as a fixed
    /// rotation for HPWL purposes.
    pub rotation_hints: std::collections::HashMap<usize, f64>,
    /// Optional routing-failure heatmap from a prior round, in 1mm
    /// bins matching the board dimensions. Each cell is a non-negative
    /// pressure value: high values mean routes failed in that bin in
    /// the previous round. The placer adds this to RUDY congestion in
    /// `place_with_inflation`, causing components in failure hotspots
    /// to be inflated and repelled from the area on the next placement
    /// pass. Shape: `[bins_y][bins_x]` where bins = ceil(dim / 1.0).
    /// `None` (or empty) on the first round and on `pipeline:zero`
    /// where there's no prior round to feed back from.
    pub routing_failure_heatmap: Option<Vec<Vec<f64>>>,
    /// Board-level default rotation constraint, applied to any
    /// component whose `rotation_constraint` was not explicitly set.
    /// `pcb_io.rs::build_placer_input` populates this from
    /// `[board].default_rotation` in the design TOML, falling back to
    /// `RotationConstraint::default_orthogonal()`.
    pub default_rotation_constraint: RotationConstraint,
}

#[derive(Debug, Clone)]
pub struct PlacerDiagnostics {
    pub iterations: usize,
    pub final_wl: f64,
    pub final_overflow: f64,
    pub final_loss: f64,
}

#[derive(Debug, Clone)]
pub struct PlacerOutput {
    pub positions: Vec<(f64, f64)>,
    pub rotations: Vec<f64>,
    pub diagnostics: PlacerDiagnostics,
}

/// Compute a pin's world position taking into account the owning
/// component's rotation hint (if any). Used everywhere we need a
/// consistent pin world coordinate — RUDY, L-shape global router, SA
/// HPWL, and (via PinArrays::build_with_rotations) the analytical
/// placer's gradient. Mirrors the post-placement geometry that the
/// finalize step bakes into the PCB.
pub fn pin_world(input: &PlacerInput, positions: &[(f64, f64)], pin: &PinInfo) -> (f64, f64) {
    let (cx, cy) = positions[pin.comp_idx];
    let rot_deg = input
        .rotation_hints
        .get(&pin.comp_idx)
        .copied()
        .unwrap_or(0.0);
    if rot_deg.abs() < 1e-9 {
        return (cx + pin.offset_x, cy + pin.offset_y);
    }
    let r = rot_deg.to_radians();
    let c = r.cos();
    let s = r.sin();
    let rx = pin.offset_x * c - pin.offset_y * s;
    let ry = pin.offset_x * s + pin.offset_y * c;
    (cx + rx, cy + ry)
}

/// A rotation constraint applied to one or more components.
///
/// All angles are in degrees, in the range [0, 360). The placer's
/// optimizer respects the constraint at every step:
///   - Fixed:    skipped from rotation optimization entirely
///   - Discrete: SA-style try-each at refinement; gradient ignored
///   - SnapStep: continuous gradient if step < 5.0, else SA-refine
///               enumerates the implicit grid
#[derive(Debug, Clone, PartialEq)]
pub enum RotationConstraint {
    Fixed(f64),
    Discrete(Vec<f64>),
    SnapStep(f64),
}

/// Maximum number of candidates returned by `discrete_set` for SA-refine.
/// SnapStep with step < 5.0 (≥ 73 candidates) returns None; gradient handles those.
pub const ROTATION_DISCRETE_SET_THRESHOLD_DEG: f64 = 5.0;
/// Cap on Discrete-set size. TOML with more is rejected at parse time.
pub const ROTATION_DISCRETE_SET_MAX: usize = 36;

impl RotationConstraint {
    /// Default for a generic SMD component on a typical PCB:
    /// orthogonal-only rotation in 90° increments.
    pub fn default_orthogonal() -> Self {
        RotationConstraint::SnapStep(90.0)
    }

    /// Snap an arbitrary angle to the nearest constraint-valid value.
    /// Output is in [0, 360).
    pub fn snap(&self, theta: f64) -> f64 {
        let normed = ((theta.rem_euclid(360.0)) + 360.0).rem_euclid(360.0);
        match self {
            RotationConstraint::Fixed(angle) => angle.rem_euclid(360.0),
            RotationConstraint::Discrete(set) => {
                if set.is_empty() {
                    return 0.0; // Empty discrete = forced 0
                }
                set.iter()
                    .copied()
                    .min_by(|a, b| {
                        let da = circular_distance(normed, *a);
                        let db = circular_distance(normed, *b);
                        da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
                    })
                    .unwrap_or(0.0)
            }
            RotationConstraint::SnapStep(step) => {
                if *step <= 0.0 {
                    return normed; // continuous, no snap
                }
                let n_steps = (normed / step).round();
                (n_steps * step).rem_euclid(360.0)
            }
        }
    }

    /// Return Some discrete rotation candidates for SA-refine, or None
    /// if the constraint is too dense / continuous to enumerate.
    /// SnapStep < 5.0 returns None; gradient handles those.
    pub fn discrete_set(&self) -> Option<Vec<f64>> {
        match self {
            RotationConstraint::Fixed(_) => None,
            RotationConstraint::Discrete(set) => {
                if set.is_empty() {
                    None
                } else {
                    Some(set.clone())
                }
            }
            RotationConstraint::SnapStep(step) => {
                if *step < ROTATION_DISCRETE_SET_THRESHOLD_DEG {
                    return None;
                }
                let mut out = Vec::new();
                let mut a = 0.0_f64;
                while a < 360.0 - 1e-9 {
                    out.push(a);
                    a += step;
                }
                Some(out)
            }
        }
    }

    /// True if rotation is a free parameter under this constraint.
    pub fn is_optimizable(&self) -> bool {
        match self {
            RotationConstraint::Fixed(_) => false,
            RotationConstraint::Discrete(set) => !set.is_empty(),
            RotationConstraint::SnapStep(_) => true,
        }
    }
}

fn circular_distance(a: f64, b: f64) -> f64 {
    let d = (a - b).rem_euclid(360.0);
    d.min(360.0 - d)
}

impl Default for RotationConstraint {
    fn default() -> Self {
        RotationConstraint::default_orthogonal()
    }
}

#[cfg(test)]
mod rotation_constraint_tests {
    use super::*;

    #[test]
    fn rotation_constraint_default_orthogonal_is_snap_90() {
        let c = RotationConstraint::default_orthogonal();
        assert_eq!(c, RotationConstraint::SnapStep(90.0));
    }

    #[test]
    fn rotation_constraint_snap_step_zero_is_identity() {
        let c = RotationConstraint::SnapStep(0.0);
        assert!((c.snap(47.3) - 47.3).abs() < 1e-9);
        assert!((c.snap(0.0) - 0.0).abs() < 1e-9);
    }

    #[test]
    fn rotation_constraint_snap_step_90_to_grid() {
        let c = RotationConstraint::SnapStep(90.0);
        // 47.3 is closer to 90 (42.7 away) than to 0 (47.3 away).
        assert!((c.snap(47.3) - 90.0).abs() < 1e-9);
        assert!((c.snap(120.0) - 90.0).abs() < 1e-9);
        assert!((c.snap(269.0) - 270.0).abs() < 1e-9);
    }

    #[test]
    fn rotation_constraint_snap_step_negative_normalized() {
        let c = RotationConstraint::SnapStep(90.0);
        // -45 normalises to 315; equidistant from 270 and 360→0.
        // f64::round() rounds half away from zero (315/90 = 3.5 → 4),
        // so the result is 360 wrapped to 0.
        assert!((c.snap(-45.0) - 0.0).abs() < 1e-9);
    }

    #[test]
    fn rotation_constraint_snap_to_discrete_set_picks_nearest() {
        let c = RotationConstraint::Discrete(vec![0.0, 90.0, 180.0, 270.0]);
        // 47 is closer to 90 (43 away) than to 0 (47 away).
        assert!((c.snap(47.0) - 90.0).abs() < 1e-9);
        // 46 is closer to 90 (44 away) than to 0 (46 away).
        assert!((c.snap(46.0) - 90.0).abs() < 1e-9);
        // 45 is exactly between 0 and 90; min_by ties to first encountered (0).
        assert!((c.snap(45.0) - 0.0).abs() < 1e-9);
        // 135 is exactly between 90 and 180; iter order picks 90 first.
        assert!((c.snap(135.0) - 90.0).abs() < 1e-9);
    }

    #[test]
    fn rotation_constraint_fixed_is_not_optimizable() {
        assert!(!RotationConstraint::Fixed(0.0).is_optimizable());
        assert!(RotationConstraint::Discrete(vec![0.0, 90.0]).is_optimizable());
        assert!(RotationConstraint::SnapStep(45.0).is_optimizable());
    }

    #[test]
    fn rotation_constraint_discrete_empty_treated_as_fixed_zero() {
        let c = RotationConstraint::Discrete(vec![]);
        assert!((c.snap(45.0) - 0.0).abs() < 1e-9);
        assert!(!c.is_optimizable());
        assert!(c.discrete_set().is_none());
    }

    #[test]
    fn rotation_constraint_discrete_set_for_snap_step_90() {
        let c = RotationConstraint::SnapStep(90.0);
        let set = c.discrete_set().expect("should have discrete set");
        assert_eq!(set.len(), 4);
        assert!((set[0] - 0.0).abs() < 1e-9);
        assert!((set[1] - 90.0).abs() < 1e-9);
        assert!((set[2] - 180.0).abs() < 1e-9);
        assert!((set[3] - 270.0).abs() < 1e-9);
    }

    #[test]
    fn rotation_constraint_discrete_set_for_snap_step_45() {
        let c = RotationConstraint::SnapStep(45.0);
        let set = c.discrete_set().expect("should have discrete set");
        assert_eq!(set.len(), 8);
    }

    #[test]
    fn rotation_constraint_discrete_set_none_for_dense_step() {
        // SnapStep < 5.0 too dense for SA enumeration; gradient handles it.
        assert!(RotationConstraint::SnapStep(0.0).discrete_set().is_none());
        assert!(RotationConstraint::SnapStep(0.5).discrete_set().is_none());
        assert!(RotationConstraint::SnapStep(4.99).discrete_set().is_none());
        // Threshold inclusive — 5.0 returns Some
        assert!(RotationConstraint::SnapStep(5.0).discrete_set().is_some());
    }

    #[test]
    fn rotation_constraint_snap_step_fine_grid() {
        // SnapStep(0.1) snaps to 0.1° increments.
        let c = RotationConstraint::SnapStep(0.1);
        assert!((c.snap(47.34) - 47.3).abs() < 1e-6);
        assert!((c.snap(47.36) - 47.4).abs() < 1e-6);
    }
}
