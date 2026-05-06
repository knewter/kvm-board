use pcb_placer::legalize::legalize;
use pcb_placer::types::*;

fn make_input(components: Vec<Component>, board_w: f64, board_h: f64) -> PlacerInput {
    PlacerInput {
        board_width: board_w,
        board_height: board_h,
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
fn legalize_uses_footprint_origin_offsets_for_aabbs() {
    let mut input = make_input(
        vec![
            Component {
                ref_name: "J1".into(),
                width: 10.0,
                height: 30.0,
                fixed: true,
                rotation_constraint: RotationConstraint::default_orthogonal(),
            },
            Component {
                ref_name: "MH1".into(),
                width: 6.0,
                height: 6.0,
                fixed: true,
                rotation_constraint: RotationConstraint::default_orthogonal(),
            },
        ],
        120.0,
        92.0,
    );
    input.component_origin_offsets = vec![(0.0, 15.0), (0.0, 0.0)];
    let mut output = make_output(vec![(95.0, 15.0), (96.0, 6.0)]);

    let result = legalize(&mut output, &input, 10);

    assert!(
        result.ok,
        "origin-offset geometry should not report a false overlap: {:?}",
        result.issues
    );
    assert_eq!(output.positions, vec![(95.0, 15.0), (96.0, 6.0)]);
}

/// Two 10mm components overlapping at the same position get pushed apart.
#[test]
fn legalize_resolves_overlapping_pair() {
    let input = make_input(
        vec![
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
        120.0,
        92.0,
    );
    // Both at (50, 50) — fully overlapping
    let mut output = make_output(vec![(50.0, 50.0), (52.0, 50.0)]);

    let result = legalize(&mut output, &input, 200);

    assert!(result.ok, "legalization should resolve overlap");
    assert!(
        result.iterations > 0,
        "should have taken at least 1 iteration"
    );
    assert!(result.total_displacement > 0.0);

    // After legalization, AABBs must not overlap
    let (ax, ay) = output.positions[0];
    let (bx, by) = output.positions[1];
    let x_sep = (bx - ax).abs();
    let y_sep = (by - ay).abs();
    // At least one axis must have separation >= sum of half-widths
    let no_overlap = x_sep >= 10.0 || y_sep >= 10.0;
    assert!(
        no_overlap,
        "components should not overlap: positions {:?} {:?}, x_sep={x_sep}, y_sep={y_sep}",
        output.positions[0], output.positions[1]
    );
}

/// Fixed component J1 stays put; unfixed U1 moves away.
#[test]
fn legalize_respects_fixed() {
    let input = make_input(
        vec![
            Component {
                ref_name: "J1".into(),
                width: 10.0,
                height: 10.0,
                fixed: true,
                rotation_constraint: RotationConstraint::default_orthogonal(),
            },
            Component {
                ref_name: "U1".into(),
                width: 10.0,
                height: 10.0,
                fixed: false,
                rotation_constraint: RotationConstraint::default_orthogonal(),
            },
        ],
        120.0,
        92.0,
    );
    let j1_pos = (30.0, 46.0);
    let mut output = make_output(vec![j1_pos, (32.0, 46.0)]);

    let result = legalize(&mut output, &input, 200);

    assert!(result.ok, "legalization should succeed");
    // J1 must not have moved
    assert!(
        (output.positions[0].0 - j1_pos.0).abs() < 1e-9
            && (output.positions[0].1 - j1_pos.1).abs() < 1e-9,
        "fixed component J1 should not move: was {:?}, now {:?}",
        j1_pos,
        output.positions[0]
    );
    // U1 must have moved
    assert!(
        (output.positions[1].0 - 32.0).abs() > 0.1 || (output.positions[1].1 - 46.0).abs() > 0.1,
        "unfixed U1 should have moved: {:?}",
        output.positions[1]
    );
}
