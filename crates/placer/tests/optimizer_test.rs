use pcb_placer::config::PlacerConfig;
use pcb_placer::optimizer::place;
use pcb_placer::types::{Component, NetPins, Netlist, PinInfo, PlacerInput, RotationConstraint};

fn make_4_component_input() -> PlacerInput {
    // 4 components on a 40mm x 30mm board, 2 nets connecting them
    let components = vec![
        Component {
            ref_name: "U1".into(),
            width: 5.0,
            height: 5.0,
            fixed: false,
            rotation_constraint: RotationConstraint::default_orthogonal(),
        },
        Component {
            ref_name: "U2".into(),
            width: 4.0,
            height: 3.0,
            fixed: false,
            rotation_constraint: RotationConstraint::default_orthogonal(),
        },
        Component {
            ref_name: "C1".into(),
            width: 2.0,
            height: 1.0,
            fixed: false,
            rotation_constraint: RotationConstraint::default_orthogonal(),
        },
        Component {
            ref_name: "R1".into(),
            width: 2.0,
            height: 1.0,
            fixed: false,
            rotation_constraint: RotationConstraint::default_orthogonal(),
        },
    ];

    let netlist = Netlist {
        nets: vec![
            NetPins {
                name: "CLK".into(),
                pins: vec![
                    PinInfo {
                        comp_idx: 0,
                        offset_x: 2.0,
                        offset_y: 0.0,
                    },
                    PinInfo {
                        comp_idx: 1,
                        offset_x: -1.5,
                        offset_y: 0.0,
                    },
                    PinInfo {
                        comp_idx: 2,
                        offset_x: 0.0,
                        offset_y: 0.0,
                    },
                ],
            },
            NetPins {
                name: "DATA".into(),
                pins: vec![
                    PinInfo {
                        comp_idx: 1,
                        offset_x: 1.5,
                        offset_y: 0.0,
                    },
                    PinInfo {
                        comp_idx: 3,
                        offset_x: 0.0,
                        offset_y: 0.0,
                    },
                ],
            },
        ],
    };

    PlacerInput {
        board_width: 40.0,
        board_height: 30.0,
        components,
        netlist,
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

#[test]
fn optimizer_converges_on_4_component_board() {
    let input = make_4_component_input();
    let config = PlacerConfig {
        max_iterations: 500,
        ..PlacerConfig::default()
    };

    let output = place(&input, &config);

    // All positions must be within board bounds
    for (i, &(x, y)) in output.positions.iter().enumerate() {
        let half_w = input.components[i].width / 2.0;
        let half_h = input.components[i].height / 2.0;
        assert!(
            x >= half_w && x <= input.board_width - half_w,
            "comp {} x={:.2} out of bounds [{:.2}, {:.2}]",
            i,
            x,
            half_w,
            input.board_width - half_w
        );
        assert!(
            y >= half_h && y <= input.board_height - half_h,
            "comp {} y={:.2} out of bounds [{:.2}, {:.2}]",
            i,
            y,
            half_h,
            input.board_height - half_h
        );
    }

    // Components connected by nets should be closer than the board diagonal
    let diag = (input.board_width.powi(2) + input.board_height.powi(2)).sqrt();

    // Net CLK connects 0, 1, 2 — check that they cluster
    let (x0, y0) = output.positions[0];
    let (x1, y1) = output.positions[1];
    let (x2, y2) = output.positions[2];
    let dist_01 = ((x0 - x1).powi(2) + (y0 - y1).powi(2)).sqrt();
    let dist_02 = ((x0 - x2).powi(2) + (y0 - y2).powi(2)).sqrt();

    assert!(
        dist_01 < diag * 0.8,
        "CLK net components 0,1 too far: {:.2} vs diag {:.2}",
        dist_01,
        diag
    );
    assert!(
        dist_02 < diag * 0.8,
        "CLK net components 0,2 too far: {:.2} vs diag {:.2}",
        dist_02,
        diag
    );

    // Net DATA connects 1, 3
    let (x3, y3) = output.positions[3];
    let dist_13 = ((x1 - x3).powi(2) + (y1 - y3).powi(2)).sqrt();
    assert!(
        dist_13 < diag * 0.8,
        "DATA net components 1,3 too far: {:.2} vs diag {:.2}",
        dist_13,
        diag
    );

    // Verify diagnostics are populated
    assert_eq!(output.diagnostics.iterations, 500);
    assert!(output.diagnostics.final_wl >= 0.0);

    eprintln!(
        "Converged: iterations={}, final_wl={:.2}mm, final_overflow={:.4}",
        output.diagnostics.iterations,
        output.diagnostics.final_wl,
        output.diagnostics.final_overflow
    );
}

#[test]
fn optimizer_respects_fixed_components() {
    let mut input = make_4_component_input();

    // Fix J1 (component 0) at a specific position
    input.components[0].ref_name = "J1".into();
    input.components[0].fixed = true;

    let fixed_x = 10.0;
    let fixed_y = 15.0;
    input.initial_positions = Some(vec![
        (fixed_x, fixed_y),
        (30.0, 20.0),
        (20.0, 10.0),
        (25.0, 25.0),
    ]);

    let config = PlacerConfig {
        max_iterations: 500,
        ..PlacerConfig::default()
    };

    let output = place(&input, &config);

    // Fixed component must stay exactly at initial position
    let (x0, y0) = output.positions[0];
    assert!(
        (x0 - fixed_x).abs() < 1e-6,
        "Fixed J1 x moved: {:.6} vs {:.6}",
        x0,
        fixed_x
    );
    assert!(
        (y0 - fixed_y).abs() < 1e-6,
        "Fixed J1 y moved: {:.6} vs {:.6}",
        y0,
        fixed_y
    );

    // Unfixed U2 (comp 1) should have moved from its initial position
    // (it's connected to J1 via CLK net, so it should move toward it)
    let (x1, y1) = output.positions[1];
    let init_x1 = 30.0;
    let init_y1 = 20.0;
    let moved = ((x1 - init_x1).powi(2) + (y1 - init_y1).powi(2)).sqrt();
    assert!(
        moved > 0.1,
        "Unfixed U2 should have moved but only moved {:.4}mm",
        moved
    );

    eprintln!(
        "Fixed test: J1 at ({:.2},{:.2}), U2 moved {:.2}mm from initial",
        x0, y0, moved
    );
}

#[test]
fn optimizer_handles_near_constraints() {
    let mut input = make_4_component_input();
    // Force C1 (comp 2) to be within 8mm of U1 (comp 0)
    input.near_pairs = vec![(0, 2, 8.0)];

    let config = PlacerConfig {
        max_iterations: 500,
        near_weight: 5.0,
        ..PlacerConfig::default()
    };

    let output = place(&input, &config);

    let (x0, y0) = output.positions[0];
    let (x2, y2) = output.positions[2];
    let dist = ((x0 - x2).powi(2) + (y0 - y2).powi(2)).sqrt();

    // Should be reasonably close (the constraint + WL should pull them together)
    assert!(
        dist < 20.0,
        "Near-constrained components 0,2 too far apart: {:.2}mm",
        dist
    );
}

fn movable_bbox_span(input: &PlacerInput, positions: &[(f64, f64)]) -> (f64, f64) {
    let mut left = f64::INFINITY;
    let mut right = f64::NEG_INFINITY;
    let mut top = f64::INFINITY;
    let mut bottom = f64::NEG_INFINITY;
    for (i, comp) in input.components.iter().enumerate() {
        if comp.fixed {
            continue;
        }
        let (x, y) = positions[i];
        left = left.min(x - comp.width / 2.0);
        right = right.max(x + comp.width / 2.0);
        top = top.min(y - comp.height / 2.0);
        bottom = bottom.max(y + comp.height / 2.0);
    }
    (right - left, bottom - top)
}

#[test]
fn board_area_pressure_compacts_movable_outline() {
    let mut input = make_4_component_input();
    input.netlist = Netlist::default();
    input.initial_positions = Some(vec![(6.0, 6.0), (54.0, 6.0), (6.0, 54.0), (54.0, 54.0)]);
    input.board_width = 60.0;
    input.board_height = 60.0;

    let initial_positions = input.initial_positions.clone().unwrap();
    let (initial_w, initial_h) = movable_bbox_span(&input, &initial_positions);

    let config = PlacerConfig {
        max_iterations: 300,
        density_weight: 0.0,
        near_weight: 0.0,
        board_area_pressure: 2.0,
        ..PlacerConfig::default()
    };
    let output = place(&input, &config);
    let (final_w, final_h) = movable_bbox_span(&input, &output.positions);

    assert!(
        final_w < initial_w * 0.75,
        "area pressure should reduce width: {:.2} -> {:.2}",
        initial_w,
        final_w
    );
    assert!(
        final_h < initial_h * 0.75,
        "area pressure should reduce height: {:.2} -> {:.2}",
        initial_h,
        final_h
    );
}
