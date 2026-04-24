mod common;
use pcb_router::geometry::{CostModel, Stackup};

#[test]
fn default_costs_satisfy_ordering_invariant() {
    let m = common::synthetic_4layer_cost_model();
    // bend < min via cost
    let min_via = m
        .via_cost
        .iter()
        .flatten()
        .filter(|&&c| c > 0.0 && c.is_finite())
        .cloned()
        .fold(f64::INFINITY, f64::min);
    assert!(
        m.bend_cost_45 < min_via,
        "45-deg bend should be cheaper than cheapest via"
    );
    assert!(
        m.bend_cost_90 < min_via,
        "90-deg bend should be cheaper than cheapest via"
    );
    // bend > 0
    assert!(m.bend_cost_45 > 0.0);
    assert!(m.bend_cost_90 > m.bend_cost_45);
    // Via costs by specific span (through-vs-blind-vs-buried ordering) moved
    // from hardcoded magic numbers to TOML-driven in the stackup refactor.
    // Per-span tuning is tested against TOML inputs, not the default rule.
}

#[test]
fn cost_matrix_is_symmetric() {
    let m = common::synthetic_4layer_cost_model();
    for i in 0..4 {
        for j in 0..4 {
            assert_eq!(
                m.via_cost[i][j], m.via_cost[j][i],
                "cost matrix asymmetric at ({},{})",
                i, j
            );
        }
    }
}

#[test]
fn diagonal_is_zero() {
    let m = common::synthetic_4layer_cost_model();
    for i in 0..4 {
        assert_eq!(m.via_cost[i][i], 0.0);
    }
}

#[test]
fn stackup_has_bga_microvia_at_index_0() {
    let stackup = common::synthetic_4layer_stackup();
    assert!(!stackup.padstacks.is_empty());
    let microvia = &stackup.padstacks[0];
    assert!((microvia.pad_diameter - 0.25).abs() < 1e-9);
    assert!((microvia.drill - 0.15).abs() < 1e-9);
    assert!((microvia.clearance - 0.09).abs() < 1e-9);
    assert_eq!(microvia.from_layer, 0);
    assert_eq!(microvia.to_layer, 1);
}

#[test]
fn bga_microvia_fits_at_0_5mm_pitch() {
    let stackup = common::synthetic_4layer_stackup();
    let microvia = &stackup.padstacks[0];
    let keepout = microvia.pad_diameter / 2.0 + microvia.clearance;
    let neighbor_keepout = 0.15 + microvia.clearance; // 0.30mm pad
    let gap = 0.5 - keepout - neighbor_keepout;
    assert!(
        gap > 0.0,
        "microvia does not fit at 0.5mm BGA pitch: gap={}",
        gap
    );
}
