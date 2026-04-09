use pcb_router::geometry::CostModel;

#[test]
fn default_costs_satisfy_ordering_invariant() {
    let m = CostModel::default_4layer();
    // bend < min via cost
    let min_via = m.via_cost.iter().flatten()
        .filter(|&&c| c > 0.0 && c.is_finite())
        .cloned()
        .fold(f64::INFINITY, f64::min);
    assert!(m.bend_cost_45 < min_via, "45-deg bend should be cheaper than cheapest via");
    assert!(m.bend_cost_90 < min_via, "90-deg bend should be cheaper than cheapest via");
    // bend > 0
    assert!(m.bend_cost_45 > 0.0);
    assert!(m.bend_cost_90 > m.bend_cost_45);
    // through > blind adjacent (incentivize fanout vias)
    let blind_f_in1 = m.via_cost[0][1];
    let through_f_b = m.via_cost[0][3];
    assert!(blind_f_in1 < through_f_b);
    // buried most expensive
    let buried = m.via_cost[1][2];
    assert!(buried > through_f_b);
}

#[test]
fn cost_matrix_is_symmetric() {
    let m = CostModel::default_4layer();
    for i in 0..4 {
        for j in 0..4 {
            assert_eq!(m.via_cost[i][j], m.via_cost[j][i],
                "cost matrix asymmetric at ({},{})", i, j);
        }
    }
}

#[test]
fn diagonal_is_zero() {
    let m = CostModel::default_4layer();
    for i in 0..4 {
        assert_eq!(m.via_cost[i][i], 0.0);
    }
}
