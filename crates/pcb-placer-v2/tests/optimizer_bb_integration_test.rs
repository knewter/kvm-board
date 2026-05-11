//! Phase 4.10.B — integration test.
//!
//! On a synthetic 4-net world (mirrors the spec's success metric),
//! BB-Nesterov should reach >=95% of fixed-LR's energy improvement
//! using <=50% of the iterations.

use pcb_placer_v2::cost::density::DensityCost;
use pcb_placer_v2::cost::hpwl::HpwlCost;
use pcb_placer_v2::cost::{CostFn, GradientVec};
use pcb_placer_v2::{
    ComponentState, NesterovOptimizer, NetId, PadOffset, PinRef, PlaceState, RefDes,
};
use pcb_world::object::PadShape;

struct Sum {
    hpwl: HpwlCost,
    density: DensityCost,
}
impl CostFn for Sum {
    fn energy(&self, s: &PlaceState) -> f64 {
        self.hpwl.energy(s) + self.density.energy(s)
    }
    fn gradient(&self, s: &PlaceState) -> GradientVec {
        let mut g = self.hpwl.gradient(s);
        g.add_assign_scaled(&self.density.gradient(s), 1.0);
        g
    }
}

fn four_net_world() -> PlaceState {
    let mut s = PlaceState::new();
    // 8 components in a rough cluster, 4 nets — same shape as the spec's
    // synthetic 4-net diff-pair fixture but with the diff-pair-specific
    // pad geometry abstracted out (this test is about optimizer dynamics).
    let mk = |refdes: &str, x: f64, y: f64| ComponentState {
        ref_des: RefDes::from_str(refdes),
        footprint_id: "test:R0402".to_string(),
        x,
        y,
        theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: false,
        mass: 1.0,
        pad_offsets: vec![
            PadOffset {
                name: "1".to_string(),
                dx: -0.25,
                dy: 0.0,
                shape: PadShape::Round { d: 0.25 },
            },
            PadOffset {
                name: "2".to_string(),
                dx: 0.25,
                dy: 0.0,
                shape: PadShape::Round { d: 0.25 },
            },
        ],
        courtyard: vec![(-0.5, -0.3), (0.5, -0.3), (0.5, 0.3), (-0.5, 0.3)],
    };
    for (refdes, x, y) in [
        ("U1", 1.0, 1.0),
        ("U2", 9.0, 1.0),
        ("U3", 1.0, 9.0),
        ("U4", 9.0, 9.0),
        ("U5", 4.0, 5.0),
        ("U6", 6.0, 5.0),
        ("U7", 5.0, 4.0),
        ("U8", 5.0, 6.0),
    ]
    .iter()
    {
        s.add_component(mk(refdes, *x, *y));
    }
    // 4 nets — each connects pad 1 of one component with pad 2 of another.
    let pin = |c: usize, p: usize| PinRef {
        component_idx: c,
        pad_idx: p,
    };
    s.add_net(NetId::from_str("/N1"), vec![pin(0, 1), pin(4, 0)]);
    s.add_net(NetId::from_str("/N2"), vec![pin(1, 0), pin(5, 1)]);
    s.add_net(NetId::from_str("/N3"), vec![pin(2, 1), pin(6, 0)]);
    s.add_net(NetId::from_str("/N4"), vec![pin(3, 0), pin(7, 1)]);
    s
}

fn build_cost() -> Sum {
    Sum {
        hpwl: HpwlCost::new(4.0),
        density: DensityCost::new((0.0, 0.0), (10.0, 10.0), 1.0, 0.1),
    }
}

#[test]
fn bb_nesterov_converges_faster_than_fixed_lr() {
    let cost = build_cost();
    let mut s_fixed = four_net_world();
    let mut s_bb = four_net_world();

    let r_fixed = NesterovOptimizer::new(0.01, 0.9, 400).run(&mut s_fixed, &cost);
    let r_bb = NesterovOptimizer::adaptive_bb(0.01, 0.9, 200).run(&mut s_bb, &cost);

    eprintln!("fixed: {:?}", r_fixed);
    eprintln!("bb:    {:?}", r_bb);

    // BB reaches >=95% of fixed-LR's energy improvement in <=50% iters.
    let fixed_improvement = r_fixed.initial_energy - r_fixed.final_energy;
    let bb_improvement = r_bb.initial_energy - r_bb.final_energy;
    assert!(
        fixed_improvement > 0.0,
        "fixed-LR didn't improve; test setup is broken: fixed={:?}",
        r_fixed
    );
    assert!(
        bb_improvement >= 0.95 * fixed_improvement,
        "BB should match fixed-LR within 5%: bb_improvement={} fixed_improvement={}",
        bb_improvement,
        fixed_improvement
    );
    assert!(
        r_bb.iters * 2 <= r_fixed.iters,
        "BB should halve iter count: bb={} fixed={}",
        r_bb.iters,
        r_fixed.iters
    );
}
