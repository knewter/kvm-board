//! Phase 4.10.A — integration test.
//!
//! With RUDY and Density now contributing dtheta gradients, the
//! optimizer should rotate a rotation-free asymmetric component
//! whose HPWL-shortest configuration requires non-zero θ. We run a
//! sum of HPWL + RUDY for 100 iterations and assert |θ| > 0.01 at
//! iteration 50.

use pcb_placer_v2::cost::{hpwl::HpwlCost, rudy::RudyCost, CostFn, GradientVec};
use pcb_placer_v2::{
    ComponentState, NesterovOptimizer, NetId, PadOffset, PinRef, PlaceState, RefDes,
};
use pcb_world::object::PadShape;

struct Sum {
    hpwl: HpwlCost,
    rudy: RudyCost,
}
impl CostFn for Sum {
    fn energy(&self, s: &PlaceState) -> f64 {
        self.hpwl.energy(s) + self.rudy.energy(s)
    }
    fn gradient(&self, s: &PlaceState) -> GradientVec {
        let mut g = self.hpwl.gradient(s);
        g.add_assign_scaled(&self.rudy.gradient(s), 1.0);
        g
    }
}

fn synthetic_world() -> PlaceState {
    let mut s = PlaceState::new();
    // Rotation-free component with two pads at (+5, 0) and (0, +5).
    s.add_component(ComponentState {
        ref_des: RefDes::from_str("U1"),
        footprint_id: "asym".to_string(),
        x: 5.0, y: 5.0, theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: true,
        mass: 1.0,
        pad_offsets: vec![
            PadOffset { name: "1".to_string(), dx: 5.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } },
            PadOffset { name: "2".to_string(), dx: 0.0, dy: 5.0, shape: PadShape::Round { d: 0.25 } },
        ],
        courtyard: vec![(-5.0, -1.0), (5.0, -1.0), (5.0, 1.0), (-5.0, 1.0)],
    });
    // Two fixed anchors that pin pad 1 to (+x) and pad 2 to (+x) — so
    // the shortest HPWL has both pads pulled toward +x, which requires
    // rotating the component by ~−π/4 (so pad 2 swings from +y to +x).
    s.add_component(ComponentState {
        ref_des: RefDes::from_str("A1"),
        footprint_id: "anchor".to_string(),
        x: 11.0, y: 5.0, theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: false,
        mass: 0.5,
        pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
        courtyard: vec![],
    });
    s.add_component(ComponentState {
        ref_des: RefDes::from_str("A2"),
        footprint_id: "anchor".to_string(),
        x: 11.0, y: 5.5, theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: false,
        mass: 0.5,
        pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
        courtyard: vec![],
    });
    s.add_net(
        NetId::from_str("/N1"),
        vec![
            PinRef { component_idx: 0, pad_idx: 0 },
            PinRef { component_idx: 1, pad_idx: 0 },
        ],
    );
    s.add_net(
        NetId::from_str("/N2"),
        vec![
            PinRef { component_idx: 0, pad_idx: 1 },
            PinRef { component_idx: 2, pad_idx: 0 },
        ],
    );
    s
}

#[test]
fn optimizer_rotates_asymmetric_component_when_routability_gradient_lives() {
    let mut state = synthetic_world();
    let cost = Sum {
        hpwl: HpwlCost::new(4.0),
        rudy: RudyCost::new((0.0, 0.0), (16.0, 12.0), 1.0, 0.1),
    };
    // Run 50 iterations.
    NesterovOptimizer::new(0.01, 0.9, 50).run(&mut state, &cost);
    let theta_mid = state.components[0].theta;
    assert!(
        theta_mid.abs() > 0.01,
        "expected non-trivial rotation at iter 50; θ={}",
        theta_mid
    );
}
