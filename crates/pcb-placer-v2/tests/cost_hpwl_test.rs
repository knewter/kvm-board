use pcb_placer_v2::cost::{hpwl::HpwlCost, CostFn};
use pcb_placer_v2::{ComponentState, NetId, PadOffset, PinRef, PlaceState, RefDes};
use pcb_world::object::PadShape;

fn two_component_net(x1: f64, x2: f64) -> PlaceState {
    let mut s = PlaceState::new();
    let mk = |refdes: &str, x: f64| ComponentState {
        ref_des: RefDes::from_str(refdes),
        footprint_id: "test:R0402".to_string(),
        x, y: 0.0, theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: false, mass: 1.0,
        pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
        courtyard: vec![],
    };
    s.add_component(mk("R1", x1));
    s.add_component(mk("R2", x2));
    s.add_net(
        NetId::from_str("/N"),
        vec![
            PinRef { component_idx: 0, pad_idx: 0 },
            PinRef { component_idx: 1, pad_idx: 0 },
        ],
    );
    s
}

#[test]
fn hpwl_reports_separation_distance_for_two_pin_net() {
    let s = two_component_net(0.0, 5.0);
    let cost = HpwlCost::new(4.0);
    let energy = cost.energy(&s);
    // For 2 pins at the same y, smoothed HPWL ≈ |x1 − x2| as β grows.
    assert!((energy - 5.0).abs() < 0.5, "got {}", energy);
}

#[test]
fn hpwl_gradient_pulls_components_together() {
    let s = two_component_net(0.0, 5.0);
    let cost = HpwlCost::new(4.0);
    let g = cost.gradient(&s);
    // Standard convention: gradient is ∂HPWL/∂x. For left component (x=0), increasing x
    // decreases HPWL → ∂HPWL/∂x < 0. Optimizer descends via x -= lr * grad, which moves
    // the left component +x (toward the right one). Correct convergence.
    assert!(g[0].dx < 0.0, "left component gradient should be negative, got {}", g[0].dx);
    assert!(g[1].dx > 0.0, "right component gradient should be positive, got {}", g[1].dx);
    // No y-gradient when pins are at same y.
    assert!(g[0].dy.abs() < 1e-3);
}

#[test]
fn hpwl_gradient_zero_when_pins_coincide() {
    let s = two_component_net(2.0, 2.0);
    let cost = HpwlCost::new(4.0);
    let g = cost.gradient(&s);
    assert!(g[0].dx.abs() < 1e-3);
    assert!(g[1].dx.abs() < 1e-3);
}
