use pcb_placer_v2::cost::{rotation::RotationCost, CostFn};
use pcb_placer_v2::{ComponentState, PadOffset, PlaceState, RefDes};
use pcb_world::object::PadShape;

fn comp_with_theta(theta: f64, rotation_free: bool) -> PlaceState {
    let mut s = PlaceState::new();
    s.add_component(ComponentState {
        ref_des: RefDes::from_str("U1"),
        footprint_id: "test:R0402".to_string(),
        x: 0.0, y: 0.0, theta,
        layer: "F.Cu".to_string(),
        rotation_free,
        mass: 1.0,
        pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
        courtyard: vec![],
    });
    s
}

#[test]
fn rotation_cost_zero_at_zero_theta() {
    let cost = RotationCost::new();
    let s = comp_with_theta(0.0, true);
    assert!(cost.energy(&s).abs() < 1e-9);
}

#[test]
fn rotation_cost_grows_with_theta() {
    let cost = RotationCost::new();
    let small = cost.energy(&comp_with_theta(0.1, true));
    let large = cost.energy(&comp_with_theta(0.5, true));
    assert!(large > small);
}

#[test]
fn rotation_gradient_pulls_toward_zero() {
    let cost = RotationCost::new();
    let s = comp_with_theta(0.5, true);
    let g = cost.gradient(&s);
    // Standard convention: gradient is ∂E/∂θ. For E = 1 - cos θ, ∂E/∂θ = sin θ.
    // At θ=0.5, sin(0.5) > 0. Optimizer descends via θ -= lr*g, so positive gradient
    // moves θ toward 0. Correct.
    assert!(g[0].dtheta > 0.0, "expected positive ∂E/∂θ for θ>0, got {}", g[0].dtheta);
}

#[test]
fn rotation_gradient_zero_for_fixed_components() {
    let cost = RotationCost::new();
    let s = comp_with_theta(0.5, false);
    let g = cost.gradient(&s);
    assert!(g[0].dtheta.abs() < 1e-9);
}
