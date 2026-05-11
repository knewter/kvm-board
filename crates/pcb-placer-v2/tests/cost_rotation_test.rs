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
    // Phase 4.10.A: RotationCost is now multi-modal with minima at every
    // π/4. For θ in (0, π/8) the nearest mode is still 0, so the gradient
    // points back to 0 (positive sin(θ)). θ=0.3 (≈17.2°) is below the
    // π/8 (≈22.5°) midpoint, so this test still validates "near θ=0,
    // pull toward 0".
    let cost = RotationCost::new();
    let s = comp_with_theta(0.3, true);
    let g = cost.gradient(&s);
    assert!(g[0].dtheta > 0.0, "expected positive ∂E/∂θ near θ=0, got {}", g[0].dtheta);
}

#[test]
fn rotation_gradient_zero_for_fixed_components() {
    let cost = RotationCost::new();
    let s = comp_with_theta(0.5, false);
    let g = cost.gradient(&s);
    assert!(g[0].dtheta.abs() < 1e-9);
}

use std::f64::consts::PI;

#[test]
fn rotation_cost_zero_at_45_degrees() {
    // Multi-modal: minima at every 45°. cos(0)=1, cos(π/4 - π/4)=1, so
    // 1 - min_k cos(θ - kπ/4) = 0 at θ = π/4.
    let cost = RotationCost::new();
    let e = cost.energy(&comp_with_theta(PI / 4.0, true));
    assert!(e.abs() < 1e-9, "expected ~0 at θ=π/4, got {}", e);
}

#[test]
fn rotation_cost_zero_at_90_degrees() {
    let cost = RotationCost::new();
    let e = cost.energy(&comp_with_theta(PI / 2.0, true));
    assert!(e.abs() < 1e-9, "expected ~0 at θ=π/2, got {}", e);
}

#[test]
fn rotation_cost_nonzero_between_modes() {
    // θ = π/8 (22.5°) is exactly between 0 and π/4 — max energy in that arc.
    let cost = RotationCost::new();
    let e = cost.energy(&comp_with_theta(PI / 8.0, true));
    assert!(e > 0.05, "expected positive energy mid-arc, got {}", e);
}

#[test]
fn rotation_gradient_pulls_toward_nearest_mode_from_above_pi_over_8() {
    // θ = 0.5 rad ≈ 28.6° is past the π/8 midpoint, so the nearest mode
    // is π/4. Gradient should be negative (pull θ down toward π/4).
    let cost = RotationCost::new();
    let g = cost.gradient(&comp_with_theta(0.5, true));
    assert!(g[0].dtheta < 0.0, "expected ∂E/∂θ < 0 at θ=0.5 (closer to π/4 mode), got {}", g[0].dtheta);
}
