use crate::cost::{CostFn, GradientVec};
use crate::PlaceState;
use std::f64::consts::PI;

/// Multi-modal soft regularizer with zero-energy minima every 45°.
/// Energy per rotation-free component:
///   E(θ) = 1 − cos(θ − k* · π/4)
/// where k* = round(θ / (π/4)) is the nearest preferred-orientation
/// index. This lets the optimizer settle into 0°, 45°, 90°, 135°, …
/// without the regularizer fighting routability/density gradients.
pub struct RotationCost;

impl RotationCost {
    pub fn new() -> Self {
        Self
    }
}

impl Default for RotationCost {
    fn default() -> Self {
        Self::new()
    }
}

fn nearest_mode_offset(theta: f64) -> f64 {
    let step = PI / 4.0;
    let k = (theta / step).round();
    theta - k * step
}

impl CostFn for RotationCost {
    fn energy(&self, state: &PlaceState) -> f64 {
        state
            .components
            .iter()
            .filter(|c| c.rotation_free)
            .map(|c| {
                let phi = nearest_mode_offset(c.theta);
                1.0 - phi.cos()
            })
            .sum()
    }

    fn gradient(&self, state: &PlaceState) -> GradientVec {
        let mut g = GradientVec::zeros(state.components.len());
        for (i, c) in state.components.iter().enumerate() {
            if c.rotation_free {
                // d/dθ [1 - cos(θ - k*·π/4)] = sin(θ - k*·π/4).
                // k* is locally constant in θ (round() bins of width π/4),
                // so we can treat (θ - k*·π/4) as the only θ-term.
                let phi = nearest_mode_offset(c.theta);
                g.0[i].dtheta = phi.sin();
            }
        }
        g
    }
}
