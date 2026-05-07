use crate::cost::{CostFn, GradientVec};
use crate::PlaceState;

/// Soft regularizer toward θ=0. Energy = (1 - cos θ) per rotation-free component.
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

impl CostFn for RotationCost {
    fn energy(&self, state: &PlaceState) -> f64 {
        state
            .components
            .iter()
            .filter(|c| c.rotation_free)
            .map(|c| 1.0 - c.theta.cos())
            .sum()
    }

    fn gradient(&self, state: &PlaceState) -> GradientVec {
        let mut g = GradientVec::zeros(state.components.len());
        for (i, c) in state.components.iter().enumerate() {
            if c.rotation_free {
                g.0[i].dtheta = c.theta.sin();
            }
        }
        g
    }
}
