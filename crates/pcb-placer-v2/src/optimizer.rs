use serde::{Deserialize, Serialize};

use crate::cost::{CostFn, GradientVec};
use crate::PlaceState;

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct OptimizerReport {
    pub iters: usize,
    pub final_energy: f64,
    pub initial_energy: f64,
}

pub struct NesterovOptimizer {
    pub lr: f64,
    pub momentum: f64,
    pub max_iters: usize,
}

impl NesterovOptimizer {
    pub fn new(lr: f64, momentum: f64, max_iters: usize) -> Self {
        Self { lr, momentum, max_iters }
    }

    pub fn run(&self, state: &mut PlaceState, cost: &dyn CostFn) -> OptimizerReport {
        let initial = cost.energy(state);
        let n = state.components.len();
        // Velocity vector parallel to GradientVec.
        let mut velocity = GradientVec::zeros(n);
        for it in 0..self.max_iters {
            // Nesterov lookahead: evaluate gradient at state + momentum*velocity, then step.
            let mut lookahead = state.clone();
            for i in 0..n {
                lookahead.components[i].x += self.momentum * velocity.0[i].dx;
                lookahead.components[i].y += self.momentum * velocity.0[i].dy;
                if lookahead.components[i].rotation_free {
                    lookahead.components[i].theta += self.momentum * velocity.0[i].dtheta;
                }
            }
            let grad = cost.gradient(&lookahead);
            for i in 0..n {
                velocity.0[i].dx = self.momentum * velocity.0[i].dx - self.lr * grad.0[i].dx;
                velocity.0[i].dy = self.momentum * velocity.0[i].dy - self.lr * grad.0[i].dy;
                if state.components[i].rotation_free {
                    velocity.0[i].dtheta =
                        self.momentum * velocity.0[i].dtheta - self.lr * grad.0[i].dtheta;
                }
            }
            for i in 0..n {
                state.components[i].x += velocity.0[i].dx;
                state.components[i].y += velocity.0[i].dy;
                if state.components[i].rotation_free {
                    state.components[i].theta += velocity.0[i].dtheta;
                }
            }
            let _ = it;
        }
        let final_energy = cost.energy(state);
        OptimizerReport {
            iters: self.max_iters,
            initial_energy: initial,
            final_energy,
        }
    }
}
