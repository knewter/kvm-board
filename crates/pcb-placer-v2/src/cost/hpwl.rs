use crate::cost::{ComponentGrad, CostFn, GradientVec};
use crate::PlaceState;

pub struct HpwlCost {
    pub beta: f64,
}

impl HpwlCost {
    pub fn new(beta: f64) -> Self {
        Self { beta }
    }
}

impl CostFn for HpwlCost {
    fn energy(&self, state: &PlaceState) -> f64 {
        let mut total = 0.0;
        for (_net, pins) in &state.nets {
            if pins.len() < 2 {
                continue;
            }
            let xs: Vec<f64> = pins.iter().map(|p| state.pin_world_position(p).0).collect();
            let ys: Vec<f64> = pins.iter().map(|p| state.pin_world_position(p).1).collect();
            total += smooth_max(&xs, self.beta) - smooth_min(&xs, self.beta);
            total += smooth_max(&ys, self.beta) - smooth_min(&ys, self.beta);
        }
        total
    }

    fn gradient(&self, state: &PlaceState) -> GradientVec {
        let mut g = GradientVec::zeros(state.components.len());
        for (_net, pins) in &state.nets {
            if pins.len() < 2 {
                continue;
            }
            let positions: Vec<(f64, f64)> =
                pins.iter().map(|p| state.pin_world_position(p)).collect();

            // Soft-max/min weights: ∂softmax(x)/∂x_i = exp(β·x_i) / Σ exp(β·x_j)
            let xs: Vec<f64> = positions.iter().map(|p| p.0).collect();
            let ys: Vec<f64> = positions.iter().map(|p| p.1).collect();
            let wmax_x = soft_weights(&xs, self.beta);
            let wmin_x = soft_weights(&xs.iter().map(|x| -x).collect::<Vec<_>>(), self.beta);
            let wmax_y = soft_weights(&ys, self.beta);
            let wmin_y = soft_weights(&ys.iter().map(|y| -y).collect::<Vec<_>>(), self.beta);

            for (i, pin) in pins.iter().enumerate() {
                // Standard gradient convention: return ∂HPWL/∂x directly.
                // HPWL = max(x) - min(x). For left component: ∂HPWL/∂x = -1 (negative).
                // Optimizer does x -= lr * grad, so negative gradient moves left component right.
                // ∂softmax(x)/∂x_i - ∂softmin(x)/∂x_i = softmax(x) - softmax(-x)
                let dwx = wmax_x[i] - wmin_x[i];
                let dwy = wmax_y[i] - wmin_y[i];

                // Pin world position is (cx + R(θ)·pad_off).x. Chain rule:
                //   ∂(pin.x)/∂cx = 1
                //   ∂(pin.x)/∂cy = 0
                //   ∂(pin.x)/∂θ  = (-sin θ · pad.dx − cos θ · pad.dy) — derivative of rotation matrix
                let comp = &state.components[pin.component_idx];
                let off = &comp.pad_offsets[pin.pad_idx];
                let (s, c) = comp.theta.sin_cos();
                let dpinx_dtheta = -s * off.dx - c * off.dy;
                let dpiny_dtheta = c * off.dx - s * off.dy;

                let cg: &mut ComponentGrad = &mut g.0[pin.component_idx];
                cg.dx += dwx;
                cg.dy += dwy;
                cg.dtheta += dwx * dpinx_dtheta + dwy * dpiny_dtheta;
            }
        }
        g
    }
}

fn smooth_max(values: &[f64], beta: f64) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    let m = values.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
    let s: f64 = values.iter().map(|v| ((v - m) * beta).exp()).sum();
    m + s.ln() / beta
}

fn smooth_min(values: &[f64], beta: f64) -> f64 {
    let neg: Vec<f64> = values.iter().map(|v| -v).collect();
    -smooth_max(&neg, beta)
}

fn soft_weights(values: &[f64], beta: f64) -> Vec<f64> {
    let m = values.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
    let exps: Vec<f64> = values.iter().map(|v| ((v - m) * beta).exp()).collect();
    let z: f64 = exps.iter().sum();
    exps.into_iter().map(|e| e / z).collect()
}
