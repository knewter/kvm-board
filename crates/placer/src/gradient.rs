use crate::netlist::PinArrays;

/// Compute the WL-LSE (log-sum-exp wirelength) gradient.
///
/// Returns (grad_x, grad_y, total_loss) where gradients are per-component
/// and loss is the total weighted approximate HPWL in µm.
///
/// Uses the softmax trick (subtract max before exp) for numerical stability.
/// Single-pin nets are skipped (no gradient contribution).
pub fn wl_lse_grad(
    positions: &[(f64, f64)],
    arrays: &PinArrays,
    gamma: f64,
    net_weights: &[f64],
) -> (Vec<f64>, Vec<f64>, f64) {
    let n_comp = positions.len();
    let mut grad_x = vec![0.0f64; n_comp];
    let mut grad_y = vec![0.0f64; n_comp];
    let mut total_loss = 0.0f64;

    for net_idx in 0..arrays.num_nets {
        let mask = &arrays.pin_mask[net_idx];
        let comp_idx = &arrays.pin_comp_idx[net_idx];
        let off_x = &arrays.pin_offset_x[net_idx];
        let off_y = &arrays.pin_offset_y[net_idx];
        let w = net_weights[net_idx];

        // Count active pins
        let active: usize = mask.iter().filter(|&&m| m).count();
        if active < 2 {
            continue;
        }

        // Compute absolute pin positions
        let mut px = Vec::with_capacity(active);
        let mut py = Vec::with_capacity(active);
        let mut cidx = Vec::with_capacity(active);

        for j in 0..arrays.max_pins {
            if !mask[j] {
                continue;
            }
            let ci = comp_idx[j];
            px.push(positions[ci].0 + off_x[j]);
            py.push(positions[ci].1 + off_y[j]);
            cidx.push(ci);
        }

        // WL-LSE for x dimension
        let (loss_x, grads_x) = lse_1d(&px, gamma);
        // WL-LSE for y dimension
        let (loss_y, grads_y) = lse_1d(&py, gamma);

        total_loss += w * (loss_x + loss_y);

        // Scatter-add gradients back to components
        for (k, &ci) in cidx.iter().enumerate() {
            grad_x[ci] += w * grads_x[k];
            grad_y[ci] += w * grads_y[k];
        }
    }

    (grad_x, grad_y, total_loss)
}

/// 1D log-sum-exp wirelength: (1/γ)(log Σ exp(γ·x_i) + log Σ exp(-γ·x_i))
/// Returns (loss, per-pin gradient).
fn lse_1d(vals: &[f64], gamma: f64) -> (f64, Vec<f64>) {
    let n = vals.len();

    // Forward pass: logsumexp(γ·x)
    let max_pos = vals.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
    let mut exp_pos = vec![0.0; n];
    let mut sum_pos = 0.0;
    for i in 0..n {
        exp_pos[i] = ((vals[i] - max_pos) * gamma).exp();
        sum_pos += exp_pos[i];
    }
    let lse_pos = max_pos + sum_pos.ln() / gamma;

    // Forward pass: logsumexp(-γ·x)
    let min_pos = vals.iter().cloned().fold(f64::INFINITY, f64::min);
    let mut exp_neg = vec![0.0; n];
    let mut sum_neg = 0.0;
    for i in 0..n {
        exp_neg[i] = ((min_pos - vals[i]) * gamma).exp();
        sum_neg += exp_neg[i];
    }
    let lse_neg = -min_pos + sum_neg.ln() / gamma;

    let loss = lse_pos + lse_neg;

    // Gradient: softmax(γ·x_i) - softmax(-γ·x_i)
    let mut grads = vec![0.0; n];
    for i in 0..n {
        let sm_pos = exp_pos[i] / sum_pos;
        let sm_neg = exp_neg[i] / sum_neg;
        grads[i] = sm_pos - sm_neg;
    }

    (loss, grads)
}

/// Near-constraint gradient: penalizes component pairs that exceed a max distance.
///
/// L = Σ max(0, dist(a,b) - max_dist)² for each pair.
/// Returns (grad_x, grad_y, total_loss).
pub fn near_constraint_grad(
    positions: &[(f64, f64)],
    pairs: &[(usize, usize, f64)],
) -> (Vec<f64>, Vec<f64>, f64) {
    let n_comp = positions.len();
    let mut grad_x = vec![0.0f64; n_comp];
    let mut grad_y = vec![0.0f64; n_comp];
    let mut total_loss = 0.0f64;

    for &(a, b, max_dist) in pairs {
        let dx = positions[a].0 - positions[b].0;
        let dy = positions[a].1 - positions[b].1;
        let dist = (dx * dx + dy * dy).sqrt();

        if dist <= max_dist || dist < 1e-12 {
            continue;
        }

        let violation = dist - max_dist;
        total_loss += violation * violation;

        // d/d(pos_a) of (dist - max_dist)^2 = 2 * violation * (d dist / d pos_a)
        // d dist / d xa = dx / dist
        let scale = 2.0 * violation / dist;
        grad_x[a] += scale * dx;
        grad_y[a] += scale * dy;
        grad_x[b] -= scale * dx;
        grad_y[b] -= scale * dy;
    }

    (grad_x, grad_y, total_loss)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::netlist::PinArrays;
    use crate::types::{NetPins, Netlist, PinInfo};

    fn make_test_arrays() -> (PinArrays, Vec<(f64, f64)>) {
        // 4 components, 2 nets
        let netlist = Netlist {
            nets: vec![
                NetPins {
                    name: "N1".into(),
                    pins: vec![
                        PinInfo { comp_idx: 0, offset_x: 0.0, offset_y: 0.0 },
                        PinInfo { comp_idx: 1, offset_x: 0.0, offset_y: 0.0 },
                        PinInfo { comp_idx: 2, offset_x: 0.0, offset_y: 0.0 },
                    ],
                },
                NetPins {
                    name: "N2".into(),
                    pins: vec![
                        PinInfo { comp_idx: 1, offset_x: 0.0, offset_y: 0.0 },
                        PinInfo { comp_idx: 3, offset_x: 0.0, offset_y: 0.0 },
                    ],
                },
            ],
        };

        let arrays = PinArrays::build(&netlist, None);
        // Positions in µm
        let positions = vec![
            (1000.0, 2000.0),
            (5000.0, 3000.0),
            (3000.0, 8000.0),
            (9000.0, 1000.0),
        ];

        (arrays, positions)
    }

    #[test]
    fn test_wl_lse_finite_difference() {
        let (arrays, positions) = make_test_arrays();
        let gamma = 0.001; // smooth regime
        let eps = 1.0; // µm

        let (gx, gy, _loss) = wl_lse_grad(&positions, &arrays, gamma, &arrays.net_weights);

        for i in 0..positions.len() {
            // Finite difference for x
            let mut pos_plus = positions.clone();
            let mut pos_minus = positions.clone();
            pos_plus[i].0 += eps;
            pos_minus[i].0 -= eps;
            let (_, _, loss_plus) = wl_lse_grad(&pos_plus, &arrays, gamma, &arrays.net_weights);
            let (_, _, loss_minus) = wl_lse_grad(&pos_minus, &arrays, gamma, &arrays.net_weights);
            let fd_x = (loss_plus - loss_minus) / (2.0 * eps);

            assert!(
                (fd_x - gx[i]).abs() < 0.01,
                "comp {} grad_x: fd={:.6} analytic={:.6} diff={:.6}",
                i, fd_x, gx[i], (fd_x - gx[i]).abs()
            );

            // Finite difference for y
            let mut pos_plus = positions.clone();
            let mut pos_minus = positions.clone();
            pos_plus[i].1 += eps;
            pos_minus[i].1 -= eps;
            let (_, _, loss_plus) = wl_lse_grad(&pos_plus, &arrays, gamma, &arrays.net_weights);
            let (_, _, loss_minus) = wl_lse_grad(&pos_minus, &arrays, gamma, &arrays.net_weights);
            let fd_y = (loss_plus - loss_minus) / (2.0 * eps);

            assert!(
                (fd_y - gy[i]).abs() < 0.01,
                "comp {} grad_y: fd={:.6} analytic={:.6} diff={:.6}",
                i, fd_y, gy[i], (fd_y - gy[i]).abs()
            );
        }
    }

    #[test]
    fn test_near_constraint_grad_finite_difference() {
        let positions = vec![
            (0.0, 0.0),
            (5000.0, 0.0),
        ];
        let pairs = vec![(0, 1, 3000.0)]; // max_dist = 3000 µm, actual = 5000

        let (gx, gy, _loss) = near_constraint_grad(&positions, &pairs);
        let eps = 1.0;

        for i in 0..positions.len() {
            for dim in 0..2 {
                let mut pos_plus = positions.clone();
                let mut pos_minus = positions.clone();
                if dim == 0 {
                    pos_plus[i].0 += eps;
                    pos_minus[i].0 -= eps;
                } else {
                    pos_plus[i].1 += eps;
                    pos_minus[i].1 -= eps;
                }
                let (_, _, lp) = near_constraint_grad(&pos_plus, &pairs);
                let (_, _, lm) = near_constraint_grad(&pos_minus, &pairs);
                let fd = (lp - lm) / (2.0 * eps);
                let analytic = if dim == 0 { gx[i] } else { gy[i] };

                assert!(
                    (fd - analytic).abs() < 0.01,
                    "comp {} dim {} near_constraint: fd={:.6} analytic={:.6}",
                    i, dim, fd, analytic
                );
            }
        }
    }
}
