use crate::density::DensityGrid;
use crate::netlist::PinArrays;
use crate::types::Rect;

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

/// Compute density gradient using tent (triangular) basis functions.
///
/// 1. Reset grid, pre-fill exclusion zones at 100%.
/// 2. For each component, compute tent overlap weights with grid bins.
/// 3. Accumulate density, then compute gradient from excess density.
///
/// Returns (grad_x, grad_y, overflow).
pub fn density_tent_grad(
    positions: &[(f64, f64)],
    widths_um: &[f64],
    heights_um: &[f64],
    grid: &mut DensityGrid,
    exclusion_zones: &[Rect],
) -> (Vec<f64>, Vec<f64>, f64) {
    let n = positions.len();
    let bin_size = grid.bin_size;
    let bin_area = bin_size * bin_size;

    // Step 1: Reset and fill exclusion zones
    grid.reset();
    grid.fill_exclusion_zones(exclusion_zones);

    // Pre-compute tent overlap weights for each component.
    // We store per-component: range of affected bins and 1D weights.
    //
    // The weight factor is area / bin_area (constant w.r.t. position)
    // so the gradient through the tent weights is exact.
    struct CompTent {
        kmin: usize,
        kmax: usize,
        jmin: usize,
        jmax: usize,
        ox: Vec<f64>, // tent weights for x bins [kmin..kmax]
        oy: Vec<f64>, // tent weights for y bins [jmin..jmax]
        weight: f64,  // area / bin_area (position-independent)
        spread_x: f64,
        spread_y: f64,
    }

    let mut tents: Vec<CompTent> = Vec::with_capacity(n);

    // Step 2: Compute tent weights and accumulate density
    for i in 0..n {
        let (cx, cy) = positions[i];
        let w = widths_um[i];
        let h = heights_um[i];
        let area = w * h;

        let spread_x = w.max(bin_size);
        let spread_y = h.max(bin_size);

        // Determine affected bin range
        let kmin = ((cx - spread_x) / bin_size).floor().max(0.0) as usize;
        let kmax = (((cx + spread_x) / bin_size).ceil() as usize).min(grid.bins_x);
        let jmin = ((cy - spread_y) / bin_size).floor().max(0.0) as usize;
        let jmax = (((cy + spread_y) / bin_size).ceil() as usize).min(grid.bins_y);

        // 1D tent weights
        let mut ox = Vec::with_capacity(kmax.saturating_sub(kmin));
        for k in kmin..kmax {
            let bc = grid.bin_center_x(k);
            let val = (1.0 - (cx - bc).abs() / spread_x).max(0.0);
            ox.push(val);
        }

        let mut oy = Vec::with_capacity(jmax.saturating_sub(jmin));
        for j in jmin..jmax {
            let bc = grid.bin_center_y(j);
            let val = (1.0 - (cy - bc).abs() / spread_y).max(0.0);
            oy.push(val);
        }

        // Position-independent weight: ensures gradient is exact
        let weight = area / bin_area;

        // Accumulate density: d[j][k] += weight * oy[j] * ox[k]
        for (jj, j) in (jmin..jmax).enumerate() {
            for (kk, k) in (kmin..kmax).enumerate() {
                grid.grid[j][k] += weight * oy[jj] * ox[kk];
            }
        }

        tents.push(CompTent {
            kmin,
            kmax,
            jmin,
            jmax,
            ox,
            oy,
            weight,
            spread_x,
            spread_y,
        });
    }

    // Step 3: Compute excess density per bin: 2 * max(0, density - target)
    let target = grid.target;
    let mut excess = vec![vec![0.0f64; grid.bins_x]; grid.bins_y];
    for j in 0..grid.bins_y {
        for k in 0..grid.bins_x {
            excess[j][k] = 2.0 * (grid.grid[j][k] - target).max(0.0);
        }
    }

    // Step 4: Compute gradient
    let mut grad_x = vec![0.0f64; n];
    let mut grad_y = vec![0.0f64; n];

    for i in 0..n {
        let tent = &tents[i];
        let (cx, cy) = positions[i];

        for (jj, j) in (tent.jmin..tent.jmax).enumerate() {
            for (kk, k) in (tent.kmin..tent.kmax).enumerate() {
                let e = excess[j][k];
                if e.abs() < 1e-30 {
                    continue;
                }

                let ox_val = tent.ox[kk];
                let oy_val = tent.oy[jj];

                // d(ox)/d(cx) = -sign(cx - bin_center) / spread_x  where tent > 0
                let bc_x = grid.bin_center_x(k);
                let dx = cx - bc_x;
                if ox_val > 0.0 {
                    let dox_dcx = -dx.signum() / tent.spread_x;
                    grad_x[i] += e * tent.weight * oy_val * dox_dcx;
                }

                // d(oy)/d(cy) = -sign(cy - bin_center) / spread_y  where tent > 0
                let bc_y = grid.bin_center_y(j);
                let dy = cy - bc_y;
                if oy_val > 0.0 {
                    let doy_dcy = -dy.signum() / tent.spread_y;
                    grad_y[i] += e * tent.weight * ox_val * doy_dcy;
                }
            }
        }
    }

    let overflow = grid.overflow();
    (grad_x, grad_y, overflow)
}

/// Module pair gradient: align Y-coordinates and separate X by spacing.
///
/// For each pair (a, b, spacing_um):
/// - X: push apart if too close (quadratic penalty on `spacing - |dx|` when |dx| < spacing)
/// - Y: pull together (quadratic penalty on dy)
///
/// Returns (grad_x, grad_y, total_loss).
pub fn module_pair_grad(
    positions: &[(f64, f64)],
    pairs: &[(usize, usize, f64)],
) -> (Vec<f64>, Vec<f64>, f64) {
    let n = positions.len();
    let mut grad_x = vec![0.0f64; n];
    let mut grad_y = vec![0.0f64; n];
    let mut total_loss = 0.0f64;

    for &(a, b, spacing) in pairs {
        let dx = positions[a].0 - positions[b].0;
        let dy = positions[a].1 - positions[b].1;

        // Y alignment: L = dy^2, dL/dya = 2*dy, dL/dyb = -2*dy
        total_loss += dy * dy;
        grad_y[a] += 2.0 * dy;
        grad_y[b] -= 2.0 * dy;

        // X separation: L = max(0, spacing - |dx|)^2
        let abs_dx = dx.abs();
        if abs_dx < spacing {
            let violation = spacing - abs_dx;
            total_loss += violation * violation;
            // d/d(xa) of (spacing - |dx|)^2 = 2*(spacing - |dx|) * (-sign(dx))
            let sign_dx = if dx >= 0.0 { 1.0 } else { -1.0 };
            let scale = -2.0 * violation * sign_dx;
            grad_x[a] += scale;
            grad_x[b] -= scale;
        }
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
                        PinInfo {
                            comp_idx: 0,
                            offset_x: 0.0,
                            offset_y: 0.0,
                        },
                        PinInfo {
                            comp_idx: 1,
                            offset_x: 0.0,
                            offset_y: 0.0,
                        },
                        PinInfo {
                            comp_idx: 2,
                            offset_x: 0.0,
                            offset_y: 0.0,
                        },
                    ],
                },
                NetPins {
                    name: "N2".into(),
                    pins: vec![
                        PinInfo {
                            comp_idx: 1,
                            offset_x: 0.0,
                            offset_y: 0.0,
                        },
                        PinInfo {
                            comp_idx: 3,
                            offset_x: 0.0,
                            offset_y: 0.0,
                        },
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
                i,
                fd_x,
                gx[i],
                (fd_x - gx[i]).abs()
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
                i,
                fd_y,
                gy[i],
                (fd_y - gy[i]).abs()
            );
        }
    }

    #[test]
    fn test_near_constraint_grad_finite_difference() {
        let positions = vec![(0.0, 0.0), (5000.0, 0.0)];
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
                    i,
                    dim,
                    fd,
                    analytic
                );
            }
        }
    }
}
