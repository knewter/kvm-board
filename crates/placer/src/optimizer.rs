use crate::config::PlacerConfig;
use crate::density::DensityGrid;
use crate::gradient::{density_tent_grad, module_pair_grad, near_constraint_grad, wl_lse_grad};
use crate::netlist::PinArrays;
use crate::types::{PlacerDiagnostics, PlacerInput, PlacerOutput};

/// Main Nesterov placement optimizer.
///
/// Port of the Python `fast_placer.py` Nesterov loop. All internal computation
/// is in micrometers (µm); input/output positions are in millimeters.
pub fn place(input: &PlacerInput, config: &PlacerConfig) -> PlacerOutput {
    let n = input.components.len();
    let board_w_um = input.board_width * 1000.0;
    let board_h_um = input.board_height * 1000.0;

    // Convert component dimensions to µm
    let widths_um: Vec<f64> = input.components.iter().map(|c| c.width * 1000.0).collect();
    let heights_um: Vec<f64> = input.components.iter().map(|c| c.height * 1000.0).collect();
    let fixed: Vec<bool> = input.components.iter().map(|c| c.fixed).collect();

    // Build pin arrays from netlist
    let arrays = PinArrays::build(
        &input.netlist,
        input.net_weights.as_deref(),
    );

    // Convert near_pairs distances to µm
    let near_pairs_um: Vec<(usize, usize, f64)> = input
        .near_pairs
        .iter()
        .map(|&(a, b, d)| (a, b, d * 1000.0))
        .collect();

    // Convert module_pairs spacing to µm
    let module_pairs_um: Vec<(usize, usize, f64)> = input
        .module_pairs
        .iter()
        .map(|&(a, b, s)| (a, b, s * 1000.0))
        .collect();

    // Convert exclusion zones to µm
    let exclusions_um: Vec<crate::types::Rect> = input
        .exclusion_zones
        .iter()
        .map(|r| crate::types::Rect {
            x: r.x * 1000.0,
            y: r.y * 1000.0,
            w: r.w * 1000.0,
            h: r.h * 1000.0,
        })
        .collect();

    // Initialize positions (µm)
    let mut pos: Vec<(f64, f64)> = if let Some(ref init) = input.initial_positions {
        init.iter().map(|&(x, y)| (x * 1000.0, y * 1000.0)).collect()
    } else {
        // Uniform grid initialization
        let cols = (n as f64).sqrt().ceil() as usize;
        let rows = (n + cols - 1) / cols;
        let dx = board_w_um / (cols as f64 + 1.0);
        let dy = board_h_um / (rows as f64 + 1.0);
        (0..n)
            .map(|i| {
                let col = i % cols;
                let row = i / cols;
                ((col as f64 + 1.0) * dx, (row as f64 + 1.0) * dy)
            })
            .collect()
    };

    // Save initial fixed positions
    let fixed_positions: Vec<(f64, f64)> = pos.clone();

    // Velocity for Nesterov momentum
    let mut vel_x = vec![0.0f64; n];
    let mut vel_y = vec![0.0f64; n];

    // Preconditioning: pin count per component (at least 1)
    let mut pin_count = vec![1.0f64; n];
    for net in &arrays.pin_comp_idx {
        for (j, &ci) in net.iter().enumerate() {
            if j < arrays.max_pins && arrays.pin_mask[arrays.pin_comp_idx.iter().position(|r| std::ptr::eq(r, net)).unwrap()][j] {
                pin_count[ci] += 1.0;
            }
        }
    }

    // Learning rate
    let base_lr = 50.0 * config.lr_scale; // µm per step
    let beta = config.momentum;

    // Density grid
    let bin_size_um = config.density_bin_size * 1000.0;
    let mut density_grid = DensityGrid::new(board_w_um, board_h_um, bin_size_um, config.target_density);

    // Gamma schedule for WL-LSE
    let mut gamma = 0.01; // Start with smooth approximation
    let mut prev_overflow = f64::MAX;
    let mut w_dn = config.density_weight; // Density weight (ePlace feedback)
    let w_nr = config.near_weight;
    let grad_clip = 5000.0; // µm — max gradient magnitude per component

    let mut final_wl = 0.0f64;
    let mut final_overflow = 0.0f64;
    let mut iterations_run = 0usize;

    for iter in 0..config.max_iterations {
        iterations_run = iter + 1;

        // --- Gamma schedule: double every gamma_step if overflow improving ---
        if iter > 0 && iter % config.gamma_step == 0 && final_overflow < prev_overflow {
            gamma *= 2.0;
            prev_overflow = final_overflow;
        }

        // --- Nesterov lookahead: y = pos + beta * velocity ---
        let lookahead: Vec<(f64, f64)> = (0..n)
            .map(|i| (pos[i].0 + beta * vel_x[i], pos[i].1 + beta * vel_y[i]))
            .collect();

        // --- WL-LSE gradient ---
        let (wl_gx, wl_gy, wl_loss) = wl_lse_grad(&lookahead, &arrays, gamma, &arrays.net_weights);
        final_wl = wl_loss;

        // --- Density gradient ---
        let (dn_gx, dn_gy, overflow) = density_tent_grad(
            &lookahead,
            &widths_um,
            &heights_um,
            &mut density_grid,
            &exclusions_um,
        );
        final_overflow = overflow;

        // --- ePlace density weight feedback ---
        if overflow > 0.2 {
            w_dn *= 1.02;
        } else if overflow < 0.05 {
            w_dn *= 0.98;
        }

        // --- Near-constraint gradient ---
        let (nr_gx, nr_gy, _nr_loss) = near_constraint_grad(&lookahead, &near_pairs_um);

        // --- Module pair gradient ---
        let (mp_gx, mp_gy, _mp_loss) = module_pair_grad(&lookahead, &module_pairs_um);

        // --- Combine gradients ---
        let mut grad_x = vec![0.0f64; n];
        let mut grad_y = vec![0.0f64; n];
        for i in 0..n {
            grad_x[i] = wl_gx[i] + w_dn * dn_gx[i] + w_nr * nr_gx[i] + 10.0 * mp_gx[i];
            grad_y[i] = wl_gy[i] + w_dn * dn_gy[i] + w_nr * nr_gy[i] + 10.0 * mp_gy[i];
        }

        // --- Normalize gradient ---
        let grad_norm: f64 = grad_x
            .iter()
            .zip(grad_y.iter())
            .map(|(&gx, &gy)| gx * gx + gy * gy)
            .sum::<f64>()
            .sqrt();
        if grad_norm > 1e-12 {
            let scale = (n as f64).sqrt() / grad_norm;
            for i in 0..n {
                grad_x[i] *= scale;
                grad_y[i] *= scale;
            }
        }

        // --- Precondition (divide by sqrt of pin count) + clip ---
        for i in 0..n {
            let pc = pin_count[i].sqrt();
            grad_x[i] /= pc;
            grad_y[i] /= pc;

            // Clip
            grad_x[i] = grad_x[i].clamp(-grad_clip, grad_clip);
            grad_y[i] = grad_y[i].clamp(-grad_clip, grad_clip);

            // Zero gradient for fixed components
            if fixed[i] {
                grad_x[i] = 0.0;
                grad_y[i] = 0.0;
            }
        }

        // --- Nesterov velocity update ---
        let lr = base_lr;
        for i in 0..n {
            vel_x[i] = beta * vel_x[i] - lr * grad_x[i];
            vel_y[i] = beta * vel_y[i] - lr * grad_y[i];

            pos[i].0 += vel_x[i];
            pos[i].1 += vel_y[i];
        }

        // --- Clamp to board bounds, zero velocity if clamped ---
        for i in 0..n {
            let half_w = widths_um[i] / 2.0;
            let half_h = heights_um[i] / 2.0;

            let x_min = half_w;
            let x_max = board_w_um - half_w;
            let y_min = half_h;
            let y_max = board_h_um - half_h;

            if pos[i].0 < x_min {
                pos[i].0 = x_min;
                vel_x[i] = 0.0;
            } else if pos[i].0 > x_max {
                pos[i].0 = x_max;
                vel_x[i] = 0.0;
            }

            if pos[i].1 < y_min {
                pos[i].1 = y_min;
                vel_y[i] = 0.0;
            } else if pos[i].1 > y_max {
                pos[i].1 = y_max;
                vel_y[i] = 0.0;
            }
        }

        // --- Restore fixed component positions ---
        for i in 0..n {
            if fixed[i] {
                pos[i] = fixed_positions[i];
                vel_x[i] = 0.0;
                vel_y[i] = 0.0;
            }
        }
    }

    // Convert back to mm
    let positions_mm: Vec<(f64, f64)> = pos
        .iter()
        .map(|&(x, y)| (x / 1000.0, y / 1000.0))
        .collect();

    let rotations = vec![0.0f64; n];

    PlacerOutput {
        positions: positions_mm,
        rotations,
        diagnostics: PlacerDiagnostics {
            iterations: iterations_run,
            final_wl: final_wl / 1000.0, // Convert to mm for reporting
            final_overflow,
            final_loss: final_wl / 1000.0, // Approximate total loss
        },
    }
}
