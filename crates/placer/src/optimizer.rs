use crate::config::PlacerConfig;
use crate::density::DensityGrid;
use crate::gradient::{density_tent_grad, module_pair_grad, near_constraint_grad, wl_lse_grad};
use crate::netlist::PinArrays;
use crate::types::{PlacerDiagnostics, PlacerInput, PlacerOutput, PositionAnchor};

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

    // Build pin arrays from netlist, applying any rotation hints so
    // pin world positions in the HPWL gradient match what'll exist on
    // the post-placement PCB after the hint rotations are baked in.
    let arrays = PinArrays::build_with_rotations(
        &input.netlist,
        input.net_weights.as_deref(),
        Some(&input.rotation_hints),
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
    let position_anchors_um: Vec<PositionAnchor> = input
        .position_anchors
        .iter()
        .map(|anchor| PositionAnchor {
            comp_idx: anchor.comp_idx,
            x: anchor.x * 1000.0,
            y: anchor.y * 1000.0,
            weight: anchor.weight,
        })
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
        init.iter()
            .map(|&(x, y)| (x * 1000.0, y * 1000.0))
            .collect()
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
            if j < arrays.max_pins
                && arrays.pin_mask[arrays
                    .pin_comp_idx
                    .iter()
                    .position(|r| std::ptr::eq(r, net))
                    .unwrap()][j]
            {
                pin_count[ci] += 1.0;
            }
        }
    }

    // Learning rate
    let base_lr = 50.0 * config.lr_scale; // µm per step
    let beta = config.momentum;

    // Density grid
    let bin_size_um = config.density_bin_size * 1000.0;
    let mut density_grid =
        DensityGrid::new(board_w_um, board_h_um, bin_size_um, config.target_density);

    // Gamma schedule for WL-LSE
    let mut gamma = 0.01; // Start with smooth approximation
    let mut prev_overflow = f64::MAX;
    let mut w_dn = config.density_weight; // Density weight (ePlace feedback)
    let w_nr = config.near_weight;
    let grad_clip = 5000.0; // µm — max gradient magnitude per component

    let mut final_wl = 0.0f64;
    let mut final_overflow = 0.0f64;
    let mut final_area_loss = 0.0f64;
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

        // --- Board area pressure gradient ---
        let (area_gx, area_gy, area_loss) = board_area_pressure_grad(
            &lookahead,
            &widths_um,
            &heights_um,
            &fixed,
            config.board_area_pressure,
        );
        final_area_loss = area_loss;

        // --- Soft position anchors ---
        let (anchor_gx, anchor_gy, _anchor_loss) =
            position_anchor_grad(&lookahead, &position_anchors_um);

        // --- Combine gradients ---
        let mut grad_x = vec![0.0f64; n];
        let mut grad_y = vec![0.0f64; n];
        for i in 0..n {
            grad_x[i] = wl_gx[i]
                + w_dn * dn_gx[i]
                + w_nr * nr_gx[i]
                + 10.0 * mp_gx[i]
                + area_gx[i]
                + anchor_gx[i];
            grad_y[i] = wl_gy[i]
                + w_dn * dn_gy[i]
                + w_nr * nr_gy[i]
                + 10.0 * mp_gy[i]
                + area_gy[i]
                + anchor_gy[i];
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
    let positions_mm: Vec<(f64, f64)> =
        pos.iter().map(|&(x, y)| (x / 1000.0, y / 1000.0)).collect();

    let rotations = vec![0.0f64; n];

    PlacerOutput {
        positions: positions_mm,
        rotations,
        diagnostics: PlacerDiagnostics {
            iterations: iterations_run,
            final_wl: final_wl / 1000.0, // Convert to mm for reporting
            final_overflow,
            final_loss: (final_wl + final_area_loss) / 1000.0, // Approximate total loss
        },
    }
}

fn position_anchor_grad(
    pos: &[(f64, f64)],
    anchors: &[PositionAnchor],
) -> (Vec<f64>, Vec<f64>, f64) {
    let n = pos.len();
    let mut grad_x = vec![0.0f64; n];
    let mut grad_y = vec![0.0f64; n];
    let mut loss = 0.0f64;
    for anchor in anchors {
        if anchor.comp_idx >= n || anchor.weight <= 0.0 {
            continue;
        }
        let (x, y) = pos[anchor.comp_idx];
        let dx = x - anchor.x;
        let dy = y - anchor.y;
        loss += anchor.weight * (dx * dx + dy * dy);
        grad_x[anchor.comp_idx] += 2.0 * anchor.weight * dx;
        grad_y[anchor.comp_idx] += 2.0 * anchor.weight * dy;
    }
    (grad_x, grad_y, loss)
}

/// Smoothly minimize the bbox occupied by movable components.
///
/// This is a generic compaction pressure for board-shrink sweeps: components
/// on the right/bottom edge of the movable outline get pulled inward, and
/// components on the left/top edge get pulled inward from their side. A
/// softmax over boundary extents spreads force across near-boundary parts
/// instead of yanking a single extremal component.
fn board_area_pressure_grad(
    pos: &[(f64, f64)],
    widths_um: &[f64],
    heights_um: &[f64],
    fixed: &[bool],
    pressure: f64,
) -> (Vec<f64>, Vec<f64>, f64) {
    let n = pos.len();
    let mut grad_x = vec![0.0f64; n];
    let mut grad_y = vec![0.0f64; n];
    if pressure <= 0.0 || n == 0 {
        return (grad_x, grad_y, 0.0);
    }

    let movable: Vec<usize> = (0..n).filter(|&i| !fixed[i]).collect();
    if movable.len() < 2 {
        return (grad_x, grad_y, 0.0);
    }

    let mut left = Vec::with_capacity(movable.len());
    let mut right = Vec::with_capacity(movable.len());
    let mut top = Vec::with_capacity(movable.len());
    let mut bottom = Vec::with_capacity(movable.len());
    for &i in &movable {
        left.push(pos[i].0 - widths_um[i] / 2.0);
        right.push(pos[i].0 + widths_um[i] / 2.0);
        top.push(pos[i].1 - heights_um[i] / 2.0);
        bottom.push(pos[i].1 + heights_um[i] / 2.0);
    }

    let min_left = left.iter().copied().fold(f64::INFINITY, f64::min);
    let max_right = right.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let min_top = top.iter().copied().fold(f64::INFINITY, f64::min);
    let max_bottom = bottom.iter().copied().fold(f64::NEG_INFINITY, f64::max);

    let span_x = (max_right - min_left).max(1.0);
    let span_y = (max_bottom - min_top).max(1.0);
    let tau_x = (0.15 * span_x).clamp(500.0, 5000.0);
    let tau_y = (0.15 * span_y).clamp(500.0, 5000.0);

    let right_w = softmax_shifted(&right, tau_x, false);
    let left_w = softmax_shifted(&left, tau_x, true);
    let bottom_w = softmax_shifted(&bottom, tau_y, false);
    let top_w = softmax_shifted(&top, tau_y, true);

    for (local_idx, &i) in movable.iter().enumerate() {
        grad_x[i] = pressure * (right_w[local_idx] - left_w[local_idx]);
        grad_y[i] = pressure * (bottom_w[local_idx] - top_w[local_idx]);
    }

    let loss = pressure * (span_x + span_y);
    (grad_x, grad_y, loss)
}

fn softmax_shifted(values: &[f64], tau: f64, negate: bool) -> Vec<f64> {
    if values.is_empty() {
        return vec![];
    }
    let scores: Vec<f64> = values
        .iter()
        .map(|&v| if negate { -v / tau } else { v / tau })
        .collect();
    let max_score = scores.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let mut weights: Vec<f64> = scores.iter().map(|&s| (s - max_score).exp()).collect();
    let sum: f64 = weights.iter().sum();
    if sum > 1e-12 {
        for w in &mut weights {
            *w /= sum;
        }
    }
    weights
}

/// Compute RUDY congestion grid (mm-space, 1mm bins) for cell inflation.
fn compute_rudy_congestion(output: &PlacerOutput, input: &PlacerInput) -> Vec<Vec<f64>> {
    let bin_size = 1.0;
    let bins_x = (input.board_width / bin_size).ceil() as usize;
    let bins_y = (input.board_height / bin_size).ceil() as usize;
    if bins_x == 0 || bins_y == 0 {
        return vec![];
    }
    let mut demand = vec![vec![0.0f64; bins_x]; bins_y];

    for net in &input.netlist.nets {
        if net.pins.len() < 2 {
            continue;
        }
        let (mut x_min, mut x_max) = (f64::INFINITY, f64::NEG_INFINITY);
        let (mut y_min, mut y_max) = (f64::INFINITY, f64::NEG_INFINITY);
        for pin in &net.pins {
            let (px, py) = crate::types::pin_world(input, &output.positions, pin);
            x_min = x_min.min(px);
            x_max = x_max.max(px);
            y_min = y_min.min(py);
            y_max = y_max.max(py);
        }
        let bbox_area = (x_max - x_min + bin_size) * (y_max - y_min + bin_size);
        if bbox_area < 1e-6 {
            continue;
        }
        let dpc = (net.pins.len() as f64) * (bin_size * bin_size) / bbox_area;
        let bx0 = (x_min / bin_size).floor().max(0.0) as usize;
        let bx1 = ((x_max / bin_size).ceil() as usize).min(bins_x);
        let by0 = (y_min / bin_size).floor().max(0.0) as usize;
        let by1 = ((y_max / bin_size).ceil() as usize).min(bins_y);
        for j in by0..by1 {
            for k in bx0..bx1 {
                demand[j][k] += dpc;
            }
        }
    }
    demand
}

/// Place with cell inflation for routability (SOTA: Ripple 2.0, DREAMPlace).
/// Outer loop: place → compute congestion → inflate cells in congested
/// bins → re-place.
///
/// Uses RUDY (bbox-spread) for the inflation signal. L-shape global
/// router congestion is computed for diagnostic logging only — feeding
/// it into the inflation loop made things much worse on real boards
/// (BGA-driven corridor demand is high but inflating surrounding caps
/// doesn't open the BGA bottleneck; growing the BGA is meaningless).
/// L-shape congestion is consumed by the routing-feedback layer above
/// (rotation hints) where it has more leverage.
/// Fold a per-round routing-failure heatmap into a RUDY congestion grid.
/// Both grids are indexed `[bins_y][bins_x]` in 1mm bins. The heatmap is
/// added in-place; mismatched dimensions are clipped at the smaller
/// extent. Empty/None heatmap is a no-op.
pub fn add_routing_failure_heatmap_to_congestion(
    cong: &mut [Vec<f64>],
    heatmap: &Option<Vec<Vec<f64>>>,
) {
    let Some(hm) = heatmap.as_ref() else {
        return;
    };
    if hm.is_empty() {
        return;
    }
    for (j, row) in cong.iter_mut().enumerate() {
        let Some(hm_row) = hm.get(j) else { break };
        for (k, cell) in row.iter_mut().enumerate() {
            let Some(&hm_val) = hm_row.get(k) else { break };
            *cell += hm_val;
        }
    }
}

pub fn place_with_inflation(input: &PlacerInput, config: &PlacerConfig) -> PlacerOutput {
    use crate::global_route::compute_l_shape_congestion;

    let mut inflated = input.clone();
    let mut output = place(&inflated, config);

    for iter in 0..5 {
        let mut cong = compute_rudy_congestion(&output, input);
        // Fold last round's routing-failure heatmap into RUDY congestion
        // so components in failure hotspots get inflated and repelled
        // from the area on the next placement pass.
        add_routing_failure_heatmap_to_congestion(&mut cong, &input.routing_failure_heatmap);
        let max_c = cong.iter().flatten().cloned().fold(0.0f64, f64::max);
        if max_c <= 0.3 {
            // Diagnostic: report L-shape too, even on convergence
            let lshape = compute_l_shape_congestion(&output, input);
            eprintln!(
                "  inflation: converged at iter {} (rudy={:.2}, l-shape={:.2})",
                iter,
                max_c,
                lshape.max_demand() / 10.0
            );
            break;
        }
        let mut any = false;
        for (i, comp) in inflated.components.iter_mut().enumerate() {
            if comp.fixed {
                continue;
            }
            let (cx, cy) = output.positions[i];
            let (bx, by) = ((cx / 1.0).floor() as usize, (cy / 1.0).floor() as usize);
            let c = cong.get(by).and_then(|r| r.get(bx)).copied().unwrap_or(0.0);
            if c > 0.2 {
                let f = 1.0 + 0.15 * (c - 0.2).min(2.0);
                comp.width *= f;
                comp.height *= f;
                any = true;
            }
        }
        if !any {
            break;
        }
        eprintln!(
            "  inflation iter {}: max_cong={:.2}, re-placing...",
            iter, max_c
        );
        inflated.initial_positions = Some(output.positions.clone());
        output = place(&inflated, config);
    }
    output
}
