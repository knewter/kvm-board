use pcb_placer::density::DensityGrid;
use pcb_placer::gradient::{
    density_tent_grad, module_pair_grad, near_constraint_grad, wl_lse_grad,
};
use pcb_placer::netlist::PinArrays;
use pcb_placer::types::{NetPins, Netlist, PinInfo};

fn make_toy_netlist() -> (PinArrays, Vec<(f64, f64)>) {
    // 4 components, 2 nets
    let netlist = Netlist {
        nets: vec![
            NetPins {
                name: "CLK".into(),
                pins: vec![
                    PinInfo {
                        comp_idx: 0,
                        offset_x: 0.5,
                        offset_y: 0.0,
                    },
                    PinInfo {
                        comp_idx: 1,
                        offset_x: -0.5,
                        offset_y: 0.0,
                    },
                    PinInfo {
                        comp_idx: 2,
                        offset_x: 0.0,
                        offset_y: -0.3,
                    },
                ],
            },
            NetPins {
                name: "DATA".into(),
                pins: vec![
                    PinInfo {
                        comp_idx: 1,
                        offset_x: 0.5,
                        offset_y: 0.0,
                    },
                    PinInfo {
                        comp_idx: 3,
                        offset_x: -0.5,
                        offset_y: 0.0,
                    },
                ],
            },
        ],
    };

    let arrays = PinArrays::build(&netlist, None);
    let positions = vec![
        (1000.0, 2000.0),
        (5000.0, 3000.0),
        (3000.0, 8000.0),
        (9000.0, 1000.0),
    ];

    (arrays, positions)
}

#[test]
fn wl_lse_gradient_matches_finite_difference() {
    let (arrays, positions) = make_toy_netlist();
    let gamma = 0.001;
    let eps = 1.0;

    let (gx, gy, _loss) = wl_lse_grad(&positions, &arrays, gamma, &arrays.net_weights);

    for i in 0..positions.len() {
        // X dimension
        let mut pp = positions.clone();
        let mut pm = positions.clone();
        pp[i].0 += eps;
        pm[i].0 -= eps;
        let (_, _, lp) = wl_lse_grad(&pp, &arrays, gamma, &arrays.net_weights);
        let (_, _, lm) = wl_lse_grad(&pm, &arrays, gamma, &arrays.net_weights);
        let fd_x = (lp - lm) / (2.0 * eps);
        assert!(
            (fd_x - gx[i]).abs() < 0.01,
            "comp {} grad_x: fd={:.6} analytic={:.6} diff={:.9}",
            i,
            fd_x,
            gx[i],
            (fd_x - gx[i]).abs()
        );

        // Y dimension
        let mut pp = positions.clone();
        let mut pm = positions.clone();
        pp[i].1 += eps;
        pm[i].1 -= eps;
        let (_, _, lp) = wl_lse_grad(&pp, &arrays, gamma, &arrays.net_weights);
        let (_, _, lm) = wl_lse_grad(&pm, &arrays, gamma, &arrays.net_weights);
        let fd_y = (lp - lm) / (2.0 * eps);
        assert!(
            (fd_y - gy[i]).abs() < 0.01,
            "comp {} grad_y: fd={:.6} analytic={:.6} diff={:.9}",
            i,
            fd_y,
            gy[i],
            (fd_y - gy[i]).abs()
        );
    }
}

#[test]
fn near_constraint_gradient_matches_finite_difference() {
    let positions = vec![
        (1000.0, 2000.0),
        (5000.0, 3000.0),
        (3000.0, 8000.0),
        (9000.0, 1000.0),
    ];
    // Two pairs with violations
    let pairs = vec![
        (0, 1, 2000.0), // actual ~4123 µm, violation
        (2, 3, 5000.0), // actual ~8602 µm, violation
    ];
    let eps = 1.0;

    let (gx, gy, _loss) = near_constraint_grad(&positions, &pairs);

    for i in 0..positions.len() {
        for dim in 0..2 {
            let mut pp = positions.clone();
            let mut pm = positions.clone();
            if dim == 0 {
                pp[i].0 += eps;
                pm[i].0 -= eps;
            } else {
                pp[i].1 += eps;
                pm[i].1 -= eps;
            }
            let (_, _, lp) = near_constraint_grad(&pp, &pairs);
            let (_, _, lm) = near_constraint_grad(&pm, &pairs);
            let fd = (lp - lm) / (2.0 * eps);
            let analytic = if dim == 0 { gx[i] } else { gy[i] };
            assert!(
                (fd - analytic).abs() < 0.01,
                "comp {} dim {} near_constraint: fd={:.6} analytic={:.6} diff={:.9}",
                i,
                dim,
                fd,
                analytic,
                (fd - analytic).abs()
            );
        }
    }
}

#[test]
fn single_pin_net_no_gradient() {
    let netlist = Netlist {
        nets: vec![NetPins {
            name: "SOLO".into(),
            pins: vec![PinInfo {
                comp_idx: 0,
                offset_x: 0.0,
                offset_y: 0.0,
            }],
        }],
    };
    let arrays = PinArrays::build(&netlist, None);
    let positions = vec![(1000.0, 2000.0), (5000.0, 3000.0)];
    let (gx, gy, loss) = wl_lse_grad(&positions, &arrays, 0.001, &arrays.net_weights);
    assert_eq!(loss, 0.0);
    assert_eq!(gx[0], 0.0);
    assert_eq!(gy[0], 0.0);
}

/// Density tent gradient: verify analytic matches finite-difference.
///
/// We use a moderate bin size so the tent functions have appreciable overlap
/// with several bins, making the gradient smooth enough for FD to match.
#[test]
fn density_tent_gradient_matches_finite_difference() {
    let board_w = 20000.0; // µm
    let board_h = 16000.0;
    let bin_size = 2000.0;
    let target = 0.3;

    // 3 components at positions offset from bin centers to avoid tent kinks.
    // Bin centers are at 1000, 3000, 5000, ... so we use 1500-offsets.
    let positions = vec![(4700.0, 3700.0), (11300.0, 7300.0), (7700.0, 11700.0)];
    let widths = vec![3000.0, 4000.0, 2000.0];
    let heights = vec![2000.0, 3000.0, 3000.0];
    let exclusions = vec![];

    let eps = 10.0; // µm — needs to be large enough for tent discretization
    let tol = 0.05; // relative tolerance on gradient direction

    let mut grid = DensityGrid::new(board_w, board_h, bin_size, target);
    let (gx, gy, _overflow) =
        density_tent_grad(&positions, &widths, &heights, &mut grid, &exclusions);

    for i in 0..positions.len() {
        for dim in 0..2 {
            let mut pp = positions.clone();
            let mut pm = positions.clone();
            if dim == 0 {
                pp[i].0 += eps;
                pm[i].0 -= eps;
            } else {
                pp[i].1 += eps;
                pm[i].1 -= eps;
            }

            // Compute density loss = sum of max(0, density - target)^2 over bins
            // for the perturbed positions
            let loss_fn = |pos: &[(f64, f64)]| -> f64 {
                let mut g = DensityGrid::new(board_w, board_h, bin_size, target);
                density_tent_grad(pos, &widths, &heights, &mut g, &exclusions);
                // Reconstruct loss from the grid
                let mut loss = 0.0f64;
                for row in &g.grid {
                    for &d in row {
                        let excess = (d - target).max(0.0);
                        loss += excess * excess;
                    }
                }
                loss
            };

            let lp = loss_fn(&pp);
            let lm = loss_fn(&pm);
            let fd = (lp - lm) / (2.0 * eps);
            let analytic = if dim == 0 { gx[i] } else { gy[i] };

            // The tent function has kinks, so we use a generous tolerance.
            // Check that both are roughly the same magnitude and sign.
            let max_mag = fd.abs().max(analytic.abs());
            if max_mag > 1e-6 {
                let rel_err = (fd - analytic).abs() / max_mag;
                assert!(
                    rel_err < tol,
                    "comp {} dim {}: fd={:.6} analytic={:.6} rel_err={:.4}",
                    i,
                    dim,
                    fd,
                    analytic,
                    rel_err
                );
            }
            // If both are near zero, that's fine
        }
    }
}

/// Module pair gradient: verify finite-difference matches analytic.
#[test]
fn module_pair_gradient_matches_finite_difference() {
    let positions = vec![
        (3000.0, 5000.0),
        (3500.0, 5200.0), // close in X, slightly off in Y
    ];
    let pairs = vec![(0, 1, 2000.0)]; // spacing = 2000 µm, actual dx = 500
    let eps = 1.0;

    let (gx, gy, _loss) = module_pair_grad(&positions, &pairs);

    for i in 0..positions.len() {
        for dim in 0..2 {
            let mut pp = positions.clone();
            let mut pm = positions.clone();
            if dim == 0 {
                pp[i].0 += eps;
                pm[i].0 -= eps;
            } else {
                pp[i].1 += eps;
                pm[i].1 -= eps;
            }
            let (_, _, lp) = module_pair_grad(&pp, &pairs);
            let (_, _, lm) = module_pair_grad(&pm, &pairs);
            let fd = (lp - lm) / (2.0 * eps);
            let analytic = if dim == 0 { gx[i] } else { gy[i] };

            assert!(
                (fd - analytic).abs() < 0.1,
                "comp {} dim {} module_pair: fd={:.6} analytic={:.6} diff={:.9}",
                i,
                dim,
                fd,
                analytic,
                (fd - analytic).abs()
            );
        }
    }
}
