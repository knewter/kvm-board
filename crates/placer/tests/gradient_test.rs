use pcb_placer::gradient::{near_constraint_grad, wl_lse_grad};
use pcb_placer::netlist::PinArrays;
use pcb_placer::types::{NetPins, Netlist, PinInfo};

fn make_toy_netlist() -> (PinArrays, Vec<(f64, f64)>) {
    // 4 components, 2 nets
    let netlist = Netlist {
        nets: vec![
            NetPins {
                name: "CLK".into(),
                pins: vec![
                    PinInfo { comp_idx: 0, offset_x: 0.5, offset_y: 0.0 },
                    PinInfo { comp_idx: 1, offset_x: -0.5, offset_y: 0.0 },
                    PinInfo { comp_idx: 2, offset_x: 0.0, offset_y: -0.3 },
                ],
            },
            NetPins {
                name: "DATA".into(),
                pins: vec![
                    PinInfo { comp_idx: 1, offset_x: 0.5, offset_y: 0.0 },
                    PinInfo { comp_idx: 3, offset_x: -0.5, offset_y: 0.0 },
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
            i, fd_x, gx[i], (fd_x - gx[i]).abs()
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
            i, fd_y, gy[i], (fd_y - gy[i]).abs()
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
        (0, 1, 2000.0),  // actual ~4123 µm, violation
        (2, 3, 5000.0),  // actual ~8602 µm, violation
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
                i, dim, fd, analytic, (fd - analytic).abs()
            );
        }
    }
}

#[test]
fn single_pin_net_no_gradient() {
    let netlist = Netlist {
        nets: vec![
            NetPins {
                name: "SOLO".into(),
                pins: vec![
                    PinInfo { comp_idx: 0, offset_x: 0.0, offset_y: 0.0 },
                ],
            },
        ],
    };
    let arrays = PinArrays::build(&netlist, None);
    let positions = vec![(1000.0, 2000.0), (5000.0, 3000.0)];
    let (gx, gy, loss) = wl_lse_grad(&positions, &arrays, 0.001, &arrays.net_weights);
    assert_eq!(loss, 0.0);
    assert_eq!(gx[0], 0.0);
    assert_eq!(gy[0], 0.0);
}
