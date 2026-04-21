#![allow(deprecated)]
use pcb_router::congestion::Congestion;
use pcb_router::obstacles::LAYER_F_CU;
use pcb_router::router::{Route3D, Segment3D};

fn simple_route(a: (f64, f64), b: (f64, f64)) -> Route3D {
    Route3D {
        net_name: "TEST".into(),
        segments: vec![Segment3D {
            a,
            b,
            layer: LAYER_F_CU,
        }],
        width: 0.2,
    }
}

#[test]
fn charge_discharge_symmetry() {
    let mut c = Congestion::with_cell_size(0.5);
    let r = simple_route((0.0, 0.0), (5.0, 0.0));
    c.charge(&r);
    c.discharge(&r);
    assert_eq!(c.total_overuse(), 0);
}

#[test]
fn two_routes_same_cell_cause_overuse() {
    let mut c = Congestion::with_cell_size(0.5);
    let r1 = simple_route((0.0, 0.0), (5.0, 0.0));
    let r2 = simple_route((0.0, 0.0), (5.0, 0.0));
    c.charge(&r1);
    c.charge(&r2);
    assert!(
        c.total_overuse() > 0,
        "two overlapping routes should overuse cells"
    );
}

#[test]
fn history_monotonic() {
    let mut c = Congestion::with_cell_size(0.5);
    let r = simple_route((0.0, 0.0), (5.0, 0.0));
    c.charge(&r);
    c.charge(&r);
    let h0 = c.cost_at(2.5, 0.0, LAYER_F_CU, 1.0);
    assert!(c.update_history(0.5));
    let h1 = c.cost_at(2.5, 0.0, LAYER_F_CU, 1.0);
    assert!(h1 > h0, "history should grow: {} → {}", h0, h1);
}
