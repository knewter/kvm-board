use pcb_placer_v2::cost::{rudy::RudyCost, CostFn};
use pcb_placer_v2::{ComponentState, NetId, PadOffset, PinRef, PlaceState, RefDes};
use pcb_world::object::PadShape;

fn two_pin_net(x1: f64, y1: f64, x2: f64, y2: f64) -> PlaceState {
    let mut s = PlaceState::new();
    let mk = |refdes: &str, x: f64, y: f64| ComponentState {
        ref_des: RefDes::from_str(refdes),
        footprint_id: "test:R0402".to_string(),
        x, y, theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: false, mass: 1.0,
        pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
        courtyard: vec![],
    };
    s.add_component(mk("R1", x1, y1));
    s.add_component(mk("R2", x2, y2));
    s.add_net(
        NetId::from_str("/N"),
        vec![
            PinRef { component_idx: 0, pad_idx: 0 },
            PinRef { component_idx: 1, pad_idx: 0 },
        ],
    );
    s
}

#[test]
fn rudy_short_net_low_energy() {
    let cost = RudyCost::new((0.0, 0.0), (10.0, 10.0), 1.0, 1.0);
    let s = two_pin_net(2.0, 2.0, 3.0, 2.0);
    let e = cost.energy(&s);
    assert!(e.is_finite());
}

#[test]
fn rudy_long_net_higher_than_short() {
    let cost = RudyCost::new((0.0, 0.0), (10.0, 10.0), 1.0, 1.0);
    let short = cost.energy(&two_pin_net(2.0, 2.0, 3.0, 2.0));
    let long = cost.energy(&two_pin_net(0.5, 0.5, 9.5, 9.5));
    assert!(long >= short, "long={} short={}", long, short);
}

#[test]
fn rudy_gradient_has_nonzero_dtheta_for_rotation_free_asymmetric_component() {
    // Build a 1-net world with one rotation-free 2-pad component and a fixed
    // anchor pad far to the +x side. The component sits with pad-offsets
    // (+5, 0) and (0, +5) (highly asymmetric). The HPWL bounding box of
    // the net depends on θ; that means RUDY (which rasterizes the bbox)
    // also depends on θ.
    let mut s = PlaceState::new();
    s.add_component(ComponentState {
        ref_des: RefDes::from_str("U1"),
        footprint_id: "test:asym".to_string(),
        x: 5.0, y: 5.0, theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: true,
        mass: 1.0,
        pad_offsets: vec![
            PadOffset { name: "1".to_string(), dx: 5.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } },
            PadOffset { name: "2".to_string(), dx: 0.0, dy: 5.0, shape: PadShape::Round { d: 0.25 } },
        ],
        courtyard: vec![],
    });
    s.add_component(ComponentState {
        ref_des: RefDes::from_str("A1"),
        footprint_id: "test:anchor".to_string(),
        x: 9.5, y: 0.5, theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: false,
        mass: 1.0,
        pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
        courtyard: vec![],
    });
    s.add_net(
        NetId::from_str("/N"),
        vec![
            PinRef { component_idx: 0, pad_idx: 0 },
            PinRef { component_idx: 0, pad_idx: 1 },
            PinRef { component_idx: 1, pad_idx: 0 },
        ],
    );
    let cost = RudyCost::new((0.0, 0.0), (10.0, 10.0), 1.0, 0.01);
    let g = cost.gradient(&s);
    assert!(
        g[0].dtheta.abs() > 1e-6,
        "rotation-free asymmetric component should produce non-zero dtheta from RUDY, got {}",
        g[0].dtheta
    );
}
