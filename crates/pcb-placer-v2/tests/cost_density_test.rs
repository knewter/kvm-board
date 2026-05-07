use pcb_placer_v2::cost::{density::DensityCost, CostFn};
use pcb_placer_v2::{ComponentState, PadOffset, PlaceState, RefDes};
use pcb_world::object::PadShape;

fn one_component(x: f64, y: f64) -> PlaceState {
    let mut s = PlaceState::new();
    s.add_component(ComponentState {
        ref_des: RefDes::from_str("U1"),
        footprint_id: "test:R0402".to_string(),
        x, y, theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: false, mass: 1.0,
        pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
        courtyard: vec![(-1.0, -0.5), (1.0, -0.5), (1.0, 0.5), (-1.0, 0.5)],
    });
    s
}

#[test]
fn density_zero_when_one_component_on_uncrowded_grid() {
    // A single component on a 10x10mm grid with target_density 0.5 should produce
    // ~zero overflow energy.
    let cost = DensityCost::new((0.0, 0.0), (10.0, 10.0), 1.0, 0.5);
    let s = one_component(5.0, 5.0);
    let e = cost.energy(&s);
    assert!(e.is_finite());
    assert!(e < 1.0);
}

#[test]
fn density_grows_when_many_components_overlap() {
    let mut s = PlaceState::new();
    for _ in 0..10 {
        s.add_component(ComponentState {
            ref_des: RefDes::from_str("U"),
            footprint_id: "test:QFN-4".to_string(),
            x: 5.0, y: 5.0, theta: 0.0,
            layer: "F.Cu".to_string(),
            rotation_free: false, mass: 1.0,
            pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
            courtyard: vec![(-1.5, -1.5), (1.5, -1.5), (1.5, 1.5), (-1.5, 1.5)],
        });
    }
    let cost = DensityCost::new((0.0, 0.0), (10.0, 10.0), 1.0, 0.5);
    let e = cost.energy(&s);
    assert!(e > 1.0);
}
