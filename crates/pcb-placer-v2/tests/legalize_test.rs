use pcb_placer_v2::{legalize, ComponentState, PadOffset, PlaceState, RefDes};
use pcb_world::object::PadShape;

#[test]
fn legalize_resolves_two_overlapping_components() {
    let mut s = PlaceState::new();
    s.add_component(ComponentState {
        ref_des: RefDes::from_str("U1"),
        footprint_id: "test:R0402".to_string(),
        x: 0.0, y: 0.0, theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: false, mass: 1.0,
        pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
        courtyard: vec![(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)],
    });
    s.add_component(ComponentState {
        ref_des: RefDes::from_str("U2"),
        footprint_id: "test:R0402".to_string(),
        x: 0.5, y: 0.0, theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: false, mass: 1.0,
        pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
        courtyard: vec![(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)],
    });

    legalize(&mut s, 0.0, 100);

    let dx = s.components[0].x - s.components[1].x;
    let dy = s.components[0].y - s.components[1].y;
    let dist = dx.hypot(dy);
    // Two 2x2 boxes need centers ≥ 2.0 apart along their separation axis.
    assert!(dist >= 1.99, "got dist {}", dist);
}

#[test]
fn legalize_minimum_displacement_one_component() {
    let mut s = PlaceState::new();
    s.add_component(ComponentState {
        ref_des: RefDes::from_str("U1"),
        footprint_id: "test:R0402".to_string(),
        x: 5.0, y: 5.0, theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: false, mass: 1.0,
        pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
        courtyard: vec![(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)],
    });
    legalize(&mut s, 0.0, 10);
    assert!((s.components[0].x - 5.0).abs() < 1e-9);
    assert!((s.components[0].y - 5.0).abs() < 1e-9);
}
