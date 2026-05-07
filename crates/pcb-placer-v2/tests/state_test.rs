use pcb_placer_v2::{ComponentState, PadOffset, PinRef, PlaceState};
use pcb_world::{RefDes, object::PadShape};

#[test]
fn place_state_round_trips_serde() {
    let mut state = PlaceState::new();
    let cs = ComponentState {
        ref_des: RefDes::from_str("U1"),
        footprint_id: "QFN-32".to_string(),
        x: 10.0,
        y: 20.0,
        theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: true,
        mass: 1.0,
        pad_offsets: vec![
            PadOffset { name: "1".to_string(), dx: -1.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } },
            PadOffset { name: "2".to_string(), dx: 1.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } },
        ],
        courtyard: vec![(-2.0, -2.0), (2.0, -2.0), (2.0, 2.0), (-2.0, 2.0)],
    };
    state.add_component(cs);

    let s = serde_json::to_string(&state).unwrap();
    let back: PlaceState = serde_json::from_str(&s).unwrap();
    assert_eq!(state, back);
}

#[test]
fn pad_world_position_with_zero_rotation() {
    let cs = ComponentState {
        ref_des: RefDes::from_str("U1"),
        footprint_id: "QFN".to_string(),
        x: 10.0,
        y: 20.0,
        theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: false,
        mass: 1.0,
        pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 1.5, dy: -0.5, shape: PadShape::Round { d: 0.25 } }],
        courtyard: vec![],
    };
    let (x, y) = cs.pad_world_position(0);
    assert!((x - 11.5).abs() < 1e-9);
    assert!((y - 19.5).abs() < 1e-9);
}

#[test]
fn pad_world_position_with_90_degree_rotation() {
    use std::f64::consts::FRAC_PI_2;
    let cs = ComponentState {
        ref_des: RefDes::from_str("U1"),
        footprint_id: "QFN".to_string(),
        x: 0.0,
        y: 0.0,
        theta: FRAC_PI_2,
        layer: "F.Cu".to_string(),
        rotation_free: true,
        mass: 1.0,
        pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 1.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
        courtyard: vec![],
    };
    // (1, 0) rotated by 90° → (0, 1)
    let (x, y) = cs.pad_world_position(0);
    assert!(x.abs() < 1e-9);
    assert!((y - 1.0).abs() < 1e-9);
}

#[test]
fn pin_ref_is_resolvable_via_state() {
    let mut state = PlaceState::new();
    state.add_component(ComponentState {
        ref_des: RefDes::from_str("U1"),
        footprint_id: "QFN".to_string(),
        x: 0.0, y: 0.0, theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: false, mass: 1.0,
        pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 1.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
        courtyard: vec![],
    });
    let pin = PinRef {
        component_idx: 0,
        pad_idx: 0,
    };
    let (x, y) = state.pin_world_position(&pin);
    assert!((x - 1.0).abs() < 1e-9);
    assert!(y.abs() < 1e-9);
}

use pcb_placer_v2::Knobs;

#[test]
fn knobs_default_is_well_formed() {
    let k = Knobs::default();
    assert!(k.weight_hpwl > 0.0);
    assert!(k.weight_density > 0.0);
    assert!(k.weight_edge > 0.0);
    assert!(k.max_iters > 0);
    assert!(k.target_overflow > 0.0 && k.target_overflow < 1.0);
}

#[test]
fn knobs_round_trips_serde() {
    let k = Knobs::default();
    let s = serde_json::to_string(&k).unwrap();
    let back: Knobs = serde_json::from_str(&s).unwrap();
    assert_eq!(k, back);
}
