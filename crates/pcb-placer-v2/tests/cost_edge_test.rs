use geo_types::{Coord, LineString, Polygon};
use pcb_placer_v2::cost::{edge_sdf::EdgeSdfCost, CostFn};
use pcb_placer_v2::{ComponentState, PadOffset, PlaceState, RefDes};
use pcb_world::{SpatialWorld, object::PadShape};

fn world_with_unit_square() -> SpatialWorld {
    let outer = LineString(vec![
        Coord { x: 0.0, y: 0.0 },
        Coord { x: 10.0, y: 0.0 },
        Coord { x: 10.0, y: 10.0 },
        Coord { x: 0.0, y: 10.0 },
        Coord { x: 0.0, y: 0.0 },
    ]);
    let mut w = SpatialWorld::new();
    w.set_board_edge(Polygon::new(outer, vec![]));
    w
}

fn one_component(x: f64, y: f64) -> PlaceState {
    let mut s = PlaceState::new();
    s.add_component(ComponentState {
        ref_des: RefDes::from_str("U1"),
        footprint_id: "test:R0402".to_string(),
        x,
        y,
        theta: 0.0,
        layer: "F.Cu".to_string(),
        rotation_free: false,
        mass: 1.0,
        pad_offsets: vec![PadOffset {
            name: "1".to_string(),
            dx: 0.0,
            dy: 0.0,
            shape: PadShape::Round { d: 0.25 },
        }],
        courtyard: vec![],
    });
    s
}

#[test]
fn edge_cost_zero_inside_board() {
    let w = world_with_unit_square();
    let cost = EdgeSdfCost::new(&w);
    let s = one_component(5.0, 5.0);
    assert!(cost.energy(&s) < 1e-6);
}

#[test]
fn edge_cost_positive_outside_board() {
    let w = world_with_unit_square();
    let cost = EdgeSdfCost::new(&w);
    let s = one_component(-2.0, 5.0);
    assert!(cost.energy(&s) > 0.0);
}

#[test]
fn edge_gradient_pushes_outside_component_inward() {
    let w = world_with_unit_square();
    let cost = EdgeSdfCost::new(&w);
    let s = one_component(-2.0, 5.0);
    let g = cost.gradient(&s);
    // Standard convention: gradient is ∂E/∂x. Component is left of the board (x=-2);
    // moving it +x (toward interior) decreases E. So ∂E/∂x is negative.
    // Optimizer descends via x -= lr*g, so a negative gradient produces +x motion → inward.
    assert!(
        g[0].dx < 0.0,
        "expected negative dx (∂E/∂x), got {}",
        g[0].dx
    );
}
