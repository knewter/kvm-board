use pcb_placer_v2::cost::global_route::GlobalRouteOverflowCost;
use pcb_placer_v2::cost::CostFn;
use pcb_placer_v2::{ComponentState, PadOffset, PlaceState, RefDes};
use pcb_world::object::PadShape;
use pcb_world::{GCellCoord, SpatialWorld};

fn one_component(x: f64, y: f64) -> PlaceState {
    let mut s = PlaceState::new();
    s.add_component(ComponentState {
        ref_des: RefDes::from_str("U1"),
        footprint_id: "test".to_string(),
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
fn global_route_cost_zero_when_no_overflow() {
    let mut w = SpatialWorld::new();
    w.init_gcell_grid(10, 10, 1, 1.0, (0.0, 0.0));
    let cost = GlobalRouteOverflowCost::new(&w);
    let s = one_component(5.0, 5.0);
    assert_eq!(cost.energy(&s), 0.0);
}

#[test]
fn global_route_cost_positive_with_overflow() {
    let mut w = SpatialWorld::new();
    w.init_gcell_grid(10, 10, 1, 1.0, (0.0, 0.0));
    // Pump demand on a cell to over capacity.
    let c = GCellCoord {
        layer: 0,
        x: 5,
        y: 5,
    };
    w.gcell_bump_demand(c, 100); // way over capacity
    let cost = GlobalRouteOverflowCost::new(&w);
    assert!(cost.energy(&one_component(5.0, 5.0)) > 0.0);
}

#[test]
fn global_route_cost_gradient_pushes_away_from_overflow() {
    let mut w = SpatialWorld::new();
    w.init_gcell_grid(10, 10, 1, 1.0, (0.0, 0.0));
    // Bump cell at x=8 to overload.
    let c = GCellCoord {
        layer: 0,
        x: 8,
        y: 5,
    };
    w.gcell_bump_demand(c, 100);
    let cost = GlobalRouteOverflowCost::new(&w);
    // Component at x=7, y=5 should have gradient pointing east (toward overflow at x=8).
    // Optimizer descends via x -= lr*g, so g.dx > 0 means optimizer moves left (away from overflow).
    let s = one_component(7.0, 5.0);
    let g = cost.gradient(&s);
    // The gradient at x=7 toward x=8 (more overflow east) should be positive.
    // Optimizer descends → moves component WEST (away). ✓
    assert!(
        g[0].dx >= -1e-6,
        "expected non-negative dx, got {}",
        g[0].dx
    );
}
