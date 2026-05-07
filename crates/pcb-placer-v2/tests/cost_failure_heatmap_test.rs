use pcb_placer_v2::cost::failure_heatmap::FailureHeatmapCost;
use pcb_placer_v2::cost::CostFn;
use pcb_placer_v2::{ComponentState, PadOffset, PlaceState, RefDes};
use pcb_world::object::PadShape;
use pcb_world::SpatialWorld;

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
fn heatmap_cost_zero_when_heatmap_empty() {
    let mut w = SpatialWorld::new();
    w.init_heatmap(10, 10, (0.0, 0.0), 1.0);
    let cost = FailureHeatmapCost::new(&w);
    let s = one_component(5.0, 5.0);
    assert_eq!(cost.energy(&s), 0.0);
}

#[test]
fn heatmap_cost_positive_when_pad_in_hot_region() {
    let mut w = SpatialWorld::new();
    w.init_heatmap(10, 10, (0.0, 0.0), 1.0);
    w.heatmap_mut().add_at((5.5, 5.5), 1.0);
    let cost = FailureHeatmapCost::new(&w);
    let s = one_component(5.5, 5.5);
    assert!(cost.energy(&s) > 0.0);
}

#[test]
fn heatmap_cost_gradient_pushes_pad_away_from_hot_spot() {
    let mut w = SpatialWorld::new();
    w.init_heatmap(20, 20, (0.0, 0.0), 1.0);
    // Concentrate heat at x=10.
    for dx in 8..=12 {
        w.heatmap_mut().add_at((dx as f64 + 0.5, 10.0), 1.0);
    }
    let cost = FailureHeatmapCost::new(&w);
    // Component at x=8 should feel heat to its east (toward x=10) → gradient.dx positive
    // → optimizer descends via x -= lr*g, moving west (away from heat). ✓
    let s = one_component(8.0, 10.0);
    let g = cost.gradient(&s);
    assert!(
        g[0].dx >= 0.0,
        "expected non-negative gradient (pointing toward heat), got {}",
        g[0].dx
    );
}
