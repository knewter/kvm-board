use geo_types::{Coord, LineString, Polygon};
use pcb_world::{polygon_bbox, propose_axis_shrink, propose_uniform_shrink, ShrinkBudget, ShrinkMode};

#[test]
fn shrink_budget_default_is_well_formed() {
    let b = ShrinkBudget::default();
    assert!(b.min_step_mm > 0.0);
    assert!(b.initial_step_mm >= b.min_step_mm);
    assert!(b.min_bbox.0 > 0.0);
    assert!(b.min_bbox.1 > 0.0);
    assert!(b.max_attempts > 0);
    assert!(matches!(b.mode, ShrinkMode::PerEdgeSlack));
}

#[test]
fn shrink_budget_round_trips_serde() {
    let b = ShrinkBudget {
        min_step_mm: 0.5,
        initial_step_mm: 2.0,
        min_bbox: (40.0, 30.0),
        mode: ShrinkMode::UniformOffset,
        max_attempts: 10,
    };
    let s = serde_json::to_string(&b).unwrap();
    let back: ShrinkBudget = serde_json::from_str(&s).unwrap();
    assert_eq!(b, back);
}

#[test]
fn shrink_mode_round_trips_serde_for_all_variants() {
    for mode in [
        ShrinkMode::UniformOffset,
        ShrinkMode::PerEdgeSlack,
        ShrinkMode::WrapToPlacement,
    ] {
        let s = serde_json::to_string(&mode).unwrap();
        let back: ShrinkMode = serde_json::from_str(&s).unwrap();
        assert_eq!(mode, back);
    }
}

fn make_rect(min: (f64, f64), max: (f64, f64)) -> Polygon<f64> {
    let pts = vec![
        Coord { x: min.0, y: min.1 },
        Coord { x: max.0, y: min.1 },
        Coord { x: max.0, y: max.1 },
        Coord { x: min.0, y: max.1 },
        Coord { x: min.0, y: min.1 },
    ];
    Polygon::new(LineString(pts), vec![])
}

#[test]
fn polygon_bbox_returns_min_max() {
    let p = make_rect((0.0, 0.0), (100.0, 80.0));
    let (min, max) = polygon_bbox(&p);
    assert_eq!(min, (0.0, 0.0));
    assert_eq!(max, (100.0, 80.0));
}

#[test]
fn propose_axis_shrink_reduces_x() {
    let p = make_rect((0.0, 0.0), (100.0, 80.0));
    let new_p = propose_axis_shrink(&p, 1.0, 0, (50.0, 50.0)).unwrap();
    let (_, max) = polygon_bbox(&new_p);
    assert!((max.0 - 99.0).abs() < 1e-9);
    assert!((max.1 - 80.0).abs() < 1e-9);
}

#[test]
fn propose_axis_shrink_reduces_y() {
    let p = make_rect((0.0, 0.0), (100.0, 80.0));
    let new_p = propose_axis_shrink(&p, 5.0, 1, (50.0, 50.0)).unwrap();
    let (_, max) = polygon_bbox(&new_p);
    assert!((max.0 - 100.0).abs() < 1e-9);
    assert!((max.1 - 75.0).abs() < 1e-9);
}

#[test]
fn propose_axis_shrink_returns_none_below_min_bbox() {
    let p = make_rect((0.0, 0.0), (51.0, 80.0));
    // Shrinking x by 2 would give width=49, below min_bbox=(50, 50).
    let r = propose_axis_shrink(&p, 2.0, 0, (50.0, 50.0));
    assert!(r.is_none());
}

#[test]
fn propose_uniform_shrink_reduces_both_axes() {
    let p = make_rect((0.0, 0.0), (100.0, 80.0));
    let new_p = propose_uniform_shrink(&p, 1.0, (50.0, 50.0)).unwrap();
    let (_, max) = polygon_bbox(&new_p);
    assert!((max.0 - 99.0).abs() < 1e-9);
    assert!((max.1 - 79.0).abs() < 1e-9);
}

#[test]
fn propose_uniform_shrink_returns_none_below_min_bbox() {
    let p = make_rect((0.0, 0.0), (51.0, 51.0));
    let r = propose_uniform_shrink(&p, 2.0, (50.0, 50.0));
    assert!(r.is_none());
}
