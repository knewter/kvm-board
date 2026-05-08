use pcb_world::{ShrinkBudget, ShrinkMode};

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
