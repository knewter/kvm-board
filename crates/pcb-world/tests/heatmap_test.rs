use pcb_world::FailureHeatmap;

#[test]
fn heatmap_new_is_empty() {
    let h = FailureHeatmap::new(10, 10, (0.0, 0.0), 1.0);
    assert_eq!(h.values.len(), 100);
    assert!(h.values.iter().all(|v| *v == 0.0));
}

#[test]
fn heatmap_add_and_sample_round_trip() {
    let mut h = FailureHeatmap::new(10, 10, (0.0, 0.0), 1.0);
    h.add_at((5.5, 5.5), 1.0);
    h.add_at((5.5, 5.5), 0.5);
    assert!((h.sample((5.5, 5.5)) - 1.5).abs() < 1e-9);
}

#[test]
fn heatmap_oob_sample_returns_zero() {
    let h = FailureHeatmap::new(10, 10, (0.0, 0.0), 1.0);
    assert_eq!(h.sample((-5.0, 0.0)), 0.0);
    assert_eq!(h.sample((100.0, 0.0)), 0.0);
}

#[test]
fn heatmap_decay_halves() {
    let mut h = FailureHeatmap::new(5, 5, (0.0, 0.0), 1.0);
    h.add_at((2.5, 2.5), 1.0);
    h.add_at((1.5, 1.5), 2.0);
    h.decay(0.5);
    assert!((h.sample((2.5, 2.5)) - 0.5).abs() < 1e-9);
    assert!((h.sample((1.5, 1.5)) - 1.0).abs() < 1e-9);
}

#[test]
fn heatmap_origin_offset_works() {
    let mut h = FailureHeatmap::new(10, 10, (100.0, 100.0), 1.0);
    h.add_at((105.5, 102.5), 1.0);
    assert!((h.sample((105.5, 102.5)) - 1.0).abs() < 1e-9);
    // Far away from origin returns 0.
    assert_eq!(h.sample((50.0, 50.0)), 0.0);
}

#[test]
fn world_init_heatmap_works() {
    use pcb_world::SpatialWorld;
    let mut w = SpatialWorld::new();
    w.init_heatmap(10, 10, (0.0, 0.0), 1.0);
    w.heatmap_mut().add_at((5.0, 5.0), 1.0);
    assert!((w.heatmap().sample((5.0, 5.0)) - 1.0).abs() < 1e-9);
}
