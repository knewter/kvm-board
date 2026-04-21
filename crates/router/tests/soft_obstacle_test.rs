use pcb_router::router::{
    route_all_nets_3d_with_overrides_and_suppression, RoutingConfig,
};
use pcb_router::geometry::Point;

#[test]
fn two_overlapping_nets_both_route_in_soft_mode() {
    // Two 2-pin nets whose direct paths cross. With soft obstacles +
    // multi-pass Pathfinder, both should route (the first net claims
    // its preferred corridor; later passes push the second onto a
    // different layer via a via drop).
    let mut config = RoutingConfig::default();
    config.multilayer = true;
    config.signal_layers = vec!["F.Cu".into(), "B.Cu".into()];
    config.stackup.layer_names = config.signal_layers.clone();
    config.stackup.num_layers = 2;
    let net_pins = vec![
        (
            "A".to_string(),
            vec![
                Point::with_layer(0.0, 5.0, 0),
                Point::with_layer(20.0, 5.0, 0),
            ],
        ),
        (
            "B".to_string(),
            vec![
                Point::with_layer(10.0, 0.0, 0),
                Point::with_layer(10.0, 10.0, 0),
            ],
        ),
    ];
    let result = route_all_nets_3d_with_overrides_and_suppression(
        &net_pins,
        &[],
        &config,
        None,
        &Default::default(),
        None,
    );
    // Both should route.
    assert_eq!(result.failed.len(), 0, "soft mode should route both nets");
}
