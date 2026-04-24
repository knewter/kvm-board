use pcb_router::geometry::Point;
use pcb_router::router::{route_all_nets_3d_with_overrides_and_suppression, RoutingConfig};

#[test]
fn iterative_ripup_converges_on_three_net_chain() {
    // Three nets that pair-wise contend on a single corridor.
    // Soft obstacles + iterative rip-up should resolve them.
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
                Point::with_layer(30.0, 5.0, 0),
            ],
        ),
        (
            "B".to_string(),
            vec![
                Point::with_layer(10.0, 0.0, 0),
                Point::with_layer(10.0, 10.0, 0),
            ],
        ),
        (
            "C".to_string(),
            vec![
                Point::with_layer(20.0, 0.0, 0),
                Point::with_layer(20.0, 10.0, 0),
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
    assert_eq!(
        result.failed.len(),
        0,
        "iterative rip-up should resolve all 3 nets"
    );
}
