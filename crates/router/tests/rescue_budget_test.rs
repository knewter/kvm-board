//! Phase 4.9.1: rescue budget caps per-net retry loops.
//!
//! Validates that `RescueBudget::max_per_net` terminates via-collision-retry
//! loops for a stuck net and records the net in `RoutingResult::rescue_budget_hits`.

mod common;

use pcb_router::geometry::Point;
use pcb_router::router::{route_all_nets_3d_with_overrides_and_suppression, RoutingConfig};
use pcb_router::routing_types::RescueBudget;

/// Build a single-net design where every possible via landing site collides with
/// a BLOCKER pad in `pad_positions`. The pad grid covers the entire routing
/// corridor so each via-collision-retry re-routes to a new cell that also
/// collides, exhausting the rescue budget.
///
/// Design geometry:
///  - NET_B: F.Cu pad at (5,0), B.Cu pad at (5,10).  A* must place a via
///    somewhere on the straight x=5 corridor between y=0 and y=10.
///  - BLOCKER pads on a 1.0mm grid from (0,0) to (10,10): every via site
///    A* might pick is within 0.325mm of a BLOCKER pad centre (grid spacing
///    0.65mm < 2*0.325mm ensures full coverage).
///  - No initial obstacles: A* sees a clear board and freely places a via,
///    but the first via always lands on a BLOCKER pad.
///  - Each retry blacklists the previous via site (~0.87mm radius) and routes
///    to the nearest unblacklisted BLOCKER cell — which also collides.
///  - With max_per_net=3 and MAX_VIA_RETRIES=6, the budget fires at retry 4.
///
/// Returns (net_pins, initial_obstacles, config).
fn blocker_grid_design() -> (
    Vec<(String, Vec<Point>)>,
    Vec<pcb_router::obstacles::Obstacle>,
    RoutingConfig,
) {
    use pcb_router::obstacles::Obstacle;

    // Two signal layers: F.Cu=0, B.Cu=1.
    let mut config = RoutingConfig::default();
    config.multilayer = true;
    config.num_signal_layers = 2;
    config.signal_layers = vec!["F.Cu".into(), "B.Cu".into()];
    config.stackup.layer_names = config.signal_layers.clone();
    config.stackup.num_layers = 2;
    config.trace_width = 0.10;
    config.clearance = 0.10;
    config.via_diameter = 0.45;
    config.via_drill = 0.20;
    config.via_clearance = 0.10;
    config.via_cost = 0.1; // very cheap vias so A* willingly places them anywhere

    let f_cu: u8 = 0;
    let b_cu: u8 = 1;

    // Single net: F.Cu at (5,0) → B.Cu at (5,10), must use a via.
    let net_b_pins = vec![
        Point::with_layer(5.0, 0.0, f_cu),
        Point::with_layer(5.0, 10.0, b_cu),
    ];
    let net_pins = vec![("NET_B".to_string(), net_b_pins)];

    // No initial obstacles — A* sees empty board.
    let initial_obstacles: Vec<Obstacle> = vec![];

    // Set rescue budget: 3 retries per net, then give up.
    // With MAX_VIA_RETRIES=6, the budget fires first at retry_iter=4
    // (net_retry_count reaches 3 >= max_per_net=3).
    config.rescue_budget = RescueBudget {
        max_per_net: 3,
        max_total: 200,
    };

    // BLOCKER pads: dense grid at 0.65mm spacing covering (0..10) × (0..10).
    // Collision radius = via_diameter/2 + clearance = 0.225 + 0.10 = 0.325mm.
    // Grid spacing 0.65mm ≤ 2*0.325mm = 0.65mm → every via site within 0.325mm
    // of some pad, guaranteeing collision on every retry.
    let mut blocker_pads: Vec<(f64, f64, f64, f64, u8, u8, f64)> = Vec::new();
    let step = 0.65_f64;
    let mut y = 0.0_f64;
    while y <= 10.0 {
        let mut x = 0.0_f64;
        while x <= 10.0 {
            // hw=hh=0.3mm pad: half-diag = 0.424mm, large enough to drive a
            // substantial blacklist radius so each retry lands in a fresh cell.
            blocker_pads.push((x, y, 0.3, 0.3, f_cu, 0, 0.0));
            x += step;
        }
        y += step;
    }

    let mut pad_positions = std::collections::HashMap::new();
    pad_positions.insert("BLOCKER".to_string(), blocker_pads);
    // NET_B's own pads (small, won't collide with its own via).
    pad_positions.insert(
        "NET_B".to_string(),
        vec![
            (5.0f64, 0.0f64, 0.2f64, 0.2f64, f_cu, 0u8, 0.0f64),
            (5.0f64, 10.0f64, 0.2f64, 0.2f64, b_cu, 0u8, 0.0f64),
        ],
    );
    config.pad_positions = Some(pad_positions);

    (net_pins, initial_obstacles, config)
}

/// Verify that the rescue budget caps via-collision-retry loops per net.
///
/// With `max_per_net=3`, a net stuck in via-collision retries must hit the
/// budget after 3 iterations and be recorded in `rescue_budget_hits`.
#[test]
fn rescue_budget_caps_per_net_loop() {
    let (net_pins, initial_obstacles, config) = blocker_grid_design();

    let result = route_all_nets_3d_with_overrides_and_suppression(
        &net_pins,
        &initial_obstacles,
        &config,
        None,
        &Default::default(),
        None,
    );

    // NET_B should fail (hit the via-collision-retry budget or all retries
    // exhausted, whichever comes first).  Either way it must be in `failed`.
    assert!(
        result.failed.contains(&"NET_B".to_string()),
        "expected NET_B to be in failed set, got failed={:?}",
        result.failed
    );

    // rescue_budget_hits must contain NET_B.
    assert!(
        result.rescue_budget_hits.contains(&"NET_B".to_string()),
        "expected NET_B in rescue_budget_hits, got {:?} (failed={:?})",
        result.rescue_budget_hits,
        result.failed
    );
}

/// Verify that with the budget disabled (max_per_net=0), no hits are recorded
/// even for nets that fail for other reasons.
#[test]
fn rescue_budget_disabled_when_zero() {
    let (net_pins, initial_obstacles, mut config) = blocker_grid_design();
    config.rescue_budget = RescueBudget {
        max_per_net: 0,
        max_total: 0,
    };

    let result = route_all_nets_3d_with_overrides_and_suppression(
        &net_pins,
        &initial_obstacles,
        &config,
        None,
        &Default::default(),
        None,
    );

    // rescue_budget_hits must be empty regardless of whether nets fail.
    assert!(
        result.rescue_budget_hits.is_empty(),
        "expected empty rescue_budget_hits when budget disabled, got {:?}",
        result.rescue_budget_hits
    );
}

/// Verify that `RescueBudget::default()` is accessible and has sensible values.
#[test]
fn rescue_budget_default_values() {
    let budget = RescueBudget::default();
    assert_eq!(budget.max_per_net, 8, "default max_per_net should be 8");
    assert_eq!(budget.max_total, 200, "default max_total should be 200");
}

/// Build a two-net design where both nets face the same blocker grid.
///
/// NET_B: F.Cu pad at (5,0) → B.Cu pad at (5,10).
/// NET_C: F.Cu pad at (5,20) → B.Cu pad at (5,30).
/// Both are surrounded by the same dense BLOCKER grid so every via site
/// collides on every retry attempt.
///
/// With `max_per_net=5` and `max_total=2`, the global cap fires during
/// NET_B's first two retries (ordering_total_rescue_iters reaches 2).
/// NET_B should land in `rescue_budget_hits` (global cap victim) and
/// NET_C should never get rescue cycles (outer loop breaks).
fn two_unroutable_nets_design() -> (
    Vec<(String, Vec<Point>)>,
    Vec<pcb_router::obstacles::Obstacle>,
    RoutingConfig,
) {
    use pcb_router::obstacles::Obstacle;

    let mut config = RoutingConfig::default();
    config.multilayer = true;
    config.num_signal_layers = 2;
    config.signal_layers = vec!["F.Cu".into(), "B.Cu".into()];
    config.stackup.layer_names = config.signal_layers.clone();
    config.stackup.num_layers = 2;
    config.trace_width = 0.10;
    config.clearance = 0.10;
    config.via_diameter = 0.45;
    config.via_drill = 0.20;
    config.via_clearance = 0.10;
    config.via_cost = 0.1;

    let f_cu: u8 = 0;
    let b_cu: u8 = 1;

    // Two nets: each must cross layers and place a via into the blocker grid.
    let net_pins = vec![
        (
            "NET_B".to_string(),
            vec![
                Point::with_layer(5.0, 0.0, f_cu),
                Point::with_layer(5.0, 10.0, b_cu),
            ],
        ),
        (
            "NET_C".to_string(),
            vec![
                Point::with_layer(5.0, 20.0, f_cu),
                Point::with_layer(5.0, 30.0, b_cu),
            ],
        ),
    ];

    // Blocker grid covering both corridors (0..10) and (20..30).
    let step = 0.65_f64;
    let mut blocker_pads: Vec<(f64, f64, f64, f64, u8, u8, f64)> = Vec::new();
    for &y_start in &[0.0_f64, 20.0_f64] {
        let mut y = y_start;
        while y <= y_start + 10.0 {
            let mut x = 0.0_f64;
            while x <= 10.0 {
                blocker_pads.push((x, y, 0.3, 0.3, f_cu, 0, 0.0));
                x += step;
            }
            y += step;
        }
    }

    let mut pad_positions = std::collections::HashMap::new();
    pad_positions.insert("BLOCKER".to_string(), blocker_pads);
    pad_positions.insert(
        "NET_B".to_string(),
        vec![
            (5.0f64, 0.0f64, 0.2f64, 0.2f64, f_cu, 0u8, 0.0f64),
            (5.0f64, 10.0f64, 0.2f64, 0.2f64, b_cu, 0u8, 0.0f64),
        ],
    );
    pad_positions.insert(
        "NET_C".to_string(),
        vec![
            (5.0f64, 20.0f64, 0.2f64, 0.2f64, f_cu, 0u8, 0.0f64),
            (5.0f64, 30.0f64, 0.2f64, 0.2f64, b_cu, 0u8, 0.0f64),
        ],
    );
    config.pad_positions = Some(pad_positions);

    // max_per_net=0 disables the per-net cap entirely, so rescue_budget_hits
    // can ONLY be populated by the max_total path.
    // max_total=2 fires after only 2 total retries — within NET_B's first
    // rescue loop — so NET_B should be recorded as a global-cap victim and
    // NET_C should never receive rescue cycles.
    config.rescue_budget = RescueBudget {
        max_per_net: 0,
        max_total: 2,
    };

    let initial_obstacles: Vec<Obstacle> = vec![];
    (net_pins, initial_obstacles, config)
}

/// Verify that `max_total` fires correctly:
///  - The current net is recorded in `rescue_budget_hits` (not invisible).
///  - The outer net loop stops so subsequent nets don't burn wasted retries.
#[test]
fn rescue_budget_caps_total_round_iters() {
    let (net_pins, initial_obstacles, config) = two_unroutable_nets_design();

    let result = route_all_nets_3d_with_overrides_and_suppression(
        &net_pins,
        &initial_obstacles,
        &config,
        None,
        &Default::default(),
        None,
    );

    // At least one net must be in rescue_budget_hits (the max_total victim).
    assert!(
        !result.rescue_budget_hits.is_empty(),
        "max_total budget should record at least one net in rescue_budget_hits, got: {:?}",
        result.rescue_budget_hits
    );

    // NET_B is the first net and should have hit max_total.
    assert!(
        result.rescue_budget_hits.contains(&"NET_B".to_string()),
        "NET_B should be in rescue_budget_hits as the max_total victim, got: {:?}",
        result.rescue_budget_hits
    );

    // At least one net must be in failed (the global cap leaves nets unrouted).
    assert!(
        !result.failed.is_empty(),
        "at least one net must be in failed when max_total fires, got: {:?}",
        result.failed
    );
}
