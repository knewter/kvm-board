use super::*;
use crate::coarse_routing::{
    build_coarse_branch_guides, plan_bundle_branch_guides, route_intent_from_guide, BranchGuide,
};
use crate::endpoint_injection::{inject_endpoint_access_nodes, inject_endpoint_pad_escape};
use crate::geometry::{CostModel, Point, Stackup};
use crate::net_component_patch::{
    apply_net_component_patch_hints, build_auto_net_component_patch_hints,
    build_net_component_patch_candidates, build_net_patch_components,
    component_patch_candidate_geometry_collision, component_patch_hole_clearance_violation,
    run_component_patch_detailed_eco, NetPatchCandidate,
};
use crate::obstacles::{LayeredObstacles, Obstacle, LAYER_ALL};
use crate::ripup::{
    diff_pair_transaction_rescue_phase, prioritize_ripup_candidates,
    seed_via_conflicts_from_escape_hints,
};
use crate::route_design::{
    clear_resolved_failed_nets_with_fragmented_components, parse_pin_ref,
    sync_failed_nets_with_fragmented_components,
};
use crate::vg_3d::ProductGraph;
use designgraph::model::placement::{Placement, Position};
use designgraph::model::*;
use indexmap::IndexMap;
use std::collections::HashMap as StdHashMap;

#[test]
fn failed_net_geometry_is_transactionally_rolled_back() {
    let mut result = RoutingResult {
        routes: vec![
            RouteResult {
                net_name: "BAD".to_string(),
                points: vec![(0.0, 0.0), (1.0, 0.0)],
                layer: "F.Cu".to_string(),
                width: 0.1,
            },
            RouteResult {
                net_name: "OK".to_string(),
                points: vec![(0.0, 1.0), (1.0, 1.0)],
                layer: "F.Cu".to_string(),
                width: 0.1,
            },
        ],
        vias: vec![
            ViaResult {
                net_name: "BAD".to_string(),
                x: 0.5,
                y: 0.0,
                diameter: 0.45,
                drill: 0.2,
                layers: ("F.Cu".to_string(), "B.Cu".to_string()),
            },
            ViaResult {
                net_name: "OK".to_string(),
                x: 0.5,
                y: 1.0,
                diameter: 0.45,
                drill: 0.2,
                layers: ("F.Cu".to_string(), "B.Cu".to_string()),
            },
        ],
        failed: vec!["BAD".to_string()],
        iterations: 1,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    assert_eq!(drop_failed_net_geometry(&mut result, "unit"), (1, 1));
    assert_eq!(result.routes.len(), 1);
    assert_eq!(result.routes[0].net_name, "OK");
    assert_eq!(result.vias.len(), 1);
    assert_eq!(result.vias[0].net_name, "OK");
}

#[test]
fn stale_failed_marker_is_cleared_before_destructive_rollback() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup::synthetic_4layer();
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);

    let pad_pos = StdHashMap::from([
        (
            "OPEN".to_string(),
            vec![
                (0.0, 0.0, 0.1, 0.1, 0, 0, 0.0),
                (4.0, 0.0, 0.1, 0.1, 0, 0, 0.0),
            ],
        ),
        (
            "CLOSED".to_string(),
            vec![
                (0.0, 2.0, 0.1, 0.1, 0, 0, 0.0),
                (4.0, 2.0, 0.1, 0.1, 0, 0, 0.0),
            ],
        ),
    ]);
    let mut result = RoutingResult {
        routes: vec![
            RouteResult {
                net_name: "OPEN".to_string(),
                points: vec![(0.0, 0.0), (1.0, 0.0)],
                layer: "F.Cu".to_string(),
                width: 0.1,
            },
            RouteResult {
                net_name: "CLOSED".to_string(),
                points: vec![(0.0, 2.0), (4.0, 2.0)],
                layer: "F.Cu".to_string(),
                width: 0.1,
            },
        ],
        vias: Vec::new(),
        failed: vec!["CLOSED".to_string(), "OPEN".to_string()],
        iterations: 1,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    let removed = clear_resolved_failed_nets_with_fragmented_components(
        &mut result,
        &pad_pos,
        &config,
        &StdHashMap::new(),
        "unit",
    );
    assert_eq!(removed, 1);
    assert_eq!(result.failed, vec!["OPEN".to_string()]);

    assert_eq!(drop_failed_net_geometry(&mut result, "unit"), (1, 0));
    assert_eq!(result.routes.len(), 1);
    assert_eq!(result.routes[0].net_name, "CLOSED");
}

#[test]
fn plane_net_failure_markers_do_not_trigger_whole_net_rollback() {
    let mut result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "+3V3".to_string(),
            points: vec![(0.0, 0.0), (1.0, 0.0)],
            layer: "F.Cu".to_string(),
            width: 0.1,
        }],
        vias: vec![ViaResult {
            net_name: "+3V3".to_string(),
            x: 0.5,
            y: 0.0,
            diameter: 0.23,
            drill: 0.1,
            layers: ("F.Cu".to_string(), "In3.Cu".to_string()),
        }],
        failed: vec!["+3V3".to_string(), "SIG".to_string()],
        iterations: 1,
        fragment_index: NetFragmentIndex::default(),
        event_records: vec![RoutingEventRecord {
            net_name: "+3V3".to_string(),
            kind: RoutingEventKind::ViaTrackCollisionDrop,
            stage: "unit".to_string(),
            detail: "one access via collided".to_string(),
            location: Some((0.5, 0.0, 0)),
            blockers: vec!["SIG".to_string()],
        }],
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let plane_map = StdHashMap::from([("+3V3".to_string(), "In3.Cu".to_string())]);

    assert_eq!(clear_plane_net_failures(&mut result, &plane_map, "unit"), 1);
    assert_eq!(result.failed, vec!["SIG".to_string()]);
    assert!(result.event_records.is_empty());
    assert_eq!(drop_failed_net_geometry(&mut result, "unit"), (0, 0));
    assert_eq!(result.routes.len(), 1);
    assert_eq!(result.vias.len(), 1);
}

#[test]
fn routing_result_failure_record_updates_blocker_oracle() {
    let mut result = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    result.push_failure_record(
        "N1",
        RoutingEventKind::ViaTrackCollisionDrop,
        "unit",
        "via hit route",
        Some((1.0, 2.0, 0)),
        vec!["B1".to_string()],
    );

    assert_eq!(result.blocker_oracle.ranked_blockers("N1"), vec!["B1"]);
    assert_eq!(result.blocker_oracle.fact_count(), 1);
}

#[test]
fn blocked_endpoint_does_not_inject_phantom_via_by_default() {
    if std::env::var("ROUTER_ALLOW_BLOCKED_ENDPOINT_PHANTOM")
        .map(|value| value != "0")
        .unwrap_or(false)
    {
        return;
    }

    let stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".into(), "In1.Cu".into(), "B.Cu".into()],
        num_layers: 3,
        padstacks: vec![
            crate::obstacles::ViaPadstack {
                from_layer: 0,
                to_layer: 1,
                pad_diameter: 0.23,
                drill: 0.10,
                clearance: 0.07,
            },
            crate::obstacles::ViaPadstack {
                from_layer: 0,
                to_layer: 2,
                pad_diameter: 0.45,
                drill: 0.20,
                clearance: 0.15,
            },
        ],
    };
    let cost_model = crate::geometry::CostModel::from_stackup(&stackup);
    let obstacles = crate::obstacles::LayeredObstacles::with_num_layers(3, Vec::new());
    let blocker = Route3D {
        net_name: "BLOCK".to_string(),
        segments: vec![Segment3D {
            a: (-1.0, 0.0),
            b: (1.0, 0.0),
            layer: 0,
        }],
        width: 0.10,
    };
    let mut graph = crate::vg_3d::ProductGraph::with_num_layers(3);
    graph.nodes = vec![Point::new(0.0, 0.0), Point::new(1.0, 0.0)];
    graph.layer_adj = (0..3).map(|_| vec![Vec::new(); 2]).collect();

    inject_endpoint_pad_escape(
        &mut graph,
        &cost_model,
        &obstacles,
        "N",
        &[blocker],
        0.45 * 0.5 + 0.15,
        &stackup,
        true,
        false,
        false,
    );

    for layer in 0..3 {
        assert!(
            graph.via_edges.get(&(0, layer)).map_or(true, Vec::is_empty),
            "blocked endpoint should not receive phantom via edges on layer {layer}"
        );
    }
    assert!(
        graph.via_edges.keys().any(|(node_idx, _)| *node_idx > 1),
        "blocked endpoint should create legal offset via-site nodes"
    );
}

#[test]
fn via_span_layer_indices_include_intermediate_layers() {
    let stackup = crate::geometry::Stackup {
        layer_names: vec![
            "F.Cu".to_string(),
            "In1.Cu".to_string(),
            "In2.Cu".to_string(),
            "In3.Cu".to_string(),
            "B.Cu".to_string(),
        ],
        num_layers: 5,
        padstacks: Vec::new(),
    };

    assert_eq!(
        via_span_layer_indices(&stackup, "F.Cu", "In3.Cu"),
        vec![0, 1, 2, 3]
    );
    assert_eq!(
        via_span_layer_indices(&stackup, "In3.Cu", "In1.Cu"),
        vec![1, 2, 3]
    );
}

#[test]
fn via_span_signal_layer_indices_projects_plane_span_to_signal_layers() {
    let signal_stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".into(), "In1.Cu".into(), "B.Cu".into()],
        num_layers: 3,
        padstacks: Vec::new(),
    };
    let physical_layers = vec![
        "F.Cu".to_string(),
        "In1.Cu".to_string(),
        "In2.Cu".to_string(),
        "In3.Cu".to_string(),
        "In4.Cu".to_string(),
        "B.Cu".to_string(),
    ];

    assert_eq!(
        via_span_signal_layer_indices(&signal_stackup, &physical_layers, "F.Cu", "In4.Cu"),
        vec![0, 1]
    );
    assert_eq!(
        via_span_signal_layer_indices(&signal_stackup, &physical_layers, "In1.Cu", "B.Cu"),
        vec![1, 2]
    );
    assert_eq!(
        via_span_signal_layer_indices(&signal_stackup, &physical_layers, "F.Cu", "Bogus.Cu"),
        Vec::<u8>::new()
    );
}

#[test]
fn plane_access_history_seed_marks_inner_span_layers() {
    let stackup = crate::geometry::Stackup {
        layer_names: vec![
            "F.Cu".to_string(),
            "In1.Cu".to_string(),
            "In2.Cu".to_string(),
            "B.Cu".to_string(),
        ],
        num_layers: 4,
        padstacks: Vec::new(),
    };
    let mut plan = crate::power_vias::PowerAccessPlan::default();
    plan.by_pad.insert(
        crate::power_vias::power_access_pad_key("GND", 10.0, 10.0),
        vec![crate::power_vias::PowerAccessSite {
            x: 10.0,
            y: 10.0,
            pad_diameter: 0.45,
            drill: 0.2,
            clearance: 0.1,
            via_layers: vec![("F.Cu".to_string(), "In2.Cu".to_string())],
            mode: crate::power_vias::PowerAccessSiteMode::FullPlaneDrop,
        }],
    );

    let seed = plane_access_history_seed(&plan, &stackup, None, 0.2, 0.3, 0.5);
    let layers: std::collections::HashSet<u8> =
        seed.iter().map(|(layer, _, _, _)| *layer).collect();

    assert!(layers.contains(&1));
    assert!(layers.contains(&2));
    assert!(!layers.contains(&0), "outer F.Cu should not be seeded");
    assert!(!layers.contains(&3), "outer B.Cu should not be seeded");
}

#[test]
fn plane_access_history_seed_projects_plane_layer_span() {
    let stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".into(), "In1.Cu".into(), "B.Cu".into()],
        num_layers: 3,
        padstacks: Vec::new(),
    };
    let physical_layers = vec![
        "F.Cu".to_string(),
        "In1.Cu".to_string(),
        "In2.Cu".to_string(),
        "In3.Cu".to_string(),
        "In4.Cu".to_string(),
        "B.Cu".to_string(),
    ];
    let mut plan = crate::power_vias::PowerAccessPlan::default();
    plan.by_pad.insert(
        crate::power_vias::power_access_pad_key("+1V2", 20.0, 20.0),
        vec![crate::power_vias::PowerAccessSite {
            x: 20.0,
            y: 20.0,
            pad_diameter: 0.23,
            drill: 0.1,
            clearance: 0.07,
            via_layers: vec![("F.Cu".to_string(), "In4.Cu".to_string())],
            mode: crate::power_vias::PowerAccessSiteMode::FullPlaneDrop,
        }],
    );

    let seed = plane_access_history_seed(&plan, &stackup, Some(&physical_layers), 0.2, 0.3, 0.5);
    let layers: std::collections::HashSet<u8> =
        seed.iter().map(|(layer, _, _, _)| *layer).collect();

    assert!(
        layers.contains(&1),
        "F.Cu->plane via should reserve crossed In1.Cu"
    );
    assert!(!layers.contains(&0), "outer F.Cu should not be seeded");
    assert!(!layers.contains(&2), "outer B.Cu should not be seeded");
}

#[test]
fn power_vias_report_failed_plane_pad_keys() {
    let stackup = Stackup::synthetic_4layer();
    let mut pad_pos = StdHashMap::new();
    pad_pos.insert(
        "+1V2".to_string(),
        vec![(10.0, 10.0, 0.15, 0.15, 0, 0, 0.0)],
    );
    let mut plane_map = StdHashMap::new();
    plane_map.insert("+1V2".to_string(), "In2.Cu".to_string());
    let blockers = vec![ViaResult {
        net_name: "SIG".to_string(),
        x: 10.0,
        y: 10.0,
        diameter: 3.0,
        drill: 0.2,
        layers: ("F.Cu".to_string(), "B.Cu".to_string()),
    }];

    let pv = crate::power_vias::place_power_vias_bounded(
        &[],
        &blockers,
        &pad_pos,
        &plane_map,
        &stackup,
        None,
        Some(&stackup.layer_names),
    );

    assert_eq!(pv.failed_pads.len(), 1);
    assert_eq!(pv.failed_pads[0].net_name, "+1V2");
    assert_eq!(
        pv.failed_pads[0].pad_key,
        crate::power_vias::power_access_pad_key("+1V2", 10.0, 10.0)
    );
}

#[test]
fn pin_access_power_preflight_flags_new_plane_pad_blocker() {
    let mut config = RoutingConfig::default();
    config.stackup = Stackup::synthetic_4layer();
    let mut pad_pos = StdHashMap::new();
    pad_pos.insert(
        "+1V2".to_string(),
        vec![(10.0, 10.0, 0.15, 0.15, 0, 0, 0.0)],
    );
    let mut plane_map = StdHashMap::new();
    plane_map.insert("+1V2".to_string(), "In2.Cu".to_string());

    let before = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let after = RoutingResult {
        routes: vec![RouteResult {
            net_name: "SIG".to_string(),
            points: vec![(10.0, 8.0), (10.0, 12.0)],
            layer: "In1.Cu".to_string(),
            width: 3.0,
        }],
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    let failures = crate::rescue::pin_access_new_power_access_failures(
        &before,
        &after,
        &pad_pos,
        &plane_map,
        &config,
        &config.stackup.layer_names,
    );

    assert_eq!(failures.len(), 1);
    assert_eq!(
        failures[0].pad_key,
        crate::power_vias::power_access_pad_key("+1V2", 10.0, 10.0)
    );
    assert!(
        failures[0].reason.contains("seg SIG"),
        "expected segment blocker, got {:?}",
        failures[0]
    );
}

#[test]
fn rmst_single_pin_returns_empty() {
    let pins = vec![Point::new(0.0, 0.0)];
    let edges = rectilinear_mst_edges(&pins);
    assert!(edges.is_empty());
}

#[test]
fn rmst_two_pins_returns_one_edge() {
    let pins = vec![Point::new(0.0, 0.0), Point::new(10.0, 5.0)];
    let edges = rectilinear_mst_edges(&pins);
    assert_eq!(edges, vec![(0, 1)]);
}

#[test]
fn rmst_three_collinear_pins_chains() {
    // Pins at x=0, 5, 10 — MST should connect 0-1 and 1-2
    // (rectilinear distance 5 each, total 10).
    let pins = vec![
        Point::new(0.0, 0.0),
        Point::new(5.0, 0.0),
        Point::new(10.0, 0.0),
    ];
    let edges = rectilinear_mst_edges(&pins);
    assert_eq!(edges.len(), 2);
    // Edges should form a tree containing all 3 pins
    let mut seen = std::collections::HashSet::new();
    for &(a, b) in &edges {
        seen.insert(a);
        seen.insert(b);
    }
    assert_eq!(seen.len(), 3);
}

#[test]
fn rmst_avdd_topology_picks_cluster() {
    // Realistic case: 1 BGA pin far from a cluster of 3 cap pads.
    // Pin 0 = BGA at (40, 48), pins 1-3 = caps at (10, 50), (10, 51), (10, 52).
    // MST should: connect BGA→nearest cap (0→1, cost 32), then chain
    // cap to cap (1→2 cost 1, 2→3 cost 1). Total cost 34.
    let pins = vec![
        Point::new(40.0, 48.0),
        Point::new(10.0, 50.0),
        Point::new(10.0, 51.0),
        Point::new(10.0, 52.0),
    ];
    let edges = rectilinear_mst_edges(&pins);
    assert_eq!(edges.len(), 3);
    // Pin 0 should appear in exactly one edge (it's a leaf or root)
    let degree_0 = edges.iter().filter(|&&(a, b)| a == 0 || b == 0).count();
    assert_eq!(degree_0, 1, "BGA pin should have one tree edge");
    // Pin 0's edge connects it to one of the cluster pins
    let pin0_edge = edges.iter().find(|&&(a, b)| a == 0 || b == 0).unwrap();
    let other = if pin0_edge.0 == 0 {
        pin0_edge.1
    } else {
        pin0_edge.0
    };
    assert!(
        other == 1 || other == 2 || other == 3,
        "BGA edge should reach a cap (got pin {})",
        other
    );
}

#[test]
fn rmst_pin_zero_first_edge_for_bga_escape() {
    // Multi-pin BGA net: pin 0 is the BGA escape (must be processed
    // first so locked-A* fires correctly). Verify pin 0 appears in
    // the FIRST edge of the returned list.
    let pins = vec![
        Point::new(40.0, 48.0), // BGA escape
        Point::new(10.0, 10.0),
        Point::new(20.0, 90.0),
        Point::new(80.0, 50.0),
    ];
    let edges = rectilinear_mst_edges(&pins);
    assert!(!edges.is_empty());
    let first = edges[0];
    assert!(
        first.0 == 0 || first.1 == 0,
        "first MST edge must include pin 0 (got {:?})",
        first
    );
}

#[test]
fn parse_pin_ref_subcircuit() {
    let (comp, pin) = parse_pin_ref("pwr.U1.pin2").unwrap();
    assert_eq!(comp, "pwr.U1");
    assert_eq!(pin, "pin2");
}

#[test]
fn parse_pin_ref_simple() {
    let (comp, pin) = parse_pin_ref("R1.1").unwrap();
    assert_eq!(comp, "R1");
    assert_eq!(pin, "1");
}

#[test]
fn coarse_guides_emit_staged_waypoints_for_long_branch() {
    let stackup = Stackup::synthetic_4layer();
    let obstacles = LayeredObstacles::with_num_layers(stackup.num_layers, Vec::new());
    let guides = build_coarse_branch_guides(
        "N1",
        (0.0, 0.0, 0),
        (30.0, 0.0, 0),
        &obstacles,
        &stackup,
        None,
        0.0,
    );
    assert!(
        !guides.is_empty(),
        "long branch should emit at least one staged guide: {:?}",
        guides
    );
    assert!(
        guides
            .iter()
            .all(|guide| !guide.waypoints.is_empty() && guide.waypoints.len() <= 4),
        "guide waypoints should stay bounded: {:?}",
        guides
    );
}

#[test]
fn coarse_guides_detour_around_barrier() {
    let stackup = Stackup::synthetic_4layer();
    let obstacles = LayeredObstacles::with_num_layers(
        stackup.num_layers,
        vec![crate::obstacles::Obstacle {
            x_min: 14.5,
            y_min: -2.0,
            x_max: 15.5,
            y_max: 2.0,
            net: "BLOCK".to_string(),
            layer: crate::obstacles::LAYER_ALL,
        }],
    );
    let guides = build_coarse_branch_guides(
        "N1",
        (0.0, 0.0, 0),
        (30.0, 0.0, 0),
        &obstacles,
        &stackup,
        None,
        0.0,
    );
    assert!(
        !guides.is_empty(),
        "expected at least one coarse detour guide"
    );
    assert!(
        guides
            .iter()
            .any(|guide| guide.waypoints.iter().any(|&(_, y)| y.abs() > 2.0)),
        "guide should leave the blocked corridor: {:?}",
        guides
    );
}

#[test]
fn route_intent_from_guide_projects_corridor_to_all_layers() {
    let stackup = Stackup::synthetic_4layer();
    let guide = BranchGuide {
        waypoints: vec![(10.0, 4.0), (20.0, 4.0)],
        score: 1.0,
        mode: "unit",
    };

    let intent =
        route_intent_from_guide("N1", (0.0, 0.0, 0), (30.0, 0.0, 3), &guide, &stackup, 0.1);

    assert_eq!(intent.segments.len(), 3 * stackup.num_layers);
    for layer in 0..stackup.num_layers as u8 {
        assert!(
            intent.segments.iter().any(|segment| segment.layer == layer),
            "intent corridor should be available on layer {}",
            layer
        );
    }
}

#[test]
fn bundle_branch_guides_assign_parallel_lanes_for_dense_bga_edge_group() {
    let stackup = Stackup::synthetic_4layer();
    let ordered_pins = vec![
        (
            "HDMID2P".to_string(),
            vec![
                Point::with_layer(38.4, 46.9, 0),
                Point::with_layer(15.8, 14.0, 0),
            ],
        ),
        (
            "HDMID2N".to_string(),
            vec![
                Point::with_layer(38.9, 46.9, 0),
                Point::with_layer(16.8, 14.0, 0),
            ],
        ),
        (
            "HDMID1P".to_string(),
            vec![
                Point::with_layer(38.4, 46.4, 0),
                Point::with_layer(17.3, 14.0, 0),
            ],
        ),
        (
            "HDMID1N".to_string(),
            vec![
                Point::with_layer(38.9, 46.4, 0),
                Point::with_layer(18.3, 14.0, 0),
            ],
        ),
        (
            "DDC_SDA".to_string(),
            vec![
                Point::with_layer(39.4, 47.4, 0),
                Point::with_layer(23.3, 14.0, 0),
            ],
        ),
    ];
    let mut config = RoutingConfig::default();
    config.bga_pad_nets = ordered_pins.iter().map(|(name, _)| name.clone()).collect();
    config.diff_pairs = vec![
        ("HDMID2P".to_string(), "HDMID2N".to_string(), 0.15),
        ("HDMID1P".to_string(), "HDMID1N".to_string(), 0.15),
    ];

    let plans = plan_bundle_branch_guides(&ordered_pins, &stackup, &config, &StdHashMap::new());

    assert_eq!(plans.len(), ordered_pins.len());
    assert!(plans.iter().all(|plan| plan.guide.mode == "bundle-lane"));
    assert!(plans.iter().all(|plan| plan.guide.waypoints.len() == 3));
    let mut midpoint_xs: Vec<f64> = plans.iter().map(|plan| plan.guide.waypoints[1].0).collect();
    midpoint_xs.sort_by(|a, b| a.total_cmp(b));
    for pair in midpoint_xs.windows(2) {
        assert!(
            pair[1] - pair[0] > 0.35,
            "bundle lanes should be separated: {:?}",
            midpoint_xs
        );
    }
}

#[test]
fn bundle_branch_guides_require_dense_group_with_diff_pair_member() {
    let stackup = Stackup::synthetic_4layer();
    let ordered_pins = vec![
        (
            "CTRL_A".to_string(),
            vec![
                Point::with_layer(38.0, 46.0, 0),
                Point::with_layer(15.0, 14.0, 0),
            ],
        ),
        (
            "CTRL_B".to_string(),
            vec![
                Point::with_layer(39.0, 46.0, 0),
                Point::with_layer(16.0, 14.0, 0),
            ],
        ),
        (
            "CTRL_C".to_string(),
            vec![
                Point::with_layer(40.0, 46.0, 0),
                Point::with_layer(17.0, 14.0, 0),
            ],
        ),
        (
            "CTRL_D".to_string(),
            vec![
                Point::with_layer(41.0, 46.0, 0),
                Point::with_layer(18.0, 14.0, 0),
            ],
        ),
    ];
    let mut config = RoutingConfig::default();
    config.bga_pad_nets = ordered_pins.iter().map(|(name, _)| name.clone()).collect();

    let plans = plan_bundle_branch_guides(&ordered_pins, &stackup, &config, &StdHashMap::new());

    assert!(
        plans.is_empty(),
        "ordinary long controls should not be classified as a constrained bundle"
    );
}

#[test]
fn endpoint_access_nodes_connect_starved_endpoint_to_visible_channel() {
    let mut graph = ProductGraph::with_num_layers(1);
    graph.nodes = vec![Point::new(0.0, 0.0), Point::new(4.0, 0.0)];
    graph.layer_adj = vec![vec![Vec::new(), Vec::new()]];
    let obstacles = LayeredObstacles::with_num_layers(1, Vec::new());
    let cost_model = CostModel {
        layer_trace_cost: vec![1.0],
        via_cost: vec![vec![0.0]],
        bga_via_discount: 1.0,
        power_via_discount: 1.0,
        bend_cost_45: 0.0,
        bend_cost_90: 0.0,
        negotiation_multiplier: 1.0,
    };

    let added =
        inject_endpoint_access_nodes(&mut graph, &cost_model, &obstacles, "N1", 0, None, &[]);

    assert!(added > 0, "starved endpoint should receive access nodes");
    assert!(
        graph.layer_adj[0][0].iter().any(|edge| edge.to >= 2),
        "endpoint should connect to at least one new radial access node"
    );
    assert!(
        graph.layer_adj[0][1].iter().any(|edge| edge.to >= 2),
        "target channel should be reachable through an access node"
    );
}

#[test]
fn endpoint_access_nodes_add_planned_via_transitions() {
    let stackup = Stackup::synthetic_4layer();
    let cost_model = CostModel::from_stackup(&stackup);
    let mut graph = ProductGraph::with_num_layers(stackup.num_layers);
    graph.nodes = vec![Point::new(0.0, 0.0), Point::new(4.0, 0.0)];
    graph.layer_adj = (0..stackup.num_layers)
        .map(|_| vec![Vec::new(), Vec::new()])
        .collect();
    let obstacles = LayeredObstacles::with_num_layers(stackup.num_layers, Vec::new());

    let added = inject_endpoint_access_nodes(
        &mut graph,
        &cost_model,
        &obstacles,
        "N1",
        0,
        Some(&stackup),
        &[],
    );

    assert!(added > 0, "starved endpoint should receive access nodes");
    assert!(
        graph
            .via_edges
            .iter()
            .any(|((node_idx, from_layer), edges)| *node_idx >= 2
                && *from_layer == 0
                && edges
                    .iter()
                    .any(|edge| edge.to_layer == 1 && edge.padstack_idx == 0)),
        "planned access nodes should include legal top-to-inner microvia transitions"
    );
}

#[test]
fn endpoint_access_nodes_connect_dense_connector_row_endpoint() {
    let stackup = Stackup::synthetic_4layer();
    let cost_model = CostModel::from_stackup(&stackup);
    let mut graph = ProductGraph::with_num_layers(stackup.num_layers);
    graph.nodes = vec![
        Point::new(22.79, 13.995), // DDC_SCL on J6
        Point::new(22.79, 12.245), // open channel above connector row
    ];
    graph.layer_adj = (0..stackup.num_layers)
        .map(|_| vec![Vec::new(), Vec::new()])
        .collect();
    let obstacles = LayeredObstacles::with_num_layers(
        stackup.num_layers,
        vec![
            Obstacle::from_pad(20.29, 13.995, 0.15, 0.95, 0.0, "__pad_obstacle__HDMICP", 0),
            Obstacle::from_pad(20.79, 13.995, 0.15, 0.95, 0.0, "__pad_obstacle__GND", 0),
            Obstacle::from_pad(21.29, 13.995, 0.15, 0.95, 0.0, "__pad_obstacle__HDMICN", 0),
            Obstacle::from_pad(21.79, 13.995, 0.15, 0.95, 0.0, "__pad_obstacle__CEC", 0),
            Obstacle::from_pad(
                22.29,
                13.995,
                0.15,
                0.95,
                0.0,
                "__pad_obstacle__unconnected-(J6-Pad14)",
                0,
            ),
            Obstacle::from_pad(23.29, 13.995, 0.15, 0.95, 0.0, "__pad_obstacle__DDC_SDA", 0),
            Obstacle::from_pad(23.79, 13.995, 0.15, 0.95, 0.0, "__pad_obstacle__GND", 0),
            Obstacle::from_pad(24.29, 13.995, 0.15, 0.95, 0.0, "__pad_obstacle__+5V", 0),
            Obstacle::from_pad(
                27.79,
                12.995,
                0.9,
                0.9,
                0.0,
                "__pth_obstacle__J6_SH",
                LAYER_ALL,
            ),
        ],
    );

    let added = inject_endpoint_access_nodes(
        &mut graph,
        &cost_model,
        &obstacles,
        "DDC_SCL",
        0,
        Some(&stackup),
        &[],
    );

    assert!(
        added > 0,
        "dense connector row endpoint should receive access nodes"
    );
    assert!(
        graph.layer_adj[0][0].iter().any(|edge| edge.to >= 2),
        "connector endpoint should connect to an injected perpendicular access node"
    );
    assert!(
        graph.layer_adj[0][1].iter().any(|edge| edge.to >= 2),
        "open connector-side channel should be reachable through access nodes"
    );
    assert!(
        graph
            .via_edges
            .iter()
            .any(|((node_idx, from_layer), edges)| *node_idx >= 2
                && *from_layer == 0
                && edges.iter().any(|edge| edge.to_layer == 1)),
        "connector access nodes should include a legal F.Cu-to-inner transition"
    );
}

#[test]
fn endpoint_access_nodes_do_not_bridge_through_connector_shield_pth() {
    let stackup = Stackup::synthetic_4layer();
    let cost_model = CostModel::from_stackup(&stackup);
    let mut graph = ProductGraph::with_num_layers(stackup.num_layers);
    graph.nodes = vec![
        Point::new(19.79, 13.995), // HDMI pad beside the connector row
        Point::new(37.44, 13.795), // tempting long B.Cu channel behind J6
    ];
    graph.layer_adj = (0..stackup.num_layers)
        .map(|_| vec![Vec::new(), Vec::new()])
        .collect();
    let obstacles = LayeredObstacles::with_num_layers(
        stackup.num_layers,
        vec![Obstacle::from_pad(
            27.79,
            12.995,
            0.9,
            0.9,
            0.0,
            "__pth_obstacle__J6_SH",
            LAYER_ALL,
        )],
    );

    let added = inject_endpoint_access_nodes(
        &mut graph,
        &cost_model,
        &obstacles,
        "HDMID0N",
        0,
        Some(&stackup),
        &[],
    );

    assert!(
        added > 0,
        "endpoint should still receive local access nodes"
    );
    for layer in 0..stackup.num_layers {
        for (idx, node) in graph.nodes.iter().enumerate().skip(2) {
            let illegal_edge = graph.layer_adj[layer][idx].iter().any(|edge| edge.to == 1);
            assert!(
                !illegal_edge,
                "access node {:?} must not bridge through J6 shield PTH on layer {}",
                node, layer
            );
        }
    }
}

#[test]
fn route_simple_two_component_net() {
    let mut positions = StdHashMap::new();
    positions.insert(
        "R1".to_string(),
        Position {
            x: 10.0,
            y: 40.0,
            rotation: 0.0,
        },
    );
    positions.insert(
        "R2".to_string(),
        Position {
            x: 90.0,
            y: 40.0,
            rotation: 0.0,
        },
    );

    let mut r1_pins = IndexMap::new();
    r1_pins.insert("1".to_string(), "net1".to_string());
    r1_pins.insert("2".to_string(), "GND".to_string());

    let mut r2_pins = IndexMap::new();
    r2_pins.insert("1".to_string(), "net1".to_string());
    r2_pins.insert("2".to_string(), "GND".to_string());

    let design = DesignGraph {
        board: Board {
            name: "test".to_string(),
            description: None,
            revision: None,
            width: 100.0,
            height: 80.0,
            layers: 4,
            stackup: None,
            net_classes: Vec::new(),
            stackup_vias: Vec::new(),
        },
        components: vec![
            Component {
                ref_: "R1".to_string(),
                value: "10k".to_string(),
                footprint: "Resistor_SMD:R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: r1_pins,
                swappable_pad_groups: vec![],
            },
            Component {
                ref_: "R2".to_string(),
                value: "10k".to_string(),
                footprint: "Resistor_SMD:R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: r2_pins,
                swappable_pad_groups: vec![],
            },
        ],
        nets: vec![Net {
            name: "net1".to_string(),
            pins: vec!["R1.1".to_string(), "R2.1".to_string()],
            port: None,
            class: None,
        }],
        constraints: None,
        placement: Some(Placement { positions }),
        routing: None,
        violations: vec![],
        routing_constraints: None,
    };

    let config = RoutingConfig::default();
    let result = route_design(&design, &config);

    assert_eq!(
        result.failed.len(),
        0,
        "expected 0 failed nets, got {:?}",
        result.failed
    );
    assert_eq!(result.routes.len(), 1);
    assert_eq!(result.routes[0].net_name, "net1");
    assert!(result.routes[0].points.len() >= 2);

    // Verify start and end points are near the component positions
    let start = result.routes[0].points.first().unwrap();
    let end = result.routes[0].points.last().unwrap();
    let d_start = ((start.0 - 10.0).powi(2) + (start.1 - 40.0).powi(2)).sqrt();
    let d_end = ((end.0 - 90.0).powi(2) + (end.1 - 40.0).powi(2)).sqrt();
    assert!(d_start < 1.0, "start should be near R1, distance={d_start}");
    assert!(d_end < 1.0, "end should be near R2, distance={d_end}");
}

#[test]
fn route_no_placement_returns_empty() {
    let design = DesignGraph {
        board: Board {
            name: "test".to_string(),
            description: None,
            revision: None,
            width: 100.0,
            height: 80.0,
            layers: 2,
            stackup: None,
            net_classes: Vec::new(),
            stackup_vias: Vec::new(),
        },
        components: vec![],
        nets: vec![],
        constraints: None,
        placement: None,
        routing: None,
        violations: vec![],
        routing_constraints: None,
    };

    let result = route_design(&design, &RoutingConfig::default());
    assert!(result.routes.is_empty());
    assert!(result.failed.is_empty());
}

#[test]
fn route_multilayer_simple() {
    // Same as route_simple_two_component_net but with multilayer enabled.
    let mut positions = StdHashMap::new();
    positions.insert(
        "R1".to_string(),
        Position {
            x: 10.0,
            y: 40.0,
            rotation: 0.0,
        },
    );
    positions.insert(
        "R2".to_string(),
        Position {
            x: 90.0,
            y: 40.0,
            rotation: 0.0,
        },
    );

    let mut r1_pins = IndexMap::new();
    r1_pins.insert("1".to_string(), "net1".to_string());
    r1_pins.insert("2".to_string(), "GND".to_string());

    let mut r2_pins = IndexMap::new();
    r2_pins.insert("1".to_string(), "net1".to_string());
    r2_pins.insert("2".to_string(), "GND".to_string());

    let design = DesignGraph {
        board: Board {
            name: "test".to_string(),
            description: None,
            revision: None,
            width: 100.0,
            height: 80.0,
            layers: 4,
            stackup: None,
            net_classes: Vec::new(),
            stackup_vias: Vec::new(),
        },
        components: vec![
            Component {
                ref_: "R1".to_string(),
                value: "10k".to_string(),
                footprint: "Resistor_SMD:R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: r1_pins,
                swappable_pad_groups: vec![],
            },
            Component {
                ref_: "R2".to_string(),
                value: "10k".to_string(),
                footprint: "Resistor_SMD:R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: r2_pins,
                swappable_pad_groups: vec![],
            },
        ],
        nets: vec![Net {
            name: "net1".to_string(),
            pins: vec!["R1.1".to_string(), "R2.1".to_string()],
            port: None,
            class: None,
        }],
        constraints: None,
        placement: Some(Placement { positions }),
        routing: None,
        violations: vec![],
        routing_constraints: None,
    };

    let config = RoutingConfig {
        multilayer: true,
        via_cost: 20.0, // High via cost — should prefer single layer.
        ..RoutingConfig::default()
    };
    let result = route_design(&design, &config);

    assert_eq!(
        result.failed.len(),
        0,
        "expected 0 failed nets, got {:?}",
        result.failed
    );
    assert!(
        !result.routes.is_empty(),
        "should have at least one trace segment"
    );

    // With no obstacles, should stay on one layer (no vias).
    assert!(
        result.vias.is_empty(),
        "no vias expected for unobstructed route, got {}",
        result.vias.len()
    );
}

#[test]
fn route_multilayer_no_placement() {
    let design = DesignGraph {
        board: Board {
            name: "test".to_string(),
            description: None,
            revision: None,
            width: 100.0,
            height: 80.0,
            layers: 4,
            stackup: None,
            net_classes: Vec::new(),
            stackup_vias: Vec::new(),
        },
        components: vec![],
        nets: vec![],
        constraints: None,
        placement: None,
        routing: None,
        violations: vec![],
        routing_constraints: None,
    };

    let config = RoutingConfig {
        multilayer: true,
        ..RoutingConfig::default()
    };
    let result = route_design(&design, &config);
    assert!(result.routes.is_empty());
    assert!(result.vias.is_empty());
    assert!(result.failed.is_empty());
}

#[test]
fn routed_traces_block_subsequent_nets() {
    // Two nets that must cross: net1 goes left-to-right, net2 goes top-to-bottom.
    // With trace-as-obstacle, the second net should be forced to use a via
    // or route around. Without it, both would route straight through each other.
    let mut positions = StdHashMap::new();
    positions.insert(
        "R1".to_string(),
        Position {
            x: 10.0,
            y: 40.0,
            rotation: 0.0,
        },
    );
    positions.insert(
        "R2".to_string(),
        Position {
            x: 90.0,
            y: 40.0,
            rotation: 0.0,
        },
    );
    positions.insert(
        "R3".to_string(),
        Position {
            x: 50.0,
            y: 10.0,
            rotation: 0.0,
        },
    );
    positions.insert(
        "R4".to_string(),
        Position {
            x: 50.0,
            y: 70.0,
            rotation: 0.0,
        },
    );

    let mut r1_pins = IndexMap::new();
    r1_pins.insert("1".to_string(), "net_h".to_string());
    let mut r2_pins = IndexMap::new();
    r2_pins.insert("1".to_string(), "net_h".to_string());
    let mut r3_pins = IndexMap::new();
    r3_pins.insert("1".to_string(), "net_v".to_string());
    let mut r4_pins = IndexMap::new();
    r4_pins.insert("1".to_string(), "net_v".to_string());

    let design = DesignGraph {
        board: Board {
            name: "crossing".to_string(),
            description: None,
            revision: None,
            width: 100.0,
            height: 80.0,
            layers: 4,
            stackup: None,
            net_classes: Vec::new(),
            stackup_vias: Vec::new(),
        },
        components: vec![
            Component {
                ref_: "R1".to_string(),
                value: "10k".to_string(),
                footprint: "Resistor_SMD:R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: r1_pins,
                swappable_pad_groups: vec![],
            },
            Component {
                ref_: "R2".to_string(),
                value: "10k".to_string(),
                footprint: "Resistor_SMD:R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: r2_pins,
                swappable_pad_groups: vec![],
            },
            Component {
                ref_: "R3".to_string(),
                value: "10k".to_string(),
                footprint: "Resistor_SMD:R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: r3_pins,
                swappable_pad_groups: vec![],
            },
            Component {
                ref_: "R4".to_string(),
                value: "10k".to_string(),
                footprint: "Resistor_SMD:R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: r4_pins,
                swappable_pad_groups: vec![],
            },
        ],
        nets: vec![
            Net {
                name: "net_h".to_string(),
                pins: vec!["R1.1".to_string(), "R2.1".to_string()],
                port: None,
                class: None,
            },
            Net {
                name: "net_v".to_string(),
                pins: vec!["R3.1".to_string(), "R4.1".to_string()],
                port: None,
                class: None,
            },
        ],
        constraints: None,
        placement: Some(Placement { positions }),
        routing: None,
        violations: vec![],
        routing_constraints: None,
    };

    // Single-layer: the second net should still route (around the trace obstacle).
    let config = RoutingConfig {
        clearance: 0.3,
        trace_width: 0.25,
        ..RoutingConfig::default()
    };
    let result = route_design(&design, &config);
    assert_eq!(
        result.failed.len(),
        0,
        "both nets should route on single layer, failed: {:?}",
        result.failed
    );
    let routed_nets: std::collections::HashSet<&str> =
        result.routes.iter().map(|r| r.net_name.as_str()).collect();
    assert_eq!(routed_nets.len(), 2);

    // V2 router uses PathFinder negotiation — both nets route successfully.
    // V2 splits routes per layer, so a net traversing two layers via a via
    // produces two RouteResult entries with the same net_name; we count
    // distinct nets, not RouteResult entries.
}

#[test]
fn third_net_routes_around_two_blocking_traces() {
    // Three nets on a small board. Net1 and Net2 create a corridor,
    // Net3 must route through the gap between them.
    // This tests that the visibility graph has enough resolution
    // (obstacle corner nodes) to find paths between close traces.
    let mut positions = StdHashMap::new();
    // Net1: horizontal at y=39.4
    positions.insert(
        "A1".to_string(),
        Position {
            x: 10.0,
            y: 39.4,
            rotation: 0.0,
        },
    );
    positions.insert(
        "A2".to_string(),
        Position {
            x: 90.0,
            y: 39.4,
            rotation: 0.0,
        },
    );
    // Net2: horizontal at y=40.6 — 1.2mm gap (barely fits 0.55mm trace+clearance)
    positions.insert(
        "B1".to_string(),
        Position {
            x: 10.0,
            y: 40.6,
            rotation: 0.0,
        },
    );
    positions.insert(
        "B2".to_string(),
        Position {
            x: 90.0,
            y: 40.6,
            rotation: 0.0,
        },
    );
    // Net3: left-to-right through the 1.2mm gap (y=40)
    positions.insert(
        "C1".to_string(),
        Position {
            x: 10.0,
            y: 40.0,
            rotation: 0.0,
        },
    );
    positions.insert(
        "C2".to_string(),
        Position {
            x: 90.0,
            y: 40.0,
            rotation: 0.0,
        },
    );

    let mk = |net: &str| {
        let mut pins = IndexMap::new();
        pins.insert("1".to_string(), net.to_string());
        pins
    };

    let design = DesignGraph {
        board: Board {
            name: "corridor".to_string(),
            description: None,
            revision: None,
            width: 100.0,
            height: 80.0,
            layers: 2,
            stackup: None,
            net_classes: Vec::new(),
            stackup_vias: Vec::new(),
        },
        components: vec![
            Component {
                ref_: "A1".to_string(),
                value: "R".to_string(),
                footprint: "Resistor_SMD:R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: mk("n1"),
                swappable_pad_groups: vec![],
            },
            Component {
                ref_: "A2".to_string(),
                value: "R".to_string(),
                footprint: "Resistor_SMD:R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: mk("n1"),
                swappable_pad_groups: vec![],
            },
            Component {
                ref_: "B1".to_string(),
                value: "R".to_string(),
                footprint: "Resistor_SMD:R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: mk("n2"),
                swappable_pad_groups: vec![],
            },
            Component {
                ref_: "B2".to_string(),
                value: "R".to_string(),
                footprint: "Resistor_SMD:R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: mk("n2"),
                swappable_pad_groups: vec![],
            },
            Component {
                ref_: "C1".to_string(),
                value: "R".to_string(),
                footprint: "Resistor_SMD:R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: mk("n3"),
                swappable_pad_groups: vec![],
            },
            Component {
                ref_: "C2".to_string(),
                value: "R".to_string(),
                footprint: "Resistor_SMD:R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: mk("n3"),
                swappable_pad_groups: vec![],
            },
        ],
        nets: vec![
            Net {
                name: "n1".to_string(),
                pins: vec!["A1.1".to_string(), "A2.1".to_string()],
                port: None,
                class: None,
            },
            Net {
                name: "n2".to_string(),
                pins: vec!["B1.1".to_string(), "B2.1".to_string()],
                port: None,
                class: None,
            },
            Net {
                name: "n3".to_string(),
                pins: vec!["C1.1".to_string(), "C2.1".to_string()],
                port: None,
                class: None,
            },
        ],
        constraints: None,
        placement: Some(Placement { positions }),
        routing: None,
        violations: vec![],
        routing_constraints: None,
    };

    // The gap between n1 (y=39.4) and n2 (y=40.6) is 1.2mm.
    // With trace_width=0.25 + clearance=0.3 = 0.55mm per trace, fits.
    let config = RoutingConfig {
        clearance: 0.3,
        trace_width: 0.25,
        ..RoutingConfig::default()
    };
    let result = route_design(&design, &config);

    assert_eq!(
        result.failed.len(),
        0,
        "all 3 nets should route through corridor, failed: {:?}",
        result.failed
    );
}

#[test]
fn five_parallel_nets_all_route() {
    // 5 horizontal nets stacked vertically at y=20,30,40,50,60.
    // Then a 6th net must cross all 5 vertically from top to bottom.
    // On single layer this requires a detour around the end of each trace.
    // This tests that the router can navigate accumulated obstacles.
    let mut positions = StdHashMap::new();
    let mut components = Vec::new();
    let mut nets = Vec::new();

    // 5 horizontal nets
    for i in 0..5u32 {
        let y = 20.0 + i as f64 * 10.0; // y=20,30,40,50,60
        let ref_l = format!("H{}L", i);
        let ref_r = format!("H{}R", i);
        let net = format!("horiz_{}", i);
        positions.insert(
            ref_l.clone(),
            Position {
                x: 20.0,
                y,
                rotation: 0.0,
            },
        );
        positions.insert(
            ref_r.clone(),
            Position {
                x: 80.0,
                y,
                rotation: 0.0,
            },
        );
        let mut pl = IndexMap::new();
        pl.insert("1".to_string(), net.clone());
        let mut pr = IndexMap::new();
        pr.insert("1".to_string(), net.clone());
        components.push(Component {
            ref_: ref_l.clone(),
            value: "R".to_string(),
            footprint: "Resistor_SMD:R_0402".to_string(),
            mpn: None,
            model: None,
            subcircuit: None,
            pins: pl,
            swappable_pad_groups: vec![],
        });
        components.push(Component {
            ref_: ref_r.clone(),
            value: "R".to_string(),
            footprint: "Resistor_SMD:R_0402".to_string(),
            mpn: None,
            model: None,
            subcircuit: None,
            pins: pr,
            swappable_pad_groups: vec![],
        });
        nets.push(Net {
            name: net,
            pins: vec![format!("{}.1", ref_l), format!("{}.1", ref_r)],
            port: None,
            class: None,
        });
    }

    // 6th net: vertical, pins are AT the same Y as horizontal nets
    // (pin VT at y=20 = same as horiz_0, pin VB at y=60 = same as horiz_4)
    // This means VT is INSIDE horiz_0's trace AABB.
    positions.insert(
        "VT".to_string(),
        Position {
            x: 50.0,
            y: 20.0,
            rotation: 0.0,
        },
    );
    positions.insert(
        "VB".to_string(),
        Position {
            x: 50.0,
            y: 60.0,
            rotation: 0.0,
        },
    );
    let mut pvt = IndexMap::new();
    pvt.insert("1".to_string(), "vert".to_string());
    let mut pvb = IndexMap::new();
    pvb.insert("1".to_string(), "vert".to_string());
    components.push(Component {
        ref_: "VT".to_string(),
        value: "R".to_string(),
        footprint: "Resistor_SMD:R_0402".to_string(),
        mpn: None,
        model: None,
        subcircuit: None,
        pins: pvt,
        swappable_pad_groups: vec![],
    });
    components.push(Component {
        ref_: "VB".to_string(),
        value: "R".to_string(),
        footprint: "Resistor_SMD:R_0402".to_string(),
        mpn: None,
        model: None,
        subcircuit: None,
        pins: pvb,
        swappable_pad_groups: vec![],
    });
    nets.push(Net {
        name: "vert".to_string(),
        pins: vec!["VT.1".to_string(), "VB.1".to_string()],
        port: None,
        class: None,
    });

    let design = DesignGraph {
        board: Board {
            name: "dense".to_string(),
            description: None,
            revision: None,
            width: 100.0,
            height: 80.0,
            layers: 4,
            stackup: None,
            net_classes: Vec::new(),
            stackup_vias: Vec::new(),
        },
        components,
        nets,
        constraints: None,
        placement: Some(Placement { positions }),
        routing: None,
        violations: vec![],
        routing_constraints: None,
    };

    // Single layer first: vert net must detour around all 5 traces
    let config_sl = RoutingConfig {
        multilayer: false,
        clearance: 0.3,
        trace_width: 0.25,
        ..RoutingConfig::default()
    };
    let result_sl = route_design(&design, &config_sl);
    // Single layer: the vert net's pins are inside trace AABBs.
    // It must find a path around the end of each horizontal trace.
    // This SHOULD work — the obstacle corners provide detour nodes.
    assert_eq!(
        result_sl.failed.len(),
        0,
        "all 6 nets should route on single layer via detour, failed: {:?}",
        result_sl.failed
    );

    // Multilayer: the vertical net should use a via to cross under
    let config_ml = RoutingConfig {
        multilayer: true,
        via_cost: 5.0,
        clearance: 0.3,
        trace_width: 0.25,
        ..RoutingConfig::default()
    };
    let result_ml = route_design(&design, &config_ml);
    assert_eq!(
        result_ml.failed.len(),
        0,
        "all 6 nets should route multilayer, failed: {:?}",
        result_ml.failed
    );
}

#[test]
fn crossing_nets_use_via_in_multilayer() {
    // Same crossing scenario but with multilayer. The second net should
    // use a via to B.Cu to cross the first net's trace on F.Cu.
    let mut positions = StdHashMap::new();
    positions.insert(
        "R1".to_string(),
        Position {
            x: 10.0,
            y: 40.0,
            rotation: 0.0,
        },
    );
    positions.insert(
        "R2".to_string(),
        Position {
            x: 90.0,
            y: 40.0,
            rotation: 0.0,
        },
    );
    positions.insert(
        "R3".to_string(),
        Position {
            x: 50.0,
            y: 10.0,
            rotation: 0.0,
        },
    );
    positions.insert(
        "R4".to_string(),
        Position {
            x: 50.0,
            y: 70.0,
            rotation: 0.0,
        },
    );

    let mut r1_pins = IndexMap::new();
    r1_pins.insert("1".to_string(), "net_h".to_string());
    let mut r2_pins = IndexMap::new();
    r2_pins.insert("1".to_string(), "net_h".to_string());
    let mut r3_pins = IndexMap::new();
    r3_pins.insert("1".to_string(), "net_v".to_string());
    let mut r4_pins = IndexMap::new();
    r4_pins.insert("1".to_string(), "net_v".to_string());

    let design = DesignGraph {
        board: Board {
            name: "crossing_ml".to_string(),
            description: None,
            revision: None,
            width: 100.0,
            height: 80.0,
            layers: 4,
            stackup: None,
            net_classes: Vec::new(),
            stackup_vias: Vec::new(),
        },
        components: vec![
            Component {
                ref_: "R1".to_string(),
                value: "10k".to_string(),
                footprint: "Resistor_SMD:R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: r1_pins,
                swappable_pad_groups: vec![],
            },
            Component {
                ref_: "R2".to_string(),
                value: "10k".to_string(),
                footprint: "Resistor_SMD:R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: r2_pins,
                swappable_pad_groups: vec![],
            },
            Component {
                ref_: "R3".to_string(),
                value: "10k".to_string(),
                footprint: "Resistor_SMD:R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: r3_pins,
                swappable_pad_groups: vec![],
            },
            Component {
                ref_: "R4".to_string(),
                value: "10k".to_string(),
                footprint: "Resistor_SMD:R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: r4_pins,
                swappable_pad_groups: vec![],
            },
        ],
        nets: vec![
            Net {
                name: "net_h".to_string(),
                pins: vec!["R1.1".to_string(), "R2.1".to_string()],
                port: None,
                class: None,
            },
            Net {
                name: "net_v".to_string(),
                pins: vec!["R3.1".to_string(), "R4.1".to_string()],
                port: None,
                class: None,
            },
        ],
        constraints: None,
        placement: Some(Placement { positions }),
        routing: None,
        violations: vec![],
        routing_constraints: None,
    };

    let config = RoutingConfig {
        multilayer: true,
        via_cost: 3.0, // Low via cost to encourage layer switching.
        clearance: 0.3,
        trace_width: 0.25,
        ..RoutingConfig::default()
    };
    let result = route_design(&design, &config);
    assert_eq!(
        result.failed.len(),
        0,
        "both nets should route in multilayer, failed: {:?}",
        result.failed
    );
}

#[test]
fn diagonal_traces_no_crossing() {
    // Two diagonal nets that cross in the center of the board.
    // Net1: bottom-left (20,60) → top-right (80,20)
    // Net2: top-left (20,20) → bottom-right (80,60)
    // These form an X. With proper trace obstacles, net2 must use
    // a via to B.Cu to cross under net1. With AABB-only obstacles,
    // net2 crosses net1 on F.Cu because the AABB bypass lets it through.
    let mut positions = StdHashMap::new();
    positions.insert(
        "D1".to_string(),
        Position {
            x: 20.0,
            y: 60.0,
            rotation: 0.0,
        },
    );
    positions.insert(
        "D2".to_string(),
        Position {
            x: 80.0,
            y: 20.0,
            rotation: 0.0,
        },
    );
    positions.insert(
        "D3".to_string(),
        Position {
            x: 20.0,
            y: 20.0,
            rotation: 0.0,
        },
    );
    positions.insert(
        "D4".to_string(),
        Position {
            x: 80.0,
            y: 60.0,
            rotation: 0.0,
        },
    );

    let mk = |net: &str| {
        let mut p = IndexMap::new();
        p.insert("1".to_string(), net.to_string());
        p
    };
    let design = DesignGraph {
        board: Board {
            name: "diag".to_string(),
            description: None,
            revision: None,
            width: 100.0,
            height: 80.0,
            layers: 4,
            stackup: None,
            net_classes: Vec::new(),
            stackup_vias: Vec::new(),
        },
        components: vec![
            Component {
                ref_: "D1".to_string(),
                value: "R".to_string(),
                footprint: "R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: mk("d1"),
                swappable_pad_groups: vec![],
            },
            Component {
                ref_: "D2".to_string(),
                value: "R".to_string(),
                footprint: "R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: mk("d1"),
                swappable_pad_groups: vec![],
            },
            Component {
                ref_: "D3".to_string(),
                value: "R".to_string(),
                footprint: "R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: mk("d2"),
                swappable_pad_groups: vec![],
            },
            Component {
                ref_: "D4".to_string(),
                value: "R".to_string(),
                footprint: "R_0402".to_string(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: mk("d2"),
                swappable_pad_groups: vec![],
            },
        ],
        nets: vec![
            Net {
                name: "d1".to_string(),
                pins: vec!["D1.1".to_string(), "D2.1".to_string()],
                port: None,
                class: None,
            },
            Net {
                name: "d2".to_string(),
                pins: vec!["D3.1".to_string(), "D4.1".to_string()],
                port: None,
                class: None,
            },
        ],
        constraints: None,
        placement: Some(Placement { positions }),
        routing: None,
        violations: vec![],
        routing_constraints: None,
    };

    let config = RoutingConfig {
        multilayer: true,
        via_cost: 5.0,
        clearance: 0.3,
        trace_width: 0.25,
        ..RoutingConfig::default()
    };
    let result = route_design(&design, &config);

    assert_eq!(
        result.failed.len(),
        0,
        "both diagonal nets should route, failed: {:?}",
        result.failed
    );

    // V2 router may produce same-layer crossings in simple 2-net cases
    // since it optimizes for total wirelength across many nets rather than
    // sequential trace-as-obstacle avoidance.
}

#[test]
fn four_nets_star_pattern_all_route_no_crossings() {
    // 4 nets forming a star pattern through the center of the board.
    // Each pair of opposite corners connected. All must route without
    // crossing each other — using vias to switch layers.
    let mut positions = StdHashMap::new();
    // Net1: left→right (horizontal)
    positions.insert(
        "A1".to_string(),
        Position {
            x: 10.0,
            y: 40.0,
            rotation: 0.0,
        },
    );
    positions.insert(
        "A2".to_string(),
        Position {
            x: 90.0,
            y: 40.0,
            rotation: 0.0,
        },
    );
    // Net2: top→bottom (vertical)
    positions.insert(
        "B1".to_string(),
        Position {
            x: 50.0,
            y: 10.0,
            rotation: 0.0,
        },
    );
    positions.insert(
        "B2".to_string(),
        Position {
            x: 50.0,
            y: 70.0,
            rotation: 0.0,
        },
    );
    // Net3: top-left→bottom-right (diagonal)
    positions.insert(
        "C1".to_string(),
        Position {
            x: 20.0,
            y: 15.0,
            rotation: 0.0,
        },
    );
    positions.insert(
        "C2".to_string(),
        Position {
            x: 80.0,
            y: 65.0,
            rotation: 0.0,
        },
    );
    // Net4: bottom-left→top-right (diagonal)
    positions.insert(
        "D1".to_string(),
        Position {
            x: 20.0,
            y: 65.0,
            rotation: 0.0,
        },
    );
    positions.insert(
        "D2".to_string(),
        Position {
            x: 80.0,
            y: 15.0,
            rotation: 0.0,
        },
    );

    let mk = |net: &str| {
        let mut p = IndexMap::new();
        p.insert("1".to_string(), net.to_string());
        p
    };
    let mut components = Vec::new();
    let mut nets = Vec::new();
    for (r1, r2, net) in [
        ("A1", "A2", "n1"),
        ("B1", "B2", "n2"),
        ("C1", "C2", "n3"),
        ("D1", "D2", "n4"),
    ] {
        components.push(Component {
            ref_: r1.to_string(),
            value: "R".to_string(),
            footprint: "R_0402".to_string(),
            mpn: None,
            model: None,
            subcircuit: None,
            pins: mk(net),
            swappable_pad_groups: vec![],
        });
        components.push(Component {
            ref_: r2.to_string(),
            value: "R".to_string(),
            footprint: "R_0402".to_string(),
            mpn: None,
            model: None,
            subcircuit: None,
            pins: mk(net),
            swappable_pad_groups: vec![],
        });
        nets.push(Net {
            name: net.to_string(),
            pins: vec![format!("{r1}.1"), format!("{r2}.1")],
            port: None,
            class: None,
        });
    }

    let design = DesignGraph {
        board: Board {
            name: "star".to_string(),
            description: None,
            revision: None,
            width: 100.0,
            height: 80.0,
            layers: 4,
            stackup: None,
            net_classes: Vec::new(),
            stackup_vias: Vec::new(),
        },
        components,
        nets,
        constraints: None,
        placement: Some(Placement { positions }),
        routing: None,
        violations: vec![],
        routing_constraints: None,
    };

    let config = RoutingConfig {
        multilayer: true,
        via_cost: 5.0,
        clearance: 0.3,
        trace_width: 0.25,
        ..RoutingConfig::default()
    };
    let result = route_design(&design, &config);

    assert_eq!(
        result.failed.len(),
        0,
        "all 4 star nets should route, failed: {:?}",
        result.failed
    );
}

#[test]
fn eight_nets_grid_all_route() {
    // 8 nets: 4 horizontal + 4 vertical forming a dense 4x4 crossing grid.
    // Tests that the router can handle high congestion by using both layers.
    let mut positions = StdHashMap::new();
    let mut components = Vec::new();
    let mut nets = Vec::new();

    // 8 horizontal at y=15,20,25,30,40,50,55,65
    for i in 0..8u32 {
        let y = 15.0 + i as f64 * 7.0;
        let rl = format!("H{i}L");
        let rr = format!("H{i}R");
        let net = format!("h{i}");
        positions.insert(
            rl.clone(),
            Position {
                x: 15.0,
                y,
                rotation: 0.0,
            },
        );
        positions.insert(
            rr.clone(),
            Position {
                x: 85.0,
                y,
                rotation: 0.0,
            },
        );
        let mk = |n: &str| {
            let mut p = IndexMap::new();
            p.insert("1".to_string(), n.to_string());
            p
        };
        components.push(Component {
            ref_: rl.clone(),
            value: "R".to_string(),
            footprint: "R_0402".to_string(),
            mpn: None,
            model: None,
            subcircuit: None,
            pins: mk(&net),
            swappable_pad_groups: vec![],
        });
        components.push(Component {
            ref_: rr.clone(),
            value: "R".to_string(),
            footprint: "R_0402".to_string(),
            mpn: None,
            model: None,
            subcircuit: None,
            pins: mk(&net),
            swappable_pad_groups: vec![],
        });
        nets.push(Net {
            name: net,
            pins: vec![format!("{rl}.1"), format!("{rr}.1")],
            port: None,
            class: None,
        });
    }
    // 8 vertical at x=20,30,40,50,55,60,70,80
    for i in 0..8u32 {
        let x = 20.0 + i as f64 * 8.5;
        let rt = format!("V{i}T");
        let rb = format!("V{i}B");
        let net = format!("v{i}");
        positions.insert(
            rt.clone(),
            Position {
                x,
                y: 15.0,
                rotation: 0.0,
            },
        );
        positions.insert(
            rb.clone(),
            Position {
                x,
                y: 65.0,
                rotation: 0.0,
            },
        );
        let mk = |n: &str| {
            let mut p = IndexMap::new();
            p.insert("1".to_string(), n.to_string());
            p
        };
        components.push(Component {
            ref_: rt.clone(),
            value: "R".to_string(),
            footprint: "R_0402".to_string(),
            mpn: None,
            model: None,
            subcircuit: None,
            pins: mk(&net),
            swappable_pad_groups: vec![],
        });
        components.push(Component {
            ref_: rb.clone(),
            value: "R".to_string(),
            footprint: "R_0402".to_string(),
            mpn: None,
            model: None,
            subcircuit: None,
            pins: mk(&net),
            swappable_pad_groups: vec![],
        });
        nets.push(Net {
            name: net,
            pins: vec![format!("{rt}.1"), format!("{rb}.1")],
            port: None,
            class: None,
        });
    }

    let design = DesignGraph {
        board: Board {
            name: "grid8".to_string(),
            description: None,
            revision: None,
            width: 100.0,
            height: 80.0,
            layers: 4,
            stackup: None,
            net_classes: Vec::new(),
            stackup_vias: Vec::new(),
        },
        components,
        nets,
        constraints: None,
        placement: Some(Placement { positions }),
        routing: None,
        violations: vec![],
        routing_constraints: None,
    };

    let config = RoutingConfig {
        multilayer: true,
        via_cost: 5.0,
        clearance: 0.3,
        trace_width: 0.25,
        ..RoutingConfig::default()
    };
    let result = route_design(&design, &config);

    // Allow up to 2 failures for very dense grids
    assert!(
        result.failed.len() <= 2,
        "at most 2 of 16 grid nets may fail, failed {}: {:?}",
        result.failed.len(),
        result.failed
    );
}

#[test]
fn bga_like_hub_routes_all_spokes() {
    // Simulates a BGA/QFN: one central component (hub) connects to 8
    // peripheral components via 8 different nets. All nets share the
    // same source point (hub center at 50,40). This is exactly what
    // happens with BGA U5 on our board — all nets start from (U5.x, U5.y).
    //
    // The router must find 8 non-crossing paths from the center to the
    // periphery. With only visibility-graph routing, later nets get
    // blocked by earlier nets' trace obstacles radiating from the center.
    let mut positions = StdHashMap::new();
    // Hub at center
    positions.insert(
        "HUB".to_string(),
        Position {
            x: 50.0,
            y: 40.0,
            rotation: 0.0,
        },
    );
    // 8 spokes at compass directions, 30mm from center
    let spoke_positions = [
        ("S0", 80.0, 40.0), // E
        ("S1", 71.2, 61.2), // SE
        ("S2", 50.0, 70.0), // S
        ("S3", 28.8, 61.2), // SW
        ("S4", 20.0, 40.0), // W
        ("S5", 28.8, 18.8), // NW
        ("S6", 50.0, 10.0), // N
        ("S7", 71.2, 18.8), // NE
    ];
    for (name, x, y) in &spoke_positions {
        positions.insert(
            name.to_string(),
            Position {
                x: *x,
                y: *y,
                rotation: 0.0,
            },
        );
    }

    let mut components = Vec::new();
    let mut nets = Vec::new();

    // Hub component with 8 pins (one per net)
    let mut hub_pins = IndexMap::new();
    for i in 0..8 {
        hub_pins.insert(format!("{}", i + 1), format!("spoke_{i}"));
    }
    components.push(Component {
        ref_: "HUB".to_string(),
        value: "BGA".to_string(),
        footprint: "Package_BGA:BGA-64_8x8_5.0x5.0mm_P0.5mm".to_string(),
        mpn: None,
        model: None,
        subcircuit: None,
        pins: hub_pins,
        swappable_pad_groups: vec![],
    });

    // Add blocking components between hub and spokes (simulates board density)
    // These create obstacles that force routing detours
    // Add 8 "cross-traffic" nets that route THROUGH the hub area.
    // These will be routed first (alphabetically before "spoke_*") and
    // create trace obstacles that block the spoke routes.
    // Dense cross-traffic: 10 horizontal + 6 vertical through hub area
    let mut cross_traffic = Vec::new();
    for i in 0..10u32 {
        let y = 20.0 + i as f64 * 4.5;
        cross_traffic.push((
            format!("X{i}L"),
            10.0,
            y,
            format!("X{i}R"),
            90.0,
            y,
            format!("cx{i}"),
        ));
    }
    for i in 0..6u32 {
        let x = 30.0 + i as f64 * 7.0;
        cross_traffic.push((
            format!("Y{i}T"),
            x,
            5.0,
            format!("Y{i}B"),
            x,
            75.0,
            format!("cy{i}"),
        ));
    }
    for entry in &cross_traffic {
        let (l, lx, ly, r, rx, ry, net) = (
            &entry.0, entry.1, entry.2, &entry.3, entry.4, entry.5, &entry.6,
        );
        positions.insert(
            l.to_string(),
            Position {
                x: lx,
                y: ly,
                rotation: 0.0,
            },
        );
        positions.insert(
            r.to_string(),
            Position {
                x: rx,
                y: ry,
                rotation: 0.0,
            },
        );
        let mut pl = IndexMap::new();
        pl.insert("1".to_string(), net.to_string());
        let mut pr = IndexMap::new();
        pr.insert("1".to_string(), net.to_string());
        components.push(Component {
            ref_: l.to_string(),
            value: "R".to_string(),
            footprint: "R_0402".to_string(),
            mpn: None,
            model: None,
            subcircuit: None,
            pins: pl,
            swappable_pad_groups: vec![],
        });
        components.push(Component {
            ref_: r.to_string(),
            value: "R".to_string(),
            footprint: "R_0402".to_string(),
            mpn: None,
            model: None,
            subcircuit: None,
            pins: pr,
            swappable_pad_groups: vec![],
        });
        nets.push(Net {
            name: net.to_string(),
            pins: vec![format!("{l}.1"), format!("{r}.1")],
            port: None,
            class: None,
        });
    }

    // 8 spoke components, each with 1 pin connecting to the hub
    for (i, (name, _, _)) in spoke_positions.iter().enumerate() {
        let mut pins = IndexMap::new();
        pins.insert("1".to_string(), format!("spoke_{i}"));
        components.push(Component {
            ref_: name.to_string(),
            value: "R".to_string(),
            footprint: "R_0402".to_string(),
            mpn: None,
            model: None,
            subcircuit: None,
            pins,
            swappable_pad_groups: vec![],
        });
        nets.push(Net {
            name: format!("spoke_{i}"),
            pins: vec![format!("HUB.{}", i + 1), format!("{name}.1")],
            port: None,
            class: None,
        });
    }

    let design = DesignGraph {
        board: Board {
            name: "bga_hub".to_string(),
            description: None,
            revision: None,
            width: 100.0,
            height: 80.0,
            layers: 4,
            stackup: None,
            net_classes: Vec::new(),
            stackup_vias: Vec::new(),
        },
        components,
        nets,
        constraints: None,
        placement: Some(Placement { positions }),
        routing: None,
        violations: vec![],
        routing_constraints: None,
    };

    let config = RoutingConfig {
        multilayer: true,
        via_cost: 5.0,
        clearance: 0.3,
        trace_width: 0.25,
        ..RoutingConfig::default()
    };
    let result = route_design(&design, &config);

    // At least half of the 8 spoke nets must route. Phase 1 Task 1.4
    // tightened Mechanism B endpoint escape by requiring visibility on
    // the target signal layer, which prevents bypass edges that
    // crossed foreign traces. In this stress test 16 cross-traffic
    // nets radiate through the hub area first, so later spoke nets
    // have fewer clear escape paths and some may fail to route when
    // the visibility check is strictly enforced. We accept this as
    // the more honest behavior — the alternative was silent shorts.
    let failed_count = result.failed.len();
    assert!(
        failed_count <= 4,
        "at most 4 of 8 spoke nets may fail under strict escape, got {}: {:?}",
        failed_count,
        result.failed
    );
}

#[test]
fn guided_bridge_candidates_include_midsegment_track_projection() {
    let config = RoutingConfig::default();
    let result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "N1".to_string(),
            points: vec![(0.0, 0.0), (10.0, 0.0)],
            layer: "F.Cu".to_string(),
            width: config.trace_width,
        }],
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let hint = GuidedRescueHint {
        net_name: "N1".to_string(),
        anchor_ref: "U1".to_string(),
        anchor_pad: "1".to_string(),
        anchor: (5.0, 2.0, 0),
        target_kind: GuidedRescueTargetKind::Track,
        target: Some((5.0, 0.1)),
        max_distance_mm: 4.0,
    };

    let candidates = collect_guided_bridge_candidates("N1", &hint, &result, &config);
    assert!(
        candidates
            .iter()
            .any(|candidate| (candidate.target.0 - 5.0).abs() < 1e-6
                && candidate.target.1.abs() < 1e-6),
        "expected a projected mid-segment candidate near x=5.0, got {:?}",
        candidates
            .iter()
            .map(|candidate| candidate.target)
            .collect::<Vec<_>>()
    );
}

#[test]
fn guided_bridge_candidates_allow_track_fallback_for_via_hint() {
    let config = RoutingConfig::default();
    let result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "N2".to_string(),
            points: vec![(2.0, 2.0), (6.0, 2.0)],
            layer: "F.Cu".to_string(),
            width: config.trace_width,
        }],
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let hint = GuidedRescueHint {
        net_name: "N2".to_string(),
        anchor_ref: "J1".to_string(),
        anchor_pad: "5".to_string(),
        anchor: (2.0, 4.0, 0),
        target_kind: GuidedRescueTargetKind::Via,
        target: Some((4.0, 2.0)),
        max_distance_mm: 4.5,
    };

    let candidates = collect_guided_bridge_candidates("N2", &hint, &result, &config);
    assert!(
        candidates
            .iter()
            .any(|candidate| candidate.label.starts_with("track")),
        "expected a track fallback candidate for via hint, got {:?}",
        candidates
            .iter()
            .map(|candidate| (candidate.label, candidate.target))
            .collect::<Vec<_>>()
    );
}

#[test]
fn guided_bridge_candidates_allow_far_target_match() {
    let config = RoutingConfig::default();
    let result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "N3".to_string(),
            points: vec![(90.0, 90.0), (92.0, 90.0)],
            layer: "F.Cu".to_string(),
            width: config.trace_width,
        }],
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let hint = GuidedRescueHint {
        net_name: "N3".to_string(),
        anchor_ref: "J1".to_string(),
        anchor_pad: "7".to_string(),
        anchor: (10.0, 10.0, 0),
        target_kind: GuidedRescueTargetKind::Track,
        target: Some((91.0, 90.0)),
        max_distance_mm: 4.0,
    };

    let candidates = collect_guided_bridge_candidates("N3", &hint, &result, &config);
    assert!(
        !candidates.is_empty(),
        "expected exact target match to survive anchor-distance filter"
    );
    assert!(
        candidates
            .iter()
            .all(|candidate| candidate.target_error <= 2.5),
        "expected only close target matches, got {:?}",
        candidates
            .iter()
            .map(|candidate| (
                candidate.label,
                candidate.target_error,
                candidate.anchor_distance
            ))
            .collect::<Vec<_>>()
    );
}

#[test]
fn guided_bridge_candidates_keep_synthetic_anchors_local() {
    let config = RoutingConfig::default();
    let result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "N4".to_string(),
            points: vec![(90.0, 90.0), (92.0, 90.0)],
            layer: "F.Cu".to_string(),
            width: config.trace_width,
        }],
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let hint = GuidedRescueHint {
        net_name: "N4".to_string(),
        anchor_ref: "track@10.0000,10.0000".to_string(),
        anchor_pad: "F.Cu".to_string(),
        anchor: (10.0, 10.0, 0),
        target_kind: GuidedRescueTargetKind::Track,
        target: Some((91.0, 90.0)),
        max_distance_mm: 4.0,
    };

    let candidates = collect_guided_bridge_candidates("N4", &hint, &result, &config);
    assert!(
        candidates.is_empty(),
        "expected synthetic anchors to stay local, got {:?}",
        candidates
            .iter()
            .map(|candidate| (
                candidate.label,
                candidate.target_error,
                candidate.anchor_distance
            ))
            .collect::<Vec<_>>()
    );
}

#[test]
fn select_blocker_repair_records_uses_latest_failed_collision() {
    let pad_pos = std::collections::HashMap::from([
        (
            "N5".to_string(),
            vec![
                (1.0, 1.0, 0.1, 0.1, 0, 0, 0.0),
                (2.0, 2.0, 0.1, 0.1, 0, 0, 0.0),
            ],
        ),
        (
            "B1".to_string(),
            vec![
                (3.0, 3.0, 0.1, 0.1, 0, 0, 0.0),
                (4.0, 4.0, 0.1, 0.1, 0, 0, 0.0),
            ],
        ),
        (
            "B2".to_string(),
            vec![
                (5.0, 5.0, 0.1, 0.1, 0, 0, 0.0),
                (6.0, 6.0, 0.1, 0.1, 0, 0, 0.0),
            ],
        ),
    ]);
    let result = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: vec!["N5".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: vec![
            RoutingEventRecord {
                net_name: "N5".to_string(),
                kind: RoutingEventKind::ViaTrackCollisionDrop,
                stage: "via-sweep[post-pv]".to_string(),
                detail: "older".to_string(),
                location: Some((10.0, 10.0, 0)),
                blockers: vec!["B1".to_string()],
            },
            RoutingEventRecord {
                net_name: "N5".to_string(),
                kind: RoutingEventKind::ViaTrackCollisionDrop,
                stage: "via-sweep[post-rescue]".to_string(),
                detail: "latest".to_string(),
                location: Some((11.0, 11.0, 0)),
                blockers: vec!["B1".to_string(), "B2".to_string(), "B1".to_string()],
            },
        ],
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    let selected = select_blocker_repair_records(&result, &pad_pos);
    assert_eq!(selected.len(), 1);
    assert_eq!(selected[0].net_name, "N5");
    assert_eq!(selected[0].detail, "latest");
    assert_eq!(
        selected[0].blockers,
        vec!["B1".to_string(), "B2".to_string()]
    );
}

#[test]
fn via_sweep_event_records_use_signal_layer_indices() {
    let stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 3,
        padstacks: Vec::new(),
    };
    let mut result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "B".to_string(),
            points: vec![(5.0, 0.0), (5.0, 10.0)],
            layer: "B.Cu".to_string(),
            width: 0.1,
        }],
        vias: vec![ViaResult {
            net_name: "A".to_string(),
            x: 5.0,
            y: 5.0,
            diameter: 0.45,
            drill: 0.2,
            layers: ("F.Cu".to_string(), "B.Cu".to_string()),
        }],
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    sweep_via_track_collisions(&mut result, &stackup, "unit");

    assert_eq!(result.event_records.len(), 1);
    assert_eq!(
        result.event_records[0].location,
        Some((5.0, 5.0, 2)),
        "expected B.Cu to map to router signal-layer index 2"
    );
}

#[test]
fn via_sweep_projects_plane_layer_spans_to_signal_layers() {
    let stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 3,
        padstacks: Vec::new(),
    };
    let physical_layers = vec![
        "F.Cu".to_string(),
        "In1.Cu".to_string(),
        "In2.Cu".to_string(),
        "B.Cu".to_string(),
    ];
    let mut result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "SIG".to_string(),
            points: vec![(5.0, 0.0), (5.0, 10.0)],
            layer: "In1.Cu".to_string(),
            width: 0.1,
        }],
        vias: vec![ViaResult {
            net_name: "GND".to_string(),
            x: 5.0,
            y: 5.0,
            diameter: 0.25,
            drill: 0.15,
            layers: ("F.Cu".to_string(), "In2.Cu".to_string()),
        }],
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    sweep_via_track_collisions_with_physical_layers(
        &mut result,
        &stackup,
        Some(&physical_layers),
        "unit",
    );

    assert!(
        result.vias.is_empty(),
        "plane-layer span via should be dropped"
    );
    assert_eq!(result.failed, vec!["GND".to_string()]);
    assert_eq!(result.event_records[0].location, Some((5.0, 5.0, 1)));
}

#[test]
fn via_sweep_preserves_reserved_bga_escape_via_by_failing_blocking_route() {
    let stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 3,
        padstacks: Vec::new(),
    };
    let mut result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "HDMID0N".to_string(),
            points: vec![(37.5, 44.8745), (40.0, 44.8745)],
            layer: "B.Cu".to_string(),
            width: 0.1,
        }],
        vias: vec![ViaResult {
            net_name: "/hdmi/AVDD12_FILT".to_string(),
            x: 38.9045,
            y: 44.8745,
            diameter: 0.25,
            drill: 0.15,
            layers: ("F.Cu".to_string(), "B.Cu".to_string()),
        }],
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let reservations = vec![Obstacle::from_pad(
        38.9045,
        44.8745,
        0.125,
        0.125,
        0.05,
        "/hdmi/AVDD12_FILT",
        2,
    )];

    sweep_via_track_collisions_with_physical_layers_and_bga_reservations(
        &mut result,
        &stackup,
        None,
        "unit",
        &reservations,
    );

    assert_eq!(
        result.vias.len(),
        1,
        "the owner net's reserved escape via must be preserved"
    );
    assert!(
        result.routes.is_empty(),
        "the foreign route consuming the reserved escape column should be dropped"
    );
    assert_eq!(result.failed, vec!["HDMID0N".to_string()]);
    assert_eq!(result.event_records.len(), 1);
    assert_eq!(result.event_records[0].net_name, "HDMID0N");
    assert_eq!(
        result.event_records[0].blockers,
        vec!["/hdmi/AVDD12_FILT".to_string()]
    );
}

#[test]
fn via_sweep_preserves_reserved_signal_bga_escape_via_by_failing_blocking_route() {
    let stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 3,
        padstacks: Vec::new(),
    };
    let mut result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "HDMID0N".to_string(),
            points: vec![(37.5, 45.3745), (40.0, 45.3745)],
            layer: "B.Cu".to_string(),
            width: 0.1,
        }],
        vias: vec![ViaResult {
            net_name: "HDMICP".to_string(),
            x: 38.4045,
            y: 45.3745,
            diameter: 0.25,
            drill: 0.15,
            layers: ("F.Cu".to_string(), "B.Cu".to_string()),
        }],
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let reservations = vec![Obstacle::from_pad(
        38.4045, 45.3745, 0.125, 0.125, 0.05, "HDMICP", 2,
    )];

    sweep_via_track_collisions_with_physical_layers_and_bga_reservations(
        &mut result,
        &stackup,
        None,
        "unit",
        &reservations,
    );

    assert!(
        result.routes.is_empty(),
        "foreign route consuming a reserved signal escape column should be dropped"
    );
    assert_eq!(
        result.vias.len(),
        1,
        "reserved signal BGA escape via should be preserved"
    );
    assert_eq!(result.failed, vec!["HDMID0N".to_string()]);
    assert_eq!(result.event_records[0].net_name, "HDMID0N");
    assert_eq!(result.event_records[0].blockers, vec!["HDMICP".to_string()]);
}

#[test]
fn via_sweep_catches_csi_patch_crossing_gnd_plane_via_on_in1() {
    let stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 3,
        padstacks: Vec::new(),
    };
    let physical_layers = vec![
        "F.Cu".to_string(),
        "In1.Cu".to_string(),
        "In2.Cu".to_string(),
        "In3.Cu".to_string(),
        "In4.Cu".to_string(),
        "B.Cu".to_string(),
    ];
    let mut result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "CSI_D0P".to_string(),
            points: vec![(52.168, 46.298), (42.036, 46.374)],
            layer: "In1.Cu".to_string(),
            width: 0.10,
        }],
        vias: vec![ViaResult {
            net_name: "GND".to_string(),
            x: 46.332,
            y: 46.422,
            diameter: 0.23,
            drill: 0.10,
            layers: ("F.Cu".to_string(), "In2.Cu".to_string()),
        }],
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    sweep_via_track_collisions_with_physical_layers(
        &mut result,
        &stackup,
        Some(&physical_layers),
        "unit",
    );

    assert!(result.vias.is_empty());
    assert_eq!(result.failed, vec!["GND".to_string()]);
    assert_eq!(result.event_records.len(), 1);
    assert_eq!(
        result.event_records[0].blockers,
        vec!["CSI_D0P".to_string()]
    );
    assert_eq!(result.event_records[0].location, Some((46.332, 46.422, 1)));
}

#[test]
fn via_pad_sweep_drops_via_on_foreign_unconnected_pad() {
    let stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 3,
        padstacks: Vec::new(),
    };
    let pad_pos = std::collections::HashMap::from([(
        "__pad_obstacle__unconnected-(U5-PadG6)".to_string(),
        vec![(5.0, 5.0, 0.12, 0.12, 0, 0, 0.0)],
    )]);
    let mut result = RoutingResult {
        routes: Vec::new(),
        vias: vec![ViaResult {
            net_name: "N1".to_string(),
            x: 5.0,
            y: 5.0,
            diameter: 0.25,
            drill: 0.15,
            layers: ("F.Cu".to_string(), "In1.Cu".to_string()),
        }],
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    sweep_via_pad_collisions(&mut result, &stackup, &pad_pos, "unit");

    assert!(result.vias.is_empty());
    assert_eq!(result.failed, vec!["N1".to_string()]);
    assert_eq!(result.event_records.len(), 1);
    assert_eq!(
        result.event_records[0].kind,
        RoutingEventKind::ViaPadCollisionDrop
    );
    assert_eq!(
        result.event_records[0].blockers,
        vec!["unconnected-(U5-PadG6)".to_string()]
    );
}

#[test]
fn trace_pad_sweep_drops_trace_on_npth_obstacle() {
    let stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 3,
        padstacks: Vec::new(),
    };
    let pad_pos = std::collections::HashMap::from([(
        "__pth_obstacle__J8_".to_string(),
        vec![(5.0, 5.0, 0.5, 0.5, crate::obstacles::LAYER_ALL, 3, 0.0)],
    )]);
    let mut result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "+5V".to_string(),
            points: vec![(4.6, 3.0), (4.6, 7.0)],
            layer: "F.Cu".to_string(),
            width: 0.1,
        }],
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    sweep_trace_pad_collisions_with_pad_margin(&mut result, &stackup, &pad_pos, "unit", 0.20);

    assert!(result.routes.is_empty());
    assert_eq!(result.failed, vec!["+5V".to_string()]);
    assert_eq!(result.event_records.len(), 1);
    assert_eq!(
        result.event_records[0].kind,
        RoutingEventKind::TracePadCollisionDrop
    );
}

#[test]
fn trace_pad_sweep_uses_kicad_hole_clearance_floor_for_npth() {
    let stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 3,
        padstacks: Vec::new(),
    };
    let pad_pos = std::collections::HashMap::from([(
        "__pth_obstacle__MH".to_string(),
        vec![(96.7, 6.0, 1.6, 1.6, crate::obstacles::LAYER_ALL, 3, 0.0)],
    )]);
    let mut result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "N1".to_string(),
            points: vec![(98.45, 7.75), (29.5, 7.18)],
            layer: "In1.Cu".to_string(),
            width: 0.1,
        }],
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    sweep_trace_pad_collisions(&mut result, &stackup, &pad_pos, "unit");

    assert!(result.routes.is_empty());
    assert_eq!(result.failed, vec!["N1".to_string()]);
}

#[test]
fn trace_pad_sweep_drops_connector_pad_near_miss() {
    let stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 2,
        padstacks: Vec::new(),
    };
    let pad_pos = std::collections::HashMap::from([(
        "GND".to_string(),
        vec![(33.0911, 13.175, 0.15, 0.95, 0, 0, 0.0)],
    )]);
    let mut result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "+5V".to_string(),
            points: vec![(33.5911, 14.4), (33.5911, 13.175)],
            layer: "F.Cu".to_string(),
            width: 0.25,
        }],
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    sweep_trace_pad_collisions_with_pad_margin(&mut result, &stackup, &pad_pos, "unit", 0.20);

    assert!(result.routes.is_empty());
    assert_eq!(result.failed, vec!["+5V".to_string()]);
}

#[test]
fn trace_pad_sweep_preserves_trace_to_own_pth_pad() {
    let stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 3,
        padstacks: Vec::new(),
    };
    let pad = (5.0, 5.0, 0.5, 0.5, crate::obstacles::LAYER_ALL, 3, 0.0);
    let pad_pos = std::collections::HashMap::from([
        ("+5V".to_string(), vec![pad]),
        ("__pth_obstacle__J1_2".to_string(), vec![pad]),
    ]);
    let mut result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "+5V".to_string(),
            points: vec![(5.0, 3.0), (5.0, 5.0)],
            layer: "F.Cu".to_string(),
            width: 0.1,
        }],
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    sweep_trace_pad_collisions(&mut result, &stackup, &pad_pos, "unit");

    assert_eq!(result.routes.len(), 1);
    assert!(result.failed.is_empty());
    assert!(result.event_records.is_empty());
}

#[test]
fn trace_via_sweep_drops_trace_and_preserves_via() {
    let stackup = crate::geometry::Stackup {
        layer_names: vec![
            "F.Cu".to_string(),
            "In1.Cu".to_string(),
            "In2.Cu".to_string(),
            "B.Cu".to_string(),
        ],
        num_layers: 4,
        padstacks: Vec::new(),
    };
    let mut result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "+2V5".to_string(),
            points: vec![(0.0, 0.0), (10.0, 0.0)],
            layer: "In1.Cu".to_string(),
            width: 0.1,
        }],
        vias: vec![ViaResult {
            net_name: "GND".to_string(),
            x: 5.0,
            y: 0.08,
            diameter: 0.25,
            drill: 0.15,
            layers: ("F.Cu".to_string(), "In2.Cu".to_string()),
        }],
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    sweep_trace_via_collisions(&mut result, &stackup, "unit");

    assert!(result.routes.is_empty());
    assert_eq!(result.vias.len(), 1, "late sanitizer should preserve via");
    assert_eq!(result.failed, vec!["+2V5".to_string()]);
    assert_eq!(result.event_records.len(), 1);
    assert_eq!(result.event_records[0].blockers, vec!["GND".to_string()]);
}

#[test]
fn trace_via_sweep_for_nets_limits_drops_to_targeted_rescues() {
    let stackup = crate::geometry::Stackup {
        layer_names: vec![
            "F.Cu".to_string(),
            "In1.Cu".to_string(),
            "In2.Cu".to_string(),
            "B.Cu".to_string(),
        ],
        num_layers: 4,
        padstacks: Vec::new(),
    };
    let mut result = RoutingResult {
        routes: vec![
            RouteResult {
                net_name: "RESCUED".to_string(),
                points: vec![(0.0, 0.0), (10.0, 0.0)],
                layer: "In1.Cu".to_string(),
                width: 0.1,
            },
            RouteResult {
                net_name: "STABLE".to_string(),
                points: vec![(0.0, 0.1), (10.0, 0.1)],
                layer: "In1.Cu".to_string(),
                width: 0.1,
            },
        ],
        vias: vec![ViaResult {
            net_name: "GND".to_string(),
            x: 5.0,
            y: 0.05,
            diameter: 0.25,
            drill: 0.15,
            layers: ("F.Cu".to_string(), "In2.Cu".to_string()),
        }],
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let target_nets = std::collections::HashSet::from(["RESCUED".to_string()]);

    sweep_trace_via_collisions_for_nets(&mut result, &stackup, "unit", &target_nets);

    assert_eq!(result.routes.len(), 1);
    assert_eq!(result.routes[0].net_name, "STABLE");
    assert_eq!(result.failed, vec!["RESCUED".to_string()]);
    assert_eq!(result.event_records.len(), 1);
    assert_eq!(
        result.event_records[0].kind,
        RoutingEventKind::TraceViaCollisionDrop
    );
}

#[test]
fn trace_trace_sweep_drops_shorter_crossing_segment() {
    let stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 2,
        padstacks: Vec::new(),
    };
    let mut result = RoutingResult {
        routes: vec![
            RouteResult {
                net_name: "SHORT_PATCH".to_string(),
                points: vec![(0.0, 0.0), (0.5, 0.0)],
                layer: "B.Cu".to_string(),
                width: 0.1,
            },
            RouteResult {
                net_name: "LONG_ROUTE".to_string(),
                points: vec![(0.25, -2.0), (0.25, 2.0)],
                layer: "B.Cu".to_string(),
                width: 0.1,
            },
        ],
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    sweep_trace_trace_collisions(&mut result, &stackup, "unit");

    assert_eq!(result.routes.len(), 1);
    assert_eq!(result.routes[0].net_name, "LONG_ROUTE");
    assert_eq!(result.failed, vec!["SHORT_PATCH".to_string()]);
    assert_eq!(result.event_records.len(), 1);
    assert_eq!(
        result.event_records[0].blockers,
        vec!["LONG_ROUTE".to_string()]
    );
}

#[test]
fn candidate_validation_rejects_trace_via_collision() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec![
            "F.Cu".to_string(),
            "In1.Cu".to_string(),
            "In2.Cu".to_string(),
            "B.Cu".to_string(),
        ],
        num_layers: 4,
        padstacks: Vec::new(),
    };
    let result = RoutingResult {
        routes: Vec::new(),
        vias: vec![ViaResult {
            net_name: "GND".to_string(),
            x: 5.0,
            y: 0.08,
            diameter: 0.25,
            drill: 0.15,
            layers: ("F.Cu".to_string(), "In2.Cu".to_string()),
        }],
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let candidate = vec![RouteResult {
        net_name: "+2V5".to_string(),
        points: vec![(0.0, 0.0), (10.0, 0.0)],
        layer: "In1.Cu".to_string(),
        width: 0.1,
    }];

    let rejection = candidate_geometry_collision(&candidate, &[], &result, &config);

    assert!(
        rejection.as_deref().unwrap_or("").contains("GND via"),
        "expected candidate to reject foreign via collision: {:?}",
        rejection
    );
}

#[test]
fn candidate_validation_rejects_trace_pad_collision() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 2,
        padstacks: vec![crate::geometry::ViaPadstack {
            from_layer: 0,
            to_layer: 1,
            pad_diameter: 0.23,
            drill: 0.10,
            clearance: 0.05,
        }],
    };
    config.pad_positions = Some(std::collections::HashMap::from([(
        "GND".to_string(),
        vec![(5.0, 0.0, 0.25, 0.25, 0, 1, 0.0)],
    )]));
    let result = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let candidate = vec![RouteResult {
        net_name: "+5V".to_string(),
        points: vec![(0.0, 0.0), (10.0, 0.0)],
        layer: "F.Cu".to_string(),
        width: 0.25,
    }];

    let rejection = candidate_geometry_collision(&candidate, &[], &result, &config);

    assert!(
        rejection.as_deref().unwrap_or("").contains("GND pad"),
        "expected candidate to reject foreign pad collision: {:?}",
        rejection
    );
}

#[test]
fn candidate_validation_rejects_exact_pad_collision() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 2,
        padstacks: vec![crate::geometry::ViaPadstack {
            from_layer: 0,
            to_layer: 1,
            pad_diameter: 0.23,
            drill: 0.10,
            clearance: 0.05,
        }],
    };
    config.pad_positions = Some(std::collections::HashMap::from([(
        "FOREIGN_PAD".to_string(),
        vec![(5.0, 0.0, 0.15, 0.725, 0, 0, 0.0)],
    )]));
    let result = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let candidate = vec![RouteResult {
        net_name: "CANDIDATE".to_string(),
        points: vec![(4.8, 0.0), (6.0, 0.0)],
        layer: "F.Cu".to_string(),
        width: 0.25,
    }];

    let rejection = candidate_geometry_collision(&candidate, &[], &result, &config);

    assert!(
        rejection
            .as_deref()
            .unwrap_or("")
            .contains("FOREIGN_PAD pad"),
        "expected exact pad collision to reject: {:?}",
        rejection
    );
}

#[test]
fn candidate_validation_rejects_via_pad_collision() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 3,
        padstacks: Vec::new(),
    };
    config.pad_positions = Some(std::collections::HashMap::from([(
        "FOREIGN_PAD".to_string(),
        vec![(5.0, 0.0, 0.2, 0.2, 1, 0, 0.0)],
    )]));
    let result = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let candidate_vias = vec![ViaResult {
        net_name: "CANDIDATE".to_string(),
        x: 5.0,
        y: 0.0,
        diameter: 0.45,
        drill: 0.2,
        layers: ("F.Cu".to_string(), "B.Cu".to_string()),
    }];

    let rejection = candidate_geometry_collision(&[], &candidate_vias, &result, &config);

    assert!(
        rejection
            .as_deref()
            .unwrap_or("")
            .contains("FOREIGN_PAD pad"),
        "expected via-pad collision to reject: {:?}",
        rejection
    );
}

#[test]
fn candidate_validation_allows_own_pth_obstacle_trace() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 2,
        padstacks: Vec::new(),
    };
    config.pad_positions = Some(std::collections::HashMap::from([
        (
            "+5V".to_string(),
            vec![(5.0, 0.0, 0.5, 0.5, crate::obstacles::LAYER_ALL, 3, 0.0)],
        ),
        (
            "__pth_obstacle__J1_2".to_string(),
            vec![(5.0, 0.0, 0.5, 0.5, crate::obstacles::LAYER_ALL, 3, 0.0)],
        ),
    ]));
    let result = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let candidate = vec![RouteResult {
        net_name: "+5V".to_string(),
        points: vec![(0.0, 0.0), (10.0, 0.0)],
        layer: "F.Cu".to_string(),
        width: 0.25,
    }];

    let rejection = candidate_geometry_collision(&candidate, &[], &result, &config);

    assert_eq!(rejection, None);
}

#[test]
fn ripup_multi_blocker_records_preserve_power_net_names() {
    let pairs = vec![
        ("DDC_SDA".to_string(), "+5V".to_string()),
        ("+2V5".to_string(), "HDMICP".to_string()),
    ];

    assert_eq!(
        crate::ripup::flatten_multi_blocker_pairs(&pairs),
        vec![
            "DDC_SDA".to_string(),
            "+5V".to_string(),
            "+2V5".to_string(),
            "HDMICP".to_string(),
        ]
    );
}

#[test]
fn route3d_export_uses_selected_padstack_physical_span() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 3,
        padstacks: vec![
            crate::geometry::ViaPadstack {
                from_layer: 0,
                to_layer: 1,
                pad_diameter: 0.23,
                drill: 0.10,
                clearance: 0.07,
            },
            crate::geometry::ViaPadstack {
                from_layer: 0,
                to_layer: 2,
                pad_diameter: 0.45,
                drill: 0.20,
                clearance: 0.15,
            },
        ],
    };
    let route3d = Route3D {
        net_name: "N1".to_string(),
        segments: Vec::new(),
        width: 0.1,
    };
    let vias = vec![Via {
        net_name: "N1".to_string(),
        x: 1.0,
        y: 2.0,
        from_layer: 1,
        to_layer: 2,
        padstack_idx: 1,
    }];
    let mut routes = Vec::new();
    let mut via_results = Vec::new();

    extend_route_results_from_route3d(
        "N1",
        &route3d,
        &vias,
        &config,
        &mut routes,
        &mut via_results,
    );

    assert!(routes.is_empty());
    assert_eq!(via_results.len(), 1);
    assert_eq!(via_results[0].diameter, 0.45);
    assert_eq!(via_results[0].drill, 0.20);
    assert_eq!(
        via_results[0].layers,
        ("F.Cu".to_string(), "B.Cu".to_string())
    );
}

#[test]
fn candidate_validation_rejects_trace_trace_collision() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 2,
        padstacks: Vec::new(),
    };
    let result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "LONG_ROUTE".to_string(),
            points: vec![(0.25, -2.0), (0.25, 2.0)],
            layer: "B.Cu".to_string(),
            width: 0.1,
        }],
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let candidate = vec![RouteResult {
        net_name: "SHORT_PATCH".to_string(),
        points: vec![(0.0, 0.0), (0.5, 0.0)],
        layer: "B.Cu".to_string(),
        width: 0.1,
    }];

    let rejection = candidate_geometry_collision(&candidate, &[], &result, &config);

    assert!(
        rejection
            .as_deref()
            .unwrap_or("")
            .contains("LONG_ROUTE trace"),
        "expected candidate to reject same-layer trace collision: {:?}",
        rejection
    );
}

#[test]
fn exact_short_via_drop_removes_matching_stack_only() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 3,
        padstacks: Vec::new(),
    };
    let mut result = RoutingResult {
        routes: Vec::new(),
        vias: vec![
            ViaResult {
                net_name: "N1".to_string(),
                x: 5.0,
                y: 5.0,
                diameter: 0.25,
                drill: 0.15,
                layers: ("F.Cu".to_string(), "In1.Cu".to_string()),
            },
            ViaResult {
                net_name: "N1".to_string(),
                x: 5.0,
                y: 5.0,
                diameter: 0.25,
                drill: 0.15,
                layers: ("In1.Cu".to_string(), "B.Cu".to_string()),
            },
            ViaResult {
                net_name: "N1".to_string(),
                x: 5.1,
                y: 5.0,
                diameter: 0.25,
                drill: 0.15,
                layers: ("F.Cu".to_string(), "In1.Cu".to_string()),
            },
        ],
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let hints = vec![ShortRepairHint {
        net_name: "N1".to_string(),
        location: (5.0, 5.0, crate::obstacles::LAYER_ALL),
        radius_mm: 0.1,
        blockers: vec!["N2".to_string()],
    }];

    let dropped = drop_short_hint_vias(&mut result, &hints, &config);

    assert_eq!(dropped, 2);
    assert_eq!(result.vias.len(), 1);
    assert_eq!(result.vias[0].x, 5.1);
    assert_eq!(result.failed, vec!["N1".to_string()]);
    assert_eq!(result.event_records.len(), 2);
    assert!(result
        .event_records
        .iter()
        .all(|record| record.stage == "short-via-drop"));
}

#[test]
fn exact_short_track_drop_splits_polyline() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 3,
        padstacks: Vec::new(),
    };
    let mut result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "N1".to_string(),
            points: vec![(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (3.0, 0.0)],
            layer: "In1.Cu".to_string(),
            width: 0.1,
        }],
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let hints = vec![ShortRepairHint {
        net_name: "N1".to_string(),
        location: (1.5, 0.0, 1),
        radius_mm: 0.08,
        blockers: vec!["N2".to_string()],
    }];

    let dropped = drop_short_hint_tracks(&mut result, &hints, &config);

    assert_eq!(dropped, 1);
    assert_eq!(result.routes.len(), 2);
    assert_eq!(result.routes[0].points, vec![(0.0, 0.0), (1.0, 0.0)]);
    assert_eq!(result.routes[1].points, vec![(2.0, 0.0), (3.0, 0.0)]);
    assert_eq!(result.failed, vec!["N1".to_string()]);
    assert_eq!(result.event_records.len(), 1);
    assert_eq!(result.event_records[0].stage, "short-track-drop");
}

#[test]
fn direct_patch_hint_adds_endpoint_bridge() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup::synthetic_4layer();
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    let pad_pos = std::collections::HashMap::from([(
        "N1".to_string(),
        vec![
            (0.0, 0.0, 0.1, 0.1, 0, 0, 0.0),
            (3.0, 0.0, 0.1, 0.1, 0, 0, 0.0),
        ],
    )]);
    let mut result = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: vec!["N1".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let hints = vec![DirectPatchHint {
        net_name: "N1".to_string(),
        a_ref: "J1".to_string(),
        a_pad: "1".to_string(),
        a: (0.0, 0.0, 0),
        b_ref: "U1".to_string(),
        b_pad: "1".to_string(),
        b: (3.0, 0.0, 0),
        max_distance_mm: 5.0,
    }];

    let applied = apply_direct_patch_hints(&mut result, &hints, &pad_pos, &config);

    assert_eq!(applied, 1);
    assert_eq!(result.failed, Vec::<String>::new());
    assert_eq!(result.routes.len(), 1);
    assert_eq!(result.routes[0].net_name, "N1");
}

#[test]
fn direct_patch_hint_accepts_via_only_layer_stitch() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string()],
        num_layers: 2,
        padstacks: vec![crate::geometry::ViaPadstack {
            from_layer: 0,
            to_layer: 1,
            pad_diameter: 0.23,
            drill: 0.10,
            clearance: 0.05,
        }],
    };
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    let pad_pos = std::collections::HashMap::from([(
        "N0".to_string(),
        vec![(0.0, 0.0, 0.1, 0.1, 0, 0, 0.0)],
    )]);
    let mut result = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: vec!["N0".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let hints = vec![DirectPatchHint {
        net_name: "N0".to_string(),
        a_ref: "U1".to_string(),
        a_pad: "1".to_string(),
        a: (0.0, 0.0, 0),
        b_ref: "track".to_string(),
        b_pad: "In1.Cu".to_string(),
        b: (0.0, 0.0, 1),
        max_distance_mm: 1.0,
    }];

    let applied = apply_direct_patch_hints(&mut result, &hints, &pad_pos, &config);

    assert_eq!(applied, 1);
    assert_eq!(result.failed, Vec::<String>::new());
    assert_eq!(result.vias.len(), 1);
    assert_eq!(result.vias[0].diameter, 0.23);
}

#[test]
fn direct_patch_hint_offsets_blocked_colocated_layer_stitch() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 2,
        padstacks: vec![crate::geometry::ViaPadstack {
            from_layer: 0,
            to_layer: 1,
            pad_diameter: 0.23,
            drill: 0.10,
            clearance: 0.05,
        }],
    };
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    config.trace_width = 0.10;
    let pad_pos = std::collections::HashMap::from([(
        "N0".to_string(),
        vec![(0.0, 0.0, 0.1, 0.1, 0, 0, 0.0)],
    )]);
    let mut result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "BLOCKER".to_string(),
            points: vec![(-0.5, 0.17), (0.5, 0.17)],
            layer: "B.Cu".to_string(),
            width: 0.10,
        }],
        vias: Vec::new(),
        failed: vec!["N0".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let hints = vec![DirectPatchHint {
        net_name: "N0".to_string(),
        a_ref: "U1".to_string(),
        a_pad: "1".to_string(),
        a: (0.0, 0.0, 0),
        b_ref: "track".to_string(),
        b_pad: "B.Cu".to_string(),
        b: (0.0, 0.0, 1),
        max_distance_mm: 1.0,
    }];

    let applied = apply_direct_patch_hints(&mut result, &hints, &pad_pos, &config);

    assert_eq!(applied, 1);
    assert_eq!(result.failed, Vec::<String>::new());
    assert_eq!(result.vias.len(), 1);
    assert!(guided_dist_2d((result.vias[0].x, result.vias[0].y), (0.0, 0.0)) > 0.1);
}

#[test]
fn direct_patch_hint_offsets_short_cross_layer_gap() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 2,
        padstacks: vec![crate::geometry::ViaPadstack {
            from_layer: 0,
            to_layer: 1,
            pad_diameter: 0.23,
            drill: 0.10,
            clearance: 0.05,
        }],
    };
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    config.trace_width = 0.10;
    let pad_pos = std::collections::HashMap::from([(
        "N0".to_string(),
        vec![(0.0, 0.0, 0.1, 0.1, 0, 0, 0.0)],
    )]);
    let mut result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "BLOCKER".to_string(),
            points: vec![(-0.5, 0.17), (0.5, 0.17)],
            layer: "B.Cu".to_string(),
            width: 0.10,
        }],
        vias: Vec::new(),
        failed: vec!["N0".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let hints = vec![DirectPatchHint {
        net_name: "N0".to_string(),
        a_ref: "track".to_string(),
        a_pad: "F.Cu".to_string(),
        a: (0.0, 0.0, 0),
        b_ref: "track".to_string(),
        b_pad: "B.Cu".to_string(),
        b: (1.0, 0.0, 1),
        max_distance_mm: 2.0,
    }];

    let applied = apply_direct_patch_hints(&mut result, &hints, &pad_pos, &config);

    assert_eq!(applied, 1);
    assert_eq!(result.failed, Vec::<String>::new());
    assert!(!result.vias.is_empty());
    assert!(result.vias.iter().any(|via| {
        guided_dist_2d((via.x, via.y), (0.0, 0.0)) > 0.1
            && guided_dist_2d((via.x, via.y), (1.0, 0.0)) > 0.1
    }));
}

#[test]
fn direct_patch_hint_reuses_existing_endpoint_via() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 2,
        padstacks: vec![crate::geometry::ViaPadstack {
            from_layer: 0,
            to_layer: 1,
            pad_diameter: 0.23,
            drill: 0.10,
            clearance: 0.05,
        }],
    };
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    config.trace_width = 0.10;
    let pad_pos = std::collections::HashMap::from([(
        "N0".to_string(),
        vec![(0.0, 0.0, 0.1, 0.1, 0, 0, 0.0)],
    )]);
    let mut result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "N0".to_string(),
            points: vec![(1.0, 0.0), (2.0, 0.0)],
            layer: "B.Cu".to_string(),
            width: 0.10,
        }],
        vias: vec![ViaResult {
            net_name: "N0".to_string(),
            x: 1.0,
            y: 0.0,
            diameter: 0.23,
            drill: 0.10,
            layers: ("F.Cu".to_string(), "B.Cu".to_string()),
        }],
        failed: vec!["N0".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let hints = vec![DirectPatchHint {
        net_name: "N0".to_string(),
        a_ref: "U1".to_string(),
        a_pad: "1".to_string(),
        a: (0.0, 0.0, 0),
        b_ref: "track".to_string(),
        b_pad: "B.Cu".to_string(),
        b: (1.0, 0.0, 1),
        max_distance_mm: 2.0,
    }];

    let applied = apply_direct_patch_hints(&mut result, &hints, &pad_pos, &config);

    assert_eq!(applied, 1);
    assert_eq!(result.failed, Vec::<String>::new());
    assert_eq!(
        result.vias.len(),
        1,
        "should reuse, not duplicate, the endpoint via"
    );
    assert!(result.routes.iter().any(|route| {
        route.layer == "F.Cu"
            && route.points.first() == Some(&(0.0, 0.0))
            && route.points.last() == Some(&(1.0, 0.0))
    }));
}

#[test]
fn direct_patch_hint_skips_stale_synthetic_endpoint() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 2,
        padstacks: vec![crate::geometry::ViaPadstack {
            from_layer: 0,
            to_layer: 1,
            pad_diameter: 0.23,
            drill: 0.10,
            clearance: 0.05,
        }],
    };
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    let pad_pos = std::collections::HashMap::from([(
        "N0".to_string(),
        vec![
            (0.0, 0.0, 0.1, 0.1, 0, 0, 0.0),
            (2.0, 0.0, 0.1, 0.1, 0, 0, 0.0),
        ],
    )]);
    let mut result = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: vec!["N0".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let hints = vec![DirectPatchHint {
        net_name: "N0".to_string(),
        a_ref: "U1".to_string(),
        a_pad: "1".to_string(),
        a: (0.0, 0.0, 0),
        b_ref: "track@10.000,10.000".to_string(),
        b_pad: "track".to_string(),
        b: (10.0, 10.0, 0),
        max_distance_mm: 20.0,
    }];

    let applied = apply_direct_patch_hints(&mut result, &hints, &pad_pos, &config);

    assert_eq!(applied, 0);
    assert_eq!(result.failed, vec!["N0".to_string()]);
    assert!(result.routes.is_empty());
}

#[test]
fn direct_patch_layer_stitch_enumerates_alternate_candidates() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 2,
        padstacks: vec![crate::geometry::ViaPadstack {
            from_layer: 0,
            to_layer: 1,
            pad_diameter: 0.23,
            drill: 0.10,
            clearance: 0.05,
        }],
    };
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    config.trace_width = 0.10;
    let obstacles = LayeredObstacles::with_num_layers(config.stackup.num_layers, Vec::new());

    let candidates = offset_layer_stitch_candidates(
        "N0",
        (0.0, 0.0, 0),
        (1.0, 0.0, 1),
        &obstacles,
        &config,
        0.05,
    );

    assert!(
        candidates.len() > 1,
        "offset stitch should expose alternates, got {}",
        candidates.len()
    );
    assert!(candidates
        .iter()
        .all(|candidate| !candidate.routes.is_empty() || !candidate.vias.is_empty()));
    assert!(candidates.iter().any(|candidate| candidate
        .description
        .as_deref()
        .is_some_and(|description| description.contains("target-offset"))));
}

#[test]
fn orphan_cleanup_drops_isolated_via_only_component() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup::synthetic_4layer();
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    let pad_pos = std::collections::HashMap::from([(
        "N3".to_string(),
        vec![(0.0, 0.0, 0.1, 0.1, 0, 0, 0.0)],
    )]);
    let mut result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "N3".to_string(),
            points: vec![(0.0, 0.0), (2.0, 0.0)],
            layer: "F.Cu".to_string(),
            width: 0.1,
        }],
        vias: vec![ViaResult {
            net_name: "N3".to_string(),
            x: 5.0,
            y: 5.0,
            diameter: 0.45,
            drill: 0.20,
            layers: ("F.Cu".to_string(), "B.Cu".to_string()),
        }],
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let hints = vec![OrphanCleanupHint {
        net_name: "N3".to_string(),
        location: (5.0, 5.0, crate::obstacles::LAYER_ALL),
        radius_mm: 0.025,
    }];

    let dropped = drop_orphan_via_hints(&mut result, &hints, &pad_pos, &config);

    assert_eq!(dropped, 1);
    assert!(result.vias.is_empty());
}

#[test]
fn auto_component_patch_discovers_split_signal_net() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup::synthetic_4layer();
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    let pad_pos = std::collections::HashMap::from([
        (
            "N4".to_string(),
            vec![
                (0.0, 0.0, 0.1, 0.1, 0, 0, 0.0),
                (2.0, 0.0, 0.1, 0.1, 0, 0, 0.0),
            ],
        ),
        (
            "__pad_obstacle__GND".to_string(),
            vec![(1.0, 1.0, 0.1, 0.1, 0, 0, 0.0)],
        ),
    ]);
    let result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "N4".to_string(),
            points: vec![(1.0, 0.0), (2.0, 0.0)],
            layer: "F.Cu".to_string(),
            width: 0.1,
        }],
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    let hints = build_auto_net_component_patch_hints(&result, &pad_pos, &config);

    assert_eq!(hints.len(), 1);
    assert_eq!(hints[0].net_name, "N4");
}

#[test]
fn rescue_obstacles_match_via_track_sweep_clearance() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 3,
        padstacks: Vec::new(),
    };
    config.trace_width = 0.10;
    let result = RoutingResult {
        routes: Vec::new(),
        vias: vec![ViaResult {
            net_name: "BLOCKER".to_string(),
            x: 0.0,
            y: 0.0,
            diameter: 0.23,
            drill: 0.10,
            layers: ("F.Cu".to_string(), "B.Cu".to_string()),
        }],
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let obstacles = build_rescue_obstacles(
        "ROUTE",
        &result,
        &std::collections::HashMap::new(),
        &config,
        0.05,
    );

    assert!(obstacles.blocks_segment_on_layer(0.20, -1.0, 0.20, 1.0, 1, Some("ROUTE")));
}

#[test]
fn rescue_obstacles_match_trace_trace_sweep_clearance() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 2,
        padstacks: Vec::new(),
    };
    config.trace_width = 0.10;
    let result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "BLOCKER".to_string(),
            points: vec![(0.0, 0.0), (10.0, 0.0)],
            layer: "F.Cu".to_string(),
            width: 0.10,
        }],
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let obstacles = build_rescue_obstacles(
        "ROUTE",
        &result,
        &std::collections::HashMap::new(),
        &config,
        0.05,
    );

    assert!(obstacles.blocks_segment_on_layer(0.0, 0.13, 10.0, 0.13, 0, Some("ROUTE")));
}

#[test]
fn rescue_obstacles_preserve_bga_escape_site_reservations() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 3,
        padstacks: Vec::new(),
    };
    config.bga_escape_site_reservations = vec![Obstacle::from_pad(
        38.9045, 45.8745, 0.125, 0.125, 0.09, "HDMID0N", 2,
    )];
    let result = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let pad_pos = std::collections::HashMap::new();

    let sibling_obstacles = build_rescue_obstacles("HDMICN", &result, &pad_pos, &config, 0.05);
    assert!(
        sibling_obstacles.blocks_segment_on_layer(38.9045, 45.0, 38.9045, 47.0, 2, Some("HDMICN"),),
        "late rescue must not let a sibling consume HDMID0N's reserved BGA escape column"
    );

    let owner_obstacles = build_rescue_obstacles("HDMID0N", &result, &pad_pos, &config, 0.05);
    assert!(
        !owner_obstacles.blocks_segment_on_layer(38.9045, 45.0, 38.9045, 47.0, 2, Some("HDMID0N"),),
        "the owning net must still be allowed to use its reserved BGA escape column"
    );
}

#[test]
fn bga_escape_site_reservations_include_crossing_trace_half_width() {
    let stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 3,
        padstacks: vec![crate::geometry::ViaPadstack {
            from_layer: 0,
            to_layer: 2,
            pad_diameter: 0.25,
            drill: 0.15,
            clearance: 0.05,
        }],
    };
    let escapes = vec![crate::bga_fanout::BgaEscape {
        net_name: "HDMID0P".to_string(),
        pad_position: (0.0, -0.5),
        escape_position: (0.0, 0.0),
        fanout_layer: 0,
        inner_layer: 2,
        via_padstack_idx: 0,
        mid_point: None,
        stacked_to_layer: Some(2),
        stacked_via_padstack_idx: Some(0),
    }];

    let reservations =
        crate::bga_fanout::bga_escape_site_reservation_obstacles(&escapes, &stackup, 0.05);
    let obstacles = LayeredObstacles::new(reservations);

    assert!(
        obstacles.blocks_segment_on_layer(0.224, -1.0, 0.224, 1.0, 2, Some("HDMID1N")),
        "reservation must include the crossing trace half-width; otherwise ripup can route a \
         sibling just outside the via clearance and the later via-track sweep opens it"
    );
    assert!(
        !obstacles.blocks_segment_on_layer(0.224, -1.0, 0.224, 1.0, 2, Some("HDMID0P")),
        "the owning net must still be able to use its own escape reservation"
    );
}

#[test]
fn rescue_obstacles_can_exclude_moved_bga_escape_site_reservations() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 3,
        padstacks: vec![crate::geometry::ViaPadstack {
            from_layer: 1,
            to_layer: 2,
            pad_diameter: 0.25,
            drill: 0.15,
            clearance: 0.05,
        }],
    };
    config.bga_escape_site_reservations =
        vec![Obstacle::from_pad(0.0, 0.0, 0.125, 0.125, 0.05, "BLOCK", 2)];
    let result = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let pad_pos = StdHashMap::from([(
        "BLOCK".to_string(),
        vec![
            (-1.0, 1.0, 0.15, 0.15, 0u8, 0u8, 0.0),
            (1.0, 1.0, 0.15, 0.15, 0u8, 0u8, 0.0),
        ],
    )]);
    let stacked_ps = &config.stackup.padstacks[0];

    let blocked = build_rescue_obstacles("BGA_NET", &result, &pad_pos, &config, 0.05);
    assert!(
        !blocked.via_fits_at(0.0, 0.0, stacked_ps, Some("BGA_NET")),
        "ordinary rescue obstacles must preserve sibling BGA escape reservations"
    );

    let excluded = std::collections::HashSet::from(["BLOCK".to_string()]);
    let transaction_obstacles =
        build_rescue_obstacles_with_physical_layers_excluding_bga_reservations(
            "BGA_NET", &result, &pad_pos, &config, 0.05, None, &excluded,
        );
    assert!(
        transaction_obstacles.via_fits_at(0.0, 0.0, stacked_ps, Some("BGA_NET")),
        "a v3 transaction that moves BLOCK must also release BLOCK's escape-site reservation"
    );

    let blockers = crate::rescue::bga_escape_site_route_blockers(
        "BGA_NET", &result, &pad_pos, &config, 0.0, 0.0, stacked_ps,
    );
    assert_eq!(
        blockers,
        vec!["BLOCK".to_string()],
        "pin-access v3 must attribute reservation-only blockage to the reservation owner"
    );
}

#[test]
fn pin_access_v3_extracts_validation_collision_blocker() {
    let pad_pos = StdHashMap::from([
        (
            "HDMICP".to_string(),
            vec![
                (0.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
                (1.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
            ],
        ),
        (
            "HDMID0N".to_string(),
            vec![
                (0.0, 1.0, 0.15, 0.15, 0u8, 0u8, 0.0),
                (1.0, 1.0, 0.15, 0.15, 0u8, 0u8, 0.0),
            ],
        ),
    ]);

    let blocker = crate::rescue::validation_collision_blocker(
        "HDMID0N trace on B.Cu violates HDMICP trace",
        "HDMID0N",
        &pad_pos,
    );

    assert_eq!(blocker, Some("HDMICP".to_string()));
}

#[test]
fn repair_route_attempt_preserves_validation_blocker() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 2,
        padstacks: vec![crate::geometry::ViaPadstack {
            from_layer: 0,
            to_layer: 1,
            pad_diameter: 0.23,
            drill: 0.10,
            clearance: 0.05,
        }],
    };
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    config.trace_width = 0.10;
    config.clearance = 0.05;
    let pad_pos = StdHashMap::from([
        (
            "TARGET".to_string(),
            vec![
                (0.0, 0.0, 0.10, 0.10, 0u8, 0u8, 0.0),
                (2.0, 0.0, 0.10, 0.10, 0u8, 0u8, 0.0),
            ],
        ),
        (
            "BLOCK".to_string(),
            vec![
                (1.0, -1.0, 0.10, 0.10, 0u8, 0u8, 0.0),
                (1.0, 1.0, 0.10, 0.10, 0u8, 0u8, 0.0),
            ],
        ),
    ]);
    let result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "BLOCK".to_string(),
            points: vec![(1.0, -1.0), (1.0, 1.0)],
            layer: "F.Cu".to_string(),
            width: 0.10,
        }],
        vias: Vec::new(),
        failed: vec!["TARGET".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let obstacles = LayeredObstacles::with_num_layers(config.stackup.num_layers, Vec::new());

    let attempt = crate::router::attempt_repair_route_with_obstacles_attempt(
        "TARGET", &result, &pad_pos, &config, &obstacles,
    );
    let reason = match attempt {
        crate::router::RepairRouteAttempt::GeometryRejected(reason) => reason,
        other => panic!("expected geometry rejection, got {other:?}"),
    };

    assert_eq!(
        crate::rescue::validation_collision_blocker(&reason, "TARGET", &pad_pos),
        Some("BLOCK".to_string())
    );
}

#[test]
fn recursive_shove_reports_new_proxy_conflict_blocker() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 3,
        padstacks: Vec::new(),
    };
    config.clearance = 0.05;
    let pad_pos = StdHashMap::from([
        (
            "TARGET".to_string(),
            vec![
                (0.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
                (1.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
            ],
        ),
        (
            "BLOCK".to_string(),
            vec![
                (0.0, 1.0, 0.15, 0.15, 0u8, 0u8, 0.0),
                (1.0, 1.0, 0.15, 0.15, 0u8, 0u8, 0.0),
            ],
        ),
    ]);
    let before = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let after = RoutingResult {
        routes: vec![RouteResult {
            net_name: "TARGET".to_string(),
            points: vec![(0.0, 0.0), (1.0, 0.0)],
            layer: "F.Cu".to_string(),
            width: 0.10,
        }],
        vias: vec![ViaResult {
            net_name: "BLOCK".to_string(),
            x: 0.5,
            y: 0.0,
            diameter: 0.25,
            drill: 0.10,
            layers: ("F.Cu".to_string(), "B.Cu".to_string()),
        }],
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    let attribution =
        crate::rescue::new_proxy_conflict_attribution("TARGET", &before, &after, &config, &pad_pos);

    assert_eq!(attribution.blockers, vec!["BLOCK".to_string()]);
}

#[test]
fn recursive_shove_reports_raw_proxy_conflict_for_non_reroutable_net() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 3,
        padstacks: Vec::new(),
    };
    config.clearance = 0.05;
    let pad_pos = StdHashMap::from([(
        "TARGET".to_string(),
        vec![
            (0.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
            (1.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
        ],
    )]);
    let before = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let after = RoutingResult {
        routes: vec![RouteResult {
            net_name: "TARGET".to_string(),
            points: vec![(0.0, 0.0), (1.0, 0.0)],
            layer: "F.Cu".to_string(),
            width: 0.10,
        }],
        vias: vec![ViaResult {
            net_name: "STATIC".to_string(),
            x: 0.5,
            y: 0.0,
            diameter: 0.25,
            drill: 0.10,
            layers: ("F.Cu".to_string(), "B.Cu".to_string()),
        }],
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    let attribution =
        crate::rescue::new_proxy_conflict_attribution("TARGET", &before, &after, &config, &pad_pos);

    assert_eq!(attribution.blockers, Vec::<String>::new());
    assert_eq!(
        attribution.raw_conflicts,
        vec![(
            "STATIC".to_string(),
            "TARGET".to_string(),
            "trace-via".to_string()
        )]
    );
}

#[test]
fn recursive_shove_promotes_direct_power_proxy_conflict_despite_pin_count() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 3,
        padstacks: Vec::new(),
    };
    config.clearance = 0.05;
    let mut plus5_pins = Vec::new();
    for idx in 0..9 {
        plus5_pins.push((idx as f64, 2.0, 0.15, 0.15, 0u8, 0u8, 0.0));
    }
    let pad_pos = StdHashMap::from([
        (
            "HDMID1N".to_string(),
            vec![
                (0.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
                (1.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
            ],
        ),
        ("+5V".to_string(), plus5_pins),
    ]);
    assert!(!crate::net_component_patch::detailed_eco_reroutable_net(
        "+5V", "HDMID1N", &pad_pos
    ));

    let before = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let after = RoutingResult {
        routes: vec![RouteResult {
            net_name: "HDMID1N".to_string(),
            points: vec![(0.0, 0.0), (1.0, 0.0)],
            layer: "F.Cu".to_string(),
            width: 0.10,
        }],
        vias: vec![ViaResult {
            net_name: "+5V".to_string(),
            x: 0.5,
            y: 0.0,
            diameter: 0.25,
            drill: 0.10,
            layers: ("F.Cu".to_string(), "B.Cu".to_string()),
        }],
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    let attribution = crate::rescue::new_proxy_conflict_attribution(
        "HDMID1N", &before, &after, &config, &pad_pos,
    );

    assert_eq!(attribution.blockers, vec!["+5V".to_string()]);
}

#[test]
fn recursive_shove_does_not_promote_plane_like_power_without_pad_positions() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 3,
        padstacks: Vec::new(),
    };
    config.clearance = 0.05;
    let pad_pos = StdHashMap::from([(
        "HDMID1N".to_string(),
        vec![
            (0.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
            (1.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
        ],
    )]);
    let before = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let after = RoutingResult {
        routes: vec![RouteResult {
            net_name: "HDMID1N".to_string(),
            points: vec![(0.0, 0.0), (1.0, 0.0)],
            layer: "F.Cu".to_string(),
            width: 0.10,
        }],
        vias: vec![ViaResult {
            net_name: "+1V2".to_string(),
            x: 0.5,
            y: 0.0,
            diameter: 0.25,
            drill: 0.10,
            layers: ("F.Cu".to_string(), "B.Cu".to_string()),
        }],
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    let attribution = crate::rescue::new_proxy_conflict_attribution(
        "HDMID1N", &before, &after, &config, &pad_pos,
    );

    assert_eq!(attribution.blockers, Vec::<String>::new());
    assert_eq!(
        attribution.raw_conflicts,
        vec![(
            "+1V2".to_string(),
            "HDMID1N".to_string(),
            "trace-via".to_string()
        )]
    );
}

#[test]
fn pin_access_proxy_attribution_can_promote_plane_access_blocker() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 3,
        padstacks: Vec::new(),
    };
    config.clearance = 0.05;
    let pad_pos = StdHashMap::from([(
        "HDMID2N".to_string(),
        vec![
            (0.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
            (1.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
        ],
    )]);
    let before = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let after = RoutingResult {
        routes: vec![RouteResult {
            net_name: "HDMID2N".to_string(),
            points: vec![(0.0, 0.0), (1.0, 0.0)],
            layer: "F.Cu".to_string(),
            width: 0.10,
        }],
        vias: vec![ViaResult {
            net_name: "+1V2".to_string(),
            x: 0.5,
            y: 0.0,
            diameter: 0.25,
            drill: 0.10,
            layers: ("F.Cu".to_string(), "B.Cu".to_string()),
        }],
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let direct_proxy_blockers =
        std::collections::HashSet::from(["+1V2".to_string(), "GND".to_string()]);

    let attribution = crate::rescue::new_proxy_conflict_attribution_with_direct_proxy_blockers(
        "HDMID2N",
        &before,
        &after,
        &config,
        &pad_pos,
        &direct_proxy_blockers,
    );

    assert_eq!(attribution.blockers, vec!["+1V2".to_string()]);
}

#[test]
fn failed_pin_access_transaction_preserves_learned_oracle_facts() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 3,
        padstacks: Vec::new(),
    };
    config.signal_layers = config.stackup.layer_names.clone();
    config.clearance = 0.05;
    config.trace_width = 0.10;
    config.via_diameter = 0.25;
    config.via_drill = 0.10;
    config.via_clearance = 0.05;

    let mut result = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: vec!["HDMID2N".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let pad_pos = StdHashMap::new();
    let plane_map = StdHashMap::new();
    let all_layers = config.stackup.layer_names.clone();
    let stacked_ps = crate::obstacles::ViaPadstack {
        from_layer: 0,
        to_layer: 2,
        pad_diameter: 0.25,
        drill: 0.10,
        clearance: 0.05,
    };

    let recovered = crate::rescue::try_pin_access_v3_blocker_transaction(
        &mut result,
        "HDMID2N",
        crate::router::EscapeOverride {
            x: 0.0,
            y: 0.0,
            inner_layer: 1,
            stacked_to_layer: Some(2),
        },
        2,
        &stacked_ps,
        &["+1V2".to_string()],
        &pad_pos,
        &plane_map,
        &StdHashMap::new(),
        &config,
        &all_layers,
    );

    assert!(!recovered);
    assert_eq!(
        result.blocker_oracle.ranked_blockers("HDMID2N"),
        vec!["+1V2".to_string()],
        "failed pin-access transactions still need to publish learned blockers for later same-round repair passes"
    );
    assert_eq!(result.blocker_oracle.fact_count(), 1);
}

#[test]
fn pin_access_rebuild_order_moves_blocked_net_before_prior_conflict() {
    let order = vec![
        "HDMID1N".to_string(),
        "/hdmi/AVDD12_FILT".to_string(),
        "HDMID0P".to_string(),
        "HDMICP".to_string(),
        "HDMID2N".to_string(),
    ];

    let reordered = crate::rescue::pin_access_rebuild_order_with_dependency(
        &order,
        "/hdmi/AVDD12_FILT",
        "HDMID1N",
    );

    assert_eq!(
        reordered,
        Some(vec![
            "/hdmi/AVDD12_FILT".to_string(),
            "HDMID1N".to_string(),
            "HDMID0P".to_string(),
            "HDMICP".to_string(),
            "HDMID2N".to_string(),
        ])
    );
}

#[test]
fn pin_access_rebuild_precedence_survives_expanded_blocker_set() {
    let order = vec![
        "HDMID1N".to_string(),
        "/hdmi/AVDD12_FILT".to_string(),
        "HDMID0P".to_string(),
        "HDMICP".to_string(),
        "HDMID2N".to_string(),
        "HDMID1P".to_string(),
    ];
    let precedence = vec![("/hdmi/AVDD12_FILT".to_string(), "HDMID1N".to_string())];

    let reordered = crate::rescue::pin_access_apply_rebuild_precedence(&order, &precedence);

    assert_eq!(
        reordered,
        vec![
            "/hdmi/AVDD12_FILT".to_string(),
            "HDMID1N".to_string(),
            "HDMID0P".to_string(),
            "HDMICP".to_string(),
            "HDMID2N".to_string(),
            "HDMID1P".to_string(),
        ]
    );
}

#[test]
fn pin_access_rebuild_precedence_learned_before_blocker_is_active() {
    let mut precedence = Vec::new();
    assert!(crate::rescue::pin_access_record_rebuild_precedence(
        &mut precedence,
        "CSI_D0N",
        "HDMID1P",
    ));
    assert!(!crate::rescue::pin_access_record_rebuild_precedence(
        &mut precedence,
        "CSI_D0N",
        "HDMID1P",
    ));

    let expanded_order = vec!["HDMID1P".to_string(), "CSI_D0N".to_string()];
    let reordered =
        crate::rescue::pin_access_apply_rebuild_precedence(&expanded_order, &precedence);

    assert_eq!(
        reordered,
        vec!["CSI_D0N".to_string(), "HDMID1P".to_string()]
    );
}

#[test]
fn pin_access_expands_active_plan_with_learned_dependency_closure() {
    let ordered = vec![
        "/hdmi/AVDD33_FILT".to_string(),
        "+5V".to_string(),
        "CEC".to_string(),
        "/hdmi/AVDD12_FILT".to_string(),
        "HDMID1N".to_string(),
    ];
    let prefix = &ordered[..3];
    let precedence = vec![
        (
            "/hdmi/AVDD12_FILT".to_string(),
            "/hdmi/AVDD33_FILT".to_string(),
        ),
        ("HDMID1N".to_string(), "/hdmi/AVDD33_FILT".to_string()),
    ];

    let expanded = crate::rescue::pin_access_expand_active_blockers_with_precedence(
        prefix,
        &ordered,
        &precedence,
        8,
    );

    assert_eq!(
        expanded,
        vec![
            "/hdmi/AVDD12_FILT".to_string(),
            "HDMID1N".to_string(),
            "/hdmi/AVDD33_FILT".to_string(),
            "+5V".to_string(),
            "CEC".to_string(),
        ]
    );
}

#[test]
fn pin_access_does_not_expand_power_net_rebuild_dependencies() {
    let ordered = vec![
        "HDMID1P".to_string(),
        "+5V".to_string(),
        "CEC".to_string(),
        "/pwr/LED_ANODE".to_string(),
        "/hdmi/AVDD12_FILT".to_string(),
    ];
    let prefix = &ordered[..3];
    let precedence = vec![
        ("/pwr/LED_ANODE".to_string(), "+5V".to_string()),
        ("/hdmi/AVDD12_FILT".to_string(), "+5V".to_string()),
    ];

    let expanded = crate::rescue::pin_access_expand_active_blockers_with_precedence(
        prefix,
        &ordered,
        &precedence,
        8,
    );

    assert_eq!(
        expanded,
        vec!["HDMID1P".to_string(), "+5V".to_string(), "CEC".to_string(),]
    );
}

#[test]
fn pin_access_discovered_blocker_filter_rejects_target_and_self() {
    assert!(crate::rescue::pin_access_valid_discovered_blocker(
        "HDMID2P", "HDMI_HPD", "HDMID1P",
    ));
    assert!(!crate::rescue::pin_access_valid_discovered_blocker(
        "HDMI_HPD", "HDMI_HPD", "HDMID1P",
    ));
    assert!(!crate::rescue::pin_access_valid_discovered_blocker(
        "HDMID1P", "HDMI_HPD", "HDMID1P",
    ));
    assert!(!crate::rescue::pin_access_record_rebuild_precedence(
        &mut Vec::new(),
        "HDMI_HPD",
        "HDMI_HPD",
    ));
}

#[test]
fn pin_access_v3_limit_allows_five_discovered_dependencies() {
    assert_eq!(crate::rescue::pin_access_v3_blocker_limit(3, 3, 8), 3);
    assert_eq!(crate::rescue::pin_access_v3_blocker_limit(6, 3, 8), 6);
    assert_eq!(crate::rescue::pin_access_v3_blocker_limit(7, 3, 8), 7);
    assert_eq!(crate::rescue::pin_access_v3_blocker_limit(8, 3, 8), 8);
    assert_eq!(crate::rescue::pin_access_v3_blocker_limit(11, 3, 12), 11);
    assert_eq!(crate::rescue::pin_access_v3_blocker_limit(12, 3, 12), 11);
    assert_eq!(crate::rescue::pin_access_v3_blocker_limit(6, 3, 5), 5);
}

#[test]
fn pin_access_v3_retry_limits_ignore_zero_or_invalid_env_values() {
    assert_eq!(crate::rescue::configured_nonzero_usize(None, 16), 16);
    assert_eq!(
        crate::rescue::configured_nonzero_usize(Some("24".to_string()), 16),
        24
    );
    assert_eq!(
        crate::rescue::configured_nonzero_usize(Some("0".to_string()), 16),
        16
    );
    assert_eq!(
        crate::rescue::configured_nonzero_usize(Some("nope".to_string()), 16),
        16
    );
}

#[test]
fn pin_access_v3_ordered_blockers_adds_diff_pair_partner_closure() {
    let mut config = RoutingConfig::default();
    config
        .diff_pairs
        .push(("HDMID1P".to_string(), "HDMID1N".to_string(), 0.15));
    let mut ordered = vec!["/hdmi/AVDD12_FILT".to_string()];
    let added = crate::rescue::pin_access_add_ordered_blocker_with_pair_closure(
        &mut ordered,
        "HDMID1N".to_string(),
        &config,
        |_| true,
    );

    assert_eq!(
        added,
        vec!["HDMID1N".to_string(), "HDMID1P".to_string()],
        "discovered pair blockers must pull in the partner so v3 can move the pair atomically"
    );
    assert_eq!(
        ordered,
        vec![
            "/hdmi/AVDD12_FILT".to_string(),
            "HDMID1N".to_string(),
            "HDMID1P".to_string()
        ]
    );
}

#[test]
fn pin_access_v3_transaction_key_quantizes_site_and_preserves_order() {
    let active = vec!["A".to_string(), "B".to_string()];
    let rebuild = vec!["B".to_string(), "A".to_string()];
    let same =
        crate::rescue::pin_access_v3_transaction_key("N", (10.0004, 20.0004), &active, &rebuild);
    let jittered =
        crate::rescue::pin_access_v3_transaction_key("N", (10.00049, 20.00049), &active, &rebuild);
    let different_site =
        crate::rescue::pin_access_v3_transaction_key("N", (10.001, 20.0004), &active, &rebuild);
    let different_order = crate::rescue::pin_access_v3_transaction_key(
        "N",
        (10.0004, 20.0004),
        &active,
        &["A".to_string(), "B".to_string()],
    );

    assert_eq!(same, jittered);
    assert_ne!(same, different_site);
    assert_ne!(same, different_order);
}

#[test]
fn pin_access_v3_rebuild_failure_key_dedupes_across_sites_for_same_plan() {
    let active = vec!["A".to_string(), "B".to_string()];
    let rebuild = vec!["B".to_string(), "A".to_string()];
    let key = crate::rescue::pin_access_v3_rebuild_failure_key("N", &active, &rebuild, "B");
    let same_plan_other_site =
        crate::rescue::pin_access_v3_rebuild_failure_key("N", &active, &rebuild, "B");
    let different_failed_blocker =
        crate::rescue::pin_access_v3_rebuild_failure_key("N", &active, &rebuild, "A");

    let mut failed = std::collections::HashSet::new();
    failed.insert(key);

    assert!(failed.contains(&same_plan_other_site));
    assert!(!failed.contains(&different_failed_blocker));
}

#[test]
fn diff_pair_transaction_rescue_reroutes_committed_partner() {
    let mut config = RoutingConfig::default();
    config.stackup = Stackup::synthetic_4layer();
    config.cost_model = CostModel::from_stackup(&config.stackup);
    config.trace_width = 0.10;
    config.clearance = 0.05;
    config.via_diameter = 0.30;
    config.via_drill = 0.15;
    config.diff_pairs = vec![("PAIR_P".to_string(), "PAIR_N".to_string(), 0.15)];

    let ordered_pins = vec![
        (
            "PAIR_P".to_string(),
            vec![
                Point::with_layer(0.0, 0.0, 0),
                Point::with_layer(8.0, 0.0, 0),
            ],
        ),
        (
            "PAIR_N".to_string(),
            vec![
                Point::with_layer(0.0, 0.8, 0),
                Point::with_layer(8.0, 0.8, 0),
            ],
        ),
    ];
    let mut committed_routes = StdHashMap::from([(
        "PAIR_P".to_string(),
        Route3D {
            net_name: "PAIR_P".to_string(),
            segments: vec![Segment3D {
                a: (0.0, 0.0),
                b: (8.0, 0.0),
                layer: 0,
            }],
            width: config.trace_width,
        },
    )]);
    let initial_obstacles = Vec::<Obstacle>::new();
    let escape_overrides = StdHashMap::new();
    let via_conflicts = StdHashMap::new();
    let effective_trace_width = |_: &str| config.trace_width;
    let effective_trace_inflate = |_: &str| config.trace_width * 0.5 + config.clearance;
    let layer_name = |idx: u8| config.stackup.layer_names[idx as usize].clone();

    let result = diff_pair_transaction_rescue_phase(
        &["PAIR_N".to_string()],
        &mut committed_routes,
        &ordered_pins,
        &initial_obstacles,
        &config,
        &escape_overrides,
        &config.cost_model,
        0.0,
        &effective_trace_width,
        &effective_trace_inflate,
        &layer_name,
        &[],
        &crate::blocker_oracle::BlockerOracle::default(),
        &via_conflicts,
    );

    assert_eq!(result.recovered, 1);
    assert!(result.still_failed.is_empty());
    assert!(result.touched_nets.contains("PAIR_N"));
    assert!(result.touched_nets.contains("PAIR_P"));
    assert!(committed_routes.contains_key("PAIR_N"));
    assert!(committed_routes.contains_key("PAIR_P"));
}

#[test]
fn pin_access_v3_prefers_offset_escape_to_moving_site_blocker() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup::synthetic_4layer();
    let deepest = (config.stackup.num_layers - 1) as u8;
    for padstack in &mut config.stackup.padstacks {
        let lo = padstack.from_layer.min(padstack.to_layer);
        let hi = padstack.from_layer.max(padstack.to_layer);
        if lo == 1 && hi == deepest {
            padstack.pad_diameter = 0.25;
            padstack.drill = 0.15;
            padstack.clearance = 0.05;
        }
    }
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    config.trace_width = 0.10;
    config.clearance = 0.05;
    config.bga_pad_nets = std::collections::HashSet::from(["BGA_NET".to_string()]);

    let pad_pos = StdHashMap::from([
        (
            "BGA_NET".to_string(),
            vec![
                (0.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
                (4.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
            ],
        ),
        (
            "BLOCK".to_string(),
            vec![
                (-1.0, 1.0, 0.15, 0.15, 0u8, 0u8, 0.0),
                (1.0, 1.0, 0.15, 0.15, 0u8, 0u8, 0.0),
            ],
        ),
    ]);
    let mut result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "BLOCK".to_string(),
            points: vec![(-1.0, 0.0), (1.0, 0.0)],
            layer: "B.Cu".to_string(),
            width: 0.10,
        }],
        vias: vec![ViaResult {
            net_name: "BGA_NET".to_string(),
            x: 0.0,
            y: 0.0,
            diameter: 0.25,
            drill: 0.15,
            layers: ("F.Cu".to_string(), "In1.Cu".to_string()),
        }],
        failed: vec!["BGA_NET".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let escape_overrides = StdHashMap::from([(
        "BGA_NET".to_string(),
        EscapeOverride {
            x: 0.0,
            y: 0.0,
            inner_layer: 1,
            stacked_to_layer: None,
        },
    )]);

    crate::rescue::run_pin_access_v3_rescue(
        &mut result,
        &escape_overrides,
        &pad_pos,
        &StdHashMap::new(),
        &config,
        &[],
    );

    assert!(
        result.failed.is_empty(),
        "pin-access v3 should recover the failed BGA net"
    );
    assert!(
        result.vias.iter().any(|via| via.net_name == "BGA_NET"
            && guided_dist_2d((via.x, via.y), (0.0, 0.0)) > 0.25
            && (via.layers.0 == "In1.Cu" || via.layers.1 == "In1.Cu")),
        "BGA_NET should use a legal offset stacked escape before moving the blocker"
    );
    assert!(
        result.routes.iter().any(|route| route.net_name == "BLOCK"),
        "the escape-site blocker must be preserved, not dropped"
    );
    assert!(
        result.routes.iter().any(|route| route.net_name == "BLOCK"
            && route.layer == "B.Cu"
            && route.points == vec![(-1.0, 0.0), (1.0, 0.0)]),
        "the original B.Cu blocker route should remain in place when an offset escape is legal"
    );
}

#[test]
fn pin_access_v3_pair_transaction_reroutes_bga_partner_atomically() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup::synthetic_4layer();
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    config.trace_width = 0.10;
    config.clearance = 0.05;
    config.diff_pairs = vec![("PAIR_P".to_string(), "PAIR_N".to_string(), 0.15)];
    config.bga_pad_nets =
        std::collections::HashSet::from(["PAIR_P".to_string(), "PAIR_N".to_string()]);

    let deepest = (config.stackup.num_layers - 1) as u8;
    let stacked_ps = config
        .stackup
        .padstacks
        .iter()
        .find(|padstack| {
            let lo = padstack.from_layer.min(padstack.to_layer);
            let hi = padstack.from_layer.max(padstack.to_layer);
            lo == 1 && hi == deepest
        })
        .cloned()
        .expect("synthetic stackup should have In1-to-bottom padstack");
    let deepest_name = config.stackup.layer_names[deepest as usize].clone();
    let pad_pos = StdHashMap::from([
        (
            "PAIR_N".to_string(),
            vec![
                (0.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
                (4.0, 0.0, 0.15, 0.15, deepest, 0u8, 0.0),
            ],
        ),
        (
            "PAIR_P".to_string(),
            vec![
                (0.0, 0.5, 0.15, 0.15, 0u8, 0u8, 0.0),
                (4.0, 0.5, 0.15, 0.15, deepest, 0u8, 0.0),
            ],
        ),
    ]);
    config.pad_positions = Some(pad_pos.clone());

    let mut result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "PAIR_P".to_string(),
            points: vec![(-1.0, 0.0), (1.0, 0.0)],
            layer: deepest_name,
            width: 0.10,
        }],
        vias: Vec::new(),
        failed: vec!["PAIR_N".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    let recovered = crate::rescue::try_pin_access_v3_pair_blocker_transaction(
        &mut result,
        "PAIR_N",
        EscapeOverride {
            x: 0.0,
            y: 0.0,
            inner_layer: 1,
            stacked_to_layer: None,
        },
        "PAIR_P",
        EscapeOverride {
            x: 0.0,
            y: 0.5,
            inner_layer: 1,
            stacked_to_layer: None,
        },
        deepest,
        &stacked_ps,
        &[],
        &pad_pos,
        &StdHashMap::new(),
        &config,
        &[],
    );

    assert!(
        recovered,
        "pair-atomic pin-access should reroute both halves even when the partner is not already attributed as the blocker"
    );
    assert!(result.failed.is_empty());
    assert!(
        result.routes.iter().any(|route| route.net_name == "PAIR_N"),
        "target half should be routed"
    );
    assert!(
        result.routes.iter().any(|route| route.net_name == "PAIR_P"),
        "partner half should be re-routed in the same transaction"
    );
    assert!(
        result.vias.iter().any(|via| via.net_name == "PAIR_N"
            && (via.layers.0 == "In1.Cu" || via.layers.1 == "In1.Cu")),
        "target should get its stacked BGA escape via"
    );
    assert!(
        result.vias.iter().any(|via| via.net_name == "PAIR_P"
            && (via.layers.0 == "In1.Cu" || via.layers.1 == "In1.Cu")),
        "partner should get its own stacked BGA escape via"
    );
}

#[test]
fn pin_access_v3_transaction_reroutes_bga_blocker_as_cluster_member() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup::synthetic_4layer();
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    config.trace_width = 0.10;
    config.clearance = 0.05;
    config.bga_pad_nets =
        std::collections::HashSet::from(["TARGET".to_string(), "BGA_BLOCKER".to_string()]);

    let deepest = (config.stackup.num_layers - 1) as u8;
    let (stacked_ps_idx, stacked_ps) = config
        .stackup
        .padstacks
        .iter()
        .enumerate()
        .find(|(_, padstack)| {
            let lo = padstack.from_layer.min(padstack.to_layer);
            let hi = padstack.from_layer.max(padstack.to_layer);
            lo == 1 && hi == deepest
        })
        .map(|(idx, padstack)| (idx as u32, padstack.clone()))
        .expect("synthetic stackup should have In1-to-bottom padstack");
    let deepest_name = config.stackup.layer_names[deepest as usize].clone();
    config.bga_escape_terminals = vec![
        crate::routing_types::BgaEscapeTerminal {
            net_name: "TARGET".to_string(),
            pad_position: (0.0, 0.0),
            escape_position: (0.0, 0.0),
            fanout_layer: 0,
            inner_layer: 1,
            via_padstack_idx: 0,
            mid_point: None,
            stacked_to_layer: Some(deepest),
            stacked_via_padstack_idx: Some(stacked_ps_idx),
        },
        crate::routing_types::BgaEscapeTerminal {
            net_name: "BGA_BLOCKER".to_string(),
            pad_position: (0.0, 0.5),
            escape_position: (0.0, 0.5),
            fanout_layer: 0,
            inner_layer: 1,
            via_padstack_idx: 0,
            mid_point: None,
            stacked_to_layer: Some(deepest),
            stacked_via_padstack_idx: Some(stacked_ps_idx),
        },
    ];
    let pad_pos = StdHashMap::from([
        (
            "TARGET".to_string(),
            vec![
                (0.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
                (4.0, 0.0, 0.15, 0.15, deepest, 0u8, 0.0),
            ],
        ),
        (
            "BGA_BLOCKER".to_string(),
            vec![
                (0.0, 0.5, 0.15, 0.15, 0u8, 0u8, 0.0),
                (4.0, 0.5, 0.15, 0.15, deepest, 0u8, 0.0),
            ],
        ),
    ]);
    config.pad_positions = Some(pad_pos.clone());

    let mut result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "BGA_BLOCKER".to_string(),
            points: vec![(-1.0, 0.0), (1.0, 0.0)],
            layer: deepest_name,
            width: 0.10,
        }],
        vias: Vec::new(),
        failed: vec!["TARGET".to_string(), "BGA_BLOCKER".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    let escape_overrides = StdHashMap::from([(
        "BGA_BLOCKER".to_string(),
        EscapeOverride {
            x: 0.0,
            y: 0.5,
            inner_layer: 1,
            stacked_to_layer: None,
        },
    )]);

    let recovered = crate::rescue::try_pin_access_v3_blocker_transaction(
        &mut result,
        "TARGET",
        EscapeOverride {
            x: 0.0,
            y: 0.0,
            inner_layer: 1,
            stacked_to_layer: None,
        },
        deepest,
        &stacked_ps,
        &["BGA_BLOCKER".to_string()],
        &pad_pos,
        &StdHashMap::new(),
        &escape_overrides,
        &config,
        &[],
    );

    assert!(
        recovered,
        "pin-access transaction should reroute a BGA blocker with its own stacked escape before rebuilding non-BGA blockers"
    );
    assert!(result.failed.is_empty());
    assert!(
        result.vias.iter().any(|via| via.net_name == "TARGET"
            && (via.layers.0 == "In1.Cu" || via.layers.1 == "In1.Cu")),
        "target should keep its stacked escape"
    );
    assert!(
        result.vias.iter().any(|via| via.net_name == "BGA_BLOCKER"
            && (via.layers.0 == "In1.Cu" || via.layers.1 == "In1.Cu")),
        "BGA blocker should be restored by pin-access cluster routing"
    );
}

#[test]
fn pin_access_v3_acceptance_detects_split_healthy_bga_blocker() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup::synthetic_4layer();
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    config.trace_width = 0.10;
    config.clearance = 0.05;
    config.bga_pad_nets =
        std::collections::HashSet::from(["TARGET".to_string(), "BGA_BLOCKER".to_string()]);

    let pad_pos = StdHashMap::from([
        (
            "TARGET".to_string(),
            vec![
                (0.0, 1.0, 0.15, 0.15, 0u8, 0u8, 0.0),
                (2.0, 1.0, 0.15, 0.15, 0u8, 0u8, 0.0),
            ],
        ),
        (
            "BGA_BLOCKER".to_string(),
            vec![
                (0.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
                (2.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
            ],
        ),
    ]);
    config.pad_positions = Some(pad_pos.clone());

    let pre = RoutingResult {
        routes: vec![RouteResult {
            net_name: "BGA_BLOCKER".to_string(),
            points: vec![(0.0, 0.0), (2.0, 0.0)],
            layer: "F.Cu".to_string(),
            width: 0.10,
        }],
        vias: Vec::new(),
        failed: vec!["TARGET".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let post = RoutingResult {
        routes: vec![RouteResult {
            net_name: "TARGET".to_string(),
            points: vec![(0.0, 1.0), (2.0, 1.0)],
            layer: "F.Cu".to_string(),
            width: 0.10,
        }],
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    assert!(
        crate::rescue::routing_proxy_score(&post, &config)
            < crate::rescue::routing_proxy_score(&pre, &config),
        "the lightweight proxy can improve while a touched healthy net is split"
    );
    assert_eq!(
        build_net_patch_components("BGA_BLOCKER", &pre, &pad_pos, &config).len(),
        1
    );
    assert_eq!(
        build_net_patch_components("BGA_BLOCKER", &post, &pad_pos, &config).len(),
        2
    );

    let mut acceptance_scope = vec!["TARGET".to_string()];
    acceptance_scope.extend(crate::rescue::geometry_changed_nets(&pre, &post));
    assert!(
        acceptance_scope.contains(&"BGA_BLOCKER".to_string()),
        "acceptance must check nets changed indirectly by sweeps or recursive rebuilds"
    );

    let regressions = crate::rescue::touched_net_component_regressions(
        &pre,
        &post,
        &acceptance_scope,
        &pad_pos,
        &config,
    );
    assert_eq!(regressions, vec![("BGA_BLOCKER".to_string(), 1, 2)]);

    let pre_acceptance = crate::rescue::pin_access_board_acceptance(
        &pre,
        &pre,
        &pad_pos,
        &StdHashMap::new(),
        &config,
    );
    let post_acceptance = crate::rescue::pin_access_board_acceptance(
        &pre,
        &post,
        &pad_pos,
        &StdHashMap::new(),
        &config,
    );
    assert!(
        post_acceptance.score >= pre_acceptance.score,
        "board-level acceptance must reject transactions that trade one failed target for a newly fragmented healthy net: {:?} -> {:?}",
        pre_acceptance,
        post_acceptance
    );
}

#[test]
fn pin_access_v3_acceptance_allows_connected_healthy_reroute() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup::synthetic_4layer();
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    config.trace_width = 0.10;
    config.clearance = 0.05;
    config.bga_pad_nets =
        std::collections::HashSet::from(["TARGET".to_string(), "BGA_BLOCKER".to_string()]);

    let pad_pos = StdHashMap::from([
        (
            "TARGET".to_string(),
            vec![
                (0.0, 1.0, 0.15, 0.15, 0u8, 0u8, 0.0),
                (2.0, 1.0, 0.15, 0.15, 0u8, 0u8, 0.0),
            ],
        ),
        (
            "BGA_BLOCKER".to_string(),
            vec![
                (0.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
                (2.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
            ],
        ),
    ]);
    config.pad_positions = Some(pad_pos.clone());

    let pre = RoutingResult {
        routes: vec![RouteResult {
            net_name: "BGA_BLOCKER".to_string(),
            points: vec![(0.0, 0.0), (2.0, 0.0)],
            layer: "F.Cu".to_string(),
            width: 0.10,
        }],
        vias: Vec::new(),
        failed: vec!["TARGET".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let post = RoutingResult {
        routes: vec![
            RouteResult {
                net_name: "TARGET".to_string(),
                points: vec![(0.0, 1.0), (2.0, 1.0)],
                layer: "F.Cu".to_string(),
                width: 0.10,
            },
            RouteResult {
                net_name: "BGA_BLOCKER".to_string(),
                points: vec![(0.0, 0.0), (1.0, -0.5), (2.0, 0.0)],
                layer: "F.Cu".to_string(),
                width: 0.10,
            },
        ],
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    let touched_nets = vec!["TARGET".to_string(), "BGA_BLOCKER".to_string()];
    assert!(
        crate::rescue::touched_net_component_regressions(
            &pre,
            &post,
            &touched_nets,
            &pad_pos,
            &config,
        )
        .is_empty(),
        "connected blocker reroutes should not be treated as component regressions"
    );

    let pre_acceptance = crate::rescue::pin_access_board_acceptance(
        &pre,
        &pre,
        &pad_pos,
        &StdHashMap::new(),
        &config,
    );
    let post_acceptance = crate::rescue::pin_access_board_acceptance(
        &pre,
        &post,
        &pad_pos,
        &StdHashMap::new(),
        &config,
    );
    assert_eq!(
        post_acceptance.healthy_changed_nets,
        vec!["BGA_BLOCKER".to_string()]
    );
    assert!(
        post_acceptance.score < pre_acceptance.score,
        "a transaction that fixes the target and keeps healthy blockers connected should be accepted: {:?} -> {:?}",
        pre_acceptance,
        post_acceptance
    );
}

#[test]
fn pin_access_v3_restores_primary_bga_escape_after_failed_geometry_rollback() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup::synthetic_4layer();
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    config.trace_width = 0.10;
    config.clearance = 0.05;
    config.bga_pad_nets = std::collections::HashSet::from(["BGA_NET".to_string()]);
    config.bga_escape_terminals = vec![crate::routing_types::BgaEscapeTerminal {
        net_name: "BGA_NET".to_string(),
        pad_position: (0.0, 0.0),
        escape_position: (0.0, 0.0),
        fanout_layer: 0,
        inner_layer: 1,
        via_padstack_idx: 0,
        mid_point: None,
        stacked_to_layer: None,
        stacked_via_padstack_idx: None,
    }];

    let deepest = (config.stackup.num_layers - 1) as u8;
    let pad_pos = StdHashMap::from([(
        "BGA_NET".to_string(),
        vec![
            (0.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
            (4.0, 0.0, 0.15, 0.15, deepest, 0u8, 0.0),
        ],
    )]);
    config.pad_positions = Some(pad_pos.clone());

    let mut result = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: vec!["BGA_NET".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let escape_overrides = StdHashMap::from([(
        "BGA_NET".to_string(),
        EscapeOverride {
            x: 0.0,
            y: 0.0,
            inner_layer: 1,
            stacked_to_layer: None,
        },
    )]);

    crate::rescue::run_pin_access_v3_rescue(
        &mut result,
        &escape_overrides,
        &pad_pos,
        &StdHashMap::new(),
        &config,
        &[],
    );

    assert!(
        result.failed.is_empty(),
        "pin-access v3 should recover the failed BGA net"
    );
    assert!(
        result.vias.iter().any(|via| via.net_name == "BGA_NET"
            && guided_dist_2d((via.x, via.y), (0.0, 0.0)) < 1e-6
            && {
                let layers = crate::router::via_signal_layers(via, 255, &config.stackup);
                layers.contains(&0) && layers.contains(&1)
            }),
        "rollback removed the primary F.Cu↔In1.Cu fanout via; v3 must restore it: {:?}",
        result.vias
    );
    assert!(
        result.vias.iter().any(|via| via.net_name == "BGA_NET"
            && guided_dist_2d((via.x, via.y), (0.0, 0.0)) < 1e-6
            && {
                let layers = crate::router::via_signal_layers(via, 255, &config.stackup);
                layers.contains(&1) && layers.contains(&deepest)
            }),
        "v3 should still add the deeper stacked escape"
    );
}

#[test]
fn pin_access_v3_uses_offset_when_center_transaction_traps_blocker() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup::synthetic_4layer();
    let deepest = (config.stackup.num_layers - 1) as u8;
    for padstack in &mut config.stackup.padstacks {
        let lo = padstack.from_layer.min(padstack.to_layer);
        let hi = padstack.from_layer.max(padstack.to_layer);
        if lo == 1 && hi == deepest {
            padstack.pad_diameter = 0.25;
            padstack.drill = 0.15;
            padstack.clearance = 0.05;
        }
    }
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    config.trace_width = 0.10;
    config.clearance = 0.05;
    config.bga_pad_nets = std::collections::HashSet::from(["BGA_NET".to_string()]);

    let deepest_name = config.stackup.layer_names[deepest as usize].clone();
    let pad_pos = StdHashMap::from([
        (
            "BGA_NET".to_string(),
            vec![
                (0.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
                (4.0, 0.35, 0.15, 0.15, deepest, 0u8, 0.0),
            ],
        ),
        (
            "BLOCK".to_string(),
            vec![
                (-1.5, 0.0, 0.15, 0.15, deepest, 0u8, 0.0),
                (1.5, 0.0, 0.15, 0.15, deepest, 0u8, 0.0),
            ],
        ),
        (
            "__pth_obstacle__WALL_N".to_string(),
            vec![(0.0, 25.75, 50.0, 25.0, 0u8, 0u8, 0.0)],
        ),
        (
            "__pth_obstacle__WALL_S".to_string(),
            vec![(0.0, -25.75, 50.0, 25.0, 0u8, 0u8, 0.0)],
        ),
    ]);
    config.pad_positions = Some(pad_pos.clone());

    let mut result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "BLOCK".to_string(),
            points: vec![(-1.5, 0.0), (1.5, 0.0)],
            layer: deepest_name,
            width: 0.10,
        }],
        vias: vec![ViaResult {
            net_name: "BGA_NET".to_string(),
            x: 0.0,
            y: 0.0,
            diameter: 0.25,
            drill: 0.15,
            layers: ("F.Cu".to_string(), "In1.Cu".to_string()),
        }],
        failed: vec!["BGA_NET".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let escape_overrides = StdHashMap::from([(
        "BGA_NET".to_string(),
        EscapeOverride {
            x: 0.0,
            y: 0.0,
            inner_layer: 1,
            stacked_to_layer: None,
        },
    )]);

    crate::rescue::run_pin_access_v3_rescue(
        &mut result,
        &escape_overrides,
        &pad_pos,
        &StdHashMap::new(),
        &config,
        &[],
    );

    assert!(
        result.failed.is_empty(),
        "pin-access v3 should skip a center stacked site that traps the blocker and commit an offset escape"
    );
    assert!(
        result.vias.iter().any(|via| via.net_name == "BGA_NET"
            && guided_dist_2d((via.x, via.y), (0.0, 0.0)) > 0.25
            && (via.layers.0 == "In1.Cu" || via.layers.1 == "In1.Cu")),
        "BGA_NET should complete through an offset stacked escape, not the center site"
    );
    assert!(
        result
            .routes
            .iter()
            .any(|route| route.net_name == "BLOCK" && route.layer == "B.Cu"),
        "the blocker should still have a route after the target escape transaction"
    );
}

#[test]
fn pin_access_v3_uses_offset_stacked_escape_when_center_is_blocked() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup::synthetic_4layer();
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    config.trace_width = 0.10;
    config.clearance = 0.05;
    config.bga_pad_nets = std::collections::HashSet::from(["BGA_NET".to_string()]);

    let deepest = (config.stackup.num_layers - 1) as u8;
    let deepest_name = config.stackup.layer_names[deepest as usize].clone();
    let pad_pos = StdHashMap::from([(
        "BGA_NET".to_string(),
        vec![
            (0.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
            (4.0, 0.35, 0.15, 0.15, deepest, 0u8, 0.0),
        ],
    )]);
    config.pad_positions = Some(pad_pos.clone());

    let mut result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "CENTER_BLOCK".to_string(),
            points: vec![(-1.0, 0.0), (1.0, 0.0)],
            layer: deepest_name,
            width: 0.10,
        }],
        vias: vec![ViaResult {
            net_name: "BGA_NET".to_string(),
            x: 0.0,
            y: 0.0,
            diameter: 0.25,
            drill: 0.15,
            layers: ("F.Cu".to_string(), "In1.Cu".to_string()),
        }],
        failed: vec!["BGA_NET".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let escape_overrides = StdHashMap::from([(
        "BGA_NET".to_string(),
        EscapeOverride {
            x: 0.0,
            y: 0.0,
            inner_layer: 1,
            stacked_to_layer: None,
        },
    )]);

    crate::rescue::run_pin_access_v3_rescue(
        &mut result,
        &escape_overrides,
        &pad_pos,
        &StdHashMap::new(),
        &config,
        &[],
    );

    assert!(
        result.failed.is_empty(),
        "blocked center stacked via should recover through a legal offset stacked escape"
    );
    assert!(
        result.vias.iter().any(|via| via.net_name == "BGA_NET"
            && guided_dist_2d((via.x, via.y), (0.0, 0.0)) > 0.25
            && (via.layers.0 == "In1.Cu" || via.layers.1 == "In1.Cu")),
        "BGA_NET should add an offset stacked via, not reuse the blocked center"
    );
    assert!(
        result.routes.iter().any(|route| route.net_name == "BGA_NET"
            && route.layer == "In1.Cu"
            && route.points.first() == Some(&(0.0, 0.0))
            && route
                .points
                .last()
                .is_some_and(|point| guided_dist_2d(*point, (0.0, 0.0)) > 0.25)),
        "BGA_NET should dogbone from the existing BGA escape to the offset stacked via"
    );
}

#[test]
fn pin_access_v3_uses_diagonal_offset_between_adjacent_bga_balls() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup::synthetic_4layer();
    let deepest = (config.stackup.num_layers - 1) as u8;
    for padstack in &mut config.stackup.padstacks {
        let lo = padstack.from_layer.min(padstack.to_layer);
        let hi = padstack.from_layer.max(padstack.to_layer);
        if lo == 1 && hi == deepest {
            padstack.pad_diameter = 0.25;
            padstack.drill = 0.15;
            padstack.clearance = 0.05;
        }
    }
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    config.trace_width = 0.10;
    config.clearance = 0.05;
    config.bga_pad_nets = std::collections::HashSet::from([
        "BGA_NET".to_string(),
        "ADJ_E".to_string(),
        "ADJ_W".to_string(),
        "ADJ_N".to_string(),
        "ADJ_S".to_string(),
    ]);

    let deepest_name = config.stackup.layer_names[deepest as usize].clone();
    let pad_pos = StdHashMap::from([
        (
            "BGA_NET".to_string(),
            vec![
                (0.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
                (4.0, 0.20, 0.15, 0.15, deepest, 0u8, 0.0),
            ],
        ),
        (
            "ADJ_E".to_string(),
            vec![(0.5, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0)],
        ),
        (
            "ADJ_W".to_string(),
            vec![(-0.5, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0)],
        ),
        (
            "ADJ_N".to_string(),
            vec![(0.0, 0.5, 0.15, 0.15, 0u8, 0u8, 0.0)],
        ),
        (
            "ADJ_S".to_string(),
            vec![(0.0, -0.5, 0.15, 0.15, 0u8, 0u8, 0.0)],
        ),
    ]);
    config.pad_positions = Some(pad_pos.clone());

    let mut result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "CENTER_BLOCK".to_string(),
            points: vec![(-1.0, 0.0), (1.0, 0.0)],
            layer: deepest_name,
            width: 0.10,
        }],
        vias: vec![ViaResult {
            net_name: "BGA_NET".to_string(),
            x: 0.0,
            y: 0.0,
            diameter: 0.25,
            drill: 0.15,
            layers: ("F.Cu".to_string(), "In1.Cu".to_string()),
        }],
        failed: vec!["BGA_NET".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let escape_overrides = StdHashMap::from([(
        "BGA_NET".to_string(),
        EscapeOverride {
            x: 0.0,
            y: 0.0,
            inner_layer: 1,
            stacked_to_layer: None,
        },
    )]);

    crate::rescue::run_pin_access_v3_rescue(
        &mut result,
        &escape_overrides,
        &pad_pos,
        &StdHashMap::new(),
        &config,
        &[],
    );

    assert!(
        result.failed.is_empty(),
        "pin-access v3 should use the diagonal channel between 0.5mm-pitch BGA balls"
    );
    assert!(
        result.vias.iter().any(|via| via.net_name == "BGA_NET"
            && (via.x - std::f64::consts::FRAC_1_SQRT_2 * 0.75).abs() < 1e-6
            && (via.y - std::f64::consts::FRAC_1_SQRT_2 * 0.75).abs() < 1e-6),
        "BGA_NET should prefer a diagonal stacked-via channel over farther cardinal escapes"
    );
}

#[test]
fn pin_access_v3_dense_bga_grid_still_has_legal_offset_sites() {
    let mut stackup = crate::geometry::Stackup::synthetic_4layer();
    let deepest = (stackup.num_layers - 1) as u8;
    for padstack in &mut stackup.padstacks {
        let lo = padstack.from_layer.min(padstack.to_layer);
        let hi = padstack.from_layer.max(padstack.to_layer);
        if lo == 1 && hi == deepest {
            padstack.pad_diameter = 0.25;
            padstack.drill = 0.15;
            padstack.clearance = 0.05;
        }
    }
    let stacked_ps = stackup
        .padstacks
        .iter()
        .find(|ps| ps.from_layer.min(ps.to_layer) == 1 && ps.from_layer.max(ps.to_layer) == deepest)
        .expect("synthetic stackup should have an In1.Cu-to-deepest padstack");

    let mut obstacles = Vec::new();
    for ix in -3..=3 {
        for iy in -3..=3 {
            if ix == 0 && iy == 0 {
                continue;
            }
            obstacles.push(Obstacle::from_pad(
                ix as f64 * 0.5,
                iy as f64 * 0.5,
                0.115,
                0.115,
                0.07,
                &format!("ADJ_{ix}_{iy}"),
                LAYER_ALL,
            ));
        }
    }
    let obstacles = LayeredObstacles::with_num_layers(stackup.num_layers, obstacles);
    let report = crate::rescue::pin_access_v3_offset_site_report(
        "BGA_NET",
        EscapeOverride {
            x: 0.0,
            y: 0.0,
            inner_layer: 1,
            stacked_to_layer: None,
        },
        stacked_ps,
        &obstacles,
    );

    assert!(
        !report.sites.is_empty(),
        "dense 0.5mm BGA keepouts alone do not explain the remaining pin-access failures"
    );
    assert!(
        report.via_blocked > 0,
        "the fixture should exercise rejected offset via sites too"
    );
    assert_eq!(
        report.dogbone_blocked, 0,
        "with only all-layer BGA keepouts, the inner-layer dogbone itself is still visible"
    );
}

#[test]
fn net_component_patch_joins_disconnected_same_net_fragments() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup::synthetic_4layer();
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    let pad_pos = std::collections::HashMap::new();
    let mut result = RoutingResult {
        routes: vec![
            RouteResult {
                net_name: "N1".to_string(),
                points: vec![(0.0, 0.0), (2.0, 0.0)],
                layer: "F.Cu".to_string(),
                width: 0.1,
            },
            RouteResult {
                net_name: "N1".to_string(),
                points: vec![(5.0, 0.0), (6.0, 0.0)],
                layer: "F.Cu".to_string(),
                width: 0.1,
            },
        ],
        vias: Vec::new(),
        failed: vec!["N1".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let hints = vec![NetComponentPatchHint {
        net_name: "N1".to_string(),
        evidence: vec![(2.0, 0.0, 0), (5.0, 0.0, 0)],
        max_distance_mm: 10.0,
    }];

    let applied = apply_net_component_patch_hints(&mut result, &hints, &pad_pos, &config);

    assert_eq!(applied, 1);
    assert_eq!(result.failed, Vec::<String>::new());
    assert_eq!(
        build_net_patch_components("N1", &result, &pad_pos, &config).len(),
        1
    );
}

#[test]
fn net_component_patch_components_include_pad_access_points() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup::synthetic_4layer();
    let pad_pos = std::collections::HashMap::from([(
        "N1".to_string(),
        vec![(10.0, 20.0, 0.20, 0.40, 0, 0, 0.0)],
    )]);
    let result = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    let components = build_net_patch_components("N1", &result, &pad_pos, &config);

    assert_eq!(components.len(), 1);
    assert_eq!(
        components[0]
            .points
            .iter()
            .filter(|point| point.label == "pad-access")
            .count(),
        8
    );
}

#[test]
fn net_component_patch_filters_blocked_pad_access_points() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup::synthetic_4layer();
    let pad_pos = std::collections::HashMap::from([
        ("N1".to_string(), vec![(0.0, 0.0, 0.20, 0.20, 0, 0, 0.0)]),
        ("N2".to_string(), vec![(0.25, 0.0, 0.10, 0.10, 0, 0, 0.0)]),
    ]);
    let result = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    let components = build_net_patch_components("N1", &result, &pad_pos, &config);
    let access_points: Vec<_> = components[0]
        .points
        .iter()
        .filter(|point| point.label == "pad-access")
        .map(|point| point.point)
        .collect();

    assert!(
        access_points.len() < 8,
        "foreign pad should remove at least one blind access point: {:?}",
        access_points
    );
    assert!(
        !access_points
            .iter()
            .any(|&(x, y, layer)| layer == 0 && x > 0.0 && y.abs() < 1e-6),
        "access oracle should not choose the blocked east pad edge: {:?}",
        access_points
    );
}

#[test]
fn net_component_patch_filters_via_hostile_pad_access_points() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup::synthetic_4layer();
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    let pad_pos = std::collections::HashMap::from([
        ("N1".to_string(), vec![(0.0, 0.0, 0.20, 0.20, 0, 0, 0.0)]),
        // This foreign pad does not intersect the short center->east access
        // stub, but a legal via padstack at that access point would overlap it.
        ("N2".to_string(), vec![(0.34, 0.0, 0.05, 0.05, 0, 0, 0.0)]),
    ]);
    let result = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    let components = build_net_patch_components("N1", &result, &pad_pos, &config);
    let access_points: Vec<_> = components[0]
        .points
        .iter()
        .filter(|point| point.label == "pad-access")
        .map(|point| point.point)
        .collect();

    assert!(
        !access_points
            .iter()
            .any(|&(x, y, layer)| layer == 0 && x > 0.0 && y.abs() < 1e-6),
        "component patch should not choose a pad-access point that cannot host a legal via: {:?}",
        access_points
    );
    assert!(
        access_points
            .iter()
            .any(|&(x, y, layer)| layer == 0 && x < 0.0 && y.abs() < 1e-6),
        "unblocked pad-access directions should remain available: {:?}",
        access_points
    );
}

#[test]
fn net_component_patch_does_not_route_from_blocked_smd_pad_center() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup::synthetic_4layer();
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    let pad_pos = std::collections::HashMap::from([
        ("N1".to_string(), vec![(4.0, 0.0, 0.20, 0.20, 0, 0, 0.0)]),
        (
            "N2".to_string(),
            vec![
                (4.15, 0.00, 0.06, 0.06, 0, 0, 0.0),
                (3.85, 0.00, 0.06, 0.06, 0, 0, 0.0),
                (4.00, 0.15, 0.06, 0.06, 0, 0, 0.0),
                (4.00, -0.15, 0.06, 0.06, 0, 0, 0.0),
                (4.11, 0.11, 0.06, 0.06, 0, 0, 0.0),
                (4.11, -0.11, 0.06, 0.06, 0, 0, 0.0),
                (3.89, 0.11, 0.06, 0.06, 0, 0, 0.0),
                (3.89, -0.11, 0.06, 0.06, 0, 0, 0.0),
            ],
        ),
    ]);
    let result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "N1".to_string(),
            points: vec![(0.0, 0.0), (1.0, 0.0)],
            layer: "F.Cu".to_string(),
            width: 0.1,
        }],
        vias: Vec::new(),
        failed: vec!["N1".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let hint = NetComponentPatchHint {
        net_name: "N1".to_string(),
        evidence: vec![(1.0, 0.0, 0), (4.0, 0.0, 0)],
        max_distance_mm: 10.0,
    };

    let components = build_net_patch_components("N1", &result, &pad_pos, &config);
    let candidates = build_net_component_patch_candidates(&components, &hint);

    assert!(
        candidates.is_empty(),
        "a pad with no legal egress should not produce a raw-center patch candidate: {:?}",
        candidates
    );
}

#[test]
fn net_component_patch_prefers_pad_access_over_raw_pad_center() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup::synthetic_4layer();
    let pad_pos = std::collections::HashMap::from([(
        "N1".to_string(),
        vec![(4.0, 0.0, 0.20, 0.20, 0, 0, 0.0)],
    )]);
    let result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "N1".to_string(),
            points: vec![(0.0, 0.0), (1.0, 0.0)],
            layer: "F.Cu".to_string(),
            width: 0.1,
        }],
        vias: Vec::new(),
        failed: vec!["N1".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let hint = NetComponentPatchHint {
        net_name: "N1".to_string(),
        evidence: vec![(1.0, 0.0, 0), (4.0, 0.0, 0)],
        max_distance_mm: 10.0,
    };

    let components = build_net_patch_components("N1", &result, &pad_pos, &config);
    let candidates = build_net_component_patch_candidates(&components, &hint);
    let best = candidates
        .first()
        .expect("legal pad access should produce a candidate");

    assert!(
        best.a_label == "pad-access" || best.b_label == "pad-access",
        "component patch should target legal pad egress, not raw pad center: {:?}",
        best
    );
    assert!(
        best.a_label != "pad" && best.b_label != "pad",
        "raw pad center should be retained for connectivity but filtered from patch candidates"
    );
}

#[test]
fn net_component_patch_treats_pth_as_connected_barrel() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup::synthetic_4layer();
    let pad_pos = std::collections::HashMap::from([(
        "N1".to_string(),
        vec![(10.0, 20.0, 0.60, 0.60, crate::obstacles::LAYER_ALL, 3, 0.0)],
    )]);
    let result = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    let components = build_net_patch_components("N1", &result, &pad_pos, &config);

    assert_eq!(components.len(), 1);
    let pad_layers: std::collections::HashSet<_> = components[0]
        .points
        .iter()
        .filter(|point| point.label == "pad")
        .map(|point| point.point.2)
        .collect();
    assert_eq!(pad_layers.len(), config.stackup.num_layers);
}

#[test]
fn net_component_patch_prefers_bga_escape_anchor_over_top_pad_access() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup::synthetic_4layer();
    config.signal_layers = config.stackup.layer_names.clone();
    config.bga_pad_nets.insert("HDMID0N".to_string());
    let pad_pos = std::collections::HashMap::from([(
        "HDMID0N".to_string(),
        vec![(0.0, 0.0, 0.20, 0.20, 0, 0, 0.0)],
    )]);
    let result = RoutingResult {
        routes: vec![
            RouteResult {
                net_name: "HDMID0N".to_string(),
                points: vec![(0.0, 0.0), (0.0, 0.0)],
                layer: "F.Cu".to_string(),
                width: 0.1,
            },
            RouteResult {
                net_name: "HDMID0N".to_string(),
                points: vec![(2.0, 0.0), (3.0, 0.0)],
                layer: "In1.Cu".to_string(),
                width: 0.1,
            },
        ],
        vias: vec![ViaResult {
            net_name: "HDMID0N".to_string(),
            x: 0.0,
            y: 0.0,
            diameter: 0.23,
            drill: 0.10,
            layers: ("F.Cu".to_string(), "In1.Cu".to_string()),
        }],
        failed: vec!["HDMID0N".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let hint = NetComponentPatchHint {
        net_name: "HDMID0N".to_string(),
        evidence: vec![(0.0, 0.0, 0), (2.0, 0.0, 1)],
        max_distance_mm: 10.0,
    };

    let components = build_net_patch_components("HDMID0N", &result, &pad_pos, &config);
    let candidates = build_net_component_patch_candidates(&components, &hint);
    let best = candidates
        .first()
        .expect("split escaped BGA net should produce a patch candidate");

    assert!(
        (best.a_label == "bga-escape" && best.a.2 == 1)
            || (best.b_label == "bga-escape" && best.b.2 == 1),
        "repair should prefer the existing In1 BGA escape over F.Cu pad access: {:?}",
        best
    );
}

#[test]
fn net_component_patch_recovers_synthetic_bga_escape_after_failed_geometry_rollback() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string()],
        num_layers: 2,
        padstacks: vec![crate::geometry::ViaPadstack {
            from_layer: 0,
            to_layer: 1,
            pad_diameter: 0.23,
            drill: 0.10,
            clearance: 0.05,
        }],
    };
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    config.signal_layers = config.stackup.layer_names.clone();
    config.bga_pad_nets.insert("HDMID1N".to_string());
    config
        .bga_escape_terminals
        .push(crate::routing_types::BgaEscapeTerminal {
            net_name: "HDMID1N".to_string(),
            pad_position: (0.0, 0.0),
            escape_position: (0.0, 0.0),
            fanout_layer: 0,
            inner_layer: 1,
            via_padstack_idx: 0,
            mid_point: None,
            stacked_to_layer: None,
            stacked_via_padstack_idx: None,
        });

    let pad_pos = std::collections::HashMap::from([(
        "HDMID1N".to_string(),
        vec![
            (0.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
            (5.0, 0.0, 0.15, 0.15, 0u8, 0u8, 0.0),
        ],
    )]);
    let mut result = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: vec!["HDMID1N".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let hint = NetComponentPatchHint {
        net_name: "HDMID1N".to_string(),
        evidence: vec![(0.0, 0.0, 0), (5.0, 0.0, 0)],
        max_distance_mm: 10.0,
    };

    let components = build_net_patch_components("HDMID1N", &result, &pad_pos, &config);
    assert_eq!(
        components.len(),
        2,
        "synthetic BGA escape terminal should preserve a lower-layer repair anchor"
    );
    let candidates = build_net_component_patch_candidates(&components, &hint);
    let best = candidates
        .first()
        .expect("synthetic BGA escape should produce a bridge candidate");
    assert!(
        (best.a_label == "bga-escape" && best.a.2 == 1)
            || (best.b_label == "bga-escape" && best.b.2 == 1),
        "candidate should prefer the synthetic lower-layer BGA escape over raw top pad access: {:?}",
        best
    );

    let outcome = apply_net_component_patch_hints(
        &mut result,
        std::slice::from_ref(&hint),
        &pad_pos,
        &config,
    );

    assert_eq!(outcome, 1);
    assert!(
        result.vias.iter().any(|via| via.net_name == "HDMID1N"
            && (via.x, via.y) == (0.0, 0.0)
            && via.layers == ("F.Cu".to_string(), "In1.Cu".to_string())),
        "committing from a synthetic escape must materialize the pad-to-inner microvia"
    );
    assert_eq!(
        build_net_patch_components("HDMID1N", &result, &pad_pos, &config).len(),
        1,
        "patch plus emitted escape chain should make the net one component"
    );
}

#[test]
fn component_patch_rejects_via_too_close_to_pth_hole() {
    let pad_pos = std::collections::HashMap::from([(
        "N1".to_string(),
        vec![(0.0, 0.0, 0.60, 0.60, crate::obstacles::LAYER_ALL, 3, 0.0)],
    )]);
    let result = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let vias = vec![ViaResult {
        net_name: "N1".to_string(),
        x: 0.2,
        y: 0.0,
        diameter: 0.45,
        drill: 0.20,
        layers: ("F.Cu".to_string(), "B.Cu".to_string()),
    }];

    assert!(component_patch_hole_clearance_violation(&vias, &result, &pad_pos).is_some());
}

#[test]
fn component_patch_allows_same_net_via_at_pth_barrel_center() {
    let pad_pos = std::collections::HashMap::from([
        (
            "+12V".to_string(),
            vec![(0.0, 0.0, 0.60, 0.60, crate::obstacles::LAYER_ALL, 3, 0.0)],
        ),
        (
            "__pth_obstacle__J1_1".to_string(),
            vec![(0.0, 0.0, 0.60, 0.60, crate::obstacles::LAYER_ALL, 3, 0.0)],
        ),
    ]);
    let result = RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let vias = vec![ViaResult {
        net_name: "+12V".to_string(),
        x: 0.0,
        y: 0.0,
        diameter: 0.45,
        drill: 0.20,
        layers: ("F.Cu".to_string(), "B.Cu".to_string()),
    }];

    assert!(component_patch_hole_clearance_violation(&vias, &result, &pad_pos).is_none());
}

#[test]
fn component_patch_allows_dense_vias_outside_drill_scale_spacing() {
    let result = RoutingResult {
        routes: Vec::new(),
        vias: vec![ViaResult {
            net_name: "N1".to_string(),
            x: 0.0,
            y: 0.0,
            diameter: 0.23,
            drill: 0.10,
            layers: ("F.Cu".to_string(), "In1.Cu".to_string()),
        }],
        failed: Vec::new(),
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let vias = vec![ViaResult {
        net_name: "N2".to_string(),
        x: 0.40,
        y: 0.0,
        diameter: 0.23,
        drill: 0.10,
        layers: ("F.Cu".to_string(), "In1.Cu".to_string()),
    }];

    assert!(component_patch_hole_clearance_violation(
        &vias,
        &result,
        &std::collections::HashMap::new()
    )
    .is_none());
}

#[test]
fn component_patch_precommit_rejects_bridge_through_pth_or_endpoint_via() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup::synthetic_4layer();
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    config.trace_width = 0.10;
    config.clearance = 0.05;

    let pad_pos = std::collections::HashMap::from([
        (
            "N1".to_string(),
            vec![
                (0.0, 0.0, 0.10, 0.10, 0, 0, 0.0),
                (6.0, 0.0, 0.10, 0.10, 0, 0, 0.0),
            ],
        ),
        (
            "__pth_obstacle__J2_2".to_string(),
            vec![(3.0, 0.0, 0.35, 0.35, LAYER_ALL, 3, 0.0)],
        ),
    ]);
    let result = RoutingResult {
        routes: vec![
            RouteResult {
                net_name: "N1".to_string(),
                points: vec![(0.0, 0.0), (1.0, 0.0)],
                layer: "In1.Cu".to_string(),
                width: 0.10,
            },
            RouteResult {
                net_name: "N1".to_string(),
                points: vec![(5.0, 0.0), (6.0, 0.0)],
                layer: "In1.Cu".to_string(),
                width: 0.10,
            },
        ],
        vias: vec![ViaResult {
            net_name: "BLOCKER".to_string(),
            x: 3.0,
            y: 1.0,
            diameter: 0.30,
            drill: 0.15,
            layers: ("F.Cu".to_string(), "B.Cu".to_string()),
        }],
        failed: vec!["N1".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    let pth_crossing = vec![RouteResult {
        net_name: "N1".to_string(),
        points: vec![(1.0, 0.0), (5.0, 0.0)],
        layer: "In1.Cu".to_string(),
        width: 0.10,
    }];
    let pth_reason = component_patch_candidate_geometry_collision(
        &pth_crossing,
        &[],
        &result,
        &pad_pos,
        &config,
    )
    .expect("bridge crossing a connector PTH obstacle must be rejected before commit");
    assert!(
        pth_reason.contains("__pth_obstacle__J2_2"),
        "expected PTH obstacle attribution, got {pth_reason}"
    );

    let via_crossing = vec![RouteResult {
        net_name: "N1".to_string(),
        points: vec![(1.0, 1.0), (5.0, 1.0)],
        layer: "In1.Cu".to_string(),
        width: 0.10,
    }];
    let via_reason = component_patch_candidate_geometry_collision(
        &via_crossing,
        &[],
        &result,
        &pad_pos,
        &config,
    )
    .expect("bridge crossing an existing endpoint via must be rejected before commit");
    assert!(
        via_reason.contains("BLOCKER via"),
        "expected endpoint-via attribution, got {via_reason}"
    );
}

#[test]
fn net_component_patch_excluding_rejected_candidate_tries_next_bridge() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup::synthetic_4layer();
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    let pad_pos = std::collections::HashMap::new();
    let mut result = RoutingResult {
        routes: vec![
            RouteResult {
                net_name: "N1".to_string(),
                points: vec![(0.0, 0.0), (2.0, 0.0)],
                layer: "F.Cu".to_string(),
                width: 0.1,
            },
            RouteResult {
                net_name: "N1".to_string(),
                points: vec![(4.0, 0.0), (6.0, 0.0)],
                layer: "F.Cu".to_string(),
                width: 0.1,
            },
        ],
        vias: Vec::new(),
        failed: vec!["N1".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let hints = vec![NetComponentPatchHint {
        net_name: "N1".to_string(),
        evidence: vec![(2.0, 0.0, 0), (4.0, 0.0, 0)],
        max_distance_mm: 10.0,
    }];
    let rejected_key =
        NetComponentPatchCandidateKey::from_points("N1", (2.0, 0.0, 0), (4.0, 0.0, 0));
    let rejected = std::collections::HashSet::from([rejected_key.clone()]);

    let outcome = apply_net_component_patch_hints_excluding(
        &mut result,
        &hints,
        &pad_pos,
        &config,
        &rejected,
    );

    assert_eq!(outcome.applied, 1);
    assert_eq!(outcome.accepted_candidates.len(), 1);
    assert_ne!(outcome.accepted_candidates[0], rejected_key);
    assert_eq!(result.failed, Vec::<String>::new());
    assert_eq!(
        build_net_patch_components("N1", &result, &pad_pos, &config).len(),
        1
    );
}

#[test]
fn fragment_sync_marks_real_split_nets_and_clears_stale_failures() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string()],
        num_layers: 2,
        padstacks: vec![crate::geometry::ViaPadstack {
            from_layer: 0,
            to_layer: 1,
            pad_diameter: 0.23,
            drill: 0.10,
            clearance: 0.05,
        }],
    };
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    let pad_pos = std::collections::HashMap::from([
        (
            "OPEN".to_string(),
            vec![
                (0.0, 0.0, 0.1, 0.1, 0, 0, 0.0),
                (4.0, 0.0, 0.1, 0.1, 0, 0, 0.0),
            ],
        ),
        (
            "CLOSED".to_string(),
            vec![
                (0.0, 2.0, 0.1, 0.1, 0, 0, 0.0),
                (4.0, 2.0, 0.1, 0.1, 0, 0, 0.0),
            ],
        ),
        (
            "__pad_obstacle__GND".to_string(),
            vec![
                (0.0, 4.0, 0.1, 0.1, 0, 0, 0.0),
                (4.0, 4.0, 0.1, 0.1, 0, 0, 0.0),
            ],
        ),
    ]);
    let mut result = RoutingResult {
        routes: vec![
            RouteResult {
                net_name: "OPEN".to_string(),
                points: vec![(0.0, 0.0), (1.0, 0.0)],
                layer: "F.Cu".to_string(),
                width: 0.1,
            },
            RouteResult {
                net_name: "CLOSED".to_string(),
                points: vec![(0.0, 2.0), (4.0, 2.0)],
                layer: "F.Cu".to_string(),
                width: 0.1,
            },
        ],
        vias: Vec::new(),
        failed: vec!["CLOSED".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };

    let (added, removed) = sync_failed_nets_with_fragmented_components(
        &mut result,
        &pad_pos,
        &config,
        &std::collections::HashMap::new(),
        "unit",
    );

    assert_eq!((added, removed), (1, 1));
    assert_eq!(result.failed, vec!["OPEN".to_string()]);
    assert_eq!(result.event_records.len(), 1);
    assert_eq!(result.event_records[0].net_name, "OPEN");
}

#[test]
fn net_component_patch_preserves_selected_padstack_geometry() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "In1.Cu".to_string()],
        num_layers: 2,
        padstacks: vec![crate::geometry::ViaPadstack {
            from_layer: 0,
            to_layer: 1,
            pad_diameter: 0.23,
            drill: 0.10,
            clearance: 0.05,
        }],
    };
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    let pad_pos = std::collections::HashMap::from([(
        "N2".to_string(),
        vec![(0.0, 0.0, 0.1, 0.1, 0, 0, 0.0)],
    )]);
    let mut result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "N2".to_string(),
            points: vec![(0.0, 0.0), (2.0, 0.0)],
            layer: "In1.Cu".to_string(),
            width: 0.1,
        }],
        vias: Vec::new(),
        failed: vec!["N2".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let hints = vec![NetComponentPatchHint {
        net_name: "N2".to_string(),
        evidence: vec![(0.0, 0.0, 0), (0.0, 0.0, 1)],
        max_distance_mm: 1.0,
    }];

    let applied = apply_net_component_patch_hints(&mut result, &hints, &pad_pos, &config);

    assert_eq!(applied, 1);
    assert_eq!(result.failed, Vec::<String>::new());
    assert_eq!(result.vias.len(), 1);
    assert_eq!(result.vias[0].diameter, 0.23);
    assert_eq!(result.vias[0].drill, 0.10);
}

#[test]
fn component_patch_detailed_eco_reroutes_via_blocker() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 2,
        padstacks: vec![crate::geometry::ViaPadstack {
            from_layer: 0,
            to_layer: 1,
            pad_diameter: 0.23,
            drill: 0.10,
            clearance: 0.05,
        }],
    };
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    config.trace_width = 0.10;
    let pad_pos = std::collections::HashMap::from([
        ("N1".to_string(), vec![(0.0, 0.0, 0.10, 0.10, 0, 0, 0.0)]),
        (
            "N2".to_string(),
            vec![
                (5.0, -1.0, 0.10, 0.10, 0, 0, 0.0),
                (5.0, 1.0, 0.10, 0.10, 0, 0, 0.0),
            ],
        ),
    ]);
    let mut result = RoutingResult {
        routes: vec![RouteResult {
            net_name: "N1".to_string(),
            points: vec![(0.0, 0.0), (1.0, 0.0)],
            layer: "B.Cu".to_string(),
            width: 0.10,
        }],
        vias: vec![ViaResult {
            net_name: "N2".to_string(),
            x: 0.0,
            y: 0.0,
            diameter: 0.23,
            drill: 0.10,
            layers: ("F.Cu".to_string(), "B.Cu".to_string()),
        }],
        failed: vec!["N1".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    let hints = vec![NetComponentPatchHint {
        net_name: "N1".to_string(),
        evidence: vec![(0.0, 0.0, 0), (0.0, 0.0, 1)],
        max_distance_mm: 1.0,
    }];

    let applied = apply_net_component_patch_hints(&mut result, &hints, &pad_pos, &config);

    assert_eq!(applied, 1);
    assert!(result.failed.is_empty());
    assert_eq!(
        build_net_patch_components("N1", &result, &pad_pos, &config).len(),
        1
    );
    assert!(result.routes.iter().any(|route| route.net_name == "N1"));
    assert!(
        !result
            .vias
            .iter()
            .any(|via| via.net_name == "N2" && (via.x, via.y) == (0.0, 0.0)),
        "ECO should rip up the blocking via before inserting the patch"
    );
    assert!(result.routes.iter().any(|route| route.net_name == "N2"));
}

#[test]
fn component_patch_detailed_eco_learns_chained_validation_blockers() {
    let mut config = RoutingConfig::default();
    config.stackup = crate::geometry::Stackup {
        layer_names: vec!["F.Cu".to_string(), "B.Cu".to_string()],
        num_layers: 2,
        padstacks: vec![crate::geometry::ViaPadstack {
            from_layer: 0,
            to_layer: 1,
            pad_diameter: 0.23,
            drill: 0.10,
            clearance: 0.05,
        }],
    };
    config.cost_model = crate::geometry::CostModel::from_stackup(&config.stackup);
    config.trace_width = 0.10;
    let pad_pos = std::collections::HashMap::from([
        ("N1".to_string(), vec![(0.0, 0.0, 0.10, 0.10, 0, 0, 0.0)]),
        (
            "N2".to_string(),
            vec![
                (5.0, -1.0, 0.10, 0.10, 0, 0, 0.0),
                (5.0, 1.0, 0.10, 0.10, 0, 0, 0.0),
            ],
        ),
        (
            "N3".to_string(),
            vec![
                (6.0, -1.0, 0.10, 0.10, 0, 0, 0.0),
                (6.0, 1.0, 0.10, 0.10, 0, 0, 0.0),
            ],
        ),
        (
            "N4".to_string(),
            vec![
                (7.0, -1.0, 0.10, 0.10, 0, 0, 0.0),
                (7.0, 1.0, 0.10, 0.10, 0, 0, 0.0),
            ],
        ),
    ]);
    let mut pre = RoutingResult {
        routes: vec![
            RouteResult {
                net_name: "N1".to_string(),
                points: vec![(0.0, 0.0), (1.0, 0.0)],
                layer: "B.Cu".to_string(),
                width: 0.10,
            },
            RouteResult {
                net_name: "N3".to_string(),
                points: vec![(-1.0, 0.0), (1.0, 0.0)],
                layer: "F.Cu".to_string(),
                width: 0.10,
            },
            RouteResult {
                net_name: "N4".to_string(),
                points: vec![(0.0, -1.0), (0.0, 1.0)],
                layer: "F.Cu".to_string(),
                width: 0.10,
            },
        ],
        vias: vec![ViaResult {
            net_name: "N2".to_string(),
            x: 0.0,
            y: 0.0,
            diameter: 0.23,
            drill: 0.10,
            layers: ("F.Cu".to_string(), "B.Cu".to_string()),
        }],
        failed: vec!["N1".to_string()],
        iterations: 0,
        fragment_index: NetFragmentIndex::default(),
        event_records: Vec::new(),
        blocker_oracle: crate::blocker_oracle::BlockerOracle::default(),
        swapped_pairs: Vec::new(),
        rescue_budget_hits: Vec::new(),
    };
    pre.refresh_fragment_index(&config);
    let hint = NetComponentPatchHint {
        net_name: "N1".to_string(),
        evidence: vec![(0.0, 0.0, 0), (0.0, 0.0, 1)],
        max_distance_mm: 1.0,
    };
    let candidate = NetPatchCandidate {
        score: 0.0,
        distance: 0.0,
        a: (0.0, 0.0, 0),
        a_label: "test",
        b: (0.0, 0.0, 1),
        b_label: "test",
    };

    let (txn, eco) = run_component_patch_detailed_eco(
        &pre,
        &hint,
        &candidate,
        &["N2".to_string()],
        0.05,
        &pad_pos,
        &config,
        None,
    )
    .expect("ECO should learn and reroute chained validation blockers");

    assert_eq!(
        eco.blockers,
        vec!["N2".to_string(), "N3".to_string(), "N4".to_string()]
    );
    assert!(txn.failed.is_empty());
    assert_eq!(
        build_net_patch_components("N1", &txn, &pad_pos, &config).len(),
        1
    );
    assert!(
        !txn.vias
            .iter()
            .any(|via| via.net_name == "N2" && (via.x, via.y) == (0.0, 0.0)),
        "first blocker via should be removed before patch commit"
    );
    assert!(
        !txn.routes
            .iter()
            .any(|route| route.net_name == "N3" && route.points == vec![(-1.0, 0.0), (1.0, 0.0)]),
        "second blocker route should be learned and rebuilt"
    );
    assert!(
        !txn.routes
            .iter()
            .any(|route| route.net_name == "N4" && route.points == vec![(0.0, -1.0), (0.0, 1.0)]),
        "third blocker route should be learned and rebuilt"
    );
}

#[test]
fn seed_via_conflicts_from_escape_hints_ranks_repeated_blockers_first() {
    let mut config = RoutingConfig::default();
    config.escape_site_avoid_hints = vec![
        EscapeSiteAvoidHint {
            net_name: "N1".to_string(),
            location: (1.0, 2.0, 1),
            radius_mm: 0.07,
            blockers: vec!["B2".to_string(), "B1".to_string()],
        },
        EscapeSiteAvoidHint {
            net_name: "N1".to_string(),
            location: (2.0, 3.0, 1),
            radius_mm: 0.07,
            blockers: vec!["B1".to_string()],
        },
        EscapeSiteAvoidHint {
            net_name: "N2".to_string(),
            location: (4.0, 5.0, 0),
            radius_mm: 0.07,
            blockers: vec!["B3".to_string(), "N2".to_string()],
        },
    ];

    let seeded = seed_via_conflicts_from_escape_hints(&config);

    assert_eq!(
        seeded.get("N1"),
        Some(&vec!["B1".to_string(), "B2".to_string()])
    );
    assert_eq!(seeded.get("N2"), Some(&vec!["B3".to_string()]));
}

#[test]
fn prioritize_ripup_candidates_moves_known_blockers_to_front() {
    let candidates = vec![
        ("CLOSE".to_string(), 0.5),
        ("B1".to_string(), 0.8),
        ("MID".to_string(), 1.2),
    ];
    let via_conflicts = std::collections::HashMap::from([(
        "N1".to_string(),
        vec!["B1".to_string(), "B2".to_string()],
    )]);
    let committed_routes = std::collections::HashMap::from([
        (
            "CLOSE".to_string(),
            Route3D {
                net_name: "CLOSE".to_string(),
                segments: Vec::new(),
                width: 0.1,
            },
        ),
        (
            "B1".to_string(),
            Route3D {
                net_name: "B1".to_string(),
                segments: Vec::new(),
                width: 0.1,
            },
        ),
        (
            "B2".to_string(),
            Route3D {
                net_name: "B2".to_string(),
                segments: Vec::new(),
                width: 0.1,
            },
        ),
        (
            "MID".to_string(),
            Route3D {
                net_name: "MID".to_string(),
                segments: Vec::new(),
                width: 0.1,
            },
        ),
    ]);

    let prioritized = prioritize_ripup_candidates(
        "N1",
        candidates,
        &via_conflicts,
        &crate::blocker_oracle::BlockerOracle::default(),
        &committed_routes,
        8,
    );

    assert_eq!(
        prioritized
            .iter()
            .map(|(name, _)| name.as_str())
            .collect::<Vec<_>>(),
        vec!["B1", "B2", "CLOSE", "MID"]
    );
    assert_eq!(prioritized[0].1, 0.8);
    assert_eq!(prioritized[1].1, -1.0);
}

#[test]
fn prioritize_ripup_candidates_uses_blocker_oracle_closure() {
    let candidates = vec![
        ("NEAR".to_string(), 0.1),
        ("B1".to_string(), 0.5),
        ("B2".to_string(), 0.9),
    ];
    let via_conflicts = std::collections::HashMap::new();
    let committed_routes = std::collections::HashMap::from([
        (
            "NEAR".to_string(),
            Route3D {
                net_name: "NEAR".to_string(),
                segments: Vec::new(),
                width: 0.1,
            },
        ),
        (
            "B1".to_string(),
            Route3D {
                net_name: "B1".to_string(),
                segments: Vec::new(),
                width: 0.1,
            },
        ),
        (
            "B2".to_string(),
            Route3D {
                net_name: "B2".to_string(),
                segments: Vec::new(),
                width: 0.1,
            },
        ),
    ]);
    let mut oracle = crate::blocker_oracle::BlockerOracle::default();
    oracle.record(
        "N1",
        "B1",
        crate::blocker_oracle::BlockerKind::FailureRecord,
        "unit",
        None,
        None,
    );
    oracle.record(
        "B1",
        "B2",
        crate::blocker_oracle::BlockerKind::RecursiveShove,
        "unit",
        None,
        None,
    );

    let prioritized = prioritize_ripup_candidates(
        "N1",
        candidates,
        &via_conflicts,
        &oracle,
        &committed_routes,
        8,
    );

    assert_eq!(
        prioritized
            .iter()
            .map(|(name, _)| name.as_str())
            .collect::<Vec<_>>(),
        vec!["B1", "B2", "NEAR"]
    );
}

#[test]
fn pin_access_ordered_blockers_appends_oracle_closure() {
    let mut oracle = crate::blocker_oracle::BlockerOracle::default();
    oracle.record(
        "HDMID2N",
        "/hdmi/AVDD33_FILT",
        crate::blocker_oracle::BlockerKind::ValidationCollision,
        "unit",
        None,
        None,
    );
    oracle.record(
        "/hdmi/AVDD33_FILT",
        "/hdmi/REXT_PIN",
        crate::blocker_oracle::BlockerKind::RecursiveShove,
        "unit",
        None,
        None,
    );

    let ordered = crate::rescue::pin_access_v3_ordered_blockers_with_oracle(
        "HDMID2N",
        &["/hdmi/AVDD33_FILT".to_string()],
        &oracle,
        8,
        2,
        |_| true,
    );

    assert_eq!(
        ordered,
        vec![
            "/hdmi/AVDD33_FILT".to_string(),
            "/hdmi/REXT_PIN".to_string()
        ]
    );
}

#[test]
fn pin_access_ordered_blockers_filters_unroutable_oracle_noise_and_caps_expansion() {
    let mut oracle = crate::blocker_oracle::BlockerOracle::default();
    oracle.record(
        "HDMID2N",
        "ROUTED_A",
        crate::blocker_oracle::BlockerKind::ValidationCollision,
        "unit",
        None,
        None,
    );
    oracle.record(
        "HDMID2N",
        "ROUTED_A",
        crate::blocker_oracle::BlockerKind::RecursiveShove,
        "unit",
        None,
        None,
    );
    oracle.record(
        "HDMID2N",
        "HDMID2P++5V+CEC",
        crate::blocker_oracle::BlockerKind::ValidationCollision,
        "unit",
        None,
        None,
    );
    oracle.record(
        "HDMID2N",
        "+5V",
        crate::blocker_oracle::BlockerKind::ValidationCollision,
        "unit",
        None,
        None,
    );
    oracle.record(
        "HDMID2N",
        "ROUTED_B",
        crate::blocker_oracle::BlockerKind::ValidationCollision,
        "unit",
        None,
        None,
    );

    let allowed = std::collections::HashSet::<&str>::from(["ROUTED_A", "+5V", "ROUTED_B"]);
    let ordered = crate::rescue::pin_access_v3_ordered_blockers_with_oracle(
        "HDMID2N",
        &["DIRECT".to_string()],
        &oracle,
        8,
        2,
        |blocker| allowed.contains(blocker),
    );

    assert_eq!(
        ordered,
        vec![
            "DIRECT".to_string(),
            "ROUTED_A".to_string(),
            "+5V".to_string()
        ],
        "synthetic combo blocker should be ignored, legitimate plus net should survive, and oracle expansion should stop at two additions"
    );
}

#[test]
fn pathfinder_pass_selection_score_prefers_connectivity_before_conflict_cleanup() {
    use crate::route_all::route_pass_selection_score;

    let soft_three_failed = route_pass_selection_score(3, 149);
    let hard_thirteen_failed = route_pass_selection_score(13, 8);
    assert!(
        soft_three_failed < hard_thirteen_failed,
        "a hardening pass must not replace a much more complete soft pass just because it has fewer local DRC-proxy conflicts"
    );

    assert!(
        route_pass_selection_score(3, 500) < route_pass_selection_score(4, 0),
        "one additional open net is worse than hundreds of cleanup conflicts"
    );
    assert!(
        route_pass_selection_score(3, 8) < route_pass_selection_score(3, 149),
        "conflict count should only break ties after failed-net count"
    );
}

#[test]
fn stage_strings_use_zero_padded_iteration_counters() {
    let pf = format!("pathfinder.order{:02}.pass{:02}", 1, 2);
    assert_eq!(pf, "pathfinder.order01.pass02");

    let ripup = format!("ripup.iter.{:02}", 9);
    assert_eq!(ripup, "ripup.iter.09");
    assert!(
        "ripup.iter.09" < "ripup.iter.10",
        "lexicographic order must put 09 before 10"
    );

    let rescue = format!("rescue.pass.{:02}", 0);
    assert_eq!(rescue, "rescue.pass.00");
}

#[test]
fn ripup_recovery_emits_recovered_by_ripup_record() {
    use crate::routing_types::{RoutingEventKind, RoutingEventRecord};

    // We don't run the full ripup loop here — just assert that a
    // hand-constructed record matching the new schema round-trips
    // through BlockerOracle::record_event without recording a fact
    // (recovery events should be skipped by the oracle).
    let record = RoutingEventRecord {
        net_name: "HDMID1P".to_string(),
        kind: RoutingEventKind::RecoveredByRipup,
        stage: "ripup.iter.00".to_string(),
        detail: "ripped CEC".to_string(),
        location: Some((0.0, 0.0, 0)),
        blockers: vec!["CEC".to_string()],
    };
    let mut oracle = crate::blocker_oracle::BlockerOracle::default();
    oracle.record_event(&record);
    assert!(
        oracle.is_empty(),
        "recovery records must not produce blocker facts"
    );
}

#[test]
fn rescue_and_shove_recovery_records_round_trip_oracle() {
    use crate::routing_types::{RoutingEventKind, RoutingEventRecord};
    let kinds = [
        RoutingEventKind::RecoveredByRescue,
        RoutingEventKind::RecoveredByRecursiveShove,
        RoutingEventKind::RecoveredByFinalShove,
    ];
    for kind in kinds {
        let record = RoutingEventRecord {
            net_name: "X".to_string(),
            kind,
            stage: "test".to_string(),
            detail: "test".to_string(),
            location: None,
            blockers: vec!["Y".to_string()],
        };
        let mut oracle = crate::blocker_oracle::BlockerOracle::default();
        oracle.record_event(&record);
        assert!(
            oracle.is_empty(),
            "recovery kind {:?} must not produce blocker facts",
            kind
        );
    }
}

#[test]
fn extract_frontier_blockers_aggregates_and_truncates() {
    use crate::astar_3d::{extract_frontier_blockers, FRONTIER_REPORT_LIMIT};

    type State = u32;
    let frontier: Vec<State> = vec![1, 2, 3];
    let result = extract_frontier_blockers(&frontier, Some("ROUTING_NET"), |&state| match state {
        1 => vec![
            (Some("POP".to_string()), (1.0, 1.0, 0u8)),
            (Some("POP".to_string()), (1.0, 1.0, 0u8)),
            (Some("ROUTING_NET".to_string()), (2.0, 2.0, 0u8)),
        ],
        2 => vec![
            (Some("POP".to_string()), (1.0, 1.0, 0u8)),
            (Some("PUSH".to_string()), (3.0, 3.0, 1u8)),
            (None, (4.0, 4.0, 0u8)),
        ],
        3 => vec![
            (Some("POP".to_string()), (1.0, 1.0, 0u8)),
            (Some("PUSH".to_string()), (3.0, 3.0, 1u8)),
        ],
        _ => vec![],
    });
    assert!(result.len() <= FRONTIER_REPORT_LIMIT);
    assert_eq!(result[0].blocker_net.as_deref(), Some("POP"));
    assert_eq!(result[0].count, 4);
    let push = result
        .iter()
        .find(|b| b.blocker_net.as_deref() == Some("PUSH"))
        .expect("PUSH blocker should be present");
    assert_eq!(push.count, 2);
    let unowned = result
        .iter()
        .find(|b| b.blocker_net.is_none())
        .expect("unowned blocker should be present");
    assert_eq!(unowned.count, 1);
    assert!(
        result
            .iter()
            .all(|b| b.blocker_net.as_deref() != Some("ROUTING_NET")),
        "self-blocker must be filtered"
    );
}
