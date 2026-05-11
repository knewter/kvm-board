//! Phase 4.9.6 / Test 8: 4-net diff-pair world — Phase 4 must run end-to-end.
//!
//! Validates the architecture is general (not kvm-specific). 4-layer board,
//! one synthetic dense-package with 4 pads in a 2×2 grid, 2 diff-pairs
//! escaping outward to edge connectors. No HDMI / CSI / specific board
//! references — pure architecture exercise.
//!
//! Run with:
//!   cargo test -p pcb-detailed-router --test synthetic_diff_pair_smoke_test --release \
//!     -- --ignored --nocapture

use designgraph::model::board::{NetClass, ViaPadstackSpec};
use designgraph::model::{Board, Component, DesignGraph, Net};
use geo_types::{Coord, LineString, Polygon};
use indexmap::IndexMap;
use pcb_detailed_router::Phase4DetailedRouterStage;
use pcb_world::{
    CommitState, NetId, Owner, PadShape, RefDes, SpatialWorld, Stage, StageOutcome, StageTrait,
    WorldObject,
};

fn synthetic_diff_pair_dg() -> DesignGraph {
    DesignGraph {
        board: Board {
            name: "synthetic-dpair".into(),
            description: None,
            revision: None,
            width: 30.0,
            height: 30.0,
            layers: 4,
            stackup: Some(vec![
                "F.Cu".into(),
                "In1.Cu".into(),
                "In2.Cu:GND".into(),
                "B.Cu".into(),
            ]),
            net_classes: vec![NetClass {
                name: "DIFF".into(),
                description: None,
                clearance: 0.10,
                trace_width: 0.13,
                via_dia: 0.45,
                via_drill: 0.20,
                uvia_dia: Some(0.23),
                uvia_drill: Some(0.10),
                nets: vec![
                    "/A_P".into(),
                    "/A_N".into(),
                    "/B_P".into(),
                    "/B_N".into(),
                ],
            }],
            stackup_vias: vec![
                ViaPadstackSpec {
                    from: "F.Cu".into(),
                    to: "In1.Cu".into(),
                    pad_diameter: 0.23,
                    drill: 0.10,
                    clearance: 0.07,
                    name: None,
                },
                ViaPadstackSpec {
                    from: "F.Cu".into(),
                    to: "B.Cu".into(),
                    pad_diameter: 0.45,
                    drill: 0.20,
                    clearance: 0.15,
                    name: None,
                },
            ],
        },
        // Populate components so the legacy router's pad_positions map has entries.
        components: vec![
            Component {
                ref_: "U1".into(),
                value: "SYN_IC".into(),
                footprint: "test:BGA4".into(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: {
                    let mut m = IndexMap::new();
                    m.insert("1".into(), "/A_P".into());
                    m.insert("2".into(), "/A_N".into());
                    m.insert("3".into(), "/B_P".into());
                    m.insert("4".into(), "/B_N".into());
                    m
                },
                swappable_pad_groups: vec![],
            },
            Component {
                ref_: "J1".into(),
                value: "CONN".into(),
                footprint: "test:Connector".into(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: {
                    let mut m = IndexMap::new();
                    m.insert("1".into(), "/A_P".into());
                    m.insert("2".into(), "/A_N".into());
                    m
                },
                swappable_pad_groups: vec![],
            },
            Component {
                ref_: "J2".into(),
                value: "CONN".into(),
                footprint: "test:Connector".into(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: {
                    let mut m = IndexMap::new();
                    m.insert("1".into(), "/B_P".into());
                    m.insert("2".into(), "/B_N".into());
                    m
                },
                swappable_pad_groups: vec![],
            },
        ],
        nets: vec![
            Net {
                name: "/A_P".into(),
                pins: vec!["U1.1".into(), "J1.1".into()],
                port: None,
                class: Some("DIFF".into()),
            },
            Net {
                name: "/A_N".into(),
                pins: vec!["U1.2".into(), "J1.2".into()],
                port: None,
                class: Some("DIFF".into()),
            },
            Net {
                name: "/B_P".into(),
                pins: vec!["U1.3".into(), "J2.1".into()],
                port: None,
                class: Some("DIFF".into()),
            },
            Net {
                name: "/B_N".into(),
                pins: vec!["U1.4".into(), "J2.2".into()],
                port: None,
                class: Some("DIFF".into()),
            },
        ],
        constraints: None,
        placement: None,
        routing: None,
        violations: vec![],
        routing_constraints: None,
    }
}

fn setup_synthetic_world(world: &mut SpatialWorld) {
    // 30×30 mm board polygon
    let outer = LineString(vec![
        Coord { x: 0.0, y: 0.0 },
        Coord { x: 30.0, y: 0.0 },
        Coord { x: 30.0, y: 30.0 },
        Coord { x: 0.0, y: 30.0 },
        Coord { x: 0.0, y: 0.0 },
    ]);
    world.set_board_edge(Polygon::new(outer, vec![]));

    // U1: dense-package at (15, 15) with 4 pads in 2×2 grid (0.5mm pitch).
    let u1 = RefDes::from_str("U1");
    world.insert(
        WorldObject::Component {
            ref_des: u1.clone(),
            footprint_id: "test:BGA4".to_string(),
            pos: (15.0, 15.0),
            rotation_rad: 0.0,
            layer: "F.Cu".to_string(),
            courtyard: vec![],
            pads: vec![],
        },
        Owner::Component(u1.clone()),
        Stage::Place,
        CommitState::Committed,
    );

    // Pads: (pin, net, dx, dy) — absolute positions = (15+dx, 15+dy)
    let u1_pads: &[(&str, &str, f64, f64)] = &[
        ("1", "/A_P", -0.5, -0.5),
        ("2", "/A_N", 0.5, -0.5),
        ("3", "/B_P", -0.5, 0.5),
        ("4", "/B_N", 0.5, 0.5),
    ];
    for (pin, net, dx, dy) in u1_pads {
        world.insert(
            WorldObject::Pad {
                component: u1.clone(),
                name: pin.to_string(),
                net: Some(NetId::from_str(net)),
                layer_set: vec!["F.Cu".to_string()],
                shape: PadShape::Round { d: 0.25 },
                offset: (*dx, *dy),
                plane_drop_layer: None,
            },
            Owner::Component(u1.clone()),
            Stage::Place,
            CommitState::Committed,
        );
    }

    // J1: left-side edge connector at (2, 15) — two pads for /A_P and /A_N.
    let j1 = RefDes::from_str("J1");
    world.insert(
        WorldObject::Component {
            ref_des: j1.clone(),
            footprint_id: "test:Connector".to_string(),
            pos: (2.0, 15.0),
            rotation_rad: 0.0,
            layer: "F.Cu".to_string(),
            courtyard: vec![],
            pads: vec![],
        },
        Owner::Component(j1.clone()),
        Stage::Place,
        CommitState::Committed,
    );
    let j1_pads: &[(&str, &str, f64, f64)] = &[
        ("1", "/A_P", 0.0, 0.0),
        ("2", "/A_N", 0.0, 1.0),
    ];
    for (pin, net, dx, dy) in j1_pads {
        world.insert(
            WorldObject::Pad {
                component: j1.clone(),
                name: pin.to_string(),
                net: Some(NetId::from_str(net)),
                layer_set: vec!["F.Cu".to_string()],
                shape: PadShape::Round { d: 0.5 },
                offset: (*dx, *dy),
                plane_drop_layer: None,
            },
            Owner::Component(j1.clone()),
            Stage::Place,
            CommitState::Committed,
        );
    }

    // J2: right-side edge connector at (28, 15) — two pads for /B_P and /B_N.
    let j2 = RefDes::from_str("J2");
    world.insert(
        WorldObject::Component {
            ref_des: j2.clone(),
            footprint_id: "test:Connector".to_string(),
            pos: (28.0, 15.0),
            rotation_rad: 0.0,
            layer: "F.Cu".to_string(),
            courtyard: vec![],
            pads: vec![],
        },
        Owner::Component(j2.clone()),
        Stage::Place,
        CommitState::Committed,
    );
    let j2_pads: &[(&str, &str, f64, f64)] = &[
        ("1", "/B_P", 0.0, 0.0),
        ("2", "/B_N", 0.0, 1.0),
    ];
    for (pin, net, dx, dy) in j2_pads {
        world.insert(
            WorldObject::Pad {
                component: j2.clone(),
                name: pin.to_string(),
                net: Some(NetId::from_str(net)),
                layer_set: vec!["F.Cu".to_string()],
                shape: PadShape::Round { d: 0.5 },
                offset: (*dx, *dy),
                plane_drop_layer: None,
            },
            Owner::Component(j2.clone()),
            Stage::Place,
            CommitState::Committed,
        );
    }
}

#[test]
#[ignore]
fn phase4_synthetic_diff_pair_smoke() {
    let dg = synthetic_diff_pair_dg();
    let mut world = SpatialWorld::new();
    setup_synthetic_world(&mut world);

    eprintln!("phase4_synthetic: running Phase4DetailedRouterStage on 4-net diff-pair world");
    let t = std::time::Instant::now();
    let mut p4 = Phase4DetailedRouterStage::new(dg);
    let outcome = p4.run(&mut world);
    let elapsed = t.elapsed();

    eprintln!("phase4_synthetic: Phase 4 completed in {:?}", elapsed);

    // Architecture gate: must complete (Committed or NeedsRework — not HardFailure).
    match &outcome {
        StageOutcome::Committed => {
            eprintln!("phase4_synthetic: Committed (all nets routed, DRC clean or no DRC)");
        }
        StageOutcome::NeedsRework(fb) => {
            eprintln!(
                "phase4_synthetic: NeedsRework ({} feedback items — expected for stub fixture)",
                fb.len()
            );
        }
        StageOutcome::HardFailure(reason) => {
            panic!("phase4_synthetic: Phase 4 hard-failed on non-kvm board: {reason}");
        }
    }

    // Count detailed-route tracks emitted into the world.
    let n_tracks = world
        .iter()
        .filter(|(_, e)| {
            matches!(&e.object, WorldObject::Track { .. }) && matches!(e.source, Stage::DetailedRoute)
        })
        .count();
    eprintln!("phase4_synthetic: {n_tracks} detailed-route tracks in world");

    // At least one round-N-summary.json must exist (confirms the round loop fired
    // and wrote structured output — the core architecture gate for Phase 4.9).
    let pid = std::process::id();
    let dir = std::env::temp_dir().join(format!("pcb-engine-phase4b-{pid}"));
    let mut found_any = false;
    for round in 0..4 {
        let path = dir.join(format!("round-{round}-summary.json"));
        if path.exists() {
            let text = std::fs::read_to_string(&path).expect("read round summary");
            let parsed: pcb_detailed_router::round_summary::RoundSummary =
                serde_json::from_str(&text).expect("parse round summary");
            eprintln!(
                "phase4_synthetic: round-{}-summary.json — {} routes, {} vias, {} failed, \
                 DRC {}/{}u, other_filtered={}",
                round,
                parsed.result.routes,
                parsed.result.vias,
                parsed.result.failed_count,
                parsed.drc.shorts,
                parsed.drc.unconnected,
                parsed.drc.other_filtered,
            );
            found_any = true;
        }
    }
    // The fixture may early-exit at round 0 (0 router failures, no kicad-cli DRC),
    // so only round-0 is guaranteed. Any summary is sufficient.
    assert!(
        found_any,
        "expected at least one round-N-summary.json under {} \
         (Phase 4 round loop must write structured output on a non-kvm board)",
        dir.display()
    );

    eprintln!(
        "phase4_synthetic: architecture gate PASSED — Phase 4 Layer B \
         is general (ran on non-kvm 4-layer diff-pair world without thrashing)"
    );
}
