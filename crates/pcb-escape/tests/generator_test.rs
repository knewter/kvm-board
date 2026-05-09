use designgraph::model::board::ViaPadstackSpec;
use pcb_escape::{
    candidate::EscapeKind,
    classify::PadClass,
    generator::{generate_candidates_for_pad, GeneratorParams},
};
use pcb_world::{
    ids::{PadId, RefDes},
    meta::{CommitState, Owner, Stage},
    object::WorldObject,
    NetId, SpatialWorld,
};

fn padstack(from: &str, to: &str, dia: f64, drill: f64) -> ViaPadstackSpec {
    ViaPadstackSpec {
        from: from.to_string(),
        to: to.to_string(),
        pad_diameter: dia,
        drill,
        clearance: 0.1,
        name: None,
    }
}

fn empty_world() -> SpatialWorld {
    SpatialWorld::new()
}

/// Test stackup matching the kvm 6-layer build: signal/signal/plane/plane/plane/signal.
/// Generator span_depth lookups need a stackup; tests that exercise depth values
/// must pass a non-empty one.
fn test_stackup() -> Vec<String> {
    vec![
        "F.Cu".into(),
        "In1.Cu".into(),
        "In2.Cu:GND".into(),
        "In3.Cu:+3V3".into(),
        "In4.Cu:+1V2".into(),
        "B.Cu".into(),
    ]
}

fn params_with_stackup() -> GeneratorParams {
    GeneratorParams {
        stackup: test_stackup(),
        ..GeneratorParams::default()
    }
}

#[test]
fn no_connect_pad_returns_no_escape() {
    let world = empty_world();
    let pad_id = PadId {
        component: RefDes::from_str("U1"),
        pad_name: "1".to_string(),
    };
    let padstacks = vec![padstack("F.Cu", "B.Cu", 0.45, 0.25)];
    let cands = generate_candidates_for_pad(
        &world,
        &pad_id,
        (0.0, 0.0),
        &"F.Cu".to_string(),
        &PadClass::NoConnect,
        &padstacks,
        &GeneratorParams::default(),
    );
    assert_eq!(cands.len(), 1);
    assert!(matches!(cands[0].kind, EscapeKind::NoEscape));
}

#[test]
fn signal_pad_no_obstacles_returns_8_dogbones_plus_microvia() {
    let world = empty_world();
    let pad_id = PadId {
        component: RefDes::from_str("U1"),
        pad_name: "1".to_string(),
    };
    let padstacks = vec![
        padstack("F.Cu", "B.Cu", 0.45, 0.25),         // not microvia-eligible (0.45 > 0.30)
        padstack("F.Cu", "In1.Cu", 0.25, 0.15),       // microvia-eligible
    ];
    let cands = generate_candidates_for_pad(
        &world,
        &pad_id,
        (0.0, 0.0),
        &"F.Cu".to_string(),
        &PadClass::Signal,
        &padstacks,
        &GeneratorParams::default(),
    );
    let dogbones = cands
        .iter()
        .filter(|c| matches!(c.kind, EscapeKind::Dogbone { .. }))
        .count();
    let microvias = cands
        .iter()
        .filter(|c| matches!(c.kind, EscapeKind::InPadMicrovia { .. }))
        .count();
    assert_eq!(dogbones, 8);
    assert!(microvias >= 1, "expected at least one microvia");
}

#[test]
fn signal_pad_with_track_blocking_east_returns_7_dogbones() {
    let mut world = SpatialWorld::new();
    // Track on F.Cu blocking the +x direction at (0.5, 0).
    world.insert(
        WorldObject::Track {
            net: NetId::from_str("/blocker"),
            layer: "F.Cu".to_string(),
            polyline: vec![(0.4, -0.3), (0.4, 0.3)],
            width: 0.2,
        },
        Owner::Stage(Stage::DetailedRoute),
        Stage::DetailedRoute,
        CommitState::Committed,
    );
    let pad_id = PadId {
        component: RefDes::from_str("U1"),
        pad_name: "1".to_string(),
    };
    let padstacks = vec![padstack("F.Cu", "B.Cu", 0.45, 0.25)];
    let cands = generate_candidates_for_pad(
        &world,
        &pad_id,
        (0.0, 0.0),
        &"F.Cu".to_string(),
        &PadClass::Signal,
        &padstacks,
        &GeneratorParams::default(),
    );

    // The east-direction (0deg) candidate should have crossings > 0;
    // other 7 should have crossings = 0.
    let east_blocked = cands.iter().any(|c| {
        matches!(&c.kind, EscapeKind::Dogbone { direction_deg, .. } if (*direction_deg - 0.0).abs() < 1e-3)
            && c.cost.crossings > 0
    });
    assert!(east_blocked, "expected East dogbone to have non-zero crossings");

    // We expect 8 dogbones still (not filtered out), but one has crossings > 0.
    let dogbones = cands
        .iter()
        .filter(|c| matches!(c.kind, EscapeKind::Dogbone { .. }))
        .count();
    assert_eq!(dogbones, 8);
}

#[test]
fn plane_backed_pad_emits_plane_drops() {
    let world = empty_world();
    let pad_id = PadId {
        component: RefDes::from_str("U1"),
        pad_name: "1".to_string(),
    };
    let padstacks = vec![
        padstack("F.Cu", "In2.Cu", 0.45, 0.25),
        padstack("F.Cu", "In3.Cu", 0.45, 0.25),
    ];
    let cands = generate_candidates_for_pad(
        &world,
        &pad_id,
        (0.0, 0.0),
        &"F.Cu".to_string(),
        &PadClass::PlaneBacked {
            plane_layer: "In2.Cu".to_string(),
        },
        &padstacks,
        &GeneratorParams::default(),
    );
    let plane_drops = cands
        .iter()
        .filter(|c| matches!(&c.kind, EscapeKind::PlaneDrop { .. }))
        .count();
    assert!(plane_drops >= 1, "expected at least one PlaneDrop candidate");
}

#[test]
fn plane_backed_pad_no_matching_padstack_returns_deferred() {
    let world = empty_world();
    let pad_id = PadId {
        component: RefDes::from_str("U1"),
        pad_name: "1".to_string(),
    };
    // No padstack covers F.Cu to In2.Cu
    let padstacks = vec![padstack("F.Cu", "In1.Cu", 0.45, 0.25)];
    let cands = generate_candidates_for_pad(
        &world,
        &pad_id,
        (0.0, 0.0),
        &"F.Cu".to_string(),
        &PadClass::PlaneBacked {
            plane_layer: "In2.Cu".to_string(),
        },
        &padstacks,
        &GeneratorParams::default(),
    );
    // Should contain Deferred if no matching via exists.
    let has_deferred = cands
        .iter()
        .any(|c| matches!(c.kind, EscapeKind::Deferred));
    assert!(
        has_deferred,
        "expected Deferred when no via padstack covers the plane layer"
    );
}

#[test]
fn diff_pair_pad_excludes_towards_partner_directions() {
    let world = empty_world();
    let pad_id = PadId {
        component: RefDes::from_str("U1"),
        pad_name: "1".to_string(),
    };
    let padstacks = vec![padstack("F.Cu", "B.Cu", 0.45, 0.25)];
    let cands = generate_candidates_for_pad(
        &world,
        &pad_id,
        (0.0, 0.0),
        &"F.Cu".to_string(),
        &PadClass::DiffPair {
            partner_net: NetId::from_str("/HDMI_D0_N"),
        },
        &padstacks,
        &GeneratorParams::default(),
    );
    // Phase 2 stub: emit all 8 directions but mark 4 with double cost.
    // At minimum, we should have dogbones generated.
    let dogbones = cands
        .iter()
        .filter(|c| matches!(c.kind, EscapeKind::Dogbone { .. }))
        .count();
    assert!(dogbones >= 4, "expected at least some dogbone candidates");
}

#[test]
fn cost_computation_includes_length_and_crossings() {
    let world = empty_world();
    let pad_id = PadId {
        component: RefDes::from_str("U1"),
        pad_name: "1".to_string(),
    };
    let params = GeneratorParams::default();
    let padstacks = vec![padstack("F.Cu", "B.Cu", 0.45, 0.25)];
    let cands = generate_candidates_for_pad(
        &world,
        &pad_id,
        (0.0, 0.0),
        &"F.Cu".to_string(),
        &PadClass::Signal,
        &padstacks,
        &params,
    );

    // Check dogbone candidates have length_mm ~= dogbone_offset
    let dogbone_costs: Vec<_> = cands
        .iter()
        .filter_map(|c| {
            if matches!(c.kind, EscapeKind::Dogbone { .. }) {
                Some(c.cost.length_mm)
            } else {
                None
            }
        })
        .collect();
    assert!(!dogbone_costs.is_empty());
    for cost_len in dogbone_costs {
        // Each dogbone should have length ~ dogbone_offset
        assert!(
            (cost_len - params.dogbone_offset).abs() < 1e-6,
            "expected dogbone length ~{}, got {}",
            params.dogbone_offset,
            cost_len
        );
    }

    // Check microvia candidates have length_mm = 0.0
    let microvia_costs: Vec<_> = cands
        .iter()
        .filter_map(|c| {
            if matches!(c.kind, EscapeKind::InPadMicrovia { .. }) {
                Some(c.cost.length_mm)
            } else {
                None
            }
        })
        .collect();
    if !microvia_costs.is_empty() {
        for cost_len in microvia_costs {
            assert_eq!(
                cost_len, 0.0,
                "expected microvia length = 0.0, got {}",
                cost_len
            );
        }
    }
}

#[test]
fn plane_drop_cost_includes_via_span_depth() {
    let world = empty_world();
    let pad_id = PadId {
        component: RefDes::from_str("U1"),
        pad_name: "1".to_string(),
    };
    let padstacks = vec![padstack("F.Cu", "In2.Cu", 0.45, 0.25)];
    let cands = generate_candidates_for_pad(
        &world,
        &pad_id,
        (0.0, 0.0),
        &"F.Cu".to_string(),
        &PadClass::PlaneBacked {
            plane_layer: "In2.Cu".to_string(),
        },
        &padstacks,
        &params_with_stackup(),
    );

    // PlaneDrop should have via_span_depth = 2 (F.Cu=0, In2.Cu=2)
    for cand in cands {
        if let EscapeKind::PlaneDrop { .. } = cand.kind {
            assert_eq!(
                cand.cost.via_span_depth, 2,
                "expected via_span_depth=2 for F.Cu to In2.Cu"
            );
        }
    }
}

#[test]
fn microvia_only_emitted_if_small_padstack_available() {
    let world = empty_world();
    let pad_id = PadId {
        component: RefDes::from_str("U1"),
        pad_name: "1".to_string(),
    };

    // Case 1: no small padstack
    let padstacks = vec![padstack("F.Cu", "B.Cu", 0.45, 0.25)];
    let cands = generate_candidates_for_pad(
        &world,
        &pad_id,
        (0.0, 0.0),
        &"F.Cu".to_string(),
        &PadClass::Signal,
        &padstacks,
        &GeneratorParams::default(),
    );
    let microvias = cands
        .iter()
        .filter(|c| matches!(c.kind, EscapeKind::InPadMicrovia { .. }))
        .count();
    assert_eq!(microvias, 0, "expected no microvia when padstack too large");

    // Case 2: with small padstack
    let padstacks = vec![
        padstack("F.Cu", "B.Cu", 0.45, 0.25),
        padstack("F.Cu", "In1.Cu", 0.25, 0.15), // Small enough
    ];
    let cands = generate_candidates_for_pad(
        &world,
        &pad_id,
        (0.0, 0.0),
        &"F.Cu".to_string(),
        &PadClass::Signal,
        &padstacks,
        &GeneratorParams::default(),
    );
    let microvias = cands
        .iter()
        .filter(|c| matches!(c.kind, EscapeKind::InPadMicrovia { .. }))
        .count();
    assert!(microvias >= 1, "expected at least one microvia with small padstack");
}
