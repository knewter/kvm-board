use designgraph::model::board::ViaPadstackSpec;
use pcb_escape::{
    candidate::EscapeKind,
    classify::PadClass,
    solver::greedy_allocate,
    GeneratorParams,
};
use pcb_world::{
    ids::{PadId, RefDes},
    SpatialWorld,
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

#[test]
fn solver_allocates_4_signal_pads_with_no_conflicts() {
    // 4 pads at corners of a 1mm square. With dogbone_offset=0.5, vias should fit.
    let pads = vec![
        (
            PadId {
                component: RefDes::from_str("U1"),
                pad_name: "1".to_string(),
            },
            (-0.5, -0.5),
            "F.Cu".to_string(),
            PadClass::Signal,
        ),
        (
            PadId {
                component: RefDes::from_str("U1"),
                pad_name: "2".to_string(),
            },
            (0.5, -0.5),
            "F.Cu".to_string(),
            PadClass::Signal,
        ),
        (
            PadId {
                component: RefDes::from_str("U1"),
                pad_name: "3".to_string(),
            },
            (0.5, 0.5),
            "F.Cu".to_string(),
            PadClass::Signal,
        ),
        (
            PadId {
                component: RefDes::from_str("U1"),
                pad_name: "4".to_string(),
            },
            (-0.5, 0.5),
            "F.Cu".to_string(),
            PadClass::Signal,
        ),
    ];
    let world = SpatialWorld::new();
    let padstacks = vec![padstack("F.Cu", "B.Cu", 0.45, 0.25)];
    let alloc = greedy_allocate(&world, &pads, &padstacks, &GeneratorParams::default());
    assert_eq!(alloc.len(), 4);
    let deferred = alloc
        .iter()
        .filter(|(_, c)| matches!(c.kind, EscapeKind::Deferred))
        .count();
    assert_eq!(deferred, 0, "no pads should be deferred for 4 widely-spaced signals");
}

#[test]
fn solver_prioritizes_plane_backed_pads_first() {
    // Plane-backed pad with limited PlaneDrop candidates should be assigned before signal pads
    // that have many candidates.
    let pads = vec![
        (
            PadId {
                component: RefDes::from_str("U1"),
                pad_name: "G1".to_string(),
            },
            (0.0, 0.0),
            "F.Cu".to_string(),
            PadClass::PlaneBacked {
                plane_layer: "In2.Cu".to_string(),
            },
        ),
        (
            PadId {
                component: RefDes::from_str("U1"),
                pad_name: "S1".to_string(),
            },
            (0.4, 0.0),
            "F.Cu".to_string(),
            PadClass::Signal,
        ),
    ];
    let world = SpatialWorld::new();
    let padstacks = vec![
        padstack("F.Cu", "In2.Cu", 0.45, 0.25),
        padstack("F.Cu", "B.Cu", 0.45, 0.25),
    ];
    let alloc = greedy_allocate(&world, &pads, &padstacks, &GeneratorParams::default());
    let g1 = alloc
        .iter()
        .find(|(p, _)| p.pad_name == "G1")
        .unwrap()
        .1;
    assert!(
        matches!(g1.kind, EscapeKind::PlaneDrop { .. }),
        "G1 should be PlaneDrop"
    );
}

#[test]
fn solver_marks_pad_as_deferred_when_all_candidates_conflict() {
    // Test with a pad class that only has one or two escape candidates (PlaneBacked).
    // If we have two plane-backed pads at the same location with only one padstack,
    // the first gets the escape, the second must defer.
    let pads = vec![
        (
            PadId {
                component: RefDes::from_str("U1"),
                pad_name: "G1".to_string(),
            },
            (0.0, 0.0),
            "F.Cu".to_string(),
            PadClass::PlaneBacked {
                plane_layer: "In2.Cu".to_string(),
            },
        ),
        (
            PadId {
                component: RefDes::from_str("U1"),
                pad_name: "G2".to_string(),
            },
            (0.0, 0.0),
            "F.Cu".to_string(),
            PadClass::PlaneBacked {
                plane_layer: "In2.Cu".to_string(),
            },
        ),
    ];
    let world = SpatialWorld::new();
    let padstacks = vec![padstack("F.Cu", "In2.Cu", 0.45, 0.25)];
    let alloc = greedy_allocate(&world, &pads, &padstacks, &GeneratorParams::default());
    assert_eq!(alloc.len(), 2);
    let deferred = alloc
        .iter()
        .filter(|(_, c)| matches!(c.kind, EscapeKind::Deferred))
        .count();
    // Both pads at same location with only 1 padstack option → second must defer.
    assert!(deferred >= 1, "at least one plane-backed pad should be deferred when collocated");
}

#[test]
fn solver_is_deterministic() {
    let pads = vec![
        (
            PadId {
                component: RefDes::from_str("U1"),
                pad_name: "A".to_string(),
            },
            (0.0, 0.0),
            "F.Cu".to_string(),
            PadClass::Signal,
        ),
        (
            PadId {
                component: RefDes::from_str("U1"),
                pad_name: "B".to_string(),
            },
            (1.0, 0.0),
            "F.Cu".to_string(),
            PadClass::Signal,
        ),
    ];
    let world = SpatialWorld::new();
    let padstacks = vec![padstack("F.Cu", "B.Cu", 0.45, 0.25)];
    let a = greedy_allocate(&world, &pads, &padstacks, &GeneratorParams::default());
    let b = greedy_allocate(&world, &pads, &padstacks, &GeneratorParams::default());
    assert_eq!(a, b);
}
