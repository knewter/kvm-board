//! Phase 2 kvm smoke gate.
//!
//! Run with: cargo test -p pcb-escape --test kvm_smoke_test --release -- --ignored

use std::path::PathBuf;

use pcb_escape::Phase2EscapeStage;
use pcb_placer_v2::{KicadModFootprintDb, Knobs, Phase1PlaceStage};
use pcb_world::{SpatialWorld, StageOutcome, StageTrait, WorldObject};

fn search_dirs() -> Vec<PathBuf> {
    let mut dirs = Vec::new();
    let sys = PathBuf::from("/usr/share/kicad/footprints");
    if sys.exists() {
        dirs.push(sys);
    }
    if let Some(home) = std::env::var_os("HOME") {
        let user = PathBuf::from(home).join(".local/share/kicad/footprints");
        if user.exists() {
            dirs.push(user);
        }
    }
    dirs
}

#[ignore]
#[test]
fn phase2_kvm_smoke() {
    let toml_path = PathBuf::from("../../hardware/design/kehvm.toml");
    assert!(toml_path.exists(), "kvm TOML missing at {:?}", toml_path);

    let dirs = search_dirs();
    assert!(!dirs.is_empty(), "no system KiCad footprint dirs found");

    let dg = designgraph::toml_parser::load_design(&toml_path).expect("load kvm TOML");

    // Run Phase 1 first (place components + pads)
    let mut world = SpatialWorld::new();
    let fp = KicadModFootprintDb::with_search_dirs(dirs);
    let mut p1 = Phase1PlaceStage::new(dg.clone(), Box::new(fp), Knobs::default());
    let outcome1 = p1.run(&mut world);
    assert!(
        matches!(outcome1, StageOutcome::Committed),
        "Phase 1 failed: {outcome1:?}"
    );

    // Run Phase 2 (escape allocator)
    // component.pins are already populated during load_design(), so Phase 1's commit_to_world
    // can propagate net assignments into Pad objects, and Phase 2's classifier can see them.
    let mut p2 = Phase2EscapeStage::new(dg);
    let outcome2 = p2.run(&mut world);
    assert!(
        matches!(outcome2, StageOutcome::Committed),
        "Phase 2 failed: {outcome2:?}"
    );

    // Tightened Phase 2 acceptance gate: count packages, classify pads, verify coverage.
    let n_packages = world.dense_packages().count();
    let n_pads_in_pkgs: usize = world.dense_packages().map(|p| p.pad_count).sum();

    let mut n_no_connect_pads = 0usize;
    let mut n_classified_pads = 0usize;
    {
        use pcb_escape::{DiffPairDetector, PadClass, PadClassifier};
        use pcb_world::ids::PadId;
        use pcb_world::WorldObject;

        let dg2 = designgraph::toml_parser::load_design(&toml_path).expect("reload");
        let dpd = DiffPairDetector::from_designgraph(&dg2);
        let classifier = PadClassifier::new(&dg2, &dpd);

        let dense_components: std::collections::HashSet<_> =
            world.dense_packages().map(|p| p.component.clone()).collect();
        for (_, e) in world.iter() {
            if let WorldObject::Pad { component, name, .. } = &e.object {
                if dense_components.contains(component) {
                    let pad_id = PadId { component: component.clone(), pad_name: name.clone() };
                    match classifier.classify(&world, &pad_id) {
                        PadClass::NoConnect => n_no_connect_pads += 1,
                        _ => n_classified_pads += 1,
                    }
                }
            }
        }
    }

    let n_vias = world.iter().filter(|(_, e)| matches!(e.object, WorldObject::Via { .. })).count();
    let n_drops = world.iter().filter(|(_, e)| matches!(e.object, WorldObject::PlaneDrop { .. })).count();
    let n_resv = world.iter().filter(|(_, e)| matches!(&e.object,
        WorldObject::Reservation { kind: pcb_world::object::ReservationKind::EscapeCorridor, .. }
    )).count();

    eprintln!(
        "phase 2 kvm smoke: {n_packages} packages, {n_pads_in_pkgs} pads in packages, \
         {n_classified_pads} classified, {n_no_connect_pads} NoConnect, \
         {n_vias} vias, {n_drops} drops, {n_resv} deferrals"
    );

    assert!(n_packages >= 1, "expected ≥1 dense package on kvm, got {n_packages}");

    // Phase 2.5 calibration: real kvm has ~34% NC/mechanical pads with no net assignment —
    // Phase 3+ may revisit. 66% classified, 34% committed is a real-world baseline.
    let classified_pct = n_classified_pads as f64 / n_pads_in_pkgs.max(1) as f64;
    assert!(
        classified_pct >= 0.60,
        "expected ≥60% of dense-package pads classified (Signal/DiffPair/PlaneBacked), \
         got {:.1}% ({n_classified_pads}/{n_pads_in_pkgs})",
        classified_pct * 100.0,
    );

    // Phase 2.5 calibration: real kvm has ~34% NC/mechanical pads with no net assignment —
    // Phase 3+ may revisit. 66% classified, 34% committed is a real-world baseline.
    let committed_pct = (n_vias + n_drops) as f64 / n_pads_in_pkgs.max(1) as f64;
    assert!(
        committed_pct >= 0.30,
        "expected ≥30% of dense-package pads committed (Via or PlaneDrop), \
         got {:.1}% ({}/{n_pads_in_pkgs})",
        committed_pct * 100.0,
        n_vias + n_drops,
    );
}
