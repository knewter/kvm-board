//! Phase 5 kvm smoke gate test.
//!
//! Run with: cargo test -p pcb-detailed-router --test kvm_phase5_smoke_test --release -- --ignored --nocapture
//!
//! This test runs the full Phase 1-4+5 (place, escape, global route, detailed route, shrink)
//! on the kvm board and asserts:
//! 1. Final committed polygon's bbox is strictly smaller than 102.7×91.4mm on at least one axis (≥1mm reduction).
//! 2. Final coverage ≥75%.
//! 3. Test completes within ~60min wall time.
//!
//! Note: full Phase 1-4 takes ~5 min on kvm per attempt; with up to 12 shrink attempts,
//! this test may take up to 60 min wall time.

use std::path::PathBuf;

use pcb_engine::phase5::{run_phase5_shrink, Phase5Report};
use pcb_placer_v2::Knobs;
use pcb_world::{ShrinkBudget, ShrinkMode, SpatialWorld};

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
fn phase5_kvm_smoke() {
    let toml_path = PathBuf::from("../../hardware/design/kehvm.toml");
    assert!(
        toml_path.exists(),
        "kvm TOML missing at {:?}",
        toml_path
    );

    let dirs = search_dirs();
    assert!(
        !dirs.is_empty(),
        "no system KiCad footprint dirs found; check /usr/share/kicad/footprints"
    );

    let dg = designgraph::toml_parser::load_design(&toml_path).expect("load kvm TOML");

    let mut world = SpatialWorld::new();
    let knobs = Knobs::default();
    let budget = ShrinkBudget {
        min_step_mm: 0.1,
        initial_step_mm: 1.0,
        min_bbox: (50.0, 50.0),
        mode: ShrinkMode::UniformOffset,
        max_attempts: 12,
    };

    let report: Phase5Report = run_phase5_shrink(&mut world, &dg, &dirs, &knobs, &budget);

    eprintln!("phase 5 kvm smoke: {report:?}");

    let initial_w = report.initial_bbox.1 .0 - report.initial_bbox.0 .0;
    let initial_h = report.initial_bbox.1 .1 - report.initial_bbox.0 .1;
    let final_w = report.final_bbox.1 .0 - report.final_bbox.0 .0;
    let final_h = report.final_bbox.1 .1 - report.final_bbox.0 .1;
    let shrunk_x = initial_w - final_w;
    let shrunk_y = initial_h - final_h;

    eprintln!(
        "phase 5 kvm: initial {initial_w:.2}x{initial_h:.2}mm, final {final_w:.2}x{final_h:.2}mm, shrunk x={shrunk_x:.2}mm y={shrunk_y:.2}mm, coverage={:.1}%, {} shrinks committed",
        report.final_coverage * 100.0, report.successful_shrinks
    );

    // Assert: shrink at least 1mm on at least one axis.
    assert!(
        shrunk_x >= 1.0 || shrunk_y >= 1.0,
        "expected ≥1mm shrink on at least one axis, got x={shrunk_x:.2}mm y={shrunk_y:.2}mm"
    );

    // Assert: final coverage ≥75%.
    assert!(
        report.final_coverage >= 0.75,
        "expected ≥75% final coverage, got {:.1}%",
        report.final_coverage * 100.0
    );
}
