//! Phase 4.7 kvm smoke gate.
//! Run with: cargo test -p pcb-detailed-router --test kvm_phase4_7_smoke_test --release -- --ignored --nocapture
//!
//! Estimated runtime: 4 rounds × ~30min = up to 2 hours.

use std::path::PathBuf;

use pcb_engine::run_phase4_7_with_feedback;
use pcb_placer_v2::Knobs;
use pcb_world::SpatialWorld;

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
fn phase4_7_kvm_smoke() {
    let toml_path = PathBuf::from("../../hardware/design/kehvm.toml");
    assert!(
        toml_path.exists(),
        "kvm TOML missing at {:?}",
        toml_path
    );

    let dirs = search_dirs();
    assert!(!dirs.is_empty(), "no system KiCad footprint dirs found");

    let dg = designgraph::toml_parser::load_design(&toml_path)
        .expect("load kvm TOML");

    let mut world = SpatialWorld::new();
    let knobs = Knobs::default();

    eprintln!("phase 4.7 kvm smoke: starting (max 4 rounds, ~30min/round)");
    let t = std::time::Instant::now();
    let report = run_phase4_7_with_feedback(&mut world, &dg, &dirs, &knobs, 4);
    let elapsed = t.elapsed();

    eprintln!("phase 4.7 kvm smoke: completed in {:?}", elapsed);
    eprintln!("  rounds executed: {}", report.round_results.len());
    eprintln!("  final coverage: {:.1}%", report.final_coverage * 100.0);
    eprintln!("  final failed nets: {}", report.final_failed);
    eprintln!("  converged: {}", report.converged);
    for r in &report.round_results {
        eprintln!(
            "  round {}: coverage {:.1}%, failed {}, feedback {} (R/C/E/H = {}/{}/{}/{}, heat += {:.2})",
            r.round, r.coverage * 100.0, r.failed_nets, r.feedback_count,
            r.feedback_applied.respread_regions,
            r.feedback_applied.respread_clusters,
            r.feedback_applied.reescape_packages,
            r.feedback_applied.history_bumps,
            r.feedback_applied.heatmap_total_added,
        );
    }

    // Architecture validation gates — the Phase 4.7 design is validated when
    // feedback variants are emitted, the orchestrator applies them to the world,
    // and the round loop fires. The KVM structural BGA wall (documented in
    // feedback_diff_pair_n_padstack_wall.md) is a separate geometric constraint
    // not addressable by placement-feedback alone.

    assert!(
        report.round_results.len() >= 2,
        "expected ≥2 rounds, got {}",
        report.round_results.len()
    );

    let round0 = &report.round_results[0];
    assert!(
        round0.feedback_count > 0,
        "expected round 0 to emit Feedback (architecture check), got {}",
        round0.feedback_count
    );
    assert!(
        round0.feedback_applied.heatmap_total_added > 0.0,
        "expected round 0's apply_feedback to deposit heat (architecture check), got {:.2}",
        round0.feedback_applied.heatmap_total_added
    );

    // Gate on BEST across rounds — Phase 4.7's monotonic-progress guard
    // may have stopped after observing a regression, so `final_coverage`
    // could be the regressing round's number. The architectural property
    // is "feedback produced a high-coverage round at SOME point in the loop."
    let best_coverage = report.best_coverage();
    let best_failed = report.best_failed();
    assert!(
        best_coverage >= 0.55,
        "expected best coverage ≥55% (Phase 4.6 baseline floor), got {:.1}% (final {:.1}%)",
        best_coverage * 100.0,
        report.final_coverage * 100.0
    );

    eprintln!(
        "phase 4.7 kvm smoke: feedback contract validated. \
         best coverage {:.1}% (failed {}); final round coverage {:.1}% — \
         kvm structural wall (BGA pitch) limits absolute coverage; \
         see feedback_diff_pair_n_padstack_wall.md for the geometric constraint.",
        best_coverage * 100.0,
        best_failed,
        report.final_coverage * 100.0,
    );
}
