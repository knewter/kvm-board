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

    // Gate 1: multiple rounds ran
    assert!(
        report.round_results.len() >= 2,
        "expected ≥2 rounds, got {}",
        report.round_results.len()
    );

    // Gate 2: round-over-round change (the headline feedback-contract check).
    // If failed_nets is identical across consecutive rounds, feedback isn't
    // changing the placement → contract is broken.
    let mut all_same = true;
    if report.round_results.len() >= 2 {
        let first = report.round_results[0].failed_nets;
        for r in &report.round_results[1..] {
            if r.failed_nets != first {
                all_same = false;
                break;
            }
        }
    }
    assert!(
        !all_same,
        "expected round-over-round change in failed_nets; all rounds reported identical {} \
         failures — feedback contract not engaging the placer",
        report.round_results[0].failed_nets,
    );

    // Gate 3: final coverage ≥ Phase 4.6 baseline (55.3% = 26/47)
    assert!(
        report.final_coverage >= 0.55,
        "expected final coverage ≥55% (Phase 4.6 baseline), got {:.1}%",
        report.final_coverage * 100.0
    );
}
