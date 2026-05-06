//! Integration test: run the full pipeline on the kehvm.toml design.
//!
//! This test is `#[ignore]`d because it requires the full design file and
//! takes significant time. Run with:
//!   cargo test -p pcb-pipeline --test pipeline_test -- --ignored --nocapture

use std::path::{Path, PathBuf};

#[test]
#[ignore]
fn full_pipeline_on_kehvm() {
    let workspace_root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap();
    let design_path = workspace_root.join("hardware/design/kehvm.toml");

    assert!(
        design_path.exists(),
        "design file not found: {}",
        design_path.display()
    );

    let output_path = PathBuf::from("/tmp/pipeline_test_kehvm.kicad_pcb");

    let mut design =
        designgraph::toml_parser::load_design(&design_path).expect("failed to load design");

    let config = pcb_pipeline::orchestrate::PipelineConfig {
        rounds: 1,
        max_iters: 500, // fewer iterations for test speed
        seed: 42,
        board_area_pressure: 0.0,
        output_path: output_path.clone(),
        debug_dir: None,
        design_path: design_path.clone(),
    };

    let result = pcb_pipeline::orchestrate::run_pipeline(&mut design, &config);

    // Basic sanity checks
    assert!(
        output_path.exists(),
        "output PCB was not written: {}",
        output_path.display()
    );

    let pcb_text = std::fs::read_to_string(&output_path).expect("failed to read output PCB");
    assert!(
        pcb_text.contains("kicad_pcb"),
        "output doesn't look like a valid KiCad PCB"
    );

    assert_eq!(result.rounds.len(), 1);

    let round = &result.rounds[0];
    eprintln!(
        "pipeline test result: {} traces, {} vias, {} failed routes",
        round.routes_ok, round.vias, round.routes_failed
    );

    if let Some(ref drc) = round.drc {
        eprintln!(
            "DRC: {} shorts, {} unconnected",
            drc.shorts, drc.unconnected
        );
        // Sanity: shorts should be < 200 for a partially-working placement
        assert!(
            drc.shorts < 200,
            "too many shorts: {} (sanity threshold: 200)",
            drc.shorts
        );
    } else {
        eprintln!("DRC: kicad-cli not available, skipping DRC assertions");
    }

    // Cleanup
    let _ = std::fs::remove_file(&output_path);
}
