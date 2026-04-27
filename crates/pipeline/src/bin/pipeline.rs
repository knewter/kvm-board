//! CLI entry point for the PCB pipeline.
//!
//! Usage: pipeline <design.toml> [output.kicad_pcb] [--rounds N] [--max-iters N] [--seed N]

use std::path::{Path, PathBuf};
use std::time::Instant;

use pcb_pipeline::orchestrate::{run_pipeline, PipelineConfig};

fn main() {
    let args: Vec<String> = std::env::args().collect();

    if args.len() < 2 {
        eprintln!("Usage: pipeline <design.toml> [output.kicad_pcb] [--rounds N] [--max-iters N] [--seed N]");
        std::process::exit(1);
    }

    let design_path = PathBuf::from(&args[1]);
    if !design_path.exists() {
        eprintln!("error: design file not found: {}", design_path.display());
        std::process::exit(1);
    }

    // Parse positional + flag arguments
    let mut output_path = PathBuf::from("output.kicad_pcb");
    let mut rounds = 3usize;
    let mut max_iters = 2000usize;
    let mut seed = 42u64;

    let mut i = 2;
    while i < args.len() {
        match args[i].as_str() {
            "--rounds" => {
                i += 1;
                rounds = args.get(i).and_then(|s| s.parse().ok()).unwrap_or(3);
            }
            "--max-iters" => {
                i += 1;
                max_iters = args.get(i).and_then(|s| s.parse().ok()).unwrap_or(2000);
            }
            "--seed" => {
                i += 1;
                seed = args.get(i).and_then(|s| s.parse().ok()).unwrap_or(42);
            }
            other if !other.starts_with("--") => {
                output_path = PathBuf::from(other);
            }
            _ => {
                eprintln!("warning: unknown flag: {}", args[i]);
            }
        }
        i += 1;
    }

    eprintln!("pipeline: loading design from {}", design_path.display());
    let mut design = match designgraph::toml_parser::load_design(&design_path) {
        Ok(d) => d,
        Err(e) => {
            eprintln!("error: failed to load design: {e}");
            std::process::exit(1);
        }
    };

    // Look for constraints.toml at:
    //   1. <design_dir>/constraints.toml          (per-board, preferred)
    //   2. <design_dir>/../constraints.toml       (kehvm convention: hardware/constraints.toml)
    let candidates: Vec<PathBuf> = vec![
        design_path
            .parent()
            .map(|p| p.join("constraints.toml"))
            .unwrap_or_else(|| PathBuf::from("constraints.toml")),
        design_path
            .parent()
            .and_then(|p| p.parent())
            .map(|hw| hw.join("constraints.toml"))
            .unwrap_or_else(|| PathBuf::from("constraints.toml")),
    ];
    let constraints_path = candidates.iter().find(|p| p.exists()).cloned();
    if let Some(cp) = constraints_path {
        eprintln!("pipeline: loading constraints from {}", cp.display());
        if let Err(e) = designgraph::toml_parser::load_constraints(&mut design, &cp) {
            eprintln!("warning: failed to load constraints: {e}");
        }
    } else {
        eprintln!(
            "pipeline: no constraints.toml found (checked: {})",
            candidates
                .iter()
                .map(|p| p.display().to_string())
                .collect::<Vec<_>>()
                .join(", ")
        );
    }

    let config = PipelineConfig {
        rounds,
        max_iters,
        seed,
        output_path: output_path.clone(),
        debug_dir: None,
        design_path: design_path.clone(),
    };

    let start = Instant::now();
    let result = run_pipeline(&mut design, &config);
    let total_ms = start.elapsed().as_millis();

    eprintln!("\n=== Pipeline Summary ===");
    for r in &result.rounds {
        let drc_str = match &r.drc {
            Some(d) => format!("{}S/{}U", d.shorts, d.unconnected),
            None => format!("{}F(proxy)", r.routes_failed),
        };
        eprintln!(
            "  round {}: {} traces, {} vias, {} — {:.1}s",
            r.round + 1,
            r.routes_ok,
            r.vias,
            drc_str,
            r.elapsed_ms as f64 / 1000.0,
        );
    }
    eprintln!(
        "  best: round {} (score {:.1})",
        result.best_round + 1,
        result.best_score
    );
    eprintln!("  output: {}", result.output_path.display());
    eprintln!("  total: {:.1}s", total_ms as f64 / 1000.0);

    finalize_artifacts(&result.output_path, &design);
}

/// Post-pipeline finalization: rewrite local 3D model paths so
/// project-bundled STEP files resolve, and stamp the engineering cartouche
/// on F.SilkS in the bottom-right corner.
///
/// Runs after every pipeline invocation so re-routing never wipes them.
fn finalize_artifacts(pcb_path: &Path, design: &designgraph::model::DesignGraph) {
    use std::process::Command;

    let pcb_str = pcb_path.to_string_lossy().to_string();

    // 1. Local 3D-model path rewrite
    let patch_script = repo_relative("scripts/kicad/patch_local_3d_models.py");
    if patch_script.exists() {
        let _ = Command::new("uv")
            .args(["run", patch_script.to_str().unwrap_or_default(), &pcb_str])
            .status();
    }

    // 2. Cartouche on F.SilkS
    let cart_script = repo_relative("scripts/kicad/add_cartouche.py");
    if cart_script.exists() {
        let board_name = design.board.name.clone();
        let _ = Command::new("uv")
            .args([
                "run",
                cart_script.to_str().unwrap_or_default(),
                &pcb_str,
                &board_name,
            ])
            .status();
    }

    if pcb_path
        .components()
        .any(|component| component.as_os_str().to_string_lossy() == ".board-builder")
    {
        eprintln!("  skipped site placement refresh for board-builder session");
        return;
    }

    // 3. Refresh per-board placement.json so the Component Map on the site
    //    reflects the actual placed components after the latest pipeline run.
    let extract = repo_relative("scripts/kicad/extract_placement.py");
    let placement_dst =
        repo_relative("site/src/projects").join(format!("{}-placement.json", design.board.name));
    if extract.exists() && placement_dst.parent().map(|p| p.exists()).unwrap_or(false) {
        match Command::new("uv")
            .args(["run", extract.to_str().unwrap_or_default(), &pcb_str])
            .output()
        {
            Ok(o) if o.status.success() => {
                if let Err(e) = std::fs::write(&placement_dst, &o.stdout) {
                    eprintln!("  warn: failed to write {}: {e}", placement_dst.display());
                } else {
                    eprintln!("  refreshed {}", placement_dst.display());
                }
            }
            Ok(o) => {
                eprintln!("  warn: extract_placement.py failed (exit {})", o.status);
            }
            Err(e) => eprintln!("  warn: failed to invoke extract_placement.py: {e}"),
        }
    }
}

fn repo_relative(rel: &str) -> PathBuf {
    // The pipeline binary may be invoked from anywhere; resolve scripts
    // against the source repo root via CARGO_MANIFEST_DIR.
    let manifest = env!("CARGO_MANIFEST_DIR"); // .../crates/pipeline
    let mut p = PathBuf::from(manifest);
    p.pop(); // crates
    p.pop(); // repo root
    p.push(rel);
    p
}
