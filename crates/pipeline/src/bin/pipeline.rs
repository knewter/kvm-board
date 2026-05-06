//! CLI entry point for the PCB pipeline.
//!
//! Usage: pipeline <design.toml> [output.kicad_pcb] [--rounds N] [--max-iters N] [--seed N] [--area-pressure W] [--json-out PATH] [--no-finalize] [--stage-timing]
//!
//! When `--json-out` is given, writes a structured `{"rounds": [...], "best": {...}, "config": {...}, "total_ms": ..., "git_sha": ...}` blob
//! to the given path on completion. Used by the zero-state benchmark + sweep
//! harness to capture results without parsing stderr.
//! `--no-finalize` skips cartouche / 3D-model rewrite / placement.json refresh
//! — useful for benchmarks that should not touch site/ artifacts.

use std::path::{Path, PathBuf};
use std::time::Instant;

use pcb_pipeline::orchestrate::{run_pipeline, PipelineConfig};

fn main() {
    let args: Vec<String> = std::env::args().collect();

    if args.len() < 2 {
        eprintln!("Usage: pipeline <design.toml> [output.kicad_pcb] [--rounds N] [--max-iters N] [--seed N] [--area-pressure W] [--json-out PATH] [--no-finalize] [--stage-timing]");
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
    let mut board_area_pressure = 0.0f64;
    let mut json_out: Option<PathBuf> = None;
    let mut do_finalize = true;
    let mut stage_timing = false;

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
            "--area-pressure" => {
                i += 1;
                board_area_pressure = args.get(i).and_then(|s| s.parse().ok()).unwrap_or(0.0);
            }
            "--json-out" => {
                i += 1;
                json_out = args.get(i).map(PathBuf::from);
            }
            "--no-finalize" => {
                do_finalize = false;
            }
            "--stage-timing" => {
                stage_timing = true;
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
        board_area_pressure,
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
            Some(d) => format!("{}S/{}U/{}O", d.shorts, d.unconnected, d.other_violations),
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

    if let Some(path) = json_out.as_ref() {
        if let Err(e) = write_json_summary(path, &result, &config, total_ms, stage_timing) {
            eprintln!("  warn: --json-out write failed: {e}");
        }
    }

    if stage_timing {
        eprintln!("\n=== Stage Timings ===");
        let mut tot_place = 0u128;
        let mut tot_route = 0u128;
        let mut tot_drc = 0u128;
        let mut tot_finalize = 0u128;
        let mut tot_extract = 0u128;
        for r in &result.rounds {
            eprintln!(
                "  round {}: place={:.1}s route={:.1}s drc={:.1}s finalize={:.1}s extract_pads={:.1}s",
                r.round + 1,
                r.stages.placement_ms as f64 / 1000.0,
                r.stages.routing_ms as f64 / 1000.0,
                r.stages.drc_ms as f64 / 1000.0,
                r.stages.finalize_ms as f64 / 1000.0,
                r.stages.extract_pads_ms as f64 / 1000.0,
            );
            tot_place += r.stages.placement_ms;
            tot_route += r.stages.routing_ms;
            tot_drc += r.stages.drc_ms;
            tot_finalize += r.stages.finalize_ms;
            tot_extract += r.stages.extract_pads_ms;
        }
        let known = tot_place + tot_route + tot_drc + tot_finalize + tot_extract;
        let other = total_ms.saturating_sub(known);
        eprintln!(
            "  totals: place={:.1}s route={:.1}s drc={:.1}s finalize={:.1}s extract={:.1}s other={:.1}s",
            tot_place as f64 / 1000.0,
            tot_route as f64 / 1000.0,
            tot_drc as f64 / 1000.0,
            tot_finalize as f64 / 1000.0,
            tot_extract as f64 / 1000.0,
            other as f64 / 1000.0,
        );
    }

    if result.rounds.iter().any(|r| !r.legalization_ok) {
        eprintln!("error: pipeline aborted because placement legalization failed");
        std::process::exit(2);
    }

    if do_finalize {
        finalize_artifacts(&result.output_path, &design);
    }
}

fn write_json_summary(
    path: &Path,
    result: &pcb_pipeline::orchestrate::PipelineResult,
    config: &PipelineConfig,
    total_ms: u128,
    stage_timing: bool,
) -> std::io::Result<()> {
    use std::fmt::Write as _;
    let git_sha = std::process::Command::new("git")
        .args(["rev-parse", "--short", "HEAD"])
        .output()
        .ok()
        .and_then(|o| {
            if o.status.success() {
                String::from_utf8(o.stdout)
                    .ok()
                    .map(|s| s.trim().to_string())
            } else {
                None
            }
        })
        .unwrap_or_default();

    let mut s = String::new();
    s.push_str("{\n");
    write!(s, "  \"git_sha\": \"{}\",\n", git_sha).ok();
    s.push_str("  \"config\": {\n");
    write!(s, "    \"rounds\": {},\n", config.rounds).ok();
    write!(s, "    \"max_iters\": {},\n", config.max_iters).ok();
    write!(s, "    \"seed\": {},\n", config.seed).ok();
    write!(
        s,
        "    \"board_area_pressure\": {:.6},\n",
        config.board_area_pressure
    )
    .ok();
    write!(s, "    \"design\": \"{}\",\n", config.design_path.display()).ok();
    write!(s, "    \"output\": \"{}\"\n", config.output_path.display()).ok();
    s.push_str("  },\n");
    write!(s, "  \"total_ms\": {},\n", total_ms).ok();
    write!(s, "  \"best_round\": {},\n", result.best_round).ok();
    write!(s, "  \"best_score\": {:.4},\n", result.best_score).ok();
    s.push_str("  \"rounds\": [\n");
    for (idx, r) in result.rounds.iter().enumerate() {
        s.push_str("    {");
        write!(s, "\"round\": {}, ", r.round).ok();
        write!(s, "\"routes_ok\": {}, ", r.routes_ok).ok();
        write!(s, "\"routes_failed\": {}, ", r.routes_failed).ok();
        write!(s, "\"vias\": {}, ", r.vias).ok();
        write!(s, "\"score\": {:.4}, ", r.score).ok();
        write!(s, "\"elapsed_ms\": {}, ", r.elapsed_ms).ok();
        write!(
            s,
            "\"legalization\": {{\"ok\": {}, \"issues\": [",
            if r.legalization_ok { "true" } else { "false" }
        )
        .ok();
        for (issue_idx, issue) in r.legalization_issues.iter().enumerate() {
            if issue_idx > 0 {
                s.push_str(", ");
            }
            write!(s, "\"{}\"", json_escape(issue)).ok();
        }
        s.push_str("]}, ");
        match &r.drc {
            Some(d) => {
                write!(
                    s,
                    "\"drc\": {{\"shorts\": {}, \"unconnected\": {}, \"other\": {}, \"violations\": {}}}",
                    d.shorts,
                    d.unconnected,
                    d.other_violations,
                    d.total_violations()
                )
                .ok();
            }
            None => {
                s.push_str("\"drc\": null");
            }
        }
        if stage_timing {
            write!(
                s,
                ", \"stages\": {{\"placement_ms\": {}, \"routing_ms\": {}, \"drc_ms\": {}, \"finalize_ms\": {}, \"extract_pads_ms\": {}}}",
                r.stages.placement_ms,
                r.stages.routing_ms,
                r.stages.drc_ms,
                r.stages.finalize_ms,
                r.stages.extract_pads_ms,
            )
            .ok();
        }
        s.push('}');
        if idx + 1 < result.rounds.len() {
            s.push(',');
        }
        s.push('\n');
    }
    s.push_str("  ]\n");
    s.push_str("}\n");
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).ok();
    }
    std::fs::write(path, s)
}

fn json_escape(value: &str) -> String {
    let mut out = String::with_capacity(value.len());
    for ch in value.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            ch if ch.is_control() => out.push_str(&format!("\\u{:04x}", ch as u32)),
            ch => out.push(ch),
        }
    }
    out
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
