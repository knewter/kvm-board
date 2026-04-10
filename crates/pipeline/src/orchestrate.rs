//! Orchestration loop: place → legalize → route → export → DRC → feedback.

use std::path::{Path, PathBuf};
use std::time::Instant;

use designgraph::DesignGraph;
use pcb_placer::config::PlacerConfig;
use pcb_placer::legalize::legalize;
use pcb_placer::optimizer::place;
use pcb_router::router::{route_design_v2_with_debug, RoutingConfig};

use crate::feedback::{compute_net_weights, run_drc, score_drc, DrcResult};
use crate::finalize::finalize_pcb;
use crate::pcb_io::{apply_placement, build_placer_input};

/// Pipeline configuration.
#[derive(Debug, Clone)]
pub struct PipelineConfig {
    pub rounds: usize,
    pub max_iters: usize,
    pub seed: u64,
    pub output_path: PathBuf,
    pub debug_dir: Option<PathBuf>,
    /// Path to the design TOML (needed for PCB finalization).
    pub design_path: PathBuf,
}

impl Default for PipelineConfig {
    fn default() -> Self {
        PipelineConfig {
            rounds: 3,
            max_iters: 2000,
            seed: 42,
            output_path: PathBuf::from("output.kicad_pcb"),
            debug_dir: None,
            design_path: PathBuf::from("design.toml"),
        }
    }
}

/// Result of a single pipeline round.
#[derive(Debug)]
pub struct RoundResult {
    pub round: usize,
    pub routes_ok: usize,
    pub routes_failed: usize,
    pub vias: usize,
    pub drc: Option<DrcResult>,
    pub score: f64,
    pub elapsed_ms: u128,
}

/// Result of the full pipeline run.
#[derive(Debug)]
pub struct PipelineResult {
    pub rounds: Vec<RoundResult>,
    pub best_round: usize,
    pub best_score: f64,
    pub output_path: PathBuf,
}

/// Run the full pipeline loop.
pub fn run_pipeline(design: &mut DesignGraph, config: &PipelineConfig) -> PipelineResult {
    let mut placer_input = build_placer_input(design);
    let mut best_score = f64::MAX;
    let mut best_round = 0;
    let mut round_results = Vec::new();

    eprintln!(
        "pipeline: {} components, {} nets, board {}x{}mm, {} rounds",
        placer_input.components.len(),
        placer_input.netlist.nets.len(),
        placer_input.board_width,
        placer_input.board_height,
        config.rounds,
    );

    for round in 0..config.rounds {
        let round_start = Instant::now();
        eprintln!("\n=== Round {}/{} ===", round + 1, config.rounds);

        // 1. Place
        let placer_config = PlacerConfig {
            max_iterations: config.max_iters,
            seed: config.seed + round as u64,
            ..PlacerConfig::default()
        };

        eprintln!("  placing ({} iterations)...", config.max_iters);
        let mut placer_output = place(&placer_input, &placer_config);
        eprintln!(
            "  placement done: WL={:.1}, overflow={:.3}",
            placer_output.diagnostics.final_wl, placer_output.diagnostics.final_overflow
        );

        // 2. Legalize
        eprintln!("  legalizing...");
        let legal_result = legalize(&mut placer_output, &placer_input, 500);
        eprintln!(
            "  legalization: ok={}, displacement={:.2}mm",
            legal_result.ok, legal_result.total_displacement
        );

        // 3. Apply placement to DesignGraph
        apply_placement(
            design,
            &placer_input,
            &placer_output.positions,
            &placer_output.rotations,
        );

        // 4. Route
        eprintln!("  routing...");
        let routing_config = RoutingConfig {
            multilayer: true,
            ..RoutingConfig::default()
        };

        let debug_dir = config.debug_dir.as_ref().map(|d| {
            let rd = d.join(format!("round_{}", round));
            let _ = std::fs::create_dir_all(&rd);
            rd
        });

        let routing_result = route_design_v2_with_debug(
            design,
            &routing_config,
            debug_dir.as_deref(),
        );

        let routes_ok = routing_result.routes.len();
        let routes_failed = routing_result.failed.len();
        let vias = routing_result.vias.len();

        eprintln!(
            "  routing: {} traces, {} vias, {} failed",
            routes_ok, vias, routes_failed,
        );

        // 5. Export .kicad_pcb
        let round_pcb = if config.rounds == 1 {
            config.output_path.clone()
        } else {
            let stem = config
                .output_path
                .file_stem()
                .unwrap_or_default()
                .to_str()
                .unwrap_or("output");
            let parent = config.output_path.parent().unwrap_or(Path::new("."));
            parent.join(format!("{}_r{}.kicad_pcb", stem, round))
        };

        eprintln!("  exporting to {}...", round_pcb.display());
        let pcb_text = design.to_kicad_pcb();
        if let Err(e) = std::fs::write(&round_pcb, &pcb_text) {
            eprintln!("  ERROR writing PCB: {e}");
        }

        // 5b. Finalize: embed footprints, sync nets, add zones
        eprintln!("  finalizing PCB (embed footprints + net sync + zones)...");
        finalize_pcb(&round_pcb, &config.design_path);

        // 6. DRC
        eprintln!("  running DRC...");
        let drc = run_drc(&round_pcb);
        let score = match &drc {
            Some(d) => {
                let s = score_drc(d);
                eprintln!(
                    "  DRC: {} shorts, {} unconnected, score={:.1}",
                    d.shorts, d.unconnected, s
                );
                s
            }
            None => {
                // No kicad-cli: use routing failures as proxy
                let s = (routes_failed as f64) * 1.0;
                eprintln!(
                    "  DRC: kicad-cli unavailable, proxy score={:.1} ({} unrouted)",
                    s, routes_failed
                );
                s
            }
        };

        // 7. Best tracking
        if score < best_score {
            best_score = score;
            best_round = round;

            // Copy best to final output
            if config.rounds > 1 {
                if let Err(e) = std::fs::copy(&round_pcb, &config.output_path) {
                    eprintln!("  warning: failed to copy best PCB: {e}");
                }
            }
        }

        let elapsed = round_start.elapsed().as_millis();
        eprintln!("  round {} done in {}ms", round + 1, elapsed);

        // 8. Feedback: adjust net weights for next round
        if round + 1 < config.rounds {
            let failed_nets = match &drc {
                Some(d) => d.failed_nets.clone(),
                None => routing_result.failed.clone(),
            };

            let net_names: Vec<String> = placer_input
                .netlist
                .nets
                .iter()
                .map(|n| n.name.clone())
                .collect();

            let weights = compute_net_weights(&net_names, &failed_nets, 1.0, 2.0);
            placer_input.net_weights = Some(weights);
        }

        round_results.push(RoundResult {
            round,
            routes_ok,
            routes_failed,
            vias,
            drc,
            score,
            elapsed_ms: elapsed,
        });
    }

    eprintln!(
        "\npipeline: best round {} with score {:.1}",
        best_round + 1,
        best_score
    );

    PipelineResult {
        rounds: round_results,
        best_round,
        best_score,
        output_path: config.output_path.clone(),
    }
}
