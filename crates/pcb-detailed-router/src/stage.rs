//! Phase4DetailedRouterStage: wires the legacy pcb-router into SpatialWorld.
//!
//! Phase 4.8 Layer B: adds kicad-cli DRC integration and cross-round hint builders
//! to drive the multi-round loop toward 0 shorts / 0 unconnected.
//!
//! Round 0 runs N parallel `route_design_v2` invocations with different `Knobs`
//! variants and keeps the best — the legacy router itself stays sequential, but
//! we exploit parallelism at the orchestrator level so 32-core machines aren't
//! sitting idle on a 1-core legacy A* search. Subsequent rounds remain
//! sequential (each consumes hints from the previous round's DRC).

use designgraph::DesignGraph;
use pcb_world::{SpatialWorld, StageOutcome, StageTrait};
use pcb_router::route_design::route_design_v2;
use pcb_router::routing_types::{RoutingConfig, RoutingResult};
use rayon::prelude::*;

use crate::config::Knobs;
use crate::result_to_world::apply_result_to_world;
use crate::world_to_designgraph::snapshot_to_designgraph;
use crate::config::build_routing_config;
use crate::hint_builders::{
    build_escape_site_avoid_hints, pad_refs_from_world,
    HintBudget, HintHistory, select_hints_with_budget,
};
use crate::drc::{export_kicad_pro_for_drc, export_world_for_drc, run_drc};
use crate::round_summary::{DrcStats, HintStats, ResultStats, RoundSummary};

/// Score a result for the round-0 variant pick: failed nets dominate, vias as
/// secondary tie-breaker (more compact route is preferred among equal failure
/// counts because subsequent rounds have less collision space to recover from).
fn variant_score(r: &RoutingResult) -> usize {
    r.failed.len() * 1_000_000 + r.vias.len()
}

/// Build the Knobs variants for round-0 parallel search. Each variant explores
/// a different point in the cost-knob space; lowest-failed wins. Variants are
/// derived from the user-supplied base knobs so test-set values still take
/// precedence.
///
/// Currently a single variant: a 2026-05-09 4-way `via_cost ∈ {5,8,12,20}`
/// sweep on kvm produced byte-identical results (160 routes, 163 vias, 25
/// failed) across every variant — confirming the kvm BGA escape wall is
/// structural, not cost-knob driven (matches `feedback_seed_sweep_proves_
/// structural_wall.md`). Keeping the parallel-variant scaffolding so future
/// sweeps over topology-affecting knobs (clearance, trace_width, layer
/// assignment) can drop in without re-architecting Phase 4 round 0.
fn round0_variants(base: &Knobs) -> Vec<(&'static str, Knobs)> {
    vec![("base", base.clone())]
}

/// Phase4DetailedRouterStage: Orchestrates the legacy pcb-router's route_design_v2
/// to read from and write to a SpatialWorld.
///
/// Phase 4.8 Layer B adds a full DRC-driven multi-round loop:
/// 1. Snapshot world before routing.
/// 2. Route (no hints on round 0).
/// 3. Write temp .kicad_pcb, run kicad-cli DRC.
/// 4. Build guided rescue, short repair, direct patch, and net-component patch hints.
/// 5. Rollback world to pre-route snapshot; apply hints to config; repeat.
/// 6. Stop when DRC reports 0 shorts and 0 unconnected, or max_router_rounds reached.
pub struct Phase4DetailedRouterStage {
    template: DesignGraph,
    pub knobs: Knobs,
    pub hint_history: HintHistory,
    pub hint_budget: HintBudget,
}

impl Phase4DetailedRouterStage {
    pub fn new(template: DesignGraph) -> Self {
        Self {
            template,
            knobs: Knobs::default(),
            hint_history: HintHistory::default(),
            hint_budget: HintBudget::default(),
        }
    }
}

impl StageTrait for Phase4DetailedRouterStage {
    fn name(&self) -> &'static str {
        "phase4-detailed-route"
    }

    fn run(&mut self, world: &mut SpatialWorld) -> StageOutcome {
        // 1. Snapshot the world to a DesignGraph (reflects placement + escapes).
        let dg = snapshot_to_designgraph(world, &self.template);

        // 2. Build initial routing config.
        let mut config = build_routing_config(world, &dg, &self.knobs);

        // 3. Build pad_refs from world (used by DRC hint builders).
        let pad_refs = pad_refs_from_world(world, &config.stackup);

        // 4. Multi-round DRC-driven routing loop.
        //
        // We take a snapshot BEFORE applying each round's result.  After DRC,
        // we roll back to that snapshot and take a fresh one for the next round.
        // The final round's result is applied permanently.
        let mut best_result: Option<RoutingResult> = None;
        let mut best_failed = usize::MAX;
        let mut best_drc_shorts = usize::MAX;
        let mut best_drc_unconnected = usize::MAX;
        let mut kicad_cli_available = true;
        // Set to true if the world already has a result applied (rollback failed).
        let mut result_already_applied = false;
        // For inner-round plateau early-exit: stop iterating when failed_count
        // stops decreasing. Bench data (memory: project_phase4.9_layer_b_maturation)
        // shows rounds after the first plateau typically regress or stay flat,
        // so spending another ~25-58 min of route_design_v2 is wasted work.
        let mut prev_failed: Option<usize> = None;

        let max_rounds = self.knobs.max_router_rounds;
        let tmpdir = std::env::temp_dir()
            .join(format!("pcb-engine-phase4b-{}", std::process::id()));
        std::fs::create_dir_all(&tmpdir).unwrap_or_else(|e| {
            eprintln!("phase4: warning: failed to create tmpdir {}: {e}", tmpdir.display());
        });

        for round in 0..max_rounds {
            eprintln!("phase4 layer B: round {round}/{max_rounds}");

            // Timer starts here — includes routing + DRC + hint selection.
            let round_start = std::time::Instant::now();

            // Take a snapshot of the clean (pre-route) world state.
            let pre_route_snap = world.snapshot();

            // Round 0 explores N Knobs variants in parallel and keeps the
            // best. Subsequent rounds use the winning variant's config plus
            // hints from its DRC, so the parallel work pays for itself once.
            let result = if round == 0 {
                let variants = round0_variants(&self.knobs);
                eprintln!(
                    "phase4: round 0 parallel variant search ({} variants)",
                    variants.len()
                );

                // Build per-variant configs serially (mut-borrows via build_routing_config),
                // then run route_design_v2 in parallel — it's pure (`&dg`, `&config`) and Send.
                let configs: Vec<(&'static str, RoutingConfig)> = variants
                    .iter()
                    .map(|(label, knobs)| (*label, build_routing_config(world, &dg, knobs)))
                    .collect();

                let results: Vec<(&'static str, RoutingResult)> = configs
                    .par_iter()
                    .map(|(label, cfg)| (*label, route_design_v2(&dg, cfg)))
                    .collect();

                for (label, r) in &results {
                    eprintln!(
                        "phase4: round 0 variant {label}: {} routes, {} vias, {} failed",
                        r.routes.len(),
                        r.vias.len(),
                        r.failed.len()
                    );
                }

                let (best_idx, _) = results
                    .iter()
                    .enumerate()
                    .min_by_key(|(_, (_, r))| variant_score(r))
                    .expect("at least one round-0 variant");
                let (best_label, best_result) = &results[best_idx];
                eprintln!(
                    "phase4: round 0 winner: {best_label} ({} failed)",
                    best_result.failed.len()
                );
                // Adopt the winner's config so rounds 1..N inherit its knobs
                // when DRC hints are layered on.
                config = configs[best_idx].1.clone();
                best_result.clone()
            } else {
                route_design_v2(&dg, &config)
            };
            let failed_count = result.failed.len();
            eprintln!(
                "phase4: round {round} -> {} routes, {} vias, {} failed",
                result.routes.len(),
                result.vias.len(),
                failed_count
            );

            // Track the best result by router-reported failure count first.
            let is_router_better = failed_count < best_failed;
            if is_router_better {
                best_result = Some(result.clone());
                best_failed = failed_count;
            }

            // Inner-round plateau early-exit: if this round didn't strictly
            // improve over the prior, further rounds are unlikely to help.
            // The world is still at the pre-route snapshot here (apply
            // happens below), so no rollback is needed. Round 0 always runs
            // (no prior); plateau only triggers from round ≥ 1.
            if let Some(prev) = prev_failed {
                if failed_count >= prev {
                    eprintln!(
                        "phase4: round {round} failed_count {failed_count} \
                         did not improve over round {} ({prev}); exiting early",
                        round - 1
                    );
                    // Discard the unused snapshot so we don't leak it.
                    drop(pre_route_snap);
                    break;
                }
            }
            prev_failed = Some(failed_count);

            // Apply this round's result temporarily so we can export for DRC.
            apply_result_to_world(world, &result);

            // Try kicad-cli DRC if available.
            let drc_result = if kicad_cli_available {
                let tmp_pcb = tmpdir.join(format!("round-{round}.kicad_pcb"));
                let tmp_pro = tmpdir.join(format!("round-{round}.kicad_pro"));
                let pcb_str = export_world_for_drc(world, &self.template);
                let pro_str = export_kicad_pro_for_drc(&self.template);
                // Write the .kicad_pro companion FIRST so kicad-cli reads
                // the router-targeted DRC minimums when it processes the
                // .kicad_pcb. Without this, KiCad falls back to its
                // built-in defaults (min_via_diameter 0.5mm etc.).
                let _ = std::fs::write(&tmp_pro, &pro_str);
                match std::fs::write(&tmp_pcb, &pcb_str) {
                    Err(e) => {
                        eprintln!("phase4: failed to write tmp pcb: {e}");
                        None
                    }
                    Ok(()) => {
                        let drc = run_drc(&tmp_pcb);
                        if drc.is_none() {
                            eprintln!("phase4: kicad-cli not available; falling back to internal hints only");
                            kicad_cli_available = false;
                        }
                        drc
                    }
                }
            } else {
                None
            };

            if let Some(ref drc) = drc_result {
                eprintln!(
                    "phase4: round {round} DRC: {} shorts, {} unconnected, {} other ({} filtered)",
                    drc.raw.shorts, drc.raw.unconnected, drc.raw.other_violations, drc.filtered_reasons.len()
                );

                // Track best by DRC score (shorts weighted 1000x heavier than unconnected).
                // Use raw counts for transparency; other_violations not included so already noise-immune.
                let drc_score = drc.raw.shorts * 1000 + drc.raw.unconnected;
                let prev_best_score = best_drc_shorts * 1000 + best_drc_unconnected;
                if drc_score < prev_best_score {
                    best_result = Some(result.clone());
                    best_drc_shorts = drc.raw.shorts;
                    best_drc_unconnected = drc.raw.unconnected;
                }

                if drc.raw.shorts == 0 && drc.raw.unconnected == 0 {
                    eprintln!("phase4: 0S/0U achieved at round {round} — committing");
                    // Write summary before early return (hints not yet computed; use defaults).
                    let summary = RoundSummary {
                        round,
                        elapsed_ms: round_start.elapsed().as_millis() as u64,
                        result: ResultStats {
                            routes: result.routes.len(),
                            vias: result.vias.len(),
                            failed_count,
                            failed_nets: result.failed.clone(),
                        },
                        drc: DrcStats {
                            shorts: drc.raw.shorts,
                            unconnected: drc.raw.unconnected,
                            other_raw: drc.raw.other_violations,
                            other_filtered: drc.other_filtered(),
                        },
                        hints: HintStats { history_size: self.hint_history.seen.len(), ..Default::default() },
                        rescue_budget_hits: result.rescue_budget_hits.clone(),
                    };
                    if let Err(e) = summary.write_to(&tmpdir) {
                        eprintln!("phase4: failed to write round summary: {e}");
                    }
                    // Current world state already has the result applied. Done.
                    return StageOutcome::Committed;
                }
            } else if failed_count == 0 && !kicad_cli_available {
                // Router says 0 failures and DRC isn't available; treat as good enough.
                eprintln!("phase4: router 0 failures, no DRC — committing");
                let summary = RoundSummary {
                    round,
                    elapsed_ms: round_start.elapsed().as_millis() as u64,
                    result: ResultStats {
                        routes: result.routes.len(),
                        vias: result.vias.len(),
                        failed_count,
                        failed_nets: result.failed.clone(),
                    },
                    drc: DrcStats { shorts: 0, unconnected: 0, other_raw: 0, other_filtered: 0 },
                    hints: HintStats { history_size: self.hint_history.seen.len(), ..Default::default() },
                    rescue_budget_hits: result.rescue_budget_hits.clone(),
                };
                if let Err(e) = summary.write_to(&tmpdir) {
                    eprintln!("phase4: failed to write round summary: {e}");
                }
                return StageOutcome::Committed;
            }

            // Rollback the world to the pre-route snapshot before the next round.
            // (This removes the snapshot, so we'll take a new one at top of loop.)
            if round + 1 < max_rounds {
                match world.rollback(pre_route_snap) {
                    Ok(()) => {}
                    Err(e) => {
                        eprintln!("phase4: rollback failed: {e}; stopping early");
                        // Write summary before break (hints not yet computed).
                        let summary = RoundSummary {
                            round,
                            elapsed_ms: round_start.elapsed().as_millis() as u64,
                            result: ResultStats {
                                routes: result.routes.len(),
                                vias: result.vias.len(),
                                failed_count,
                                failed_nets: result.failed.clone(),
                            },
                            drc: DrcStats {
                                shorts: drc_result.as_ref().map(|d| d.raw.shorts).unwrap_or(0),
                                unconnected: drc_result.as_ref().map(|d| d.raw.unconnected).unwrap_or(0),
                                other_raw: drc_result.as_ref().map(|d| d.raw.other_violations).unwrap_or(0),
                                other_filtered: drc_result.as_ref().map(|d| d.other_filtered()).unwrap_or(0),
                            },
                            hints: HintStats { history_size: self.hint_history.seen.len(), ..Default::default() },
                            rescue_budget_hits: result.rescue_budget_hits.clone(),
                        };
                        if let Err(e) = summary.write_to(&tmpdir) {
                            eprintln!("phase4: failed to write round summary: {e}");
                        }
                        // The world already has this round's result applied.
                        // Mark it and break — we'll skip the re-apply below.
                        result_already_applied = true;
                        break;
                    }
                }

                // Build hints from event records and DRC for the next round.
                let avoid_hints = build_escape_site_avoid_hints(&result.event_records, &config.stackup);
                eprintln!("phase4: round {round} built {} escape avoid hints", avoid_hints.len());
                config.escape_site_avoid_hints = avoid_hints;

                // hint_stats reflects what is generated for round+1 (from this round's DRC).
                let hint_stats = if let Some(ref drc) = drc_result {
                    let drc_for_hints = drc.for_hint_generation();
                    let selected = select_hints_with_budget(
                        &drc_for_hints,
                        &pad_refs,
                        &config.stackup,
                        &mut self.hint_history,
                        self.hint_budget,
                    );
                    eprintln!(
                        "phase4: hints for round {}: {} guided ({} emitted), {} short ({} emitted), {} direct ({} emitted), {} net_comp ({} emitted), history={}",
                        round + 1,
                        selected.guided.len(), selected.guided_emitted,
                        selected.short.len(), selected.short_emitted,
                        selected.direct.len(), selected.direct_emitted,
                        selected.net_comp.len(), selected.net_comp_emitted,
                        self.hint_history.seen.len()
                    );
                    let stats = HintStats {
                        guided_emitted: selected.guided_emitted,
                        guided_kept: selected.guided.len(),
                        short_emitted: selected.short_emitted,
                        short_kept: selected.short.len(),
                        direct_emitted: selected.direct_emitted,
                        direct_kept: selected.direct.len(),
                        net_comp_emitted: selected.net_comp_emitted,
                        net_comp_kept: selected.net_comp.len(),
                        history_size: self.hint_history.seen.len(),
                    };
                    config.guided_rescue_hints = selected.guided;
                    config.short_repair_hints = selected.short;
                    config.direct_patch_hints = selected.direct;
                    config.net_component_patch_hints = selected.net_comp;
                    stats
                } else {
                    // Only escape avoid hints for next round; no DRC-derived hints.
                    HintStats { history_size: self.hint_history.seen.len(), ..Default::default() }
                };

                // Write per-round JSON summary (after hints computed so counts are final).
                let summary = RoundSummary {
                    round,
                    elapsed_ms: round_start.elapsed().as_millis() as u64,
                    result: ResultStats {
                        routes: result.routes.len(),
                        vias: result.vias.len(),
                        failed_count,
                        failed_nets: result.failed.clone(),
                    },
                    drc: DrcStats {
                        shorts: drc_result.as_ref().map(|d| d.raw.shorts).unwrap_or(0),
                        unconnected: drc_result.as_ref().map(|d| d.raw.unconnected).unwrap_or(0),
                        other_raw: drc_result.as_ref().map(|d| d.raw.other_violations).unwrap_or(0),
                        other_filtered: drc_result.as_ref().map(|d| d.other_filtered()).unwrap_or(0),
                    },
                    hints: hint_stats,
                    rescue_budget_hits: result.rescue_budget_hits.clone(),
                };
                if let Err(e) = summary.write_to(&tmpdir) {
                    eprintln!("phase4: failed to write round summary: {e}");
                }

            } else {
                // Last round: rollback still needed so we can apply best_result.
                let _ = world.rollback(pre_route_snap);

                // Write summary for the last round (no hints selected — loop ends).
                let summary = RoundSummary {
                    round,
                    elapsed_ms: round_start.elapsed().as_millis() as u64,
                    result: ResultStats {
                        routes: result.routes.len(),
                        vias: result.vias.len(),
                        failed_count,
                        failed_nets: result.failed.clone(),
                    },
                    drc: DrcStats {
                        shorts: drc_result.as_ref().map(|d| d.raw.shorts).unwrap_or(0),
                        unconnected: drc_result.as_ref().map(|d| d.raw.unconnected).unwrap_or(0),
                        other_raw: drc_result.as_ref().map(|d| d.raw.other_violations).unwrap_or(0),
                        other_filtered: drc_result.as_ref().map(|d| d.other_filtered()).unwrap_or(0),
                    },
                    hints: HintStats { history_size: self.hint_history.seen.len(), ..Default::default() },
                    rescue_budget_hits: result.rescue_budget_hits.clone(),
                };
                if let Err(e) = summary.write_to(&tmpdir) {
                    eprintln!("phase4: failed to write round summary: {e}");
                }
            }
        }

        // Apply the best result we found across all rounds.
        // (Skip if the world already has a result due to rollback failure.)
        let result = best_result.unwrap_or_else(|| RoutingResult {
            routes: vec![],
            vias: vec![],
            failed: vec![],
            iterations: 0,
            fragment_index: Default::default(),
            event_records: vec![],
            blocker_oracle: Default::default(),
            swapped_pairs: vec![],
            rescue_budget_hits: vec![],
        });

        if !result_already_applied {
            apply_result_to_world(world, &result);
        }

        // Return outcome.
        let final_failed = result.failed.len();
        if final_failed > 0 {
            let feedback_list = crate::feedback_builder::build_feedback_from_result(
                world,
                &self.template,
                &result,
            );
            eprintln!(
                "phase4: emitting {} feedback variants for {} failed nets",
                feedback_list.len(),
                final_failed
            );
            StageOutcome::NeedsRework(feedback_list)
        } else {
            StageOutcome::Committed
        }
    }
}
