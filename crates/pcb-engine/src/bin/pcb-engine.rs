use std::path::PathBuf;

use designgraph::toml_parser::load_design;
use pcb_engine::{kicad_export::export_to_kicad_pcb, Orchestrator, OrchestratorConfig, Stage};
use pcb_placer_v2::{KicadModFootprintDb, Knobs, Phase1PlaceStage, SyntheticFootprintDb};
use pcb_world::SpatialWorld;
use pcb_escape::Phase2EscapeStage;
use pcb_global_router::Phase3GlobalRouteStage;
use pcb_detailed_router::Phase4DetailedRouterStage;

fn default_footprint_search_dirs() -> Vec<PathBuf> {
    let mut dirs: Vec<PathBuf> = Vec::new();

    // System KiCad footprints
    let sys = PathBuf::from("/usr/share/kicad/footprints");
    if sys.exists() {
        dirs.push(sys);
    }

    // User-local KiCad footprints
    if let Some(home) = std::env::var_os("HOME") {
        let user = PathBuf::from(home).join(".local/share/kicad/footprints");
        if user.exists() {
            dirs.push(user);
        }
    }

    // Flatpak runtime fallback
    if let Ok(home) = std::env::var("HOME") {
        let flatpak_stable = PathBuf::from(format!(
            "{}/.local/share/flatpak/runtime/org.kicad.KiCad.Library.Footprints/x86_64/stable",
            home
        ));
        if flatpak_stable.exists() {
            // Find the latest version directory and append /files/footprints.
            if let Ok(entries) = std::fs::read_dir(&flatpak_stable) {
                for entry in entries.flatten() {
                    let p = entry.path().join("files/footprints");
                    if p.exists() {
                        dirs.push(p);
                        break;
                    }
                }
            }
        }
    }

    dirs
}

/// Run Phase 1+2+3+4 once and return whether the result is clean enough.
/// `is_clean = coverage >= 0.75` (threshold from Phase 4.5 work).
fn run_phases_1_through_4_inline(
    world: &mut SpatialWorld,
    dg: &designgraph::DesignGraph,
    footprint_dirs: &[PathBuf],
    knobs: &pcb_placer_v2::Knobs,
) -> bool {
    use pcb_world::{StageTrait, StageOutcome, WorldObject, Stage as WorldStage};

    let fp_db: Box<dyn pcb_placer_v2::FootprintDatabase> = if footprint_dirs.is_empty() {
        Box::new(SyntheticFootprintDb::with_fixtures())
    } else {
        Box::new(KicadModFootprintDb::with_search_dirs(footprint_dirs.to_vec()))
    };

    // Phase 1
    let mut p1 = Phase1PlaceStage::new(dg.clone(), fp_db, knobs.clone());
    if !matches!(p1.run(world), StageOutcome::Committed) {
        return false;
    }

    // Phase 2
    let mut p2 = Phase2EscapeStage::new(dg.clone());
    if !matches!(p2.run(world), StageOutcome::Committed) {
        return false;
    }

    // Phase 3
    let mut p3 = Phase3GlobalRouteStage::new(dg.clone());
    if !matches!(p3.run(world), StageOutcome::Committed) {
        return false;
    }

    // Phase 4
    let mut p4 = Phase4DetailedRouterStage::new(dg.clone());
    let p4_outcome = p4.run(world);
    // Phase 4 may return NeedsRework with failed nets but still produce useful tracks.
    // Coverage threshold is the actual gate.
    let _ = p4_outcome;

    // Coverage check: count nets with ≥2 pads that have at least one DetailedRoute track.
    let mut nets_with_pads: std::collections::BTreeMap<pcb_world::NetId, usize> = Default::default();
    let mut nets_with_tracks: std::collections::BTreeSet<pcb_world::NetId> = Default::default();
    for (_, e) in world.iter() {
        match &e.object {
            WorldObject::Pad {
                net: Some(n),
                ..
            } => {
                *nets_with_pads.entry(n.clone()).or_insert(0) += 1;
            }
            WorldObject::Track { net, .. } if matches!(e.source, WorldStage::DetailedRoute) => {
                nets_with_tracks.insert(net.clone());
            }
            _ => {}
        }
    }
    let routable: usize = nets_with_pads.values().filter(|c| **c >= 2).count();
    let routed: usize = nets_with_pads
        .iter()
        .filter(|(_, c)| **c >= 2)
        .filter(|(n, _)| nets_with_tracks.contains(n))
        .count();
    let coverage = routed as f64 / routable.max(1) as f64;
    eprintln!(
        "  attempt coverage: {:.1}% ({}/{})",
        coverage * 100.0,
        routed,
        routable
    );
    coverage >= 0.75
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut phase: u32 = 0;
    let mut design_path: Option<PathBuf> = None;
    let mut out_path: Option<PathBuf> = None;
    let mut seed: u64 = 42;
    let mut footprint_dirs: Vec<PathBuf> = Vec::new();

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--phase" => { i += 1; phase = args[i].parse().unwrap_or(0); }
            "--design" => { i += 1; design_path = Some(PathBuf::from(&args[i])); }
            "--out" => { i += 1; out_path = Some(PathBuf::from(&args[i])); }
            "--seed" => { i += 1; seed = args[i].parse().unwrap_or(42); }
            "--footprint-dir" => { i += 1; footprint_dirs.push(PathBuf::from(&args[i])); }
            _ => {}
        }
        i += 1;
    }

    if phase == 0 {
        println!("pcb-engine phase 0 scaffold ok");
        return;
    }
    if phase == 1 {
        let design_path = design_path.expect("--design required");
        let out_path = out_path.unwrap_or_else(|| PathBuf::from("/tmp/pcb-engine-phase1/board.kicad_pcb"));
        std::fs::create_dir_all(out_path.parent().unwrap()).expect("mkdir out");

        let dg = load_design(&design_path).expect("read design TOML");

        // Use default search dirs if none provided via --footprint-dir
        let footprint_dirs = if footprint_dirs.is_empty() {
            default_footprint_search_dirs()
        } else {
            footprint_dirs
        };

        let fp_db: Box<dyn pcb_placer_v2::FootprintDatabase> = if footprint_dirs.is_empty() {
            eprintln!("warning: no footprint dirs found; falling back to SyntheticFootprintDb");
            Box::new(SyntheticFootprintDb::with_fixtures())
        } else {
            eprintln!("footprint search dirs: {footprint_dirs:?}");
            Box::new(KicadModFootprintDb::with_search_dirs(footprint_dirs))
        };

        let mut knobs = Knobs::default();
        knobs.seed = seed;

        let mut world = SpatialWorld::new();
        // Board outline is set by Phase1PlaceStage::run from DesignGraph dimensions.
        let stage: Box<dyn Stage> = Box::new(Phase1PlaceStage::new(dg, fp_db, knobs));
        let mut orch = Orchestrator::new();
        orch.add_stage(stage);
        let report = orch.run(&mut world).expect("orchestrator");
        println!("pcb-engine phase 1: ran {} stages", report.stages_run);

        let pcb = export_to_kicad_pcb(&world);
        std::fs::write(&out_path, pcb).expect("write pcb");
        println!("wrote {}", out_path.display());
    } else if phase == 2 {
        let design_path = design_path.expect("--design required");
        let out_path = out_path.unwrap_or_else(|| PathBuf::from("/tmp/pcb-engine-phase2/board.kicad_pcb"));
        std::fs::create_dir_all(out_path.parent().unwrap()).expect("mkdir out");

        let dg = load_design(&design_path).expect("read design TOML");

        // Use default search dirs if none provided via --footprint-dir
        let footprint_dirs = if footprint_dirs.is_empty() {
            default_footprint_search_dirs()
        } else {
            footprint_dirs
        };

        let fp_db: Box<dyn pcb_placer_v2::FootprintDatabase> = if footprint_dirs.is_empty() {
            eprintln!("warning: no footprint dirs found; falling back to SyntheticFootprintDb");
            Box::new(SyntheticFootprintDb::with_fixtures())
        } else {
            eprintln!("footprint search dirs: {footprint_dirs:?}");
            Box::new(KicadModFootprintDb::with_search_dirs(footprint_dirs))
        };

        let mut knobs = Knobs::default();
        knobs.seed = seed;

        let mut world = SpatialWorld::new();
        let stage_p1 = Phase1PlaceStage::new(dg.clone(), fp_db, knobs);
        let stage_p2 = Phase2EscapeStage::new(dg);

        let mut orch = Orchestrator::new();
        orch.add_stage(Box::new(stage_p1));
        orch.add_stage(Box::new(stage_p2));
        let report = orch.run(&mut world).expect("orchestrator");
        println!("pcb-engine phase 2: ran {} stages", report.stages_run);

        let n_vias = world.iter().filter(|(_, e)| matches!(e.object, pcb_world::WorldObject::Via { .. })).count();
        let n_drops = world.iter().filter(|(_, e)| matches!(e.object, pcb_world::WorldObject::PlaneDrop { .. })).count();
        let n_resv = world.iter().filter(|(_, e)| matches!(e.object, pcb_world::WorldObject::Reservation { .. })).count();
        println!("phase 2 emitted: {n_vias} vias, {n_drops} plane drops, {n_resv} deferrals");

        let pcb = export_to_kicad_pcb(&world);
        std::fs::write(&out_path, pcb).expect("write pcb");
        println!("wrote {}", out_path.display());
    } else if phase == 3 {
        let design_path = design_path.expect("--design required");
        let out_path = out_path.unwrap_or_else(|| PathBuf::from("/tmp/pcb-engine-phase3/board.kicad_pcb"));
        std::fs::create_dir_all(out_path.parent().unwrap()).expect("mkdir out");

        let dg = load_design(&design_path).expect("read design TOML");

        // Use default search dirs if none provided via --footprint-dir
        let footprint_dirs = if footprint_dirs.is_empty() {
            default_footprint_search_dirs()
        } else {
            footprint_dirs
        };

        let fp_db: Box<dyn pcb_placer_v2::FootprintDatabase> = if footprint_dirs.is_empty() {
            eprintln!("warning: no footprint dirs found; falling back to SyntheticFootprintDb");
            Box::new(SyntheticFootprintDb::with_fixtures())
        } else {
            eprintln!("footprint search dirs: {footprint_dirs:?}");
            Box::new(KicadModFootprintDb::with_search_dirs(footprint_dirs))
        };

        let mut knobs = Knobs::default();
        knobs.seed = seed;

        let mut world = SpatialWorld::new();
        let stage_p1 = Phase1PlaceStage::new(dg.clone(), fp_db, knobs);
        let stage_p2 = Phase2EscapeStage::new(dg.clone());
        let stage_p3 = Phase3GlobalRouteStage::new(dg);

        let mut orch = Orchestrator::new();
        orch.add_stage(Box::new(stage_p1));
        orch.add_stage(Box::new(stage_p2));
        orch.add_stage(Box::new(stage_p3));

        let cfg = OrchestratorConfig { max_rounds: 3, feedback_budget_per_round: 3 };
        match orch.run_with_rounds(&mut world, &cfg) {
            Ok(report) => println!("pcb-engine phase 3: ran {} stages", report.stages_run),
            Err(e) => eprintln!("pcb-engine phase 3 round loop error: {e}"),
        }

        // Diagnostics regardless of round loop outcome.
        let n_vias = world.iter().filter(|(_, e)| matches!(e.object, pcb_world::WorldObject::Via { .. })).count();
        let n_drops = world.iter().filter(|(_, e)| matches!(e.object, pcb_world::WorldObject::PlaneDrop { .. })).count();
        let n_tracks_global = world.iter().filter(|(_, e)| {
            matches!(&e.object, pcb_world::WorldObject::Track { .. })
                && matches!(e.source, pcb_world::Stage::GlobalRoute)
        }).count();
        let n_resv = world.iter().filter(|(_, e)| matches!(e.object, pcb_world::WorldObject::Reservation { .. })).count();

        println!("phase 3 emitted: {n_vias} vias, {n_drops} plane drops, {n_tracks_global} global tracks, {n_resv} reservations");

        let pcb = export_to_kicad_pcb(&world);
        std::fs::write(&out_path, pcb).expect("write pcb");
        println!("wrote {}", out_path.display());
    } else if phase == 4 {
        let design_path = design_path.expect("--design required");
        let out_path = out_path.unwrap_or_else(|| PathBuf::from("/tmp/pcb-engine-phase4/board.kicad_pcb"));
        std::fs::create_dir_all(out_path.parent().unwrap()).expect("mkdir out");

        let dg = load_design(&design_path).expect("read design TOML");

        // Use default search dirs if none provided via --footprint-dir
        let footprint_dirs = if footprint_dirs.is_empty() {
            default_footprint_search_dirs()
        } else {
            footprint_dirs
        };

        let fp_db: Box<dyn pcb_placer_v2::FootprintDatabase> = if footprint_dirs.is_empty() {
            eprintln!("warning: no footprint dirs found; falling back to SyntheticFootprintDb");
            Box::new(SyntheticFootprintDb::with_fixtures())
        } else {
            eprintln!("footprint search dirs: {footprint_dirs:?}");
            Box::new(KicadModFootprintDb::with_search_dirs(footprint_dirs))
        };

        let mut knobs = Knobs::default();
        knobs.seed = seed;

        let mut world = SpatialWorld::new();
        let stage_p1 = Phase1PlaceStage::new(dg.clone(), fp_db, knobs);
        let stage_p2 = Phase2EscapeStage::new(dg.clone());
        let stage_p3 = Phase3GlobalRouteStage::new(dg.clone());
        let stage_p4 = Phase4DetailedRouterStage::new(dg);

        let mut orch = Orchestrator::new();
        orch.add_stage(Box::new(stage_p1));
        orch.add_stage(Box::new(stage_p2));
        orch.add_stage(Box::new(stage_p3));
        orch.add_stage(Box::new(stage_p4));

        let cfg = OrchestratorConfig { max_rounds: 1, feedback_budget_per_round: 3 };
        match orch.run_with_rounds(&mut world, &cfg) {
            Ok(report) => println!("pcb-engine phase 4: ran {} stages", report.stages_run),
            Err(e) => eprintln!("pcb-engine phase 4 round loop error: {e}"),
        }

        // Diagnostics regardless of round loop outcome.
        let n_vias = world.iter().filter(|(_, e)| matches!(e.object, pcb_world::WorldObject::Via { .. })).count();
        let n_drops = world.iter().filter(|(_, e)| matches!(e.object, pcb_world::WorldObject::PlaneDrop { .. })).count();
        let n_tracks_global = world.iter().filter(|(_, e)| {
            matches!(&e.object, pcb_world::WorldObject::Track { .. })
                && matches!(e.source, pcb_world::Stage::GlobalRoute)
        }).count();
        let n_detailed_tracks = world.iter().filter(|(_, e)| {
            matches!(&e.object, pcb_world::WorldObject::Track { .. })
                && matches!(e.source, pcb_world::Stage::DetailedRoute)
        }).count();
        let n_resv = world.iter().filter(|(_, e)| matches!(e.object, pcb_world::WorldObject::Reservation { .. })).count();

        println!("phase 4 emitted: {n_vias} vias, {n_drops} plane drops, {n_tracks_global} global tracks, {n_detailed_tracks} detailed tracks, {n_resv} reservations");

        let pcb = export_to_kicad_pcb(&world);
        std::fs::write(&out_path, pcb).expect("write pcb");
        println!("wrote {}", out_path.display());
    } else if phase == 5 {
        use pcb_world::{propose_uniform_shrink, polygon_bbox};

        let design_path = design_path.expect("--design required");
        let out_path = out_path.unwrap_or_else(|| PathBuf::from("/tmp/pcb-engine-phase5/board.kicad_pcb"));
        std::fs::create_dir_all(out_path.parent().unwrap()).expect("mkdir out");

        let dg = load_design(&design_path).expect("read design TOML");

        // Use default search dirs if none provided via --footprint-dir
        let footprint_dirs = if footprint_dirs.is_empty() {
            default_footprint_search_dirs()
        } else {
            footprint_dirs
        };

        let mut knobs = Knobs::default();
        knobs.seed = seed;

        let budget = pcb_world::ShrinkBudget {
            min_step_mm: 0.1,
            initial_step_mm: 1.0,
            min_bbox: (50.0, 50.0),
            mode: pcb_world::ShrinkMode::UniformOffset,
            max_attempts: 12,
        };

        let mut world = SpatialWorld::new();
        let mut current_step = budget.initial_step_mm;
        let mut attempts = 0usize;
        let mut total_committed_shrinks = 0usize;
        let mut last_bbox: Option<((f64, f64), (f64, f64))> = None;

        eprintln!("phase 5 shrink loop starting...");

        let initial_clean = run_phases_1_through_4_inline(&mut world, &dg, &footprint_dirs, &knobs);
        if !initial_clean {
            eprintln!("phase 5: initial routing not clean; aborting shrink");
        } else {
            last_bbox = world.board_edge().polygon.as_ref().map(|p| polygon_bbox(p));
            eprintln!("phase 5: initial bbox {:?}", last_bbox);

            loop {
                if attempts >= budget.max_attempts {
                    eprintln!("phase 5: max attempts reached");
                    break;
                }
                if current_step < budget.min_step_mm {
                    eprintln!("phase 5: step below min");
                    break;
                }

                let Some(current_poly) = world.board_edge().polygon.clone() else {
                    break;
                };
                let Some(new_poly) = propose_uniform_shrink(&current_poly, current_step, budget.min_bbox) else {
                    eprintln!("phase 5: hit min_bbox");
                    break;
                };

                let snapshot = world.snapshot();
                world.set_board_edge(new_poly);

                let attempt_clean = run_phases_1_through_4_inline(&mut world, &dg, &footprint_dirs, &knobs);
                if attempt_clean {
                    let new_bbox = world.board_edge().polygon.as_ref().map(|p| polygon_bbox(p));
                    eprintln!("phase 5: shrink committed, step={current_step:.2}mm, bbox={:?}", new_bbox);
                    last_bbox = new_bbox;
                    total_committed_shrinks += 1;
                    attempts += 1;
                } else {
                    eprintln!("phase 5: rollback at step={current_step:.2}mm");
                    world.rollback(snapshot).expect("rollback");
                    current_step *= 0.5;
                    attempts += 1;
                }
            }
        }

        eprintln!("phase 5: {total_committed_shrinks} successful shrinks; final bbox {:?}", last_bbox);

        let pcb = export_to_kicad_pcb(&world);
        std::fs::write(&out_path, pcb).expect("write pcb");
        println!("wrote {}", out_path.display());
    }
}
