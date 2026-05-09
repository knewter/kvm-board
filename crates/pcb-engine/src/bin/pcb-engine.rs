use std::path::PathBuf;

use designgraph::toml_parser::load_design;
use pcb_engine::{kicad_export::export_to_kicad_pcb, Orchestrator, OrchestratorConfig, Stage};
use pcb_placer_v2::{KicadModFootprintDb, Knobs, Phase1PlaceStage, SyntheticFootprintDb};
use pcb_world::SpatialWorld;
use pcb_escape::Phase2EscapeStage;
use pcb_global_router::Phase3GlobalRouteStage;
use pcb_detailed_router::Phase4DetailedRouterStage;

/// Find the constraints.toml adjacent to a design TOML.
/// Checks: <design_dir>/constraints.toml then <design_dir>/../constraints.toml.
fn find_constraints_toml(design_path: &std::path::Path) -> Option<PathBuf> {
    let design_dir = design_path.parent()?;
    let local = design_dir.join("constraints.toml");
    if local.exists() {
        return Some(local);
    }
    let parent = design_dir.parent().map(|p| p.join("constraints.toml"))?;
    if parent.exists() {
        Some(parent)
    } else {
        None
    }
}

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
        let mut p1 = Phase1PlaceStage::new(dg, fp_db, knobs);
        if let Some(cp) = find_constraints_toml(&design_path) {
            eprintln!("phase 1: loading constraints from {}", cp.display());
            p1 = p1.with_constraints_path(cp);
        }
        let stage: Box<dyn Stage> = Box::new(p1);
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
        let mut stage_p1 = Phase1PlaceStage::new(dg.clone(), fp_db, knobs);
        if let Some(cp) = find_constraints_toml(&design_path) {
            eprintln!("phase 2: loading constraints from {}", cp.display());
            stage_p1 = stage_p1.with_constraints_path(cp);
        }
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
        let mut stage_p1 = Phase1PlaceStage::new(dg.clone(), fp_db, knobs);
        if let Some(cp) = find_constraints_toml(&design_path) {
            eprintln!("phase 3: loading constraints from {}", cp.display());
            stage_p1 = stage_p1.with_constraints_path(cp);
        }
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
        let mut stage_p1 = Phase1PlaceStage::new(dg.clone(), fp_db, knobs);
        if let Some(cp) = find_constraints_toml(&design_path) {
            eprintln!("phase 4: loading constraints from {}", cp.display());
            stage_p1 = stage_p1.with_constraints_path(cp);
        }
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
        let design_path = design_path.expect("--design required");
        let out_path = out_path.unwrap_or_else(|| PathBuf::from("/tmp/pcb-engine-phase5/board.kicad_pcb"));
        std::fs::create_dir_all(out_path.parent().unwrap()).expect("mkdir out");

        let mut dg = load_design(&design_path).expect("read design TOML");
        if let Some(cp) = find_constraints_toml(&design_path) {
            eprintln!("phase 5: loading constraints from {}", cp.display());
            if let Err(e) = designgraph::toml_parser::load_constraints(&mut dg, &cp) {
                eprintln!("phase 5: WARNING: failed to load constraints: {e}");
            }
        }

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

        // Run Phase 5 shrink loop using the library function
        let _report = pcb_engine::run_phase5_shrink(&mut world, &dg, &footprint_dirs, &knobs, &budget);

        let pcb = export_to_kicad_pcb(&world);
        std::fs::write(&out_path, pcb).expect("write pcb");
        println!("wrote {}", out_path.display());
    } else if phase == 7 {
        use pcb_engine::run_phase4_7_with_feedback;

        let design_path = design_path.expect("--design required");
        let out_path = out_path.unwrap_or_else(|| PathBuf::from("/tmp/pcb-engine-phase4.7/board.kicad_pcb"));
        std::fs::create_dir_all(out_path.parent().unwrap()).expect("mkdir out");

        let mut dg = load_design(&design_path).expect("load design TOML");
        if let Some(cp) = find_constraints_toml(&design_path) {
            eprintln!("phase 7: loading constraints from {}", cp.display());
            if let Err(e) = designgraph::toml_parser::load_constraints(&mut dg, &cp) {
                eprintln!("phase 7: WARNING: failed to load constraints: {e}");
            }
        }
        let footprint_dirs = if footprint_dirs.is_empty() {
            default_footprint_search_dirs()
        } else {
            footprint_dirs
        };

        let mut knobs = Knobs::default();
        knobs.seed = seed;
        // weight_heat / weight_gr will be bumped by run_phase4_7_with_feedback if 0.0.

        let mut world = SpatialWorld::new();
        let report = run_phase4_7_with_feedback(&mut world, &dg, &footprint_dirs, &knobs, 4);

        eprintln!("phase 4.7 final report:");
        eprintln!("  rounds executed: {}", report.round_results.len());
        eprintln!("  final coverage: {:.1}%", report.final_coverage * 100.0);
        eprintln!("  final failed nets: {}", report.final_failed);
        eprintln!("  converged: {}", report.converged);
        eprintln!("  per-round summary:");
        for r in &report.round_results {
            eprintln!(
                "    round {}: coverage {:.1}%, failed {}, feedback {} (R/C/E/H = {}/{}/{}/{}, heat += {:.2})",
                r.round, r.coverage * 100.0, r.failed_nets, r.feedback_count,
                r.feedback_applied.respread_regions,
                r.feedback_applied.respread_clusters,
                r.feedback_applied.reescape_packages,
                r.feedback_applied.history_bumps,
                r.feedback_applied.heatmap_total_added,
            );
        }

        let pcb = export_to_kicad_pcb(&world);
        std::fs::write(&out_path, pcb).expect("write pcb");
        println!("wrote {}", out_path.display());
    }
}
