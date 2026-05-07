use std::path::PathBuf;

use designgraph::toml_parser::load_design;
use pcb_engine::{kicad_export::export_to_kicad_pcb, Orchestrator, Stage};
use pcb_placer_v2::{KicadModFootprintDb, Knobs, Phase1PlaceStage};
use pcb_world::SpatialWorld;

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
        let fp_db: Box<dyn pcb_placer_v2::FootprintDatabase> = if footprint_dirs.is_empty() {
            // Fall back to a synthetic db; integration test supplies fixtures.
            Box::new(pcb_placer_v2::SyntheticFootprintDb::with_fixtures())
        } else {
            Box::new(KicadModFootprintDb::from_pretty_dirs(&footprint_dirs).expect("load footprints"))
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
    }
}
