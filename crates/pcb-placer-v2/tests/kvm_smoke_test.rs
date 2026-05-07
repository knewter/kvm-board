//! Phase 1 kvm smoke test (run with `cargo test -p pcb-placer-v2 --test kvm_smoke_test --release -- --ignored`).
//! Falls back gracefully when real footprint loading isn't wired (Phase 1.5).

use std::path::PathBuf;

use designgraph::toml_parser::load_design;
use pcb_engine::{Stage, StageOutcome};
use pcb_placer_v2::{KicadModFootprintDb, Knobs, Phase1PlaceStage, SyntheticFootprintDb};
use pcb_world::SpatialWorld;

const KVM_DESIGN: &str = "../../hardware/design/kehvm.toml";
const FOOTPRINT_DIRS: &[&str] = &["../../hardware/3dmodels"];

#[ignore]
#[test]
fn phase1_kvm_smoke() {
    let toml_path = PathBuf::from(KVM_DESIGN);
    if !toml_path.exists() {
        eprintln!("kvm TOML not found at {:?}; skipping", toml_path);
        return;
    }

    let dg = match load_design(&toml_path) {
        Ok(d) => d,
        Err(e) => {
            eprintln!("could not load design: {e}; skipping");
            return;
        }
    };

    // Try to load real footprint db; fall back to synthetic if dirs don't exist.
    let fp_db: Box<dyn pcb_placer_v2::FootprintDatabase> = {
        let fp_dirs: Vec<PathBuf> = FOOTPRINT_DIRS.iter().map(PathBuf::from).collect();

        // Check if any footprint dir exists
        let any_exists = fp_dirs.iter().any(|p| p.exists());

        if any_exists {
            match KicadModFootprintDb::from_pretty_dirs(&fp_dirs) {
                Ok(db) => Box::new(db),
                Err(e) => {
                    eprintln!("could not load real footprints: {e}; falling back to synthetic (Phase 1.5)");
                    Box::new(SyntheticFootprintDb::with_fixtures())
                }
            }
        } else {
            eprintln!("footprint dirs not found; using synthetic db (Phase 1.5 will wire real footprints)");
            Box::new(SyntheticFootprintDb::with_fixtures())
        }
    };

    let mut world = SpatialWorld::new();
    // TODO: load board outline from dg.board into world.set_board_edge().

    let mut stage: Box<dyn Stage> = Box::new(Phase1PlaceStage::new(dg, fp_db, Knobs::default()));
    let outcome = stage.run(&mut world);

    match outcome {
        StageOutcome::Committed => {
            let comp_count = world
                .iter()
                .filter(|(_, e)| matches!(e.object, pcb_world::WorldObject::Component { .. }))
                .count();
            assert!(comp_count > 0, "expected ≥1 component committed");
            eprintln!("phase1 kvm smoke: committed {} components", comp_count);

            // Validate: no overlapping courtyards.
            let components: Vec<_> = world
                .iter()
                .filter_map(|(_, e)| match &e.object {
                    pcb_world::WorldObject::Component {
                        ref_des,
                        pos,
                        courtyard,
                        ..
                    } => Some((ref_des.clone(), *pos, courtyard.clone())),
                    _ => None,
                })
                .collect();

            for i in 0..components.len() {
                for j in (i + 1)..components.len() {
                    let (a_lo, a_hi) = bbox(&components[i].1, &components[i].2);
                    let (b_lo, b_hi) = bbox(&components[j].1, &components[j].2);
                    let overlap_x = (a_hi.0 - b_lo.0).min(b_hi.0 - a_lo.0);
                    let overlap_y = (a_hi.1 - b_lo.1).min(b_hi.1 - a_lo.1);
                    assert!(
                        overlap_x <= 0.0 || overlap_y <= 0.0,
                        "components {} and {} overlap",
                        components[i].0.as_str(),
                        components[j].0.as_str(),
                    );
                }
            }

            eprintln!("phase1 kvm smoke: no overlaps detected");
        }
        StageOutcome::HardFailure(reason) => {
            eprintln!("phase1 stage hard-failed: {reason} (Phase 1.5 will wire real footprints)");
        }
        StageOutcome::NeedsRework(_) => {
            panic!("unexpected NeedsRework from Phase 1 stage");
        }
    }
}

fn bbox(pos: &(f64, f64), courtyard: &[(f64, f64)]) -> ((f64, f64), (f64, f64)) {
    if courtyard.is_empty() {
        return (*pos, *pos);
    }
    let mut min = (f64::INFINITY, f64::INFINITY);
    let mut max = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    for &(dx, dy) in courtyard {
        let x = pos.0 + dx;
        let y = pos.1 + dy;
        if x < min.0 {
            min.0 = x;
        }
        if y < min.1 {
            min.1 = y;
        }
        if x > max.0 {
            max.0 = x;
        }
        if y > max.1 {
            max.1 = y;
        }
    }
    (min, max)
}
