//! Phase 3 kvm smoke gate.
//! Run with: cargo test -p pcb-global-router --test kvm_smoke_test --release -- --ignored

use std::path::PathBuf;
use std::collections::{BTreeMap, BTreeSet};

use pcb_global_router::Phase3GlobalRouteStage;
use pcb_escape::Phase2EscapeStage;
use pcb_placer_v2::{KicadModFootprintDb, Knobs, Phase1PlaceStage};
use pcb_world::{NetId, SpatialWorld, Stage, StageOutcome, StageTrait, WorldObject};

fn search_dirs() -> Vec<PathBuf> {
    let mut dirs = Vec::new();
    let sys = PathBuf::from("/usr/share/kicad/footprints");
    if sys.exists() { dirs.push(sys); }
    if let Some(home) = std::env::var_os("HOME") {
        let user = PathBuf::from(home).join(".local/share/kicad/footprints");
        if user.exists() { dirs.push(user); }
    }
    dirs
}

#[ignore]
#[test]
fn phase3_kvm_smoke() {
    let toml_path = PathBuf::from("../../hardware/design/kehvm.toml");
    assert!(toml_path.exists(), "kvm TOML missing at {:?}", toml_path);

    let dirs = search_dirs();
    assert!(!dirs.is_empty(), "no system KiCad footprint dirs found");

    let dg = designgraph::toml_parser::load_design(&toml_path).expect("load kvm TOML");

    let mut world = SpatialWorld::new();
    let fp = KicadModFootprintDb::with_search_dirs(dirs);

    // Run all 3 stages.
    let mut p1 = Phase1PlaceStage::new(dg.clone(), Box::new(fp), Knobs::default());
    let outcome1 = p1.run(&mut world);
    assert!(matches!(outcome1, StageOutcome::Committed), "Phase 1 failed: {outcome1:?}");

    let mut p2 = Phase2EscapeStage::new(dg.clone());
    let outcome2 = p2.run(&mut world);
    assert!(matches!(outcome2, StageOutcome::Committed), "Phase 2 failed: {outcome2:?}");

    let mut p3 = Phase3GlobalRouteStage::new(dg);
    let outcome3 = p3.run(&mut world);
    assert!(matches!(outcome3, StageOutcome::Committed), "Phase 3 failed: {outcome3:?}");

    // Diagnostics.
    let n_packages = world.dense_packages().count();
    let dense_components: BTreeSet<_> = world.dense_packages().map(|p| p.component.clone()).collect();

    // Per-net pad count in dense packages.
    let mut nets_with_pads: BTreeMap<NetId, usize> = BTreeMap::new();
    for (_, e) in world.iter() {
        if let WorldObject::Pad { component, net: Some(net), .. } = &e.object {
            if dense_components.contains(component) {
                *nets_with_pads.entry(net.clone()).or_insert(0) += 1;
            }
        }
    }
    let routable_nets: BTreeSet<NetId> = nets_with_pads.iter()
        .filter(|(_, count)| **count >= 2)
        .map(|(net, _)| net.clone())
        .collect();

    // Per-net global tracks.
    let mut nets_with_global_tracks: BTreeSet<NetId> = BTreeSet::new();
    for (_, e) in world.iter() {
        if let WorldObject::Track { net, .. } = &e.object {
            if matches!(e.source, Stage::GlobalRoute) {
                nets_with_global_tracks.insert(net.clone());
            }
        }
    }

    let routed_routable_nets: BTreeSet<_> = routable_nets.intersection(&nets_with_global_tracks).cloned().collect();

    let n_global_tracks = world.iter().filter(|(_, e)| {
        matches!(&e.object, WorldObject::Track { .. }) && matches!(e.source, Stage::GlobalRoute)
    }).count();
    let n_vias = world.iter().filter(|(_, e)| matches!(e.object, WorldObject::Via { .. })).count();
    let n_drops = world.iter().filter(|(_, e)| matches!(e.object, WorldObject::PlaneDrop { .. })).count();

    let coverage = routed_routable_nets.len() as f64 / routable_nets.len().max(1) as f64;

    eprintln!(
        "phase 3 kvm smoke: {n_packages} packages, {} routable nets in dense pkgs, \
         {} routed, coverage {:.1}%, {n_vias} vias, {n_drops} drops, {n_global_tracks} global tracks",
        routable_nets.len(),
        routed_routable_nets.len(),
        coverage * 100.0,
    );

    assert!(n_packages >= 1, "expected ≥1 dense package");
    assert!(coverage >= 0.80,
        "expected ≥80% routable-net coverage, got {:.1}% ({}/{})",
        coverage * 100.0, routed_routable_nets.len(), routable_nets.len(),
    );

    // Final gcell overflow must be finite (sanity, since we just printed it).
    let grid = world.gcell_grid();
    let mut total_overflow = 0u64;
    for layer in 0..grid.layers {
        for y in 0..grid.height {
            for x in 0..grid.width {
                if let Some(s) = grid.get(pcb_world::ids::GCellCoord { layer, x, y }) {
                    let over = s.demand.saturating_sub(s.capacity);
                    total_overflow += over as u64;
                }
            }
        }
    }
    eprintln!("phase 3 kvm smoke: total overflow = {total_overflow}");
    assert!(total_overflow < 1_000_000, "overflow {} suspiciously large", total_overflow);
}
