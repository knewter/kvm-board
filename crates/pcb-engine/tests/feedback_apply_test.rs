use geo_types::{Coord, LineString, Polygon};
use pcb_engine::{AppliedSummary, Orchestrator};
use pcb_world::{
    CommitState, Feedback, NetId, Owner, PkgId, Stage, WorldObject, SpatialWorld,
};

fn world_with_outline(w: f64, h: f64) -> SpatialWorld {
    let mut world = SpatialWorld::new();
    let outer = LineString(vec![
        Coord { x: 0.0, y: 0.0 },
        Coord { x: w, y: 0.0 },
        Coord { x: w, y: h },
        Coord { x: 0.0, y: h },
        Coord { x: 0.0, y: 0.0 },
    ]);
    world.set_board_edge(Polygon::new(outer, vec![]));
    world
}

#[test]
fn apply_feedback_empty_returns_zero_summary() {
    let mut world = world_with_outline(50.0, 50.0);
    let summary = Orchestrator::apply_feedback(&mut world, &[]);
    assert_eq!(summary, AppliedSummary::default());
}

#[test]
fn respread_region_deposits_heatmap() {
    let mut world = world_with_outline(50.0, 50.0);
    let fb = vec![Feedback::RespreadRegion {
        bbox: ((10.0, 10.0), (15.0, 15.0)),
        urgency: 1.0,
        reason: "test".to_string(),
    }];
    let summary = Orchestrator::apply_feedback(&mut world, &fb);
    assert_eq!(summary.respread_regions, 1);
    assert!(summary.heatmap_total_added > 0.0);
    // Sample heatmap inside the region.
    assert!(world.heatmap().sample((12.5, 12.5)) > 0.0);
}

#[test]
fn reescape_package_clears_escape_objects() {
    let mut world = world_with_outline(50.0, 50.0);
    // Insert a fake escape via owned by package 7.
    world.insert(
        WorldObject::Via {
            net: NetId::from_str("/A"),
            span: ("F.Cu".to_string(), "B.Cu".to_string()),
            pos: (10.0, 10.0),
            padstack_id: "v0.45".to_string(),
            drilled_pad: None,
        },
        Owner::DensePackage(PkgId(7)),
        Stage::Escape,
        CommitState::Committed,
    );
    let prior_count = world.iter().count();
    let fb = vec![Feedback::ReescapePackage {
        pkg: 7,
        forbidden_dirs: vec![],
        reason: "test".to_string(),
    }];
    let summary = Orchestrator::apply_feedback(&mut world, &fb);
    assert_eq!(summary.reescape_packages, 1);
    assert!(world.iter().count() < prior_count, "expected escape via removed");
}

#[test]
fn bump_history_increases_gcell_history() {
    let mut world = world_with_outline(20.0, 20.0);
    world.init_gcell_grid(20, 20, 1, 1.0, (0.0, 0.0));
    let fb = vec![Feedback::BumpHistory {
        region: ((5.0, 5.0), (10.0, 10.0)),
        layer: "F.Cu".to_string(),
        amount: 0.5,
    }];
    let _summary = Orchestrator::apply_feedback(&mut world, &fb);
    let grid = world.gcell_grid();
    let cell = grid.get(pcb_world::ids::GCellCoord { layer: 0, x: 7, y: 7 }).unwrap();
    assert!(cell.history > 0.0);
}
