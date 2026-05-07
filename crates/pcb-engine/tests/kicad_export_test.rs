use geo_types::{Coord, LineString, Polygon};
use pcb_engine::kicad_export::export_to_kicad_pcb;
use pcb_world::{
    CommitState, Owner, RefDes, SpatialWorld, Stage, WorldObject,
};

#[test]
fn export_emits_outline_components_and_layers() {
    let mut world = SpatialWorld::new();
    let outer = LineString(vec![
        Coord { x: 0.0, y: 0.0 },
        Coord { x: 100.0, y: 0.0 },
        Coord { x: 100.0, y: 80.0 },
        Coord { x: 0.0, y: 80.0 },
        Coord { x: 0.0, y: 0.0 },
    ]);
    world.set_board_edge(Polygon::new(outer, vec![]));
    world.insert(
        WorldObject::Component {
            ref_des: RefDes::from_str("U1"),
            footprint_id: "Test:R0402".to_string(),
            pos: (10.0, 20.0),
            rotation_rad: 0.0,
            layer: "F.Cu".to_string(),
            courtyard: vec![],
            pads: vec![],
        },
        Owner::Component(RefDes::from_str("U1")),
        Stage::Place,
        CommitState::Committed,
    );

    let pcb = export_to_kicad_pcb(&world);
    assert!(pcb.contains("(kicad_pcb"));
    assert!(pcb.contains("(footprint"));
    assert!(pcb.contains("U1"));
    assert!(pcb.contains("Edge.Cuts") || pcb.contains("(gr_line") || pcb.contains("(gr_poly"));
}
