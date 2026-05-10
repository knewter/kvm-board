//! Phase 4.9.3: net_class blocks land in the DRC PCB export so kicad-cli uses
//! router-class clearances instead of board defaults.

use designgraph::DesignGraph;
use designgraph::model::Board;
use designgraph::model::board::NetClass;
use pcb_detailed_router::drc::export_world_for_drc;
use pcb_world::SpatialWorld;

fn make_dg(net_classes: Vec<NetClass>) -> DesignGraph {
    DesignGraph {
        board: Board {
            name: "test".into(),
            description: None,
            revision: None,
            width: 100.0,
            height: 100.0,
            layers: 4,
            stackup: Some(vec!["F.Cu".into(), "In1.Cu".into(), "B.Cu".into()]),
            net_classes,
            stackup_vias: vec![],
        },
        components: vec![],
        nets: vec![],
        constraints: None,
        placement: None,
        routing: None,
        violations: vec![],
        routing_constraints: None,
    }
}

#[test]
fn drc_export_writes_net_class_blocks() {
    let dg = make_dg(vec![NetClass {
        name: "BGA_ESCAPE".into(),
        description: Some("Tight BGA escape".into()),
        clearance: 0.05,
        trace_width: 0.10,
        via_dia: 0.23,
        via_drill: 0.10,
        uvia_dia: Some(0.23),
        uvia_drill: Some(0.10),
        nets: vec!["/HDMI_D0_P".into(), "/HDMI_D0_N".into()],
    }]);

    let world = SpatialWorld::new();
    let pcb = export_world_for_drc(&world, &dg);

    assert!(pcb.contains("(net_class \"BGA_ESCAPE\""), "missing class name. Got:\n{pcb}");
    assert!(pcb.contains("(clearance 0.05)"), "missing clearance");
    assert!(pcb.contains("(trace_width 0.1)"), "missing trace_width");
    assert!(pcb.contains("(add_net \"/HDMI_D0_P\")"), "missing net assignment");
    assert!(pcb.contains("(uvia_dia 0.23)"), "missing uvia_dia");
    assert!(pcb.contains("Tight BGA escape"), "missing description");
}

#[test]
fn drc_export_handles_empty_net_classes() {
    let dg = make_dg(vec![]);

    let world = SpatialWorld::new();
    let pcb = export_world_for_drc(&world, &dg);

    assert!(!pcb.contains("(net_class"), "should not emit any net_class block");
}
