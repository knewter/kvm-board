pub mod resolve;
pub mod schema;

use std::collections::HashSet;
use std::path::Path;

use crate::model::board::ViaPadstackSpec;
use crate::model::constraint::{
    EdgeConstraint, FixedConstraint, GroupConstraint, ModuleConstraint, NearConstraint,
};
use crate::model::{Board, Component, Constraints, DesignGraph, Net};

use resolve::resolve_subcircuit;
use schema::{BoardToml, ConstraintsToml};

#[derive(Debug, thiserror::Error)]
pub enum LoadError {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),

    #[error("TOML parse error: {0}")]
    Toml(#[from] toml::de::Error),

    #[error("subcircuit not found: {0}")]
    SubcircuitNotFound(String),

    #[error("duplicate component ref: {0}")]
    DuplicateRef(String),

    #[error("unknown port {1} in subcircuit {0}")]
    UnknownPort(String, String),
}

/// Load a board TOML file, resolve all subcircuit imports, and build a `DesignGraph`.
pub fn load_design(path: &Path) -> Result<DesignGraph, LoadError> {
    let text = std::fs::read_to_string(path)?;
    let board_toml: BoardToml = toml::from_str(&text)?;

    let base_dir = path.parent().unwrap_or(Path::new("."));

    let board = Board {
        name: board_toml.board.name,
        description: board_toml.board.description,
        revision: board_toml.board.revision,
        width: board_toml.board.width,
        height: board_toml.board.height,
        layers: board_toml.board.layers,
        stackup: board_toml.board.stackup,
        net_classes: board_toml
            .net_classes
            .iter()
            .map(|nc| {
                use crate::model::board::NetClass;
                NetClass {
                    name: nc.name.clone(),
                    description: nc.description.clone(),
                    clearance: nc.clearance,
                    trace_width: nc.trace_width,
                    via_dia: nc.via_dia,
                    via_drill: nc.via_drill,
                    uvia_dia: nc.uvia_dia,
                    uvia_drill: nc.uvia_drill,
                    nets: nc.nets.clone(),
                }
            })
            .collect(),
        stackup_vias: board_toml
            .stackup_vias
            .iter()
            .map(|v| ViaPadstackSpec {
                from: v.from.clone(),
                to: v.to.clone(),
                pad_diameter: v.pad_diameter,
                drill: v.drill,
                clearance: v.clearance,
                name: v.name.clone(),
            })
            .collect(),
    };

    let mut components: Vec<Component> = Vec::new();
    let mut nets: Vec<Net> = Vec::new();
    let mut seen_refs: HashSet<String> = HashSet::new();

    // Resolve each subcircuit import
    for (alias, rel_path) in &board_toml.imports {
        let resolved = resolve_subcircuit(base_dir, alias, rel_path)?;

        for comp in resolved.components {
            if !seen_refs.insert(comp.ref_.clone()) {
                return Err(LoadError::DuplicateRef(comp.ref_.clone()));
            }
            components.push(comp);
        }

        // Merge nets: if a port-connected net already exists, merge pins into it
        for net in resolved.nets {
            if let Some(existing) = nets.iter_mut().find(|n| n.name == net.name) {
                existing.pins.extend(net.pins);
            } else {
                nets.push(net);
            }
        }
    }

    // Add board-level nets (cross-subcircuit wiring)
    for net_def in &board_toml.nets {
        let net = Net {
            name: net_def.name.clone(),
            pins: net_def.pins.clone(),
            port: net_def.port.clone(),
            class: net_def.class.clone(),
        };
        if let Some(existing) = nets.iter_mut().find(|n| n.name == net.name) {
            existing.pins.extend(net.pins);
        } else {
            nets.push(net);
        }
    }

    // Populate component.pins from nets.pins (reverse mapping).
    // For each net, iterate its pins (in "ref.pad_name" format) and add to component.pins.
    for net in &nets {
        for pin_str in &net.pins {
            // Parse "ref.pad_name" format: split on last dot.
            if let Some(last_dot) = pin_str.rfind('.') {
                let (comp_ref, pad_name) = pin_str.split_at(last_dot);
                let pad_name = &pad_name[1..]; // skip the dot
                if let Some(comp) = components.iter_mut().find(|c| c.ref_ == comp_ref) {
                    comp.pins.insert(pad_name.to_string(), net.name.clone());
                }
            }
        }
    }

    Ok(DesignGraph {
        board,
        components,
        nets,
        constraints: None,
        placement: None,
        routing: None,
        violations: Vec::new(),
        routing_constraints: board_toml.routing_constraints,
    })
}

/// Load a constraints TOML file and attach it to an existing `DesignGraph`.
pub fn load_constraints(design: &mut DesignGraph, path: &Path) -> Result<(), LoadError> {
    let text = std::fs::read_to_string(path)?;
    let ct: ConstraintsToml = toml::from_str(&text)?;

    let constraints = Constraints {
        module: if ct.modules.is_empty() {
            None
        } else {
            Some(
                ct.modules
                    .into_iter()
                    .map(|m| ModuleConstraint {
                        name: m.name,
                        headers: m.headers,
                        spacing: m.spacing,
                        edge: m.edge,
                    })
                    .collect(),
            )
        },
        edge: if ct.edges.is_empty() {
            None
        } else {
            Some(
                ct.edges
                    .into_iter()
                    .map(|e| EdgeConstraint {
                        ref_: e.ref_,
                        side: e.side,
                        align: e.align,
                        label: e.label,
                        pcb_edge_offset: e.pcb_edge_offset,
                        rotation: e.rotation,
                    })
                    .collect(),
            )
        },
        group: if ct.groups.is_empty() {
            None
        } else {
            Some(
                ct.groups
                    .into_iter()
                    .map(|g| GroupConstraint {
                        name: g.name,
                        refs: g.refs,
                        zone: g.zone,
                        stack: g.stack,
                        spacing: g.spacing,
                    })
                    .collect(),
            )
        },
        near: if ct.near.is_empty() {
            None
        } else {
            Some(
                ct.near
                    .into_iter()
                    .map(|n| NearConstraint {
                        ref_: n.ref_,
                        target: n.target,
                        max_distance: n.max_distance,
                    })
                    .collect(),
            )
        },
        fixed: if ct.fixed.is_empty() {
            None
        } else {
            Some(
                ct.fixed
                    .into_iter()
                    .map(|f| FixedConstraint {
                        ref_: f.ref_,
                        x: f.x,
                        y: f.y,
                        rotation: f.rotation,
                    })
                    .collect(),
            )
        },
    };

    design.constraints = Some(constraints);
    if ct.routing_constraints.is_some() {
        design.routing_constraints = ct.routing_constraints;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;
    use tempfile::TempDir;

    fn write_test_files(dir: &Path) {
        // Subcircuit: a simple power supply
        let subcircuit_toml = r#"
[subcircuit]
name = "power"
description = "3.3V LDO"

[ports]
VIN = "VCC_5V"
VOUT = "VCC_3V3"
GND = "GND"

[[component]]
ref = "U1"
value = "AMS1117-3.3"
footprint = "SOT-223"
pins = { VIN = "1", VOUT = "3", GND = "2" }

[[component]]
ref = "C1"
value = "10uF"
footprint = "0805"
pins = { "1" = "VIN", "2" = "GND" }

[[component]]
ref = "C2"
value = "22uF"
footprint = "0805"
pins = { "1" = "VOUT", "2" = "GND" }

[[net]]
name = "VIN"
pins = ["U1.VIN", "C1.1"]
port = "VIN"

[[net]]
name = "VOUT"
pins = ["U1.VOUT", "C2.1"]
port = "VOUT"

[[net]]
name = "GND"
pins = ["U1.GND", "C1.2", "C2.2"]
port = "GND"

[[net]]
name = "INTERNAL_FB"
pins = ["U1.VIN"]
"#;

        fs::write(dir.join("power.toml"), subcircuit_toml).unwrap();

        // Board-level TOML that imports the subcircuit
        let board_toml = r#"
[board]
name = "test-board"
description = "A test board"
revision = "1.0"
width = 100.0
height = 80.0
layers = 4
stackup = ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"]

[imports]
psu = "power.toml"

[[net]]
name = "VCC_5V"
pins = ["J1.VBUS"]
class = "power"

[[net]]
name = "GND"
pins = ["J1.GND"]
class = "power"
"#;

        fs::write(dir.join("board.toml"), board_toml).unwrap();

        // Constraints file
        let constraints_toml = r#"
[[edges]]
ref = "J1"
side = "left"
align = "center"
label = "KV-01 PWR"

[[groups]]
name = "psu_caps"
refs = ["psu.C1", "psu.C2"]
zone = "near_psu"
stack = "horizontal"
spacing = 2.0

[[near]]
ref = "psu.C1"
target = "psu.U1"
max_distance = 5.0

[[fixed]]
ref = "psu.C2"
x = 12.5
y = 30.0
rotation = 90.0
"#;

        fs::write(dir.join("constraints.toml"), constraints_toml).unwrap();
    }

    #[test]
    fn test_load_design_with_subcircuit() {
        let tmp = TempDir::new().unwrap();
        write_test_files(tmp.path());

        let design = load_design(&tmp.path().join("board.toml")).unwrap();

        // Board is loaded
        assert_eq!(design.board.name, "test-board");
        assert_eq!(design.board.width, 100.0);
        assert_eq!(design.board.layers, 4);

        // Components from subcircuit are prefixed with alias
        assert_eq!(design.components.len(), 3);
        let refs: Vec<&str> = design.components.iter().map(|c| c.ref_.as_str()).collect();
        assert!(refs.contains(&"psu.U1"));
        assert!(refs.contains(&"psu.C1"));
        assert!(refs.contains(&"psu.C2"));

        // Subcircuit field is set
        for comp in &design.components {
            assert_eq!(comp.subcircuit.as_deref(), Some("psu"));
        }

        // Port-connected nets use the port mapping name
        let vin_net = design.nets.iter().find(|n| n.name == "VCC_5V").unwrap();
        // Should have pins from both subcircuit (prefixed) and board level
        assert!(vin_net.pins.contains(&"psu.U1.VIN".to_string()));
        assert!(vin_net.pins.contains(&"psu.C1.1".to_string()));
        assert!(vin_net.pins.contains(&"J1.VBUS".to_string()));

        // Internal net is prefixed with /alias/
        let internal = design.nets.iter().find(|n| n.name == "/psu/INTERNAL_FB");
        assert!(internal.is_some(), "internal net should be prefixed");
        let internal = internal.unwrap();
        assert!(internal.pins.contains(&"psu.U1.VIN".to_string()));

        // GND net merges subcircuit + board-level pins
        let gnd_net = design.nets.iter().find(|n| n.name == "GND").unwrap();
        assert!(gnd_net.pins.contains(&"psu.U1.GND".to_string()));
        assert!(gnd_net.pins.contains(&"psu.C1.2".to_string()));
        assert!(gnd_net.pins.contains(&"psu.C2.2".to_string()));
        assert!(gnd_net.pins.contains(&"J1.GND".to_string()));
    }

    #[test]
    fn test_load_design_preserves_board_routing_constraints() {
        let tmp = TempDir::new().unwrap();
        let board_toml = r#"
[board]
name = "test"
width = 50.0
height = 40.0
layers = 2
stackup = ["F.Cu", "B.Cu"]

[routing_constraints.power_plane]
infer_outer_ground_pour = true
"#;
        fs::write(tmp.path().join("board.toml"), board_toml).unwrap();

        let design = load_design(&tmp.path().join("board.toml")).unwrap();
        assert!(
            design
                .routing_constraints
                .as_ref()
                .expect("routing constraints should be loaded")
                .power_plane
                .infer_outer_ground_pour
        );
    }

    #[test]
    fn test_load_constraints() {
        let tmp = TempDir::new().unwrap();
        write_test_files(tmp.path());

        let mut design = load_design(&tmp.path().join("board.toml")).unwrap();
        load_constraints(&mut design, &tmp.path().join("constraints.toml")).unwrap();

        let constraints = design.constraints.as_ref().unwrap();

        // Edge constraints
        let edges = constraints.edge.as_ref().unwrap();
        assert_eq!(edges.len(), 1);
        assert_eq!(edges[0].ref_, "J1");
        assert_eq!(edges[0].side, "left");
        assert_eq!(edges[0].label.as_deref(), Some("KV-01 PWR"));

        // Group constraints
        let groups = constraints.group.as_ref().unwrap();
        assert_eq!(groups.len(), 1);
        assert_eq!(groups[0].name, "psu_caps");
        assert_eq!(groups[0].refs, vec!["psu.C1", "psu.C2"]);

        // Near constraints
        let near = constraints.near.as_ref().unwrap();
        assert_eq!(near.len(), 1);
        assert_eq!(near[0].ref_, "psu.C1");
        assert_eq!(near[0].target, "psu.U1");
        assert_eq!(near[0].max_distance, Some(5.0));

        // Fixed constraints
        let fixed = constraints.fixed.as_ref().unwrap();
        assert_eq!(fixed.len(), 1);
        assert_eq!(fixed[0].ref_, "psu.C2");
        assert_eq!(fixed[0].x, 12.5);
        assert_eq!(fixed[0].y, 30.0);
        assert_eq!(fixed[0].rotation, Some(90.0));
    }

    #[test]
    fn test_load_real_constraints() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../hardware/constraints.toml");
        if !path.exists() {
            eprintln!("Skipping: constraints.toml not found at {:?}", path);
            return;
        }

        // Create a minimal design to attach constraints to
        let mut design = DesignGraph {
            board: Board {
                name: "test".into(),
                description: None,
                revision: None,
                width: 100.0,
                height: 80.0,
                layers: 4,
                stackup: None,
                net_classes: Vec::new(),
                stackup_vias: Vec::new(),
            },
            components: Vec::new(),
            nets: Vec::new(),
            constraints: None,
            placement: None,
            routing: None,
            violations: Vec::new(),
            routing_constraints: None,
        };

        load_constraints(&mut design, &path).unwrap();

        let constraints = design
            .constraints
            .as_ref()
            .expect("constraints should be set");

        let modules = constraints
            .module
            .as_ref()
            .expect("modules should be present");
        assert!(
            modules.len() >= 1,
            "Expected at least 1 module, got {}",
            modules.len()
        );

        let edges = constraints.edge.as_ref().expect("edges should be present");
        assert!(
            edges.len() >= 4,
            "Expected at least 4 edge constraints, got {}",
            edges.len()
        );

        let groups = constraints
            .group
            .as_ref()
            .expect("groups should be present");
        assert!(
            groups.len() >= 5,
            "Expected at least 5 groups, got {}",
            groups.len()
        );

        let near = constraints.near.as_ref().expect("near should be present");
        assert!(
            near.len() >= 5,
            "Expected at least 5 near constraints, got {}",
            near.len()
        );

        // Spot-check specific values
        let hdmi_edge = edges.iter().find(|e| e.ref_ == "J6").expect("J6 edge");
        assert_eq!(hdmi_edge.side, "top");
        assert_eq!(hdmi_edge.align.as_deref(), Some("pcb_edge_marker"));
        assert_eq!(hdmi_edge.label.as_deref(), Some("KV-01 HDMI IN"));
        assert_eq!(hdmi_edge.pcb_edge_offset, Some(3.5));

        let pwr_edge = edges.iter().find(|e| e.ref_ == "J8").expect("J8 edge");
        assert_eq!(pwr_edge.side, "top");
        assert_eq!(pwr_edge.label.as_deref(), Some("KV-02 PWR"));

        let duo_module = modules
            .iter()
            .find(|m| m.name == "DuoS")
            .expect("DuoS module");
        assert_eq!(duo_module.headers, vec!["J1", "J2"]);
        assert_eq!(duo_module.spacing, Some(38.0));
        assert_eq!(duo_module.edge.as_deref(), Some("right"));
    }

    #[test]
    fn test_load_full_board() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../hardware/design/kehvm.toml");
        if !path.exists() {
            eprintln!("Skipping: kehvm.toml not found at {:?}", path);
            return;
        }
        let design = load_design(&path).unwrap();
        assert_eq!(design.board.name, "kehVM");
        assert!(
            design.components.len() >= 50,
            "expected >= 50 components, got {}",
            design.components.len()
        );
        assert!(
            design.nets.len() >= 30,
            "expected >= 30 nets, got {}",
            design.nets.len()
        );

        // Verify component prefixing
        let pwr_u1 = design.components.iter().find(|c| c.ref_ == "pwr.U1");
        assert!(pwr_u1.is_some(), "pwr.U1 should exist");
        assert_eq!(pwr_u1.unwrap().value, "AMS1117-3.3");

        let hdmi_u5 = design.components.iter().find(|c| c.ref_ == "hdmi.U5");
        assert!(hdmi_u5.is_some(), "hdmi.U5 should exist");

        let usbc_j8 = design.components.iter().find(|c| c.ref_ == "conn.J8");
        assert_eq!(
            usbc_j8.and_then(|c| c.model.as_deref()),
            Some("3dmodels/Connector_USB.3dshapes/USB_C_Receptacle_HRO_TYPE-C-31-M-12.step"),
        );

        // Verify power nets merge across subcircuits
        let gnd = design.nets.iter().find(|n| n.name == "GND");
        assert!(gnd.is_some(), "GND net should exist");
        assert!(
            gnd.unwrap().pins.len() >= 10,
            "GND should have many pins merged from subcircuits, got {}",
            gnd.unwrap().pins.len()
        );

        let v3_3 = design.nets.iter().find(|n| n.name == "+3V3");
        assert!(v3_3.is_some(), "+3V3 net should exist");
    }

    #[test]
    fn board_parses_stackup_vias_from_toml() {
        let toml_str = r#"
[board]
name = "test"
width = 100.0
height = 100.0
layers = 4
stackup = ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"]

[[stackup_vias]]
name = "BGA microvia"
from = "F.Cu"
to = "In1.Cu"
pad_diameter = 0.25
drill = 0.15
clearance = 0.09

[[stackup_vias]]
from = "F.Cu"
to = "B.Cu"
pad_diameter = 0.45
drill = 0.20
clearance = 0.15
"#;
        let raw: schema::BoardToml = toml::from_str(toml_str).expect("parse");
        assert_eq!(raw.stackup_vias.len(), 2);
        assert_eq!(raw.stackup_vias[0].from, "F.Cu");
        assert_eq!(raw.stackup_vias[0].to, "In1.Cu");
        assert!((raw.stackup_vias[0].pad_diameter - 0.25).abs() < 1e-9);
        assert_eq!(raw.stackup_vias[0].name.as_deref(), Some("BGA microvia"));
        assert_eq!(raw.stackup_vias[1].name, None);
        assert_eq!(raw.stackup_vias[1].from, "F.Cu");
        assert_eq!(raw.stackup_vias[1].to, "B.Cu");
        assert!((raw.stackup_vias[1].pad_diameter - 0.45).abs() < 1e-9);
    }

    #[test]
    fn test_subcircuit_not_found() {
        let tmp = TempDir::new().unwrap();
        let board_toml = r#"
[board]
name = "test"
width = 50.0
height = 50.0
layers = 2

[imports]
missing = "nonexistent.toml"
"#;
        fs::write(tmp.path().join("board.toml"), board_toml).unwrap();

        let result = load_design(&tmp.path().join("board.toml"));
        assert!(result.is_err());
        match result.unwrap_err() {
            LoadError::SubcircuitNotFound(path) => {
                assert_eq!(path, "nonexistent.toml");
            }
            other => panic!("expected SubcircuitNotFound, got: {other}"),
        }
    }
}
