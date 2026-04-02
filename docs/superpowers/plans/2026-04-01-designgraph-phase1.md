# DesignGraph Phase 1 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a Rust crate (`designgraph`) that loads PCB designs from hierarchical TOML, validates them, and exports to KiCad format, with Python bindings via PyO3.

**Architecture:** Rust data model owns components, nets, constraints, placement, and routing as a typed graph. TOML parser resolves subcircuit imports and wires cross-subcircuit nets. KiCad exporter produces `.kicad_pcb` and `.kicad_sch` files. Python accesses the graph via PyO3 for the analytical placer.

**Tech Stack:** Rust (serde, toml, pyo3), Python 3.12, KiCad 10 S-expression format.

---

### Task 1: Cargo Workspace + Crate Scaffold

**Files:**
- Create: `Cargo.toml` (workspace root)
- Create: `crates/designgraph/Cargo.toml`
- Create: `crates/designgraph/src/lib.rs`

- [ ] **Step 1: Create workspace Cargo.toml at repo root**

```toml
# Cargo.toml (repo root)
[workspace]
members = ["crates/designgraph"]
resolver = "2"
```

- [ ] **Step 2: Create crate directory and Cargo.toml**

```bash
mkdir -p crates/designgraph/src
```

```toml
# crates/designgraph/Cargo.toml
[package]
name = "designgraph"
version = "0.1.0"
edition = "2024"

[dependencies]
serde = { version = "1", features = ["derive"] }
toml = "0.8"
thiserror = "2"
indexmap = { version = "2", features = ["serde"] }

[dev-dependencies]
tempfile = "3"
```

- [ ] **Step 3: Create lib.rs with empty module declarations**

```rust
// crates/designgraph/src/lib.rs
pub mod model;
pub mod toml_parser;
pub mod export;
pub mod import;
pub mod validate;

pub use model::DesignGraph;
```

- [ ] **Step 4: Create module stubs**

Create `crates/designgraph/src/model/mod.rs`:
```rust
pub mod board;
pub mod component;
pub mod net;
pub mod constraint;
pub mod placement;
pub mod routing;
pub mod violation;

use board::Board;
use component::Component;
use net::Net;
use constraint::Constraints;
use placement::Placement;
use routing::Routing;
use violation::Violation;

/// The unified PCB design graph.
/// Owns all design data — components, nets, constraints, placement, routing.
pub struct DesignGraph {
    pub board: Board,
    pub components: Vec<Component>,
    pub nets: Vec<Net>,
    pub constraints: Constraints,
    pub placement: Placement,
    pub routing: Routing,
    pub violations: Vec<Violation>,
}
```

Create empty stubs for each sub-module:

`crates/designgraph/src/model/board.rs`:
```rust
use serde::Deserialize;

#[derive(Debug, Clone, Deserialize)]
pub struct Board {
    pub name: String,
    pub description: Option<String>,
    pub revision: Option<String>,
    pub width: f64,
    pub height: f64,
    pub layers: u8,
    pub stackup: Vec<String>,
}
```

`crates/designgraph/src/model/component.rs`:
```rust
use serde::Deserialize;
use indexmap::IndexMap;

#[derive(Debug, Clone, Deserialize)]
pub struct Component {
    #[serde(rename = "ref")]
    pub ref_: String,
    pub value: String,
    pub footprint: String,
    pub mpn: Option<String>,
    pub subcircuit: Option<String>,
    #[serde(default)]
    pub pins: IndexMap<String, String>,
}
```

`crates/designgraph/src/model/net.rs`:
```rust
use serde::Deserialize;

#[derive(Debug, Clone, Deserialize)]
pub struct Net {
    pub name: String,
    pub pins: Vec<String>,
    pub port: Option<String>,
    pub class: Option<String>,
}

#[derive(Debug, Clone)]
pub struct ResolvedPinRef {
    pub component: String,
    pub pin: String,
}
```

`crates/designgraph/src/model/constraint.rs`:
```rust
use serde::Deserialize;

#[derive(Debug, Clone, Default, Deserialize)]
pub struct Constraints {
    #[serde(default)]
    pub edges: Vec<EdgeConstraint>,
    #[serde(default)]
    pub modules: Vec<ModuleConstraint>,
    #[serde(default)]
    pub groups: Vec<GroupConstraint>,
    #[serde(default)]
    pub near: Vec<NearConstraint>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct EdgeConstraint {
    #[serde(rename = "ref")]
    pub ref_: String,
    pub side: String,
    pub align: Option<String>,
    pub label: Option<String>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct ModuleConstraint {
    pub name: String,
    pub headers: Vec<String>,
    pub spacing: f64,
    pub edge: String,
}

#[derive(Debug, Clone, Deserialize)]
pub struct GroupConstraint {
    pub name: String,
    pub refs: Vec<String>,
    pub zone: Option<String>,
    pub stack: Option<String>,
    pub spacing: Option<f64>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct NearConstraint {
    #[serde(rename = "ref")]
    pub ref_: String,
    pub target: String,
    pub max_distance: f64,
}
```

`crates/designgraph/src/model/placement.rs`:
```rust
use std::collections::HashMap;

#[derive(Debug, Clone, Default)]
pub struct Placement {
    pub positions: HashMap<String, Position>,
}

#[derive(Debug, Clone, Copy)]
pub struct Position {
    pub x: f64,
    pub y: f64,
    pub rotation: f64,
}
```

`crates/designgraph/src/model/routing.rs`:
```rust
#[derive(Debug, Clone, Default)]
pub struct Routing {
    pub traces: Vec<Trace>,
    pub vias: Vec<Via>,
}

#[derive(Debug, Clone)]
pub struct Trace {
    pub net: String,
    pub layer: String,
    pub width: f64,
    pub points: Vec<(f64, f64)>,
}

#[derive(Debug, Clone)]
pub struct Via {
    pub net: String,
    pub x: f64,
    pub y: f64,
    pub size: f64,
    pub drill: f64,
}
```

`crates/designgraph/src/model/violation.rs`:
```rust
#[derive(Debug, Clone)]
pub struct Violation {
    pub type_: String,
    pub description: String,
    pub x: f64,
    pub y: f64,
    pub severity: String,
}
```

Create empty module stubs:

`crates/designgraph/src/toml_parser.rs`:
```rust
pub fn placeholder() {}
```

`crates/designgraph/src/export/mod.rs`:
```rust
pub mod kicad_pcb;
pub mod kicad_sch;
```

`crates/designgraph/src/export/kicad_pcb.rs`:
```rust
pub fn placeholder() {}
```

`crates/designgraph/src/export/kicad_sch.rs`:
```rust
pub fn placeholder() {}
```

`crates/designgraph/src/import/mod.rs`:
```rust
pub mod kicad_pcb;
```

`crates/designgraph/src/import/kicad_pcb.rs`:
```rust
pub fn placeholder() {}
```

`crates/designgraph/src/validate.rs`:
```rust
pub fn placeholder() {}
```

- [ ] **Step 5: Verify it compiles**

```bash
cargo build
```

Expected: compiles with no errors (warnings about unused code are fine).

- [ ] **Step 6: Commit**

```bash
git add Cargo.toml crates/
git commit -m "feat: designgraph crate scaffold with data model types"
```

---

### Task 2: TOML Parser — Board + Subcircuit Loading

**Files:**
- Modify: `crates/designgraph/src/toml_parser.rs`
- Create: `crates/designgraph/src/toml_parser/mod.rs` (replace file with module dir)
- Test: inline `#[cfg(test)]` module

This is the core of Phase 1 — load hierarchical TOML files, resolve subcircuit imports, wire cross-subcircuit nets.

- [ ] **Step 1: Define the raw TOML schema types**

Replace `crates/designgraph/src/toml_parser.rs` with a directory module.

Create `crates/designgraph/src/toml_parser/mod.rs`:
```rust
pub mod schema;
pub mod resolve;

use std::path::Path;
use crate::model::DesignGraph;

pub fn load_design(path: &Path) -> Result<DesignGraph, LoadError> {
    let raw = schema::load_board_toml(path)?;
    resolve::resolve(raw, path.parent().unwrap_or(Path::new(".")))
}

#[derive(Debug, thiserror::Error)]
pub enum LoadError {
    #[error("IO error: {0}")]
    Io(#[from] std::io::Error),
    #[error("TOML parse error: {0}")]
    Toml(#[from] toml::de::Error),
    #[error("Subcircuit not found: {0}")]
    SubcircuitNotFound(String),
    #[error("Duplicate component ref: {0}")]
    DuplicateRef(String),
    #[error("Unknown port: {0} in subcircuit {1}")]
    UnknownPort(String, String),
}
```

Create `crates/designgraph/src/toml_parser/schema.rs`:
```rust
use serde::Deserialize;
use indexmap::IndexMap;
use std::path::Path;

/// Raw top-level TOML structure (before subcircuit resolution).
#[derive(Debug, Deserialize)]
pub struct BoardToml {
    pub board: BoardDef,
    #[serde(default)]
    pub imports: IndexMap<String, String>,
    #[serde(default, rename = "net")]
    pub nets: Vec<NetDef>,
}

#[derive(Debug, Deserialize)]
pub struct BoardDef {
    pub name: String,
    pub description: Option<String>,
    pub revision: Option<String>,
    pub width: f64,
    pub height: f64,
    pub layers: u8,
    #[serde(default)]
    pub stackup: Vec<String>,
}

#[derive(Debug, Deserialize)]
pub struct NetDef {
    pub name: String,
    pub pins: Vec<String>,
    pub port: Option<String>,
    pub class: Option<String>,
}

/// Raw subcircuit TOML structure.
#[derive(Debug, Deserialize)]
pub struct SubcircuitToml {
    pub subcircuit: SubcircuitDef,
    #[serde(default)]
    pub ports: IndexMap<String, String>,
    #[serde(default, rename = "component")]
    pub components: Vec<ComponentDef>,
    #[serde(default, rename = "net")]
    pub nets: Vec<NetDef>,
}

#[derive(Debug, Deserialize)]
pub struct SubcircuitDef {
    pub name: String,
    pub description: Option<String>,
}

#[derive(Debug, Deserialize)]
pub struct ComponentDef {
    #[serde(rename = "ref")]
    pub ref_: String,
    pub value: String,
    pub footprint: String,
    pub mpn: Option<String>,
    #[serde(default)]
    pub pins: IndexMap<String, String>,
}

pub fn load_board_toml(path: &Path) -> Result<BoardToml, super::LoadError> {
    let content = std::fs::read_to_string(path)?;
    Ok(toml::from_str(&content)?)
}

pub fn load_subcircuit_toml(path: &Path) -> Result<SubcircuitToml, super::LoadError> {
    let content = std::fs::read_to_string(path)?;
    Ok(toml::from_str(&content)?)
}
```

- [ ] **Step 2: Implement subcircuit resolution**

Create `crates/designgraph/src/toml_parser/resolve.rs`:
```rust
use std::collections::HashSet;
use std::path::Path;

use crate::model::{
    DesignGraph,
    board::Board,
    component::Component,
    net::{Net, ResolvedPinRef},
    constraint::Constraints,
    placement::Placement,
    routing::Routing,
};
use super::schema::{self, BoardToml, SubcircuitToml};
use super::LoadError;

pub fn resolve(board: BoardToml, base_dir: &Path) -> Result<DesignGraph, LoadError> {
    let mut components = Vec::new();
    let mut nets = Vec::new();
    let mut seen_refs = HashSet::new();

    // Load each imported subcircuit
    for (alias, rel_path) in &board.imports {
        let sub_path = base_dir.join(rel_path);
        let sub = schema::load_subcircuit_toml(&sub_path)
            .map_err(|_| LoadError::SubcircuitNotFound(rel_path.clone()))?;

        // Add components with subcircuit prefix for disambiguation
        for comp in &sub.components {
            let qualified_ref = format!("{}.{}", alias, comp.ref_);
            if !seen_refs.insert(qualified_ref.clone()) {
                return Err(LoadError::DuplicateRef(qualified_ref));
            }
            components.push(Component {
                ref_: comp.ref_.clone(),
                value: comp.value.clone(),
                footprint: comp.footprint.clone(),
                mpn: comp.mpn.clone(),
                subcircuit: Some(alias.clone()),
                pins: comp.pins.clone(),
            });
        }

        // Add internal nets (prefixed with subcircuit alias)
        for net in &sub.nets {
            let qualified_name = if net.port.is_some() {
                // Port-connected nets keep their port name for cross-wiring
                net.name.clone()
            } else {
                format!("/{}/{}", alias, net.name)
            };

            let qualified_pins: Vec<String> = net.pins.iter()
                .map(|p| format!("{}.{}", alias, p))
                .collect();

            nets.push(Net {
                name: qualified_name,
                pins: qualified_pins,
                port: net.port.clone(),
                class: net.class.clone(),
            });
        }
    }

    // Add cross-subcircuit nets from board-level
    for net in &board.nets {
        nets.push(Net {
            name: net.name.clone(),
            pins: net.pins.clone(),
            port: None,
            class: net.class.clone(),
        });
    }

    let design = DesignGraph {
        board: Board {
            name: board.board.name,
            description: board.board.description,
            revision: board.board.revision,
            width: board.board.width,
            height: board.board.height,
            layers: board.board.layers,
            stackup: board.board.stackup,
        },
        components,
        nets,
        constraints: Constraints::default(),
        placement: Placement::default(),
        routing: Routing::default(),
        violations: Vec::new(),
    };

    Ok(design)
}
```

- [ ] **Step 3: Update lib.rs to use the new module structure**

Update `crates/designgraph/src/lib.rs`:
```rust
pub mod model;
pub mod toml_parser;
pub mod export;
pub mod import;
pub mod validate;

pub use model::DesignGraph;
pub use toml_parser::load_design;
```

- [ ] **Step 4: Write a test with a minimal TOML fixture**

Add to `crates/designgraph/src/toml_parser/mod.rs`:
```rust
#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;
    use tempfile::TempDir;

    fn write_file(dir: &Path, name: &str, content: &str) {
        let path = dir.join(name);
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent).unwrap();
        }
        let mut f = std::fs::File::create(path).unwrap();
        f.write_all(content.as_bytes()).unwrap();
    }

    #[test]
    fn test_load_minimal_board() {
        let dir = TempDir::new().unwrap();
        let base = dir.path();

        write_file(base, "circuits/pwr.toml", r#"
[subcircuit]
name = "power"

[ports]
V3_3 = "output"
GND = "bidirectional"

[[component]]
ref = "U1"
value = "AMS1117-3.3"
footprint = "SOT-223"

[[component]]
ref = "C1"
value = "100n"
footprint = "C_0402"

[[net]]
name = "V3_3"
pins = ["U1.pin2", "C1.pin1"]
port = "V3_3"

[[net]]
name = "internal_gnd"
pins = ["U1.pin1", "C1.pin2"]
"#);

        write_file(base, "board.toml", r#"
[board]
name = "test"
width = 50.0
height = 40.0
layers = 2
stackup = ["F.Cu", "B.Cu"]

[imports]
pwr = "circuits/pwr.toml"

[[net]]
name = "GND"
pins = ["pwr.U1.pin1"]
"#);

        let design = load_design(&base.join("board.toml")).unwrap();
        assert_eq!(design.board.name, "test");
        assert_eq!(design.components.len(), 2);
        assert_eq!(design.components[0].ref_, "U1");
        assert_eq!(design.components[0].subcircuit, Some("pwr".into()));
        // Internal net is prefixed
        assert!(design.nets.iter().any(|n| n.name == "/pwr/internal_gnd"));
        // Port-connected net keeps its name
        assert!(design.nets.iter().any(|n| n.name == "V3_3"));
        // Cross-subcircuit net from board level
        assert!(design.nets.iter().any(|n| n.name == "GND"));
    }
}
```

- [ ] **Step 5: Run tests**

```bash
cargo test -p designgraph
```

Expected: 1 test passes.

- [ ] **Step 6: Commit**

```bash
git add crates/
git commit -m "feat: TOML parser with subcircuit import resolution"
```

---

### Task 3: Constraint Loading

**Files:**
- Modify: `crates/designgraph/src/toml_parser/resolve.rs`
- Modify: `crates/designgraph/src/toml_parser/schema.rs`

Load constraints from the existing `constraints.toml` format and merge into the DesignGraph.

- [ ] **Step 1: Add constraint TOML schema**

Add to `crates/designgraph/src/toml_parser/schema.rs`:
```rust
/// Raw constraints.toml structure (matches existing format).
#[derive(Debug, Deserialize)]
pub struct ConstraintsToml {
    #[serde(default)]
    pub board: Option<BoardMetadata>,
    #[serde(default, rename = "modules")]
    pub modules: Vec<ModuleConstraintDef>,
    #[serde(default, rename = "edges")]
    pub edges: Vec<EdgeConstraintDef>,
    #[serde(default, rename = "groups")]
    pub groups: Vec<GroupConstraintDef>,
    #[serde(default, rename = "near")]
    pub near: Vec<NearConstraintDef>,
}

#[derive(Debug, Deserialize)]
pub struct BoardMetadata {
    pub name: Option<String>,
    pub description: Option<String>,
    pub revision: Option<String>,
}

#[derive(Debug, Deserialize)]
pub struct ModuleConstraintDef {
    pub name: String,
    pub headers: Vec<String>,
    pub spacing: f64,
    pub edge: String,
}

#[derive(Debug, Deserialize)]
pub struct EdgeConstraintDef {
    #[serde(rename = "ref")]
    pub ref_: String,
    pub side: String,
    pub align: Option<String>,
    pub label: Option<String>,
    pub pcb_edge_offset: Option<f64>,
    pub rotation: Option<f64>,
}

#[derive(Debug, Deserialize)]
pub struct GroupConstraintDef {
    pub name: String,
    pub refs: Vec<String>,
    pub zone: Option<String>,
    pub stack: Option<String>,
    pub spacing: Option<f64>,
}

#[derive(Debug, Deserialize)]
pub struct NearConstraintDef {
    #[serde(rename = "ref")]
    pub ref_: String,
    pub target: String,
    pub max_distance: f64,
}

pub fn load_constraints_toml(path: &Path) -> Result<ConstraintsToml, super::LoadError> {
    let content = std::fs::read_to_string(path)?;
    Ok(toml::from_str(&content)?)
}
```

- [ ] **Step 2: Add constraint loading to public API**

Add to `crates/designgraph/src/toml_parser/mod.rs`:
```rust
pub fn load_constraints(design: &mut DesignGraph, path: &Path) -> Result<(), LoadError> {
    let raw = schema::load_constraints_toml(path)?;
    design.constraints = resolve::resolve_constraints(raw);
    Ok(())
}
```

Add to `crates/designgraph/src/toml_parser/resolve.rs`:
```rust
use crate::model::constraint::*;
use super::schema::ConstraintsToml;

pub fn resolve_constraints(raw: ConstraintsToml) -> Constraints {
    Constraints {
        edges: raw.edges.into_iter().map(|e| EdgeConstraint {
            ref_: e.ref_,
            side: e.side,
            align: e.align,
            label: e.label,
        }).collect(),
        modules: raw.modules.into_iter().map(|m| ModuleConstraint {
            name: m.name,
            headers: m.headers,
            spacing: m.spacing,
            edge: m.edge,
        }).collect(),
        groups: raw.groups.into_iter().map(|g| GroupConstraint {
            name: g.name,
            refs: g.refs,
            zone: g.zone,
            stack: g.stack,
            spacing: g.spacing,
        }).collect(),
        near: raw.near.into_iter().map(|n| NearConstraint {
            ref_: n.ref_,
            target: n.target,
            max_distance: n.max_distance,
        }).collect(),
    }
}
```

- [ ] **Step 3: Test loading the actual constraints.toml**

Add test:
```rust
#[test]
fn test_load_real_constraints() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../hardware/constraints.toml");
    if !path.exists() {
        eprintln!("Skipping: constraints.toml not found at {:?}", path);
        return;
    }
    let raw = schema::load_constraints_toml(&path).unwrap();
    assert!(raw.modules.len() >= 2, "Expected at least 2 modules");
    assert!(raw.edges.len() >= 6, "Expected at least 6 edge constraints");
    assert!(raw.groups.len() >= 5, "Expected at least 5 groups");
    assert!(raw.near.len() >= 5, "Expected at least 5 near constraints");
}
```

- [ ] **Step 4: Run tests**

```bash
cargo test -p designgraph
```

- [ ] **Step 5: Commit**

```bash
git add crates/
git commit -m "feat: constraint loading from constraints.toml"
```

---

### Task 4: Validation

**Files:**
- Modify: `crates/designgraph/src/validate.rs`

- [ ] **Step 1: Implement validation**

Replace `crates/designgraph/src/validate.rs`:
```rust
use std::collections::HashSet;
use crate::model::DesignGraph;

#[derive(Debug, thiserror::Error)]
pub enum ValidationError {
    #[error("Duplicate component ref: {0}")]
    DuplicateRef(String),
    #[error("Net '{net}' references unknown component: {component}")]
    UnknownComponent { net: String, component: String },
    #[error("Constraint references unknown component: {ref_} in {constraint}")]
    UnknownConstraintRef { ref_: String, constraint: String },
    #[error("Board dimensions invalid: {0}")]
    InvalidDimensions(String),
}

impl DesignGraph {
    pub fn validate(&self) -> Result<(), Vec<ValidationError>> {
        let mut errors = Vec::new();
        let mut refs = HashSet::new();

        // Check for duplicate refs
        for comp in &self.components {
            if !refs.insert(&comp.ref_) {
                errors.push(ValidationError::DuplicateRef(comp.ref_.clone()));
            }
        }

        // Check net pin references
        for net in &self.nets {
            for pin_str in &net.pins {
                let comp_ref = pin_str.split('.').next().unwrap_or("");
                if !refs.contains(&comp_ref.to_string()) {
                    errors.push(ValidationError::UnknownComponent {
                        net: net.name.clone(),
                        component: comp_ref.to_string(),
                    });
                }
            }
        }

        // Check constraint refs
        for edge in &self.constraints.edges {
            if !refs.contains(&edge.ref_) {
                errors.push(ValidationError::UnknownConstraintRef {
                    ref_: edge.ref_.clone(),
                    constraint: "edge".into(),
                });
            }
        }
        for near in &self.constraints.near {
            if !refs.contains(&near.ref_) {
                errors.push(ValidationError::UnknownConstraintRef {
                    ref_: near.ref_.clone(),
                    constraint: "near".into(),
                });
            }
            if !refs.contains(&near.target) {
                errors.push(ValidationError::UnknownConstraintRef {
                    ref_: near.target.clone(),
                    constraint: "near.target".into(),
                });
            }
        }
        for group in &self.constraints.groups {
            for r in &group.refs {
                if !refs.contains(r) {
                    errors.push(ValidationError::UnknownConstraintRef {
                        ref_: r.clone(),
                        constraint: format!("group:{}", group.name),
                    });
                }
            }
        }

        // Board dimensions
        if self.board.width <= 0.0 || self.board.height <= 0.0 {
            errors.push(ValidationError::InvalidDimensions(
                format!("{}x{}", self.board.width, self.board.height),
            ));
        }

        if errors.is_empty() { Ok(()) } else { Err(errors) }
    }
}
```

- [ ] **Step 2: Test validation catches errors**

Add test in `crates/designgraph/src/validate.rs`:
```rust
#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{board::Board, component::Component, net::Net,
                       constraint::*, placement::Placement, routing::Routing};

    fn minimal_graph() -> DesignGraph {
        DesignGraph {
            board: Board {
                name: "test".into(), description: None, revision: None,
                width: 50.0, height: 40.0, layers: 2, stackup: vec![],
            },
            components: vec![
                Component { ref_: "R1".into(), value: "10k".into(),
                    footprint: "0402".into(), mpn: None,
                    subcircuit: None, pins: Default::default() },
            ],
            nets: vec![
                Net { name: "VCC".into(), pins: vec!["R1.pin1".into()],
                    port: None, class: None },
            ],
            constraints: Constraints::default(),
            placement: Placement::default(),
            routing: Routing::default(),
            violations: vec![],
        }
    }

    #[test]
    fn test_valid_graph_passes() {
        let g = minimal_graph();
        assert!(g.validate().is_ok());
    }

    #[test]
    fn test_unknown_component_in_net() {
        let mut g = minimal_graph();
        g.nets.push(Net {
            name: "BAD".into(),
            pins: vec!["NONEXISTENT.pin1".into()],
            port: None, class: None,
        });
        let errs = g.validate().unwrap_err();
        assert!(errs.iter().any(|e| matches!(e, ValidationError::UnknownComponent { .. })));
    }

    #[test]
    fn test_duplicate_ref() {
        let mut g = minimal_graph();
        g.components.push(Component {
            ref_: "R1".into(), value: "1k".into(), footprint: "0402".into(),
            mpn: None, subcircuit: None, pins: Default::default(),
        });
        let errs = g.validate().unwrap_err();
        assert!(errs.iter().any(|e| matches!(e, ValidationError::DuplicateRef(_))));
    }
}
```

- [ ] **Step 3: Run tests**

```bash
cargo test -p designgraph
```

- [ ] **Step 4: Commit**

```bash
git add crates/
git commit -m "feat: DesignGraph validation (refs, nets, constraints)"
```

---

### Task 5: KiCad PCB Export

**Files:**
- Modify: `crates/designgraph/src/export/kicad_pcb.rs`

Export the DesignGraph to KiCad 10 `.kicad_pcb` S-expression format. This must produce a file that opens in KiCad and contains all footprints at their placed positions.

- [ ] **Step 1: Implement PCB S-expression writer**

Replace `crates/designgraph/src/export/kicad_pcb.rs`:
```rust
use crate::model::DesignGraph;
use std::fmt::Write;

impl DesignGraph {
    /// Export to KiCad PCB S-expression format.
    /// Produces a valid .kicad_pcb file with board outline,
    /// footprints at placed positions, and traces if routed.
    pub fn to_kicad_pcb(&self) -> String {
        let mut s = String::with_capacity(64 * 1024);

        // Header
        writeln!(s, "(kicad_pcb").unwrap();
        writeln!(s, "  (version 20240108)").unwrap();
        writeln!(s, "  (generator \"designgraph\")").unwrap();
        writeln!(s, "  (generator_version \"0.1.0\")").unwrap();
        writeln!(s, "  (general (thickness 1.6))").unwrap();

        // Page setup
        writeln!(s, "  (paper \"A4\")").unwrap();

        // Layers
        self.write_layers(&mut s);

        // Setup (design rules)
        self.write_setup(&mut s);

        // Nets
        writeln!(s, "  (net 0 \"\")").unwrap();
        for (i, net) in self.nets.iter().enumerate() {
            writeln!(s, "  (net {} \"{}\")", i + 1, net.name).unwrap();
        }

        // Board outline
        self.write_board_outline(&mut s);

        // Footprints
        for comp in &self.components {
            self.write_footprint(&mut s, comp);
        }

        // Traces
        for trace in &self.routing.traces {
            self.write_trace(&mut s, trace);
        }

        // Vias
        for via in &self.routing.vias {
            self.write_via(&mut s, via);
        }

        writeln!(s, ")").unwrap();
        s
    }

    fn write_layers(&self, s: &mut String) {
        writeln!(s, "  (layers").unwrap();
        writeln!(s, "    (0 \"F.Cu\" signal)").unwrap();
        if self.board.layers >= 4 {
            writeln!(s, "    (1 \"In1.Cu\" signal)").unwrap();
            writeln!(s, "    (2 \"In2.Cu\" signal)").unwrap();
        }
        writeln!(s, "    ({} \"B.Cu\" signal)", self.board.layers - 1).unwrap();
        // Standard non-copper layers
        for (id, name) in [
            (32, "B.Adhes"), (33, "F.Adhes"), (34, "B.Paste"), (35, "F.Paste"),
            (36, "B.SilkS"), (37, "F.SilkS"), (38, "B.Mask"), (39, "F.Mask"),
            (44, "Edge.Cuts"), (45, "Margin"), (46, "B.CrtYd"), (47, "F.CrtYd"),
            (48, "B.Fab"), (49, "F.Fab"),
        ] {
            writeln!(s, "    ({id} \"{name}\" user)").unwrap();
        }
        writeln!(s, "  )").unwrap();
    }

    fn write_setup(&self, s: &mut String) {
        writeln!(s, "  (setup").unwrap();
        writeln!(s, "    (pad_to_mask_clearance 0.05)").unwrap();
        writeln!(s, "    (pcbplotparams (disableapertmacros no) (usegerberextensions no))").unwrap();
        writeln!(s, "  )").unwrap();
    }

    fn write_board_outline(&self, s: &mut String) {
        // Board origin: centered on A4 page
        let page_w = 297.0;
        let page_h = 210.0;
        let ox = (page_w - self.board.width) / 2.0;
        let oy = (page_h - self.board.height) / 2.0 - 10.0;

        let x1 = ox;
        let y1 = oy;
        let x2 = ox + self.board.width;
        let y2 = oy + self.board.height;

        for (ax, ay, bx, by) in [
            (x1, y1, x2, y1), (x2, y1, x2, y2),
            (x2, y2, x1, y2), (x1, y2, x1, y1),
        ] {
            writeln!(s, "  (gr_line (start {ax} {ay}) (end {bx} {by}) (layer \"Edge.Cuts\") (width 0.1))").unwrap();
        }
    }

    fn write_footprint(&self, s: &mut String, comp: &crate::model::component::Component) {
        let pos = self.placement.positions.get(&comp.ref_);
        let (x, y, rot) = match pos {
            Some(p) => (p.x, p.y, p.rotation),
            None => (0.0, 0.0, 0.0), // unplaced: origin
        };

        // Minimal footprint — just reference + pads placeholder
        // A real implementation would look up the KiCad footprint library
        writeln!(s, "  (footprint \"{}\"", comp.footprint).unwrap();
        writeln!(s, "    (at {x} {y} {rot})").unwrap();
        writeln!(s, "    (layer \"F.Cu\")").unwrap();
        writeln!(s, "    (fp_text reference \"{}\" (at 0 -2) (layer \"F.SilkS\") (effects (font (size 1 1) (thickness 0.15))))", comp.ref_).unwrap();
        writeln!(s, "    (fp_text value \"{}\" (at 0 2) (layer \"F.Fab\") (effects (font (size 1 1) (thickness 0.15))))", comp.value).unwrap();
        writeln!(s, "  )").unwrap();
    }

    fn write_trace(&self, s: &mut String, trace: &crate::model::routing::Trace) {
        if trace.points.len() < 2 { return; }
        for pair in trace.points.windows(2) {
            let (x1, y1) = pair[0];
            let (x2, y2) = pair[1];
            writeln!(s, "  (segment (start {x1} {y1}) (end {x2} {y2}) (width {}) (layer \"{}\") (net 0))",
                trace.width, trace.layer).unwrap();
        }
    }

    fn write_via(&self, s: &mut String, via: &crate::model::routing::Via) {
        writeln!(s, "  (via (at {} {}) (size {}) (drill {}) (layers \"F.Cu\" \"B.Cu\") (net 0))",
            via.x, via.y, via.size, via.drill).unwrap();
    }
}
```

- [ ] **Step 2: Test PCB export produces parseable output**

Add test:
```rust
#[cfg(test)]
mod tests {
    use crate::model::*;
    use crate::model::board::Board;
    use crate::model::component::Component;
    use crate::model::net::Net;
    use crate::model::constraint::Constraints;
    use crate::model::placement::{Placement, Position};
    use crate::model::routing::Routing;

    #[test]
    fn test_kicad_pcb_export() {
        let mut g = DesignGraph {
            board: Board {
                name: "test".into(), description: None, revision: None,
                width: 50.0, height: 40.0, layers: 4,
                stackup: vec!["F.Cu".into(), "In1.Cu".into(), "In2.Cu".into(), "B.Cu".into()],
            },
            components: vec![
                Component { ref_: "R1".into(), value: "10k".into(),
                    footprint: "Resistor_SMD:R_0402_1005Metric".into(),
                    mpn: None, subcircuit: None, pins: Default::default() },
            ],
            nets: vec![
                Net { name: "VCC".into(), pins: vec!["R1.pin1".into()],
                    port: None, class: None },
            ],
            constraints: Constraints::default(),
            placement: Placement::default(),
            routing: Routing::default(),
            violations: vec![],
        };

        g.placement.positions.insert("R1".into(), Position { x: 100.0, y: 80.0, rotation: 0.0 });

        let pcb = g.to_kicad_pcb();
        assert!(pcb.contains("kicad_pcb"));
        assert!(pcb.contains("R_0402_1005Metric"));
        assert!(pcb.contains("(at 100 80 0)"));
        assert!(pcb.contains("Edge.Cuts"));
        assert!(pcb.contains("(net 1 \"VCC\")"));
    }
}
```

- [ ] **Step 3: Run tests**

```bash
cargo test -p designgraph
```

- [ ] **Step 4: Commit**

```bash
git add crates/
git commit -m "feat: KiCad PCB export from DesignGraph"
```

---

### Task 6: KiCad PCB Import (Read Back Routing)

**Files:**
- Modify: `crates/designgraph/src/import/kicad_pcb.rs`

Read a routed `.kicad_pcb` file and update the DesignGraph's placement and routing data. This is needed for the convergence loop — the router produces a KiCad file, and we need to read back positions and traces.

- [ ] **Step 1: Implement a simple S-expression position extractor**

Replace `crates/designgraph/src/import/kicad_pcb.rs`:
```rust
use std::path::Path;
use crate::model::DesignGraph;
use crate::model::placement::Position;

impl DesignGraph {
    /// Read a .kicad_pcb file and update component positions in the graph.
    /// Parses footprint `(at X Y R)` and `(fp_text reference "REF" ...)` to
    /// map positions back to components.
    pub fn load_kicad_pcb_positions(&mut self, path: &Path) -> Result<usize, std::io::Error> {
        let content = std::fs::read_to_string(path)?;
        let mut count = 0;

        // Simple line-based parser: find footprint blocks and extract ref + position
        let mut current_ref: Option<String> = None;
        let mut current_pos: Option<Position> = None;

        for line in content.lines() {
            let trimmed = line.trim();

            // Detect footprint start with position
            if trimmed.starts_with("(footprint ") {
                current_ref = None;
                current_pos = None;
            }

            // Extract position from (at X Y R) or (at X Y)
            if trimmed.starts_with("(at ") && current_pos.is_none() {
                if let Some(pos) = parse_at(trimmed) {
                    current_pos = Some(pos);
                }
            }

            // Extract reference from fp_text
            if trimmed.contains("fp_text reference") {
                if let Some(ref_) = extract_reference(trimmed) {
                    current_ref = Some(ref_);
                }
            }

            // When we have both, update the graph
            if let (Some(ref ref_), Some(pos)) = (&current_ref, &current_pos) {
                if self.components.iter().any(|c| c.ref_ == *ref_) {
                    self.placement.positions.insert(ref_.clone(), *pos);
                    count += 1;
                    current_ref = None;
                    current_pos = None;
                }
            }
        }

        Ok(count)
    }
}

fn parse_at(line: &str) -> Option<Position> {
    // Parse "(at 100.5 80.2 90)" or "(at 100.5 80.2)"
    let inner = line.trim_start_matches("(at ").trim_end_matches(')');
    let parts: Vec<&str> = inner.split_whitespace().collect();
    if parts.len() >= 2 {
        let x = parts[0].parse::<f64>().ok()?;
        let y = parts[1].parse::<f64>().ok()?;
        let r = parts.get(2).and_then(|s| s.parse::<f64>().ok()).unwrap_or(0.0);
        Some(Position { x, y, rotation: r })
    } else {
        None
    }
}

fn extract_reference(line: &str) -> Option<String> {
    // Extract "R1" from: (fp_text reference "R1" ...)
    let after = line.split("reference").nth(1)?;
    let start = after.find('"')? + 1;
    let end = start + after[start..].find('"')?;
    Some(after[start..end].to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_parse_at() {
        let pos = parse_at("(at 100.5 80.2 90)").unwrap();
        assert!((pos.x - 100.5).abs() < 0.01);
        assert!((pos.y - 80.2).abs() < 0.01);
        assert!((pos.rotation - 90.0).abs() < 0.01);
    }

    #[test]
    fn test_parse_at_no_rotation() {
        let pos = parse_at("(at 50 60)").unwrap();
        assert!((pos.rotation).abs() < 0.01);
    }

    #[test]
    fn test_extract_reference() {
        let ref_ = extract_reference(
            r#"    (fp_text reference "U5" (at 0 -2) (layer "F.SilkS"))"#
        ).unwrap();
        assert_eq!(ref_, "U5");
    }
}
```

- [ ] **Step 2: Run tests**

```bash
cargo test -p designgraph
```

- [ ] **Step 3: Commit**

```bash
git add crates/
git commit -m "feat: KiCad PCB import — read back component positions"
```

---

### Task 7: PyO3 Python Bindings

**Files:**
- Modify: `crates/designgraph/Cargo.toml`
- Create: `crates/designgraph/src/python.rs`

- [ ] **Step 1: Add PyO3 dependency**

Add to `crates/designgraph/Cargo.toml`:
```toml
[dependencies]
pyo3 = { version = "0.23", features = ["extension-module"] }

[lib]
crate-type = ["cdylib", "rlib"]
```

- [ ] **Step 2: Implement Python module**

Replace `crates/designgraph/src/python.rs`:
```rust
use pyo3::prelude::*;
use std::path::Path;
use crate::model::DesignGraph;

#[pyclass(name = "DesignGraph")]
struct PyDesignGraph {
    inner: DesignGraph,
}

#[pymethods]
impl PyDesignGraph {
    #[staticmethod]
    fn from_toml(path: &str) -> PyResult<Self> {
        let design = crate::toml_parser::load_design(Path::new(path))
            .map_err(|e| pyo3::exceptions::PyValueError::new_err(e.to_string()))?;
        Ok(Self { inner: design })
    }

    fn load_constraints(&mut self, path: &str) -> PyResult<()> {
        crate::toml_parser::load_constraints(&mut self.inner, Path::new(path))
            .map_err(|e| pyo3::exceptions::PyValueError::new_err(e.to_string()))
    }

    fn validate(&self) -> PyResult<()> {
        self.inner.validate()
            .map_err(|errs| {
                let msg = errs.iter().map(|e| e.to_string()).collect::<Vec<_>>().join("\n");
                pyo3::exceptions::PyValueError::new_err(msg)
            })
    }

    fn component_count(&self) -> usize {
        self.inner.components.len()
    }

    fn net_count(&self) -> usize {
        self.inner.nets.len()
    }

    fn component_refs(&self) -> Vec<String> {
        self.inner.components.iter().map(|c| c.ref_.clone()).collect()
    }

    fn net_names(&self) -> Vec<String> {
        self.inner.nets.iter().map(|n| n.name.clone()).collect()
    }

    fn set_position(&mut self, ref_: &str, x: f64, y: f64, rotation: f64) {
        use crate::model::placement::Position;
        self.inner.placement.positions.insert(
            ref_.to_string(),
            Position { x, y, rotation },
        );
    }

    fn get_position(&self, ref_: &str) -> Option<(f64, f64, f64)> {
        self.inner.placement.positions.get(ref_)
            .map(|p| (p.x, p.y, p.rotation))
    }

    fn to_kicad_pcb(&self, path: &str) -> PyResult<()> {
        let pcb = self.inner.to_kicad_pcb();
        std::fs::write(path, pcb)
            .map_err(|e| pyo3::exceptions::PyIOError::new_err(e.to_string()))
    }

    fn load_kicad_pcb_positions(&mut self, path: &str) -> PyResult<usize> {
        self.inner.load_kicad_pcb_positions(Path::new(path))
            .map_err(|e| pyo3::exceptions::PyIOError::new_err(e.to_string()))
    }

    fn board_name(&self) -> String {
        self.inner.board.name.clone()
    }

    fn board_dimensions(&self) -> (f64, f64) {
        (self.inner.board.width, self.inner.board.height)
    }
}

#[pymodule]
fn designgraph(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<PyDesignGraph>()?;
    Ok(())
}
```

- [ ] **Step 3: Update lib.rs to include python module**

Add to `crates/designgraph/src/lib.rs`:
```rust
#[cfg(feature = "python")]
mod python;
```

Update `Cargo.toml` to make pyo3 optional:
```toml
[dependencies]
pyo3 = { version = "0.23", features = ["extension-module"], optional = true }

[features]
default = []
python = ["pyo3"]

[lib]
crate-type = ["cdylib", "rlib"]
```

- [ ] **Step 4: Test building the Python module**

```bash
cd crates/designgraph && pip install maturin && maturin develop --features python
python -c "from designgraph import DesignGraph; print('OK')"
```

Expected: prints "OK".

- [ ] **Step 5: Commit**

```bash
git add crates/
git commit -m "feat: PyO3 Python bindings for DesignGraph"
```

---

### Task 8: First TOML Subcircuit — Power Supply

**Files:**
- Create: `hardware/design/kehvm.toml`
- Create: `hardware/design/circuits/power-supply.toml`

Convert the power supply from `gen_schematics.py` into the TOML format. This is the template for all other subcircuits.

- [ ] **Step 1: Create directory structure**

```bash
mkdir -p hardware/design/circuits
```

- [ ] **Step 2: Create the power supply subcircuit TOML**

Create `hardware/design/circuits/power-supply.toml`:
```toml
[subcircuit]
name = "power_supply"
description = "USB-C PD input, 4 LDO regulators (3.3V/2.5V/1.8V/1.2V)"

[ports]
VBUS = "input"
V3_3 = "output"
V2_5 = "output"
V1_8 = "output"
V1_2 = "output"
GND = "bidirectional"
USB_CC1 = "output"
USB_CC2 = "output"
LED_ANODE = "internal"

# CC pull-down resistors
[[component]]
ref = "R1"
value = "5.1k"
footprint = "Resistor_SMD:R_0402_1005Metric"
mpn = "RC0402FR-075K1L"

[[component]]
ref = "R2"
value = "5.1k"
footprint = "Resistor_SMD:R_0402_1005Metric"
mpn = "RC0402FR-075K1L"

# Power LED + resistor
[[component]]
ref = "D1"
value = "PWR"
footprint = "LED_SMD:LED_0805_2012Metric"
mpn = "APHHS1005LZGKQBDZGKC"

[[component]]
ref = "R3"
value = "1k"
footprint = "Resistor_SMD:R_0402_1005Metric"
mpn = "RC0402FR-071KL"

# Bulk input cap
[[component]]
ref = "C1"
value = "47u"
footprint = "Capacitor_SMD:C_1206_3216Metric"
mpn = "GRM31CR61C476ME15L"

# LDO: 3.3V (from 5V)
[[component]]
ref = "U1"
value = "AMS1117-3.3"
footprint = "Package_TO_SOT_SMD:SOT-223-3_TabPin2"
mpn = "AMS1117-3.3"
pins = { pin1 = "GND", pin2 = "VOUT", pin3 = "VIN" }

[[component]]
ref = "C2"
value = "10u"
footprint = "Capacitor_SMD:C_0805_2012Metric"
mpn = "CL21A106KAYNNNE"

[[component]]
ref = "C3"
value = "10u"
footprint = "Capacitor_SMD:C_0805_2012Metric"
mpn = "CL21A106KAYNNNE"

[[component]]
ref = "C4"
value = "100n"
footprint = "Capacitor_SMD:C_0402_1005Metric"
mpn = "CL05B104KO5NNNC"

# LDO: 1.8V (from 3.3V)
[[component]]
ref = "U2"
value = "AMS1117-1.8"
footprint = "Package_TO_SOT_SMD:SOT-223-3_TabPin2"
mpn = "AMS1117-1.8"
pins = { pin1 = "GND", pin2 = "VOUT", pin3 = "VIN" }

[[component]]
ref = "C5"
value = "10u"
footprint = "Capacitor_SMD:C_0805_2012Metric"

[[component]]
ref = "C6"
value = "10u"
footprint = "Capacitor_SMD:C_0805_2012Metric"

[[component]]
ref = "C7"
value = "100n"
footprint = "Capacitor_SMD:C_0402_1005Metric"

# LDO: 1.2V (from 3.3V)
[[component]]
ref = "U3"
value = "AMS1117-1.2"
footprint = "Package_TO_SOT_SMD:SOT-223-3_TabPin2"
mpn = "AMS1117-1.2"
pins = { pin1 = "GND", pin2 = "VOUT", pin3 = "VIN" }

[[component]]
ref = "C8"
value = "10u"
footprint = "Capacitor_SMD:C_0805_2012Metric"

[[component]]
ref = "C9"
value = "10u"
footprint = "Capacitor_SMD:C_0805_2012Metric"

[[component]]
ref = "C10"
value = "100n"
footprint = "Capacitor_SMD:C_0402_1005Metric"

# LDO: 2.5V (from 3.3V)
[[component]]
ref = "U4"
value = "AMS1117-2.5"
footprint = "Package_TO_SOT_SMD:SOT-223-3_TabPin2"
mpn = "AMS1117-2.5"
pins = { pin1 = "GND", pin2 = "VOUT", pin3 = "VIN" }

[[component]]
ref = "C11"
value = "10u"
footprint = "Capacitor_SMD:C_0805_2012Metric"

[[component]]
ref = "C12"
value = "10u"
footprint = "Capacitor_SMD:C_0805_2012Metric"

[[component]]
ref = "C13"
value = "100n"
footprint = "Capacitor_SMD:C_0402_1005Metric"

# --- Internal nets ---

[[net]]
name = "LED_ANODE"
pins = ["R3.pin2", "D1.pin2"]

[[net]]
name = "USB_CC1"
pins = ["R1.pin1"]
port = "USB_CC1"

[[net]]
name = "USB_CC2"
pins = ["R2.pin1"]
port = "USB_CC2"

# CC resistors to GND
[[net]]
name = "CC_GND"
pins = ["R1.pin2", "R2.pin2"]

# Power LED: VBUS → R3 → D1 → GND
[[net]]
name = "VBUS"
pins = ["C1.pin1", "R3.pin1", "U1.pin3"]
port = "VBUS"

# 3.3V rail
[[net]]
name = "+3V3"
pins = ["U1.pin2", "C3.pin1", "C4.pin1", "U2.pin3", "C5.pin1", "U3.pin3", "C8.pin1", "U4.pin3", "C11.pin1"]
port = "V3_3"

# 1.8V rail
[[net]]
name = "+1V8"
pins = ["U2.pin2", "C6.pin1", "C7.pin1"]
port = "V1_8"

# 1.2V rail
[[net]]
name = "+1V2"
pins = ["U3.pin2", "C9.pin1", "C10.pin1"]
port = "V1_2"

# 2.5V rail
[[net]]
name = "+2V5"
pins = ["U4.pin2", "C12.pin1", "C13.pin1"]
port = "V2_5"

# GND connections
[[net]]
name = "GND"
pins = ["C1.pin2", "D1.pin1", "U1.pin1", "C2.pin2", "C3.pin2", "C4.pin2", "U2.pin1", "C5.pin2", "C6.pin2", "C7.pin2", "U3.pin1", "C8.pin2", "C9.pin2", "C10.pin2", "U4.pin1", "C11.pin2", "C12.pin2", "C13.pin2"]
port = "GND"
```

- [ ] **Step 3: Create minimal top-level board TOML**

Create `hardware/design/kehvm.toml`:
```toml
[board]
name = "kehVM"
description = "KVM-Over-IP Carrier Board"
revision = "0.2.0"
width = 120.0
height = 92.0
layers = 4
stackup = ["F.Cu", "In1.Cu:GND", "In2.Cu:+3V3", "B.Cu"]

[imports]
pwr = "circuits/power-supply.toml"

# Cross-subcircuit nets (just power for now — more added with other subcircuits)
[[net]]
name = "GND"
pins = ["pwr.R1.pin2", "pwr.R2.pin2"]
```

- [ ] **Step 4: Test loading the real TOML**

```bash
cargo test -p designgraph -- test_load_real_constraints
# And add a new integration test:
```

Add to `crates/designgraph/src/toml_parser/mod.rs` tests:
```rust
#[test]
fn test_load_power_supply_toml() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../hardware/design/kehvm.toml");
    if !path.exists() {
        eprintln!("Skipping: kehvm.toml not found");
        return;
    }
    let design = load_design(&path).unwrap();
    assert_eq!(design.board.name, "kehVM");
    assert!(design.components.len() >= 17, "Expected >=17 power supply components, got {}", design.components.len());
    assert!(design.nets.len() >= 10, "Expected >=10 nets, got {}", design.nets.len());
}
```

- [ ] **Step 5: Run tests**

```bash
cargo test -p designgraph
```

- [ ] **Step 6: Commit**

```bash
git add hardware/design/ crates/
git commit -m "feat: power supply TOML subcircuit + integration test"
```

---

### Task 9: Remaining TOML Subcircuits

**Files:**
- Create: `hardware/design/circuits/hdmi-capture.toml`
- Create: `hardware/design/circuits/usb-hub.toml`
- Create: `hardware/design/circuits/milkv-duos.toml`
- Create: `hardware/design/circuits/esp32-s3.toml`
- Create: `hardware/design/circuits/atx-control.toml`
- Create: `hardware/design/circuits/connectors.toml`
- Modify: `hardware/design/kehvm.toml`

Convert the remaining 6 subcircuits from `gen_schematics.py` into TOML. Each follows the same pattern as the power supply. This task is large but mechanical — each subcircuit is independent.

- [ ] **Step 1: Create all 6 subcircuit TOML files**

Extract components and nets from `gen_schematics.py` for each subcircuit. Follow the same pattern as `power-supply.toml`: `[subcircuit]` header, `[ports]`, `[[component]]` entries, `[[net]]` entries with `port` for exposed nets.

Key data for each:
- **hdmi-capture.toml**: U5 (TC358743XBG BGA-64), X1 (27MHz crystal), FB1+FB2 (ferrite beads), R4+R5 (I2C pull-ups), R6 (reset), R7 (REXT), C16-C37 (~20 caps)
- **usb-hub.toml**: U6 (USB2514B QFN-36), X2 (24MHz crystal), R8+R9 (reset, bias), C23-C40 (~10 caps)
- **milkv-duos.toml**: J1+J2 (2x13 pin headers, 26 pins each)
- **esp32-s3.toml**: J3+J4 (2x20 pin headers, 40 pins each)
- **atx-control.toml**: U7-U10 (4x PC817 optocouplers), R10-R13 (4 resistors)
- **connectors.toml**: J5 (ATX), J6 (HDMI), J7 (USB-A target), J8 (USB-C power), J9 (RJ45), J10 (CSI FPC)

- [ ] **Step 2: Update kehvm.toml with all imports and cross-subcircuit nets**

Add all 7 import entries and all ~77 cross-subcircuit nets connecting ports between subcircuits.

- [ ] **Step 3: Test loading the complete board**

```rust
#[test]
fn test_load_full_board() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../hardware/design/kehvm.toml");
    if !path.exists() { return; }
    let design = load_design(&path).unwrap();
    assert_eq!(design.board.name, "kehVM");
    assert!(design.components.len() >= 70, "Expected >=70 components, got {}", design.components.len());
    assert!(design.nets.len() >= 50, "Expected >=50 nets, got {}", design.nets.len());
    // Validate the graph
    assert!(design.validate().is_ok(), "Validation failed: {:?}", design.validate().err());
}
```

- [ ] **Step 4: Run tests**

```bash
cargo test -p designgraph
```

- [ ] **Step 5: Commit**

```bash
git add hardware/design/ crates/
git commit -m "feat: all 7 subcircuit TOML files + full board integration test"
```

---

### Task 10: End-to-End Integration Test

**Files:**
- Create: `crates/designgraph/tests/integration.rs`
- Modify: `mise.toml` (add designgraph tasks)

- [ ] **Step 1: Write integration test**

Create `crates/designgraph/tests/integration.rs`:
```rust
use std::path::Path;

#[test]
fn test_full_pipeline() {
    let toml_path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../hardware/design/kehvm.toml");
    let constraints_path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../hardware/constraints.toml");

    if !toml_path.exists() || !constraints_path.exists() {
        eprintln!("Skipping integration test: design files not found");
        return;
    }

    // Load design
    let mut design = designgraph::load_design(&toml_path).unwrap();

    // Load constraints
    designgraph::toml_parser::load_constraints(&mut design, &constraints_path).unwrap();

    // Validate
    design.validate().expect("Validation failed");

    // Check we have the right number of components
    assert!(design.components.len() >= 70);
    assert!(design.nets.len() >= 50);

    // Check constraints loaded
    assert!(design.constraints.edges.len() >= 6);
    assert!(design.constraints.modules.len() >= 2);

    // Set some positions
    for comp in &design.components {
        design.placement.positions.insert(
            comp.ref_.clone(),
            designgraph::model::placement::Position { x: 100.0, y: 80.0, rotation: 0.0 },
        );
    }

    // Export to KiCad PCB
    let pcb = design.to_kicad_pcb();
    assert!(pcb.len() > 1000, "PCB output too short: {} bytes", pcb.len());
    assert!(pcb.contains("kicad_pcb"));

    // Write to temp file and read back positions
    let tmp = tempfile::NamedTempFile::new().unwrap();
    std::fs::write(tmp.path(), &pcb).unwrap();

    let mut design2 = designgraph::load_design(&toml_path).unwrap();
    let count = design2.load_kicad_pcb_positions(tmp.path()).unwrap();
    assert!(count >= 70, "Expected to read back >=70 positions, got {count}");
}
```

- [ ] **Step 2: Add mise tasks**

Add to `mise.toml`:
```toml
[tasks."designgraph:build"]
description = "Build the designgraph Rust crate"
run = "cargo build -p designgraph"

[tasks."designgraph:test"]
description = "Run designgraph tests"
run = "cargo test -p designgraph"

[tasks."designgraph:python"]
description = "Build Python bindings for designgraph"
run = "cd crates/designgraph && maturin develop --features python"
```

- [ ] **Step 3: Run integration test**

```bash
cargo test -p designgraph --test integration
```

- [ ] **Step 4: Commit**

```bash
git add crates/ mise.toml
git commit -m "feat: end-to-end integration test + mise tasks for designgraph"
```
