use indexmap::IndexMap;
use serde::Deserialize;

/// Raw TOML structure for a single via padstack entry in `[[stackup_vias]]`.
#[derive(Debug, Clone, Deserialize)]
pub struct ViaPadstackDef {
    pub from: String,
    pub to: String,
    pub pad_diameter: f64,
    pub drill: f64,
    pub clearance: f64,
    #[serde(default)]
    pub name: Option<String>,
}

/// Raw TOML structure for a top-level board file.
#[derive(Debug, Deserialize)]
pub struct BoardToml {
    pub board: BoardDef,
    #[serde(default)]
    pub imports: IndexMap<String, String>,
    #[serde(rename = "net", default)]
    pub nets: Vec<NetDef>,
    /// Via padstacks available to the router. Each entry defines one
    /// physical via type by referencing layer names from board.stackup.
    #[serde(rename = "stackup_vias", default)]
    pub stackup_vias: Vec<ViaPadstackDef>,
    /// Net classes with per-class clearance/trace overrides and optional
    /// preferred routing layers. The router uses `preferred_layers` to bias
    /// A* layer cost for specific nets.
    #[serde(rename = "net_classes", default)]
    pub net_classes: Vec<NetClassDef>,
}

/// Raw TOML structure for a single `[[net_classes]]` entry.
#[derive(Debug, Clone, Deserialize)]
pub struct NetClassDef {
    pub name: String,
    #[serde(default)]
    pub description: Option<String>,
    #[serde(default)]
    pub clearance: f64,
    #[serde(default)]
    pub trace_width: f64,
    #[serde(default)]
    pub via_dia: f64,
    #[serde(default)]
    pub via_drill: f64,
    #[serde(default)]
    pub uvia_dia: Option<f64>,
    #[serde(default)]
    pub uvia_drill: Option<f64>,
    #[serde(default)]
    pub nets: Vec<String>,
    #[serde(default)]
    pub preferred_layers: Vec<String>,
}

#[derive(Debug, Deserialize)]
pub struct BoardDef {
    pub name: String,
    pub description: Option<String>,
    pub revision: Option<String>,
    pub width: f64,
    pub height: f64,
    pub layers: u8,
    pub stackup: Option<Vec<String>>,
}

/// Raw TOML structure for a subcircuit file.
#[derive(Debug, Deserialize)]
pub struct SubcircuitToml {
    pub subcircuit: SubcircuitDef,
    #[serde(default)]
    pub ports: IndexMap<String, String>,
    #[serde(rename = "component", default)]
    pub components: Vec<ComponentDef>,
    #[serde(rename = "net", default)]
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

#[derive(Debug, Deserialize)]
pub struct NetDef {
    pub name: String,
    pub pins: Vec<String>,
    pub port: Option<String>,
    pub class: Option<String>,
}

/// Raw TOML structure for a constraints file.
///
/// The real `constraints.toml` also contains `[board]` and `[routing]` sections.
/// We capture `[board]` metadata and ignore `[routing]` (consumed by the routing pipeline).
#[derive(Debug, Deserialize)]
pub struct ConstraintsToml {
    #[serde(default)]
    pub board: Option<ConstraintsBoardDef>,
    #[serde(default)]
    pub modules: Vec<ModuleDef>,
    #[serde(default)]
    pub edges: Vec<EdgeDef>,
    #[serde(default)]
    pub groups: Vec<GroupDef>,
    #[serde(default)]
    pub near: Vec<NearDef>,
    /// Routing config — consumed by the routing pipeline, not the DesignGraph.
    #[serde(default)]
    pub routing: Option<toml::Value>,
}

/// Board metadata from the constraints file (name, revision, etc.).
#[derive(Debug, Deserialize)]
pub struct ConstraintsBoardDef {
    pub name: Option<String>,
    pub description: Option<String>,
    pub revision: Option<String>,
    pub date: Option<String>,
    pub url: Option<String>,
    pub back_text: Option<Vec<String>>,
}

#[derive(Debug, Deserialize)]
pub struct ModuleDef {
    pub name: String,
    pub headers: Vec<String>,
    pub spacing: Option<f64>,
    pub edge: Option<String>,
}

#[derive(Debug, Deserialize)]
pub struct EdgeDef {
    #[serde(rename = "ref")]
    pub ref_: String,
    pub side: String,
    pub align: Option<String>,
    pub label: Option<String>,
    pub pcb_edge_offset: Option<f64>,
    pub rotation: Option<f64>,
}

#[derive(Debug, Deserialize)]
pub struct GroupDef {
    pub name: String,
    pub refs: Vec<String>,
    pub zone: Option<String>,
    pub stack: Option<String>,
    pub spacing: Option<f64>,
}

#[derive(Debug, Deserialize)]
pub struct NearDef {
    #[serde(rename = "ref")]
    pub ref_: String,
    pub target: String,
    pub max_distance: Option<f64>,
}
