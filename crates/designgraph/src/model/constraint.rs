use serde::Deserialize;

#[derive(Debug, Clone, Deserialize)]
pub struct Constraints {
    pub edge: Option<Vec<EdgeConstraint>>,
    pub module: Option<Vec<ModuleConstraint>>,
    pub group: Option<Vec<GroupConstraint>>,
    pub near: Option<Vec<NearConstraint>>,
    pub fixed: Option<Vec<FixedConstraint>>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct EdgeConstraint {
    #[serde(rename = "ref")]
    pub ref_: String,
    pub side: String,
    pub align: Option<String>,
    pub label: Option<String>,
    pub pcb_edge_offset: Option<f64>,
    pub rotation: Option<f64>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct ModuleConstraint {
    pub name: String,
    pub headers: Vec<String>,
    pub spacing: Option<f64>,
    pub edge: Option<String>,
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
    pub max_distance: Option<f64>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct FixedConstraint {
    #[serde(rename = "ref")]
    pub ref_: String,
    pub x: f64,
    pub y: f64,
    pub rotation: Option<f64>,
}
