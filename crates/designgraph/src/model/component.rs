use indexmap::IndexMap;
use serde::Deserialize;

#[derive(Debug, Clone, Deserialize)]
pub struct Component {
    #[serde(rename = "ref")]
    pub ref_: String,
    pub value: String,
    pub footprint: String,
    pub mpn: Option<String>,
    #[serde(default)]
    pub model: Option<String>,
    pub subcircuit: Option<String>,
    pub pins: IndexMap<String, String>,
}
