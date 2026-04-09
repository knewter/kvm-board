use serde::Deserialize;

#[derive(Debug, Clone, Default, Deserialize)]
pub struct Board {
    pub name: String,
    pub description: Option<String>,
    pub revision: Option<String>,
    pub width: f64,
    pub height: f64,
    pub layers: u8,
    pub stackup: Option<Vec<String>>,
    /// Net classes to emit into the KiCad PCB file so DRC respects
    /// per-class clearance / trace / via overrides (e.g. BGA_ESCAPE).
    #[serde(default)]
    pub net_classes: Vec<NetClass>,
}

/// A KiCad net class override, rendered as a `(net_class ...)` S-expression
/// section in the exported `.kicad_pcb`.
#[derive(Debug, Clone, Default, Deserialize)]
pub struct NetClass {
    pub name: String,
    #[serde(default)]
    pub description: Option<String>,
    pub clearance: f64,
    pub trace_width: f64,
    pub via_dia: f64,
    pub via_drill: f64,
    #[serde(default)]
    pub uvia_dia: Option<f64>,
    #[serde(default)]
    pub uvia_drill: Option<f64>,
    #[serde(default)]
    pub nets: Vec<String>,
}
