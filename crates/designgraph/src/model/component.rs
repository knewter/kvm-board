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
    /// Pads in each inner Vec are electrically interchangeable. A
    /// pin-swap on `(pad_a, pad_b)` is legal iff they appear together in
    /// some group here. Empty Vec = no swaps allowed (default).
    ///
    /// Example: TC358743 HDMI lane D pair → ["D1", "D2"] — both pads
    /// connect to the same internal differential receiver, so the
    /// router may exchange HDMID0P / HDMID0N pad assignments without
    /// changing functional connectivity.
    #[serde(default)]
    pub swappable_pad_groups: Vec<Vec<String>>,
}
