use serde::Deserialize;

/// A resolved via padstack spec, derived from a `[[stackup_vias]]` TOML entry.
/// Layer names reference board.stackup entries (plane annotations stripped).
#[derive(Debug, Clone, Default, Deserialize)]
pub struct ViaPadstackSpec {
    pub from: String,
    pub to: String,
    pub pad_diameter: f64,
    pub drill: f64,
    pub clearance: f64,
    #[serde(default)]
    pub name: Option<String>,
}

/// Pick the smallest-pad padstack from `catalog` that covers the layer span
/// `(from, to)`. Direction is symmetric: catalog entries declared as either
/// `from→to` or `to→from` are accepted.
pub fn pick_padstack_for_span<'a>(
    catalog: &'a [ViaPadstackSpec],
    from: &str,
    to: &str,
) -> Option<&'a ViaPadstackSpec> {
    catalog
        .iter()
        .filter(|ps| (ps.from == from && ps.to == to) || (ps.from == to && ps.to == from))
        .min_by(|a, b| {
            a.pad_diameter
                .partial_cmp(&b.pad_diameter)
                .unwrap_or(std::cmp::Ordering::Equal)
        })
}

/// Encode a padstack spec as a deterministic id string used as
/// `WorldObject::Via.padstack_id` throughout the pipeline.
pub fn encode_padstack_id(spec: &ViaPadstackSpec) -> String {
    format!("v{:.2}_d{:.2}", spec.pad_diameter, spec.drill)
}

/// Parse a padstack id of the form `v{pad}_d{drill}` (mm) back into
/// `(pad_diameter, drill)`. Returns None if it doesn't match the schema.
pub fn parse_padstack_id(id: &str) -> Option<(f64, f64)> {
    let rest = id.strip_prefix('v')?;
    let (pad, drill) = rest.split_once("_d")?;
    Some((pad.parse().ok()?, drill.parse().ok()?))
}

/// Index of `layer` within `stackup`, treating `"In2.Cu:GND"` and `"In2.Cu"`
/// as equivalent (the colon-suffix is the plane net annotation).
pub fn layer_index_in(stackup: &[String], layer: &str) -> Option<u8> {
    stackup
        .iter()
        .position(|l| l == layer || l.split(':').next() == Some(layer))
        .map(|i| i as u8)
}

/// Indices of signal (non-plane) layers in the stackup, in stackup order.
/// A layer is a signal layer iff it has no `:net` annotation.
pub fn signal_layer_indices(stackup: &[String]) -> Vec<u8> {
    stackup
        .iter()
        .enumerate()
        .filter(|(_, l)| !l.contains(':'))
        .map(|(i, _)| i as u8)
        .collect()
}

/// Names of signal (non-plane) layers in the stackup, in stackup order,
/// with any `:net` annotation stripped.
pub fn signal_layer_names(stackup: &[String]) -> Vec<String> {
    stackup
        .iter()
        .filter(|l| !l.contains(':'))
        .cloned()
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ps(from: &str, to: &str, pad: f64, drill: f64) -> ViaPadstackSpec {
        ViaPadstackSpec {
            from: from.into(),
            to: to.into(),
            pad_diameter: pad,
            drill,
            clearance: 0.10,
            name: None,
        }
    }

    #[test]
    fn picks_smallest_matching_span() {
        let catalog = vec![
            ps("F.Cu", "In1.Cu", 0.23, 0.10), // BGA microvia
            ps("F.Cu", "B.Cu", 0.45, 0.20),   // through
            ps("F.Cu", "In1.Cu", 0.30, 0.15), // standard blind
        ];
        let pick = pick_padstack_for_span(&catalog, "F.Cu", "In1.Cu").unwrap();
        assert!((pick.pad_diameter - 0.23).abs() < 1e-9);
    }

    #[test]
    fn span_direction_symmetric() {
        let catalog = vec![ps("In1.Cu", "B.Cu", 0.25, 0.15)];
        assert!(pick_padstack_for_span(&catalog, "B.Cu", "In1.Cu").is_some());
    }

    #[test]
    fn id_round_trip() {
        let s = ps("F.Cu", "In1.Cu", 0.23, 0.10);
        let id = encode_padstack_id(&s);
        assert_eq!(id, "v0.23_d0.10");
        assert_eq!(parse_padstack_id(&id), Some((0.23, 0.10)));
    }

    #[test]
    fn layer_index_handles_plane_annotations() {
        let stackup = vec![
            "F.Cu".into(),
            "In1.Cu".into(),
            "In2.Cu:GND".into(),
            "B.Cu".into(),
        ];
        assert_eq!(layer_index_in(&stackup, "F.Cu"), Some(0));
        assert_eq!(layer_index_in(&stackup, "In2.Cu"), Some(2));
        assert_eq!(layer_index_in(&stackup, "B.Cu"), Some(3));
    }

    #[test]
    fn signal_layers_skip_planes() {
        let stackup: Vec<String> = vec![
            "F.Cu".into(),
            "In1.Cu".into(),
            "In2.Cu:GND".into(),
            "In3.Cu:+3V3".into(),
            "B.Cu".into(),
        ];
        assert_eq!(signal_layer_indices(&stackup), vec![0u8, 1, 4]);
        assert_eq!(
            signal_layer_names(&stackup),
            vec!["F.Cu".to_string(), "In1.Cu".into(), "B.Cu".into()]
        );
    }
}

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
    /// Via padstacks resolved from the TOML stackup_vias table.
    /// Layer names reference board.stackup entries (plane annotations stripped).
    #[serde(default)]
    pub stackup_vias: Vec<ViaPadstackSpec>,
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
