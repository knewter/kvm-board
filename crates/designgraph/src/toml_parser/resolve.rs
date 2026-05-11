use std::path::Path;

use indexmap::IndexMap;

use crate::model::{Component, Net};

use super::schema::{NetDef, SubcircuitToml};
use super::LoadError;

/// Resolved components and nets from a single subcircuit import.
pub struct ResolvedSubcircuit {
    pub components: Vec<Component>,
    pub nets: Vec<Net>,
}

/// Load and resolve a subcircuit TOML file relative to a base directory.
pub fn resolve_subcircuit(
    base_dir: &Path,
    alias: &str,
    rel_path: &str,
) -> Result<ResolvedSubcircuit, LoadError> {
    let full_path = base_dir.join(rel_path);
    let text = std::fs::read_to_string(&full_path).map_err(|e| {
        if e.kind() == std::io::ErrorKind::NotFound {
            LoadError::SubcircuitNotFound(rel_path.to_string())
        } else {
            LoadError::Io(e)
        }
    })?;
    let sub: SubcircuitToml = toml::from_str(&text).map_err(LoadError::Toml)?;

    let components = resolve_components(&sub, alias);
    let nets = resolve_nets(&sub.nets, &sub.ports, alias);

    Ok(ResolvedSubcircuit { components, nets })
}

/// Prefix component refs with the alias and set the subcircuit field.
fn resolve_components(sub: &SubcircuitToml, alias: &str) -> Vec<Component> {
    sub.components
        .iter()
        .map(|c| {
            let prefixed_ref = format!("{}.{}", alias, c.ref_);
            // Prefix pin net assignments with alias
            let pins: IndexMap<String, String> = c
                .pins
                .iter()
                .map(|(pin, net)| (pin.clone(), net.clone()))
                .collect();
            Component {
                ref_: prefixed_ref,
                value: c.value.clone(),
                footprint: c.footprint.clone(),
                mpn: c.mpn.clone(),
                model: c.model.clone(),
                subcircuit: Some(alias.to_string()),
                pins,
                swappable_pad_groups: c.swappable_pad_groups.clone(),
            }
        })
        .collect()
}

/// Resolve subcircuit nets:
/// - Nets with a `port` field keep their port name (for cross-subcircuit wiring).
/// - Internal nets (no port) get prefixed with `"/alias/net_name"`.
/// - Pin references in all nets get prefixed with the alias: `"R1.pin1"` → `"alias.R1.pin1"`.
fn resolve_nets(nets: &[NetDef], ports: &IndexMap<String, String>, alias: &str) -> Vec<Net> {
    nets.iter()
        .map(|n| {
            // Determine the resolved net name
            let resolved_name = if n.port.is_some() {
                // Port-connected net: use the port name from the ports mapping
                // The port field value is the port name key
                let port_name = n.port.as_ref().unwrap();
                if let Some(external_name) = ports.get(port_name.as_str()) {
                    external_name.clone()
                } else {
                    port_name.clone()
                }
            } else {
                // Internal net: prefix with /alias/
                format!("/{}/{}", alias, n.name)
            };

            // Prefix all pin references with alias
            let prefixed_pins: Vec<String> = n
                .pins
                .iter()
                .map(|pin| format!("{}.{}", alias, pin))
                .collect();

            Net {
                name: resolved_name,
                pins: prefixed_pins,
                port: n.port.clone(),
                class: n.class.clone(),
            }
        })
        .collect()
}
