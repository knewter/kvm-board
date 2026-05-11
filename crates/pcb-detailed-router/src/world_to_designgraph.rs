use std::collections::{BTreeMap, HashMap};

use designgraph::DesignGraph;
use designgraph::model::{Component, Net, Placement};
use designgraph::model::placement::Position;
use indexmap::IndexMap;
use pcb_world::{NetId, SpatialWorld, WorldObject};

/// Snapshot a SpatialWorld to a DesignGraph, reflecting current placement and netlist.
///
/// This function:
/// 1. Walks the world to gather components and pads
/// 2. Derives placement (positions + rotations) from component poses
/// 3. Groups pads by net to build the netlist
/// 4. Preserves template values for component metadata (value, mpn, model, subcircuit)
/// 5. Reuses template's board, constraints, and routing_constraints
pub fn snapshot_to_designgraph(world: &SpatialWorld, template: &DesignGraph) -> DesignGraph {
    // 1. Walk world to gather components + pads. Use BTreeMap for determinism.
    let mut components_by_ref: BTreeMap<String, ComponentInfo> = BTreeMap::new();
    let mut pads_by_component: BTreeMap<String, BTreeMap<String, Option<NetId>>> =
        BTreeMap::new();
    let mut positions: HashMap<String, Position> = HashMap::new();

    struct ComponentInfo {
        footprint_id: String,
        rotation_rad: f64,
    }

    for (_, e) in world.iter() {
        match &e.object {
            WorldObject::Component { ref_des, footprint_id, pos, rotation_rad, .. } => {
                let ref_str = ref_des.as_str().to_string();
                components_by_ref
                    .entry(ref_str.clone())
                    .or_insert(ComponentInfo {
                        footprint_id: footprint_id.clone(),
                        rotation_rad: *rotation_rad,
                    });
                positions.insert(
                    ref_str,
                    Position {
                        x: pos.0,
                        y: pos.1,
                        rotation: rotation_rad.to_degrees(),
                    },
                );
            }
            WorldObject::Pad { component, name, net, .. } => {
                let ref_str = component.as_str().to_string();
                pads_by_component
                    .entry(ref_str)
                    .or_default()
                    .insert(name.clone(), net.clone());
            }
            _ => {}
        }
    }

    // 2. Build Vec<Component> in BTreeMap iteration order (sorted by ref).
    // Look up template values for value/mpn/model/subcircuit; fall back to empty defaults.
    let template_by_ref: HashMap<&str, &Component> = template
        .components
        .iter()
        .map(|c| (c.ref_.as_str(), c))
        .collect();

    let mut components: Vec<Component> = Vec::new();
    for (ref_str, info) in &components_by_ref {
        let pads = pads_by_component
            .get(ref_str)
            .cloned()
            .unwrap_or_default();
        let mut pin_map: IndexMap<String, String> = IndexMap::new();
        for (pad_name, net) in pads {
            if let Some(n) = net {
                pin_map.insert(pad_name, n.as_str().to_string());
            }
        }
        let template_comp = template_by_ref.get(ref_str.as_str());
        components.push(Component {
            ref_: ref_str.clone(),
            value: template_comp.map(|c| c.value.clone()).unwrap_or_default(),
            footprint: info.footprint_id.clone(),
            mpn: template_comp.and_then(|c| c.mpn.clone()),
            model: template_comp.and_then(|c| c.model.clone()),
            subcircuit: template_comp.and_then(|c| c.subcircuit.clone()),
            pins: pin_map,
            swappable_pad_groups: template_comp
                .map(|c| c.swappable_pad_groups.clone())
                .unwrap_or_default(),
        });
    }

    // 3. Build nets list by grouping pads.
    let mut net_pin_refs: BTreeMap<String, Vec<String>> = BTreeMap::new();
    for (ref_str, pads) in &pads_by_component {
        for (pad_name, net) in pads {
            if let Some(n) = net {
                let pin_ref = format!("{}.{}", ref_str, pad_name);
                net_pin_refs
                    .entry(n.as_str().to_string())
                    .or_default()
                    .push(pin_ref);
            }
        }
    }

    let template_nets_by_name: HashMap<&str, &Net> = template
        .nets
        .iter()
        .map(|n| (n.name.as_str(), n))
        .collect();

    let mut nets: Vec<Net> = Vec::new();
    for (name, mut pins) in net_pin_refs {
        pins.sort(); // deterministic order
        let template_net = template_nets_by_name.get(name.as_str());
        nets.push(Net {
            name,
            pins,
            port: template_net.and_then(|n| n.port.clone()),
            class: template_net.and_then(|n| n.class.clone()),
        });
    }

    // 4. Construct the DG. Reuse template's board + constraints + routing_constraints
    // verbatim. Placement is now populated from the world.
    DesignGraph {
        board: template.board.clone(),
        components,
        nets,
        constraints: template.constraints.clone(),
        placement: Some(Placement { positions }),
        routing: None, // detailed router fills this
        violations: Vec::new(),
        routing_constraints: template.routing_constraints.clone(),
    }
}
