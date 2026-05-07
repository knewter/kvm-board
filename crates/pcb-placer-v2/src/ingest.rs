use designgraph::DesignGraph;
use pcb_world::{NetId, RefDes};
use rustc_hash::FxHashMap;
use thiserror::Error;

use crate::footprint::{FootprintDatabase, FootprintInfo};
use crate::state::{ComponentState, PinRef, PlaceState};

#[derive(Debug, Error)]
pub enum IngestError {
    #[error("footprint {footprint_id:?} not found in database for component {ref_des:?}")]
    FootprintMissing {
        ref_des: String,
        footprint_id: String,
    },
}

pub fn ingest_designgraph(
    dg: &DesignGraph,
    fp_db: &dyn FootprintDatabase,
) -> Result<PlaceState, IngestError> {
    let mut state = PlaceState::new();

    // Components: stable order from DesignGraph's iteration.
    for comp in &dg.components {
        let info: &FootprintInfo =
            fp_db
                .lookup(&comp.footprint)
                .ok_or_else(|| IngestError::FootprintMissing {
                    ref_des: comp.ref_.clone(),
                    footprint_id: comp.footprint.clone(),
                })?;
        state.add_component(ComponentState {
            ref_des: RefDes::from_str(&comp.ref_),
            footprint_id: comp.footprint.clone(),
            x: 0.0,
            y: 0.0,
            theta: 0.0,
            layer: "F.Cu".to_string(),
            rotation_free: true,
            mass: 1.0,
            pad_offsets: info.pad_offsets.clone(),
            courtyard: info.courtyard.clone(),
        });
    }

    // Nets: for each pin in each component, add a PinRef to that net's list.
    let mut net_to_pins: FxHashMap<String, Vec<PinRef>> = FxHashMap::default();
    let mut net_order: Vec<String> = Vec::new();
    for (comp_idx, comp) in dg.components.iter().enumerate() {
        for (pad_name, net_name) in &comp.pins {
            // Find pad_idx by matching pad_name in the ingested component.
            let pad_idx = state.components[comp_idx]
                .pad_offsets
                .iter()
                .position(|p| p.name == *pad_name);
            let Some(pad_idx) = pad_idx else { continue };
            net_to_pins
                .entry(net_name.clone())
                .or_insert_with(|| {
                    net_order.push(net_name.clone());
                    Vec::new()
                })
                .push(PinRef { component_idx: comp_idx, pad_idx });
        }
    }

    // Add nets in deterministic order (insertion order during iteration).
    for net_name in net_order {
        let pins = net_to_pins.remove(&net_name).unwrap_or_default();
        if pins.len() >= 2 {
            state.add_net(NetId::from_str(&net_name), pins);
        }
    }

    Ok(state)
}
