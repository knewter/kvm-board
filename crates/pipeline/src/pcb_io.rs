//! Convert DesignGraph → PlacerInput and apply PlacerOutput → DesignGraph placement.

use std::collections::HashMap;

use designgraph::DesignGraph;
use pcb_placer::types::{Component as PlacerComponent, Netlist, NetPins, PinInfo, PlacerInput};

/// Estimate footprint dimensions (width_mm, height_mm) from the footprint name string.
/// This is a v1 heuristic; production should read the actual footprint library.
fn estimate_footprint_size(footprint: &str) -> (f64, f64) {
    let fp = footprint.to_uppercase();

    // BGA packages
    if fp.contains("BGA") {
        if fp.contains("289") || fp.contains("16X16") || fp.contains("15X15") {
            return (14.0, 14.0);
        }
        if fp.contains("144") || fp.contains("12X12") {
            return (12.0, 12.0);
        }
        if fp.contains("100") || fp.contains("10X10") {
            return (10.0, 10.0);
        }
        return (8.0, 8.0);
    }

    // QFP / QFN packages
    if fp.contains("QFP") || fp.contains("QFN") {
        if fp.contains("100") {
            return (14.0, 14.0);
        }
        if fp.contains("64") {
            return (10.0, 10.0);
        }
        if fp.contains("48") {
            return (7.0, 7.0);
        }
        if fp.contains("32") {
            return (5.0, 5.0);
        }
        return (5.0, 5.0);
    }

    // TQFP
    if fp.contains("TQFP") {
        return (7.0, 7.0);
    }

    // SOIC / SOP
    if fp.contains("SOIC") || fp.contains("SOP") || fp.contains("SSOP") || fp.contains("TSSOP") {
        if fp.contains("28") || fp.contains("24") {
            return (10.0, 5.0);
        }
        if fp.contains("16") {
            return (6.0, 4.0);
        }
        if fp.contains("8") {
            return (5.0, 4.0);
        }
        return (5.0, 3.0);
    }

    // SOT packages
    if fp.contains("SOT-23") || fp.contains("SOT23") {
        return (1.6, 1.2);
    }
    if fp.contains("SOT") {
        return (3.0, 2.5);
    }

    // Chip passives (imperial sizes)
    if fp.contains("0201") {
        return (0.6, 0.3);
    }
    if fp.contains("0402") {
        return (1.0, 0.5);
    }
    if fp.contains("0603") {
        return (1.6, 0.8);
    }
    if fp.contains("0805") {
        return (2.0, 1.25);
    }
    if fp.contains("1206") {
        return (3.2, 1.6);
    }
    if fp.contains("1210") {
        return (3.2, 2.5);
    }

    // USB connectors
    if fp.contains("USB") {
        return (9.0, 7.0);
    }

    // Crystal oscillators
    if fp.contains("XTAL") || fp.contains("CRYSTAL") || fp.contains("ABM") {
        return (3.2, 2.5);
    }

    // SD card slot
    if fp.contains("SDCARD") || fp.contains("MICRO-SD") || fp.contains("MICROSD") {
        return (14.0, 15.0);
    }

    // Inductors
    if fp.contains("INDUCTOR") || fp.contains("IND") {
        return (3.0, 3.0);
    }

    // Generic IC / default
    if fp.contains("DFN") || fp.contains("SON") {
        return (3.0, 3.0);
    }

    // Unknown — moderate default
    (3.0, 3.0)
}

/// Build a `PlacerInput` from a `DesignGraph`.
///
/// Maps each designgraph component to a placer component, builds the netlist
/// from net pin references, and converts constraints.
pub fn build_placer_input(design: &DesignGraph) -> PlacerInput {
    let board_w = design.board.width;
    let board_h = design.board.height;

    // Component ref → placer index
    let mut ref_to_idx: HashMap<String, usize> = HashMap::new();

    let mut components = Vec::with_capacity(design.components.len());
    let mut bga_indices = Vec::new();
    let mut bga_radii = Vec::new();

    for (i, comp) in design.components.iter().enumerate() {
        let (w, h) = estimate_footprint_size(&comp.footprint);
        let is_bga = comp.footprint.to_uppercase().contains("BGA");

        components.push(PlacerComponent {
            ref_name: comp.ref_.clone(),
            width: w,
            height: h,
            fixed: false,
        });

        if is_bga {
            bga_indices.push(i);
            bga_radii.push(w.max(h) / 2.0);
        }

        ref_to_idx.insert(comp.ref_.clone(), i);
    }

    // Build netlist: match each pin reference to a component index
    let mut nets = Vec::new();
    for net in &design.nets {
        let mut pins = Vec::new();
        for pin_ref in &net.pins {
            // Pin refs are "subcircuit.COMP.pinN" — the component ref is everything
            // before the last dot.
            if let Some(last_dot) = pin_ref.rfind('.') {
                let comp_ref = &pin_ref[..last_dot];
                if let Some(&idx) = ref_to_idx.get(comp_ref) {
                    pins.push(PinInfo {
                        comp_idx: idx,
                        offset_x: 0.0,
                        offset_y: 0.0,
                    });
                }
            }
        }
        if pins.len() >= 2 {
            nets.push(NetPins {
                name: net.name.clone(),
                pins,
            });
        }
    }

    // Near-constraints
    let mut near_pairs = Vec::new();
    let mut module_pairs = Vec::new();

    if let Some(constraints) = &design.constraints {
        if let Some(nears) = &constraints.near {
            for nc in nears {
                if let (Some(&a), Some(&b)) = (ref_to_idx.get(&nc.ref_), ref_to_idx.get(&nc.target)) {
                    let dist = nc.max_distance.unwrap_or(10.0);
                    near_pairs.push((a, b, dist));
                }
            }
        }
        if let Some(modules) = &constraints.module {
            for mc in modules {
                let spacing = mc.spacing.unwrap_or(2.0);
                // Pair each header with the next
                for pair in mc.headers.windows(2) {
                    if let (Some(&a), Some(&b)) = (ref_to_idx.get(&pair[0]), ref_to_idx.get(&pair[1])) {
                        module_pairs.push((a, b, spacing));
                    }
                }
            }
        }
    }

    PlacerInput {
        board_width: board_w,
        board_height: board_h,
        components,
        netlist: Netlist { nets },
        near_pairs,
        module_pairs,
        exclusion_zones: Vec::new(),
        bga_indices,
        bga_radii,
        initial_positions: None,
        net_weights: None,
    }
}

/// Apply placer output positions back to the DesignGraph's placement field.
pub fn apply_placement(
    design: &mut DesignGraph,
    placer_input: &PlacerInput,
    positions: &[(f64, f64)],
    rotations: &[f64],
) {
    use designgraph::model::placement::{Placement, Position};

    let mut pos_map = HashMap::new();
    for (i, comp) in placer_input.components.iter().enumerate() {
        pos_map.insert(
            comp.ref_name.clone(),
            Position {
                x: positions[i].0,
                y: positions[i].1,
                rotation: rotations.get(i).copied().unwrap_or(0.0),
            },
        );
    }
    design.placement = Some(Placement { positions: pos_map });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_estimate_footprint_size() {
        let (w, h) = estimate_footprint_size("BGA-289_16x16");
        assert!(w > 10.0);
        let (w, h) = estimate_footprint_size("R_0603");
        assert!((w - 1.6).abs() < 0.01);
        assert!((h - 0.8).abs() < 0.01);
    }
}
