use std::collections::BTreeMap;
use geo_types::Polygon;
use pcb_world::{SpatialWorld, Stage, WorldObject};

/// Export the world to a KiCad PCB file string.
///
/// Phase 4.8: emits net declarations and `(net N)` references on pads, vias,
/// and segment tracks so kicad-cli DRC can compute connectivity.
pub fn export_to_kicad_pcb(world: &SpatialWorld) -> String {
    let net_table = build_net_table(world);

    let mut s = String::new();
    s.push_str("(kicad_pcb (version 20240108) (generator pcb_engine_phase1)\n");
    s.push_str("  (general (thickness 1.6))\n");
    write_layers(&mut s);
    write_net_declarations(&mut s, &net_table);
    write_board_outline(&mut s, world);
    write_components(&mut s, world, &net_table);
    write_tracks(&mut s, world, &net_table);
    write_vias(&mut s, world, &net_table);
    s.push_str(")\n");
    s
}

/// Build a deterministic net-id table: net_name -> net_id.
/// Net 0 is always the empty/unconnected net "".
/// All other nets are assigned IDs starting from 1, sorted by net name.
fn build_net_table(world: &SpatialWorld) -> BTreeMap<String, usize> {
    use std::collections::BTreeSet;
    let mut net_names: BTreeSet<String> = BTreeSet::new();

    for (_, entry) in world.iter() {
        match &entry.object {
            WorldObject::Pad { net: Some(n), .. } => {
                net_names.insert(n.as_str().to_string());
            }
            WorldObject::Track { net, .. } => {
                net_names.insert(net.as_str().to_string());
            }
            WorldObject::Via { net, .. } => {
                net_names.insert(net.as_str().to_string());
            }
            _ => {}
        }
    }

    let mut table: BTreeMap<String, usize> = BTreeMap::new();
    table.insert(String::new(), 0);
    let mut id = 1usize;
    for name in net_names {
        if !name.is_empty() {
            table.insert(name, id);
            id += 1;
        }
    }
    table
}

fn write_layers(s: &mut String) {
    s.push_str("  (layers\n");
    s.push_str("    (0 \"F.Cu\" signal)\n");
    s.push_str("    (1 \"In1.Cu\" signal)\n");
    s.push_str("    (2 \"In2.Cu\" power)\n");
    s.push_str("    (3 \"In3.Cu\" power)\n");
    s.push_str("    (4 \"In4.Cu\" power)\n");
    s.push_str("    (31 \"B.Cu\" signal)\n");
    s.push_str("    (32 \"B.Adhes\" user)\n");
    s.push_str("    (33 \"F.Adhes\" user)\n");
    s.push_str("    (44 \"Edge.Cuts\" user)\n");
    s.push_str("    (45 \"Margin\" user)\n");
    s.push_str("    (46 \"B.CrtYd\" user)\n");
    s.push_str("    (47 \"F.CrtYd\" user)\n");
    s.push_str("    (48 \"B.Fab\" user)\n");
    s.push_str("    (49 \"F.Fab\" user)\n");
    s.push_str("  )\n");
}

fn write_net_declarations(s: &mut String, net_table: &BTreeMap<String, usize>) {
    // Emit in net-id order (BTreeMap<name, id> → sort by id)
    let mut pairs: Vec<(usize, &str)> = net_table.iter().map(|(n, &id)| (id, n.as_str())).collect();
    pairs.sort_by_key(|&(id, _)| id);
    for (id, name) in pairs {
        s.push_str(&format!("  (net {} \"{}\")\n", id, name));
    }
}

fn write_board_outline(s: &mut String, world: &SpatialWorld) {
    let Some(poly): &Option<Polygon<f64>> = &world.board_edge().polygon else {
        return;
    };
    let pts: Vec<(f64, f64)> = poly.exterior().points().map(|p| (p.x(), p.y())).collect();
    for w in pts.windows(2) {
        s.push_str(&format!(
            "  (gr_line (start {} {}) (end {} {}) (width 0.05) (layer \"Edge.Cuts\"))\n",
            w[0].0, w[0].1, w[1].0, w[1].1
        ));
    }
}

fn write_components(s: &mut String, world: &SpatialWorld, net_table: &BTreeMap<String, usize>) {
    // Build a map of component ref_des -> list of pads (name, net, offset, shape, layer_set)
    use pcb_world::RefDes;
    use std::collections::HashMap;

    type PadInfo = (String, Option<String>, (f64, f64), String, String);
    let mut comp_pads: HashMap<RefDes, Vec<PadInfo>> = HashMap::new();

    for (_, entry) in world.iter() {
        if let WorldObject::Pad {
            component,
            name,
            net,
            offset,
            shape,
            layer_set,
            ..
        } = &entry.object
        {
            let layer = layer_set.first().cloned().unwrap_or_else(|| "F.Cu".to_string());
            let shape_str = match shape {
                pcb_world::PadShape::Rect { w, h } => {
                    format!("rect {:.4} {:.4}", w, h)
                }
                pcb_world::PadShape::Round { d } => {
                    format!("circle {:.4}", d)
                }
                pcb_world::PadShape::Oval { w, h } => {
                    format!("oval {:.4} {:.4}", w, h)
                }
            };
            comp_pads.entry(component.clone()).or_default().push((
                name.clone(),
                net.as_ref().map(|n| n.as_str().to_string()),
                *offset,
                layer.clone(),
                shape_str,
            ));
        }
    }

    for (_, entry) in world.iter() {
        if let WorldObject::Component {
            ref_des,
            footprint_id,
            pos,
            rotation_rad,
            layer,
            ..
        } = &entry.object
        {
            let rotation_deg = rotation_rad.to_degrees();
            s.push_str(&format!(
                "  (footprint \"{footprint_id}\" (layer \"{layer}\")\n    (at {} {} {})\n",
                pos.0,
                pos.1,
                rotation_deg,
            ));
            // Reference + value text live on the silkscreen layer, not on
            // copper. Emitting them on F.Cu / B.Cu makes kicad-cli flag
            // every refdes-over-trace overlap as a clearance violation.
            let silk_layer = if layer == "B.Cu" { "B.SilkS" } else { "F.SilkS" };
            s.push_str(&format!(
                "    (fp_text reference \"{ref}\" (at 0 0) (layer \"{silk_layer}\") (effects (font (size 1 1) (thickness 0.15))))\n",
                ref = ref_des.as_str(),
                silk_layer = silk_layer,
            ));
            s.push_str(&format!(
                "    (fp_text value \"\" (at 0 0) (layer \"{silk_layer}\") (effects (font (size 1 1) (thickness 0.15))))\n",
                silk_layer = silk_layer,
            ));

            // Emit pads with net assignments
            if let Some(pads) = comp_pads.get(ref_des) {
                let mut sorted_pads = pads.clone();
                sorted_pads.sort_by(|a, b| a.0.cmp(&b.0));
                for (pad_name, pad_net, offset, pad_layer, shape_str) in &sorted_pads {
                    let net_id = pad_net
                        .as_deref()
                        .and_then(|n| net_table.get(n))
                        .copied()
                        .unwrap_or(0);
                    let net_clause = if net_id > 0 {
                        let net_name = pad_net.as_deref().unwrap_or("");
                        format!(" (net {} \"{}\")", net_id, net_name)
                    } else {
                        String::new()
                    };

                    // Determine pad type (smd vs thru_hole) and size from shape_str
                    let (pad_type, size_clause) = if shape_str.starts_with("circle") {
                        let d: f64 = shape_str
                            .trim_start_matches("circle ")
                            .parse()
                            .unwrap_or(0.25);
                        ("smd", format!("(size {} {})", d, d))
                    } else if shape_str.starts_with("rect") {
                        let parts: Vec<&str> = shape_str.trim_start_matches("rect ").split(' ').collect();
                        let w: f64 = parts.first().and_then(|x| x.parse().ok()).unwrap_or(0.25);
                        let h: f64 = parts.get(1).and_then(|x| x.parse().ok()).unwrap_or(0.25);
                        ("smd", format!("(size {} {})", w, h))
                    } else if shape_str.starts_with("oval") {
                        let parts: Vec<&str> = shape_str.trim_start_matches("oval ").split(' ').collect();
                        let w: f64 = parts.first().and_then(|x| x.parse().ok()).unwrap_or(0.25);
                        let h: f64 = parts.get(1).and_then(|x| x.parse().ok()).unwrap_or(0.25);
                        ("smd", format!("(size {} {})", w, h))
                    } else {
                        ("smd", "(size 0.25 0.25)".to_string())
                    };

                    s.push_str(&format!(
                        "    (pad \"{pad_name}\" {pad_type} rect (at {} {}) {size_clause} (layers \"{pad_layer}\"){net_clause})\n",
                        offset.0, offset.1
                    ));
                }
            }

            s.push_str("  )\n");
        }
    }
}

fn write_tracks(s: &mut String, world: &SpatialWorld, net_table: &BTreeMap<String, usize>) {
    for (_, entry) in world.iter() {
        // Phase 3 GlobalRoute tracks are 1mm-gcell routing INTENT, not
        // physical copper. Emitting them confuses kicad-cli into reporting
        // power-net gcell overlap as tracks_crossing violations. Mirror of
        // pcb-detailed-router's drc.rs filter.
        if !matches!(entry.source, Stage::Escape | Stage::DetailedRoute) {
            continue;
        }
        if let WorldObject::Track {
            net,
            layer,
            polyline,
            width,
        } = &entry.object
        {
            let net_id = net_table.get(net.as_str()).copied().unwrap_or(0);
            for w in polyline.windows(2) {
                s.push_str(&format!(
                    "  (segment (start {} {}) (end {} {}) (width {}) (layer \"{}\") (net {}))\n",
                    w[0].0, w[0].1, w[1].0, w[1].1, width, layer, net_id
                ));
            }
        }
    }
}

fn write_vias(s: &mut String, world: &SpatialWorld, net_table: &BTreeMap<String, usize>) {
    for (_, entry) in world.iter() {
        if let WorldObject::Via {
            span,
            pos,
            padstack_id,
            net,
            ..
        } = &entry.object
        {
            let (size, drill) = via_size_drill(padstack_id);
            let net_id = net_table.get(net.as_str()).copied().unwrap_or(0);
            let kind = via_kind_keyword(&span.0, &span.1, drill);
            s.push_str(&format!(
                "  (via {}(at {} {}) (size {}) (drill {}) (layers \"{}\" \"{}\") (net {}))\n",
                kind, pos.0, pos.1, size, drill, span.0, span.1, net_id,
            ));
        }
    }
}

/// Pick the right via kind keyword for the KiCad PCB sexpr based on layer
/// span and drill. Without this, every emitted via reads as a thru-via to
/// kicad-cli, which rule-checks fine-pitch microvias against the wrong
/// minimum-diameter constraint. Mirror of pcb-detailed-router's drc.rs
/// version — see that file for the full rationale.
fn via_kind_keyword(layer_a: &str, layer_b: &str, drill: f64) -> &'static str {
    let is_full_thru = (layer_a == "F.Cu" && layer_b == "B.Cu")
        || (layer_a == "B.Cu" && layer_b == "F.Cu");
    if is_full_thru && drill >= 0.18 {
        return "";
    }
    let is_outer_to_first_inner = (layer_a == "F.Cu" && layer_b == "In1.Cu")
        || (layer_a == "In1.Cu" && layer_b == "F.Cu");
    if is_outer_to_first_inner && drill <= 0.15 {
        return "micro ";
    }
    "blind "
}

fn via_size_drill(padstack_id: &str) -> (f64, f64) {
    // padstack_id is `v{pad:.2}_d{drill:.2}` written by the escape stage's
    // padstack lookup against the design's stackup_vias catalog. Parse it
    // back so the exported (size drill) matches whichever padstack the
    // catalog supplied for the via's actual layer span.
    designgraph::model::board::parse_padstack_id(padstack_id).unwrap_or((0.45, 0.20))
}
