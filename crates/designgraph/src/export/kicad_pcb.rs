use std::fmt::Write;

use crate::model::DesignGraph;

/// Standard KiCad non-copper layers included in every board file.
const NON_COPPER_LAYERS: &[(&str, &str)] = &[
    ("B.Adhes", "user"),
    ("F.Adhes", "user"),
    ("B.Paste", "user"),
    ("F.Paste", "user"),
    ("B.SilkS", "user"),
    ("F.SilkS", "user"),
    ("B.Mask", "user"),
    ("F.Mask", "user"),
    ("Dwgs.User", "user"),
    ("Cmts.User", "user"),
    ("Eco1.User", "user"),
    ("Eco2.User", "user"),
    ("Edge.Cuts", "user"),
    ("Margin", "user"),
    ("B.CrtYd", "user"),
    ("F.CrtYd", "user"),
    ("B.Fab", "user"),
    ("F.Fab", "user"),
];

impl DesignGraph {
    /// Export the design graph to a KiCad 10 `.kicad_pcb` S-expression string.
    pub fn to_kicad_pcb(&self) -> String {
        let mut s = String::with_capacity(8192);

        // Header
        writeln!(
            s,
            "(kicad_pcb (version 20240108) (generator \"designgraph\") (generator_version \"0.1\")"
        )
        .unwrap();
        writeln!(s).unwrap();

        // General section
        // Build ordered stackup for adjacency checks used here and in write_vias.
        let stackup_for_check: Vec<String> = if let Some(ref su) = self.board.stackup {
            su.iter()
                .map(|l| l.split(':').next().unwrap_or(l).to_string())
                .collect()
        } else {
            if self.board.layers > 2 {
                panic!(
                    "kicad_pcb export: board.layers = {} but no stackup provided in TOML; \
                     add [board.stackup] or use 2 layers",
                    self.board.layers
                );
            }
            vec!["F.Cu".to_string(), "B.Cu".to_string()]
        };
        let has_blind_vias = self.routing.as_ref().map_or(false, |r| {
            r.vias.iter().any(|v| {
                let is_through = (v.layers.0 == "F.Cu" && v.layers.1 == "B.Cu")
                    || (v.layers.0 == "B.Cu" && v.layers.1 == "F.Cu");
                if is_through {
                    return false;
                }
                // Only count as blind if layers are actually adjacent
                let idx_a = stackup_for_check.iter().position(|l| l == &v.layers.0);
                let idx_b = stackup_for_check.iter().position(|l| l == &v.layers.1);
                matches!((idx_a, idx_b), (Some(a), Some(b)) if (a as isize - b as isize).unsigned_abs() == 1)
            })
        });
        writeln!(s, "  (general").unwrap();
        writeln!(s, "    (thickness 1.6)").unwrap();
        writeln!(s, "    (legacy_teardrops no)").unwrap();
        if has_blind_vias {
            writeln!(s, "    (allow_blind_buried_vias yes)").unwrap();
        }
        writeln!(s, "  )").unwrap();
        writeln!(s).unwrap();

        // Layers
        self.write_layers(&mut s);
        writeln!(s).unwrap();

        // Setup
        writeln!(s, "  (setup").unwrap();
        writeln!(s, "    (pad_to_mask_clearance 0)").unwrap();
        // copper_edge_clearance and pcbplotparams omitted — both crash kicad-cli 10
        writeln!(s, "  )").unwrap();
        writeln!(s).unwrap();

        // Nets
        self.write_nets(&mut s);
        writeln!(s).unwrap();

        // Net classes (per-class clearance/trace/via overrides). Must come
        // after (net ...) entries so the add_net references resolve.
        self.write_net_classes(&mut s);

        // Board outline (Edge.Cuts)
        self.write_board_outline(&mut s);
        writeln!(s).unwrap();

        // Footprints
        self.write_footprints(&mut s);

        // Traces
        self.write_traces(&mut s);

        // Vias
        self.write_vias(&mut s);

        // Close
        writeln!(s, ")").unwrap();

        s
    }

    /// Generate a KiCad design-rules file (`.kicad_dru`) that relaxes the
    /// board-level minimums to match the router's actual parameters.
    /// Without this, KiCad DRC flags every trace/via against its built-in
    /// defaults (0.2mm track, 0.5mm via, 0.3mm drill).
    pub fn to_kicad_dru(&self) -> String {
        let mut s = String::with_capacity(512);
        writeln!(s, "(version 1)").unwrap();
        writeln!(s).unwrap();
        writeln!(s, "(rule \"pipeline_minimums\"").unwrap();
        // Clearance min 0.05mm allows net classes like DIFF to enforce
        // tighter spacing for coupled routing. Default class still
        // enforces 0.10mm for unclassified nets.
        writeln!(s, "  (constraint clearance (min 0.05mm))").unwrap();
        writeln!(s, "  (constraint track_width (min 0.09mm))").unwrap();
        writeln!(s, "  (constraint via_diameter (min 0.2mm))").unwrap();
        writeln!(s, "  (constraint hole_size (min 0.1mm))").unwrap();
        writeln!(s, "  (constraint annular_width (min 0.05mm))").unwrap();
        writeln!(s, "  (constraint hole_clearance (min 0.1mm))").unwrap();
        // KiCad 10's implicit board setup edge clearance is 0.5mm. The
        // generated boards use edge-mounted stock footprints whose own pads can
        // be 0.45mm from the outline, so declare the pipeline's manufacturable
        // floor explicitly instead of inheriting a stricter GUI default.
        writeln!(s, "  (constraint edge_clearance (min 0.45mm))").unwrap();
        writeln!(s, ")").unwrap();
        s
    }

    fn write_layers(&self, s: &mut String) {
        writeln!(s, "  (layers").unwrap();

        // Generate copper layers from stackup if available, otherwise from layer count.
        // KiCad layer IDs: 0=F.Cu, 1-30=inner, 31=B.Cu
        let copper_layers: Vec<(u8, String, String)> = if let Some(ref stackup) = self.board.stackup
        {
            stackup
                .iter()
                .enumerate()
                .map(|(i, layer_def)| {
                    // Parse "In2.Cu:GND" → name="In2.Cu", type="power"
                    let (name, layer_type) = if layer_def.contains(':') {
                        let parts: Vec<&str> = layer_def.splitn(2, ':').collect();
                        (parts[0].to_string(), "power".to_string())
                    } else {
                        (layer_def.clone(), "signal".to_string())
                    };
                    let id = if name == "F.Cu" {
                        0u8
                    } else if name == "B.Cu" {
                        31u8
                    } else {
                        i as u8
                    }; // inner layers use sequential IDs 1,2,3,...
                    (id, name, layer_type)
                })
                .collect()
        } else {
            if self.board.layers > 2 {
                panic!(
                    "kicad_pcb export: board.layers = {} but no stackup provided in TOML; \
                     add [board.stackup] or use 2 layers",
                    self.board.layers
                );
            }
            vec![
                (0, "F.Cu".into(), "signal".into()),
                (31, "B.Cu".into(), "signal".into()),
            ]
        };

        for &(id, ref name, ref ty) in &copper_layers {
            writeln!(s, "    ({} \"{}\" {})", id, name, ty).unwrap();
        }

        // Non-copper layers, numbered from 32
        for (i, (name, ty)) in NON_COPPER_LAYERS.iter().enumerate() {
            writeln!(s, "    ({} \"{name}\" {ty})", 32 + i).unwrap();
        }

        writeln!(s, "  )").unwrap();
    }

    fn write_nets(&self, s: &mut String) {
        // Net 0 is always the unconnected net
        writeln!(s, "  (net 0 \"\")").unwrap();
        for (i, net) in self.nets.iter().enumerate() {
            writeln!(s, "  (net {} \"{}\")", i + 1, net.name).unwrap();
        }
    }

    fn write_net_classes(&self, s: &mut String) {
        // Always emit a Default net class with router-matched design rules so
        // KiCad DRC doesn't flag every trace/via against the built-in defaults
        // (0.2mm clearance, 0.25mm trace, 0.6mm via).
        let has_default = self.board.net_classes.iter().any(|nc| nc.name == "Default");
        if !has_default {
            writeln!(s, "  (net_class \"Default\" \"\"").unwrap();
            writeln!(s, "    (clearance 0.1)").unwrap();
            writeln!(s, "    (trace_width 0.1)").unwrap();
            writeln!(s, "    (via_dia 0.45)").unwrap();
            writeln!(s, "    (via_drill 0.2)").unwrap();
            writeln!(s, "    (uvia_dia 0.25)").unwrap();
            writeln!(s, "    (uvia_drill 0.15)").unwrap();
            writeln!(s, "  )").unwrap();
        }

        for nc in &self.board.net_classes {
            writeln!(
                s,
                "  (net_class \"{}\" \"{}\"",
                nc.name,
                nc.description.as_deref().unwrap_or("")
            )
            .unwrap();
            writeln!(s, "    (clearance {})", nc.clearance).unwrap();
            writeln!(s, "    (trace_width {})", nc.trace_width).unwrap();
            writeln!(s, "    (via_dia {})", nc.via_dia).unwrap();
            writeln!(s, "    (via_drill {})", nc.via_drill).unwrap();
            if let Some(ud) = nc.uvia_dia {
                writeln!(s, "    (uvia_dia {})", ud).unwrap();
            }
            if let Some(ud) = nc.uvia_drill {
                writeln!(s, "    (uvia_drill {})", ud).unwrap();
            }
            for n in &nc.nets {
                writeln!(s, "    (add_net \"{}\")", n).unwrap();
            }
            writeln!(s, "  )").unwrap();
        }
        writeln!(s).unwrap();
    }

    fn write_board_outline(&self, s: &mut String) {
        let w = self.board.width;
        let h = self.board.height;
        // Place board outline at origin — must match the placement coordinates
        // used by write_footprints/write_traces/write_vias so zones (which the
        // finalize script derives from the board outline) cover all copper.
        let ox = 0.0;
        let oy = 0.0;

        let corners = [(ox, oy), (ox + w, oy), (ox + w, oy + h), (ox, oy + h)];

        for i in 0..4 {
            let (x1, y1) = corners[i];
            let (x2, y2) = corners[(i + 1) % 4];
            writeln!(
                s,
                "  (gr_line (start {x1:.4} {y1:.4}) (end {x2:.4} {y2:.4}) (stroke (width 0.05) (type default)) (layer \"Edge.Cuts\"))"
            ).unwrap();
        }
    }

    /// Strip subcircuit prefix from a component ref.
    /// "pwr.R1" → "R1", "hdmi.U5" → "U5", "R1" → "R1"
    fn kicad_ref(ref_: &str) -> &str {
        ref_.rsplit('.').next().unwrap_or(ref_)
    }

    fn write_footprints(&self, s: &mut String) {
        let positions = self.placement.as_ref();

        for comp in &self.components {
            let (x, y, rot) = if let Some(pl) = positions {
                if let Some(pos) = pl.positions.get(&comp.ref_) {
                    (pos.x, pos.y, pos.rotation)
                } else {
                    (0.0, 0.0, 0.0)
                }
            } else {
                (0.0, 0.0, 0.0)
            };

            let ref_name = Self::kicad_ref(&comp.ref_);

            writeln!(s, "  (footprint \"{}\"", comp.footprint).unwrap();
            if rot != 0.0 {
                writeln!(s, "    (at {x:.4} {y:.4} {rot:.1})").unwrap();
            } else {
                writeln!(s, "    (at {x:.4} {y:.4})").unwrap();
            }
            writeln!(s, "    (layer \"F.Cu\")").unwrap();
            // Deterministic placeholder UUID derived from the component ref.
            // The Python finalize step (embed_footprints_in_pcb) anchors by
            // this UUID to locate each placeholder block; without it every
            // footprint is silently skipped, finalize runs to "completion"
            // with 0 pads embedded, and the pad extractor returns an empty
            // map. Using ref_name as the seed keeps benchmark runs reproducible.
            writeln!(s, "    (uuid \"fp-{}\")", ref_name).unwrap();
            writeln!(s, "    (property \"Reference\" \"{}\"", ref_name).unwrap();
            writeln!(s, "      (at 0 -2)").unwrap();
            writeln!(s, "      (layer \"F.SilkS\")").unwrap();
            writeln!(s, "      (effects (font (size 1 1) (thickness 0.15)))").unwrap();
            writeln!(s, "    )").unwrap();
            writeln!(s, "    (property \"Value\" \"{}\"", comp.value).unwrap();
            writeln!(s, "      (at 0 2)").unwrap();
            writeln!(s, "      (layer \"F.Fab\")").unwrap();
            writeln!(s, "      (effects (font (size 1 1) (thickness 0.15)))").unwrap();
            writeln!(s, "    )").unwrap();
            writeln!(s, "  )").unwrap();
        }
    }

    fn write_traces(&self, s: &mut String) {
        let routing = match &self.routing {
            Some(r) => r,
            None => return,
        };

        // Find net index by name
        let net_index = |name: &str| -> usize {
            self.nets
                .iter()
                .position(|n| n.name == name)
                .map(|i| i + 1)
                .unwrap_or(0)
        };

        for trace in &routing.traces {
            let net_id = net_index(&trace.net);
            for window in trace.points.windows(2) {
                let (x1, y1) = window[0];
                let (x2, y2) = window[1];
                writeln!(
                    s,
                    "  (segment (start {x1:.4} {y1:.4}) (end {x2:.4} {y2:.4}) (width {:.4}) (layer \"{}\") (net {net_id}))",
                    trace.width, trace.layer
                ).unwrap();
            }
        }
    }

    fn write_vias(&self, s: &mut String) {
        let routing = match &self.routing {
            Some(r) => r,
            None => return,
        };

        let net_index = |name: &str| -> usize {
            self.nets
                .iter()
                .position(|n| n.name == name)
                .map(|i| i + 1)
                .unwrap_or(0)
        };

        // Validate that multilayer boards have a declared physical stackup.
        let _stackup: Vec<String> = if let Some(ref su) = self.board.stackup {
            su.iter()
                .map(|l| l.split(':').next().unwrap_or(l).to_string())
                .collect()
        } else {
            if self.board.layers > 2 {
                panic!(
                    "kicad_pcb export: board.layers = {} but no stackup provided in TOML; \
                     add [board.stackup] or use 2 layers",
                    self.board.layers
                );
            }
            vec!["F.Cu".to_string(), "B.Cu".to_string()]
        };

        for via in &routing.vias {
            let net_id = net_index(&via.net);
            // Determine via type:
            // - F.Cu↔B.Cu = through-via (plain `via`)
            // - Any partial stack span = blind/buried via (`via blind`)
            //
            // Emitting non-F.Cu↔B.Cu spans as plain `via` makes KiCad treat
            // them as through-vias, creating false F.Cu/B.Cu DRC conflicts and
            // duplicate stacked-hole reports.
            let is_through = (via.layers.0 == "F.Cu" && via.layers.1 == "B.Cu")
                || (via.layers.0 == "B.Cu" && via.layers.1 == "F.Cu");
            let via_type = if is_through { "via" } else { "via blind" };
            writeln!(
                s,
                "  ({via_type} (at {:.4} {:.4}) (size {:.4}) (drill {:.4}) (layers \"{}\" \"{}\") (net {net_id}))",
                via.x, via.y, via.diameter, via.drill, via.layers.0, via.layers.1
            ).unwrap();
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::model::{
        placement::{Placement, Position},
        routing::{Routing, Trace, Via},
        Board, Component, DesignGraph, Net,
    };
    use indexmap::IndexMap;
    use std::collections::HashMap;

    fn minimal_graph() -> DesignGraph {
        let mut positions = HashMap::new();
        positions.insert(
            "U1".into(),
            Position {
                x: 100.0,
                y: 80.0,
                rotation: 0.0,
            },
        );
        positions.insert(
            "R1".into(),
            Position {
                x: 110.0,
                y: 85.0,
                rotation: 90.0,
            },
        );

        DesignGraph {
            board: Board {
                name: "test-board".into(),
                description: Some("Test board".into()),
                revision: Some("1.0".into()),
                width: 100.0,
                height: 80.0,
                layers: 4,
                stackup: Some(vec![
                    "F.Cu".into(),
                    "In1.Cu:GND".into(),
                    "In2.Cu:+3V3".into(),
                    "B.Cu".into(),
                ]),
                net_classes: Vec::new(),
                stackup_vias: Vec::new(),
            },
            components: vec![
                Component {
                    ref_: "U1".into(),
                    value: "IC".into(),
                    footprint: "Package_QFP:LQFP-48".into(),
                    mpn: None,
                    model: None,
                    subcircuit: None,
                    pins: IndexMap::new(),
                    swappable_pad_groups: Vec::new(),
                },
                Component {
                    ref_: "R1".into(),
                    value: "10k".into(),
                    footprint: "Resistor_SMD:R_0402".into(),
                    mpn: None,
                    model: None,
                    subcircuit: None,
                    pins: IndexMap::new(),
                    swappable_pad_groups: Vec::new(),
                },
            ],
            nets: vec![
                Net {
                    name: "VCC".into(),
                    pins: vec![],
                    port: None,
                    class: None,
                },
                Net {
                    name: "GND".into(),
                    pins: vec![],
                    port: None,
                    class: None,
                },
            ],
            constraints: None,
            placement: Some(Placement { positions }),
            routing: Some(Routing {
                traces: vec![Trace {
                    net: "VCC".into(),
                    layer: "F.Cu".into(),
                    width: 0.25,
                    points: vec![(100.0, 80.0), (110.0, 80.0), (110.0, 85.0)],
                }],
                vias: vec![Via {
                    net: "GND".into(),
                    x: 105.0,
                    y: 82.0,
                    diameter: 0.8,
                    drill: 0.4,
                    layers: ("F.Cu".into(), "B.Cu".into()),
                }],
            }),
            violations: vec![],
            routing_constraints: None,
        }
    }

    #[test]
    fn export_produces_valid_kicad_pcb() {
        let dg = minimal_graph();
        let pcb = dg.to_kicad_pcb();

        // Header
        assert!(pcb.contains("(kicad_pcb (version 20240108)"));
        assert!(pcb.contains("(generator \"designgraph\")"));

        // Layers
        assert!(pcb.contains("\"F.Cu\" signal"));
        assert!(pcb.contains("\"In1.Cu\" power"));
        assert!(pcb.contains("\"In2.Cu\" power"));
        assert!(pcb.contains("\"B.Cu\" signal"));

        // Nets
        assert!(pcb.contains("(net 0 \"\")"));
        assert!(pcb.contains("(net 1 \"VCC\")"));
        assert!(pcb.contains("(net 2 \"GND\")"));

        // Board outline
        assert!(pcb.contains("(layer \"Edge.Cuts\")"));

        // Footprints with positions
        assert!(pcb.contains("(footprint \"Package_QFP:LQFP-48\""));
        assert!(pcb.contains("(at 100.0000 80.0000)"));
        assert!(pcb.contains("(at 110.0000 85.0000 90.0)"));
        assert!(pcb.contains("(property \"Reference\" \"U1\""));
        assert!(pcb.contains("(property \"Reference\" \"R1\""));
        assert!(pcb.contains("(property \"Value\" \"10k\""));

        // Traces
        assert!(pcb.contains("(segment (start 100.0000 80.0000) (end 110.0000 80.0000)"));
        assert!(pcb.contains("(net 1)")); // VCC = net 1

        // Vias — through-hole (F.Cu→B.Cu) should be plain `(via ...)`
        assert!(pcb.contains("(via (at 105.0000 82.0000)"));
        assert!(pcb.contains("(net 2)")); // GND = net 2

        // Default net class with router-matched design rules
        assert!(pcb.contains("(net_class \"Default\" \"\""));
        assert!(pcb.contains("(clearance 0.1)"));
        assert!(pcb.contains("(trace_width 0.1)"));
        assert!(pcb.contains("(via_dia 0.45)"));
        assert!(pcb.contains("(via_drill 0.2)"));
    }

    #[test]
    fn blind_vias_get_blind_keyword() {
        let mut dg = minimal_graph();
        // Add a blind via (F.Cu → In1.Cu)
        if let Some(ref mut routing) = dg.routing {
            routing.vias.push(Via {
                net: "VCC".into(),
                x: 102.0,
                y: 81.0,
                diameter: 0.25,
                drill: 0.15,
                layers: ("F.Cu".into(), "In1.Cu".into()),
            });
        }
        let pcb = dg.to_kicad_pcb();

        // Through-hole via should NOT have "blind" keyword
        assert!(pcb.contains("(via (at 105.0000 82.0000)"));
        // Blind via should have "blind" keyword
        assert!(pcb.contains("(via blind (at 102.0000 81.0000)"));
        // Setup should enable blind/buried vias
        assert!(pcb.contains("(allow_blind_buried_vias yes)"));
    }

    #[test]
    fn non_outer_via_emitted_as_blind() {
        // A via spanning In1.Cu→B.Cu must not be emitted as a plain
        // through-via because it does not touch F.Cu.
        let mut dg = minimal_graph();
        if let Some(ref mut routing) = dg.routing {
            routing.vias.push(Via {
                net: "VCC".into(),
                x: 103.0,
                y: 83.0,
                diameter: 0.45,
                drill: 0.2,
                layers: ("In1.Cu".into(), "B.Cu".into()),
            });
        }
        let pcb = dg.to_kicad_pcb();
        assert!(
            pcb.contains("(via blind (at 103.0000 83.0000)"),
            "Non-outer via should be blind/buried, not through"
        );
    }

    #[test]
    fn export_without_placement_defaults_to_origin() {
        let dg = DesignGraph {
            board: Board {
                name: "bare".into(),
                description: None,
                revision: None,
                width: 50.0,
                height: 50.0,
                layers: 2,
                stackup: None,
                net_classes: Vec::new(),
                stackup_vias: Vec::new(),
            },
            components: vec![Component {
                ref_: "C1".into(),
                value: "100nF".into(),
                footprint: "Capacitor_SMD:C_0402".into(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: IndexMap::new(),
                swappable_pad_groups: Vec::new(),
            }],
            nets: vec![],
            constraints: None,
            placement: None,
            routing: None,
            violations: vec![],
            routing_constraints: None,
        };

        let pcb = dg.to_kicad_pcb();
        assert!(pcb.contains("(at 0.0000 0.0000)"));
        // 2-layer board should not have inner copper layers
        assert!(!pcb.contains("In1.Cu"));
    }
}
