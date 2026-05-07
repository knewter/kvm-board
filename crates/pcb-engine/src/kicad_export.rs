use geo_types::Polygon;
use pcb_world::{SpatialWorld, WorldObject};

pub fn export_to_kicad_pcb(world: &SpatialWorld) -> String {
    let mut s = String::new();
    s.push_str("(kicad_pcb (version 20240108) (generator pcb_engine_phase1)\n");
    s.push_str("  (general (thickness 1.6))\n");
    write_layers(&mut s);
    write_board_outline(&mut s, world);
    write_components(&mut s, world);
    write_vias(&mut s, world);
    s.push_str(")\n");
    s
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

fn write_components(s: &mut String, world: &SpatialWorld) {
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
            // Phase 1 emits a minimal footprint reference. KiCad accepts an empty
            // footprint with just (at ...) and reference text; the actual library
            // footprint is resolved by KiCad on load if the libraries are configured.
            // For test purposes, this stub-style is fine.
            s.push_str(&format!(
                "  (footprint \"{footprint_id}\" (layer \"{layer}\")
    (at {} {} {})
    (fp_text reference \"{ref}\" (at 0 0) (layer \"{layer}\") (effects (font (size 1 1) (thickness 0.15))))
    (fp_text value \"\" (at 0 0) (layer \"{layer}\") (effects (font (size 1 1) (thickness 0.15))))
  )\n",
                pos.0,
                pos.1,
                rotation_deg,
                ref = ref_des.as_str(),
                layer = layer,
            ));
        }
    }
}

fn write_vias(s: &mut String, world: &SpatialWorld) {
    for (_, entry) in world.iter() {
        if let WorldObject::Via {
            span,
            pos,
            padstack_id,
            ..
        } = &entry.object
        {
            // Phase 2 stub: emit via with size/drill based on padstack_id heuristic.
            // Phase 4 will wire real net IDs and full padstack resolution.
            let (size, drill) = via_size_drill(padstack_id);
            s.push_str(&format!(
                "  (via (at {} {}) (size {}) (drill {}) (layers \"{}\" \"{}\"))\n",
                pos.0, pos.1, size, drill, span.0, span.1,
            ));
        }
    }
}

fn via_size_drill(padstack_id: &str) -> (f64, f64) {
    // Phase 2 stub: default size/drill based on padstack_id heuristic.
    // If padstack contains "0.30" or "microvia", use the smaller dimensions;
    // otherwise use the primary signal padstack dimensions.
    if padstack_id.contains("0.30") || padstack_id.contains("microvia") {
        (0.30, 0.20)
    } else {
        (0.45, 0.25)
    }
}
