//! Convert DesignGraph → PlacerInput and apply PlacerOutput → DesignGraph placement.

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::process::Command;

use designgraph::DesignGraph;
use pcb_placer::constraints::{ConstraintSet, EdgeConstraint, ModulePairConstraint, Side};
use pcb_placer::types::{
    Component as PlacerComponent, NetPins, Netlist, PinInfo, PlacerInput, PositionAnchor, Rect,
    RotationConstraint,
};

/// Real footprint bounding box extracted from a finalized PCB.
#[derive(Debug, Clone)]
pub struct FootprintExtent {
    pub width: f64,
    pub height: f64,
    pub origin_offset_x: f64, // pin1 offset from bbox center
    pub origin_offset_y: f64,
    /// Per-pad local positions relative to the footprint origin
    /// (BEFORE footprint rotation). Used by the placer to compute
    /// rotation-aware HPWL — `pin_world = comp_world + rotate(pad_local,
    /// comp_rotation)`.
    pub pads: HashMap<String, (f64, f64)>,
}

#[derive(Debug, Clone, Copy, Default)]
struct FixedOutlineReference {
    width: Option<f64>,
    height: Option<f64>,
}

impl FixedOutlineReference {
    fn from_points(points: &[(f64, f64)]) -> Self {
        let xs: Vec<f64> = points.iter().map(|p| p.0).collect();
        let ys: Vec<f64> = points.iter().map(|p| p.1).collect();
        Self {
            width: infer_symmetric_outline_size(&xs),
            height: infer_symmetric_outline_size(&ys),
        }
    }

    fn map(&self, x: f64, y: f64, board_w: f64, board_h: f64) -> (f64, f64) {
        (
            map_axis_to_candidate_outline(x, board_w, self.width),
            map_axis_to_candidate_outline(y, board_h, self.height),
        )
    }
}

fn infer_symmetric_outline_size(values: &[f64]) -> Option<f64> {
    if values.len() < 2 {
        return None;
    }
    let min_v = values.iter().copied().fold(f64::INFINITY, f64::min);
    let max_v = values.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    if min_v.is_finite() && max_v.is_finite() && min_v >= 0.0 && max_v > min_v {
        Some(min_v + max_v)
    } else {
        None
    }
}

fn map_axis_to_candidate_outline(
    value: f64,
    candidate_size: f64,
    reference_size: Option<f64>,
) -> f64 {
    let Some(reference_size) = reference_size else {
        return value;
    };
    if reference_size <= 1e-9 {
        return value;
    }

    let near_edge_band = reference_size * 0.35;
    if value <= near_edge_band {
        value
    } else if reference_size - value <= near_edge_band {
        candidate_size - (reference_size - value)
    } else {
        value / reference_size * candidate_size
    }
}

/// Locate the extract_extents.py script relative to the design TOML.
fn find_extract_extents_script(design_path: &Path) -> Option<PathBuf> {
    // design_path is typically: <workspace>/hardware/design/kehvm.toml
    if let Some(parent) = design_path.parent() {
        let workspace = parent.parent().and_then(|p| p.parent());
        if let Some(ws) = workspace {
            let script = ws.join("scripts/kicad/extract_extents.py");
            if script.exists() {
                return Some(script);
            }
        }
    }
    let cwd_script = Path::new("scripts/kicad/extract_extents.py");
    if cwd_script.exists() {
        return Some(cwd_script.to_path_buf());
    }
    None
}

/// Extract actual footprint bounding boxes from a finalized .kicad_pcb.
/// Returns a map of ref_name → FootprintExtent.
/// Shells out to extract_extents.py which parses the KiCad s-expression.
pub fn extract_footprint_extents(
    pcb_path: &Path,
    design_path: &Path,
) -> HashMap<String, FootprintExtent> {
    let script = match find_extract_extents_script(design_path) {
        Some(s) => s,
        None => {
            eprintln!("  warning: extract_extents.py not found");
            return HashMap::new();
        }
    };

    let which_uv = Command::new("which")
        .arg("uv")
        .output()
        .map(|o| o.status.success())
        .unwrap_or(false);

    let (program, mut args) = if which_uv {
        (
            "uv",
            vec![
                "run".to_string(),
                script.to_str().unwrap_or_default().to_string(),
            ],
        )
    } else {
        (
            "python3",
            vec![script.to_str().unwrap_or_default().to_string()],
        )
    };
    args.push(pcb_path.to_str().unwrap_or_default().to_string());

    let output = Command::new(program).args(&args).output();
    let json_str = match output {
        Ok(o) if o.status.success() => String::from_utf8_lossy(&o.stdout).to_string(),
        Ok(o) => {
            let stderr = String::from_utf8_lossy(&o.stderr);
            eprintln!(
                "  warning: extract_extents.py failed: {}",
                stderr.lines().next().unwrap_or("unknown")
            );
            return HashMap::new();
        }
        Err(e) => {
            eprintln!("  warning: failed to run extract_extents.py: {e}");
            return HashMap::new();
        }
    };

    let parsed: HashMap<String, serde_json::Value> = match serde_json::from_str(&json_str) {
        Ok(v) => v,
        Err(e) => {
            eprintln!("  warning: failed to parse extents JSON: {e}");
            return HashMap::new();
        }
    };

    let mut result = HashMap::new();
    for (ref_name, val) in parsed {
        let w = val.get("width").and_then(|v| v.as_f64()).unwrap_or(3.0);
        let h = val.get("height").and_then(|v| v.as_f64()).unwrap_or(3.0);
        let ox = val
            .get("origin_offset_x")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let oy = val
            .get("origin_offset_y")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let mut pads: HashMap<String, (f64, f64)> = HashMap::new();
        if let Some(pads_obj) = val.get("pads").and_then(|v| v.as_object()) {
            for (pad_name, pad_pos) in pads_obj {
                if let Some(arr) = pad_pos.as_array() {
                    if arr.len() >= 2 {
                        let px = arr[0].as_f64().unwrap_or(0.0);
                        let py = arr[1].as_f64().unwrap_or(0.0);
                        pads.insert(pad_name.clone(), (px, py));
                    }
                }
            }
        }
        result.insert(
            ref_name,
            FootprintExtent {
                width: w,
                height: h,
                origin_offset_x: ox,
                origin_offset_y: oy,
                pads,
            },
        );
    }

    eprintln!("  extracted real extents for {} footprints", result.len());
    result
}

/// Estimate footprint dimensions (width_mm, height_mm) from the footprint name string.
/// This is a v1 heuristic; production should read the actual footprint library.
fn estimate_footprint_size(footprint: &str) -> (f64, f64) {
    let fp = footprint.to_uppercase();

    // Mechanical holes are physical keepouts. Use the KiCad courtyard diameter,
    // not only the drill, so component courtyards do not crowd the hole.
    if fp.contains("MOUNTINGHOLE") {
        if fp.contains("2.2MM") || fp.contains("_2.2") {
            return (4.9, 4.9);
        }
        if fp.contains("3.2MM") || fp.contains("_3.2") {
            return (6.9, 6.9);
        }
        return (6.0, 6.0);
    }

    // Common THT relay package used by the small relay boards. Some generated
    // PCBs only carry the footprint name, not the embedded pad/courtyard
    // geometry, so the placer must not treat it as the 3x3mm fallback.
    if fp.contains("RELAY_SPDT_SONGLE") || fp.contains("SONGLE") {
        return (20.5, 16.0);
    }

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

    // SOIC / SOP — courtyard dimensions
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
        // SOP-4 (e.g. optocouplers): 4.4mm body + 1.3mm pad overhang = ~7mm x 3.6mm
        if fp.contains("4") {
            return (7.0, 3.6);
        }
        return (5.0, 3.0);
    }

    // SOT packages
    if fp.contains("SOT-23") || fp.contains("SOT23") {
        return (1.6, 1.2);
    }
    // SOT-223: body 6.5×3.5mm including tab pad; courtyard ~7.0×3.7mm
    if fp.contains("SOT-223") || fp.contains("SOT223") {
        return (7.0, 3.7);
    }
    if fp.contains("SOT") {
        return (3.0, 2.5);
    }

    // Chip passives (imperial sizes) — courtyard dimensions, not body size.
    // Pads extend ~0.5mm beyond the body on each end; courtyard adds ~0.25mm
    // margin. Using courtyard sizes prevents pad-level overlap after legalization.
    if fp.contains("0201") {
        return (1.0, 0.6);
    }
    if fp.contains("0402") {
        return (1.6, 0.8);
    }
    if fp.contains("0603") {
        return (2.2, 1.2);
    }
    if fp.contains("0805") {
        return (2.8, 1.6);
    }
    if fp.contains("1206") {
        return (4.0, 2.0);
    }
    if fp.contains("1210") {
        return (4.0, 3.0);
    }

    // Pin headers: PinHeader_RxC_P<pitch>mm — R rows, C cols
    // Width = (R-1)*pitch + courtyard, Height = (C-1)*pitch + courtyard
    if fp.contains("PINHEADER") {
        // Parse rows x cols from e.g. "PinHeader_2x13_P2.54mm_Vertical"
        let parts: Vec<&str> = fp.split(|c: char| c == '_' || c == 'X').collect();
        let mut rows = 2u32;
        let mut cols = 1u32;
        let mut pitch = 2.54f64;
        for (i, p) in parts.iter().enumerate() {
            // Look for "2" followed by "13" pattern (RxC)
            if let Ok(r) = p.parse::<u32>() {
                if r <= 4 && i + 1 < parts.len() {
                    if let Ok(c) = parts[i + 1].parse::<u32>() {
                        if c >= 2 {
                            rows = r;
                            cols = c;
                        }
                    }
                }
            }
            // Look for pitch: "P2.54MM" or "2.54MM"
            if p.starts_with('P') {
                if let Ok(pp) = p[1..].replace("MM", "").parse::<f64>() {
                    pitch = pp;
                }
            }
        }
        let w = (rows as f64 - 1.0) * pitch + 3.0; // courtyard ~1.5mm each side
        let h = (cols as f64 - 1.0) * pitch + 3.0;
        return (w, h);
    }

    if fp.contains("DIP-4") {
        return (9.73, 5.59);
    }

    if fp.contains("TERMINALBLOCK") {
        // MPT horizontal terminal blocks are ~7.2mm deep. Width is pin pitch
        // span plus housing/courtyard margin.
        let parts: Vec<&str> = fp.split(|c: char| c == '_' || c == 'X').collect();
        let mut pins = 2u32;
        let mut pitch = 2.54f64;
        for (i, p) in parts.iter().enumerate() {
            if *p == "1" && i + 1 < parts.len() {
                if let Ok(n) = parts[i + 1].parse::<u32>() {
                    pins = n.max(1);
                }
            }
            if p.starts_with('P') {
                if let Ok(pp) = p[1..].replace("MM", "").parse::<f64>() {
                    pitch = pp;
                }
            }
        }
        return ((pins.saturating_sub(1) as f64) * pitch + 4.0, 7.2);
    }

    // HDMI connectors: ~15mm wide x 12mm deep (horizontal receptacle)
    if fp.contains("HDMI") {
        return (15.0, 12.0);
    }

    // FFC/FPC connectors: ~10mm wide x 5mm deep
    if fp.contains("FFC") || fp.contains("FPC") || fp.contains("FH12") {
        return (10.0, 5.0);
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

/// Build a `PlacerInput` and post-placement `ConstraintSet` from a `DesignGraph`.
///
/// Maps each designgraph component to a placer component, builds the netlist
/// from net pin references, converts constraints for the optimizer (near pairs,
/// module pairs, exclusion zones) and for post-placement snapping (edge constraints,
/// module pair enforcement).
///
/// If `real_extents` is provided, footprint dimensions come from actual pad
/// bounding boxes (extracted from a finalized PCB) instead of string heuristics.
///
/// Returns (PlacerInput, ConstraintSet). Edge-connector / explicit-fixed
/// rotation pinning is now stored on each `Component.rotation_constraint`
/// as `RotationConstraint::Fixed(angle)` rather than a separate HashMap.
pub fn build_placer_input(
    design: &DesignGraph,
    real_extents: Option<&HashMap<String, FootprintExtent>>,
) -> (PlacerInput, ConstraintSet) {
    let board_w = design.board.width;
    let board_h = design.board.height;

    // Component ref → placer index (both full "alias.REF" and bare "REF" keys)
    let mut ref_to_idx: HashMap<String, usize> = HashMap::new();

    let mut components = Vec::with_capacity(design.components.len());
    let mut component_origin_offsets = Vec::with_capacity(design.components.len());
    let mut bga_indices = Vec::new();
    let mut bga_radii = Vec::new();

    for (i, comp) in design.components.iter().enumerate() {
        // Prefer real extents (from finalized PCB) over string heuristics.
        // Try full ref first, then bare ref (suffix after last dot).
        let (w, h, origin_offset) = if let Some(extents) = real_extents {
            let bare_ref = comp.ref_.rfind('.').map(|p| &comp.ref_[p + 1..]);
            if let Some(ext) = extents
                .get(&comp.ref_)
                .or_else(|| bare_ref.and_then(|br| extents.get(br)))
            {
                (
                    ext.width,
                    ext.height,
                    (ext.origin_offset_x, ext.origin_offset_y),
                )
            } else {
                let (ew, eh) = estimate_footprint_size(&comp.footprint);
                eprintln!(
                    "    no real extent for {}, using estimate ({:.1}x{:.1})",
                    comp.ref_, ew, eh
                );
                (ew, eh, (0.0, 0.0))
            }
        } else {
            let (ew, eh) = estimate_footprint_size(&comp.footprint);
            (ew, eh, (0.0, 0.0))
        };
        let is_bga = comp.footprint.to_uppercase().contains("BGA");

        // EXPERIMENT: force U5 (16x16 BGA, HDMI receiver) to 45° via env-var override
        // to test whether rotated escape geometry breaks the 0S/3U diff-pair-N
        // plateau at column 2. Hardcoded path until rotation Task 7 (TOML schema)
        // lands. Set FORCE_U5_ROTATION=45 to enable.
        let bare = comp
            .ref_
            .rfind('.')
            .map(|p| &comp.ref_[p + 1..])
            .unwrap_or(comp.ref_.as_str());
        let rot_constraint =
            if bare == "U5" && std::env::var("FORCE_U5_ROTATION").ok().as_deref() == Some("45") {
                RotationConstraint::Fixed(45.0)
            } else {
                RotationConstraint::default_orthogonal()
            };

        components.push(PlacerComponent {
            ref_name: comp.ref_.clone(),
            width: w,
            height: h,
            fixed: false,
            rotation_constraint: rot_constraint,
        });
        component_origin_offsets.push(origin_offset);

        if is_bga {
            bga_indices.push(i);
            bga_radii.push(w.max(h) / 2.0);
        }

        ref_to_idx.insert(comp.ref_.clone(), i);
        // Also index by bare ref (suffix after last dot) so constraints.toml
        // refs like "J6" match components named "conn.J6".
        if let Some(dot_pos) = comp.ref_.rfind('.') {
            let bare = &comp.ref_[dot_pos + 1..];
            // Only insert if no collision (first match wins)
            ref_to_idx.entry(bare.to_string()).or_insert(i);
        }
    }

    // Build netlist: match each pin reference to a component index, and
    // populate the pin's offset from the component center using the
    // per-pad local positions extracted from the finalized pre-placement
    // PCB. The placer's HPWL gradient consumes these so it can compute
    // pin world positions correctly under any rotation.
    let mut nets = Vec::new();
    for net in &design.nets {
        let mut pins = Vec::new();
        for pin_ref in &net.pins {
            // Pin refs are "subcircuit.COMP.pinN" — the component ref is
            // everything before the last dot, and the pad name is what
            // follows the LAST dot.
            if let Some(last_dot) = pin_ref.rfind('.') {
                let comp_ref = &pin_ref[..last_dot];
                let pad_name = &pin_ref[last_dot + 1..];
                if let Some(&idx) = ref_to_idx.get(comp_ref) {
                    // Look up pad local position from extents. Try full
                    // ref first, then bare ref. Default to (0, 0) if
                    // not found (legacy behavior — pin lives at center).
                    let (ox, oy) = if let Some(extents) = real_extents {
                        let bare_ref = comp_ref.rfind('.').map(|p| &comp_ref[p + 1..]);
                        let pads_map = extents
                            .get(comp_ref)
                            .or_else(|| bare_ref.and_then(|br| extents.get(br)))
                            .map(|e| &e.pads);
                        pads_map
                            .and_then(|pm| pm.get(pad_name).copied())
                            .unwrap_or((0.0, 0.0))
                    } else {
                        (0.0, 0.0)
                    };
                    pins.push(PinInfo {
                        comp_idx: idx,
                        offset_x: ox,
                        offset_y: oy,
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

    // Near-constraints + module pairs (fed into optimizer as soft forces)
    let mut near_pairs = Vec::new();
    let mut module_pairs = Vec::new();

    // Edge constraints + module pair constraints (applied post-placement)
    let mut edge_constraints = Vec::new();
    let mut module_pair_constraints = Vec::new();

    // Exclusion zones
    let mut exclusion_zones = Vec::new();

    let relax_mode = std::env::var("PCB_RELAX_SHRINK_CONSTRAINTS").unwrap_or_default();
    let relax_all = matches!(relax_mode.as_str(), "1" | "true" | "TRUE" | "all");
    let has_relax_mode =
        |name: &str| relax_all || relax_mode.split(',').any(|part| part.trim() == name);
    let relax_cartouche_corridor = has_relax_mode("cartouche");
    let relax_edge_anchors = has_relax_mode("edge");
    let relax_static_bga_halo = has_relax_mode("bga");

    // Routing-friendly cartouche corridor. The finalizer renders a compact
    // data-sized cartouche, but keeping this bottom corridor clear preserves
    // the known-clean KVM placement/routing pattern. Shrink exploration can
    // disable the broad reservation so placement can use the real board area.
    if relax_cartouche_corridor {
        let cartouche_w = (board_w * 0.20).clamp(18.0, 42.0);
        let cartouche_h = 10.0f64.min(board_h);
        let margin = 1.4;
        let x = (board_w - cartouche_w - margin).max(0.0);
        let y = (board_h - cartouche_h - margin).max(0.0);
        eprintln!(
            "  shrink-relax: compact cartouche keepout ({:.1},{:.1}) {:.1}x{:.1}mm",
            x, y, cartouche_w, cartouche_h
        );
        exclusion_zones.push(Rect {
            x,
            y,
            w: cartouche_w,
            h: cartouche_h,
        });
    } else {
        exclusion_zones.push(Rect {
            x: 0.0,
            y: board_h - 10.0,
            w: board_w,
            h: 10.0,
        });
    }

    // Track which components get fixed positions (edge-snapped)
    // Map: component index → (x, y) fixed position
    let mut fixed_positions: HashMap<usize, (f64, f64)> = HashMap::new();
    // Seed positions initialize otherwise-movable constrained components.
    // Used by shrink relaxation for edge connectors: they start at the
    // edge-packed solution, but the optimizer can slide them along the edge.
    let mut seed_positions: HashMap<usize, (f64, f64)> = HashMap::new();
    let mut position_anchors: Vec<PositionAnchor> = Vec::new();
    let edge_seed_anchor_weight = std::env::var("PCB_EDGE_SEED_ANCHOR_WEIGHT")
        .ok()
        .and_then(|value| value.parse::<f64>().ok())
        .unwrap_or(0.01);

    if let Some(constraints) = &design.constraints {
        // --- Near constraints: soft force pulling ref toward target ---
        if let Some(nears) = &constraints.near {
            for nc in nears {
                if let (Some(&a), Some(&b)) = (ref_to_idx.get(&nc.ref_), ref_to_idx.get(&nc.target))
                {
                    let dist = nc.max_distance.unwrap_or(10.0);
                    near_pairs.push((a, b, dist));
                }
            }
        }

        // Helper: look up origin offset for a component ref from real extents
        let lookup_origin_offset = |ref_name: &str| -> (f64, f64) {
            if let Some(extents) = real_extents {
                // Try bare ref (after last dot)
                let bare = ref_name.rfind('.').map(|p| &ref_name[p + 1..]);
                if let Some(ext) = extents
                    .get(ref_name)
                    .or_else(|| bare.and_then(|br| extents.get(br)))
                {
                    return (ext.origin_offset_x, ext.origin_offset_y);
                }
            }
            (0.0, 0.0)
        };

        // --- Explicit fixed placements: mechanical anchors, test points, fiducials ---
        if let Some(fixed) = &constraints.fixed {
            let fixed_outline = FixedOutlineReference::from_points(
                &fixed.iter().map(|fc| (fc.x, fc.y)).collect::<Vec<_>>(),
            );
            for fc in fixed {
                if let Some(&idx) = ref_to_idx.get(&fc.ref_) {
                    let (mut x, mut y) = fixed_outline.map(fc.x, fc.y, board_w, board_h);
                    x = x.clamp(
                        components[idx].width / 2.0,
                        board_w - components[idx].width / 2.0,
                    );
                    y = y.clamp(
                        components[idx].height / 2.0,
                        board_h - components[idx].height / 2.0,
                    );
                    if (x - fc.x).abs() > 1e-6 || (y - fc.y).abs() > 1e-6 {
                        eprintln!(
                            "    fixed-outline: {} ({:.1}, {:.1}) -> ({:.1}, {:.1})",
                            fc.ref_, fc.x, fc.y, x, y
                        );
                    }
                    fixed_positions.insert(idx, (x, y));
                    if let Some(rot) = fc.rotation {
                        if rot.abs() > 0.1 {
                            components[idx].rotation_constraint = RotationConstraint::Fixed(rot);
                        }
                    }
                }
            }
        }

        // --- Module constraints: pair headers + edge snapping ---
        if let Some(modules) = &constraints.module {
            for mc in modules {
                let spacing = mc.spacing.unwrap_or(2.0);
                // Pair each header with the next (optimizer soft force)
                for pair in mc.headers.windows(2) {
                    if let (Some(&a), Some(&b)) =
                        (ref_to_idx.get(&pair[0]), ref_to_idx.get(&pair[1]))
                    {
                        module_pairs.push((a, b, spacing));
                        module_pair_constraints.push(ModulePairConstraint {
                            ref_a: components[a].ref_name.clone(),
                            ref_b: components[b].ref_name.clone(),
                            max_distance: spacing + 5.0,
                        });
                    }
                }
                // If module has an edge constraint, fix headers at that edge
                if let Some(edge_str) = &mc.edge {
                    let side = parse_side(edge_str);

                    // Collect header info: index, dimensions, origin offsets
                    let mut header_info: Vec<(usize, f64, f64, f64, f64, f64)> = Vec::new(); // (idx, ew, eh, eox, eoy, rot)
                    for hdr in &mc.headers {
                        if let Some(&idx) = ref_to_idx.get(hdr) {
                            let w = components[idx].width;
                            let h = components[idx].height;
                            let (oox, ooy) = lookup_origin_offset(&components[idx].ref_name);
                            let (ew, eh, eox, eoy, rot): (f64, f64, f64, f64, f64) = match side {
                                Side::Top | Side::Bottom => (h, w, ooy, oox, 90.0),
                                _ => (w, h, oox, ooy, 0.0),
                            };
                            header_info.push((idx, ew, eh, eox, eoy, rot));
                        }
                    }

                    // Compute the center offset adjusted for origin offsets.
                    // The naive center is board_dim/2 with spacing between origins.
                    // But the actual pad extents are asymmetric around the origin.
                    // We need: first_header_origin - max_neg_extent >= margin
                    //          last_header_origin + max_pos_extent <= board_dim - margin
                    let margin = 0.5;
                    let n_headers = header_info.len() as f64;
                    let total_span = (n_headers - 1.0) * spacing;

                    let (board_dim, first_neg_extent, last_pos_extent) = match side {
                        Side::Top | Side::Bottom => {
                            // Along X axis
                            let first_neg = if let Some(h) = header_info.first() {
                                h.1 / 2.0 - h.3 // half_w - origin_offset_x = extent toward negative X
                            } else {
                                0.0
                            };
                            let last_pos = if let Some(h) = header_info.last() {
                                h.1 / 2.0 + h.3 // half_w + origin_offset_x = extent toward positive X
                            } else {
                                0.0
                            };
                            (board_w, first_neg, last_pos)
                        }
                        Side::Left | Side::Right => {
                            // Along Y axis. For pin headers on right edge,
                            // origin_offset_y > 0 means origin (pin 1) is BELOW bbox center,
                            // so pads extend more in +Y direction from origin.
                            let first_neg = if let Some(h) = header_info.first() {
                                h.2 / 2.0 - h.4 // half_h - origin_offset_y
                            } else {
                                0.0
                            };
                            let last_pos = if let Some(h) = header_info.last() {
                                h.2 / 2.0 + h.4 // half_h + origin_offset_y
                            } else {
                                0.0
                            };
                            (board_h, first_neg, last_pos)
                        }
                    };

                    // First header origin = center - total_span/2
                    // First header min extent = first_origin - first_neg_extent >= margin
                    // => center >= margin + first_neg_extent + total_span/2
                    let center_min = margin + first_neg_extent + total_span / 2.0;
                    // Last header origin = center + total_span/2
                    // Last header max extent = last_origin + last_pos_extent <= board_dim - margin
                    // => center <= board_dim - margin - last_pos_extent - total_span/2
                    let center_max = board_dim - margin - last_pos_extent - total_span / 2.0;

                    let center = if center_min <= center_max {
                        // Both constraints satisfiable: pick the midpoint
                        (center_min + center_max) / 2.0
                    } else {
                        // Tight fit: compromise at midpoint of constraints
                        (center_min + center_max) / 2.0
                    };

                    // Module headers: J1 at the board edge, J2 offset INWARD by `spacing`.
                    // The module plugs in perpendicular to the edge, bridging both headers.
                    // Both headers are centered along the edge at `center`.
                    for (hi, &(idx, ew, eh, eox, eoy, rot)) in header_info.iter().enumerate() {
                        let along_edge = center; // same position along the edge for all headers
                                                 // Perpendicular: first header at edge, subsequent headers offset inward
                        let inward_extra = (hi as f64) * spacing;
                        let pos = match side {
                            Side::Right => {
                                let x = board_w - ew * 0.75 - 2.0 - eox - inward_extra;
                                let y = along_edge - eoy;
                                (x, y)
                            }
                            Side::Left => {
                                let x = ew * 0.75 + 2.0 - eox + inward_extra;
                                let y = along_edge - eoy;
                                (x, y)
                            }
                            Side::Top => {
                                let x = along_edge - eox;
                                let y = eh * 0.75 + 2.0 - eoy + inward_extra;
                                (x, y)
                            }
                            Side::Bottom => {
                                let x = along_edge - eox;
                                let y = board_h - eh * 0.75 - 2.0 - eoy - inward_extra;
                                (x, y)
                            }
                        };
                        fixed_positions.insert(idx, pos);
                        if rot.abs() > 0.1 {
                            components[idx].rotation_constraint = RotationConstraint::Fixed(rot);
                        }
                        edge_constraints.push(EdgeConstraint {
                            ref_name: components[idx].ref_name.clone(),
                            side,
                            offset: along_edge,
                        });
                    }

                    // Add exclusion zone for the module socket area (between headers).
                    // No other components should be placed here — only the module sits here.
                    if header_info.len() >= 2 {
                        let first = &header_info[0];
                        let last = &header_info[header_info.len() - 1];
                        let (first_idx, _, _, _, _, _) = *first;
                        let (last_idx, _, _, _, _, _) = *last;
                        if let (Some(&pos_a), Some(&pos_b)) = (
                            fixed_positions.get(&first_idx),
                            fixed_positions.get(&last_idx),
                        ) {
                            // Exclusion zone: covers the entire module socket area
                            // with generous margins so no component overlaps
                            // header pads (fixes C7/R4 vs J2 overlap).
                            let x_min = pos_a.0.min(pos_b.0) - 4.0; // wide margin for pad overhang + clearance
                            let x_max = pos_a.0.max(pos_b.0) + 2.0;
                            let y_min = pos_a.1.min(pos_b.1);
                            let y_max = y_min + 33.0; // header height
                            if x_max > x_min {
                                exclusion_zones.push(Rect {
                                    x: x_min,
                                    y: y_min,
                                    w: x_max - x_min,
                                    h: y_max - y_min,
                                });
                                eprintln!(
                                    "  module exclusion zone: ({:.1},{:.1}) {:.1}x{:.1}mm",
                                    x_min,
                                    y_min,
                                    x_max - x_min,
                                    y_max - y_min
                                );
                            }
                        }
                    }
                }
            }
        }

        // --- Edge constraints: fix connectors at board edges ---
        if let Some(edges) = &constraints.edge {
            #[derive(Clone)]
            struct EdgeItem {
                idx: usize,
                side: Side,
                base_offset: f64,
                rot: f64,
                ew: f64,
                eh: f64,
                eox: f64,
                eoy: f64,
                extra_offset: f64,
            }

            #[derive(Clone, Copy)]
            struct Aabb {
                x0: f64,
                y0: f64,
                x1: f64,
                y1: f64,
            }

            fn norm_deg(angle: f64) -> f64 {
                angle.rem_euclid(360.0)
            }

            fn world_dims(w: f64, h: f64, rot: f64) -> (f64, f64) {
                let rot = norm_deg(rot);
                if (rot - 90.0).abs() < 1e-9 || (rot - 270.0).abs() < 1e-9 {
                    (h, w)
                } else {
                    (w, h)
                }
            }

            fn rotated_center_offset(
                origin_to_center_x: f64,
                origin_to_center_y: f64,
                rot: f64,
            ) -> (f64, f64) {
                let rad = rot.to_radians();
                let cos = rad.cos();
                let sin = rad.sin();
                (
                    origin_to_center_x * cos + origin_to_center_y * sin,
                    -origin_to_center_x * sin + origin_to_center_y * cos,
                )
            }

            fn aabb_at(pos: (f64, f64), w: f64, h: f64, margin: f64) -> Aabb {
                Aabb {
                    x0: pos.0 - w * 0.5 - margin,
                    y0: pos.1 - h * 0.5 - margin,
                    x1: pos.0 + w * 0.5 + margin,
                    y1: pos.1 + h * 0.5 + margin,
                }
            }

            fn overlap_area(a: Aabb, b: Aabb) -> f64 {
                let w = (a.x1.min(b.x1) - a.x0.max(b.x0)).max(0.0);
                let h = (a.y1.min(b.y1) - a.y0.max(b.y0)).max(0.0);
                w * h
            }

            fn offboard_penalty(r: Aabb, board_w: f64, board_h: f64) -> f64 {
                (0.0 - r.x0).max(0.0)
                    + (0.0 - r.y0).max(0.0)
                    + (r.x1 - board_w).max(0.0)
                    + (r.y1 - board_h).max(0.0)
            }

            let fixed_keepouts = |positions: &HashMap<usize, (f64, f64)>,
                                  comps: &[PlacerComponent],
                                  skip_idx: usize|
             -> Vec<Aabb> {
                positions
                    .iter()
                    .filter_map(|(&idx, &pos)| {
                        if idx == skip_idx {
                            return None;
                        }
                        let rot = match comps[idx].rotation_constraint {
                            RotationConstraint::Fixed(angle) => angle,
                            _ => 0.0,
                        };
                        let (w, h) = world_dims(comps[idx].width, comps[idx].height, rot);
                        Some(aabb_at(pos, w, h, 1.0))
                    })
                    .collect()
            };

            let mut per_side_counts: HashMap<&'static str, usize> = HashMap::new();
            let mut edge_items = Vec::new();
            for ec in edges {
                let Some(&idx) = ref_to_idx.get(&ec.ref_) else {
                    continue;
                };
                let side = parse_side(&ec.side);
                let side_key = match side {
                    Side::Top => "top",
                    Side::Bottom => "bottom",
                    Side::Left => "left",
                    Side::Right => "right",
                };
                let slot = {
                    let count = per_side_counts.entry(side_key).or_insert(0);
                    *count += 1;
                    *count
                };
                let base_offset = match side {
                    Side::Top | Side::Bottom => board_w * 0.2 + (slot as f64 - 1.0) * board_w * 0.3,
                    Side::Left | Side::Right => board_h * 0.2 + (slot as f64 - 1.0) * board_h * 0.3,
                };

                let rot = ec.rotation.unwrap_or(0.0);
                let (oox, ooy) = lookup_origin_offset(&components[idx].ref_name);
                let (ew, eh) = world_dims(components[idx].width, components[idx].height, rot);
                let (eox, eoy) = rotated_center_offset(oox, ooy, rot);
                edge_items.push(EdgeItem {
                    idx,
                    side,
                    base_offset,
                    rot,
                    ew,
                    eh,
                    eox,
                    eoy,
                    extra_offset: ec.pcb_edge_offset.unwrap_or(0.0),
                });
            }

            let mut assigned_edge_keepouts = Vec::<Aabb>::new();
            for side in [Side::Top, Side::Bottom, Side::Left, Side::Right] {
                for item in edge_items.iter().filter(|item| item.side == side) {
                    let board_dim = match side {
                        Side::Top | Side::Bottom => board_w,
                        Side::Left | Side::Right => board_h,
                    };
                    let along_size = match side {
                        Side::Top | Side::Bottom => item.ew,
                        Side::Left | Side::Right => item.eh,
                    };
                    let min_offset = (along_size * 0.5 + 0.75).min(board_dim * 0.5);
                    let max_offset = (board_dim - along_size * 0.5 - 0.75).max(min_offset);

                    let mut candidates = vec![item.base_offset.clamp(min_offset, max_offset)];
                    let mut cursor = min_offset;
                    while cursor <= max_offset + 1e-9 {
                        candidates.push(cursor);
                        cursor += 0.5;
                    }
                    candidates.sort_by(|a, b| {
                        let da = (*a - item.base_offset).abs();
                        let db = (*b - item.base_offset).abs();
                        da.total_cmp(&db)
                    });
                    candidates.dedup_by(|a, b| (*a - *b).abs() < 1e-6);

                    let fixed = fixed_keepouts(&fixed_positions, &components, item.idx);
                    let mut best = None::<(f64, f64, (f64, f64), Aabb)>;
                    for candidate in candidates {
                        let pos = edge_position_with_offset(
                            item.side,
                            candidate,
                            item.ew,
                            item.eh,
                            board_w,
                            board_h,
                            item.extra_offset,
                            item.eox,
                            item.eoy,
                        );
                        let rect =
                            aabb_at((pos.0 + item.eox, pos.1 + item.eoy), item.ew, item.eh, 0.75);
                        let overlap: f64 = fixed
                            .iter()
                            .chain(assigned_edge_keepouts.iter())
                            .map(|other| overlap_area(rect, *other))
                            .sum();
                        let offboard = offboard_penalty(rect, board_w, board_h);
                        let penalty = overlap * 100.0 + offboard * 100.0;
                        let cost = penalty + (candidate - item.base_offset).abs();
                        if best
                            .as_ref()
                            .is_none_or(|(best_cost, _, _, _)| cost < *best_cost)
                        {
                            best = Some((cost, candidate, pos, rect));
                        }
                        if penalty <= 1e-9 {
                            break;
                        }
                    }

                    let Some((_cost, offset, pos, rect)) = best else {
                        continue;
                    };
                    if (offset - item.base_offset).abs() > 0.25 {
                        eprintln!(
                            "    edge-pack: {} offset {:.1} -> {:.1}",
                            components[item.idx].ref_name, item.base_offset, offset
                        );
                    }
                    if relax_edge_anchors {
                        eprintln!(
                            "    shrink-relax edge-seed: {} at ({:.1}, {:.1}), side={:?}, anchor={:.3}",
                            components[item.idx].ref_name,
                            pos.0,
                            pos.1,
                            item.side,
                            edge_seed_anchor_weight
                        );
                        seed_positions.insert(item.idx, pos);
                        position_anchors.push(PositionAnchor {
                            comp_idx: item.idx,
                            x: pos.0,
                            y: pos.1,
                            weight: edge_seed_anchor_weight,
                        });
                    } else {
                        fixed_positions.insert(item.idx, pos);
                    }
                    assigned_edge_keepouts.push(rect);
                    if item.rot.abs() > 0.1 {
                        components[item.idx].rotation_constraint =
                            RotationConstraint::Fixed(item.rot);
                    }
                    edge_constraints.push(EdgeConstraint {
                        ref_name: components[item.idx].ref_name.clone(),
                        side: item.side,
                        offset: if relax_edge_anchors { f64::NAN } else { offset },
                    });
                }
            }
        }

        // --- Group constraints: add near-pairs between group members ---
        if let Some(groups) = &constraints.group {
            for gc in groups {
                let spacing = gc.spacing.unwrap_or(3.0);
                // Chain each adjacent pair as a near constraint
                let idxs: Vec<usize> = gc
                    .refs
                    .iter()
                    .filter_map(|r| ref_to_idx.get(r).copied())
                    .collect();
                for pair in idxs.windows(2) {
                    near_pairs.push((pair[0], pair[1], spacing + 2.0));
                }
            }
        }
    }

    // Apply fixed positions: mark components as fixed, build initial_positions
    let initial_positions = if !fixed_positions.is_empty() || !seed_positions.is_empty() {
        let n = components.len();
        let mut init_pos = vec![(board_w / 2.0, board_h / 2.0); n];
        let mut initialized = vec![false; n];

        for (&idx, &(x, y)) in &seed_positions {
            init_pos[idx] = (x, y);
            initialized[idx] = true;
            eprintln!(
                "    seed: {} at ({:.1}, {:.1})",
                components[idx].ref_name, x, y
            );
        }

        for (&idx, &(x, y)) in &fixed_positions {
            components[idx].fixed = true;
            init_pos[idx] = (x, y);
            initialized[idx] = true;
            eprintln!(
                "    fixed: {} at ({:.1}, {:.1})",
                components[idx].ref_name, x, y
            );
        }

        // For non-fixed components, use grid initialization in the interior
        let free_count = initialized.iter().filter(|v| !**v).count();
        if free_count > 0 {
            let cols = (free_count as f64).sqrt().ceil() as usize;
            let rows = (free_count + cols - 1) / cols;
            let margin_x = board_w * 0.15;
            let margin_y = board_h * 0.15;
            let usable_w = board_w - 2.0 * margin_x;
            let usable_h = board_h - 2.0 * margin_y;
            let dx = usable_w / (cols as f64 + 1.0);
            let dy = usable_h / (rows as f64 + 1.0);
            let mut free_idx = 0;
            for i in 0..n {
                if !initialized[i] {
                    let col = free_idx % cols;
                    let row = free_idx / cols;
                    init_pos[i] = (
                        margin_x + (col as f64 + 1.0) * dx,
                        margin_y + (row as f64 + 1.0) * dy,
                    );
                    free_idx += 1;
                }
            }
        }

        Some(init_pos)
    } else {
        None
    };

    // BGA halo exclusion zones: keep components 3mm away from BGA array
    // so fanout traces and vias have clear escape corridors on all sides.
    // In shrink-relax mode this static pre-placement halo can be disabled.
    // The BGA can move substantially, and a fixed halo around the initial
    // estimate may block unrelated space while failing to protect the final
    // BGA escape area.
    if relax_static_bga_halo {
        if !bga_indices.is_empty() {
            eprintln!(
                "  shrink-relax: static BGA halo disabled for {} BGA component(s)",
                bga_indices.len()
            );
        }
    } else {
        for &bga_idx in &bga_indices {
            let w = components[bga_idx].width;
            let h = components[bga_idx].height;
            let halo = 3.0; // mm clearance on each side
                            // Use initial position if available, otherwise estimate center of board
            let (cx, cy) = initial_positions
                .as_ref()
                .and_then(|pos| pos.get(bga_idx).copied())
                .unwrap_or((board_w / 3.0, board_h / 3.0));
            exclusion_zones.push(Rect {
                x: cx - w / 2.0 - halo,
                y: cy - h / 2.0 - halo,
                w: w + 2.0 * halo,
                h: h + 2.0 * halo,
            });
            eprintln!(
                "  BGA halo: ({:.1},{:.1}) {:.1}x{:.1}mm around {} at ({:.1},{:.1})",
                cx - w / 2.0 - halo,
                cy - h / 2.0 - halo,
                w + 2.0 * halo,
                h + 2.0 * halo,
                components[bga_idx].ref_name,
                cx,
                cy
            );
        }
    }

    let n_edge = edge_constraints.len();
    let n_near = near_pairs.len();
    let n_module = module_pairs.len();
    let n_excl = exclusion_zones.len();
    let n_bga = bga_indices.len();
    let n_fixed = fixed_positions.len();
    eprintln!(
        "  constraints: {} edge, {} near, {} module-pair, {} exclusion, {} BGA, {} fixed",
        n_edge, n_near, n_module, n_excl, n_bga, n_fixed
    );

    let constraint_set = ConstraintSet {
        edge_constraints,
        module_pairs: module_pair_constraints,
    };

    let mut input = PlacerInput {
        board_width: board_w,
        board_height: board_h,
        components,
        netlist: Netlist { nets },
        near_pairs,
        module_pairs,
        exclusion_zones,
        bga_indices,
        bga_radii,
        component_origin_offsets,
        initial_positions,
        position_anchors,
        net_weights: None,
        // Mirror Fixed-rotation constraints into rotation_hints so the
        // optimizer's HPWL / pin-world calculation sees rotated pin
        // offsets from iteration 0. Without this, the placer drags
        // Fixed-rotated components (edge connectors, U5 with U5-Fixed-45,
        // etc.) toward unrotated-pin-geometry positions and the
        // post-placer apply_placement slaps the rotation on top —
        // producing physically inconsistent placements.
        rotation_hints: HashMap::new(),
        routing_failure_heatmap: None,
        default_rotation_constraint: RotationConstraint::default_orthogonal(),
    };
    // Mirror Fixed rotations into rotation_hints ONLY for non-orthogonal
    // angles. Orthogonal Fixed rotations (0/90/180/270, e.g. edge connectors)
    // are handled correctly by the orchestrator's `apply_placement` overlay
    // path AFTER placement; populating hints there changes the HPWL the
    // optimizer sees and breaks placement convergence patterns the existing
    // benches were tuned against. Non-orthogonal Fixed (e.g. 45°) NEEDS
    // hint propagation so the placer's pin geometry matches the eventual
    // rotated footprint.
    for (i, comp) in input.components.iter().enumerate() {
        if let RotationConstraint::Fixed(angle) = comp.rotation_constraint {
            let normed = ((angle % 360.0) + 360.0) % 360.0;
            let is_orthogonal = (normed - 0.0).abs() < 1e-9
                || (normed - 90.0).abs() < 1e-9
                || (normed - 180.0).abs() < 1e-9
                || (normed - 270.0).abs() < 1e-9;
            if !is_orthogonal {
                input.rotation_hints.insert(i, angle);
            }
        }
    }

    (input, constraint_set)
}

/// Like `edge_position` but with an additional explicit inward offset and origin offset.
///
/// `origin_offset_x/y`: how far the footprint origin (pin 1) is from the
/// bounding box center. Positive means the origin is to the right of / below
/// the bbox center. This is used to compute how far the farthest pad extends
/// from the origin in the perpendicular-to-edge direction.
fn edge_position_with_offset(
    side: Side,
    offset: f64,
    w: f64,
    h: f64,
    board_w: f64,
    board_h: f64,
    extra_inward: f64,
    origin_offset_x: f64,
    origin_offset_y: f64,
) -> (f64, f64) {
    // For each edge, the critical dimension is how far the farthest pad extends
    // from the origin TOWARD the board interior (the "inward" direction).
    //
    // With origin offset: the origin is not at bbox center, so max extent from
    // origin in one direction is (half_dim + origin_offset) and in the other
    // direction is (half_dim - origin_offset).
    //
    // For edge placement, we need the max extent toward the EDGE to be small
    // (component hugs the edge) and keep the max extent INWARD within bounds.
    //
    // The position is the footprint origin position. We want:
    //   origin_pos + max_extent_toward_edge <= board_edge  (with margin)
    //   origin_pos - max_extent_away_from_edge >= 0        (inward, within board)
    //
    // Margin: 0.5mm from board edge.
    let margin = 0.5;

    match side {
        Side::Top => {
            // Edge is at y=0. Pads extend from origin in -Y toward edge, +Y into board.
            // Max extent toward edge (negative Y) = h/2 - origin_offset_y
            // Max extent inward (positive Y) = h/2 + origin_offset_y
            let extent_toward_edge = h / 2.0 - origin_offset_y;
            let inward = extent_toward_edge.max(margin) + margin + extra_inward;
            (offset - origin_offset_x, inward)
        }
        Side::Bottom => {
            // Edge is at y=board_h. Pads extend in +Y toward edge.
            // Max extent toward edge = h/2 + origin_offset_y
            let extent_toward_edge = h / 2.0 + origin_offset_y;
            let inward = extent_toward_edge.max(margin) + margin + extra_inward;
            (offset - origin_offset_x, board_h - inward)
        }
        Side::Left => {
            // Edge is at x=0. Pads extend in -X toward edge.
            let extent_toward_edge = w / 2.0 - origin_offset_x;
            let inward = extent_toward_edge.max(margin) + margin + extra_inward;
            (inward, offset - origin_offset_y)
        }
        Side::Right => {
            // Edge is at x=board_w. Pads extend in +X toward edge.
            let extent_toward_edge = w / 2.0 + origin_offset_x;
            let inward = extent_toward_edge.max(margin) + margin + extra_inward;
            (board_w - inward, offset - origin_offset_y)
        }
    }
}

/// Parse a side string ("top", "bottom", "left", "right") into a placer Side enum.
fn parse_side(s: &str) -> Side {
    match s.to_lowercase().as_str() {
        "top" => Side::Top,
        "bottom" => Side::Bottom,
        "left" => Side::Left,
        "right" => Side::Right,
        _ => {
            eprintln!("  warning: unknown edge side '{}', defaulting to Top", s);
            Side::Top
        }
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
        assert!(h > 10.0);
        let (w, h) = estimate_footprint_size("R_0603");
        // Courtyard dimensions, not body: 2.2 x 1.2 mm
        assert!((w - 2.2).abs() < 0.01);
        assert!((h - 1.2).abs() < 0.01);

        let (w, h) = estimate_footprint_size("MountingHole:MountingHole_3.2mm_M3");
        assert!((w - 6.9).abs() < 0.01);
        assert!((h - 6.9).abs() < 0.01);

        let (w, h) = estimate_footprint_size("Relay_THT:Relay_SPDT_Songle_SRD-S-1xxxxx");
        assert!(w > 18.0);
        assert!(h > 14.0);
    }

    #[test]
    fn fixed_outline_reference_preserves_nearest_edge_margins() {
        let reference = FixedOutlineReference::from_points(&[
            (6.0, 6.0),
            (96.7, 6.0),
            (6.0, 85.4),
            (96.7, 85.4),
        ]);

        assert_eq!(reference.width, Some(102.7));
        assert_eq!(reference.height, Some(91.4));

        assert_eq!(reference.map(6.0, 6.0, 90.0, 80.0), (6.0, 6.0));
        assert_eq!(reference.map(96.7, 85.4, 90.0, 80.0), (84.0, 74.0));
    }

    #[test]
    fn fixed_outline_reference_scales_interior_points() {
        let reference = FixedOutlineReference::from_points(&[(10.0, 10.0), (90.0, 50.0)]);

        let (x, y) = reference.map(50.0, 30.0, 80.0, 40.0);

        assert!((x - 40.0).abs() < 1e-9);
        assert!((y - 20.0).abs() < 1e-9);
    }
}
