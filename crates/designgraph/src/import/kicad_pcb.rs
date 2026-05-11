use std::path::Path;

use crate::model::placement::{Placement, Position};
use crate::model::DesignGraph;

/// Parse an `(at X Y)` or `(at X Y R)` expression and return a Position.
pub fn parse_at(input: &str) -> Option<Position> {
    let input = input.trim();
    // Strip outer parens if present
    let inner = if input.starts_with('(') && input.ends_with(')') {
        &input[1..input.len() - 1]
    } else {
        input
    };
    let inner = inner.trim();
    if !inner.starts_with("at ") {
        return None;
    }
    let rest = &inner[3..];
    let tokens: Vec<&str> = rest.split_whitespace().collect();
    if tokens.len() < 2 {
        return None;
    }
    let x = tokens[0].parse::<f64>().ok()?;
    let y = tokens[1].parse::<f64>().ok()?;
    let rotation = if tokens.len() >= 3 {
        tokens[2].parse::<f64>().unwrap_or(0.0)
    } else {
        0.0
    };
    Some(Position { x, y, rotation })
}

/// Extract a net name from a `(net "name")` expression inside a pad block.
/// Returns None if no net found or if net name is empty.
pub fn extract_net_name(line: &str) -> Option<String> {
    // Match (net "name") — the pad-level format (not the global (net 0 "name") format)
    let marker = "(net \"";
    let start = line.find(marker)? + marker.len();
    let end = line[start..].find('"')? + start;
    let name = &line[start..end];
    if name.is_empty() {
        return None;
    }
    Some(name.to_string())
}

/// Extract a reference designator from an `fp_text reference "REF"` expression.
pub fn extract_reference(input: &str) -> Option<String> {
    let marker = "fp_text reference \"";
    let start = input.find(marker)? + marker.len();
    let end = input[start..].find('"')? + start;
    Some(input[start..end].to_string())
}

impl DesignGraph {
    /// Read a `.kicad_pcb` file and update component positions from footprint blocks.
    /// Returns the number of positions successfully read back.
    pub fn load_kicad_pcb_positions(&mut self, path: &Path) -> Result<usize, std::io::Error> {
        let content = std::fs::read_to_string(path)?;
        let lines: Vec<&str> = content.lines().collect();

        // Ensure placement exists
        if self.placement.is_none() {
            self.placement = Some(Placement {
                positions: std::collections::HashMap::new(),
            });
        }

        // Build mapping: KiCad ref (e.g. "R1") → DesignGraph ref (e.g. "pwr.R1")
        // Components may have subcircuit prefixes in DesignGraph but not in KiCad.
        let mut kicad_to_dg: std::collections::HashMap<String, String> =
            std::collections::HashMap::new();
        for comp in &self.components {
            // Map both the full ref and the suffix (after last dot)
            kicad_to_dg.insert(comp.ref_.clone(), comp.ref_.clone());
            if let Some(dot_pos) = comp.ref_.rfind('.') {
                let suffix = &comp.ref_[dot_pos + 1..];
                // Only map if not already taken (first match wins)
                kicad_to_dg
                    .entry(suffix.to_string())
                    .or_insert_with(|| comp.ref_.clone());
            }
        }

        let mut count = 0usize;
        let mut i = 0;

        while i < lines.len() {
            let line = lines[i].trim();

            // Detect start of a footprint block
            if line.starts_with("(footprint ") {
                let mut at_pos: Option<Position> = None;
                let mut ref_name: Option<String> = None;
                let mut depth: i32 = 0;

                // Count opening parens on the footprint line itself
                for ch in line.chars() {
                    match ch {
                        '(' => depth += 1,
                        ')' => depth -= 1,
                        _ => {}
                    }
                }

                // Check if (at ...) is on the same line as (footprint ...)
                if let Some(at_start) = line.find("(at ") {
                    let substr = &line[at_start..];
                    if let Some(end) = substr.find(')') {
                        at_pos = parse_at(&substr[..=end]);
                    }
                }

                // Scan subsequent lines within this footprint block
                let mut j = i + 1;
                while j < lines.len() && depth > 0 {
                    let inner = lines[j].trim();

                    for ch in inner.chars() {
                        match ch {
                            '(' => depth += 1,
                            ')' => depth -= 1,
                            _ => {}
                        }
                    }

                    // Extract (at X Y R) — only take the first one (footprint-level)
                    if at_pos.is_none() {
                        if let Some(at_start) = inner.find("(at ") {
                            let substr = &inner[at_start..];
                            if let Some(end) = substr.find(')') {
                                at_pos = parse_at(&substr[..=end]);
                            }
                        }
                    }

                    // Extract reference (KiCad 9: fp_text reference, KiCad 10: property "Reference")
                    if ref_name.is_none() {
                        if inner.contains("fp_text reference") {
                            ref_name = extract_reference(inner);
                        } else if inner.contains("\"Reference\"") {
                            // KiCad 10 format: (property "Reference" "R1" ...)
                            if let Some(start) = inner.find("\"Reference\"") {
                                let after = &inner[start + 12..]; // skip "Reference"
                                if let Some(q1) = after.find('"') {
                                    let rest = &after[q1 + 1..];
                                    if let Some(q2) = rest.find('"') {
                                        ref_name = Some(rest[..q2].to_string());
                                    }
                                }
                            }
                        }
                    }

                    j += 1;
                }

                // If we got both ref and position, and the ref is known, update
                if let (Some(ref r), Some(ref pos)) = (&ref_name, &at_pos) {
                    if let Some(dg_ref) = kicad_to_dg.get(r.as_str()) {
                        self.placement
                            .as_mut()
                            .unwrap()
                            .positions
                            .insert(dg_ref.clone(), pos.clone());
                        count += 1;
                    }
                }

                i = j;
            } else {
                i += 1;
            }
        }

        Ok(count)
    }

    /// Read a `.kicad_pcb` file and populate component `pins` from pad-to-net assignments.
    /// Returns the number of pad-to-net assignments successfully read.
    pub fn load_kicad_pcb_pad_nets(&mut self, path: &Path) -> Result<usize, std::io::Error> {
        let content = std::fs::read_to_string(path)?;
        let lines: Vec<&str> = content.lines().collect();

        // Build mapping: KiCad ref (e.g. "R1") → DesignGraph component index
        let mut kicad_to_idx: std::collections::HashMap<String, usize> =
            std::collections::HashMap::new();
        for (idx, comp) in self.components.iter().enumerate() {
            kicad_to_idx.insert(comp.ref_.clone(), idx);
            if let Some(dot_pos) = comp.ref_.rfind('.') {
                let suffix = &comp.ref_[dot_pos + 1..];
                kicad_to_idx.entry(suffix.to_string()).or_insert(idx);
            }
        }

        let mut count = 0usize;
        let mut i = 0;

        while i < lines.len() {
            let line = lines[i].trim();

            // Detect start of a footprint block
            if line.starts_with("(footprint ") {
                let mut ref_name: Option<String> = None;
                let mut pad_nets: Vec<(String, String)> = Vec::new();
                let mut depth: i32 = 0;

                // Count parens on the footprint line
                for ch in line.chars() {
                    match ch {
                        '(' => depth += 1,
                        ')' => depth -= 1,
                        _ => {}
                    }
                }

                // Scan subsequent lines within this footprint block
                let mut j = i + 1;
                while j < lines.len() && depth > 0 {
                    let inner = lines[j].trim();

                    for ch in inner.chars() {
                        match ch {
                            '(' => depth += 1,
                            ')' => depth -= 1,
                            _ => {}
                        }
                    }

                    // Extract reference (KiCad 9: fp_text reference, KiCad 10: property "Reference")
                    if ref_name.is_none() {
                        if inner.contains("fp_text reference") {
                            ref_name = extract_reference(inner);
                        } else if inner.contains("\"Reference\"") {
                            if let Some(start) = inner.find("\"Reference\"") {
                                let after = &inner[start + 12..];
                                if let Some(q1) = after.find('"') {
                                    let rest = &after[q1 + 1..];
                                    if let Some(q2) = rest.find('"') {
                                        ref_name = Some(rest[..q2].to_string());
                                    }
                                }
                            }
                        }
                    }

                    // Extract pad number and net from pad lines
                    // Format: (pad "1" smd roundrect ... (net "USB_CC1"))
                    if inner.starts_with("(pad ") {
                        // Extract pad number: (pad "N" ...)
                        if let Some(q1) = inner.find('"') {
                            let rest = &inner[q1 + 1..];
                            if let Some(q2) = rest.find('"') {
                                let pad_num = rest[..q2].to_string();

                                // The net might be on this line or subsequent lines within the pad block
                                // First check this line
                                if let Some(net) = extract_net_name(inner) {
                                    pad_nets.push((pad_num, net));
                                } else {
                                    // Scan forward within the pad block for the net line
                                    let mut pad_depth: i32 = 0;
                                    for ch in inner.chars() {
                                        match ch {
                                            '(' => pad_depth += 1,
                                            ')' => pad_depth -= 1,
                                            _ => {}
                                        }
                                    }
                                    if pad_depth > 0 {
                                        let mut k = j + 1;
                                        while k < lines.len() && pad_depth > 0 {
                                            let pad_line = lines[k].trim();
                                            for ch in pad_line.chars() {
                                                match ch {
                                                    '(' => pad_depth += 1,
                                                    ')' => pad_depth -= 1,
                                                    _ => {}
                                                }
                                            }
                                            if let Some(net) = extract_net_name(pad_line) {
                                                pad_nets.push((pad_num.clone(), net));
                                                break;
                                            }
                                            k += 1;
                                        }
                                    }
                                }
                            }
                        }
                    }

                    j += 1;
                }

                // Map pad nets to component pins
                if let Some(ref r) = ref_name {
                    if let Some(&idx) = kicad_to_idx.get(r.as_str()) {
                        for (pad_num, net_name) in pad_nets {
                            self.components[idx].pins.insert(pad_num, net_name);
                            count += 1;
                        }
                    }
                }

                i = j;
            } else {
                i += 1;
            }
        }

        Ok(count)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{Board, Component, DesignGraph};
    use indexmap::IndexMap;
    use std::io::Write as IoWrite;

    #[test]
    fn test_parse_at_with_rotation() {
        let pos = parse_at("(at 100.5 80.2 90)").unwrap();
        assert!((pos.x - 100.5).abs() < 1e-9);
        assert!((pos.y - 80.2).abs() < 1e-9);
        assert!((pos.rotation - 90.0).abs() < 1e-9);
    }

    #[test]
    fn test_parse_at_without_rotation() {
        let pos = parse_at("(at 50.0 60.0)").unwrap();
        assert!((pos.x - 50.0).abs() < 1e-9);
        assert!((pos.y - 60.0).abs() < 1e-9);
        assert!((pos.rotation - 0.0).abs() < 1e-9);
    }

    #[test]
    fn test_parse_at_invalid() {
        assert!(parse_at("(something 1 2)").is_none());
        assert!(parse_at("").is_none());
    }

    #[test]
    fn test_extract_reference() {
        let input = r#"(fp_text reference "U5" (at 0 -2) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))"#;
        assert_eq!(extract_reference(input).unwrap(), "U5");
    }

    #[test]
    fn test_extract_reference_missing() {
        assert!(extract_reference("(fp_text value \"10k\")").is_none());
    }

    #[test]
    fn test_load_kicad_pcb_positions() {
        // Write a minimal PCB file to a temp file
        let dir = std::env::temp_dir().join("designgraph_test");
        std::fs::create_dir_all(&dir).unwrap();
        let pcb_path = dir.join("test_import.kicad_pcb");

        let pcb_content = r#"(kicad_pcb (version 20240108) (generator "test")
  (footprint "Package_QFP:LQFP-48"
    (at 105.5 82.3 180)
    (layer "F.Cu")
    (fp_text reference "U1" (at 0 -2) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))
    (fp_text value "IC" (at 0 2) (layer "F.Fab") (effects (font (size 1 1) (thickness 0.15))))
  )
  (footprint "Resistor_SMD:R_0402"
    (at 110.0 90.0)
    (layer "F.Cu")
    (fp_text reference "R1" (at 0 -2) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))
    (fp_text value "10k" (at 0 2) (layer "F.Fab") (effects (font (size 1 1) (thickness 0.15))))
  )
  (footprint "Capacitor_SMD:C_0402"
    (at 120.0 95.0 45)
    (layer "F.Cu")
    (fp_text reference "C99" (at 0 -2) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))
    (fp_text value "100nF" (at 0 2) (layer "F.Fab") (effects (font (size 1 1) (thickness 0.15))))
  )
)"#;

        {
            let mut f = std::fs::File::create(&pcb_path).unwrap();
            f.write_all(pcb_content.as_bytes()).unwrap();
        }

        let mut dg = DesignGraph {
            board: Board {
                name: "test".into(),
                description: None,
                revision: None,
                width: 100.0,
                height: 80.0,
                layers: 4,
                stackup: None,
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
            nets: vec![],
            constraints: None,
            placement: None,
            routing: None,
            violations: vec![],
            routing_constraints: None,
        };

        let count = dg.load_kicad_pcb_positions(&pcb_path).unwrap();

        // C99 is not a known component, so only U1 and R1 should be read
        assert_eq!(count, 2);

        let pl = dg.placement.as_ref().unwrap();
        let u1 = pl.positions.get("U1").unwrap();
        assert!((u1.x - 105.5).abs() < 1e-9);
        assert!((u1.y - 82.3).abs() < 1e-9);
        assert!((u1.rotation - 180.0).abs() < 1e-9);

        let r1 = pl.positions.get("R1").unwrap();
        assert!((r1.x - 110.0).abs() < 1e-9);
        assert!((r1.y - 90.0).abs() < 1e-9);
        assert!((r1.rotation - 0.0).abs() < 1e-9);

        // Cleanup
        let _ = std::fs::remove_file(&pcb_path);
    }

    #[test]
    fn test_load_kicad_pcb_pad_nets() {
        let dir = std::env::temp_dir().join("designgraph_test_pad_nets");
        std::fs::create_dir_all(&dir).unwrap();
        let pcb_path = dir.join("test_pad_nets.kicad_pcb");

        // Minimal PCB with pads containing net assignments
        // Includes: single-line pads, multi-line pads, empty nets, KiCad 10 property format
        let pcb_content = r#"(kicad_pcb (version 20240108) (generator "test")
  (net 0 "")
  (net 1 "USB_CC1")
  (net 2 "GND")
  (net 3 "+3V3")

  (footprint "Resistor_SMD:R_0402"
    (at 110.0 90.0)
    (layer "F.Cu")
    (fp_text reference "R1" (at 0 -2) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))
    (fp_text value "10k" (at 0 2) (layer "F.Fab") (effects (font (size 1 1) (thickness 0.15))))
    (pad "1" smd roundrect (at -0.51 0) (size 0.54 0.64) (layers "F.Cu" "F.Mask" "F.Paste") (net "USB_CC1"))
    (pad "2" smd roundrect (at 0.51 0) (size 0.54 0.64) (layers "F.Cu" "F.Mask" "F.Paste") (net "GND"))
  )

  (footprint "Package_QFP:LQFP-48"
    (at 105.5 82.3 180)
    (layer "F.Cu")
    (property "Reference" "U1" (at 0 -2) (layer "F.SilkS"))
    (pad "1" smd roundrect
      (at -0.51 0)
      (size 0.54 0.64)
      (layers "F.Cu" "F.Mask" "F.Paste")
      (net "+3V3")
    )
    (pad "2" smd roundrect
      (at 0.51 0)
      (size 0.54 0.64)
      (layers "F.Cu" "F.Mask" "F.Paste")
      (net "")
    )
    (pad "3" smd roundrect
      (at 1.0 0)
      (size 0.54 0.64)
      (layers "F.Cu" "F.Mask" "F.Paste")
      (net "USB_CC1")
    )
  )

  (footprint "Capacitor_SMD:C_0402"
    (at 120.0 95.0)
    (layer "F.Cu")
    (fp_text reference "C99" (at 0 -2) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))
    (pad "1" smd roundrect (at -0.51 0) (size 0.54 0.64) (layers "F.Cu" "F.Mask" "F.Paste") (net "GND"))
  )
)"#;

        {
            let mut f = std::fs::File::create(&pcb_path).unwrap();
            f.write_all(pcb_content.as_bytes()).unwrap();
        }

        let mut dg = DesignGraph {
            board: Board {
                name: "test".into(),
                description: None,
                revision: None,
                width: 100.0,
                height: 80.0,
                layers: 4,
                stackup: None,
                net_classes: Vec::new(),
                stackup_vias: Vec::new(),
            },
            components: vec![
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
            ],
            nets: vec![],
            constraints: None,
            placement: None,
            routing: None,
            violations: vec![],
            routing_constraints: None,
        };

        let count = dg.load_kicad_pcb_pad_nets(&pcb_path).unwrap();

        // R1: 2 pads, U1: 2 pads (pad "2" has empty net, skipped), C99: not in components
        assert_eq!(count, 4);

        // Check R1 pins
        assert_eq!(dg.components[0].pins.get("1").unwrap(), "USB_CC1");
        assert_eq!(dg.components[0].pins.get("2").unwrap(), "GND");

        // Check U1 pins — pad "2" with empty net should be skipped
        assert_eq!(dg.components[1].pins.get("1").unwrap(), "+3V3");
        assert!(dg.components[1].pins.get("2").is_none());
        assert_eq!(dg.components[1].pins.get("3").unwrap(), "USB_CC1");

        // Cleanup
        let _ = std::fs::remove_file(&pcb_path);
    }
}
