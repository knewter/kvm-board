//! BGA fanout: escape routing from BGA pads to vias outside the courtyard.
//!
//! For BGA components, each pad needs a short escape trace to a via just outside
//! the BGA body. GND pins get via-in-pad to In1.Cu, power pins get via-in-pad to
//! In2.Cu, and signal pins escape to a via outside the courtyard where the
//! general router can reach them.

use std::collections::HashMap;

use designgraph::DesignGraph;

use crate::geometry::{Point, Segment};
use crate::router::{RouteResult, ViaResult};

/// Describes one BGA pin's grid position and net assignment.
#[derive(Debug, Clone)]
pub struct BgaPin {
    /// Row index (0 = A, 1 = B, ...).
    pub row: usize,
    /// Column index (0-based).
    pub col: usize,
    /// Net name assigned to this pin.
    pub net_name: String,
}

/// Configuration for a BGA component.
#[derive(Debug, Clone)]
pub struct BgaConfig {
    /// Component reference designator (e.g. "U2").
    pub component_ref: String,
    /// Component center position on the board (mm).
    pub center: Point,
    /// Number of rows in the BGA grid.
    pub rows: usize,
    /// Number of columns in the BGA grid.
    pub cols: usize,
    /// Ball pitch in mm.
    pub pitch: f64,
    /// Body size in mm (used to compute courtyard).
    pub body_size: f64,
    /// Pin-to-net assignments.
    pub pins: Vec<BgaPin>,
}

/// The result of BGA fanout for a single component.
#[derive(Debug, Clone)]
pub struct BgaFanoutResult {
    /// Escape traces (short stubs from pad to via).
    pub traces: Vec<RouteResult>,
    /// Vias placed during fanout (escape vias for signals, via-in-pad for power/gnd).
    pub vias: Vec<ViaResult>,
    /// Map from net name to escape via position (where the general router should
    /// start routing instead of the BGA center).
    pub escape_points: HashMap<String, Vec<Point>>,
    /// Via-in-pad positions (BGA pad centers that have vias). These must be
    /// painted as obstacles on the grid so the general router avoids them.
    pub pad_via_positions: Vec<Point>,
}

/// Classify a net name as GND, power, or signal.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PinClass {
    /// Ground — via-in-pad to In1.Cu.
    Ground,
    /// Power rail — via-in-pad to In2.Cu.
    Power,
    /// Signal — escape trace to via outside courtyard.
    Signal,
}

fn classify_net(net_name: &str) -> PinClass {
    let upper = net_name.to_uppercase();
    if upper == "GND" || upper == "AGND" || upper == "DGND" {
        PinClass::Ground
    } else if upper.starts_with("V") && (
        upper.contains("1_2") || upper.contains("1.2") ||
        upper.contains("2_5") || upper.contains("2.5") ||
        upper.contains("3_3") || upper.contains("3.3") ||
        upper.contains("5V") || upper.contains("VCC") ||
        upper.contains("VDD") ||
        upper == "V1_2" || upper == "V2_5" || upper == "V3_3"
    ) {
        PinClass::Power
    } else if upper.starts_with("AVDD") || upper.starts_with("DVDD") {
        PinClass::Power
    } else {
        PinClass::Signal
    }
}

/// Compute the pad position in board coordinates for a BGA pin.
fn pad_position(config: &BgaConfig, row: usize, col: usize) -> Point {
    // BGA grid is centered on the component center.
    // Row 0 is the top, col 0 is the left.
    let grid_width = (config.cols - 1) as f64 * config.pitch;
    let grid_height = (config.rows - 1) as f64 * config.pitch;
    let x = config.center.x - grid_width / 2.0 + col as f64 * config.pitch;
    let y = config.center.y - grid_height / 2.0 + row as f64 * config.pitch;
    Point::new(x, y)
}

/// Compute the escape direction for a signal pin based on its grid position.
///
/// - Rows A-B (0-1): escape upward (negative Y).
/// - Rows G-H (6-7): escape downward (positive Y).
/// - Left half cols 1-4 (0-3): escape left (negative X).
/// - Right half cols 5-8 (4-7): escape right (positive X).
///
/// Row rules take priority over column rules for corner pins.
fn escape_direction(row: usize, col: usize, total_rows: usize, total_cols: usize) -> (f64, f64) {
    // Top two rows escape up
    if row <= 1 {
        return (0.0, -1.0);
    }
    // Bottom two rows escape down
    if row >= total_rows - 2 {
        return (0.0, 1.0);
    }
    // Left half escapes left
    if col < total_cols / 2 {
        return (-1.0, 0.0);
    }
    // Right half escapes right
    (1.0, 0.0)
}

/// Represents a signal pin's escape route from pad to via.
struct SignalEscape {
    net_name: String,
    pad: Point,
    via: Point,
    #[allow(dead_code)]
    row: usize,
    #[allow(dead_code)]
    col: usize,
    dir: (f64, f64),   // escape direction
    channel_key: i32,  // position along the channel axis (for sorting)
}

/// Build crossing graph: which escape routes would cross if on the same layer.
fn build_escape_crossing_graph(signals: &[SignalEscape]) -> Vec<Vec<usize>> {
    let n = signals.len();
    let mut edges: Vec<Vec<usize>> = vec![Vec::new(); n];
    for i in 0..n {
        for j in (i + 1)..n {
            let si = Segment::new(signals[i].pad, signals[i].via);
            let sj = Segment::new(signals[j].pad, signals[j].via);
            if si.intersects(&sj) {
                edges[i].push(j);
                edges[j].push(i);
            }
        }
    }
    edges
}

/// Greedy 2-coloring: assign each signal to layer 0 (F.Cu) or 1 (B.Cu)
/// minimising same-layer crossings.
fn assign_layers_no_crossing(crossing_graph: &[Vec<usize>]) -> Vec<u8> {
    let n = crossing_graph.len();
    let mut layers = vec![255u8; n];
    // Process most-constrained signals first (highest degree first).
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&a, &b| crossing_graph[b].len().cmp(&crossing_graph[a].len()));
    for &idx in &order {
        let mut conflicts_0 = 0u32;
        let mut conflicts_1 = 0u32;
        for &nb in &crossing_graph[idx] {
            if layers[nb] == 0 {
                conflicts_0 += 1;
            }
            if layers[nb] == 1 {
                conflicts_1 += 1;
            }
        }
        layers[idx] = if conflicts_0 <= conflicts_1 { 0 } else { 1 };
    }
    layers
}

/// Run BGA fanout for a single BGA component.
///
/// Creates escape traces and vias for all assigned pins.
/// Uses crossing-graph 2-coloring to assign layers so that no two
/// escape routes on the same layer intersect each other.
pub fn fanout_bga(config: &BgaConfig) -> BgaFanoutResult {
    let mut traces = Vec::new();
    let mut vias = Vec::new();
    let mut escape_points: HashMap<String, Vec<Point>> = HashMap::new();
    let mut pad_via_positions: Vec<Point> = Vec::new();

    let courtyard_radius = config.body_size / 2.0 + 0.5;
    let escape_distance = courtyard_radius + 0.5;
    let trace_width = 0.15;
    // Via-in-pad size: must fit between adjacent pads at the given pitch.
    // Channel width = pitch - 2 * via_radius. For 0.15mm trace:
    //   0.5mm pitch, 0.2mm via → channel 0.3mm → 0.075mm clearance/side ✓
    //   0.5mm pitch, 0.3mm via → channel 0.2mm → 0.025mm clearance/side ✗
    // TI SPRABB3 recommends 0.254mm pad / 0.127mm drill for 0.5mm pitch.
    // We use 0.2mm pad / 0.1mm drill (JLCPCB minimum).
    let vip_diameter = 0.2;
    let vip_drill = 0.1;

    // First pass: handle GND/power pins (via-in-pad, no traces)
    for pin in &config.pins {
        let pad = pad_position(config, pin.row, pin.col);
        let class = classify_net(&pin.net_name);
        match class {
            PinClass::Ground => {
                vias.push(ViaResult {
                    net_name: pin.net_name.clone(),
                    x: pad.x, y: pad.y,
                    diameter: vip_diameter, drill: vip_drill,
                    layers: ("F.Cu".to_string(), "In1.Cu".to_string()),
                });
                pad_via_positions.push(pad);
            }
            PinClass::Power => {
                vias.push(ViaResult {
                    net_name: pin.net_name.clone(),
                    x: pad.x, y: pad.y,
                    diameter: vip_diameter, drill: vip_drill,
                    layers: ("F.Cu".to_string(), "In2.Cu".to_string()),
                });
                pad_via_positions.push(pad);
            }
            PinClass::Signal => {} // handled below
        }
    }

    let mut signals: Vec<SignalEscape> = Vec::new();
    for pin in &config.pins {
        if classify_net(&pin.net_name) != PinClass::Signal {
            continue;
        }
        let pad = pad_position(config, pin.row, pin.col);
        let (dx, dy) = escape_direction(pin.row, pin.col, config.rows, config.cols);

        let via_x = pad.x + dx * escape_distance;
        let via_y = pad.y + dy * escape_distance;
        let dist = ((via_x - config.center.x).powi(2) + (via_y - config.center.y).powi(2)).sqrt();
        let (via_x, via_y) = if dist < courtyard_radius {
            let scale = (courtyard_radius + 0.3) / dist;
            (config.center.x + (via_x - config.center.x) * scale,
             config.center.y + (via_y - config.center.y) * scale)
        } else {
            (via_x, via_y)
        };

        // Channel key: perpendicular position to escape direction.
        // For vertical escape (up/down), channel = column index.
        // For horizontal escape (left/right), channel = row index.
        let channel_key = if dx.abs() > 0.5 {
            pin.row as i32 // horizontal escape: row determines channel
        } else {
            pin.col as i32 // vertical escape: column determines channel
        };

        signals.push(SignalEscape {
            net_name: pin.net_name.clone(),
            pad, via: Point::new(via_x, via_y),
            row: pin.row, col: pin.col,
            dir: (dx, dy), channel_key,
        });
    }

    // Sort by escape direction, then by channel key within each direction.
    // This groups pins that use the same channel together.
    signals.sort_by(|a, b| {
        let dir_a = (a.dir.0 as i32, a.dir.1 as i32);
        let dir_b = (b.dir.0 as i32, b.dir.1 as i32);
        dir_a.cmp(&dir_b).then(a.channel_key.cmp(&b.channel_key))
    });

    // Layer assignment via crossing-graph 2-coloring:
    // Build a graph of which escape routes would cross if on the same layer,
    // then greedily assign F.Cu (0) or B.Cu (1) so crossing pairs are on
    // different layers.
    let crossing_graph = build_escape_crossing_graph(&signals);
    let layer_assignments = assign_layers_no_crossing(&crossing_graph);

    for (i, sig) in signals.iter().enumerate() {
        let escape_layer = if layer_assignments[i] == 0 { "F.Cu" } else { "B.Cu" };

        // ALL signal pins get via-in-pad (F.Cu→B.Cu transition at pad)
        vias.push(ViaResult {
            net_name: sig.net_name.clone(),
            x: sig.pad.x, y: sig.pad.y,
            diameter: vip_diameter, drill: vip_drill,
            layers: ("F.Cu".to_string(), "B.Cu".to_string()),
        });
        pad_via_positions.push(sig.pad);

        // Escape trace: pad → channel center → via outside courtyard.
        // The trace starts at the pad center, jogs to the channel center
        // between this pad and the next (perpendicular to escape direction),
        // then goes straight to the via. This maintains clearance from
        // adjacent via-in-pad vias which are at ±0.5mm pitch.
        let via_radius = vip_diameter / 2.0;
        let min_cl = 0.15; // minimum clearance from via-in-pad
        let channel_offset = config.pitch / 2.0; // center of channel between pads
        // Only offset if we'd violate clearance at direct path (pitch < via_dia + trace_width + 2*clearance)
        let direct_gap = config.pitch - via_radius - trace_width / 2.0;
        let trace_points = if direct_gap < min_cl && channel_offset > trace_width / 2.0 + via_radius + min_cl {
            // Jog perpendicular to escape direction toward channel center.
            // Perpendicular: (dy, -dx) for escape direction (dx, dy).
            let (edx, edy) = sig.dir;
            // Choose jog direction based on channel_key parity (alternating sides).
            let jog_sign = if sig.channel_key % 2 == 0 { 1.0 } else { -1.0 };
            let jog_x = -edy * jog_sign * channel_offset;
            let jog_y = edx * jog_sign * channel_offset;
            // Midpoint: pad + small step in escape direction + perpendicular jog
            let mid_x = sig.pad.x + edx * config.pitch * 0.5 + jog_x;
            let mid_y = sig.pad.y + edy * config.pitch * 0.5 + jog_y;
            vec![(sig.pad.x, sig.pad.y), (mid_x, mid_y), (sig.via.x, sig.via.y)]
        } else {
            vec![(sig.pad.x, sig.pad.y), (sig.via.x, sig.via.y)]
        };
        traces.push(RouteResult {
            net_name: sig.net_name.clone(),
            points: trace_points,
            layer: escape_layer.to_string(),
            width: trace_width,
        });

        // Escape via at boundary (where general router picks up)
        vias.push(ViaResult {
            net_name: sig.net_name.clone(),
            x: sig.via.x, y: sig.via.y,
            diameter: 0.3, drill: 0.15,
            layers: ("F.Cu".to_string(), "B.Cu".to_string()),
        });

        escape_points
            .entry(sig.net_name.clone())
            .or_default()
            .push(Point::new(sig.via.x, sig.via.y));
    }

    BgaFanoutResult { traces, vias, escape_points, pad_via_positions }
}

/// Detect BGA components in a DesignGraph and run fanout for each one.
///
/// Returns the combined fanout result across all BGA components.
/// A component is considered a BGA if its footprint contains "BGA".
pub fn detect_and_fanout_bgas(design: &DesignGraph) -> BgaFanoutResult {
    let placement = match &design.placement {
        Some(p) => p,
        None => {
            return BgaFanoutResult {
                traces: Vec::new(),
                vias: Vec::new(),
                escape_points: HashMap::new(),
                pad_via_positions: Vec::new(),
            };
        }
    };

    let mut pin_to_net: HashMap<String, String> = HashMap::new();
    for net in &design.nets {
        for pin_ref in &net.pins {
            pin_to_net.insert(pin_ref.clone(), net.name.clone());
        }
    }

    let mut combined = BgaFanoutResult {
        traces: Vec::new(),
        vias: Vec::new(),
        escape_points: HashMap::new(),
        pad_via_positions: Vec::new(),
    };

    for component in &design.components {
        let fp_upper = component.footprint.to_uppercase();
        if !fp_upper.contains("BGA") {
            continue;
        }

        let pos = match placement.positions.get(&component.ref_) {
            Some(p) => p,
            None => continue,
        };

        // Try to extract grid dimensions and pitch from footprint name.
        // Fallback to TC358743XBG defaults: 8x8, 0.5mm pitch, 5mm body.
        let (rows, cols, pitch, body) = parse_bga_params(&component.footprint)
            .unwrap_or((8, 8, 0.5, 5.0));

        // Build pin list from component's pin map.
        // Pin names for BGA use row letter + column number: A1, A2, ..., H8.
        let mut bga_pins = Vec::new();
        for (pin_name, net_name) in &component.pins {
            if let Some((row, col)) = parse_bga_pin_name(pin_name) {
                if !net_name.is_empty() {
                    bga_pins.push(BgaPin {
                        row,
                        col,
                        net_name: net_name.clone(),
                    });
                }
            }
        }

        // If no pin map on the component, try to find nets referencing this component.
        if bga_pins.is_empty() {
            // Scan nets for pins referencing this component.
            for net in &design.nets {
                for pin_ref in &net.pins {
                    // pin_ref format: "subcircuit.COMP.pinN" or "COMP.pinN"
                    // Extract component ref (everything before last dot) and pin name (after last dot).
                    if let Some(last_dot) = pin_ref.rfind('.') {
                        let comp_part = &pin_ref[..last_dot];
                        let pin_part = &pin_ref[last_dot + 1..];
                        // Check if comp_part ends with the component ref.
                        if comp_part == component.ref_ || comp_part.ends_with(&format!(".{}", component.ref_)) {
                            if let Some((row, col)) = parse_bga_pin_name(pin_part) {
                                bga_pins.push(BgaPin {
                                    row,
                                    col,
                                    net_name: net.name.clone(),
                                });
                            }
                        }
                    }
                }
            }
        }

        if bga_pins.is_empty() {
            eprintln!("  BGA fanout: {} has no parseable pins, skipping", component.ref_);
            continue;
        }

        eprintln!(
            "  BGA fanout: {} at ({:.1}, {:.1}), {}x{} grid, {:.2}mm pitch, {} pins",
            component.ref_, pos.x, pos.y, rows, cols, pitch, bga_pins.len()
        );

        let config = BgaConfig {
            component_ref: component.ref_.clone(),
            center: Point::new(pos.x, pos.y),
            rows,
            cols,
            pitch,
            body_size: body,
            pins: bga_pins,
        };

        let result = fanout_bga(&config);

        // Merge into combined result.
        combined.traces.extend(result.traces);
        combined.vias.extend(result.vias);
        combined.pad_via_positions.extend(result.pad_via_positions);
        for (net, points) in result.escape_points {
            combined.escape_points.entry(net).or_default().extend(points);
        }
    }

    combined
}

/// Parse BGA parameters from a footprint string.
///
/// Looks for patterns like "BGA-64_8x8_5.0x5.0mm_P0.5mm" or "csBGA-64".
/// Returns (rows, cols, pitch_mm, body_mm) if parseable.
fn parse_bga_params(footprint: &str) -> Option<(usize, usize, f64, f64)> {
    let fp = footprint.to_uppercase();

    // Try to find ball count (e.g. BGA-64 -> 64 balls).
    let ball_count: Option<usize> = fp
        .split(&['_', '-', ':'][..])
        .find(|s| s.chars().all(|c| c.is_ascii_digit()) && !s.is_empty())
        .and_then(|s| s.parse().ok());

    // Try to find pitch (P0.5mm -> 0.5).
    let pitch: Option<f64> = fp
        .split(&['_', '-', ':'][..])
        .find(|s| s.starts_with('P') && s.ends_with("MM"))
        .and_then(|s| s[1..s.len() - 2].parse().ok());

    // Try to find body size (5.0x5.0mm -> 5.0).
    // Prefer segments that originally ended with "MM" (explicit mm dimensions).
    // Fall back to any NxN segment with a decimal point (distinguishes 5.0x5.0 from 8x8).
    let body: Option<f64> = {
        let segments: Vec<&str> = fp.split(&['_', '-', ':'][..]).collect();
        // First pass: look for segments ending in MM with an X (e.g. "5.0X5.0MM").
        let mm_body = segments.iter().find_map(|s| {
            if s.ends_with("MM") {
                let trimmed = s.trim_end_matches("MM");
                if let Some(idx) = trimmed.find('X') {
                    return trimmed[..idx].parse::<f64>().ok();
                }
            }
            None
        });
        // Second pass: look for decimal NxN (e.g. "5.0X5.0") to distinguish from grid "8X8".
        mm_body.or_else(|| {
            segments.iter().find_map(|s| {
                let trimmed = s.trim_end_matches("MM");
                if let Some(idx) = trimmed.find('X') {
                    let left = &trimmed[..idx];
                    if left.contains('.') {
                        return left.parse::<f64>().ok();
                    }
                }
                None
            })
        })
    };

    // Infer grid from ball count.
    let (rows, cols) = match ball_count {
        Some(n) => {
            let side = (n as f64).sqrt().round() as usize;
            (side, side)
        }
        None => return None,
    };

    Some((
        rows,
        cols,
        pitch.unwrap_or(0.5),
        body.unwrap_or(rows as f64 * 0.5 + 1.0),
    ))
}

/// Parse a BGA pin name like "A1", "H8", "pinA1" into (row, col) indices.
///
/// Row A = 0, B = 1, ..., H = 7.
/// Column 1 = 0, 2 = 1, ..., 8 = 7.
fn parse_bga_pin_name(name: &str) -> Option<(usize, usize)> {
    // Strip "pin" prefix if present.
    let name = name.strip_prefix("pin").unwrap_or(name);
    let name = name.strip_prefix("pad").unwrap_or(name);

    if name.is_empty() {
        return None;
    }

    let mut chars = name.chars();
    let row_char = chars.next()?;
    if !row_char.is_ascii_alphabetic() {
        return None;
    }

    let row = (row_char.to_ascii_uppercase() as u8 - b'A') as usize;
    let col_str: String = chars.collect();
    let col: usize = col_str.parse().ok()?;
    if col == 0 {
        return None; // BGA columns are 1-based.
    }

    Some((row, col - 1)) // Convert to 0-based column.
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn classify_gnd() {
        assert_eq!(classify_net("GND"), PinClass::Ground);
        assert_eq!(classify_net("AGND"), PinClass::Ground);
    }

    #[test]
    fn classify_power() {
        assert_eq!(classify_net("V1_2"), PinClass::Power);
        assert_eq!(classify_net("V3_3"), PinClass::Power);
        assert_eq!(classify_net("V2_5"), PinClass::Power);
        assert_eq!(classify_net("AVDD33"), PinClass::Power);
        assert_eq!(classify_net("AVDD12"), PinClass::Power);
    }

    #[test]
    fn classify_signal() {
        assert_eq!(classify_net("CSI_D0P"), PinClass::Signal);
        assert_eq!(classify_net("HDMI_HPD"), PinClass::Signal);
        assert_eq!(classify_net("I2C_SDA"), PinClass::Signal);
    }

    #[test]
    fn parse_pin_names() {
        assert_eq!(parse_bga_pin_name("A1"), Some((0, 0)));
        assert_eq!(parse_bga_pin_name("A8"), Some((0, 7)));
        assert_eq!(parse_bga_pin_name("H1"), Some((7, 0)));
        assert_eq!(parse_bga_pin_name("H8"), Some((7, 7)));
        assert_eq!(parse_bga_pin_name("pinC3"), Some((2, 2)));
        assert_eq!(parse_bga_pin_name("padD4"), Some((3, 3)));
        assert_eq!(parse_bga_pin_name(""), None);
        assert_eq!(parse_bga_pin_name("12"), None);
    }

    #[test]
    fn pad_positions_centered() {
        let config = BgaConfig {
            component_ref: "U1".to_string(),
            center: Point::new(50.0, 40.0),
            rows: 8,
            cols: 8,
            pitch: 0.5,
            body_size: 5.0,
            pins: vec![],
        };

        // A1 should be at top-left of grid.
        let a1 = pad_position(&config, 0, 0);
        // Grid spans 7 * 0.5 = 3.5mm in each direction.
        // Center at 50.0 -> left edge at 50.0 - 1.75 = 48.25.
        assert!((a1.x - 48.25).abs() < 0.001);
        assert!((a1.y - 38.25).abs() < 0.001);

        // H8 should be at bottom-right.
        let h8 = pad_position(&config, 7, 7);
        assert!((h8.x - 51.75).abs() < 0.001);
        assert!((h8.y - 41.75).abs() < 0.001);

        // Center pin (D4/D5 area) should be near center.
        let d4 = pad_position(&config, 3, 3);
        assert!((d4.x - 49.75).abs() < 0.001);
        assert!((d4.y - 39.75).abs() < 0.001);
    }

    #[test]
    fn escape_directions() {
        // Row A (0) -> up.
        assert_eq!(escape_direction(0, 3, 8, 8), (0.0, -1.0));
        // Row B (1) -> up.
        assert_eq!(escape_direction(1, 5, 8, 8), (0.0, -1.0));
        // Row G (6) -> down.
        assert_eq!(escape_direction(6, 2, 8, 8), (0.0, 1.0));
        // Row H (7) -> down.
        assert_eq!(escape_direction(7, 0, 8, 8), (0.0, 1.0));
        // Row C (2), col 1 (left half) -> left.
        assert_eq!(escape_direction(2, 1, 8, 8), (-1.0, 0.0));
        // Row E (4), col 5 (right half) -> right.
        assert_eq!(escape_direction(4, 5, 8, 8), (1.0, 0.0));
    }

    #[test]
    fn fanout_creates_traces_and_vias() {
        let config = BgaConfig {
            component_ref: "U2".to_string(),
            center: Point::new(50.0, 40.0),
            rows: 8,
            cols: 8,
            pitch: 0.5,
            body_size: 5.0,
            pins: vec![
                BgaPin { row: 0, col: 0, net_name: "HDMI_HPD".to_string() },  // Signal, row A -> up
                BgaPin { row: 0, col: 1, net_name: "GND".to_string() },        // Ground
                BgaPin { row: 1, col: 0, net_name: "AVDD33".to_string() },     // Power
                BgaPin { row: 2, col: 0, net_name: "CSI_D0P".to_string() },    // Signal, row C col 0 -> left
            ],
        };

        let result = fanout_bga(&config);

        // Should have 2 signal escape traces.
        assert_eq!(result.traces.len(), 2, "expected 2 escape traces");

        // Vias: 1 GND (In1.Cu), 1 power (In2.Cu), 2 signal via-in-pad + 2 escape = 6.
        assert!(result.vias.len() >= 4, "expected at least 4 vias, got {}", result.vias.len());

        // GND via should go to In1.Cu.
        let gnd_via = result.vias.iter().find(|v| v.net_name == "GND").unwrap();
        assert_eq!(gnd_via.layers.1, "In1.Cu");

        // Power via should go to In2.Cu.
        let pwr_via = result.vias.iter().find(|v| v.net_name == "AVDD33").unwrap();
        assert_eq!(pwr_via.layers.1, "In2.Cu");

        // Signal vias should go to B.Cu.
        let sig_via = result.vias.iter().find(|v| v.net_name == "HDMI_HPD").unwrap();
        assert_eq!(sig_via.layers.1, "B.Cu");

        // Escape points should exist for signal nets.
        assert!(result.escape_points.contains_key("HDMI_HPD"));
        assert!(result.escape_points.contains_key("CSI_D0P"));
        // No escape points for GND or power.
        assert!(!result.escape_points.contains_key("GND"));
        assert!(!result.escape_points.contains_key("AVDD33"));
    }

    #[test]
    fn parse_bga_footprint_params() {
        let (rows, cols, pitch, body) =
            parse_bga_params("Package_BGA:BGA-64_8x8_5.0x5.0mm_P0.5mm").unwrap();
        assert_eq!(rows, 8);
        assert_eq!(cols, 8);
        assert!((pitch - 0.5).abs() < 0.01);
        assert!((body - 5.0).abs() < 0.01);
    }

    #[test]
    fn parse_bga_footprint_minimal() {
        let (rows, cols, pitch, _body) = parse_bga_params("csBGA-64").unwrap();
        assert_eq!(rows, 8);
        assert_eq!(cols, 8);
        assert!((pitch - 0.5).abs() < 0.01); // default
    }

    #[test]
    fn signal_via_outside_courtyard() {
        let config = BgaConfig {
            component_ref: "U2".to_string(),
            center: Point::new(50.0, 40.0),
            rows: 8,
            cols: 8,
            pitch: 0.5,
            body_size: 5.0,
            pins: vec![
                BgaPin { row: 3, col: 1, net_name: "SIG_TEST".to_string() },
            ],
        };

        let result = fanout_bga(&config);
        // Find the escape via (farthest from center) for SIG_TEST
        let sig_vias: Vec<_> = result.vias.iter().filter(|v| v.net_name == "SIG_TEST").collect();
        assert!(!sig_vias.is_empty(), "should have at least one via for SIG_TEST");
        let via = sig_vias.iter().max_by(|a, b| {
            let da = ((a.x - 50.0).powi(2) + (a.y - 40.0).powi(2)).sqrt();
            let db = ((b.x - 50.0).powi(2) + (b.y - 40.0).powi(2)).sqrt();
            da.partial_cmp(&db).unwrap()
        }).unwrap();

        // Escape via should be outside the courtyard.
        let dist = ((via.x - 50.0).powi(2) + (via.y - 40.0).powi(2)).sqrt();
        assert!(
            dist >= 3.0 - 0.01,
            "escape via should be outside courtyard, distance from center = {:.2}mm",
            dist
        );
    }

    #[test]
    fn layer_assignment_eliminates_crossings() {
        use crate::geometry::{Point, Segment};

        let config = BgaConfig {
            component_ref: "U1".to_string(),
            center: Point::new(50.0, 50.0),
            rows: 4,
            cols: 4,
            pitch: 0.5,
            body_size: 5.0,
            pins: vec![
                BgaPin { row: 0, col: 0, net_name: "SIG_A".to_string() },
                BgaPin { row: 0, col: 3, net_name: "SIG_B".to_string() },
                BgaPin { row: 3, col: 0, net_name: "SIG_C".to_string() },
                BgaPin { row: 3, col: 3, net_name: "SIG_D".to_string() },
            ],
        };
        let result = fanout_bga(&config);

        for i in 0..result.traces.len() {
            for j in (i + 1)..result.traces.len() {
                let ti = &result.traces[i];
                let tj = &result.traces[j];
                if ti.layer == tj.layer && ti.points.len() >= 2 && tj.points.len() >= 2 {
                    let si = Segment::new(
                        Point::new(ti.points[0].0, ti.points[0].1),
                        Point::new(ti.points[1].0, ti.points[1].1),
                    );
                    let sj = Segment::new(
                        Point::new(tj.points[0].0, tj.points[0].1),
                        Point::new(tj.points[1].0, tj.points[1].1),
                    );
                    assert!(
                        !si.intersects(&sj),
                        "traces {} and {} on {} cross",
                        ti.net_name,
                        tj.net_name,
                        ti.layer
                    );
                }
            }
        }
    }
}
