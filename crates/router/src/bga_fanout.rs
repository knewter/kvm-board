//! BGA fanout: escape routing from BGA pads to vias outside the courtyard.
//!
//! For BGA components, each pad needs a short escape trace to a via just outside
//! the BGA body. GND pins get via-in-pad to In1.Cu, power pins get via-in-pad to
//! In2.Cu, and signal pins escape to a via outside the courtyard where the
//! general router can reach them.

use std::collections::{HashMap, HashSet};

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
    /// Via diameter for escape routing (from RoutingConfig).
    pub via_diameter: f64,
    /// Via drill for escape routing (from RoutingConfig).
    pub via_drill: f64,
    /// BGA via-in-pad diameter (POFV, from RoutingConfig).
    pub bga_vip_diameter: f64,
    /// BGA via-in-pad drill (POFV, from RoutingConfig).
    pub bga_vip_drill: f64,
    /// Net names that should be treated as Signal even if they match power/ground
    /// patterns. Used when a power net has external connections (ferrite beads,
    /// capacitors) that need escape routing from the BGA.
    pub override_signal_nets: HashSet<String>,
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

/// Classify a BGA pin's net considering external connections.
/// Power/ground nets that connect to external components (ferrite beads,
/// capacitors, etc.) need escape routing so the general router can reach
/// those external pads. When `has_external_pins` is true, nets that would
/// normally be Power or Ground are reclassified as Signal.
pub fn classify_net_with_context(net_name: &str, has_external_pins: bool) -> PinClass {
    let upper = net_name.to_uppercase();

    // Ground nets — ALWAYS ground, never reclassify. GND is a plane net.
    if upper == "GND" || upper == "AGND" || upper == "DGND" {
        return PinClass::Ground;
    }

    // Direct power rails — ALWAYS power, never reclassify. These are plane nets.
    let is_direct_power = upper.starts_with('+')
        || upper == "VBUS"
        || (upper.starts_with("V") && !upper.contains("FILT") && (
            upper.contains("1_2") || upper.contains("1.2")
            || upper.contains("2_5") || upper.contains("2.5")
            || upper.contains("3_3") || upper.contains("3.3")
        ));
    if is_direct_power {
        return PinClass::Power;
    }

    // Filtered/analog power nets (AVDD*_FILT, DVDD*) — reclassify as Signal
    // when they connect to external components (ferrite beads, filter caps).
    let is_power = upper.starts_with("VDD") || upper.starts_with("VCC")
        || upper.starts_with("AVDD") || upper.starts_with("DVDD")
        || upper.starts_with("V3_3") || upper.starts_with("V1_")
        || upper.starts_with("V2_") || upper.starts_with("V5");

    if is_power {
        if has_external_pins { return PinClass::Signal; }
        return PinClass::Power;
    }

    PinClass::Signal
}

/// Detect differential pairs from net name patterns.
/// Matches P/N suffixes: HDMID0P↔HDMID0N, CSI_D0P↔CSI_D0N, etc.
pub fn detect_diff_pairs(net_names: &[&str]) -> Vec<(String, String)> {
    let mut pairs = Vec::new();
    let mut used: HashSet<String> = HashSet::new();
    for &name in net_names {
        if used.contains(name) { continue; }
        let upper = name.to_uppercase();
        if upper.ends_with('P') {
            let base = &name[..name.len()-1];
            let partner = format!("{}N", base);
            if net_names.iter().any(|&n| n == partner) {
                pairs.push((name.to_string(), partner.clone()));
                used.insert(name.to_string());
                used.insert(partner);
            }
        }
    }
    pairs
}

/// Tracks cumulative escape via positions per direction.
/// Each via gets a unique offset, preventing clustering.
pub struct EscapeStagger {
    count: usize,
    step: f64,
}

impl EscapeStagger {
    pub fn new(via_diameter: f64, clearance: f64) -> Self {
        Self { count: 0, step: via_diameter + clearance }
    }

    pub fn next(&mut self) -> f64 {
        let offset = self.count as f64 * self.step;
        self.count += 1;
        offset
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

/// Check if two line segments are within clearance distance of each other.
/// Uses point-to-segment distance (KiCadRoutingTools collision.py approach).
fn segments_too_close(
    ax1: f64, ay1: f64, ax2: f64, ay2: f64,
    bx1: f64, by1: f64, bx2: f64, by2: f64,
    clearance: f64,
) -> bool {
    // Check endpoint-to-endpoint distances.
    for &(px, py) in &[(ax1, ay1), (ax2, ay2)] {
        for &(qx, qy) in &[(bx1, by1), (bx2, by2)] {
            if ((px - qx).powi(2) + (py - qy).powi(2)).sqrt() < clearance {
                return true;
            }
        }
    }
    // Check point-to-segment distances.
    let pts_segs = [
        ((ax1, ay1), (bx1, by1, bx2, by2)),
        ((ax2, ay2), (bx1, by1, bx2, by2)),
        ((bx1, by1), (ax1, ay1, ax2, ay2)),
        ((bx2, by2), (ax1, ay1, ax2, ay2)),
    ];
    for &((px, py), (sx, sy, ex, ey)) in &pts_segs {
        let dx = ex - sx;
        let dy = ey - sy;
        let len2 = dx * dx + dy * dy;
        let t = if len2 < 1e-12 { 0.0 } else { ((px - sx) * dx + (py - sy) * dy) / len2 };
        let t = t.clamp(0.0, 1.0);
        let cx = sx + t * dx;
        let cy = sy + t * dy;
        if ((px - cx).powi(2) + (py - cy).powi(2)).sqrt() < clearance {
            return true;
        }
    }
    // Check for actual intersection (crossing).
    let cross = |ox: f64, oy: f64, ax: f64, ay: f64, bx: f64, by: f64| -> f64 {
        (ax - ox) * (by - oy) - (ay - oy) * (bx - ox)
    };
    let d1 = cross(bx1, by1, bx2, by2, ax1, ay1);
    let d2 = cross(bx1, by1, bx2, by2, ax2, ay2);
    let d3 = cross(ax1, ay1, ax2, ay2, bx1, by1);
    let d4 = cross(ax1, ay1, ax2, ay2, bx2, by2);
    if (d1 > 0.0 && d2 < 0.0 || d1 < 0.0 && d2 > 0.0)
        && (d3 > 0.0 && d4 < 0.0 || d3 < 0.0 && d4 > 0.0) {
        return true;
    }
    false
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
/// Industry-standard 45-degree channel routing (per TI SPRABB3):
/// - Outer 2 rows: escape directly outward on F.Cu (trace between pads)
/// - Inner rows: 45° stub from pad to channel center, manhattan along channel,
///   then straight to escape via outside courtyard
/// - Layer assignment via 2-coloring prevents same-layer crossings
/// - Via-in-pad at 0.2mm/0.1mm fits within 0.5mm pitch channels
pub fn fanout_bga(config: &BgaConfig) -> BgaFanoutResult {
    let mut traces = Vec::new();
    let mut vias = Vec::new();
    let mut escape_points: HashMap<String, Vec<Point>> = HashMap::new();
    let mut pad_via_positions: Vec<Point> = Vec::new();

    let courtyard_radius = config.body_size / 2.0 + 0.5;
    // JLCPCB 6-layer capabilities: 0.09mm min trace/clearance.
    // Use 0.1mm for safety margin.
    let trace_width = 0.1;
    // Via-in-pad: from config (POFV at JLCPCB).
    // Must fit inside BGA pad (pitch * 0.7 max).
    let vip_diameter = config.bga_vip_diameter;
    let vip_drill = config.bga_vip_drill;
    // Margin beyond courtyard for escape via placement.
    let escape_margin = 0.5;

    // First pass: handle GND/power pins (via-in-pad, no traces)
    for pin in &config.pins {
        let pad = pad_position(config, pin.row, pin.col);
        let has_ext = config.override_signal_nets.contains(&pin.net_name);
        let class = classify_net_with_context(&pin.net_name, has_ext);
        match class {
            PinClass::Ground => {
                // GND via-in-pad: 0.3mm pad fits inside 0.35mm BGA pad.
                vias.push(ViaResult {
                    net_name: pin.net_name.clone(),
                    x: pad.x, y: pad.y,
                    diameter: vip_diameter, drill: vip_drill,
                    layers: ("F.Cu".to_string(), "In2.Cu".to_string()),
                });
                pad_via_positions.push(pad);
            }
            PinClass::Power => {
                vias.push(ViaResult {
                    net_name: pin.net_name.clone(),
                    x: pad.x, y: pad.y,
                    diameter: vip_diameter, drill: vip_drill,
                    layers: ("F.Cu".to_string(), "In3.Cu".to_string()),
                });
                pad_via_positions.push(pad);
            }
            PinClass::Signal => {} // handled below
        }
    }

    // Collect all pad positions for clearance checking.
    let all_pad_positions: Vec<Point> = config.pins.iter()
        .map(|pin| pad_position(config, pin.row, pin.col))
        .collect();

    // Build signal escape routes with 45-degree channel routing.
    struct ChannelEscape {
        net_name: String,
        pad: Point,
        row: usize,
        col: usize,
        dir: (f64, f64),
        /// Is this pin on the outer 2 rows/cols (can escape directly)?
        is_edge: bool,
        /// Channel center position (perpendicular to escape direction).
        channel_pos: f64,
        /// Escape trace path: pad → [45° stub →] channel → exit point.
        path: Vec<(f64, f64)>,
        /// Final escape via position outside courtyard.
        via_pos: Point,
    }

    let half_pitch = config.pitch / 2.0;
    let mut escapes: Vec<ChannelEscape> = Vec::new();

    // Cumulative stagger trackers — one per escape direction.
    let escape_via_diameter = config.via_diameter;
    let mut stagger_up = EscapeStagger::new(escape_via_diameter, 0.1);
    let mut stagger_down = EscapeStagger::new(escape_via_diameter, 0.1);
    let mut stagger_left = EscapeStagger::new(escape_via_diameter, 0.1);
    let mut stagger_right = EscapeStagger::new(escape_via_diameter, 0.1);

    for pin in &config.pins {
        let has_ext = config.override_signal_nets.contains(&pin.net_name);
        if classify_net_with_context(&pin.net_name, has_ext) != PinClass::Signal {
            continue;
        }
        let pad = pad_position(config, pin.row, pin.col);
        let (dx, dy) = escape_direction(pin.row, pin.col, config.rows, config.cols);

        // Edge pin = outermost row/col ONLY (ring 0). These escape on F.Cu.
        // Second ring (ring 1) and deeper escape on inner layers to avoid
        // crowding F.Cu with adjacent parallel traces at 0.5mm pitch.
        let is_edge = if dy != 0.0 {
            pin.row == 0 || pin.row == config.rows - 1
        } else {
            pin.col == 0 || pin.col == config.cols - 1
        };

        // Perpendicular key for spread and jog calculations.
        let perp_key = if dx.abs() > 0.5 { pin.row } else { pin.col };

        // Escape via position: project from pad outward through courtyard.
        // Cumulative stagger gives each via a unique offset per direction.
        let stagger = match (dx.signum() as i32, dy.signum() as i32) {
            (0, -1) => stagger_up.next(),
            (0, 1) => stagger_down.next(),
            (-1, 0) => stagger_left.next(),
            (1, 0) => stagger_right.next(),
            _ => {
                // For diagonal escapes, use the dominant direction
                if dx.abs() > dy.abs() {
                    if dx > 0.0 { stagger_right.next() } else { stagger_left.next() }
                } else {
                    if dy > 0.0 { stagger_down.next() } else { stagger_up.next() }
                }
            }
        };
        let escape_dist = courtyard_radius + escape_margin + stagger;

        // Project via position along escape direction from PAD (not center).
        // Add a small perpendicular offset based on position to spread vias
        // and prevent adjacent vias from overlapping.
        let spread = (perp_key as f64 - (config.rows as f64 / 2.0)) * 0.1; // ±0.3mm spread
        let (perp_x, perp_y) = (-dy, dx);
        let via_x = pad.x + dx * escape_dist + perp_x * spread;
        let via_y = pad.y + dy * escape_dist + perp_y * spread;

        // Build escape path.
        let path = if is_edge {
            // Edge pin: straight escape from pad to via.
            // No need to jog — trace runs between adjacent pads with pitch/2 clearance.
            vec![(pad.x, pad.y), (via_x, via_y)]
        } else {
            // Inner pin: 45° stub to channel center, then straight to via.
            // Channel center is at pitch/2 offset perpendicular to escape direction.
            // Alternating direction based on position to spread traces evenly.
            let perp_key = if dx.abs() > 0.5 { pin.row } else { pin.col };
            let jog_sign = if perp_key % 2 == 0 { 1.0 } else { -1.0 };

            // Perpendicular direction: rotate escape direction 90°.
            let (perp_x, perp_y) = (-dy, dx);
            let jog_offset = jog_sign * half_pitch;

            // 45° stub: move equal distance in escape direction and perpendicular.
            // stub_len = |jog_offset| to maintain 45° angle.
            let stub_len = jog_offset.abs();
            let stub_x = pad.x + dx * stub_len + perp_x * jog_offset;
            let stub_y = pad.y + dy * stub_len + perp_y * jog_offset;

            // From stub end, go straight in escape direction to via.
            // The via X/Y is adjusted to align with the channel.
            let aligned_via_x = if dx.abs() > 0.5 {
                via_x  // horizontal escape: via X stays at escape distance
            } else {
                stub_x // vertical escape: via X aligns with channel
            };
            let aligned_via_y = if dy.abs() > 0.5 {
                via_y  // vertical escape: via Y stays at escape distance
            } else {
                stub_y // horizontal escape: via Y aligns with channel
            };

            vec![
                (pad.x, pad.y),
                (stub_x, stub_y),
                (aligned_via_x, aligned_via_y),
            ]
        };

        // Channel position for sorting (perpendicular coordinate).
        let channel_pos = if dx.abs() > 0.5 {
            pad.y + if !is_edge { (if pin.row % 2 == 0 { 1.0 } else { -1.0 }) * half_pitch } else { 0.0 }
        } else {
            pad.x + if !is_edge { (if pin.col % 2 == 0 { 1.0 } else { -1.0 }) * half_pitch } else { 0.0 }
        };

        escapes.push(ChannelEscape {
            net_name: pin.net_name.clone(),
            pad,
            row: pin.row, col: pin.col,
            dir: (dx, dy), is_edge, channel_pos,
            path,
            via_pos: Point::new(via_x, via_y),
        });
    }

    // KiCadRoutingTools-style greedy collision-aware layer assignment:
    // 1. Edge pads → F.Cu (direct escape, no collision possible)
    // 2. Inner pads → greedy: for each route, pick the first layer where
    //    no existing route's segments are within clearance distance.
    // 3. Check actual segment-to-segment distance, not just crossing.
    // TODO: signal_layers should come from BgaConfig/RoutingConfig rather than
    // being hardcoded. Acceptable for now since BGA fanout is board-specific and
    // this 4-layer signal set is unlikely to change for this design.
    let signal_layers = ["F.Cu", "In1.Cu", "In4.Cu", "B.Cu"];
    let min_spacing = trace_width + 0.15; // trace_width + clearance

    // Assign layers greedily: for each escape, find a layer where none of the
    // already-assigned escapes on that layer have segments within min_spacing.
    let mut assigned_layers: Vec<usize> = vec![0; escapes.len()];

    // Build net-name to preferred-layer-index map from the signal_layers array.
    // The general router's config.layer_prefs uses signal layer indices (0-3).
    // We need the same mapping here so fanout and general router agree.
    // This is passed in via the config but fanout doesn't have RoutingConfig access,
    // so we pattern-match the same way. TODO: pass layer_prefs through BgaConfig.

    for i in 0..escapes.len() {
        if escapes[i].is_edge {
            assigned_layers[i] = 0; // F.Cu for edge pins
            continue;
        }
        // If this net has a config-driven preferred layer, use it directly.
        // This aligns the fanout with the general router's layer preferences,
        // so the escape trace is on the same layer the general router will use.
        // Fall back to greedy collision-aware assignment if no preference.
        let mut best_layer = 1usize; // default to In1.Cu
        // TODO: pass config.layer_prefs through to fanout properly.
        // For now, we look at the net name suffix as a proxy.
        // P-side diff pairs: prefer layers 0 or 2 (matching config diff_pairs)
        // N-side diff pairs: prefer layers 1 or 3
        let net = &escapes[i].net_name;
        let config_preferred: Option<usize> = if net.ends_with("P") || net.ends_with("CP") || net == "DDC_SCL" || net == "I2C_SCL" {
            if net.starts_with("CSI_") { Some(2) } else { Some(0) }
        } else if net.ends_with("N") || net.ends_with("CN") || net == "DDC_SDA" || net == "I2C_SDA" {
            if net.starts_with("CSI_") { Some(3) } else { Some(1) }
        } else {
            None
        };
        if let Some(pref) = config_preferred {
            best_layer = pref;
            // Skip greedy search — use preferred layer directly
            assigned_layers[i] = best_layer;
            continue;
        }
        'layer_search: for candidate in 1..signal_layers.len() {
            // Check if any already-assigned route on this layer conflicts.
            let mut conflict = false;
            for j in 0..i {
                if assigned_layers[j] != candidate { continue; }
                // Check segment-to-segment distance between routes i and j.
                let pi = &escapes[i].path;
                let pj = &escapes[j].path;
                for si in 0..pi.len().saturating_sub(1) {
                    for sj in 0..pj.len().saturating_sub(1) {
                        if segments_too_close(
                            pi[si].0, pi[si].1, pi[si+1].0, pi[si+1].1,
                            pj[sj].0, pj[sj].1, pj[sj+1].0, pj[sj+1].1,
                            min_spacing,
                        ) {
                            conflict = true;
                            break;
                        }
                    }
                    if conflict { break; }
                }
                if conflict { break; }
            }
            if !conflict {
                best_layer = candidate;
                break 'layer_search;
            }
        }
        assigned_layers[i] = best_layer;
    }

    for (i, esc) in escapes.iter().enumerate() {
        let escape_layer = signal_layers[assigned_layers[i] % signal_layers.len()];

        // Via-in-pad at pad center for ALL signal pins.
        // The 0.3mm via pad fits inside the 0.35mm BGA pad.
        // Edge pins on F.Cu don't strictly need it, but it provides the
        // connection point for inner-layer routing by the general router.
        vias.push(ViaResult {
            net_name: esc.net_name.clone(),
            x: esc.pad.x, y: esc.pad.y,
            diameter: vip_diameter, drill: vip_drill,
            layers: ("F.Cu".to_string(), "B.Cu".to_string()),
        });
        pad_via_positions.push(esc.pad);

        // Escape trace on the assigned layer from pad to courtyard boundary.
        traces.push(RouteResult {
            net_name: esc.net_name.clone(),
            points: esc.path.clone(),
            layer: escape_layer.to_string(),
            width: trace_width,
        });

        // The escape point IS the end of the trace path (courtyard boundary).
        // The general router picks up from here. No additional escape via needed
        // because via-in-pad already connects all layers.
        let last = esc.path.last().unwrap();
        let via_pt = Point::new(last.0, last.1);
        escape_points
            .entry(esc.net_name.clone())
            .or_default()
            .push(via_pt);
    }

    let edge_count = escapes.iter().filter(|e| e.is_edge).count();
    let inner_count = escapes.len() - edge_count;
    eprintln!("    {} escape traces ({} edge direct, {} inner 45° channel)",
        escapes.len(), edge_count, inner_count);

    BgaFanoutResult { traces, vias, escape_points, pad_via_positions }
}

/// Detect BGA components in a DesignGraph and run fanout for each one.
///
/// Returns the combined fanout result across all BGA components.
/// A component is considered a BGA if its footprint contains "BGA".
pub fn detect_and_fanout_bgas(design: &DesignGraph, routing_config: &crate::router::RoutingConfig) -> BgaFanoutResult {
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

        // For each BGA pin's net, check if it has connections to components
        // OTHER than this BGA. If so, power/ground nets need escape routing
        // (e.g. AVDD33_FILT connects to ferrite beads and capacitors).
        let mut override_signal_nets: HashSet<String> = HashSet::new();
        for pin in &bga_pins {
            let net_name = &pin.net_name;
            let has_external = design.nets.iter()
                .find(|n| n.name == *net_name)
                .map_or(false, |net| {
                    net.pins.iter().any(|pin_ref| {
                        // pin_ref format: "subcircuit.COMP.pin" or "COMP.pin"
                        // Check if any pin belongs to a different component
                        !pin_ref.contains(&format!(".{}.", component.ref_))
                            && !pin_ref.starts_with(&format!("{}.", component.ref_))
                    })
                });
            if has_external {
                // Only add to overrides if it would normally be classified as non-Signal
                let class = classify_net(net_name);
                if class != PinClass::Signal {
                    eprintln!("    {} has external connections, reclassifying as Signal", net_name);
                    override_signal_nets.insert(net_name.clone());
                }
            }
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
            via_diameter: routing_config.via_diameter,
            via_drill: routing_config.via_drill,
            bga_vip_diameter: routing_config.bga_vip_diameter,
            bga_vip_drill: routing_config.bga_vip_drill,
            override_signal_nets,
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
            via_diameter: 0.4,
            via_drill: 0.2,
            bga_vip_diameter: 0.3,
            bga_vip_drill: 0.2,
            override_signal_nets: HashSet::new(),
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
            via_diameter: 0.4,
            via_drill: 0.2,
            bga_vip_diameter: 0.3,
            bga_vip_drill: 0.2,
            override_signal_nets: HashSet::new(),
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

        // GND via should go to GND plane (In2.Cu for 6-layer).
        let gnd_via = result.vias.iter().find(|v| v.net_name == "GND").unwrap();
        assert_eq!(gnd_via.layers.1, "In2.Cu");

        // Power via should go to power plane (In3.Cu for 6-layer).
        let pwr_via = result.vias.iter().find(|v| v.net_name == "AVDD33").unwrap();
        assert_eq!(pwr_via.layers.1, "In3.Cu");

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
            via_diameter: 0.4,
            via_drill: 0.2,
            bga_vip_diameter: 0.3,
            bga_vip_drill: 0.2,
            override_signal_nets: HashSet::new(),
            pins: vec![
                BgaPin { row: 3, col: 1, net_name: "SIG_TEST".to_string() },
            ],
        };

        let result = fanout_bga(&config);
        // Via-in-pad at pad center + escape point at courtyard boundary.
        let sig_vias: Vec<_> = result.vias.iter().filter(|v| v.net_name == "SIG_TEST").collect();
        assert!(!sig_vias.is_empty(), "should have via-in-pad for SIG_TEST");

        // Escape point should be outside the courtyard.
        let escape_pts = result.escape_points.get("SIG_TEST").unwrap();
        assert!(!escape_pts.is_empty(), "should have escape point for SIG_TEST");
        let ep = &escape_pts[0];
        let dist = ((ep.x - 50.0).powi(2) + (ep.y - 40.0).powi(2)).sqrt();
        assert!(
            dist >= 3.0 - 0.01,
            "escape point should be outside courtyard, distance from center = {:.2}mm",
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
            via_diameter: 0.4,
            via_drill: 0.2,
            bga_vip_diameter: 0.3,
            bga_vip_drill: 0.2,
            override_signal_nets: HashSet::new(),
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

    #[test]
    fn avdd_filt_with_external_pins_is_signal() {
        assert_eq!(classify_net_with_context("AVDD33_FILT", true), PinClass::Signal);
        assert_eq!(classify_net_with_context("AVDD33_FILT", false), PinClass::Power);
        assert_eq!(classify_net_with_context("+3V3", false), PinClass::Power);
        assert_eq!(classify_net_with_context("+3V3", true), PinClass::Power); // direct rail never reclassified
        assert_eq!(classify_net_with_context("GND", false), PinClass::Ground);
        assert_eq!(classify_net_with_context("GND", true), PinClass::Ground); // GND never reclassified
        assert_eq!(classify_net_with_context("HDMID0P", false), PinClass::Signal);
        assert_eq!(classify_net_with_context("HDMID0P", true), PinClass::Signal);
    }

    #[test]
    fn detects_diff_pairs_by_name() {
        let nets = vec![
            "HDMID0P", "HDMID0N", "HDMID1P", "HDMID1N",
            "CSI_D0P", "CSI_D0N", "CEC", "DDC_SDA",
        ];
        let pairs = detect_diff_pairs(&nets);
        assert_eq!(pairs.len(), 3);
        assert!(pairs.iter().any(|(p, n)| p == "HDMID0P" && n == "HDMID0N"));
        assert!(pairs.iter().any(|(p, n)| p == "CSI_D0P" && n == "CSI_D0N"));
    }

    #[test]
    fn cumulative_stagger_unique_positions() {
        let mut stagger = EscapeStagger::new(0.45, 0.1);
        let positions: Vec<f64> = (0..6).map(|_| stagger.next()).collect();
        for i in 1..positions.len() {
            let gap = (positions[i] - positions[i-1]).abs();
            assert!(gap >= 0.54, "gap too small: {}", gap);
        }
        // First position should be 0
        assert!((positions[0]).abs() < 0.01);
    }
}
