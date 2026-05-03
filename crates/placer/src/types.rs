#[derive(Debug, Clone)]
pub struct Component {
    pub ref_name: String,
    pub width: f64,  // mm
    pub height: f64, // mm
    pub fixed: bool,
}

#[derive(Debug, Clone)]
pub struct PinInfo {
    pub comp_idx: usize,
    pub offset_x: f64, // mm from comp center
    pub offset_y: f64,
}

#[derive(Debug, Clone)]
pub struct NetPins {
    pub name: String,
    pub pins: Vec<PinInfo>,
}

#[derive(Debug, Clone, Default)]
pub struct Netlist {
    pub nets: Vec<NetPins>,
}

#[derive(Debug, Clone, Copy)]
pub struct Rect {
    pub x: f64,
    pub y: f64,
    pub w: f64,
    pub h: f64,
}

#[derive(Debug, Clone)]
pub struct PlacerInput {
    pub board_width: f64,
    pub board_height: f64,
    pub components: Vec<Component>,
    pub netlist: Netlist,
    pub near_pairs: Vec<(usize, usize, f64)>,
    pub module_pairs: Vec<(usize, usize, f64)>,
    pub exclusion_zones: Vec<Rect>,
    pub bga_indices: Vec<usize>,
    pub bga_radii: Vec<f64>,
    pub initial_positions: Option<Vec<(f64, f64)>>,
    pub net_weights: Option<Vec<f64>>,
    /// Optional per-component rotation in degrees. The placer applies
    /// these when computing pin world positions (via rotation feedback
    /// from a previous round). Components not in the map keep
    /// rotation 0°. Edge connectors with constrained rotations have
    /// their hint set here too — the placer treats it as a fixed
    /// rotation for HPWL purposes.
    pub rotation_hints: std::collections::HashMap<usize, f64>,
    /// Optional routing-failure heatmap from a prior round, in 1mm
    /// bins matching the board dimensions. Each cell is a non-negative
    /// pressure value: high values mean routes failed in that bin in
    /// the previous round. The placer adds this to RUDY congestion in
    /// `place_with_inflation`, causing components in failure hotspots
    /// to be inflated and repelled from the area on the next placement
    /// pass. Shape: `[bins_y][bins_x]` where bins = ceil(dim / 1.0).
    /// `None` (or empty) on the first round and on `pipeline:zero`
    /// where there's no prior round to feed back from.
    pub routing_failure_heatmap: Option<Vec<Vec<f64>>>,
}

#[derive(Debug, Clone)]
pub struct PlacerDiagnostics {
    pub iterations: usize,
    pub final_wl: f64,
    pub final_overflow: f64,
    pub final_loss: f64,
}

#[derive(Debug, Clone)]
pub struct PlacerOutput {
    pub positions: Vec<(f64, f64)>,
    pub rotations: Vec<f64>,
    pub diagnostics: PlacerDiagnostics,
}

/// Compute a pin's world position taking into account the owning
/// component's rotation hint (if any). Used everywhere we need a
/// consistent pin world coordinate — RUDY, L-shape global router, SA
/// HPWL, and (via PinArrays::build_with_rotations) the analytical
/// placer's gradient. Mirrors the post-placement geometry that the
/// finalize step bakes into the PCB.
pub fn pin_world(input: &PlacerInput, positions: &[(f64, f64)], pin: &PinInfo) -> (f64, f64) {
    let (cx, cy) = positions[pin.comp_idx];
    let rot_deg = input
        .rotation_hints
        .get(&pin.comp_idx)
        .copied()
        .unwrap_or(0.0);
    if rot_deg.abs() < 1e-9 {
        return (cx + pin.offset_x, cy + pin.offset_y);
    }
    let r = rot_deg.to_radians();
    let c = r.cos();
    let s = r.sin();
    let rx = pin.offset_x * c - pin.offset_y * s;
    let ry = pin.offset_x * s + pin.offset_y * c;
    (cx + rx, cy + ry)
}
