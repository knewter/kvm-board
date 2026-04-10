#[derive(Debug, Clone)]
pub struct Component {
    pub ref_name: String,
    pub width: f64,   // mm
    pub height: f64,  // mm
    pub fixed: bool,
}

#[derive(Debug, Clone)]
pub struct PinInfo {
    pub comp_idx: usize,
    pub offset_x: f64,  // mm from comp center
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
