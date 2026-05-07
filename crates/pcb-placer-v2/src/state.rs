use pcb_world::{NetId, RefDes, object::PadShape};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PadOffset {
    pub name: String,
    pub dx: f64,
    pub dy: f64,
    pub shape: PadShape,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ComponentState {
    pub ref_des: RefDes,
    pub footprint_id: String,
    pub x: f64,
    pub y: f64,
    pub theta: f64, // radians, continuous
    pub layer: String,
    pub rotation_free: bool, // if false, theta is held fixed during optimization
    pub mass: f64,
    pub pad_offsets: Vec<PadOffset>,
    pub courtyard: Vec<(f64, f64)>,
}

impl ComponentState {
    /// World position of the pad at `pad_idx`, accounting for component rotation.
    pub fn pad_world_position(&self, pad_idx: usize) -> (f64, f64) {
        let off = &self.pad_offsets[pad_idx];
        let (s, c) = self.theta.sin_cos();
        let dx = c * off.dx - s * off.dy;
        let dy = s * off.dx + c * off.dy;
        (self.x + dx, self.y + dy)
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PinRef {
    pub component_idx: usize,
    pub pad_idx: usize,
}

#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct PlaceState {
    pub components: Vec<ComponentState>,
    pub nets: Vec<(NetId, Vec<PinRef>)>,
}

impl PlaceState {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn add_component(&mut self, c: ComponentState) -> usize {
        let idx = self.components.len();
        self.components.push(c);
        idx
    }

    pub fn add_net(&mut self, net: NetId, pins: Vec<PinRef>) {
        self.nets.push((net, pins));
    }

    pub fn pin_world_position(&self, pin: &PinRef) -> (f64, f64) {
        self.components[pin.component_idx].pad_world_position(pin.pad_idx)
    }

    pub fn len_components(&self) -> usize {
        self.components.len()
    }

    pub fn len_nets(&self) -> usize {
        self.nets.len()
    }
}
