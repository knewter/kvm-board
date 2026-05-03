#![allow(dead_code)]

use pcb_router::geometry::{CostModel, Stackup};

/// 4-layer synthetic stackup matching the old default_4layer() shape.
/// Used by tests that previously called default_4layer.
/// Layers: F.Cu=0, In1.Cu=1, In2.Cu=2, B.Cu=3.
pub fn synthetic_4layer_stackup() -> Stackup {
    Stackup::synthetic_4layer()
}

pub fn synthetic_4layer_cost_model() -> CostModel {
    CostModel::from_stackup(&Stackup::synthetic_4layer())
}
