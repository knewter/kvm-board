use serde::{Deserialize, Serialize};

use crate::ids::{PkgId, RefDes};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DensePackage {
    pub id: PkgId,
    pub component: RefDes,
    pub pad_count: usize,
    pub min_pitch_mm: f64,
    pub bbox: ((f64, f64), (f64, f64)),
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EscapeState {
    pub pkg_id: PkgId,
    pub pad_count: usize,
    pub feasible_escapes_per_pad: Vec<u8>,
}
