//! GND/power via placement after routing.

use crate::router::{ViaResult, RouteResult};

/// Place GND pad vias, stitching vias, and power via drops.
pub fn place_power_vias(
    _routes: &[RouteResult],
    _vias: &[ViaResult],
    _pad_positions: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8)>>,
    _gnd_plane_layer: &str,
    _power_plane_layer: &str,
) -> Vec<ViaResult> {
    Vec::new()
}
