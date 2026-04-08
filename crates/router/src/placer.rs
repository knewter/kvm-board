//! Simulated annealing placer for PCB components.

use crate::geometry::Point;

/// Placement result for a single component.
#[derive(Debug, Clone)]
pub struct PlacedComponent {
    pub ref_: String,
    pub x: f64,
    pub y: f64,
    pub rotation: f64,
}

/// Run simulated annealing placement.
pub fn place_sa(
    _design: &designgraph::DesignGraph,
    _board_width: f64,
    _board_height: f64,
    _net_weights: &std::collections::HashMap<String, f64>,
) -> Vec<PlacedComponent> {
    Vec::new()
}
