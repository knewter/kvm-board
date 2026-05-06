#[derive(Debug, Clone)]
pub struct PlacerConfig {
    pub max_iterations: usize,
    pub gamma_step: usize,
    pub target_density: f64,
    pub density_bin_size: f64, // mm
    pub density_weight: f64,
    pub near_weight: f64,
    /// Weight for minimizing the movable component outline. Default 0 keeps
    /// the historical behavior; shrink/compaction sweeps can turn it on.
    pub board_area_pressure: f64,
    pub lr_scale: f64,
    pub momentum: f64,
    pub seed: u64,
}

impl Default for PlacerConfig {
    fn default() -> Self {
        PlacerConfig {
            max_iterations: 2000,
            gamma_step: 400,
            target_density: 0.5,
            density_bin_size: 1.0,
            density_weight: 2.0,
            near_weight: 1.0,
            board_area_pressure: 0.0,
            lr_scale: 1.0,
            momentum: 0.9,
            seed: 42,
        }
    }
}
