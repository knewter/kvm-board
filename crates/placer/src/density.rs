use crate::types::Rect;

/// Tent-function density grid for ePlace-style spreading.
///
/// Each component's area is spread across grid bins using a triangular (tent)
/// basis function. The gradient pushes components away from over-dense regions.
#[derive(Debug, Clone)]
pub struct DensityGrid {
    pub bins_x: usize,
    pub bins_y: usize,
    pub bin_size: f64,       // µm
    pub grid: Vec<Vec<f64>>, // [bins_y][bins_x] — density in [0, 1+]
    pub target: f64,
}

impl DensityGrid {
    /// Create a new density grid covering the board area.
    ///
    /// `board_w_um`, `board_h_um`: board dimensions in µm.
    /// `bin_size_um`: grid cell size in µm.
    /// `target`: target density fraction (e.g. 0.5).
    pub fn new(board_w_um: f64, board_h_um: f64, bin_size_um: f64, target: f64) -> Self {
        let bins_x = (board_w_um / bin_size_um).ceil() as usize;
        let bins_y = (board_h_um / bin_size_um).ceil() as usize;
        let grid = vec![vec![0.0f64; bins_x]; bins_y];
        DensityGrid {
            bins_x,
            bins_y,
            bin_size: bin_size_um,
            grid,
            target,
        }
    }

    /// Reset all bins to zero.
    pub fn reset(&mut self) {
        for row in &mut self.grid {
            for cell in row.iter_mut() {
                *cell = 0.0;
            }
        }
    }

    /// Mark exclusion zones at 100% density so components are pushed away.
    pub fn fill_exclusion_zones(&mut self, zones: &[Rect]) {
        for zone in zones {
            // zone coordinates in µm
            let x_min = zone.x;
            let y_min = zone.y;
            let x_max = zone.x + zone.w;
            let y_max = zone.y + zone.h;

            let kmin = ((x_min / self.bin_size).floor() as isize).max(0) as usize;
            let kmax = ((x_max / self.bin_size).ceil() as usize).min(self.bins_x);
            let jmin = ((y_min / self.bin_size).floor() as isize).max(0) as usize;
            let jmax = ((y_max / self.bin_size).ceil() as usize).min(self.bins_y);

            for j in jmin..jmax {
                for k in kmin..kmax {
                    self.grid[j][k] = 1.0;
                }
            }
        }
    }

    /// Compute total overflow: sum of max(0, density - target) over all bins,
    /// divided by total number of bins times target.
    pub fn overflow(&self) -> f64 {
        let mut excess = 0.0f64;
        let mut total_target = 0.0f64;
        for row in &self.grid {
            for &d in row {
                let over = (d - self.target).max(0.0);
                excess += over;
                total_target += self.target;
            }
        }
        if total_target > 0.0 {
            excess / total_target
        } else {
            0.0
        }
    }

    /// Get bin center x-coordinate for column k.
    #[inline]
    pub fn bin_center_x(&self, k: usize) -> f64 {
        (k as f64 + 0.5) * self.bin_size
    }

    /// Get bin center y-coordinate for row j.
    #[inline]
    pub fn bin_center_y(&self, j: usize) -> f64 {
        (j as f64 + 0.5) * self.bin_size
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn grid_dimensions() {
        let g = DensityGrid::new(10000.0, 8000.0, 1000.0, 0.5);
        assert_eq!(g.bins_x, 10);
        assert_eq!(g.bins_y, 8);
        assert!((g.bin_size - 1000.0).abs() < 1e-9);
    }

    #[test]
    fn exclusion_zone_fills_bins() {
        let mut g = DensityGrid::new(10000.0, 10000.0, 1000.0, 0.5);
        let zone = Rect {
            x: 2000.0,
            y: 3000.0,
            w: 3000.0,
            h: 2000.0,
        };
        g.fill_exclusion_zones(&[zone]);

        // Bins (2,3), (2,4), (3,3), (3,4), (4,3), (4,4) should be 1.0
        assert!((g.grid[3][2] - 1.0).abs() < 1e-9);
        assert!((g.grid[4][4] - 1.0).abs() < 1e-9);
        // Outside should be 0
        assert!((g.grid[0][0]).abs() < 1e-9);
    }

    #[test]
    fn overflow_empty_grid_is_zero() {
        let g = DensityGrid::new(5000.0, 5000.0, 1000.0, 0.5);
        assert!((g.overflow()).abs() < 1e-9);
    }

    #[test]
    fn overflow_full_grid() {
        let mut g = DensityGrid::new(2000.0, 2000.0, 1000.0, 0.5);
        // Fill all bins to 1.0
        for row in &mut g.grid {
            for cell in row.iter_mut() {
                *cell = 1.0;
            }
        }
        // Each bin has excess 0.5, total excess = 4 * 0.5 = 2.0
        // total target = 4 * 0.5 = 2.0, overflow = 1.0
        assert!((g.overflow() - 1.0).abs() < 1e-9);
    }
}
