use crate::cost::{CostFn, GradientVec};
use crate::PlaceState;

/// CPU electrostatic-density cost (RePlAce-flavored). Each component contributes a
/// Gaussian-smoothed mass into a 2D density grid; overflow above target density is
/// penalized quadratically.
pub struct DensityCost {
    pub origin: (f64, f64),
    pub size: (f64, f64),
    pub pitch_mm: f64,
    pub target_density: f64,
    pub width: usize,
    pub height: usize,
}

/// Compute the true (rotation-invariant) area of a polygon via the shoelace formula.
/// The polygon is given as a slice of (x, y) pairs in local (unrotated) coordinates.
fn polygon_area_shoelace(poly: &[(f64, f64)]) -> f64 {
    if poly.len() < 3 {
        return 0.0;
    }
    let mut a = 0.0_f64;
    for i in 0..poly.len() {
        let (x0, y0) = poly[i];
        let (x1, y1) = poly[(i + 1) % poly.len()];
        a += x0 * y1 - x1 * y0;
    }
    (a / 2.0).abs()
}

impl DensityCost {
    pub fn new(origin: (f64, f64), size: (f64, f64), pitch_mm: f64, target_density: f64) -> Self {
        let width = (size.0 / pitch_mm).ceil() as usize;
        let height = (size.1 / pitch_mm).ceil() as usize;
        Self { origin, size, pitch_mm, target_density, width, height }
    }

    fn rasterize(&self, state: &PlaceState) -> Vec<f64> {
        let mut grid = vec![0.0; self.width * self.height];
        for c in &state.components {
            // Project courtyard through component rotation, take its
            // axis-aligned bbox, and splat mass uniformly over the bbox cells.
            // This makes rasterized density θ-dependent for non-square courtyards.
            let (cx, cy) = (c.x, c.y);
            let (s, co) = c.theta.sin_cos();
            let mut min_x = f64::INFINITY;
            let mut max_x = f64::NEG_INFINITY;
            let mut min_y = f64::INFINITY;
            let mut max_y = f64::NEG_INFINITY;
            for &(px, py) in &c.courtyard {
                let wx = cx + co * px - s * py;
                let wy = cy + s * px + co * py;
                if wx < min_x { min_x = wx; }
                if wx > max_x { max_x = wx; }
                if wy < min_y { min_y = wy; }
                if wy > max_y { max_y = wy; }
            }
            // Rotation-invariant true area via shoelace on the UNROTATED courtyard.
            // This prevents mass from swelling non-monotonically with θ (e.g. a
            // 10×2 rect's AABB area grows 3.6× at θ=π/4 — false anti-rotation bias).
            // The rotated AABB computed above is kept solely for cell-coverage selection.
            let true_area = if c.courtyard.is_empty() {
                self.pitch_mm * self.pitch_mm
            } else {
                polygon_area_shoelace(&c.courtyard).max(self.pitch_mm * self.pitch_mm)
            };
            let mass = c.mass * true_area;
            // For empty courtyards, splat at the component centroid (a single cell).
            if c.courtyard.is_empty() {
                let gx = ((cx - self.origin.0) / self.pitch_mm).floor() as i32;
                let gy = ((cy - self.origin.1) / self.pitch_mm).floor() as i32;
                if gx >= 0 && gy >= 0 && gx < self.width as i32 && gy < self.height as i32 {
                    grid[gy as usize * self.width + gx as usize] += mass;
                }
                continue;
            }
            // Cell count covered by the axis-aligned bbox.
            let gx_min = ((min_x - self.origin.0) / self.pitch_mm).floor() as i32;
            let gy_min = ((min_y - self.origin.1) / self.pitch_mm).floor() as i32;
            let gx_max = ((max_x - self.origin.0) / self.pitch_mm).ceil() as i32;
            let gy_max = ((max_y - self.origin.1) / self.pitch_mm).ceil() as i32;
            let cells = ((gx_max - gx_min).max(1) * (gy_max - gy_min).max(1)) as f64;
            let per_cell = mass / cells;
            for gy in gy_min..gy_max {
                if gy < 0 || gy >= self.height as i32 {
                    continue;
                }
                for gx in gx_min..gx_max {
                    if gx < 0 || gx >= self.width as i32 {
                        continue;
                    }
                    grid[gy as usize * self.width + gx as usize] += per_cell;
                }
            }
        }
        grid
    }
}

impl CostFn for DensityCost {
    fn energy(&self, state: &PlaceState) -> f64 {
        let grid = self.rasterize(state);
        let target = self.target_density * self.pitch_mm * self.pitch_mm;
        grid.iter()
            .map(|d| {
                let over = (d - target).max(0.0);
                over * over
            })
            .sum()
    }

    fn gradient(&self, state: &PlaceState) -> GradientVec {
        // Numerical gradient via central differences. For modest component counts
        // (under a few hundred) this is fine; a future optimization can do analytical
        // density gradients via FFT poisson-style. Now full (x, y, θ) — Phase 4.10.A.
        let mut g = GradientVec::zeros(state.components.len());
        let h_xy = self.pitch_mm * 0.25;
        let h_theta = 0.05_f64;
        for i in 0..state.components.len() {
            for axis in 0..2 {
                let mut perturbed = state.clone();
                let c = &mut perturbed.components[i];
                if axis == 0 { c.x += h_xy; } else { c.y += h_xy; }
                let ep = self.energy(&perturbed);

                let mut perturbed = state.clone();
                let c = &mut perturbed.components[i];
                if axis == 0 { c.x -= h_xy; } else { c.y -= h_xy; }
                let em = self.energy(&perturbed);

                let d = (ep - em) / (2.0 * h_xy);
                if axis == 0 { g.0[i].dx = d; } else { g.0[i].dy = d; }
            }
            if state.components[i].rotation_free {
                let mut perturbed = state.clone();
                perturbed.components[i].theta += h_theta;
                let ep = self.energy(&perturbed);
                let mut perturbed = state.clone();
                perturbed.components[i].theta -= h_theta;
                let em = self.energy(&perturbed);
                g.0[i].dtheta = (ep - em) / (2.0 * h_theta);
            }
        }
        g
    }
}
