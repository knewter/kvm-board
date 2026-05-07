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

impl DensityCost {
    pub fn new(origin: (f64, f64), size: (f64, f64), pitch_mm: f64, target_density: f64) -> Self {
        let width = (size.0 / pitch_mm).ceil() as usize;
        let height = (size.1 / pitch_mm).ceil() as usize;
        Self { origin, size, pitch_mm, target_density, width, height }
    }

    fn rasterize(&self, state: &PlaceState) -> Vec<f64> {
        let mut grid = vec![0.0; self.width * self.height];
        for c in &state.components {
            // Estimate footprint area from courtyard bbox; mass = area.
            let area = courtyard_area(&c.courtyard).max(self.pitch_mm * self.pitch_mm);
            let mass = c.mass * area;

            // Splat as a 3x3 stencil centered on the component cell, weights summing to 1.
            let (gx, gy) = self.world_to_grid(c.x, c.y);
            for dy in -1..=1i32 {
                for dx in -1..=1i32 {
                    let ix = gx + dx;
                    let iy = gy + dy;
                    if ix < 0 || iy < 0 || ix >= self.width as i32 || iy >= self.height as i32 {
                        continue;
                    }
                    let w = stencil_weight(dx, dy);
                    grid[iy as usize * self.width + ix as usize] += mass * w;
                }
            }
        }
        grid
    }

    fn world_to_grid(&self, x: f64, y: f64) -> (i32, i32) {
        let gx = ((x - self.origin.0) / self.pitch_mm).floor() as i32;
        let gy = ((y - self.origin.1) / self.pitch_mm).floor() as i32;
        (gx, gy)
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
        // density gradients via FFT poisson-style.
        let mut g = GradientVec::zeros(state.components.len());
        let h = self.pitch_mm * 0.25;
        for i in 0..state.components.len() {
            for axis in 0..2 {
                let mut perturbed = state.clone();
                let c = &mut perturbed.components[i];
                if axis == 0 { c.x += h; } else { c.y += h; }
                let ep = self.energy(&perturbed);

                let mut perturbed = state.clone();
                let c = &mut perturbed.components[i];
                if axis == 0 { c.x -= h; } else { c.y -= h; }
                let em = self.energy(&perturbed);

                let d = (ep - em) / (2.0 * h);
                if axis == 0 { g.0[i].dx = d; } else { g.0[i].dy = d; }
            }
        }
        g
    }
}

fn stencil_weight(dx: i32, dy: i32) -> f64 {
    match (dx.abs(), dy.abs()) {
        (0, 0) => 0.5,
        (1, 0) | (0, 1) => 0.1,
        _ => 0.025,
    }
}

fn courtyard_area(pts: &[(f64, f64)]) -> f64 {
    if pts.len() < 3 {
        return 0.0;
    }
    let mut a = 0.0;
    for i in 0..pts.len() {
        let j = (i + 1) % pts.len();
        a += pts[i].0 * pts[j].1 - pts[j].0 * pts[i].1;
    }
    a.abs() * 0.5
}
