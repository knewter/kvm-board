use crate::cost::{CostFn, GradientVec};
use crate::PlaceState;

pub struct RudyCost {
    pub origin: (f64, f64),
    pub size: (f64, f64),
    pub pitch_mm: f64,
    pub capacity_per_cell: f64,
    pub width: usize,
    pub height: usize,
}

impl RudyCost {
    pub fn new(
        origin: (f64, f64),
        size: (f64, f64),
        pitch_mm: f64,
        capacity_per_cell: f64,
    ) -> Self {
        let width = (size.0 / pitch_mm).ceil() as usize;
        let height = (size.1 / pitch_mm).ceil() as usize;
        Self {
            origin,
            size,
            pitch_mm,
            capacity_per_cell,
            width,
            height,
        }
    }

    fn build_demand(&self, state: &PlaceState) -> Vec<f64> {
        let mut demand = vec![0.0; self.width * self.height];
        for (_, pins) in &state.nets {
            if pins.len() < 2 {
                continue;
            }
            let positions: Vec<(f64, f64)> =
                pins.iter().map(|p| state.pin_world_position(p)).collect();
            let (mut min_x, mut max_x, mut min_y, mut max_y) =
                (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
            for &(x, y) in &positions {
                if x < min_x { min_x = x; }
                if x > max_x { max_x = x; }
                if y < min_y { min_y = y; }
                if y > max_y { max_y = y; }
            }
            let bw = (max_x - min_x).max(self.pitch_mm);
            let bh = (max_y - min_y).max(self.pitch_mm);
            // RUDY = (BB perimeter) / (BB area), spread uniformly on cells covered.
            let perim = 2.0 * (bw + bh);
            let area = bw * bh;
            let rudy_density = perim / area;

            let g_min_x = ((min_x - self.origin.0) / self.pitch_mm).floor() as i32;
            let g_max_x = ((max_x - self.origin.0) / self.pitch_mm).ceil() as i32;
            let g_min_y = ((min_y - self.origin.1) / self.pitch_mm).floor() as i32;
            let g_max_y = ((max_y - self.origin.1) / self.pitch_mm).ceil() as i32;

            for gy in g_min_y..g_max_y {
                if gy < 0 || gy >= self.height as i32 {
                    continue;
                }
                for gx in g_min_x..g_max_x {
                    if gx < 0 || gx >= self.width as i32 {
                        continue;
                    }
                    demand[gy as usize * self.width + gx as usize] += rudy_density;
                }
            }
        }
        demand
    }
}

impl CostFn for RudyCost {
    fn energy(&self, state: &PlaceState) -> f64 {
        let demand = self.build_demand(state);
        demand
            .iter()
            .map(|d| {
                let over = (d - self.capacity_per_cell).max(0.0);
                over * over
            })
            .sum()
    }

    fn gradient(&self, state: &PlaceState) -> GradientVec {
        // Numerical gradient (RUDY's discontinuities at bbox boundaries make analytic
        // gradients ugly for Phase 1).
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
