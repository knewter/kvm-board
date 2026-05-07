use pcb_world::{query::query_edge_sdf, SpatialWorld};

use crate::cost::{ComponentGrad, CostFn, GradientVec};
use crate::PlaceState;

pub struct EdgeSdfCost<'w> {
    world: &'w SpatialWorld,
    epsilon: f64,
}

impl<'w> EdgeSdfCost<'w> {
    pub fn new(world: &'w SpatialWorld) -> Self {
        Self {
            world,
            epsilon: 1e-3,
        }
    }

    fn point_energy(&self, x: f64, y: f64) -> f64 {
        let sdf = query_edge_sdf(self.world, (x, y));
        // soft_relu(-sdf): zero when inside (sdf > 0), grows quadratically outside.
        let r = soft_relu(-sdf, self.epsilon);
        r * r
    }
}

impl<'w> CostFn for EdgeSdfCost<'w> {
    fn energy(&self, state: &PlaceState) -> f64 {
        state
            .components
            .iter()
            .map(|c| self.point_energy(c.x, c.y))
            .sum()
    }

    fn gradient(&self, state: &PlaceState) -> GradientVec {
        let mut g = GradientVec::zeros(state.components.len());
        let h = 1e-3;
        for (i, c) in state.components.iter().enumerate() {
            let ex_pos = self.point_energy(c.x + h, c.y);
            let ex_neg = self.point_energy(c.x - h, c.y);
            let ey_pos = self.point_energy(c.x, c.y + h);
            let ey_neg = self.point_energy(c.x, c.y - h);
            g.0[i] = ComponentGrad {
                dx: (ex_pos - ex_neg) / (2.0 * h),
                dy: (ey_pos - ey_neg) / (2.0 * h),
                dtheta: 0.0,
            };
        }
        g
    }
}

fn soft_relu(x: f64, eps: f64) -> f64 {
    (x + (x * x + eps).sqrt()) * 0.5
}
