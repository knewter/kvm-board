use pcb_world::SpatialWorld;

use crate::cost::{ComponentGrad, CostFn, GradientVec};
use crate::PlaceState;

pub struct FailureHeatmapCost<'w> {
    world: &'w SpatialWorld,
}

impl<'w> FailureHeatmapCost<'w> {
    pub fn new(world: &'w SpatialWorld) -> Self {
        Self { world }
    }

    /// Energy contribution = sum over pads of heatmap sampled at pad world position.
    /// Phase 3: equal weight per pad. Phase 4 may weight by pad importance.
    fn component_energy(&self, c: &crate::ComponentState) -> f64 {
        let heat = self.world.heatmap();
        let (s, cs) = c.theta.sin_cos();
        let mut total = 0.0;
        for off in &c.pad_offsets {
            let dx = cs * off.dx - s * off.dy;
            let dy = s * off.dx + cs * off.dy;
            let pad_world = (c.x + dx, c.y + dy);
            total += heat.sample(pad_world);
        }
        total
    }
}

impl<'w> CostFn for FailureHeatmapCost<'w> {
    fn energy(&self, state: &PlaceState) -> f64 {
        state
            .components
            .iter()
            .map(|c| self.component_energy(c))
            .sum()
    }

    fn gradient(&self, state: &PlaceState) -> GradientVec {
        let mut g = GradientVec::zeros(state.components.len());
        let h = 0.5;
        for (i, c) in state.components.iter().enumerate() {
            // Numerical gradient via component-energy probe at +/-h on x, y, theta.
            let mut probe = c.clone();
            probe.x = c.x + h;
            let east = self.component_energy(&probe);
            probe.x = c.x - h;
            let west = self.component_energy(&probe);
            probe.x = c.x;

            probe.y = c.y + h;
            let north = self.component_energy(&probe);
            probe.y = c.y - h;
            let south = self.component_energy(&probe);
            probe.y = c.y;

            let dtheta = if c.rotation_free {
                let h_t = 0.05;
                probe.theta = c.theta + h_t;
                let cw = self.component_energy(&probe);
                probe.theta = c.theta - h_t;
                let ccw = self.component_energy(&probe);
                (cw - ccw) / (2.0 * h_t)
            } else {
                0.0
            };

            g.0[i] = ComponentGrad {
                dx: (east - west) / (2.0 * h),
                dy: (north - south) / (2.0 * h),
                dtheta,
            };
        }
        g
    }
}
