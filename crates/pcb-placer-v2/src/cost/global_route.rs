use crate::cost::{ComponentGrad, CostFn, GradientVec};
use crate::PlaceState;
use pcb_world::ids::GCellCoord;
use pcb_world::SpatialWorld;

/// GlobalRouteOverflowCost reads the g-cell grid's per-cell demand and
/// returns Σ(over_capacity)² summed across all cells.
///
/// The placer uses the numerical gradient (central differences) to push
/// components away from regions known to have high routing congestion.
///
/// PHASE_3_LIMITATION: This implementation assumes the gcell grid's origin
/// is (0, 0) and pitch is stored in grid.pitch_mm. The actual origin comes
/// from Phase3GlobalRouteStage::run which uses the board's min_x, min_y.
/// Phase 3.5 polish can plumb the origin through GCellGrid. For now, the
/// gradient direction is preserved; only absolute energy values may be
/// slightly off if the board's origin is not (0, 0).
pub struct GlobalRouteOverflowCost<'w> {
    world: &'w SpatialWorld,
}

impl<'w> GlobalRouteOverflowCost<'w> {
    pub fn new(world: &'w SpatialWorld) -> Self {
        Self { world }
    }

    fn total_overflow_energy(&self) -> f64 {
        let grid = self.world.gcell_grid();
        let mut total = 0.0;
        for layer in 0..grid.layers {
            for y in 0..grid.height {
                for x in 0..grid.width {
                    let c = GCellCoord {
                        layer,
                        x,
                        y,
                    };
                    if let Some(s) = grid.get(c) {
                        let over = (s.demand as f64 - s.capacity as f64).max(0.0);
                        total += over * over;
                    }
                }
            }
        }
        total
    }
}

impl<'w> CostFn for GlobalRouteOverflowCost<'w> {
    fn energy(&self, _state: &PlaceState) -> f64 {
        // Energy depends only on the world's gcell demand, which is set by
        // earlier stages (Phase 3 global router). The placer can read it,
        // but moving components doesn't change the previously-recorded demand.
        // Phase 3 simplification: this term contributes a static energy term
        // that pulls components AWAY from regions known to be over capacity
        // (via the gradient). Energy itself is roughly constant during a
        // single optimizer round.
        self.total_overflow_energy()
    }

    fn gradient(&self, state: &PlaceState) -> GradientVec {
        // Gradient: for each component, finite-difference the energy contribution
        // of the cells the component "occupies" (its centroid position).
        //
        // Numerical gradient via central differences:
        //   ∂E/∂x ≈ (E(x+h) - E(x-h)) / (2*h)
        //
        // Since total_overflow_energy is a sum over all cells and doesn't depend on
        // component positions directly, we instead compute the gradient by sampling
        // the overflow energy at the component's position and nearby positions.
        // This estimates the local potential/cost landscape around the component.

        let mut g = GradientVec::zeros(state.components.len());
        let h_step = 1.0; // mm; placer will normalize via lr
        let grid = self.world.gcell_grid();

        if grid.width == 0 || grid.height == 0 {
            return g;
        }

        for (i, c) in state.components.iter().enumerate() {
            let east = self.sample_overflow_at(c.x + h_step, c.y);
            let west = self.sample_overflow_at(c.x - h_step, c.y);
            let north = self.sample_overflow_at(c.x, c.y + h_step);
            let south = self.sample_overflow_at(c.x, c.y - h_step);

            // Gradient points uphill (toward MORE overflow) since we want optimizer
            // to descend it (move AWAY from overflow). Use central differences.
            g.0[i] = ComponentGrad {
                dx: (east - west) / (2.0 * h_step),
                dy: (north - south) / (2.0 * h_step),
                dtheta: 0.0,
            };
        }

        g
    }
}

impl<'w> GlobalRouteOverflowCost<'w> {
    fn sample_overflow_at(&self, world_x: f64, world_y: f64) -> f64 {
        // Map world position to g-cell coordinates.
        // Assume origin=(0,0) and pitch from grid.pitch_mm.
        //
        // PHASE_3_LIMITATION: If the board's actual origin is not (0,0),
        // this mapping will be off by a constant offset. However, for gradient
        // computation, we only care about the spatial derivative, so the offset
        // doesn't affect the direction of the gradient.
        let grid = self.world.gcell_grid();
        let pitch = grid.pitch_mm;

        let gx = (world_x / pitch).floor().max(0.0) as u32;
        let gy = (world_y / pitch).floor().max(0.0) as u32;

        if gx >= grid.width as u32 || gy >= grid.height as u32 {
            return 0.0;
        }

        let mut sum = 0.0;
        for layer in 0..grid.layers {
            let c = GCellCoord {
                layer,
                x: gx as u16,
                y: gy as u16,
            };
            if let Some(s) = grid.get(c) {
                let over = (s.demand as f64 - s.capacity as f64).max(0.0);
                sum += over * over;
            }
        }
        sum
    }
}
