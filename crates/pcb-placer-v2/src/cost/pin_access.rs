use pcb_world::{
    ids::PadId,
    query::{query_pad_access, PadAccess},
    SpatialWorld,
};

use crate::cost::{CostFn, GradientVec};
use crate::PlaceState;

pub struct PinAccessCost<'w> {
    world: &'w SpatialWorld,
    pub min_required: u8,
}

impl<'w> PinAccessCost<'w> {
    pub fn new(world: &'w SpatialWorld, min_required: u8) -> Self {
        Self { world, min_required }
    }

    fn pad_score(&self, world_pos: (f64, f64), layer: &str, pad: &PadId) -> f64 {
        let access: PadAccess = query_pad_access(self.world, pad, world_pos, &layer.to_string());
        let n = access.legal_escape_dirs.len() as i32;
        let deficit = (self.min_required as i32 - n).max(0);
        (deficit * deficit) as f64
    }
}

impl<'w> CostFn for PinAccessCost<'w> {
    fn energy(&self, state: &PlaceState) -> f64 {
        let mut total = 0.0;
        for c in &state.components {
            for (pad_idx, off) in c.pad_offsets.iter().enumerate() {
                let world_pos = c.pad_world_position(pad_idx);
                let pad_id = PadId {
                    component: c.ref_des.clone(),
                    pad_name: off.name.clone(),
                };
                total += self.pad_score(world_pos, &c.layer, &pad_id);
            }
        }
        total
    }

    fn gradient(&self, state: &PlaceState) -> GradientVec {
        // Numerical gradient. The pad-access query is integer-valued so the gradient
        // is staircase-like; the soft min_required penalty smooths it some, but for
        // Phase 1 we accept finite-difference noise (placer optimizer averages many iters).
        let mut g = GradientVec::zeros(state.components.len());
        let h = 0.05;
        for i in 0..state.components.len() {
            for axis in 0..3 {
                let mut perturbed = state.clone();
                let c = &mut perturbed.components[i];
                match axis {
                    0 => c.x += h,
                    1 => c.y += h,
                    _ => if c.rotation_free { c.theta += h; } else { continue; },
                }
                let ep = self.energy(&perturbed);

                let mut perturbed = state.clone();
                let c = &mut perturbed.components[i];
                match axis {
                    0 => c.x -= h,
                    1 => c.y -= h,
                    _ => if c.rotation_free { c.theta -= h; } else { continue; },
                }
                let em = self.energy(&perturbed);
                let d = (ep - em) / (2.0 * h);
                match axis {
                    0 => g.0[i].dx = d,
                    1 => g.0[i].dy = d,
                    _ => g.0[i].dtheta = d,
                }
            }
        }
        g
    }
}
