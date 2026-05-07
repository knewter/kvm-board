pub mod hpwl;
pub mod density;
pub mod edge_sdf;
pub mod pin_access;
pub mod rotation;
pub mod rudy;
pub mod global_route;
pub mod failure_heatmap;

use crate::PlaceState;

/// Per-component gradient vector. Each entry is a (∂E/∂x, ∂E/∂y, ∂E/∂θ) for the
/// matching component index in PlaceState.
#[derive(Debug, Clone, Default)]
pub struct GradientVec(pub Vec<ComponentGrad>);

#[derive(Debug, Clone, Copy, Default)]
pub struct ComponentGrad {
    pub dx: f64,
    pub dy: f64,
    pub dtheta: f64,
}

impl GradientVec {
    pub fn zeros(n: usize) -> Self {
        Self(vec![ComponentGrad::default(); n])
    }
    pub fn add_assign_scaled(&mut self, other: &Self, scale: f64) {
        debug_assert_eq!(self.0.len(), other.0.len());
        for (a, b) in self.0.iter_mut().zip(other.0.iter()) {
            a.dx += b.dx * scale;
            a.dy += b.dy * scale;
            a.dtheta += b.dtheta * scale;
        }
    }
}

impl std::ops::Index<usize> for GradientVec {
    type Output = ComponentGrad;
    fn index(&self, i: usize) -> &ComponentGrad {
        &self.0[i]
    }
}

pub trait CostFn {
    fn energy(&self, state: &PlaceState) -> f64;
    fn gradient(&self, state: &PlaceState) -> GradientVec;
}
