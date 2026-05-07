use pcb_world::SpatialWorld;
use serde::{Deserialize, Serialize};

use crate::feedback::Feedback;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum StageOutcome {
    Committed,
    NeedsRework(Vec<Feedback>),
    HardFailure(String),
}

pub trait Stage {
    fn name(&self) -> &'static str;
    fn run(&mut self, world: &mut SpatialWorld) -> StageOutcome;
}
