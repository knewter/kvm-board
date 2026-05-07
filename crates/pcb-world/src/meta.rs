use serde::{Deserialize, Serialize};

use crate::ids::{NetId, PkgId, RefDes};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum CommitState {
    Provisional,
    Committed,
    RippedUp,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Stage {
    Place,
    Escape,
    GlobalRoute,
    DetailedRoute,
    PostRoute,
}

#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Owner {
    Stage(Stage),
    Net(NetId),
    Component(RefDes),
    DensePackage(PkgId),
}

/// Pipeline stage outcome for orchestration.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum StageOutcome {
    Committed,
    NeedsRework(Vec<String>), // Simplified: feedback as strings
    HardFailure(String),
}

/// Trait for a stage in the PCB orchestration pipeline.
/// This is forward-declared here to avoid circular dependencies between
/// pcb-engine and pcb-placer-v2.
pub trait StageTrait {
    fn name(&self) -> &'static str;
    fn run(&mut self, world: &mut crate::SpatialWorld) -> StageOutcome;
}
