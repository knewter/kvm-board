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

/// Structured feedback from a stage to guide rework.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum Feedback {
    RespreadRegion {
        bbox: ((f64, f64), (f64, f64)),
        urgency: f64,
        reason: String,
    },
    RespreadCluster {
        components: Vec<RefDes>,
        min_separation: f64,
        reason: String,
    },
    ReescapePackage {
        pkg: u32,
        forbidden_dirs: Vec<String>,
        reason: String,
    },
    ReorderNets(Vec<NetId>),
    BumpHistory {
        region: ((f64, f64), (f64, f64)),
        layer: String,
        amount: f64,
    },
    PinSwap {
        component: RefDes,
        pad_a: String,
        pad_b: String,
        reason: String,
    },
}

/// Pipeline stage outcome for orchestration.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum StageOutcome {
    Committed,
    NeedsRework(Vec<Feedback>),
    HardFailure(String),
}

/// Trait for a stage in the PCB orchestration pipeline.
/// This is forward-declared here to avoid circular dependencies between
/// pcb-engine and pcb-placer-v2.
pub trait StageTrait {
    fn name(&self) -> &'static str;
    fn run(&mut self, world: &mut crate::SpatialWorld) -> StageOutcome;
}
