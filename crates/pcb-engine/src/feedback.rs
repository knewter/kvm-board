use pcb_world::{NetId, RefDes};
use serde::{Deserialize, Serialize};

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
