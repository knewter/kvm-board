use crate::spatial::{LayerObject, ObjectKind, SpatialOracle};

#[derive(Debug, Clone)]
pub struct RouteSegment {
    pub a: (f64, f64),
    pub b: (f64, f64),
    pub layer: u8,
    pub half_w: f64,
}

#[derive(Debug, Clone)]
pub struct RouteVia {
    pub x: f64,
    pub y: f64,
    pub top_layer: u8,
    pub bot_layer: u8,
    pub radius: f64,
}

/// One branch of a Steiner tree (or one daisy-chain segment in legacy
/// mode): the segments and vias produced by routing one tree edge.
#[derive(Debug, Clone)]
pub struct RouteBranch {
    pub segments: Vec<RouteSegment>,
    pub vias: Vec<RouteVia>,
}

/// All physical artefacts belonging to one net: tree branches plus
/// any "fanout" artefacts (pre-pass microvias the BGA escape emits
/// that should rollback if the net's routing fails).
pub struct NetRoute {
    pub net_name: String,
    pub branches: Vec<RouteBranch>,
    pub fanout_artifacts: Vec<RouteVia>,
}

impl NetRoute {
    pub fn new(net_name: &str) -> Self {
        NetRoute {
            net_name: net_name.into(),
            branches: Vec::new(),
            fanout_artifacts: Vec::new(),
        }
    }

    pub fn add_branch(&mut self, b: RouteBranch) {
        self.branches.push(b);
    }

    pub fn add_fanout_artifact(&mut self, v: RouteVia) {
        self.fanout_artifacts.push(v);
    }

    /// Atomically commit all branches + fanout artefacts to the oracle.
    /// Returns the object IDs so rollback knows what to remove.
    pub fn commit(&self, oracle: &mut SpatialOracle) -> Vec<u64> {
        let mut ids = Vec::new();
        for branch in &self.branches {
            for s in &branch.segments {
                ids.push(oracle.insert(seg_to_obj(&self.net_name, s)));
            }
            for v in &branch.vias {
                ids.push(oracle.insert(via_to_obj(&self.net_name, v)));
            }
        }
        for v in &self.fanout_artifacts {
            ids.push(oracle.insert(via_to_obj(&self.net_name, v)));
        }
        ids
    }

    /// Atomically rollback by removing every object the commit added.
    /// Caller passes the ids returned by `commit`.
    pub fn rollback(&self, oracle: &mut SpatialOracle, ids: &[u64]) {
        for &id in ids {
            oracle.remove(id);
        }
    }
}

fn seg_to_obj(net: &str, s: &RouteSegment) -> LayerObject {
    let bbox = (
        s.a.0.min(s.b.0) - s.half_w,
        s.a.1.min(s.b.1) - s.half_w,
        s.a.0.max(s.b.0) + s.half_w,
        s.a.1.max(s.b.1) + s.half_w,
    );
    LayerObject {
        id: 0,
        net: net.into(),
        kind: ObjectKind::Track { half_w: s.half_w },
        layers: vec![s.layer],
        bbox,
    }
}

fn via_to_obj(net: &str, v: &RouteVia) -> LayerObject {
    let lo = v.top_layer.min(v.bot_layer);
    let hi = v.top_layer.max(v.bot_layer);
    LayerObject {
        id: 0,
        net: net.into(),
        kind: ObjectKind::Via { radius: v.radius },
        layers: (lo..=hi).collect(),
        bbox: (
            v.x - v.radius,
            v.y - v.radius,
            v.x + v.radius,
            v.y + v.radius,
        ),
    }
}
