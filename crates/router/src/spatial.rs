use rstar::{RTree, RTreeObject, AABB};
use std::collections::HashMap;

/// What kind of physical object we're tracking. Tracks have width;
/// vias and pads have radius/extent. Used by query helpers to apply
/// the right Minkowski sum.
#[derive(Debug, Clone)]
pub enum ObjectKind {
    Track { half_w: f64 },
    Via { radius: f64 },
    Pad { half_w: f64, half_h: f64 },
}

/// One physical object indexed by the spatial oracle. Each object lives
/// on one or more layers (a through-via lives on all signal layers; a
/// blind via on a contiguous range; a track on one).
#[derive(Debug, Clone)]
pub struct LayerObject {
    pub id: u64,
    pub net: String,
    pub kind: ObjectKind,
    pub layers: Vec<u8>,
    pub bbox: (f64, f64, f64, f64), // (x_min, y_min, x_max, y_max)
}

impl LayerObject {
    fn aabb(&self) -> AABB<[f64; 2]> {
        AABB::from_corners([self.bbox.0, self.bbox.1], [self.bbox.2, self.bbox.3])
    }
}

#[derive(Debug, Clone, PartialEq)]
struct OracleEntry {
    aabb: AABB<[f64; 2]>,
    obj_id: u64,
}

impl RTreeObject for OracleEntry {
    type Envelope = AABB<[f64; 2]>;
    fn envelope(&self) -> Self::Envelope {
        self.aabb
    }
}

/// Layer-indexed spatial oracle: per-layer R-trees + a global object
/// dictionary. Insertions update every layer the object lives on so
/// queries don't need to know about object kind to find collisions.
///
/// The `objects` map stores the as-inserted AABB alongside the object so
/// that `remove` uses the exact key that `insert` used, even if the
/// caller mutates `LayerObject.bbox` after insertion.
pub struct SpatialOracle {
    objects: HashMap<u64, (AABB<[f64; 2]>, LayerObject)>,
    per_layer: HashMap<u8, RTree<OracleEntry>>,
    next_id: u64,
}

impl SpatialOracle {
    pub fn new() -> Self {
        SpatialOracle {
            objects: HashMap::new(),
            per_layer: HashMap::new(),
            next_id: 1,
        }
    }

    pub fn insert(&mut self, mut obj: LayerObject) -> u64 {
        if obj.id == 0 {
            obj.id = self.next_id;
            self.next_id += 1;
        }
        let id = obj.id;
        let aabb = obj.aabb();
        for &layer in &obj.layers {
            self.per_layer
                .entry(layer)
                .or_insert_with(RTree::new)
                .insert(OracleEntry { aabb, obj_id: id });
        }
        // Store the as-inserted AABB so `remove` always uses the exact same key.
        self.objects.insert(id, (aabb, obj));
        id
    }

    pub fn remove(&mut self, id: u64) -> Option<LayerObject> {
        let (aabb, obj) = self.objects.remove(&id)?;
        for &layer in &obj.layers {
            if let Some(tree) = self.per_layer.get_mut(&layer) {
                let removed = tree.remove(&OracleEntry { aabb, obj_id: id });
                debug_assert!(
                    removed.is_some(),
                    "SpatialOracle::remove: id {} not found in layer {} tree — oracle inconsistent",
                    id,
                    layer
                );
            }
        }
        Some(obj)
    }

    pub fn query_bbox(
        &self,
        layer: u8,
        bbox: (f64, f64, f64, f64),
        ignore_net: Option<&str>,
    ) -> Vec<&LayerObject> {
        let env = AABB::from_corners([bbox.0, bbox.1], [bbox.2, bbox.3]);
        let tree = match self.per_layer.get(&layer) {
            Some(t) => t,
            None => return vec![],
        };
        tree.locate_in_envelope_intersecting(&env)
            .filter_map(|e| self.objects.get(&e.obj_id).map(|(_, o)| o))
            .filter(|o| ignore_net.map_or(true, |n| o.net != n))
            .collect()
    }

    pub fn query_circle(
        &self,
        layer: u8,
        center: (f64, f64),
        radius: f64,
        ignore_net: Option<&str>,
    ) -> Vec<&LayerObject> {
        let bbox = (
            center.0 - radius,
            center.1 - radius,
            center.0 + radius,
            center.1 + radius,
        );
        self.query_bbox(layer, bbox, ignore_net)
    }

    pub fn query_segment(
        &self,
        layer: u8,
        a: (f64, f64),
        b: (f64, f64),
        half_w: f64,
        ignore_net: Option<&str>,
    ) -> Vec<&LayerObject> {
        let bbox = (
            a.0.min(b.0) - half_w,
            a.1.min(b.1) - half_w,
            a.0.max(b.0) + half_w,
            a.1.max(b.1) + half_w,
        );
        self.query_bbox(layer, bbox, ignore_net)
    }
}

impl Default for SpatialOracle {
    fn default() -> Self {
        Self::new()
    }
}
