//! Obstacle representation and per-layer spatial indexing.
//!
//! This module owns:
//! - The `Obstacle` AABB type (with net + layer tags)
//! - Constructors `from_pad`, `from_segment`
//! - Cohen-Sutherland segment clipping (`blocks_segment`)
//! - Capsule clearance (`blocks_capsule`)
//! - `RTreeObject` impl (so callers can drop it into an R-tree)
//!
//! Future tasks will add `LayeredObstacles` (per-layer R-tree wrapper) and
//! `ViaPadstack` + `via_fits_at`. For now this is the minimum extract.
//!
//! It knows nothing about A*, visibility graphs, or pads.

use rstar::{RTree, RTreeObject, AABB};

/// Sentinel meaning "obstacle blocks all layers" (e.g. PTH pads, vias).
pub const LAYER_ALL: u8 = 255;

/// KiCad's drilled-hole clearance rule is independent of the per-net copper
/// clearance that dense escape routes may use. Keep PTH/NPTH route obstacles
/// at least as conservative as the project DRC floor.
pub(crate) const PTH_HOLE_CLEARANCE_FLOOR_MM: f64 = 0.10;
pub(crate) const PTH_HOLE_CLEARANCE_GUARD_MM: f64 = 0.02;

pub(crate) fn pth_hole_clearance_extra(default_clearance: f64) -> f64 {
    (PTH_HOLE_CLEARANCE_FLOOR_MM - default_clearance).max(0.0) + PTH_HOLE_CLEARANCE_GUARD_MM
}

pub(crate) fn pth_trace_pad_clearance(default_clearance: f64, pad_net_raw: &str) -> f64 {
    if pad_net_raw.starts_with("__pth_obstacle__") {
        default_clearance.max(PTH_HOLE_CLEARANCE_FLOOR_MM)
    } else {
        default_clearance
    }
}

pub(crate) fn obstacle_matches_ignore_net(obstacle_net: &str, ignore_net: Option<&str>) -> bool {
    let Some(ignore_net) = ignore_net else {
        return false;
    };
    if obstacle_net == ignore_net {
        return true;
    }
    obstacle_net
        .strip_prefix("__pad_obstacle__")
        .is_some_and(|real_net| real_net == ignore_net)
}

/// Axis-aligned rectangle obstacle with net and layer.
#[derive(Clone, Debug)]
pub struct Obstacle {
    pub x_min: f64,
    pub y_min: f64,
    pub x_max: f64,
    pub y_max: f64,
    pub net: String,
    pub layer: u8,
}

impl Obstacle {
    pub fn from_pad(x: f64, y: f64, hw: f64, hh: f64, inflate: f64, net: &str, layer: u8) -> Self {
        Self {
            x_min: x - hw - inflate,
            y_min: y - hh - inflate,
            x_max: x + hw + inflate,
            y_max: y + hh + inflate,
            net: net.to_string(),
            layer,
        }
    }

    pub fn from_segment(
        x1: f64,
        y1: f64,
        x2: f64,
        y2: f64,
        half_w: f64,
        net: &str,
        layer: u8,
    ) -> Self {
        Self {
            x_min: x1.min(x2) - half_w,
            y_min: y1.min(y2) - half_w,
            x_max: x1.max(x2) + half_w,
            y_max: y1.max(y2) + half_w,
            net: net.to_string(),
            layer,
        }
    }

    pub fn corners(&self) -> [(f64, f64); 4] {
        [
            (self.x_min, self.y_min),
            (self.x_max, self.y_min),
            (self.x_max, self.y_max),
            (self.x_min, self.y_max),
        ]
    }

    pub fn contains(&self, x: f64, y: f64) -> bool {
        x >= self.x_min && x <= self.x_max && y >= self.y_min && y <= self.y_max
    }

    /// Strict containment (point must be INSIDE, not on boundary).
    pub fn contains_strict(&self, x: f64, y: f64) -> bool {
        x > self.x_min && x < self.x_max && y > self.y_min && y < self.y_max
    }
}

impl RTreeObject for Obstacle {
    type Envelope = AABB<[f64; 2]>;
    fn envelope(&self) -> Self::Envelope {
        AABB::from_corners([self.x_min, self.y_min], [self.x_max, self.y_max])
    }
}

impl Obstacle {
    /// Cohen-Sutherland segment-vs-rectangle intersection test.
    pub fn blocks_segment(&self, ax: f64, ay: f64, bx: f64, by: f64) -> bool {
        let mut x0 = ax;
        let mut y0 = ay;
        let mut x1 = bx;
        let mut y1 = by;
        for _ in 0..4 {
            let c0 = self.outcode(x0, y0);
            let c1 = self.outcode(x1, y1);
            if c0 & c1 != 0 {
                return false;
            }
            if c0 == 0 && c1 == 0 {
                return true;
            }
            let c = if c0 != 0 { c0 } else { c1 };
            let dx = x1 - x0;
            let dy = y1 - y0;
            let (nx, ny);
            if c & 1 != 0 {
                let t = (self.x_min - x0) / dx;
                nx = self.x_min;
                ny = y0 + t * dy;
            } else if c & 2 != 0 {
                let t = (self.x_max - x0) / dx;
                nx = self.x_max;
                ny = y0 + t * dy;
            } else if c & 4 != 0 {
                let t = (self.y_min - y0) / dy;
                nx = x0 + t * dx;
                ny = self.y_min;
            } else {
                let t = (self.y_max - y0) / dy;
                nx = x0 + t * dx;
                ny = self.y_max;
            }
            if c == self.outcode(x0, y0) {
                x0 = nx;
                y0 = ny;
            } else {
                x1 = nx;
                y1 = ny;
            }
        }
        true
    }

    fn outcode(&self, x: f64, y: f64) -> u8 {
        let mut c = 0u8;
        if x < self.x_min {
            c |= 1;
        }
        if x > self.x_max {
            c |= 2;
        }
        if y < self.y_min {
            c |= 4;
        }
        if y > self.y_max {
            c |= 8;
        }
        c
    }

    /// Check if a trace segment (with half-width) violates clearance from this obstacle.
    /// This is the capsule-vs-rectangle check: does any point on the segment come
    /// within `half_width` of the obstacle boundary?
    pub fn blocks_capsule(&self, ax: f64, ay: f64, bx: f64, by: f64, half_width: f64) -> bool {
        // Expand obstacle by half_width and check zero-width line intersection
        let expanded = Obstacle {
            x_min: self.x_min - half_width,
            y_min: self.y_min - half_width,
            x_max: self.x_max + half_width,
            y_max: self.y_max + half_width,
            net: self.net.clone(),
            layer: self.layer,
        };
        expanded.blocks_segment(ax, ay, bx, by)
    }
}

/// Lightweight RTree entry pointing back into the owning Vec<Obstacle>.
/// We can't use `&Obstacle` in an RTree because of lifetime issues, so we
/// store an index instead.
#[derive(Debug, Clone, PartialEq)]
pub struct ObstacleEntry {
    pub aabb: AABB<[f64; 2]>,
    pub idx: usize, // index into LayeredObstacles.obstacles
}

impl RTreeObject for ObstacleEntry {
    type Envelope = AABB<[f64; 2]>;
    fn envelope(&self) -> Self::Envelope {
        self.aabb
    }
}

/// Per-layer R-tree wrapper around `Vec<Obstacle>`.
/// All-layer obstacles (PTH pads, vias) live in a separate index.
///
/// The number of signal layers is runtime-variable (inferred from obstacles
/// or explicitly provided via `with_num_layers`). Use `num_layers()` to query.
pub struct LayeredObstacles {
    pub obstacles: Vec<Obstacle>,
    per_layer: Vec<RTree<ObstacleEntry>>,
    all_layer: RTree<ObstacleEntry>,
}

impl LayeredObstacles {
    /// Build from a Vec of obstacles. Layer count is inferred from the max
    /// non-LAYER_ALL obstacle layer (floor 4 for backwards compat with the
    /// legacy 4-layer stackup).
    pub fn new(obstacles: Vec<Obstacle>) -> Self {
        let inferred = obstacles
            .iter()
            .filter(|o| o.layer != LAYER_ALL)
            .map(|o| o.layer as usize + 1)
            .max()
            .unwrap_or(4);
        Self::with_num_layers(inferred.max(4), obstacles)
    }

    /// Build with an explicit layer count. Obstacles referencing layers
    /// beyond `num_layers` are silently dropped from the spatial index
    /// (but retained in the flat `obstacles` Vec).
    pub fn with_num_layers(num_layers: usize, obstacles: Vec<Obstacle>) -> Self {
        let mut per_layer_vecs: Vec<Vec<ObstacleEntry>> =
            (0..num_layers).map(|_| Vec::new()).collect();
        let mut all_layer_vec: Vec<ObstacleEntry> = Vec::new();
        for (idx, o) in obstacles.iter().enumerate() {
            let entry = ObstacleEntry {
                aabb: AABB::from_corners([o.x_min, o.y_min], [o.x_max, o.y_max]),
                idx,
            };
            if o.layer == LAYER_ALL {
                all_layer_vec.push(entry);
            } else if (o.layer as usize) < num_layers {
                per_layer_vecs[o.layer as usize].push(entry);
            }
        }
        let per_layer: Vec<RTree<ObstacleEntry>> =
            per_layer_vecs.into_iter().map(RTree::bulk_load).collect();
        LayeredObstacles {
            obstacles,
            per_layer,
            all_layer: RTree::bulk_load(all_layer_vec),
        }
    }

    /// Number of signal layers this index was built for.
    pub fn num_layers(&self) -> usize {
        self.per_layer.len()
    }

    /// Iterate obstacles on the given layer (including all-layer obstacles).
    /// Degrades gracefully (empty iterator) if `layer` is out of bounds.
    pub fn iter_on_layer(&self, layer: u8) -> impl Iterator<Item = &Obstacle> {
        let in_range = (layer as usize) < self.per_layer.len();
        self.obstacles
            .iter()
            .filter(move |o| in_range && (o.layer == layer || o.layer == LAYER_ALL))
    }

    /// Push a single obstacle and add it to the appropriate index.
    pub fn push(&mut self, o: Obstacle) {
        let idx = self.obstacles.len();
        let entry = ObstacleEntry {
            aabb: AABB::from_corners([o.x_min, o.y_min], [o.x_max, o.y_max]),
            idx,
        };
        if o.layer == LAYER_ALL {
            self.all_layer.insert(entry);
        } else if (o.layer as usize) < self.per_layer.len() {
            self.per_layer[o.layer as usize].insert(entry);
        }
        self.obstacles.push(o);
    }

    /// Remove the last-pushed obstacle from both the Vec and R-tree index.
    /// Panics if the obstacle Vec is empty.
    pub fn pop(&mut self) {
        let idx = self.obstacles.len() - 1;
        let o = &self.obstacles[idx];
        let entry = ObstacleEntry {
            aabb: AABB::from_corners([o.x_min, o.y_min], [o.x_max, o.y_max]),
            idx,
        };
        if o.layer == LAYER_ALL {
            self.all_layer.remove(&entry);
        } else if (o.layer as usize) < self.per_layer.len() {
            self.per_layer[o.layer as usize].remove(&entry);
        }
        self.obstacles.pop();
    }

    /// True iff the segment from (ax, ay) to (bx, by) is blocked by any
    /// obstacle on the given layer or any all-layer obstacle.
    /// `ignore_net` hides obstacles with matching net name.
    pub fn blocks_segment_on_layer(
        &self,
        ax: f64,
        ay: f64,
        bx: f64,
        by: f64,
        layer: u8,
        ignore_net: Option<&str>,
    ) -> bool {
        let env = AABB::from_corners([ax.min(bx), ay.min(by)], [ax.max(bx), ay.max(by)]);
        if (layer as usize) < self.per_layer.len() {
            for entry in self.per_layer[layer as usize].locate_in_envelope_intersecting(&env) {
                let o = &self.obstacles[entry.idx];
                if obstacle_matches_ignore_net(&o.net, ignore_net) {
                    continue;
                }
                if o.blocks_segment(ax, ay, bx, by) {
                    return true;
                }
            }
        }
        for entry in self.all_layer.locate_in_envelope_intersecting(&env) {
            let o = &self.obstacles[entry.idx];
            if obstacle_matches_ignore_net(&o.net, ignore_net) {
                continue;
            }
            if o.blocks_segment(ax, ay, bx, by) {
                return true;
            }
        }
        false
    }

    /// Return the first obstacle on the given layer (or any all-layer
    /// obstacle) that blocks the segment from (x1, y1) to (x2, y2),
    /// excluding any obstacle whose net matches `ignore_net`. Returns
    /// `None` if the segment is unblocked. Used by failure-frontier
    /// diagnostics to attribute blocked A* edges to a specific net.
    pub fn first_blocking_obstacle_on_layer(
        &self,
        x1: f64,
        y1: f64,
        x2: f64,
        y2: f64,
        layer: u8,
        ignore_net: Option<&str>,
    ) -> Option<&Obstacle> {
        let env = AABB::from_corners([x1.min(x2), y1.min(y2)], [x1.max(x2), y1.max(y2)]);
        if (layer as usize) < self.per_layer.len() {
            for entry in self.per_layer[layer as usize].locate_in_envelope_intersecting(&env) {
                let o = &self.obstacles[entry.idx];
                if obstacle_matches_ignore_net(&o.net, ignore_net) {
                    continue;
                }
                if o.blocks_segment(x1, y1, x2, y2) {
                    return Some(o);
                }
            }
        }
        for entry in self.all_layer.locate_in_envelope_intersecting(&env) {
            let o = &self.obstacles[entry.idx];
            if obstacle_matches_ignore_net(&o.net, ignore_net) {
                continue;
            }
            if o.blocks_segment(x1, y1, x2, y2) {
                return Some(o);
            }
        }
        None
    }

    /// Visibility check on a single copper layer that IGNORES all-layer
    /// obstacles (PTH pads, through vias). Used by the endpoint escape
    /// mechanism to allow stub edges that pass close to neighboring PTH
    /// pads — the router drops a via past them through the plated hole,
    /// which is not visible in the 2D signal-layer check.
    pub fn blocks_segment_on_layer_ignoring_pth(
        &self,
        ax: f64,
        ay: f64,
        bx: f64,
        by: f64,
        layer: u8,
        ignore_net: Option<&str>,
    ) -> bool {
        let env = AABB::from_corners([ax.min(bx), ay.min(by)], [ax.max(bx), ay.max(by)]);
        if (layer as usize) < self.per_layer.len() {
            for entry in self.per_layer[layer as usize].locate_in_envelope_intersecting(&env) {
                let o = &self.obstacles[entry.idx];
                if obstacle_matches_ignore_net(&o.net, ignore_net) {
                    continue;
                }
                if o.blocks_segment(ax, ay, bx, by) {
                    return true;
                }
            }
        }
        false
    }

    /// Iterate obstacles on the given layer (or all-layer obstacles).
    /// Used by VG construction to enumerate corners.
    pub fn obstacles_on_layer(&self, layer: u8) -> impl Iterator<Item = &Obstacle> {
        self.obstacles
            .iter()
            .filter(move |o| o.layer == layer || o.layer == LAYER_ALL)
    }

    /// All obstacles across all layers (for union-of-corners VG construction).
    pub fn all_obstacles(&self) -> &[Obstacle] {
        &self.obstacles
    }

    /// Return a new LayeredObstacles containing only obstacles whose AABB
    /// intersects the bounding box `(x_min, y_min, x_max, y_max)` expanded by
    /// `margin` on every side.
    ///
    /// This is the spatial pre-filter used by `route_one_net_3d` to keep VG
    /// construction from being O(N^2) over the entire board.
    pub fn filtered_to_bbox(
        &self,
        x_min: f64,
        y_min: f64,
        x_max: f64,
        y_max: f64,
        margin: f64,
    ) -> LayeredObstacles {
        let qx_min = x_min - margin;
        let qy_min = y_min - margin;
        let qx_max = x_max + margin;
        let qy_max = y_max + margin;
        let kept: Vec<Obstacle> = self
            .obstacles
            .iter()
            .filter(|o| {
                // AABB-vs-AABB overlap test
                o.x_max >= qx_min && o.x_min <= qx_max && o.y_max >= qy_min && o.y_min <= qy_max
            })
            .cloned()
            .collect();
        LayeredObstacles::new(kept)
    }

    /// True iff a via with this padstack fits at (cx, cy) without colliding with
    /// any obstacle on any layer the padstack spans (excluding own-net obstacles).
    pub fn via_fits_at(
        &self,
        cx: f64,
        cy: f64,
        padstack: &ViaPadstack,
        ignore_net: Option<&str>,
    ) -> bool {
        let r = padstack.keepout_radius();
        let env = rstar::AABB::from_corners([cx - r, cy - r], [cx + r, cy + r]);
        let lo_layer = padstack.from_layer.min(padstack.to_layer);
        let hi_layer = padstack.from_layer.max(padstack.to_layer);
        for layer in lo_layer..=hi_layer {
            if (layer as usize) >= self.per_layer.len() {
                continue;
            }
            for entry in self.per_layer[layer as usize].locate_in_envelope_intersecting(&env) {
                let o = &self.obstacles[entry.idx];
                if obstacle_matches_ignore_net(&o.net, ignore_net) {
                    continue;
                }
                if obstacle_overlaps_circle(o, cx, cy, r) {
                    return false;
                }
            }
            for entry in self.all_layer.locate_in_envelope_intersecting(&env) {
                let o = &self.obstacles[entry.idx];
                if obstacle_matches_ignore_net(&o.net, ignore_net) {
                    continue;
                }
                if obstacle_overlaps_circle(o, cx, cy, r) {
                    return false;
                }
            }
        }
        true
    }
}

/// A via padstack: spans `from_layer..=to_layer`, has a pad diameter and clearance ring.
#[derive(Debug, Clone)]
pub struct ViaPadstack {
    pub from_layer: u8,
    pub to_layer: u8,
    pub pad_diameter: f64,
    pub drill: f64,
    pub clearance: f64,
}

impl ViaPadstack {
    /// Half the keep-out radius (pad radius + clearance ring).
    pub fn keepout_radius(&self) -> f64 {
        self.pad_diameter / 2.0 + self.clearance
    }

    /// True iff this padstack spans the given layer.
    pub fn spans(&self, layer: u8) -> bool {
        let lo = self.from_layer.min(self.to_layer);
        let hi = self.from_layer.max(self.to_layer);
        layer >= lo && layer <= hi
    }
}

/// True iff a circle at (cx, cy) with radius r overlaps the obstacle's AABB.
fn obstacle_overlaps_circle(o: &Obstacle, cx: f64, cy: f64, r: f64) -> bool {
    // Closest point on the AABB to the circle center
    let nearest_x = cx.max(o.x_min).min(o.x_max);
    let nearest_y = cy.max(o.y_min).min(o.y_max);
    let dx = cx - nearest_x;
    let dy = cy - nearest_y;
    dx * dx + dy * dy < r * r
}

impl LayeredObstacles {
    /// Snapshot the current obstacle set into a fresh SpatialOracle.
    /// One-way conversion used during the rewrite transition; eventually
    /// the spatial oracle will replace this struct entirely.
    pub fn snapshot_oracle(&self) -> crate::spatial::SpatialOracle {
        use crate::spatial::{LayerObject, ObjectKind, SpatialOracle};
        let mut oracle = SpatialOracle::new();
        let n_layers = self.num_layers();
        for obs in self.all_obstacles() {
            let layers = if obs.layer == LAYER_ALL {
                (0..n_layers as u8).collect()
            } else {
                vec![obs.layer]
            };
            oracle.insert(LayerObject {
                id: 0, // auto-assign
                net: obs.net.clone(),
                kind: ObjectKind::Pad {
                    half_w: (obs.x_max - obs.x_min) / 2.0,
                    half_h: (obs.y_max - obs.y_min) / 2.0,
                },
                layers,
                bbox: (obs.x_min, obs.y_min, obs.x_max, obs.y_max),
            });
        }
        oracle
    }
}

impl LayeredObstacles {
    /// Build from a slice of (cx, cy, hw, hh, layer, net) tuples.
    /// Convenience for tests; production uses `new` with pre-built obstacles.
    pub fn from_pads(pads: &[(f64, f64, f64, f64, u8, String)], inflate: f64) -> Self {
        let obstacles: Vec<Obstacle> = pads
            .iter()
            .map(|(cx, cy, hw, hh, layer, net)| {
                Obstacle::from_pad(*cx, *cy, *hw, *hh, inflate, net, *layer)
            })
            .collect();
        LayeredObstacles::new(obstacles)
    }
}

#[cfg(test)]
mod runtime_layer_tests {
    use super::*;

    #[test]
    fn ignores_pseudo_pad_obstacle_for_own_net_segment_visibility() {
        let obstacles = LayeredObstacles::with_num_layers(
            2,
            vec![Obstacle::from_pad(
                0.0,
                0.0,
                0.15,
                0.95,
                0.0,
                "__pad_obstacle__HDMICN",
                0,
            )],
        );

        assert!(
            !obstacles
                .blocks_segment_on_layer_ignoring_pth(0.0, 0.0, 0.0, 0.45, 0, Some("HDMICN"),),
            "own pseudo pad should not block endpoint access for its real net"
        );
        assert!(
            obstacles.blocks_segment_on_layer_ignoring_pth(0.0, 0.0, 0.0, 0.45, 0, Some("HDMICP"),),
            "other-net pseudo pad should still block visibility"
        );
    }

    #[test]
    fn layered_obstacles_sized_for_6_layer_stackup() {
        let obs = LayeredObstacles::with_num_layers(6, Vec::new());
        assert_eq!(obs.num_layers(), 6);
        // Query each layer — all should return empty with no panic.
        for l in 0..6u8 {
            let obstacles_on_layer: Vec<_> = obs.iter_on_layer(l).collect();
            assert_eq!(obstacles_on_layer.len(), 0);
        }
    }
}
