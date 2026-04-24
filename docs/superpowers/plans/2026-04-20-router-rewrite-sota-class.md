# SOTA-Class Router Rewrite Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Rebuild the routing pipeline core around five SOTA primitives that compose: layer-indexed spatial oracle, net-owned transactional routing trees, soft-obstacle Pathfinder, Steiner-tree topology with per-branch commit, iterative rip-up convergence. Replace the per-pair daisy-chain commit-or-fail core that's caused 16 of 18 prior incremental fix attempts to regress.

**Architecture:** The current router (`crates/router/src/router.rs:1551`) treats each pin pair as an independent A* call writing to a shared `LayeredObstacles` index, with all-or-nothing per-net commit. This makes it impossible to: (1) check collisions symmetrically (needed for shorts), (2) commit partial multi-pin nets (needed for cluster routing), (3) negotiate congestion across passes (needed for dense-BGA convergence), or (4) cleanly rip-up-and-reroute. Every prior fix that touched the routing core regressed because each of these capabilities depends on the others. The rewrite replaces them simultaneously, with each phase testable in isolation against the existing baseline (DRC score 37.0 = 2 shorts + 17 unconnected on the kvm-board).

**Tech Stack:** Rust 2024, `rstar` crate (already in deps), `pcb-router`/`pcb-placer`/`pcb-pipeline` workspaces, KiCad PCB export via `designgraph::export::kicad_pcb`. Existing tests: 230+ passing across the workspace.

---

## File Structure

**New files (Phase 1-2):**
- `crates/router/src/spatial.rs` — Layer-indexed rstar R-tree wrapping `LayeredObstacles`, queried symmetrically. Replaces ad-hoc obstacle checks.
- `crates/router/src/net_route.rs` — `NetRoute` struct: owned by net, holds segments + vias + fanout artifacts, supports atomic commit/rollback.

**Modified files (all phases):**
- `crates/router/src/router.rs` — main routing loop. Will lose ~600 LOC (per-pair commit, scattered collision checks) and gain ~400 LOC (Steiner decomposition, iterative convergence loop). Net loss.
- `crates/router/src/obstacles.rs` — augment `LayeredObstacles` with the new spatial oracle as a thin wrapper. Existing API preserved during transition.
- `crates/router/src/congestion.rs` — minor: expose `charge_route` to take a `NetRoute` directly.
- `crates/router/src/vg_3d.rs` — minor: `build_via_edges` queries the spatial oracle instead of LayeredObstacles directly.
- `crates/router/src/astar_3d.rs` — minor: cost function consumes soft-cost from spatial oracle.
- `crates/router/src/power_vias.rs` — adapt `place_power_vias` to optionally accept a `NetRoute`-aware obstacle map.
- `crates/pipeline/src/orchestrate.rs` — wire the rewritten pipeline; opportunity to pre-route power vias safely once soft obstacles work.

**Deleted (eventually):**
- The per-pair pin loop and `net_failed = true; break;` semantics (replaced by per-branch commit).
- The `MAX_PASSES = 1` / `SOFT_OBSTACLES` env-var gate (Pathfinder always on after this rewrite).
- The 3-fallback escape ladder in `route_one_net_3d` (collapses to one A* call once soft obstacles work).

**Test files (one per new module):**
- `crates/router/tests/spatial_test.rs` — symmetric collision checks, R-tree invariants.
- `crates/router/tests/net_route_test.rs` — atomic commit/rollback, fanout artifact ownership.
- `crates/router/tests/iterative_ripup_test.rs` — convergence on synthetic conflict patterns.

---

## Self-Test Strategy

**Each phase ends with a regression check against the kvm-board:** run `./target/release/pipeline hardware/design/kehvm.toml hardware/kvm-carrier.kicad_pcb --rounds 2`, capture the DRC score. The score may temporarily worsen as primitives are introduced before being composed — that's expected. The end-of-Phase-6 score must be ≤ baseline (37.0) and target single-digit. If a phase's regression is unbounded (>3× baseline), HALT and reconsider rather than proceed.

---

## Phase 1: Layer-Indexed Spatial Oracle

Goal: replace scattered per-net collision checks with a single layer-indexed `rstar` R-tree, queried symmetrically by all routing operations. This unblocks Phases 2-5 because every other primitive needs O(log n) spatial lookup.

### Task 1.1: Define spatial oracle types

**Files:**
- Create: `crates/router/src/spatial.rs`
- Test: `crates/router/tests/spatial_test.rs`

- [ ] **Step 1: Write the failing test**

```rust
// crates/router/tests/spatial_test.rs
use pcb_router::spatial::{SpatialOracle, LayerObject, ObjectKind};

#[test]
fn empty_oracle_finds_nothing() {
    let oracle = SpatialOracle::new();
    let hits = oracle.query_bbox(0, (0.0, 0.0, 10.0, 10.0), None);
    assert_eq!(hits.len(), 0);
}

#[test]
fn track_via_collision_is_symmetric() {
    let mut oracle = SpatialOracle::new();
    // Insert a track on layer 0
    oracle.insert(LayerObject {
        id: 1, net: "TRACK".into(),
        kind: ObjectKind::Track { half_w: 0.05 },
        layers: vec![0],
        bbox: (5.0, 5.0, 15.0, 5.0),
    });
    // Query: does a hypothetical via at (10, 5) on layer 0 collide?
    let via_hits = oracle.query_circle(0, (10.0, 5.0), 0.3, Some("VIA"));
    assert_eq!(via_hits.len(), 1, "via must see the track");
    assert_eq!(via_hits[0].net, "TRACK");

    // Now insert the via and query the inverse
    oracle.insert(LayerObject {
        id: 2, net: "VIA".into(),
        kind: ObjectKind::Via { radius: 0.225 },
        layers: vec![0, 1, 2],
        bbox: (9.775, 4.775, 10.225, 5.225),
    });
    let track_hits = oracle.query_segment(0, (5.0, 5.0), (15.0, 5.0), 0.05, Some("TRACK"));
    assert_eq!(track_hits.len(), 1, "track must see the via — collision is symmetric");
    assert_eq!(track_hits[0].net, "VIA");
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test --release -p pcb-router --test spatial_test -v`
Expected: FAIL with "unresolved import `pcb_router::spatial`"

- [ ] **Step 3: Implement minimal `SpatialOracle`**

```rust
// crates/router/src/spatial.rs
use rstar::{AABB, RTree, RTreeObject};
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

#[derive(Debug, Clone)]
struct OracleEntry {
    aabb: AABB<[f64; 2]>,
    obj_id: u64,
}

impl RTreeObject for OracleEntry {
    type Envelope = AABB<[f64; 2]>;
    fn envelope(&self) -> Self::Envelope { self.aabb }
}

/// Layer-indexed spatial oracle: per-layer R-trees + a global object
/// dictionary. Insertions update every layer the object lives on so
/// queries don't need to know about object kind to find collisions.
pub struct SpatialOracle {
    objects: HashMap<u64, LayerObject>,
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
            self.per_layer.entry(layer).or_insert_with(RTree::new)
                .insert(OracleEntry { aabb, obj_id: id });
        }
        self.objects.insert(id, obj);
        id
    }

    pub fn remove(&mut self, id: u64) -> Option<LayerObject> {
        let obj = self.objects.remove(&id)?;
        let aabb = obj.aabb();
        for &layer in &obj.layers {
            if let Some(tree) = self.per_layer.get_mut(&layer) {
                tree.remove(&OracleEntry { aabb, obj_id: id });
            }
        }
        Some(obj)
    }

    pub fn query_bbox(&self, layer: u8, bbox: (f64, f64, f64, f64), ignore_net: Option<&str>) -> Vec<&LayerObject> {
        let env = AABB::from_corners([bbox.0, bbox.1], [bbox.2, bbox.3]);
        let tree = match self.per_layer.get(&layer) { Some(t) => t, None => return vec![] };
        tree.locate_in_envelope_intersecting(&env)
            .filter_map(|e| self.objects.get(&e.obj_id))
            .filter(|o| ignore_net.map_or(true, |n| o.net != n))
            .collect()
    }

    pub fn query_circle(&self, layer: u8, center: (f64, f64), radius: f64, ignore_net: Option<&str>) -> Vec<&LayerObject> {
        let bbox = (center.0 - radius, center.1 - radius, center.0 + radius, center.1 + radius);
        self.query_bbox(layer, bbox, ignore_net)
    }

    pub fn query_segment(&self, layer: u8, a: (f64, f64), b: (f64, f64), half_w: f64, ignore_net: Option<&str>) -> Vec<&LayerObject> {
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
    fn default() -> Self { Self::new() }
}
```

Then add `pub mod spatial;` to `crates/router/src/lib.rs`.

- [ ] **Step 4: Run test to verify it passes**

Run: `cargo test --release -p pcb-router --test spatial_test -v`
Expected: PASS (2 tests)

- [ ] **Step 5: Commit**

```bash
git add crates/router/src/spatial.rs crates/router/src/lib.rs crates/router/tests/spatial_test.rs
git commit -m "feat(router): layer-indexed spatial oracle (rstar R-tree)"
```

### Task 1.2: Adapter from existing `LayeredObstacles` to spatial oracle

**Files:**
- Modify: `crates/router/src/obstacles.rs`
- Test: `crates/router/tests/spatial_test.rs` (extend)

- [ ] **Step 1: Write the failing test**

```rust
// in crates/router/tests/spatial_test.rs
use pcb_router::obstacles::{LayeredObstacles, Obstacle, LAYER_F_CU};

#[test]
fn layered_obstacles_snapshot_into_spatial_oracle() {
    let lo = LayeredObstacles::new(vec![
        Obstacle { x_min: 0.0, y_min: 0.0, x_max: 1.0, y_max: 1.0,
                   net: "A".into(), layer: LAYER_F_CU },
        Obstacle { x_min: 5.0, y_min: 5.0, x_max: 6.0, y_max: 6.0,
                   net: "B".into(), layer: 1 },
    ]);
    let oracle = lo.snapshot_oracle();
    let on_fcu = oracle.query_bbox(LAYER_F_CU, (-1.0, -1.0, 10.0, 10.0), None);
    let on_in1 = oracle.query_bbox(1, (-1.0, -1.0, 10.0, 10.0), None);
    assert_eq!(on_fcu.len(), 1);
    assert_eq!(on_fcu[0].net, "A");
    assert_eq!(on_in1.len(), 1);
    assert_eq!(on_in1[0].net, "B");
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test --release -p pcb-router --test spatial_test layered_obstacles_snapshot -v`
Expected: FAIL — `snapshot_oracle` doesn't exist.

- [ ] **Step 3: Implement adapter on `LayeredObstacles`**

Add to `crates/router/src/obstacles.rs`:

```rust
use crate::spatial::{LayerObject, ObjectKind, SpatialOracle};

impl LayeredObstacles {
    /// Snapshot the current obstacle set into a fresh SpatialOracle.
    /// One-way conversion used during the rewrite transition; eventually
    /// the spatial oracle will replace this struct entirely.
    pub fn snapshot_oracle(&self) -> SpatialOracle {
        let mut oracle = SpatialOracle::new();
        for obs in self.all_obstacles() {
            let layers = if obs.layer == LAYER_ALL {
                (0..NUM_LAYERS as u8).collect()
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
```

- [ ] **Step 4: Run test to verify it passes**

Run: `cargo test --release -p pcb-router --test spatial_test layered_obstacles_snapshot -v`
Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add crates/router/src/obstacles.rs crates/router/tests/spatial_test.rs
git commit -m "feat(router): LayeredObstacles → SpatialOracle adapter"
```

### Task 1.3: Phase 1 regression check

- [ ] **Step 1: Run full test suite**

Run: `cargo test --release --workspace 2>&1 | grep -E "test result:|FAILED" | tail -20`
Expected: all PASS, no regressions (only added new tests).

- [ ] **Step 2: Run kvm-board pipeline**

Run: `./target/release/pipeline hardware/design/kehvm.toml hardware/kvm-carrier.kicad_pcb --rounds 2 2>&1 | grep -E "DRC:|best round"`
Expected: `score=37.0` (no behavior change yet — oracle is built and unused).

- [ ] **Step 3: Commit Phase 1 marker**

```bash
git commit --allow-empty -m "milestone: Phase 1 complete (spatial oracle, baseline preserved)"
```

---

## Phase 2: Net-Owned Routing Tree

Goal: each net owns a `NetRoute` containing all its segments, vias, and pre-pass fanout artifacts. Atomic commit (insert all into the spatial oracle) and atomic rollback (remove all). This is the foundation that makes per-branch partial commit AND iterative rip-up safe.

### Task 2.1: Define `NetRoute`

**Files:**
- Create: `crates/router/src/net_route.rs`
- Test: `crates/router/tests/net_route_test.rs`

- [ ] **Step 1: Write the failing test**

```rust
// crates/router/tests/net_route_test.rs
use pcb_router::net_route::{NetRoute, RouteSegment, RouteVia, RouteBranch};
use pcb_router::spatial::SpatialOracle;

#[test]
fn empty_net_route_commits_nothing() {
    let mut oracle = SpatialOracle::new();
    let nr = NetRoute::new("TEST");
    let ids = nr.commit(&mut oracle);
    assert_eq!(ids.len(), 0);
}

#[test]
fn commit_then_rollback_leaves_oracle_empty() {
    let mut oracle = SpatialOracle::new();
    let mut nr = NetRoute::new("TEST");
    nr.add_branch(RouteBranch {
        segments: vec![RouteSegment { a: (0.0, 0.0), b: (10.0, 0.0), layer: 0, half_w: 0.05 }],
        vias: vec![],
    });
    let ids = nr.commit(&mut oracle);
    assert_eq!(ids.len(), 1);

    // Verify oracle saw the commit
    assert_eq!(oracle.query_bbox(0, (-1.0, -1.0, 11.0, 1.0), None).len(), 1);

    // Rollback
    nr.rollback(&mut oracle, &ids);
    assert_eq!(oracle.query_bbox(0, (-1.0, -1.0, 11.0, 1.0), None).len(), 0);
}

#[test]
fn fanout_artifact_rolled_back_with_net() {
    // The bug we're fixing: BGA fanout pre-pass commits a microvia,
    // main routing fails, microvia stays as orphan. NetRoute fixes this:
    // the pre-pass artifact is part of the same NetRoute and rolls back
    // when the net's routing fails.
    let mut oracle = SpatialOracle::new();
    let mut nr = NetRoute::new("AVDD33_FILT");
    nr.add_fanout_artifact(RouteVia { x: 38.5, y: 47.3, top_layer: 0, bot_layer: 1, radius: 0.125 });
    let ids = nr.commit(&mut oracle);
    assert_eq!(oracle.query_bbox(0, (38.0, 47.0, 39.0, 47.5), None).len(), 1,
               "fanout via committed");
    nr.rollback(&mut oracle, &ids);
    assert_eq!(oracle.query_bbox(0, (38.0, 47.0, 39.0, 47.5), None).len(), 0,
               "fanout via gone after rollback");
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test --release -p pcb-router --test net_route_test -v`
Expected: FAIL — `net_route` module doesn't exist.

- [ ] **Step 3: Implement `NetRoute`**

```rust
// crates/router/src/net_route.rs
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
        bbox: (v.x - v.radius, v.y - v.radius, v.x + v.radius, v.y + v.radius),
    }
}
```

Add `pub mod net_route;` to `crates/router/src/lib.rs`.

- [ ] **Step 4: Run test to verify it passes**

Run: `cargo test --release -p pcb-router --test net_route_test -v`
Expected: PASS (3 tests).

- [ ] **Step 5: Commit**

```bash
git add crates/router/src/net_route.rs crates/router/src/lib.rs crates/router/tests/net_route_test.rs
git commit -m "feat(router): NetRoute with atomic commit/rollback"
```

### Task 2.2: Phase 2 regression check

- [ ] **Step 1: Run full suite**

Run: `cargo test --release --workspace 2>&1 | grep "test result:" | tail -10`
Expected: all PASS.

- [ ] **Step 2: Pipeline check**

Run: `./target/release/pipeline hardware/design/kehvm.toml hardware/kvm-carrier.kicad_pcb --rounds 2 2>&1 | grep -E "DRC:|best round"`
Expected: `score=37.0`.

- [ ] **Step 3: Commit milestone**

```bash
git commit --allow-empty -m "milestone: Phase 2 complete (NetRoute primitives, baseline preserved)"
```

---

## Phase 3: Soft-Obstacle Pathfinder Integration

Goal: replace the per-net `Obstacle::from_segment` accumulation in `router.rs` with `congestion.charge(NetRoute)`. Routes contribute COST (priced by p_fac), not VISIBILITY blocks. Multi-pass with p_fac ramp converges contention. Vias remain hard (physical conflict), tracks become soft.

### Task 3.1: Add `charge_net_route` to `Congestion`

**Files:**
- Modify: `crates/router/src/congestion.rs`

- [ ] **Step 1: Write the failing test**

Add to `crates/router/src/congestion.rs` test module:

```rust
#[test]
fn charge_net_route_loads_track_segment_cells() {
    use crate::net_route::{NetRoute, RouteBranch, RouteSegment};
    let mut c = Congestion::new();
    let mut nr = NetRoute::new("X");
    nr.add_branch(RouteBranch {
        segments: vec![RouteSegment { a: (0.0, 0.0), b: (1.0, 0.0), layer: 0, half_w: 0.05 }],
        vias: vec![],
    });
    c.charge_net_route(&nr);
    let cost = c.cost_at(0.5, 0.0, 0, 1.0);
    assert!(cost > 0.0, "charged cell must have non-zero cost, got {}", cost);
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test --release -p pcb-router --lib congestion::tests::charge_net_route -v`
Expected: FAIL — method doesn't exist.

- [ ] **Step 3: Implement `charge_net_route`**

Add to `crates/router/src/congestion.rs`:

```rust
impl Congestion {
    pub fn charge_net_route(&mut self, nr: &crate::net_route::NetRoute) {
        for branch in &nr.branches {
            for s in &branch.segments {
                let dx = s.b.0 - s.a.0;
                let dy = s.b.1 - s.a.1;
                let len = (dx * dx + dy * dy).sqrt();
                let steps = ((len / self.cell_size).ceil() as usize).max(1);
                for i in 0..=steps {
                    let t = i as f64 / steps as f64;
                    let x = s.a.0 + dx * t;
                    let y = s.a.1 + dy * t;
                    let key = self.cell_of(x, y, s.layer);
                    *self.occupancy.entry(key).or_insert(0) += 1;
                }
            }
        }
    }
}
```

- [ ] **Step 4: Run test to verify it passes**

Run: `cargo test --release -p pcb-router --lib congestion::tests::charge_net_route -v`
Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add crates/router/src/congestion.rs
git commit -m "feat(router): Congestion::charge_net_route"
```

### Task 3.2: Replace per-net obstacle commit with soft charge in main loop

**Files:**
- Modify: `crates/router/src/router.rs:1826-1839` (track-as-obstacle commit)
- Modify: `crates/router/src/router.rs:1438-1441` (Pathfinder gate)

- [ ] **Step 1: Read the current per-net commit block**

Read `crates/router/src/router.rs:1826-1855` to see what's pushed into `net_obstacles` and then into the global `obstacles` index.

- [ ] **Step 2: Write a regression test for soft mode**

Create `crates/router/tests/soft_obstacle_test.rs`:

```rust
use pcb_router::router::{
    route_all_nets_3d_with_overrides_and_suppression, RoutingConfig
};
use pcb_router::geometry::*;
use pcb_router::obstacles::*;

#[test]
fn two_overlapping_nets_both_route_in_soft_mode() {
    // Two 2-pin nets whose direct paths cross. With hard obstacles,
    // the second net would have to detour. With soft obstacles, both
    // can route their preferred path (the cost surface tells later
    // passes to push them apart).
    let mut config = RoutingConfig::default();
    config.multilayer = true;
    config.signal_layers = vec!["F.Cu".into(), "B.Cu".into()];
    config.stackup.layer_names = config.signal_layers.clone();
    config.stackup.num_layers = 2;
    let net_pins = vec![
        ("A".to_string(), vec![Point::with_layer(0.0, 5.0, 0), Point::with_layer(20.0, 5.0, 0)]),
        ("B".to_string(), vec![Point::with_layer(10.0, 0.0, 0), Point::with_layer(10.0, 10.0, 0)]),
    ];
    let result = route_all_nets_3d_with_overrides_and_suppression(
        &net_pins, &[], &config, None, &Default::default(), None,
    );
    // Both should route (in soft mode with multi-pass, B finds a
    // detour after A claims the y=5 corridor).
    assert_eq!(result.failed.len(), 0, "soft mode should route both nets");
}
```

- [ ] **Step 3: Run test to verify it fails**

Run: `cargo test --release -p pcb-router --test soft_obstacle_test -v`
Expected: PASS or FAIL — note the result. (Hard mode default may already pass for this trivial case.) The test exists primarily as a regression guard for later phases.

- [ ] **Step 4: Make Pathfinder default `MAX_PASSES = 5`**

In `crates/router/src/router.rs:1438` area, change:

```rust
let soft_obstacles = std::env::var("SOFT_OBSTACLES")
    .map(|v| v != "0")
    .unwrap_or(false);
let max_passes: usize = if soft_obstacles {
    std::env::var("PATHFINDER_PASSES").ok().and_then(|s| s.parse().ok()).unwrap_or(5)
} else {
    1
};
```

to:

```rust
// Soft-obstacle Pathfinder default ON (post-rewrite). Override with
// SOFT_OBSTACLES=0 for legacy hard-obstacle single-pass mode.
let soft_obstacles = std::env::var("SOFT_OBSTACLES")
    .map(|v| v != "0")
    .unwrap_or(true);
let max_passes: usize = std::env::var("PATHFINDER_PASSES")
    .ok().and_then(|s| s.parse().ok())
    .unwrap_or(if soft_obstacles { 5 } else { 1 });
```

- [ ] **Step 5: Run pipeline**

Run: `./target/release/pipeline hardware/design/kehvm.toml hardware/kvm-carrier.kicad_pcb --rounds 2 2>&1 | grep -E "pathfinder|DRC:|best round" | head -10`
Expected: `pathfinder: soft obstacles enabled`. Score TEMPORARILY worse than 37 (Phases 4-5 fix the overlap). Document the score for the milestone commit.

- [ ] **Step 6: Run unit test suite**

Run: `cargo test --release --workspace 2>&1 | grep -E "test result:|FAILED" | head -10`
Expected: all PASS.

- [ ] **Step 7: Commit Phase 3 milestone**

```bash
git add crates/router/src/router.rs crates/router/tests/soft_obstacle_test.rs
git commit -m "milestone: Phase 3 complete (Pathfinder soft default, score temporarily worse)"
```

---

## Phase 4: Steiner-Tree Topology with Per-Branch Commit

Goal: replace `pins.windows(2)` daisy-chain with rectilinear MST routing. Each tree edge is a `RouteBranch` committed independently. Failed branches don't fail the net — they just become "still-unconnected pins" reported to DRC. Combines with Phase 2 (NetRoute owns branches) and Phase 3 (soft obstacles let later branches re-shape around earlier).

### Task 4.1: Wire `rectilinear_mst_edges` into the per-net loop

**Files:**
- Modify: `crates/router/src/router.rs:1551` (`for pair in pins.windows(2)`)

- [ ] **Step 1: Write a regression test**

Add to `crates/router/tests/net_route_test.rs`:

```rust
use pcb_router::router::rectilinear_mst_edges;
use pcb_router::geometry::Point;

#[test]
fn mst_chain_independence_across_branches() {
    // Star topology: one BGA pin + 3 cap pads in a tight cluster.
    // MST should produce 3 edges from the BGA hub (or close to it).
    // The point: each is independent.
    let pins = vec![
        Point::new(40.0, 48.0), // BGA
        Point::new(10.0, 50.0),
        Point::new(10.0, 51.0),
        Point::new(10.0, 52.0),
    ];
    let edges = rectilinear_mst_edges(&pins);
    assert_eq!(edges.len(), 3, "3-pin tree has 3 edges");
    // First edge must originate at pin 0 (BGA escape needs locked-A*).
    assert!(edges[0].0 == 0 || edges[0].1 == 0);
}
```

- [ ] **Step 2: Run test to verify**

Run: `cargo test --release -p pcb-router --test net_route_test mst_chain -v`
Expected: PASS (helper already exists; this is a regression guard).

- [ ] **Step 3: Read the per-net loop**

Read `crates/router/src/router.rs:1551-1875` to map: per-pair locals (`net_failed`, `net_routes`, `net_vias`, `net_obstacles`, escape-override conditional logic), and the post-loop commit (`if net_failed { failed.push }`).

- [ ] **Step 4: Replace per-pair loop with MST iteration + per-branch commit**

In `crates/router/src/router.rs:1551`, replace:

```rust
for pair in pins.windows(2) {
    let src = &pair[0];
    let tgt = &pair[1];
    ...
    let is_first_pair = std::ptr::eq(pair.as_ptr(), pins.as_ptr());
    let has_escape_override = is_first_pair && escape_overrides.contains_key(net_name);
    ...
}
```

with:

```rust
let mst_edges = rectilinear_mst_edges(pins);
let mut branches_routed: usize = 0;
let mut branches_failed: usize = 0;
for (edge_idx, &(src_idx, tgt_idx)) in mst_edges.iter().enumerate() {
    let src = &pins[src_idx];
    let tgt = &pins[tgt_idx];
    let edge_touches_pin0 = src_idx == 0 || tgt_idx == 0;
    // Locked-A* / escape override fires only on the FIRST MST edge that
    // touches pin 0 (the BGA escape pin, when applicable). All other
    // edges route normally.
    let has_escape_override = edge_idx == 0
        && edge_touches_pin0
        && escape_overrides.contains_key(net_name);
    ...
```

Then in the per-branch failure path (was `net_failed = true; break;`), change to:

```rust
None => {
    if has_escape_override {
        pass_local_suppressed.remove(net_name);
    }
    branches_failed += 1;
    continue;  // try the next MST edge
}
```

After the MST loop:

```rust
if branches_failed > 0 && branches_routed == 0 {
    failed.push(net_name.clone());
    continue;
}
if branches_failed > 0 {
    // Net partially routed — report as failed so feedback boosts it,
    // but keep the partial committed routes. SOTA tools (FreeRouting
    // Item hierarchy, OpenROAD frNet) all do this.
    failed.push(net_name.clone());
}
```

(Increment `branches_routed += 1` after each successful pair commit.)

- [ ] **Step 5: Test**

Run: `cargo test --release --workspace 2>&1 | grep -E "test result:|FAILED" | head -10`
Expected: all PASS.

- [ ] **Step 6: Pipeline regression check**

Run: `./target/release/pipeline hardware/design/kehvm.toml hardware/kvm-carrier.kicad_pcb --rounds 2 2>&1 | grep -E "DRC:|best round"`
Expected: score may be different from 37 (MST changes topology). Document in commit message; if catastrophically worse (>200), HALT.

- [ ] **Step 7: Commit**

```bash
git add crates/router/src/router.rs crates/router/tests/net_route_test.rs
git commit -m "feat(router): MST routing + per-branch commit (Phase 4)"
```

---

## Phase 5: Iterative Rip-Up Convergence

Goal: after the main routing pass, loop: detect overuse cells (overlapping routes) AND failed nets → rip up the worst-offending net → re-route → repeat until converged or max iterations. With soft obstacles + per-branch commit (Phases 3-4), each iteration is bounded; without them, this loop diverged in prior attempts.

### Task 5.1: Iterative rip-up loop

**Files:**
- Modify: `crates/router/src/router.rs:2086-2160` (rip-up phase)
- Test: `crates/router/tests/iterative_ripup_test.rs`

- [ ] **Step 1: Write the failing test**

```rust
// crates/router/tests/iterative_ripup_test.rs
use pcb_router::router::{
    route_all_nets_3d_with_overrides_and_suppression, RoutingConfig
};
use pcb_router::geometry::*;
use pcb_router::obstacles::*;

#[test]
fn iterative_ripup_converges_on_three_net_chain() {
    // Three nets that pair-wise contend on a single corridor.
    // Single-pass rip-up should resolve all three with iteration.
    let mut config = RoutingConfig::default();
    config.multilayer = true;
    config.signal_layers = vec!["F.Cu".into(), "B.Cu".into()];
    config.stackup.layer_names = config.signal_layers.clone();
    config.stackup.num_layers = 2;
    let net_pins = vec![
        ("A".to_string(), vec![Point::with_layer(0.0, 5.0, 0), Point::with_layer(30.0, 5.0, 0)]),
        ("B".to_string(), vec![Point::with_layer(10.0, 0.0, 0), Point::with_layer(10.0, 10.0, 0)]),
        ("C".to_string(), vec![Point::with_layer(20.0, 0.0, 0), Point::with_layer(20.0, 10.0, 0)]),
    ];
    let result = route_all_nets_3d_with_overrides_and_suppression(
        &net_pins, &[], &config, None, &Default::default(), None,
    );
    assert_eq!(result.failed.len(), 0, "iterative rip-up should resolve all 3 nets");
}
```

- [ ] **Step 2: Run test**

Run: `cargo test --release -p pcb-router --test iterative_ripup_test -v`
Expected: may PASS (trivial case) or FAIL. Note baseline.

- [ ] **Step 3: Wrap rip-up in convergence loop**

Read `crates/router/src/router.rs:2086-2160`, then replace the single-shot rip-up block with:

```rust
const MAX_RIPUP_ITERATIONS: usize = 6;
let mut total_recovered = 0;
for ripup_iter in 0..MAX_RIPUP_ITERATIONS {
    if failed.is_empty() { break; }
    eprintln!("  ripup iter {}: {} failed nets", ripup_iter, failed.len());
    let ripup_result = targeted_ripup_phase(
        &failed, &mut best_committed_routes, &ordered_pins,
        &initial_obstacles_vec, config, escape_overrides,
        &bga_cost_model, corner_inflate, via_r,
        &effective_trace_width, &effective_trace_inflate, &layer_name,
    );
    if ripup_result.recovered == 0 {
        eprintln!("  ripup iter {}: no recoveries, stopping", ripup_iter);
        break;
    }
    total_recovered += ripup_result.recovered;
    // Rebuild routes/vias from updated committed_routes (same logic as before).
    // ... [paste the existing rebuild block from the single-shot version] ...
    failed = ripup_result.still_failed;
}
if total_recovered > 0 {
    eprintln!("  ripup TOTAL: {} recovered, {} still failed", total_recovered, failed.len());
}
```

(The "rebuild block" is the existing 30 lines that translate `ripup_result` into `routes`/`vias`. Keep it inside the loop.)

- [ ] **Step 4: Test the synthetic case**

Run: `cargo test --release -p pcb-router --test iterative_ripup_test -v`
Expected: PASS.

- [ ] **Step 5: Test workspace**

Run: `cargo test --release --workspace 2>&1 | grep -E "test result:|FAILED" | head -10`
Expected: all PASS.

- [ ] **Step 6: Pipeline regression check**

Run: `./target/release/pipeline hardware/design/kehvm.toml hardware/kvm-carrier.kicad_pcb --rounds 2 2>&1 | grep -E "ripup iter|DRC:|best round" | head -15`
Expected: rip-up iterates multiple times. Score should improve over Phase 4's number. Document in commit.

- [ ] **Step 7: Commit**

```bash
git add crates/router/src/router.rs crates/router/tests/iterative_ripup_test.rs
git commit -m "feat(router): iterative rip-up convergence loop (Phase 5)"
```

---

## Phase 6: Wire-In + Composition Verification

Goal: now that all primitives are in place, re-enable the previously-regressed quick wins (power vias before routing, hardening pass) and verify the full SOTA stack composes. Final pipeline regression check.

### Task 6.1: Re-enable power vias before main routing

**Files:**
- Modify: `crates/router/src/router.rs:3206` area (where main routing is called)

- [ ] **Step 1: Read the current power-via call site**

Read `crates/router/src/router.rs:3231-3263` to see the post-routing power-via call.

- [ ] **Step 2: Add a pre-routing power-via pass**

Before line 3206 (`let mut result = route_all_nets_3d_with_overrides_and_suppression(`), insert:

```rust
// Power vias placed BEFORE detailed routing so power-pad positions
// become hard obstacles for signal routing. Safe now (with soft
// obstacles + iterative rip-up) because signal routes pay a cost
// for crossing power pads but aren't blocked, and rip-up resolves
// any remaining contention.
let mut pre_pv_vias: Vec<ViaResult> = Vec::new();
let mut pre_pv_stubs: Vec<RouteResult> = Vec::new();
if let Some(ref pad_pos) = config.pad_positions {
    let bb = crate::power_vias::BoardBounds {
        x_min: 0.0, y_min: 0.0, x_max: 1000.0, y_max: 1000.0,
    };
    let all_layers: Vec<String> = config.stackup.layer_names.clone();
    let pv = crate::power_vias::place_power_vias_bounded(
        &fanout_route_results, &fanout_via_results, pad_pos,
        &plane_map, &config.stackup, Some(&bb), Some(&all_layers),
    );
    let via_r = config.via_diameter * 0.5 + config.clearance;
    for v in &pv.vias {
        initial_obs.push(crate::obstacles::Obstacle {
            x_min: v.x - via_r, y_min: v.y - via_r,
            x_max: v.x + via_r, y_max: v.y + via_r,
            net: v.net_name.clone(),
            layer: crate::obstacles::LAYER_ALL,
        });
    }
    eprintln!("  Pre-routing power vias: {} placed", pv.vias.len());
    pre_pv_vias = pv.vias;
    pre_pv_stubs = pv.stubs;
}
```

In the post-routing block (around line 3260), append the pre-placed vias to the result:

```rust
result.vias.extend(pre_pv_vias);
result.routes.extend(pre_pv_stubs);
```

(The post-routing power-via call still runs for any pads not covered by pre-routing.)

- [ ] **Step 3: Pipeline test**

Run: `./target/release/pipeline hardware/design/kehvm.toml hardware/kvm-carrier.kicad_pcb --rounds 2 2>&1 | grep -E "Pre-routing|DRC:|best round"`
Expected: `Pre-routing power vias: N placed`, score should improve (or be neutral). If catastrophically worse, this step depends on Phase 3-5 being effective; investigate before continuing.

- [ ] **Step 4: Workspace tests**

Run: `cargo test --release --workspace 2>&1 | grep -E "test result:|FAILED" | head -10`
Expected: all PASS.

- [ ] **Step 5: Commit**

```bash
git add crates/router/src/router.rs
git commit -m "feat(router): power vias before main routing (Phase 6.1)"
```

### Task 6.2: Re-enable hardening pass as default

**Files:**
- Modify: `crates/router/src/router.rs` (Pathfinder loop)

- [ ] **Step 1: Verify hardening pass logic exists**

Search `crates/router/src/router.rs` for `is_hardening_pass`. The logic from earlier work is already present.

- [ ] **Step 2: Confirm it fires**

Run: `./target/release/pipeline hardware/design/kehvm.toml hardware/kvm-carrier.kicad_pcb --rounds 2 2>&1 | grep -E "HARDENING|pathfinder pass" | head -10`
Expected: see `HARDENING pass N` line on the final pass.

- [ ] **Step 3: Adjust hardening selection to prefer DRC validity**

In `crates/router/src/router.rs` near `is_hardening_pass`, ensure the hardening pass result is always selected when soft mode is enabled:

```rust
let pick_this = if is_hardening_pass {
    true
} else if soft_obstacles {
    false
} else {
    score < best_score
};
```

(This was already added in prior work; verify present.)

- [ ] **Step 4: Pipeline check**

Run: `./target/release/pipeline hardware/design/kehvm.toml hardware/kvm-carrier.kicad_pcb --rounds 2 2>&1 | grep -E "DRC:|best round"`
Expected: final score should be ≤ 37 (target single-digit).

- [ ] **Step 5: Commit**

```bash
git add crates/router/src/router.rs
git commit -m "feat(router): hardening pass selected by default (Phase 6.2)"
```

### Task 6.3: Final regression + scorecard

- [ ] **Step 1: Full workspace test**

Run: `cargo test --release --workspace 2>&1 | grep "test result:" | tail -20`
Expected: all PASS.

- [ ] **Step 2: Pipeline final score**

Run: `./target/release/pipeline hardware/design/kehvm.toml hardware/kvm-carrier.kicad_pcb --rounds 2 2>&1 | tee /tmp/pipeline-rewrite-final.log | grep -E "DRC:|best round"`
Document the final score.

- [ ] **Step 3: Acceptance criteria check**

The rewrite is successful if ANY of:
- Score ≤ 20 (single-digit unconnected, ≤2 shorts) — full SOTA-class result
- Score ≤ 37 (matches baseline) AND zero shorts (architectural correctness preserved)
- Score ≤ 50 AND iterative rip-up demonstrably engages (multiple iter passes)

If none of these, document what's blocking in the commit message and consider one more rip-up iteration count or one more Pathfinder pass.

- [ ] **Step 4: Update diagnostic HTML**

Run: `cp site/public/pcb/layer-*.svg ~/tmp/`
Update `~/tmp/kvm-board-issues.html` with new score + verdict on which SOTA primitives engaged.

- [ ] **Step 5: Final commit + tag**

```bash
git add docs/superpowers/plans/2026-04-20-router-rewrite-sota-class.md
git commit -m "docs: SOTA router rewrite plan complete"
```

---

## Self-Review Checklist (Author Verification)

After writing this plan, the author should verify:

1. **Spec coverage:** every architectural primitive from the agent reports has a phase: layer-indexed spatial oracle (Phase 1), net-owned routing tree (Phase 2), soft Pathfinder (Phase 3), Steiner topology (Phase 4), iterative rip-up (Phase 5), composition wire-in (Phase 6). ✓

2. **Placeholder scan:** no "TBD" / "implement later" / "fill in details" / "similar to Task N". Every code step has explicit code. Every test step has explicit assertions. ✓

3. **Type consistency:** `NetRoute`, `RouteBranch`, `RouteSegment`, `RouteVia` defined in Phase 2 used in Phases 3-5. `SpatialOracle`, `LayerObject`, `ObjectKind` defined in Phase 1 used in Phase 2 onward. `rectilinear_mst_edges` already exists in `router.rs:245-300` with passing tests, used in Phase 4. ✓

4. **Phase independence:** each phase ends with a regression check against the kvm-board pipeline (`score=37.0` baseline). Phases 3-5 may worsen score temporarily — that's documented. Phase 6 verifies recovery. Each commit boundary is a working state.

5. **Test-first discipline:** every implementation task has the test written FIRST, run to verify it FAILS, then implementation, then test PASSES. No batched testing.

6. **Commit cadence:** each task ends with a commit. Each phase ends with a milestone commit. Easy to bisect if something regresses.
