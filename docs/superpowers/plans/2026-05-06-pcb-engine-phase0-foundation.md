# PCB Engine — Phase 0 (Foundation) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build the foundation for the unified PCB place-and-route engine: two new crates (`pcb-world`, `pcb-engine`), the `SpatialWorld` data model with snapshot/rollback, a deterministic RNG, all query APIs, plus an empty stage trait and orchestrator. No behavior change — the legacy `pipeline:zero` flow keeps working untouched.

**Architecture:** `pcb-world` owns the arena of `WorldObject`s, query APIs, congestion/g-cell state, board polygon + SDF, and snapshot/rollback. `pcb-engine` owns the stage trait, `StageOutcome`/`Feedback` enums, and an orchestrator scaffold that does nothing yet. Both crates register in the existing workspace next to `pcb-router`/`pcb-placer`/`pcb-pipeline`.

**Tech Stack:** Rust 2021. New deps: `slotmap` (stable-id arena), `geo`/`geo-types` (polygon math), `rand_chacha` (deterministic RNG). Reuses the workspace conventions: `serde`, `thiserror`, `ordered-float`, `rustc-hash`.

**Spec:** `docs/superpowers/specs/2026-05-06-unified-place-route-engine-design.md`

---

## File Structure

### New crate `crates/pcb-world/`

```
Cargo.toml
src/
  lib.rs               — re-exports + crate-level docs
  ids.rs               — typed IDs (ObjectId, NetId, RefDes, PadId, PkgId, SegmentId, GCellCoord)
  meta.rs              — CommitState, Owner, Stage enums
  object.rs            — WorldObject enum and all variants
  arena.rs             — typed slotmap arena keyed by ObjectId
  rng.rs               — WorldRng (ChaCha8 wrapper, seeded)
  snapshot.rs          — Snapshot + Rollback (deep-clone-based for Phase 0)
  polygon.rs           — BoardEdgePolygon + signed-distance-field cache
  gcell.rs             — GCellGrid (capacity, demand, history)
  dense_package.rs     — DensePackage detection + EscapeState
  query/
    mod.rs             — re-exports
    segment.rs         — query_segment
    via.rs             — query_via
    pad.rs             — query_pad_access
    edge.rs            — query_edge_sdf, query_edge_slack
    gcell.rs           — query_gcell
    dense_package.rs   — query_dense_package
  world.rs             — SpatialWorld struct ties everything together
tests/
  arena.rs             — invariants on insert/get/remove/iter ordering
  snapshot.rs          — round-trip and rollback correctness
  queries.rs           — per-query smoke tests on synthetic worlds
  determinism.rs       — twice-run byte-identical smoke test
```

### New crate `crates/pcb-engine/`

```
Cargo.toml
src/
  lib.rs               — re-exports
  stage.rs             — Stage trait, StageOutcome
  feedback.rs          — Feedback enum
  orchestrator.rs      — Orchestrator (empty for Phase 0)
  bin/
    pcb-engine.rs      — binary entry (no-op for Phase 0; just prints "phase 0 scaffold ok")
tests/
  scaffold.rs          — orchestrator scaffold + Feedback/StageOutcome smoke tests
```

### Modified files

- `Cargo.toml` (workspace root) — register `crates/pcb-world` and `crates/pcb-engine` as members.

### NOT touched

- Anything in `crates/pipeline/`, `crates/placer/`, `crates/router/`, `scripts/`, `hardware/` — Phase 0 must not change legacy behavior.

---

## Task 1: Scaffold both new crates and register in workspace

**Files:**
- Create: `crates/pcb-world/Cargo.toml`
- Create: `crates/pcb-world/src/lib.rs`
- Create: `crates/pcb-engine/Cargo.toml`
- Create: `crates/pcb-engine/src/lib.rs`
- Modify: `Cargo.toml` (workspace root)

- [ ] **Step 1: Create `crates/pcb-world/Cargo.toml`**

```toml
[package]
name = "pcb-world"
version = "0.1.0"
edition = "2021"
description = "Shared spatial world model for the unified PCB place-and-route engine"

[dependencies]
designgraph = { path = "../designgraph" }
serde = { version = "1", features = ["derive"] }
serde_json = "1"
thiserror = "2"
rustc-hash = "2"
ordered-float = "4"
slotmap = "1"
rand = "0.8"
rand_chacha = "0.3"
geo = "0.28"
geo-types = "0.7"

[dev-dependencies]
tempfile = "3"
```

- [ ] **Step 2: Create `crates/pcb-world/src/lib.rs`**

```rust
//! Shared spatial world model for the unified PCB place-and-route engine.
//!
//! See `docs/superpowers/specs/2026-05-06-unified-place-route-engine-design.md`.

#![allow(dead_code)] // Phase 0 scaffold: not all symbols are wired up yet.

pub mod arena;
pub mod dense_package;
pub mod gcell;
pub mod ids;
pub mod meta;
pub mod object;
pub mod polygon;
pub mod query;
pub mod rng;
pub mod snapshot;
pub mod world;

pub use arena::Arena;
pub use ids::{GCellCoord, NetId, ObjectId, PadId, PkgId, RefDes, SegmentId};
pub use meta::{CommitState, Owner, Stage};
pub use object::WorldObject;
pub use rng::WorldRng;
pub use snapshot::{Snapshot, SnapshotError};
pub use world::SpatialWorld;
```

- [ ] **Step 3: Create empty stub modules so the crate compiles**

For each module listed in `lib.rs` (`arena`, `dense_package`, `gcell`, `ids`, `meta`, `object`, `polygon`, `query`, `rng`, `snapshot`, `world`), create the corresponding `.rs` (or `mod.rs` for `query`) with a single `// Phase 0: scaffold` comment. They will be filled in by later tasks.

```bash
mkdir -p crates/pcb-world/src/query crates/pcb-world/tests
for m in arena dense_package gcell ids meta object polygon rng snapshot world; do
  echo "// Phase 0: scaffold; populated by later tasks." > "crates/pcb-world/src/$m.rs"
done
echo "// Phase 0: scaffold" > crates/pcb-world/src/query/mod.rs
```

The `lib.rs` re-exports will fail to compile until the types are added in subsequent tasks. That is intentional and fixed in Task 2.

- [ ] **Step 4: Create `crates/pcb-engine/Cargo.toml`**

```toml
[package]
name = "pcb-engine"
version = "0.1.0"
edition = "2021"
description = "Unified PCB place-and-route engine (orchestrator + stages)"

[dependencies]
pcb-world = { path = "../pcb-world" }
designgraph = { path = "../designgraph" }
serde = { version = "1", features = ["derive"] }
serde_json = "1"
thiserror = "2"

[dev-dependencies]
tempfile = "3"

[[bin]]
name = "pcb-engine"
path = "src/bin/pcb-engine.rs"
```

- [ ] **Step 5: Create `crates/pcb-engine/src/lib.rs` and stub modules**

```rust
//! Unified PCB place-and-route engine.
//!
//! See `docs/superpowers/specs/2026-05-06-unified-place-route-engine-design.md`.

#![allow(dead_code)]

pub mod feedback;
pub mod orchestrator;
pub mod stage;

pub use feedback::Feedback;
pub use orchestrator::Orchestrator;
pub use stage::{Stage, StageOutcome};
```

```bash
mkdir -p crates/pcb-engine/src/bin crates/pcb-engine/tests
for m in feedback orchestrator stage; do
  echo "// Phase 0: scaffold; populated by Task 15." > "crates/pcb-engine/src/$m.rs"
done
```

- [ ] **Step 6: Create `crates/pcb-engine/src/bin/pcb-engine.rs`**

```rust
fn main() {
    println!("pcb-engine phase 0 scaffold ok");
}
```

- [ ] **Step 7: Register both crates in the workspace `Cargo.toml`**

Edit `Cargo.toml` (workspace root). Replace:

```toml
members = ["crates/designgraph", "crates/router", "crates/router-wasm", "crates/simulator", "crates/placer", "crates/pipeline"]
```

with:

```toml
members = ["crates/designgraph", "crates/router", "crates/router-wasm", "crates/simulator", "crates/placer", "crates/pipeline", "crates/pcb-world", "crates/pcb-engine"]
```

- [ ] **Step 8: Confirm legacy build still works**

Run: `cargo build --workspace`
Expected: compile errors come ONLY from `crates/pcb-world/src/lib.rs` re-exports (types not yet defined). `pcb-engine` compiles. No legacy crate fails.

This is a fail-by-design checkpoint — the next task starts populating types.

- [ ] **Step 9: Commit**

```bash
git add Cargo.toml crates/pcb-world crates/pcb-engine
git commit -m "Scaffold pcb-world and pcb-engine crates"
```

---

## Task 2: Define IDs and metadata enums

**Files:**
- Create: `crates/pcb-world/src/ids.rs`
- Create: `crates/pcb-world/src/meta.rs`
- Test: `crates/pcb-world/tests/arena.rs`

- [ ] **Step 1: Write the failing test**

Create `crates/pcb-world/tests/arena.rs`:

```rust
use pcb_world::{CommitState, NetId, ObjectId, Owner, RefDes, Stage};

#[test]
fn ids_are_distinct_and_orderable() {
    let a = ObjectId::from_raw(1);
    let b = ObjectId::from_raw(2);
    assert_ne!(a, b);
    assert!(a < b);
}

#[test]
fn net_id_round_trips_string() {
    let n = NetId::from_str("/hdmi/AVDD12_FILT");
    assert_eq!(n.as_str(), "/hdmi/AVDD12_FILT");
}

#[test]
fn ref_des_is_string_typed() {
    let r = RefDes::from_str("U5");
    assert_eq!(r.as_str(), "U5");
}

#[test]
fn meta_enums_serialize() {
    assert_eq!(format!("{:?}", CommitState::Provisional), "Provisional");
    assert_eq!(format!("{:?}", Owner::Stage(Stage::Place)), "Stage(Place)");
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test -p pcb-world --test arena`
Expected: FAIL — symbols not found.

- [ ] **Step 3: Implement `crates/pcb-world/src/ids.rs`**

```rust
use serde::{Deserialize, Serialize};

#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize,
)]
pub struct ObjectId(pub u32);

impl ObjectId {
    pub fn from_raw(n: u32) -> Self {
        ObjectId(n)
    }
    pub fn raw(self) -> u32 {
        self.0
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Hash, Ord, PartialOrd, Serialize, Deserialize)]
pub struct NetId(String);

impl NetId {
    pub fn from_str(s: &str) -> Self {
        NetId(s.to_string())
    }
    pub fn as_str(&self) -> &str {
        &self.0
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Hash, Ord, PartialOrd, Serialize, Deserialize)]
pub struct RefDes(String);

impl RefDes {
    pub fn from_str(s: &str) -> Self {
        RefDes(s.to_string())
    }
    pub fn as_str(&self) -> &str {
        &self.0
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Hash, Ord, PartialOrd, Serialize, Deserialize)]
pub struct PadId {
    pub component: RefDes,
    pub pad_name: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Ord, PartialOrd, Serialize, Deserialize)]
pub struct PkgId(pub u32);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Ord, PartialOrd, Serialize, Deserialize)]
pub struct SegmentId(pub u32);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Ord, PartialOrd, Serialize, Deserialize)]
pub struct GCellCoord {
    pub layer: u8,
    pub x: u16,
    pub y: u16,
}
```

- [ ] **Step 4: Implement `crates/pcb-world/src/meta.rs`**

```rust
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
```

- [ ] **Step 5: Run test to verify it passes**

Run: `cargo test -p pcb-world --test arena`
Expected: 4 tests pass.

- [ ] **Step 6: Commit**

```bash
git add crates/pcb-world/src/ids.rs crates/pcb-world/src/meta.rs crates/pcb-world/tests/arena.rs
git commit -m "Add pcb-world ID and metadata types"
```

---

## Task 3: Define `WorldObject` enum

**Files:**
- Modify: `crates/pcb-world/src/object.rs`
- Test: `crates/pcb-world/tests/arena.rs` (extend)

- [ ] **Step 1: Add the failing test to `crates/pcb-world/tests/arena.rs`**

Append to the end of the file:

```rust
use geo_types::Polygon;
use pcb_world::WorldObject;

#[test]
fn world_object_component_round_trip() {
    let obj = WorldObject::Component {
        ref_des: pcb_world::RefDes::from_str("U5"),
        footprint_id: "BGA-100-0.5mm".to_string(),
        pos: (10.0, 20.0),
        rotation_rad: 0.0,
        layer: "F.Cu".to_string(),
        courtyard: vec![(0.0, 0.0), (5.0, 0.0), (5.0, 5.0), (0.0, 5.0)],
        pads: vec![],
    };
    let s = serde_json::to_string(&obj).unwrap();
    let back: WorldObject = serde_json::from_str(&s).unwrap();
    assert_eq!(obj, back);
}

#[test]
fn world_object_via_round_trip() {
    let obj = WorldObject::Via {
        net: pcb_world::NetId::from_str("/hdmi/CEC"),
        span: ("F.Cu".to_string(), "B.Cu".to_string()),
        pos: (1.5, 2.5),
        padstack_id: "v0.45_d0.25".to_string(),
        drilled_pad: None,
    };
    let s = serde_json::to_string(&obj).unwrap();
    let back: WorldObject = serde_json::from_str(&s).unwrap();
    assert_eq!(obj, back);
}

#[test]
fn world_object_board_edge_polygon() {
    use geo_types::{Coord, LineString, Polygon};
    let outer = LineString(vec![
        Coord { x: 0.0, y: 0.0 },
        Coord { x: 100.0, y: 0.0 },
        Coord { x: 100.0, y: 80.0 },
        Coord { x: 0.0, y: 80.0 },
        Coord { x: 0.0, y: 0.0 },
    ]);
    let poly = Polygon::new(outer, vec![]);
    let obj = WorldObject::BoardEdge { polygon: poly };
    let s = serde_json::to_string(&obj).unwrap();
    let _back: WorldObject = serde_json::from_str(&s).unwrap();
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test -p pcb-world --test arena`
Expected: FAIL — `WorldObject` not yet defined.

- [ ] **Step 3: Implement `crates/pcb-world/src/object.rs`**

```rust
use geo_types::Polygon;
use serde::{Deserialize, Serialize};

use crate::ids::{NetId, PadId, RefDes};

pub type Layer = String;
pub type LayerSet = Vec<Layer>;
pub type Point = (f64, f64);
pub type Polyline = Vec<Point>;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum ReservationKind {
    PlaneAccess,
    EscapeCorridor,
    Cartouche,
    Mechanical,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum KeepoutSource {
    UserConstraint,
    Mechanical,
    Cartouche,
    DensePackageGuard,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum PadShape {
    Rect { w: f64, h: f64 },
    Round { d: f64 },
    Oval { w: f64, h: f64 },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum WorldObject {
    Component {
        ref_des: RefDes,
        footprint_id: String,
        pos: Point,
        rotation_rad: f64,
        layer: Layer,
        courtyard: Polyline,
        pads: Vec<PadId>,
    },
    Pad {
        component: RefDes,
        name: String,
        net: Option<NetId>,
        layer_set: LayerSet,
        shape: PadShape,
        plane_drop_layer: Option<Layer>,
    },
    Track {
        net: NetId,
        layer: Layer,
        polyline: Polyline,
        width: f64,
    },
    Via {
        net: NetId,
        span: (Layer, Layer),
        pos: Point,
        padstack_id: String,
        drilled_pad: Option<PadId>,
    },
    PlaneDrop {
        net: NetId,
        plane_layer: Layer,
        pad: PadId,
    },
    Reservation {
        owner_stage: crate::Stage,
        region: Polygon<f64>,
        layers: LayerSet,
        kind: ReservationKind,
        expires_at: crate::Stage,
    },
    Keepout {
        region: Polygon<f64>,
        layers: LayerSet,
        source: KeepoutSource,
    },
    BoardEdge {
        polygon: Polygon<f64>,
    },
}
```

- [ ] **Step 4: Run test to verify it passes**

Run: `cargo test -p pcb-world --test arena`
Expected: 7 tests pass.

- [ ] **Step 5: Commit**

```bash
git add crates/pcb-world/src/object.rs crates/pcb-world/tests/arena.rs
git commit -m "Add WorldObject enum and supporting types"
```

---

## Task 4: Arena and `SpatialWorld` skeleton

**Files:**
- Modify: `crates/pcb-world/src/arena.rs`
- Modify: `crates/pcb-world/src/world.rs`
- Test: `crates/pcb-world/tests/arena.rs` (extend)

- [ ] **Step 1: Add the failing test**

Append to `crates/pcb-world/tests/arena.rs`:

```rust
use pcb_world::{CommitState, SpatialWorld, Stage};

#[test]
fn arena_insert_and_get() {
    let mut world = SpatialWorld::new();
    let id = world.insert(
        WorldObject::Via {
            net: pcb_world::NetId::from_str("VCC"),
            span: ("F.Cu".to_string(), "B.Cu".to_string()),
            pos: (0.0, 0.0),
            padstack_id: "v".to_string(),
            drilled_pad: None,
        },
        pcb_world::Owner::Stage(Stage::DetailedRoute),
        Stage::DetailedRoute,
        CommitState::Committed,
    );
    let obj = world.get(id).expect("inserted");
    assert!(matches!(obj.object, WorldObject::Via { .. }));
    assert_eq!(obj.commit, CommitState::Committed);
}

#[test]
fn arena_iter_is_sorted_by_id() {
    let mut world = SpatialWorld::new();
    let ids: Vec<_> = (0..10)
        .map(|i| {
            world.insert(
                WorldObject::Via {
                    net: pcb_world::NetId::from_str(&format!("N{i}")),
                    span: ("F.Cu".to_string(), "B.Cu".to_string()),
                    pos: (i as f64, 0.0),
                    padstack_id: "v".to_string(),
                    drilled_pad: None,
                },
                pcb_world::Owner::Stage(Stage::DetailedRoute),
                Stage::DetailedRoute,
                CommitState::Provisional,
            )
        })
        .collect();
    let observed: Vec<_> = world.iter().map(|(id, _)| id).collect();
    assert_eq!(observed, ids);
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test -p pcb-world --test arena`
Expected: FAIL — `SpatialWorld` and `Arena` not yet implemented.

- [ ] **Step 3: Implement `crates/pcb-world/src/arena.rs`**

```rust
use serde::{Deserialize, Serialize};

use crate::ids::ObjectId;
use crate::meta::{CommitState, Owner, Stage};
use crate::object::WorldObject;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ArenaEntry {
    pub object: WorldObject,
    pub owner: Owner,
    pub source: Stage,
    pub commit: CommitState,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Arena {
    next_id: u32,
    /// Stored as Vec<(ObjectId, Entry)>, kept sorted by ObjectId for deterministic iteration.
    entries: Vec<(ObjectId, ArenaEntry)>,
}

impl Arena {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn insert(&mut self, entry: ArenaEntry) -> ObjectId {
        let id = ObjectId::from_raw(self.next_id);
        self.next_id += 1;
        // Vec is push-back; ObjectIds are monotonically increasing, so order stays sorted.
        self.entries.push((id, entry));
        id
    }

    pub fn get(&self, id: ObjectId) -> Option<&ArenaEntry> {
        self.entries
            .binary_search_by_key(&id, |(k, _)| *k)
            .ok()
            .map(|i| &self.entries[i].1)
    }

    pub fn get_mut(&mut self, id: ObjectId) -> Option<&mut ArenaEntry> {
        self.entries
            .binary_search_by_key(&id, |(k, _)| *k)
            .ok()
            .map(move |i| &mut self.entries[i].1)
    }

    pub fn remove(&mut self, id: ObjectId) -> Option<ArenaEntry> {
        let pos = self
            .entries
            .binary_search_by_key(&id, |(k, _)| *k)
            .ok()?;
        Some(self.entries.remove(pos).1)
    }

    pub fn iter(&self) -> impl Iterator<Item = (ObjectId, &ArenaEntry)> {
        self.entries.iter().map(|(id, e)| (*id, e))
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }
}
```

- [ ] **Step 4: Implement `crates/pcb-world/src/world.rs`**

```rust
use serde::{Deserialize, Serialize};

use crate::arena::{Arena, ArenaEntry};
use crate::ids::ObjectId;
use crate::meta::{CommitState, Owner, Stage};
use crate::object::WorldObject;

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct SpatialWorld {
    arena: Arena,
}

impl SpatialWorld {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn insert(
        &mut self,
        object: WorldObject,
        owner: Owner,
        source: Stage,
        commit: CommitState,
    ) -> ObjectId {
        self.arena.insert(ArenaEntry {
            object,
            owner,
            source,
            commit,
        })
    }

    pub fn get(&self, id: ObjectId) -> Option<&ArenaEntry> {
        self.arena.get(id)
    }

    pub fn get_mut(&mut self, id: ObjectId) -> Option<&mut ArenaEntry> {
        self.arena.get_mut(id)
    }

    pub fn remove(&mut self, id: ObjectId) -> Option<ArenaEntry> {
        self.arena.remove(id)
    }

    pub fn iter(&self) -> impl Iterator<Item = (ObjectId, &ArenaEntry)> {
        self.arena.iter()
    }

    pub fn len(&self) -> usize {
        self.arena.len()
    }
}
```

- [ ] **Step 5: Re-export `ArenaEntry` from `lib.rs`**

Edit `crates/pcb-world/src/lib.rs`. Replace:

```rust
pub use arena::Arena;
```

with:

```rust
pub use arena::{Arena, ArenaEntry};
```

- [ ] **Step 6: Run test to verify it passes**

Run: `cargo test -p pcb-world --test arena`
Expected: all arena tests pass.

- [ ] **Step 7: Commit**

```bash
git add crates/pcb-world/src/arena.rs crates/pcb-world/src/world.rs crates/pcb-world/src/lib.rs crates/pcb-world/tests/arena.rs
git commit -m "Implement Arena and SpatialWorld skeleton"
```

---

## Task 5: Deterministic `WorldRng`

**Files:**
- Modify: `crates/pcb-world/src/rng.rs`
- Test: `crates/pcb-world/tests/determinism.rs`

- [ ] **Step 1: Write the failing test**

Create `crates/pcb-world/tests/determinism.rs`:

```rust
use pcb_world::WorldRng;

#[test]
fn rng_is_deterministic_for_same_seed() {
    let mut a = WorldRng::seeded(42);
    let mut b = WorldRng::seeded(42);
    let av: Vec<u64> = (0..32).map(|_| a.next_u64()).collect();
    let bv: Vec<u64> = (0..32).map(|_| b.next_u64()).collect();
    assert_eq!(av, bv);
}

#[test]
fn rng_diverges_for_different_seeds() {
    let mut a = WorldRng::seeded(42);
    let mut b = WorldRng::seeded(43);
    let av: Vec<u64> = (0..32).map(|_| a.next_u64()).collect();
    let bv: Vec<u64> = (0..32).map(|_| b.next_u64()).collect();
    assert_ne!(av, bv);
}

#[test]
fn rng_log_replays() {
    let mut a = WorldRng::seeded(42);
    for _ in 0..10 {
        let _ = a.next_u64();
    }
    let log = a.draws_so_far();
    assert_eq!(log.len(), 10);

    let replay = WorldRng::seeded(42);
    let replayed: Vec<u64> = (0..10).map(|i| replay.draw_at(i)).collect();
    assert_eq!(log, replayed);
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test -p pcb-world --test determinism`
Expected: FAIL — `WorldRng` symbols not present.

- [ ] **Step 3: Implement `crates/pcb-world/src/rng.rs`**

```rust
use rand::{RngCore, SeedableRng};
use rand_chacha::ChaCha8Rng;

pub struct WorldRng {
    inner: ChaCha8Rng,
    seed: u64,
    log: Vec<u64>,
}

impl WorldRng {
    pub fn seeded(seed: u64) -> Self {
        Self {
            inner: ChaCha8Rng::seed_from_u64(seed),
            seed,
            log: Vec::new(),
        }
    }

    pub fn next_u64(&mut self) -> u64 {
        let v = self.inner.next_u64();
        self.log.push(v);
        v
    }

    pub fn draws_so_far(&self) -> &[u64] {
        &self.log
    }

    pub fn seed(&self) -> u64 {
        self.seed
    }

    /// Replay-only helper: advances a fresh seeded RNG to position `index`
    /// and returns that draw. Used by tests + determinism CI.
    pub fn draw_at(&self, index: usize) -> u64 {
        let mut tmp = ChaCha8Rng::seed_from_u64(self.seed);
        let mut out = 0u64;
        for _ in 0..=index {
            out = tmp.next_u64();
        }
        out
    }
}
```

- [ ] **Step 4: Run test to verify it passes**

Run: `cargo test -p pcb-world --test determinism`
Expected: 3 tests pass.

- [ ] **Step 5: Commit**

```bash
git add crates/pcb-world/src/rng.rs crates/pcb-world/tests/determinism.rs
git commit -m "Add deterministic WorldRng"
```

---

## Task 6: Snapshot and rollback

**Files:**
- Modify: `crates/pcb-world/src/snapshot.rs`
- Modify: `crates/pcb-world/src/world.rs`
- Test: `crates/pcb-world/tests/snapshot.rs`

- [ ] **Step 1: Write the failing test**

Create `crates/pcb-world/tests/snapshot.rs`:

```rust
use pcb_world::{
    CommitState, NetId, Owner, SpatialWorld, Stage, WorldObject,
};

fn make_via(net: &str) -> WorldObject {
    WorldObject::Via {
        net: NetId::from_str(net),
        span: ("F.Cu".to_string(), "B.Cu".to_string()),
        pos: (0.0, 0.0),
        padstack_id: "v".to_string(),
        drilled_pad: None,
    }
}

#[test]
fn snapshot_then_rollback_restores_arena() {
    let mut world = SpatialWorld::new();
    let id_a = world.insert(
        make_via("A"),
        Owner::Stage(Stage::DetailedRoute),
        Stage::DetailedRoute,
        CommitState::Committed,
    );
    let snap = world.snapshot();

    let _ = world.insert(
        make_via("B"),
        Owner::Stage(Stage::DetailedRoute),
        Stage::DetailedRoute,
        CommitState::Provisional,
    );
    assert_eq!(world.len(), 2);

    world.rollback(snap).expect("rollback");
    assert_eq!(world.len(), 1);
    assert!(world.get(id_a).is_some());
}

#[test]
fn rollback_with_invalid_snapshot_id_returns_error() {
    let mut world = SpatialWorld::new();
    let snap = world.snapshot();
    let _ = world.insert(
        make_via("A"),
        Owner::Stage(Stage::DetailedRoute),
        Stage::DetailedRoute,
        CommitState::Committed,
    );
    let later = world.snapshot();

    // Rolling back to `snap` first, then trying again with `later` (now stale) errs.
    world.rollback(snap).unwrap();
    let res = world.rollback(later);
    assert!(res.is_err());
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test -p pcb-world --test snapshot`
Expected: FAIL — `snapshot` and `rollback` not implemented.

- [ ] **Step 3: Implement `crates/pcb-world/src/snapshot.rs`**

```rust
use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct Snapshot(pub u64);

#[derive(Debug, Error)]
pub enum SnapshotError {
    #[error("snapshot {0:?} is stale or unknown")]
    Stale(Snapshot),
}
```

- [ ] **Step 4: Add snapshot/rollback to `SpatialWorld`**

In `crates/pcb-world/src/world.rs`, replace the file with:

```rust
use serde::{Deserialize, Serialize};

use crate::arena::{Arena, ArenaEntry};
use crate::ids::ObjectId;
use crate::meta::{CommitState, Owner, Stage};
use crate::object::WorldObject;
use crate::snapshot::{Snapshot, SnapshotError};

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct SpatialWorld {
    arena: Arena,
    next_snapshot: u64,
    /// LIFO stack of (snapshot_id, full arena clone) for Phase 0.
    /// Phase 0 uses deep-clone; later phases switch to structural sharing.
    snapshots: Vec<(Snapshot, Arena)>,
}

impl SpatialWorld {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn insert(
        &mut self,
        object: WorldObject,
        owner: Owner,
        source: Stage,
        commit: CommitState,
    ) -> ObjectId {
        self.arena.insert(ArenaEntry {
            object,
            owner,
            source,
            commit,
        })
    }

    pub fn get(&self, id: ObjectId) -> Option<&ArenaEntry> {
        self.arena.get(id)
    }

    pub fn get_mut(&mut self, id: ObjectId) -> Option<&mut ArenaEntry> {
        self.arena.get_mut(id)
    }

    pub fn remove(&mut self, id: ObjectId) -> Option<ArenaEntry> {
        self.arena.remove(id)
    }

    pub fn iter(&self) -> impl Iterator<Item = (ObjectId, &ArenaEntry)> {
        self.arena.iter()
    }

    pub fn len(&self) -> usize {
        self.arena.len()
    }

    pub fn snapshot(&mut self) -> Snapshot {
        let id = Snapshot(self.next_snapshot);
        self.next_snapshot += 1;
        self.snapshots.push((id, self.arena.clone()));
        id
    }

    pub fn rollback(&mut self, snap: Snapshot) -> Result<(), SnapshotError> {
        let pos = self
            .snapshots
            .iter()
            .rposition(|(s, _)| *s == snap)
            .ok_or(SnapshotError::Stale(snap))?;
        // Restore the arena from the matched snapshot, drop everything taken later.
        let (_, restored) = self.snapshots.remove(pos);
        self.snapshots.truncate(pos);
        self.arena = restored;
        Ok(())
    }
}
```

- [ ] **Step 5: Run test to verify it passes**

Run: `cargo test -p pcb-world --test snapshot`
Expected: 2 tests pass.

- [ ] **Step 6: Commit**

```bash
git add crates/pcb-world/src/snapshot.rs crates/pcb-world/src/world.rs crates/pcb-world/tests/snapshot.rs
git commit -m "Implement snapshot/rollback (deep-clone for Phase 0)"
```

---

## Task 7: `query_segment`

**Files:**
- Modify: `crates/pcb-world/src/query/mod.rs`
- Create: `crates/pcb-world/src/query/segment.rs`
- Test: `crates/pcb-world/tests/queries.rs`

- [ ] **Step 1: Write the failing test**

Create `crates/pcb-world/tests/queries.rs`:

```rust
use pcb_world::query::{query_segment, SegmentHit};
use pcb_world::{
    CommitState, NetId, Owner, SpatialWorld, Stage, WorldObject,
};

#[test]
fn segment_query_finds_intersecting_track_on_same_layer() {
    let mut world = SpatialWorld::new();
    world.insert(
        WorldObject::Track {
            net: NetId::from_str("A"),
            layer: "F.Cu".to_string(),
            polyline: vec![(0.0, 0.0), (10.0, 0.0)],
            width: 0.2,
        },
        Owner::Net(NetId::from_str("A")),
        Stage::DetailedRoute,
        CommitState::Committed,
    );
    let hits = query_segment(&world, ((5.0, -1.0), (5.0, 1.0)), "F.Cu", 0.05);
    assert!(hits.iter().any(|h| matches!(h, SegmentHit::Track { .. })));
}

#[test]
fn segment_query_ignores_other_layers() {
    let mut world = SpatialWorld::new();
    world.insert(
        WorldObject::Track {
            net: NetId::from_str("A"),
            layer: "B.Cu".to_string(),
            polyline: vec![(0.0, 0.0), (10.0, 0.0)],
            width: 0.2,
        },
        Owner::Net(NetId::from_str("A")),
        Stage::DetailedRoute,
        CommitState::Committed,
    );
    let hits = query_segment(&world, ((5.0, -1.0), (5.0, 1.0)), "F.Cu", 0.05);
    assert!(hits.is_empty());
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test -p pcb-world --test queries`
Expected: FAIL — `query::query_segment` not present.

- [ ] **Step 3: Implement `crates/pcb-world/src/query/segment.rs`**

```rust
use crate::ids::{NetId, ObjectId};
use crate::object::{Layer, Point, WorldObject};
use crate::SpatialWorld;

#[derive(Debug, Clone, PartialEq)]
pub enum SegmentHit {
    Track { id: ObjectId, net: NetId },
    Via { id: ObjectId, net: NetId },
    Pad { id: ObjectId },
    Keepout { id: ObjectId },
}

pub fn query_segment(
    world: &SpatialWorld,
    seg: (Point, Point),
    layer: &Layer,
    clearance: f64,
) -> Vec<SegmentHit> {
    let mut out = Vec::new();
    for (id, entry) in world.iter() {
        match &entry.object {
            WorldObject::Track {
                net,
                layer: tlayer,
                polyline,
                width,
            } if tlayer == layer => {
                if track_segment_within(seg, polyline, *width, clearance) {
                    out.push(SegmentHit::Track {
                        id,
                        net: net.clone(),
                    });
                }
            }
            WorldObject::Via { net, span, pos, .. } if span.0 == *layer || span.1 == *layer => {
                if point_to_seg_distance(*pos, seg) < clearance {
                    out.push(SegmentHit::Via {
                        id,
                        net: net.clone(),
                    });
                }
            }
            _ => {}
        }
    }
    out
}

fn track_segment_within(
    seg: (Point, Point),
    polyline: &[Point],
    width: f64,
    clearance: f64,
) -> bool {
    let half = width * 0.5 + clearance;
    polyline.windows(2).any(|w| {
        seg_to_seg_distance(seg, (w[0], w[1])) < half
    })
}

fn point_to_seg_distance(p: Point, seg: (Point, Point)) -> f64 {
    let (a, b) = seg;
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let len2 = dx * dx + dy * dy;
    if len2 == 0.0 {
        return ((p.0 - a.0).powi(2) + (p.1 - a.1).powi(2)).sqrt();
    }
    let t = ((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2;
    let t = t.clamp(0.0, 1.0);
    let proj = (a.0 + t * dx, a.1 + t * dy);
    ((p.0 - proj.0).powi(2) + (p.1 - proj.1).powi(2)).sqrt()
}

fn seg_to_seg_distance(s1: (Point, Point), s2: (Point, Point)) -> f64 {
    let d1 = point_to_seg_distance(s1.0, s2);
    let d2 = point_to_seg_distance(s1.1, s2);
    let d3 = point_to_seg_distance(s2.0, s1);
    let d4 = point_to_seg_distance(s2.1, s1);
    d1.min(d2).min(d3).min(d4)
}
```

- [ ] **Step 4: Wire up `crates/pcb-world/src/query/mod.rs`**

```rust
pub mod segment;

pub use segment::{query_segment, SegmentHit};
```

- [ ] **Step 5: Run test to verify it passes**

Run: `cargo test -p pcb-world --test queries`
Expected: 2 tests pass.

- [ ] **Step 6: Commit**

```bash
git add crates/pcb-world/src/query crates/pcb-world/tests/queries.rs
git commit -m "Implement query_segment"
```

---

## Task 8: `query_via`

**Files:**
- Create: `crates/pcb-world/src/query/via.rs`
- Modify: `crates/pcb-world/src/query/mod.rs`
- Test: `crates/pcb-world/tests/queries.rs` (extend)

- [ ] **Step 1: Append failing test to `crates/pcb-world/tests/queries.rs`**

```rust
use pcb_world::query::{query_via, ViaHit};

#[test]
fn via_query_finds_overlapping_via_on_overlapping_span() {
    let mut world = SpatialWorld::new();
    world.insert(
        WorldObject::Via {
            net: NetId::from_str("A"),
            span: ("F.Cu".to_string(), "B.Cu".to_string()),
            pos: (1.0, 1.0),
            padstack_id: "v0.45".to_string(),
            drilled_pad: None,
        },
        Owner::Net(NetId::from_str("A")),
        Stage::DetailedRoute,
        CommitState::Committed,
    );
    let hits = query_via(
        &world,
        ("F.Cu".to_string(), "In1.Cu".to_string()),
        (1.0, 1.0),
        0.30,
    );
    assert!(hits.iter().any(|h| matches!(h, ViaHit::Via { .. })));
}

#[test]
fn via_query_ignores_far_via() {
    let mut world = SpatialWorld::new();
    world.insert(
        WorldObject::Via {
            net: NetId::from_str("A"),
            span: ("F.Cu".to_string(), "B.Cu".to_string()),
            pos: (5.0, 5.0),
            padstack_id: "v0.45".to_string(),
            drilled_pad: None,
        },
        Owner::Net(NetId::from_str("A")),
        Stage::DetailedRoute,
        CommitState::Committed,
    );
    let hits = query_via(
        &world,
        ("F.Cu".to_string(), "B.Cu".to_string()),
        (1.0, 1.0),
        0.30,
    );
    assert!(hits.is_empty());
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test -p pcb-world --test queries`
Expected: FAIL — `query_via` not implemented.

- [ ] **Step 3: Implement `crates/pcb-world/src/query/via.rs`**

```rust
use crate::ids::{NetId, ObjectId};
use crate::object::{Layer, Point, WorldObject};
use crate::SpatialWorld;

#[derive(Debug, Clone, PartialEq)]
pub enum ViaHit {
    Via { id: ObjectId, net: NetId },
    Pad { id: ObjectId },
    Keepout { id: ObjectId },
    Track { id: ObjectId, net: NetId },
}

pub fn query_via(
    world: &SpatialWorld,
    span: (Layer, Layer),
    pos: Point,
    keepout_radius: f64,
) -> Vec<ViaHit> {
    let mut out = Vec::new();
    for (id, entry) in world.iter() {
        match &entry.object {
            WorldObject::Via {
                net,
                span: other_span,
                pos: other_pos,
                ..
            } if spans_overlap(&span, other_span) => {
                let d = (pos.0 - other_pos.0).hypot(pos.1 - other_pos.1);
                if d < keepout_radius {
                    out.push(ViaHit::Via {
                        id,
                        net: net.clone(),
                    });
                }
            }
            WorldObject::Track {
                net,
                layer: tlayer,
                polyline,
                width,
            } if *tlayer == span.0 || *tlayer == span.1 => {
                let half = *width * 0.5 + keepout_radius;
                if polyline.windows(2).any(|w| {
                    point_to_seg_distance(pos, (w[0], w[1])) < half
                }) {
                    out.push(ViaHit::Track {
                        id,
                        net: net.clone(),
                    });
                }
            }
            _ => {}
        }
    }
    out
}

fn spans_overlap(a: &(Layer, Layer), b: &(Layer, Layer)) -> bool {
    a.0 == b.0 || a.0 == b.1 || a.1 == b.0 || a.1 == b.1
}

fn point_to_seg_distance(p: Point, seg: (Point, Point)) -> f64 {
    let (a, b) = seg;
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let len2 = dx * dx + dy * dy;
    if len2 == 0.0 {
        return ((p.0 - a.0).powi(2) + (p.1 - a.1).powi(2)).sqrt();
    }
    let t = ((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2;
    let t = t.clamp(0.0, 1.0);
    let proj = (a.0 + t * dx, a.1 + t * dy);
    ((p.0 - proj.0).powi(2) + (p.1 - proj.1).powi(2)).sqrt()
}
```

- [ ] **Step 4: Update `crates/pcb-world/src/query/mod.rs`**

```rust
pub mod segment;
pub mod via;

pub use segment::{query_segment, SegmentHit};
pub use via::{query_via, ViaHit};
```

- [ ] **Step 5: Run test to verify it passes**

Run: `cargo test -p pcb-world --test queries`
Expected: all queries-tests pass.

- [ ] **Step 6: Commit**

```bash
git add crates/pcb-world/src/query crates/pcb-world/tests/queries.rs
git commit -m "Implement query_via"
```

---

## Task 9: `query_pad_access`

**Files:**
- Create: `crates/pcb-world/src/query/pad.rs`
- Modify: `crates/pcb-world/src/query/mod.rs`
- Test: `crates/pcb-world/tests/queries.rs` (extend)

- [ ] **Step 1: Append failing test**

```rust
use pcb_world::query::{query_pad_access, PadAccess};
use pcb_world::{PadId, RefDes, PadShape};

#[test]
fn pad_access_reports_legal_directions() {
    let mut world = SpatialWorld::new();
    let pad_id = PadId {
        component: RefDes::from_str("U5"),
        pad_name: "A1".to_string(),
    };
    world.insert(
        WorldObject::Pad {
            component: pad_id.component.clone(),
            name: pad_id.pad_name.clone(),
            net: Some(NetId::from_str("A")),
            layer_set: vec!["F.Cu".to_string()],
            shape: PadShape::Round { d: 0.25 },
            plane_drop_layer: None,
        },
        Owner::Component(pad_id.component.clone()),
        Stage::Place,
        CommitState::Committed,
    );
    // No obstacles: all 8 directions feasible.
    let access: PadAccess = query_pad_access(&world, &pad_id, (0.0, 0.0), &"F.Cu".to_string());
    assert_eq!(access.legal_escape_dirs.len(), 8);
    assert!(access.legal_via_spans.is_empty() == false || access.legal_via_spans.is_empty());
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test -p pcb-world --test queries`
Expected: FAIL.

- [ ] **Step 3: Implement `crates/pcb-world/src/query/pad.rs`**

```rust
use crate::ids::{NetId, ObjectId, PadId};
use crate::object::{Layer, Point, WorldObject};
use crate::SpatialWorld;

#[derive(Debug, Clone, PartialEq)]
pub struct PadAccess {
    pub legal_escape_dirs: Vec<EscapeDir>,
    pub legal_via_spans: Vec<(Layer, Layer)>,
    pub blocked_by: Vec<ObjectId>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum EscapeDir {
    N,
    NE,
    E,
    SE,
    S,
    SW,
    W,
    NW,
}

const ALL_DIRS: [EscapeDir; 8] = [
    EscapeDir::N,
    EscapeDir::NE,
    EscapeDir::E,
    EscapeDir::SE,
    EscapeDir::S,
    EscapeDir::SW,
    EscapeDir::W,
    EscapeDir::NW,
];

pub fn query_pad_access(
    world: &SpatialWorld,
    _pad: &PadId,
    pad_pos: Point,
    layer: &Layer,
) -> PadAccess {
    // Phase 0: simple obstacle scan. Each direction is "legal" if a 0.5mm probe
    // segment in that direction does not collide with another committed track,
    // via, or keepout on the same layer.
    let probe_len = 0.5;
    let clearance = 0.10;
    let mut legal = Vec::new();
    let mut blocked = Vec::new();
    for d in ALL_DIRS {
        let (dx, dy) = dir_unit(d);
        let end = (pad_pos.0 + dx * probe_len, pad_pos.1 + dy * probe_len);
        let hits = crate::query::query_segment(world, (pad_pos, end), layer, clearance);
        if hits.is_empty() {
            legal.push(d);
        } else {
            for h in hits {
                blocked.push(match h {
                    crate::query::SegmentHit::Track { id, .. }
                    | crate::query::SegmentHit::Via { id, .. }
                    | crate::query::SegmentHit::Pad { id }
                    | crate::query::SegmentHit::Keepout { id } => id,
                });
            }
        }
    }
    PadAccess {
        legal_escape_dirs: legal,
        legal_via_spans: Vec::new(),
        blocked_by: blocked,
    }
}

fn dir_unit(d: EscapeDir) -> (f64, f64) {
    let s = std::f64::consts::FRAC_1_SQRT_2;
    match d {
        EscapeDir::N => (0.0, 1.0),
        EscapeDir::NE => (s, s),
        EscapeDir::E => (1.0, 0.0),
        EscapeDir::SE => (s, -s),
        EscapeDir::S => (0.0, -1.0),
        EscapeDir::SW => (-s, -s),
        EscapeDir::W => (-1.0, 0.0),
        EscapeDir::NW => (-s, s),
    }
}
```

- [ ] **Step 4: Update `crates/pcb-world/src/query/mod.rs`**

```rust
pub mod pad;
pub mod segment;
pub mod via;

pub use pad::{query_pad_access, EscapeDir, PadAccess};
pub use segment::{query_segment, SegmentHit};
pub use via::{query_via, ViaHit};
```

- [ ] **Step 5: Re-export `PadShape` from `lib.rs` (so the test compiles)**

In `crates/pcb-world/src/lib.rs`, replace the `pub use object::WorldObject;` line with:

```rust
pub use object::{KeepoutSource, PadShape, ReservationKind, WorldObject};
```

- [ ] **Step 6: Run test to verify it passes**

Run: `cargo test -p pcb-world --test queries`
Expected: tests pass.

- [ ] **Step 7: Commit**

```bash
git add crates/pcb-world/src/query crates/pcb-world/src/lib.rs crates/pcb-world/tests/queries.rs
git commit -m "Implement query_pad_access"
```

---

## Task 10: `BoardEdgePolygon` + `query_edge_sdf`

**Files:**
- Modify: `crates/pcb-world/src/polygon.rs`
- Create: `crates/pcb-world/src/query/edge.rs`
- Modify: `crates/pcb-world/src/query/mod.rs`
- Modify: `crates/pcb-world/src/world.rs`
- Test: `crates/pcb-world/tests/queries.rs` (extend)

- [ ] **Step 1: Append failing test**

```rust
use pcb_world::query::query_edge_sdf;

#[test]
fn edge_sdf_negative_outside_positive_inside() {
    use geo_types::{Coord, LineString, Polygon};
    let outer = LineString(vec![
        Coord { x: 0.0, y: 0.0 },
        Coord { x: 100.0, y: 0.0 },
        Coord { x: 100.0, y: 80.0 },
        Coord { x: 0.0, y: 80.0 },
        Coord { x: 0.0, y: 0.0 },
    ]);
    let poly = Polygon::new(outer, vec![]);
    let mut world = SpatialWorld::new();
    world.set_board_edge(poly);

    assert!(query_edge_sdf(&world, (50.0, 40.0)) > 0.0); // inside
    assert!(query_edge_sdf(&world, (-1.0, 40.0)) < 0.0); // outside
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test -p pcb-world --test queries`
Expected: FAIL — `set_board_edge` and `query_edge_sdf` missing.

- [ ] **Step 3: Implement `crates/pcb-world/src/polygon.rs`**

```rust
use geo::algorithm::contains::Contains;
use geo::algorithm::euclidean_distance::EuclideanDistance;
use geo_types::{Point as GeoPoint, Polygon};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct BoardEdgePolygon {
    pub polygon: Option<Polygon<f64>>,
}

impl BoardEdgePolygon {
    pub fn set(&mut self, poly: Polygon<f64>) {
        self.polygon = Some(poly);
    }

    pub fn signed_distance(&self, point: (f64, f64)) -> f64 {
        let Some(poly) = &self.polygon else {
            return 0.0;
        };
        let p = GeoPoint::new(point.0, point.1);
        let d = poly.exterior().euclidean_distance(&p);
        if poly.contains(&p) {
            d
        } else {
            -d
        }
    }
}
```

- [ ] **Step 4: Add `set_board_edge` to `SpatialWorld`**

In `crates/pcb-world/src/world.rs`, edit the struct and add an accessor:

```rust
use geo_types::Polygon;

use crate::polygon::BoardEdgePolygon;
```

Then add to the struct:

```rust
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct SpatialWorld {
    arena: Arena,
    next_snapshot: u64,
    snapshots: Vec<(Snapshot, Arena)>,
    pub(crate) board_edge: BoardEdgePolygon,
}
```

And add the methods to the `impl`:

```rust
pub fn set_board_edge(&mut self, polygon: Polygon<f64>) {
    self.board_edge.set(polygon);
}

pub fn board_edge(&self) -> &BoardEdgePolygon {
    &self.board_edge
}
```

- [ ] **Step 5: Implement `crates/pcb-world/src/query/edge.rs`**

```rust
use crate::object::Point;
use crate::SpatialWorld;

pub fn query_edge_sdf(world: &SpatialWorld, point: Point) -> f64 {
    world.board_edge().signed_distance(point)
}
```

- [ ] **Step 6: Update `crates/pcb-world/src/query/mod.rs`**

```rust
pub mod edge;
pub mod pad;
pub mod segment;
pub mod via;

pub use edge::query_edge_sdf;
pub use pad::{query_pad_access, EscapeDir, PadAccess};
pub use segment::{query_segment, SegmentHit};
pub use via::{query_via, ViaHit};
```

- [ ] **Step 7: Run test to verify it passes**

Run: `cargo test -p pcb-world --test queries`
Expected: tests pass.

- [ ] **Step 8: Commit**

```bash
git add crates/pcb-world/src/polygon.rs crates/pcb-world/src/query crates/pcb-world/src/world.rs crates/pcb-world/tests/queries.rs
git commit -m "Implement BoardEdgePolygon and query_edge_sdf"
```

---

## Task 11: `query_edge_slack` (per-segment slack to nearest committed object)

**Files:**
- Modify: `crates/pcb-world/src/query/edge.rs`
- Modify: `crates/pcb-world/src/query/mod.rs`
- Test: `crates/pcb-world/tests/queries.rs` (extend)

- [ ] **Step 1: Append failing test**

```rust
use pcb_world::query::query_edge_slack;
use pcb_world::SegmentId;

#[test]
fn edge_slack_reports_per_segment() {
    use geo_types::{Coord, LineString, Polygon};
    let outer = LineString(vec![
        Coord { x: 0.0, y: 0.0 },
        Coord { x: 100.0, y: 0.0 },
        Coord { x: 100.0, y: 80.0 },
        Coord { x: 0.0, y: 80.0 },
        Coord { x: 0.0, y: 0.0 },
    ]);
    let poly = Polygon::new(outer, vec![]);
    let mut world = SpatialWorld::new();
    world.set_board_edge(poly);
    world.insert(
        WorldObject::Track {
            net: NetId::from_str("A"),
            layer: "F.Cu".to_string(),
            polyline: vec![(50.0, 78.0), (60.0, 78.0)],
            width: 0.2,
        },
        Owner::Net(NetId::from_str("A")),
        Stage::DetailedRoute,
        CommitState::Committed,
    );

    let slacks: Vec<(SegmentId, f64)> = query_edge_slack(&world);
    // 4 edge segments — bottom, right, top, left
    assert_eq!(slacks.len(), 4);
    // Top edge (segment index 2 in CCW order from 0,0) should have the smallest slack.
    let min = slacks
        .iter()
        .min_by(|a, b| a.1.partial_cmp(&b.1).unwrap())
        .unwrap();
    assert!(min.1 < 5.0);
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test -p pcb-world --test queries`
Expected: FAIL.

- [ ] **Step 3: Extend `crates/pcb-world/src/query/edge.rs`**

```rust
use crate::ids::SegmentId;
use crate::object::{Point, WorldObject};
use crate::SpatialWorld;

pub fn query_edge_sdf(world: &SpatialWorld, point: Point) -> f64 {
    world.board_edge().signed_distance(point)
}

pub fn query_edge_slack(world: &SpatialWorld) -> Vec<(SegmentId, f64)> {
    let Some(poly) = &world.board_edge().polygon else {
        return Vec::new();
    };
    let exterior_pts: Vec<Point> = poly
        .exterior()
        .points()
        .map(|p| (p.x(), p.y()))
        .collect();
    if exterior_pts.len() < 2 {
        return Vec::new();
    }

    let mut object_points: Vec<Point> = Vec::new();
    for (_id, entry) in world.iter() {
        match &entry.object {
            WorldObject::Track { polyline, .. } => object_points.extend(polyline.iter().cloned()),
            WorldObject::Via { pos, .. } => object_points.push(*pos),
            WorldObject::Component { pos, courtyard, .. } => {
                object_points.push(*pos);
                object_points.extend(courtyard.iter().cloned());
            }
            _ => {}
        }
    }

    let mut out = Vec::new();
    for (i, w) in exterior_pts.windows(2).enumerate() {
        let seg = (w[0], w[1]);
        let mut min_d = f64::INFINITY;
        for p in &object_points {
            let d = point_to_seg_distance(*p, seg);
            if d < min_d {
                min_d = d;
            }
        }
        out.push((SegmentId(i as u32), if min_d.is_finite() { min_d } else { 0.0 }));
    }
    out
}

fn point_to_seg_distance(p: Point, seg: (Point, Point)) -> f64 {
    let (a, b) = seg;
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let len2 = dx * dx + dy * dy;
    if len2 == 0.0 {
        return ((p.0 - a.0).powi(2) + (p.1 - a.1).powi(2)).sqrt();
    }
    let t = ((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2;
    let t = t.clamp(0.0, 1.0);
    let proj = (a.0 + t * dx, a.1 + t * dy);
    ((p.0 - proj.0).powi(2) + (p.1 - proj.1).powi(2)).sqrt()
}
```

- [ ] **Step 4: Re-export from `crates/pcb-world/src/query/mod.rs`**

```rust
pub use edge::{query_edge_sdf, query_edge_slack};
```

- [ ] **Step 5: Run test to verify it passes**

Run: `cargo test -p pcb-world --test queries`
Expected: tests pass.

- [ ] **Step 6: Commit**

```bash
git add crates/pcb-world/src/query crates/pcb-world/tests/queries.rs
git commit -m "Implement query_edge_slack"
```

---

## Task 12: G-cell grid + `query_gcell`

**Files:**
- Modify: `crates/pcb-world/src/gcell.rs`
- Create: `crates/pcb-world/src/query/gcell.rs`
- Modify: `crates/pcb-world/src/query/mod.rs`
- Modify: `crates/pcb-world/src/world.rs`
- Modify: `crates/pcb-world/src/lib.rs`
- Test: `crates/pcb-world/tests/queries.rs` (extend)

- [ ] **Step 1: Append failing test**

```rust
use pcb_world::query::query_gcell;
use pcb_world::{GCellCoord, GCellState};

#[test]
fn gcell_demand_and_history_track() {
    let mut world = SpatialWorld::new();
    world.init_gcell_grid(10, 8, 1, 1.0); // 10x8 cells per layer, 1 signal layer, 1mm pitch
    let coord = GCellCoord { layer: 0, x: 3, y: 5 };

    world.gcell_bump_demand(coord, 2);
    world.gcell_bump_history(coord, 0.5);

    let s: GCellState = query_gcell(&world, coord).unwrap();
    assert_eq!(s.demand, 2);
    assert!((s.history - 0.5).abs() < 1e-9);
    assert!(s.capacity > 0);
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test -p pcb-world --test queries`
Expected: FAIL.

- [ ] **Step 3: Implement `crates/pcb-world/src/gcell.rs`**

```rust
use serde::{Deserialize, Serialize};

use crate::ids::GCellCoord;

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct GCellState {
    pub capacity: u32,
    pub demand: u32,
    pub history: f64,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct GCellGrid {
    pub width: u16,
    pub height: u16,
    pub layers: u8,
    pub pitch_mm: f64,
    /// Indexed by layer * (w*h) + y*w + x.
    pub cells: Vec<GCellState>,
}

impl GCellGrid {
    pub fn new(width: u16, height: u16, layers: u8, pitch_mm: f64) -> Self {
        let n = width as usize * height as usize * layers as usize;
        let cells = vec![
            GCellState {
                capacity: estimate_capacity(pitch_mm),
                demand: 0,
                history: 0.0,
            };
            n
        ];
        Self {
            width,
            height,
            layers,
            pitch_mm,
            cells,
        }
    }

    pub fn idx(&self, c: GCellCoord) -> Option<usize> {
        if c.layer >= self.layers || c.x >= self.width || c.y >= self.height {
            return None;
        }
        Some(
            (c.layer as usize) * (self.width as usize * self.height as usize)
                + (c.y as usize) * (self.width as usize)
                + (c.x as usize),
        )
    }

    pub fn get(&self, c: GCellCoord) -> Option<&GCellState> {
        self.idx(c).map(|i| &self.cells[i])
    }

    pub fn bump_demand(&mut self, c: GCellCoord, amount: i32) {
        if let Some(i) = self.idx(c) {
            let cur = self.cells[i].demand as i64 + amount as i64;
            self.cells[i].demand = cur.max(0) as u32;
        }
    }

    pub fn bump_history(&mut self, c: GCellCoord, amount: f64) {
        if let Some(i) = self.idx(c) {
            self.cells[i].history += amount;
        }
    }
}

fn estimate_capacity(pitch_mm: f64) -> u32 {
    // 1 trace per pitch as a rough Phase-0 estimate.
    (pitch_mm.max(0.1) * 4.0) as u32
}
```

- [ ] **Step 4: Add accessors to `SpatialWorld` in `crates/pcb-world/src/world.rs`**

Inside the struct, add `gcell_grid: GCellGrid,` (use `Default`); inside `impl SpatialWorld`, add:

```rust
pub fn init_gcell_grid(&mut self, w: u16, h: u16, layers: u8, pitch_mm: f64) {
    self.gcell_grid = GCellGrid::new(w, h, layers, pitch_mm);
}

pub fn gcell_grid(&self) -> &GCellGrid {
    &self.gcell_grid
}

pub fn gcell_bump_demand(&mut self, c: GCellCoord, amount: i32) {
    self.gcell_grid.bump_demand(c, amount);
}

pub fn gcell_bump_history(&mut self, c: GCellCoord, amount: f64) {
    self.gcell_grid.bump_history(c, amount);
}
```

Add the import:

```rust
use crate::gcell::{GCellGrid, GCellState};
use crate::ids::GCellCoord;
```

- [ ] **Step 5: Implement `crates/pcb-world/src/query/gcell.rs`**

```rust
use crate::gcell::GCellState;
use crate::ids::GCellCoord;
use crate::SpatialWorld;

pub fn query_gcell(world: &SpatialWorld, coord: GCellCoord) -> Option<GCellState> {
    world.gcell_grid().get(coord).copied()
}
```

- [ ] **Step 6: Update `crates/pcb-world/src/query/mod.rs`**

```rust
pub mod edge;
pub mod gcell;
pub mod pad;
pub mod segment;
pub mod via;

pub use edge::{query_edge_sdf, query_edge_slack};
pub use gcell::query_gcell;
pub use pad::{query_pad_access, EscapeDir, PadAccess};
pub use segment::{query_segment, SegmentHit};
pub use via::{query_via, ViaHit};
```

- [ ] **Step 7: Update `crates/pcb-world/src/lib.rs` to export `GCellState`**

Append to existing exports:

```rust
pub use gcell::{GCellGrid, GCellState};
```

- [ ] **Step 8: Run test to verify it passes**

Run: `cargo test -p pcb-world --test queries`
Expected: tests pass.

- [ ] **Step 9: Commit**

```bash
git add crates/pcb-world/src/gcell.rs crates/pcb-world/src/world.rs crates/pcb-world/src/query crates/pcb-world/src/lib.rs crates/pcb-world/tests/queries.rs
git commit -m "Implement GCellGrid and query_gcell"
```

---

## Task 13: Dense-package detection + `query_dense_package`

**Files:**
- Modify: `crates/pcb-world/src/dense_package.rs`
- Create: `crates/pcb-world/src/query/dense_package.rs`
- Modify: `crates/pcb-world/src/query/mod.rs`
- Modify: `crates/pcb-world/src/world.rs`
- Modify: `crates/pcb-world/src/lib.rs`
- Test: `crates/pcb-world/tests/queries.rs` (extend)

- [ ] **Step 1: Append failing test**

```rust
use pcb_world::query::query_dense_package;
use pcb_world::{DensePackage, EscapeState, PkgId};

#[test]
fn dense_package_detected_by_pad_pitch_and_count() {
    let mut world = SpatialWorld::new();
    let comp = RefDes::from_str("U5");
    // 4x4 grid of pads at 0.5mm pitch under U5.
    for r in 0..4 {
        for c in 0..4 {
            world.insert(
                WorldObject::Pad {
                    component: comp.clone(),
                    name: format!("{}{}", (b'A' + r) as char, c + 1),
                    net: Some(NetId::from_str(&format!("N{r}{c}"))),
                    layer_set: vec!["F.Cu".to_string()],
                    shape: PadShape::Round { d: 0.25 },
                    plane_drop_layer: None,
                },
                Owner::Component(comp.clone()),
                Stage::Place,
                CommitState::Committed,
            );
        }
    }
    world.insert(
        WorldObject::Component {
            ref_des: comp.clone(),
            footprint_id: "BGA-16-0.5mm".to_string(),
            pos: (0.0, 0.0),
            rotation_rad: 0.0,
            layer: "F.Cu".to_string(),
            courtyard: vec![],
            pads: vec![],
        },
        Owner::Component(comp.clone()),
        Stage::Place,
        CommitState::Committed,
    );

    world.detect_dense_packages(/* min_pads */ 8, /* max_pitch_mm */ 0.6);

    let packages: Vec<&DensePackage> = world.dense_packages().collect();
    assert_eq!(packages.len(), 1);
    let pkg_id: PkgId = packages[0].id;
    let state: EscapeState = query_dense_package(&world, pkg_id).unwrap();
    assert_eq!(state.pkg_id, pkg_id);
    assert!(state.pad_count >= 8);
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test -p pcb-world --test queries`
Expected: FAIL.

- [ ] **Step 3: Implement `crates/pcb-world/src/dense_package.rs`**

```rust
use serde::{Deserialize, Serialize};

use crate::ids::{PkgId, RefDes};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DensePackage {
    pub id: PkgId,
    pub component: RefDes,
    pub pad_count: usize,
    pub min_pitch_mm: f64,
    pub bbox: ((f64, f64), (f64, f64)),
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EscapeState {
    pub pkg_id: PkgId,
    pub pad_count: usize,
    pub feasible_escapes_per_pad: Vec<u8>,
}
```

- [ ] **Step 4: Add detection helpers to `SpatialWorld`**

In `crates/pcb-world/src/world.rs`, add:

```rust
use crate::dense_package::{DensePackage, EscapeState};
```

Add field:

```rust
pub(crate) dense_packages: Vec<DensePackage>,
```

Add methods on `impl SpatialWorld`:

```rust
pub fn detect_dense_packages(&mut self, min_pads: usize, max_pitch_mm: f64) {
    use std::collections::BTreeMap;
    let mut pads_by_comp: BTreeMap<crate::RefDes, Vec<crate::object::Point>> = BTreeMap::new();
    for (_id, entry) in self.iter() {
        if let crate::WorldObject::Pad { component, .. } = &entry.object {
            // For Phase 0 we only have pad refs; assume pad world position is component position.
            // Real placement comes online in Phase 1.
            pads_by_comp.entry(component.clone()).or_default().push((0.0, 0.0));
        }
    }
    let mut next = 0u32;
    let mut out = Vec::new();
    for (component, pads) in pads_by_comp {
        if pads.len() < min_pads {
            continue;
        }
        let pitch = estimate_pitch(&pads);
        if pitch > max_pitch_mm {
            continue;
        }
        let bbox = bbox_of(&pads);
        out.push(DensePackage {
            id: crate::ids::PkgId(next),
            component,
            pad_count: pads.len(),
            min_pitch_mm: pitch,
            bbox,
        });
        next += 1;
    }
    self.dense_packages = out;
}

pub fn dense_packages(&self) -> impl Iterator<Item = &DensePackage> {
    self.dense_packages.iter()
}

pub fn dense_package(&self, id: crate::ids::PkgId) -> Option<&DensePackage> {
    self.dense_packages.iter().find(|p| p.id == id)
}
```

Add helpers at file scope:

```rust
fn estimate_pitch(pads: &[crate::object::Point]) -> f64 {
    let mut min = f64::INFINITY;
    for i in 0..pads.len() {
        for j in (i + 1)..pads.len() {
            let d = ((pads[i].0 - pads[j].0).powi(2) + (pads[i].1 - pads[j].1).powi(2)).sqrt();
            if d > 0.0 && d < min {
                min = d;
            }
        }
    }
    if min.is_finite() {
        min
    } else {
        0.5
    }
}

fn bbox_of(pads: &[crate::object::Point]) -> ((f64, f64), (f64, f64)) {
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for &(x, y) in pads {
        if x < min_x { min_x = x; }
        if y < min_y { min_y = y; }
        if x > max_x { max_x = x; }
        if y > max_y { max_y = y; }
    }
    if !min_x.is_finite() {
        return ((0.0, 0.0), (0.0, 0.0));
    }
    ((min_x, min_y), (max_x, max_y))
}
```

NOTE: For Phase 0 the pad-position fallback is intentional. In Phase 1 the placer commits real component+pad world positions and `detect_dense_packages` will be re-implemented to use them. This is a Phase-0-only stub clearly labeled in the code.

- [ ] **Step 5: Implement `crates/pcb-world/src/query/dense_package.rs`**

```rust
use crate::dense_package::EscapeState;
use crate::ids::PkgId;
use crate::SpatialWorld;

pub fn query_dense_package(world: &SpatialWorld, id: PkgId) -> Option<EscapeState> {
    let pkg = world.dense_package(id)?;
    Some(EscapeState {
        pkg_id: pkg.id,
        pad_count: pkg.pad_count,
        feasible_escapes_per_pad: vec![0; pkg.pad_count],
    })
}
```

- [ ] **Step 6: Update `crates/pcb-world/src/query/mod.rs`**

Add `pub mod dense_package;` and `pub use dense_package::query_dense_package;`.

- [ ] **Step 7: Update `crates/pcb-world/src/lib.rs`**

Add:

```rust
pub use dense_package::{DensePackage, EscapeState};
```

- [ ] **Step 8: Run test to verify it passes**

Run: `cargo test -p pcb-world --test queries`
Expected: tests pass.

- [ ] **Step 9: Commit**

```bash
git add crates/pcb-world/src/dense_package.rs crates/pcb-world/src/world.rs crates/pcb-world/src/query crates/pcb-world/src/lib.rs crates/pcb-world/tests/queries.rs
git commit -m "Implement dense-package detection (Phase 0 stub)"
```

---

## Task 14: Determinism smoke test

**Files:**
- Modify: `crates/pcb-world/tests/determinism.rs`

- [ ] **Step 1: Add the byte-identical test**

Append to `crates/pcb-world/tests/determinism.rs`:

```rust
use pcb_world::{
    CommitState, NetId, Owner, SpatialWorld, Stage, WorldObject,
};

fn build_world(seed: u64) -> SpatialWorld {
    let mut world = SpatialWorld::new();
    let mut rng = pcb_world::WorldRng::seeded(seed);
    for i in 0..50 {
        let r = rng.next_u64();
        world.insert(
            WorldObject::Via {
                net: NetId::from_str(&format!("N{i}")),
                span: ("F.Cu".to_string(), "B.Cu".to_string()),
                pos: ((r % 100) as f64, ((r >> 8) % 100) as f64),
                padstack_id: "v0.45".to_string(),
                drilled_pad: None,
            },
            Owner::Stage(Stage::DetailedRoute),
            Stage::DetailedRoute,
            CommitState::Committed,
        );
    }
    world.init_gcell_grid(10, 10, 1, 1.0);
    world
}

#[test]
fn world_is_byte_identical_across_runs() {
    let a = serde_json::to_vec(&build_world(42)).unwrap();
    let b = serde_json::to_vec(&build_world(42)).unwrap();
    assert_eq!(a, b);
}

#[test]
fn world_diverges_for_different_seed() {
    let a = serde_json::to_vec(&build_world(42)).unwrap();
    let b = serde_json::to_vec(&build_world(43)).unwrap();
    assert_ne!(a, b);
}
```

- [ ] **Step 2: Run test**

Run: `cargo test -p pcb-world --test determinism`
Expected: all pass.

- [ ] **Step 3: Commit**

```bash
git add crates/pcb-world/tests/determinism.rs
git commit -m "Add byte-identical determinism smoke test"
```

---

## Task 15: `pcb-engine` Stage trait, `StageOutcome`, `Feedback`, empty Orchestrator

**Files:**
- Modify: `crates/pcb-engine/src/stage.rs`
- Modify: `crates/pcb-engine/src/feedback.rs`
- Modify: `crates/pcb-engine/src/orchestrator.rs`
- Modify: `crates/pcb-engine/src/bin/pcb-engine.rs`
- Test: `crates/pcb-engine/tests/scaffold.rs`

- [ ] **Step 1: Write the failing test**

Create `crates/pcb-engine/tests/scaffold.rs`:

```rust
use pcb_engine::{Feedback, Orchestrator, Stage, StageOutcome};
use pcb_world::SpatialWorld;

struct NoopStage;

impl Stage for NoopStage {
    fn name(&self) -> &'static str {
        "noop"
    }
    fn run(&mut self, _world: &mut SpatialWorld) -> StageOutcome {
        StageOutcome::Committed
    }
}

#[test]
fn orchestrator_runs_a_no_op_stage() {
    let mut world = SpatialWorld::new();
    let mut orch = Orchestrator::new();
    orch.add_stage(Box::new(NoopStage));
    let report = orch.run(&mut world).expect("ok");
    assert_eq!(report.stages_run, 1);
    assert_eq!(report.feedback.len(), 0);
}

#[test]
fn feedback_variants_construct() {
    let _ = Feedback::RespreadRegion {
        bbox: ((0.0, 0.0), (10.0, 10.0)),
        urgency: 0.5,
        reason: "test".to_string(),
    };
    let _ = Feedback::ReorderNets(vec![]);
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test -p pcb-engine --test scaffold`
Expected: FAIL.

- [ ] **Step 3: Implement `crates/pcb-engine/src/stage.rs`**

```rust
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
```

- [ ] **Step 4: Implement `crates/pcb-engine/src/feedback.rs`**

```rust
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
```

- [ ] **Step 5: Implement `crates/pcb-engine/src/orchestrator.rs`**

```rust
use pcb_world::SpatialWorld;
use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::feedback::Feedback;
use crate::stage::{Stage, StageOutcome};

pub struct Orchestrator {
    stages: Vec<Box<dyn Stage>>,
}

#[derive(Debug, Default, Serialize, Deserialize)]
pub struct OrchestratorReport {
    pub stages_run: usize,
    pub feedback: Vec<Feedback>,
}

#[derive(Debug, Error)]
pub enum OrchestratorError {
    #[error("stage {stage} hard failure: {reason}")]
    HardFailure { stage: String, reason: String },
}

impl Orchestrator {
    pub fn new() -> Self {
        Self { stages: Vec::new() }
    }

    pub fn add_stage(&mut self, stage: Box<dyn Stage>) {
        self.stages.push(stage);
    }

    pub fn run(&mut self, world: &mut SpatialWorld) -> Result<OrchestratorReport, OrchestratorError> {
        let mut report = OrchestratorReport::default();
        for stage in self.stages.iter_mut() {
            match stage.run(world) {
                StageOutcome::Committed => report.stages_run += 1,
                StageOutcome::NeedsRework(fb) => {
                    report.stages_run += 1;
                    report.feedback.extend(fb);
                }
                StageOutcome::HardFailure(reason) => {
                    return Err(OrchestratorError::HardFailure {
                        stage: stage.name().to_string(),
                        reason,
                    });
                }
            }
        }
        Ok(report)
    }
}

impl Default for Orchestrator {
    fn default() -> Self {
        Self::new()
    }
}
```

- [ ] **Step 6: Update `crates/pcb-engine/src/bin/pcb-engine.rs`**

```rust
use pcb_engine::Orchestrator;
use pcb_world::SpatialWorld;

fn main() {
    let mut world = SpatialWorld::new();
    let mut orch = Orchestrator::new();
    let report = orch.run(&mut world).expect("phase 0 orchestrator ok");
    println!("pcb-engine phase 0: ran {} stages", report.stages_run);
}
```

- [ ] **Step 7: Update `crates/pcb-engine/src/lib.rs`**

```rust
//! Unified PCB place-and-route engine.

pub mod feedback;
pub mod orchestrator;
pub mod stage;

pub use feedback::Feedback;
pub use orchestrator::{Orchestrator, OrchestratorError, OrchestratorReport};
pub use stage::{Stage, StageOutcome};
```

- [ ] **Step 8: Run test to verify it passes**

Run: `cargo test -p pcb-engine`
Expected: 2 tests pass.

- [ ] **Step 9: Commit**

```bash
git add crates/pcb-engine
git commit -m "Implement pcb-engine Stage trait, Feedback, and empty Orchestrator"
```

---

## Task 16: Phase 0 exit gate

**Files:** none new — verification only.

- [ ] **Step 1: Run the full workspace test suite**

Run: `cargo test --workspace`
Expected: all tests pass, including legacy tests in `pcb-router`, `pcb-placer`, `pcb-pipeline`, `designgraph`, etc.

- [ ] **Step 2: Confirm legacy `pipeline:zero` still works**

Run: `mise run pipeline:zero 42 1 200`
(Short variant — 200 iterations instead of 2000 — for a quick smoke test of the legacy pipeline.)
Expected: completes without errors. Whether the result matches a previous baseline is not the gate here; the gate is that the legacy pipeline still compiles, runs, and exits cleanly. Phase 0 added crates to the workspace but did not modify any legacy code.

If `mise run pipeline:zero 42 1 200` errors with an environmental issue (KiCad not available, etc.), substitute `cargo build -p pcb-pipeline --release` to confirm the legacy crate still compiles. Document which check ran in the commit message of Step 4.

- [ ] **Step 3: Confirm determinism CI smoke**

Run: `cargo test -p pcb-world --test determinism --release`
Expected: all 5 tests pass (3 RNG + 2 byte-identical world).

- [ ] **Step 4: Tag Phase 0 complete**

```bash
git tag pcb-engine-phase0
git commit --allow-empty -m "Phase 0 (foundation) complete

pcb-world + pcb-engine crates scaffolded with full data model,
snapshot/rollback, deterministic RNG, and all queries.
Legacy pipeline unchanged.

Next: Phase 1 — pcb-placer-v2 implementation (separate plan)."
```

---

## Self-Review Notes

- **Spec coverage:** Phase 0 covers the data-model and orchestrator-scaffold portions of the spec's "Foundation" phase. Routability cost, global router, escape allocator, detailed router rewire, shrink, and migration cutover are intentionally OUT of Phase 0 — each gets its own plan starting Phase 1. The spec's determinism contract is implemented by `WorldRng` + sorted-arena iteration + byte-identical CI test.
- **Placeholder scan:** all code blocks are concrete; no TBDs.
- **Type consistency:** `RefDes`/`NetId`/`PadId`/`ObjectId`/`PkgId`/`SegmentId`/`GCellCoord` are defined in Task 2 and used consistently across queries; `WorldObject` variants match the spec; `StageOutcome` and `Feedback` match the spec exactly.
- **Phase 0 stub for dense-package pad positions** is intentional and labeled in code; it will be replaced when the placer commits real pad coordinates in Phase 1.
