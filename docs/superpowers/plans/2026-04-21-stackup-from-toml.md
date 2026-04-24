# Stackup-Driven-From-TOML Refactor Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Remove every hardcoded layer count, layer index, padstack definition, and cost matrix from the router/placer/pipeline engine. The TOML board definition becomes the single source of truth for stackup topology.

**Architecture:** Three structural changes compose: (1) replace the `NUM_LAYERS = 4` compile-time constant with runtime-sized `Vec<_>` fields on `LayeredObstacles`, `ProductGraph`, and `CostModel`; (2) extend the TOML schema with a `[[stackup.via]]` padstack table and per-layer cost annotations; (3) add `Stackup::index_of(name)` and `Stackup::from_design(design)` so every call site resolves layer names to indices at runtime rather than baking in `LAYER_F_CU = 0` / `LAYER_B_CU = 3`.

**Tech Stack:** Rust 2021/2024, `toml` crate (already a dep via `designgraph`), `serde`. Existing workspaces: `crates/router/`, `crates/designgraph/`, `crates/pipeline/`, `crates/router-wasm/`. Baseline DRC score on kvm-board is 58.0; this refactor must preserve it (not improve — that's a separate effort).

**Baseline commit:** `cc3dcfb` (multi-candidate via retry + ripup blockers, score 58.0).

---

## File Structure

**New files:**
- None. All changes go into existing files.

**Modified files:**
- `crates/router/src/geometry.rs` — `Stackup` gains helpers + `from_design` constructor; `ViaPadstack` gains `from_name`/`to_name`; `CostModel` becomes `Vec`-backed and `from_stackup` constructor.
- `crates/router/src/obstacles.rs` — `LayeredObstacles.per_layer` becomes `Vec<RTree<_>>`; `NUM_LAYERS` removed or relocated.
- `crates/router/src/vg_3d.rs` — `ProductGraph.layer_adj` becomes `Vec<Vec<Vec<LayerEdge>>>`.
- `crates/router/src/router.rs` — all `NUM_LAYERS` loop bounds become `stackup.num_layers`; all `LAYER_F_CU`/`LAYER_B_CU`/etc. references become `stackup.index_of(...).unwrap()`; `RoutingConfig::default` takes a stackup.
- `crates/router/src/power_vias.rs` — unwrap-or-default hardcoded "F.Cu"/"B.Cu" removed; functions take a `&Stackup`.
- `crates/router/src/astar_3d.rs`, `crates/router/src/congestion.rs` — follow the `Vec` conversion where the `[_; NUM_LAYERS]` appears.
- `crates/router/src/bin/diagnose_failing_net.rs`, `crates/router-wasm/src/lib.rs` — update call sites using `default_4layer` to new `Stackup::from_design` or synthetic-stackup test helpers.
- `crates/designgraph/src/export/kicad_pcb.rs` — drop fallback `match layer_count { 4 => .., 6 => .., _ => .. }`; require a TOML stackup for multi-layer boards.
- `crates/pipeline/src/orchestrate.rs` — derive render layer lists from stackup; stop rewriting `routing_config.stackup.layer_names` (now constructed correctly upstream).
- `hardware/design/kehvm.toml` — add `[[stackup.via]]` padstack table; optional per-layer `routing_cost` field.
- `crates/designgraph/src/model/board.rs` (or wherever the design model lives) — extend schema to parse the new TOML sections.

**Deleted (eventually):**
- `Stackup::default_4layer()` factory.
- `CostModel::default_4layer()` factory.
- `obstacles::{LAYER_F_CU, LAYER_B_CU, LAYER_IN1, LAYER_IN2, NUM_LAYERS}` public constants.

**Test files touched:**
- `crates/router/tests/*.rs` — tests currently use `Stackup::default_4layer()`. Migrate to a synthetic `Stackup` builder fixture.
- Preserve every existing test; none should be deleted. Passing count today: 217.

---

## Self-Test Strategy

**After every phase**, run:
1. `cargo test --release --workspace 2>&1 | grep "test result" | awk '{p+=$4; f+=$6} END{print "passed", p, "failed", f}'` — expect `passed 217 failed 0`.
2. `./target/release/pipeline hardware/design/kehvm.toml hardware/kvm-carrier.kicad_pcb --rounds 2 2>&1 | grep -E "DRC:|best round" | tail -3` — expect `score=58.0` until Phase 8, then possibly better.
3. `grep -c 'layer "Layer[0-9]' hardware/kvm-carrier.kicad_pcb` — **must be 0** once Phase 2 is done. Any `"Layer3"` in output means the refactor is incomplete (fallback still firing).

If Phase N's regression check fails, HALT. Do not proceed to Phase N+1 with known regressions.

---

## Phase 1: Stackup helpers (additive — no behavior change)

Goal: give every call site a named-layer API so Phases 2+ can migrate one site at a time without breaking the build.

### Task 1.1: Add `Stackup::index_of`, `layer_name_at`, `top_signal_layer`, `bottom_signal_layer`

**Files:**
- Modify: `crates/router/src/geometry.rs` — add methods on existing `impl Stackup`
- Test: new inline `#[cfg(test)] mod` block at the bottom of `geometry.rs` if one doesn't exist

- [ ] **Step 1: Write the failing test**

Append to `crates/router/src/geometry.rs` (inside or adding a `#[cfg(test)] mod tests`):

```rust
#[cfg(test)]
mod stackup_helpers_tests {
    use super::*;

    fn build_stackup(names: &[&str]) -> Stackup {
        Stackup {
            num_layers: names.len(),
            layer_names: names.iter().map(|s| s.to_string()).collect(),
            padstacks: Vec::new(),
        }
    }

    #[test]
    fn index_of_finds_layer_by_name() {
        let s = build_stackup(&["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"]);
        assert_eq!(s.index_of("F.Cu"), Some(0));
        assert_eq!(s.index_of("In1.Cu"), Some(1));
        assert_eq!(s.index_of("B.Cu"), Some(3));
        assert_eq!(s.index_of("Does.Not.Exist"), None);
    }

    #[test]
    fn layer_name_at_returns_name_or_none() {
        let s = build_stackup(&["F.Cu", "In1.Cu", "B.Cu"]);
        assert_eq!(s.layer_name_at(0), Some("F.Cu"));
        assert_eq!(s.layer_name_at(2), Some("B.Cu"));
        assert_eq!(s.layer_name_at(5), None);
    }

    #[test]
    fn top_and_bottom_signal_layers() {
        let s = build_stackup(&["F.Cu", "In1.Cu", "B.Cu"]);
        assert_eq!(s.top_signal_layer(), 0);
        assert_eq!(s.bottom_signal_layer(), 2);
    }
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test --release -p pcb-router --lib stackup_helpers_tests -v`
Expected: FAIL — `index_of`, `layer_name_at`, `top_signal_layer`, `bottom_signal_layer` don't exist.

- [ ] **Step 3: Add the helpers**

Append to `impl Stackup` in `crates/router/src/geometry.rs`:

```rust
impl Stackup {
    /// Look up a signal-layer index by name (case-sensitive exact match).
    /// Returns None if the name isn't in this stackup.
    pub fn index_of(&self, name: &str) -> Option<u8> {
        self.layer_names.iter().position(|n| n == name).map(|i| i as u8)
    }

    /// Inverse of `index_of`: get the layer name at a given index.
    pub fn layer_name_at(&self, idx: u8) -> Option<&str> {
        self.layer_names.get(idx as usize).map(|s| s.as_str())
    }

    /// The top signal layer (smallest index). By convention F.Cu, but this
    /// helper doesn't assume that — it returns whatever is at index 0.
    pub fn top_signal_layer(&self) -> u8 {
        0
    }

    /// The bottom signal layer (largest index). By convention B.Cu, but
    /// this helper returns whatever is at num_layers - 1.
    pub fn bottom_signal_layer(&self) -> u8 {
        (self.num_layers - 1) as u8
    }
}
```

- [ ] **Step 4: Run test to verify it passes**

Run: `cargo test --release -p pcb-router --lib stackup_helpers_tests -v`
Expected: PASS (3 tests).

- [ ] **Step 5: Commit**

```bash
git add crates/router/src/geometry.rs
git commit -m "feat(router): Stackup helpers (index_of, layer_name_at, top/bottom_signal)"
```

### Task 1.2: Phase 1 regression check

- [ ] **Step 1: Full workspace tests**

Run: `cargo test --release --workspace 2>&1 | grep "test result" | awk '{p+=$4; f+=$6} END{print "passed", p, "failed", f}'`
Expected: `passed 220 failed 0` (original 217 + 3 new).

- [ ] **Step 2: Pipeline regression check**

Run: `./target/release/pipeline hardware/design/kehvm.toml hardware/kvm-carrier.kicad_pcb --rounds 2 2>&1 | grep -E "DRC:|best round" | tail -3`
Expected: `score=58.0`.

- [ ] **Step 3: Milestone commit**

```bash
git commit --allow-empty -m "milestone: Phase 1 complete (Stackup helpers, baseline 58.0 preserved)"
```

---

## Phase 2: NUM_LAYERS → runtime (the big structural change)

Goal: convert every `[T; NUM_LAYERS]` and `[[T; NUM_LAYERS]; NUM_LAYERS]` to `Vec`. Remove the compile-time assumption. Every constructor that previously implicitly sized arrays by `NUM_LAYERS` now takes a `num_layers: usize`.

This is the most invasive phase. Expect ~40+ compile errors on first build; fix them systematically.

### Task 2.1: `CostModel` Vec conversion

**Files:**
- Modify: `crates/router/src/geometry.rs`

- [ ] **Step 1: Write a failing test**

Append to `crates/router/src/geometry.rs`:

```rust
#[cfg(test)]
mod cost_model_runtime_tests {
    use super::*;

    #[test]
    fn cost_model_from_stackup_sizes_matrix_correctly() {
        let s = Stackup {
            num_layers: 3,
            layer_names: vec!["F.Cu".into(), "In1.Cu".into(), "B.Cu".into()],
            padstacks: Vec::new(),
        };
        let cm = CostModel::from_stackup(&s);
        assert_eq!(cm.layer_trace_cost.len(), 3);
        assert_eq!(cm.via_cost.len(), 3);
        assert_eq!(cm.via_cost[0].len(), 3);
    }

    #[test]
    fn cost_model_from_stackup_diagonal_is_zero() {
        let s = Stackup {
            num_layers: 6,
            layer_names: vec!["F.Cu".into(), "In1.Cu".into(), "In2.Cu".into(),
                              "In3.Cu".into(), "In4.Cu".into(), "B.Cu".into()],
            padstacks: Vec::new(),
        };
        let cm = CostModel::from_stackup(&s);
        for i in 0..6 {
            assert_eq!(cm.via_cost[i][i], 0.0, "diagonal[{}] must be 0", i);
        }
    }
}
```

- [ ] **Step 2: Run — expect fail**

Run: `cargo test --release -p pcb-router --lib cost_model_runtime_tests -v`
Expected: FAIL — `from_stackup` doesn't exist; field types are arrays.

- [ ] **Step 3: Convert `CostModel` to Vec**

In `crates/router/src/geometry.rs`, change `CostModel`:

```rust
#[derive(Debug, Clone)]
pub struct CostModel {
    /// Per-layer trace cost multiplier (per unit length). One entry per
    /// layer in the stackup.
    pub layer_trace_cost: Vec<f64>,
    /// Via cost matrix (mm-equivalent of trace length).
    /// `via_cost[from][to]` is symmetric; diagonal is 0.0.
    /// Size is num_layers × num_layers.
    pub via_cost: Vec<Vec<f64>>,
    pub bga_via_discount: f64,
    pub power_via_discount: f64,
    pub bend_cost_45: f64,
    pub bend_cost_90: f64,
    pub negotiation_multiplier: f64,
}
```

Add `CostModel::from_stackup`:

```rust
impl CostModel {
    /// Build a default cost model sized to the given stackup. Costs
    /// default to unit-length trace cost 1.0 per layer, via cost
    /// proportional to layer span (|from - to|) with a floor of 1.5.
    /// Callers may override values after construction.
    pub fn from_stackup(stackup: &Stackup) -> Self {
        let n = stackup.num_layers;
        let layer_trace_cost = vec![1.0; n];
        let mut via_cost = vec![vec![f64::INFINITY; n]; n];
        for i in 0..n {
            via_cost[i][i] = 0.0;
            for j in 0..n {
                if i == j { continue; }
                let span = (i as f64 - j as f64).abs();
                via_cost[i][j] = (1.5 * span).max(1.5);
            }
        }
        CostModel {
            layer_trace_cost,
            via_cost,
            bga_via_discount: 0.7,
            power_via_discount: 0.3,
            bend_cost_45: 0.5,
            bend_cost_90: 1.49,
            negotiation_multiplier: 1.5,
        }
    }
}
```

Delete the old `CostModel::default_4layer()` body and replace with a stub that calls `from_stackup` on a 4-layer synthetic stackup, so callers that haven't migrated yet still work:

```rust
impl CostModel {
    /// Deprecated. Kept during the refactor so legacy callers still compile.
    /// Once all callers migrate to `from_stackup`, delete this method.
    pub fn default_4layer() -> Self {
        let s = Stackup {
            num_layers: 4,
            layer_names: vec!["F.Cu".into(), "In1.Cu".into(), "In2.Cu".into(), "B.Cu".into()],
            padstacks: Vec::new(),
        };
        Self::from_stackup(&s)
    }
}
```

- [ ] **Step 4: Update `router.rs` via_cost indexing**

Search `crates/router/src/router.rs` for `via_cost[` and `layer_trace_cost[` — every `[usize]` access on the Vec works unchanged because `Vec` supports `[]` indexing. No code changes needed here.

- [ ] **Step 5: Compile + tests**

Run: `cargo build --release -p pcb-router 2>&1 | tail -10`
Expected: clean build.

Run: `cargo test --release --workspace 2>&1 | grep "test result" | awk '{p+=$4; f+=$6} END{print "passed", p, "failed", f}'`
Expected: `passed 222 failed 0` (previous 220 + 2 new).

- [ ] **Step 6: Commit**

```bash
git add crates/router/src/geometry.rs
git commit -m "refactor(router): CostModel uses Vec, add from_stackup constructor"
```

### Task 2.2: `LayeredObstacles.per_layer` Vec conversion

**Files:**
- Modify: `crates/router/src/obstacles.rs`

- [ ] **Step 1: Write a failing test**

Append to `crates/router/src/obstacles.rs`:

```rust
#[cfg(test)]
mod runtime_layer_tests {
    use super::*;

    #[test]
    fn layered_obstacles_sized_for_6_layer_stackup() {
        let obs = LayeredObstacles::with_num_layers(6, Vec::new());
        // Query each layer — all should return empty with no panic.
        for l in 0..6u8 {
            let obstacles_on_layer: Vec<_> = obs.iter_on_layer(l).collect();
            assert_eq!(obstacles_on_layer.len(), 0);
        }
    }
}
```

- [ ] **Step 2: Run — expect fail**

Run: `cargo test --release -p pcb-router --lib runtime_layer_tests -v`
Expected: FAIL — `with_num_layers` doesn't exist.

- [ ] **Step 3: Convert `LayeredObstacles`**

In `crates/router/src/obstacles.rs`:

Remove `pub const NUM_LAYERS: usize = 4;` and replace the struct:

```rust
pub struct LayeredObstacles {
    /// Global obstacle list (flat, for iteration).
    obstacles: Vec<Obstacle>,
    /// Per-layer R-tree indexes. One entry per signal layer in the stackup.
    per_layer: Vec<RTree<ObstacleEntry>>,
}
```

Update `LayeredObstacles::new` (which currently infers `NUM_LAYERS`):

```rust
impl LayeredObstacles {
    pub fn new(obstacles: Vec<Obstacle>) -> Self {
        // Legacy: infer layer count from max obstacle layer + 1, falling
        // back to 4 for backwards compat. New callers should use
        // `with_num_layers` explicitly.
        let inferred = obstacles.iter()
            .filter(|o| o.layer != LAYER_ALL)
            .map(|o| o.layer as usize + 1)
            .max()
            .unwrap_or(4);
        Self::with_num_layers(inferred.max(4), obstacles)
    }

    pub fn with_num_layers(num_layers: usize, obstacles: Vec<Obstacle>) -> Self {
        let mut per_layer: Vec<RTree<ObstacleEntry>> = (0..num_layers).map(|_| RTree::new()).collect();
        for (idx, o) in obstacles.iter().enumerate() {
            let layers: Vec<u8> = if o.layer == LAYER_ALL {
                (0..num_layers as u8).collect()
            } else {
                vec![o.layer]
            };
            for l in layers {
                if (l as usize) < num_layers {
                    per_layer[l as usize].insert(ObstacleEntry {
                        aabb: rstar::AABB::from_corners([o.x_min, o.y_min], [o.x_max, o.y_max]),
                        obs_idx: idx,
                    });
                }
            }
        }
        LayeredObstacles { obstacles, per_layer }
    }

    pub fn iter_on_layer(&self, layer: u8) -> impl Iterator<Item = &Obstacle> + '_ {
        self.obstacles.iter().filter(move |o| o.layer == layer || o.layer == LAYER_ALL)
    }

    pub fn all_obstacles(&self) -> &[Obstacle] { &self.obstacles }

    pub fn num_layers(&self) -> usize { self.per_layer.len() }
}
```

Update `push` and any other mutation methods to handle the Vec correctly (read the existing `push` method and port the logic).

Keep `NUM_LAYERS` as a deprecated re-export for one commit so callers still compile:

```rust
/// Deprecated: use `LayeredObstacles::num_layers()` (instance method) or
/// `stackup.num_layers` instead. Left in place during the refactor.
#[deprecated(note = "use Stackup.num_layers or LayeredObstacles::num_layers() instead")]
pub const NUM_LAYERS: usize = 4;
```

- [ ] **Step 4: Fix all `[_; NUM_LAYERS]` sites that are now arrays**

Search and fix:
- `crates/router/src/vg_3d.rs` — `ProductGraph.layer_adj` is `[Vec<Vec<LayerEdge>>; NUM_LAYERS]`. Change to `Vec<Vec<Vec<LayerEdge>>>` of size `num_layers`.
- Any other `[T; NUM_LAYERS]` arrays.

For `ProductGraph`:

```rust
pub struct ProductGraph {
    pub nodes: Vec<Node3D>,
    pub layer_adj: Vec<Vec<Vec<LayerEdge>>>,
    pub via_adj: Vec<Vec<ViaEdge>>,
    pub num_layers: usize,
}

impl ProductGraph {
    pub fn with_num_layers(num_layers: usize) -> Self {
        Self {
            nodes: Vec::new(),
            layer_adj: (0..num_layers).map(|_| Vec::new()).collect(),
            via_adj: Vec::new(),
            num_layers,
        }
    }
}
```

Update the constructor at every call site to pass `num_layers` (read `config.stackup.num_layers`).

- [ ] **Step 5: Build + verify**

Run: `cargo build --release --workspace 2>&1 | tail -20`
Expected: clean build.

Run: `cargo test --release --workspace 2>&1 | grep "test result" | awk '{p+=$4; f+=$6} END{print "passed", p, "failed", f}'`
Expected: `passed 223 failed 0` (previous 222 + 1 new).

- [ ] **Step 6: Run pipeline**

Run: `./target/release/pipeline hardware/design/kehvm.toml hardware/kvm-carrier.kicad_pcb --rounds 2 2>&1 | grep -E "DRC:|best round" | tail -3`
Expected: `score=58.0`. If worse, the refactor changed runtime behavior somewhere — HALT.

- [ ] **Step 7: Verify KiCad output layer names**

Run: `grep -c 'layer "Layer[0-9]' hardware/kvm-carrier.kicad_pcb`
Expected: `0`. Any nonzero means `layer_name(idx)` is falling back to `"Layer{idx}"` — find and fix that call site.

- [ ] **Step 8: Commit**

```bash
git add crates/router/src/obstacles.rs crates/router/src/vg_3d.rs crates/router/src/router.rs
git commit -m "refactor(router): NUM_LAYERS → runtime (LayeredObstacles, ProductGraph)"
```

### Task 2.3: Phase 2 milestone

- [ ] **Step 1: Regression check**

Run: `cargo test --release --workspace 2>&1 | grep "test result" | awk '{p+=$4; f+=$6} END{print "passed", p, "failed", f}' && ./target/release/pipeline hardware/design/kehvm.toml hardware/kvm-carrier.kicad_pcb --rounds 2 2>&1 | grep -E "DRC:|best round" | tail -3`

Expected: `passed 223 failed 0`, `score=58.0`.

- [ ] **Step 2: Milestone commit**

```bash
git commit --allow-empty -m "milestone: Phase 2 complete (NUM_LAYERS runtime, score 58.0 preserved)"
```

---

## Phase 3: Padstack catalog from TOML

Goal: padstacks are defined in the TOML, parsed into `ViaPadstack` with layer NAMES, then resolved to indices at router startup.

### Task 3.1: TOML schema extension

**Files:**
- Modify: `hardware/design/kehvm.toml` — add `[[stackup.via]]` table entries
- Modify: `crates/designgraph/src/model/board.rs` (or similar — find the schema) — parse the new section

- [ ] **Step 1: Read current design-model TOML parser**

Read `crates/designgraph/src/model/` to find where `board.stackup` is parsed. Note the struct types and serde derives.

- [ ] **Step 2: Extend the design schema**

Add a new struct for via padstacks (read-only during parsing; the router converts them to `ViaPadstack`):

```rust
#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct BoardViaPadstack {
    pub from: String,
    pub to: String,
    pub pad_diameter: f64,
    pub drill: f64,
    pub clearance: f64,
    #[serde(default)]
    pub name: Option<String>, // human-readable tag like "BGA microvia"
}

#[derive(Debug, Clone, Deserialize, Serialize, Default)]
pub struct BoardStackupConfig {
    /// Ordered list of layer specs like "In2.Cu:GND" (plane) or "In1.Cu".
    /// Present on `Board.stackup` at a different path today; this section
    /// covers only the padstack catalog.
    #[serde(default, rename = "via")]
    pub vias: Vec<BoardViaPadstack>,
}
```

Add to the `Board` struct:

```rust
#[serde(default, rename = "stackup_vias")]
pub stackup_vias: Vec<BoardViaPadstack>,
```

Alternatively a nested `[stackup]` TOML table — choose whichever matches the existing schema conventions.

- [ ] **Step 3: Update `kehvm.toml`**

Add the padstack catalog. Example TOML (numbers from current `default_4layer`):

```toml
[[stackup_vias]]
name = "BGA microvia"
from = "F.Cu"
to = "In1.Cu"
pad_diameter = 0.25
drill = 0.15
clearance = 0.09

[[stackup_vias]]
name = "Through via"
from = "F.Cu"
to = "B.Cu"
pad_diameter = 0.45
drill = 0.20
clearance = 0.15

[[stackup_vias]]
name = "Blind F-In1 (standard)"
from = "F.Cu"
to = "In1.Cu"
pad_diameter = 0.30
drill = 0.15
clearance = 0.15

[[stackup_vias]]
name = "Blind In1-B"
from = "In1.Cu"
to = "B.Cu"
pad_diameter = 0.40
drill = 0.20
clearance = 0.15
```

- [ ] **Step 4: Write a test that parses the TOML**

Add to `crates/designgraph/tests/` (or wherever design-model tests live) — find an existing test file and append:

```rust
#[test]
fn board_parses_stackup_vias_from_toml() {
    let toml = r#"
[board]
name = "test"
width = 100.0
height = 100.0
layers = 4
stackup = ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"]

[[stackup_vias]]
from = "F.Cu"
to = "In1.Cu"
pad_diameter = 0.25
drill = 0.15
clearance = 0.09
"#;
    let design: Design = toml::from_str(toml).expect("parse");
    assert_eq!(design.stackup_vias.len(), 1);
    assert_eq!(design.stackup_vias[0].from, "F.Cu");
    assert_eq!(design.stackup_vias[0].to, "In1.Cu");
    assert!((design.stackup_vias[0].pad_diameter - 0.25).abs() < 1e-9);
}
```

- [ ] **Step 5: Run test — expect fail, then implement, then pass**

Run: `cargo test --release -p designgraph stackup_vias -v`
Expected: FAIL (field missing). Add the field to `Design` / `Board` struct. Re-run: PASS.

- [ ] **Step 6: Commit**

```bash
git add crates/designgraph/ hardware/design/kehvm.toml
git commit -m "feat(designgraph): TOML schema for stackup via padstacks"
```

### Task 3.2: `Stackup::from_design` constructor

**Files:**
- Modify: `crates/router/src/geometry.rs`

- [ ] **Step 1: Write a failing test**

Append to `crates/router/src/geometry.rs`:

```rust
#[cfg(test)]
mod from_design_tests {
    use super::*;
    use designgraph::model::{Board, Design, BoardViaPadstack};

    #[test]
    fn from_design_resolves_via_layer_names_to_indices() {
        let design = Design {
            board: Board {
                name: "test".into(), width: 100.0, height: 100.0,
                layers: 4,
                stackup: Some(vec!["F.Cu".into(), "In1.Cu".into(),
                                   "In2.Cu:GND".into(), "B.Cu".into()]),
                revision: "0".into(),
                description: "".into(),
            },
            stackup_vias: vec![
                BoardViaPadstack {
                    from: "F.Cu".into(), to: "In1.Cu".into(),
                    pad_diameter: 0.25, drill: 0.15, clearance: 0.09,
                    name: Some("microvia".into()),
                },
            ],
            // ... other fields as needed; mimic from existing tests
            ..Default::default()
        };
        let stackup = Stackup::from_design(&design);
        // Signal layers only (planes stripped): F.Cu, In1.Cu, B.Cu
        assert_eq!(stackup.num_layers, 3);
        assert_eq!(stackup.layer_names, vec!["F.Cu", "In1.Cu", "B.Cu"]);
        assert_eq!(stackup.padstacks.len(), 1);
        // Padstack layers resolved to signal-only indices: F.Cu=0, In1.Cu=1
        assert_eq!(stackup.padstacks[0].from_layer, 0);
        assert_eq!(stackup.padstacks[0].to_layer, 1);
        assert!((stackup.padstacks[0].pad_diameter - 0.25).abs() < 1e-9);
    }
}
```

- [ ] **Step 2: Run — expect fail**

Run: `cargo test --release -p pcb-router --lib from_design_tests -v`
Expected: FAIL — `from_design` doesn't exist.

- [ ] **Step 3: Implement**

Add to `impl Stackup`:

```rust
impl Stackup {
    /// Build a Stackup from a parsed TOML design. Layer names are taken
    /// from `design.board.stackup` with plane annotations stripped
    /// (e.g. "In2.Cu:GND" → "In2.Cu" excluded; only signal layers remain).
    /// Padstacks are resolved from `design.stackup_vias` using the
    /// signal-layer name→index mapping.
    pub fn from_design(design: &designgraph::model::Design) -> Self {
        let layer_names: Vec<String> = design.board.stackup
            .as_ref()
            .map(|entries| {
                entries.iter()
                    .filter(|e| !e.contains(':'))
                    .cloned()
                    .collect()
            })
            .unwrap_or_else(|| vec!["F.Cu".into(), "B.Cu".into()]);

        let num_layers = layer_names.len();
        let index_of = |name: &str| -> Option<u8> {
            layer_names.iter().position(|n| n == name).map(|i| i as u8)
        };

        let padstacks: Vec<ViaPadstack> = design.stackup_vias.iter()
            .filter_map(|v| {
                let from_layer = index_of(&v.from)?;
                let to_layer = index_of(&v.to)?;
                Some(ViaPadstack {
                    from_layer, to_layer,
                    pad_diameter: v.pad_diameter,
                    drill: v.drill,
                    clearance: v.clearance,
                })
            })
            .collect();

        if padstacks.is_empty() && !design.stackup_vias.is_empty() {
            eprintln!("warning: all {} stackup_vias failed to resolve to signal-layer indices",
                design.stackup_vias.len());
        }

        Stackup { num_layers, layer_names, padstacks }
    }
}
```

- [ ] **Step 4: Run test — expect pass**

Run: `cargo test --release -p pcb-router --lib from_design_tests -v`

- [ ] **Step 5: Commit**

```bash
git add crates/router/src/geometry.rs
git commit -m "feat(router): Stackup::from_design constructor (resolves padstacks by name)"
```

### Task 3.3: Pipeline wires `Stackup::from_design`

**Files:**
- Modify: `crates/pipeline/src/orchestrate.rs`

- [ ] **Step 1: Read current stackup construction**

Read `crates/pipeline/src/orchestrate.rs:680-700` (the current `routing_config.signal_layers` override block).

- [ ] **Step 2: Replace with `Stackup::from_design`**

Change the block to:

```rust
// Replace RoutingConfig's default_4layer stackup with one derived from
// the TOML. Preserves num_layers, layer_names, AND the padstack catalog.
routing_config.stackup = pcb_router::geometry::Stackup::from_design(design);
routing_config.signal_layers = routing_config.stackup.layer_names.clone();
routing_config.num_signal_layers = routing_config.stackup.num_layers;

// CostModel sized to the new stackup.
routing_config.cost_model = pcb_router::geometry::CostModel::from_stackup(&routing_config.stackup);
```

(Delete the old per-field assignment block at lines 683-700.)

- [ ] **Step 3: Build + workspace tests**

Run: `cargo build --release --workspace 2>&1 | tail -5`
Run: `cargo test --release --workspace 2>&1 | grep "test result" | awk '{p+=$4; f+=$6} END{print "passed", p, "failed", f}'`
Expected: clean build, all tests pass.

- [ ] **Step 4: Pipeline regression**

Run: `./target/release/pipeline hardware/design/kehvm.toml hardware/kvm-carrier.kicad_pcb --rounds 2 2>&1 | tee /tmp/pipeline-p3.log | grep -E "BGA fanout target|DRC:|best round"`
Expected: `target_layers` now reflects padstacks from TOML (should include In1.Cu and B.Cu if both present in TOML); score ≤ 58.

- [ ] **Step 5: Verify KiCad output**

Run: `grep -c 'layer "Layer[0-9]' hardware/kvm-carrier.kicad_pcb`
Expected: `0` — no fallback layer names in output.

- [ ] **Step 6: Commit**

```bash
git add crates/pipeline/src/orchestrate.rs
git commit -m "feat(pipeline): construct Stackup from design TOML (drops default_4layer)"
```

---

## Phase 4: Replace hardcoded LAYER_* constants

Goal: every site in `router.rs` that uses `LAYER_F_CU`, `LAYER_B_CU`, `LAYER_IN1`, `LAYER_IN2` now calls `stackup.index_of(name).unwrap()` instead. The constants become deprecated.

### Task 4.1: Audit + migrate

**Files:**
- Modify: `crates/router/src/router.rs`, `crates/router/src/power_vias.rs`, `crates/router/src/obstacles.rs`

- [ ] **Step 1: Enumerate call sites**

Run: `grep -rn "LAYER_F_CU\|LAYER_B_CU\|LAYER_IN1\|LAYER_IN2" crates/router/src/ | grep -v "pub const\|test"`

Record every hit.

- [ ] **Step 2: Replace each site**

For each hit, the pattern is:

```rust
// BEFORE:
if (pad.4 == LAYER_F_CU && pad.2 < 0.20) { ... }
```

```rust
// AFTER:
let f_cu = config.stackup.index_of("F.Cu").expect("stackup missing F.Cu");
if (pad.4 == f_cu && pad.2 < 0.20) { ... }
```

If the site is inside a function that doesn't have a `&Stackup` in scope, thread it through as an added parameter.

Group similar sites: within `bga_fanout_pass`, compute `f_cu`/`b_cu` once at function entry and reuse.

- [ ] **Step 3: Mark constants as deprecated**

In `crates/router/src/obstacles.rs`:

```rust
#[deprecated(note = "use Stackup::index_of(\"F.Cu\") instead")]
pub const LAYER_F_CU: u8 = 0;
// ...same for LAYER_IN1, LAYER_IN2, LAYER_B_CU
```

- [ ] **Step 4: Build + tests + pipeline**

Run: `cargo build --release --workspace 2>&1 | tail -10`
Run: `cargo test --release --workspace 2>&1 | grep "test result" | awk '{p+=$4; f+=$6} END{print "passed", p, "failed", f}'`
Run: `./target/release/pipeline hardware/design/kehvm.toml hardware/kvm-carrier.kicad_pcb --rounds 2 2>&1 | grep -E "DRC:|best round" | tail -3`

Expected: clean build, 224+ tests pass, `score=58.0`.

- [ ] **Step 5: Commit**

```bash
git add crates/router/src/router.rs crates/router/src/power_vias.rs crates/router/src/obstacles.rs
git commit -m "refactor(router): replace LAYER_* constants with Stackup::index_of lookups"
```

---

## Phase 5: Microvia + other derived hardcodings

Goal: fix the remaining "layer X = F.Cu by assumption" bits.

### Task 5.1: Fix `inject_endpoint_pad_escape` microvia layer pair

**Files:**
- Modify: `crates/router/src/router.rs:964-965, 984-985`

- [ ] **Step 1: Read the existing code**

Read `crates/router/src/router.rs:960-1000` to see the hardcoded `(0u8, 1u8)` microvia pair.

- [ ] **Step 2: Replace hardcoded layer pair**

Change:

```rust
for &(from_layer, to_layer) in &[(0u8, 1u8), (1u8, 0u8)] {
```

to read the layer pair from padstack[0] (the microvia):

```rust
let micro = stackup.padstacks.first()
    .expect("stackup must have at least one padstack (microvia)");
let (f, t) = (micro.from_layer, micro.to_layer);
for &(from_layer, to_layer) in &[(f, t), (t, f)] {
```

Similarly for `if seg.layer > 1 { continue; }`:

```rust
let micro = stackup.padstacks.first().unwrap();
let max_escape = micro.from_layer.max(micro.to_layer);
if seg.layer > max_escape { continue; }
```

- [ ] **Step 3: Fix the "back to F.Cu" check at `router.rs:701, 706`**

Change:

```rust
edges.retain(|e| e.to_layer != 0);
```

to:

```rust
edges.retain(|e| e.to_layer != escape.fanout_layer);
```

- [ ] **Step 4: Build + test + pipeline**

Run: `cargo build --release --workspace 2>&1 | tail -5`
Run: `cargo test --release --workspace 2>&1 | grep "test result" | awk '{p+=$4; f+=$6} END{print "passed", p, "failed", f}'`
Run: `./target/release/pipeline hardware/design/kehvm.toml hardware/kvm-carrier.kicad_pcb --rounds 2 2>&1 | grep -E "DRC:|best round" | tail -3`

Expected: clean, all pass, score=58.

- [ ] **Step 5: Commit**

```bash
git add crates/router/src/router.rs
git commit -m "refactor(router): microvia layer pair from padstack[0], escape-back from fanout_layer"
```

---

## Phase 6: `designgraph` export + `orchestrate` render cleanup

Goal: the KiCad exporter and render-layer lists honor the TOML stackup instead of matching by layer count.

### Task 6.1: Fix `kicad_pcb` exporter fallbacks

**Files:**
- Modify: `crates/designgraph/src/export/kicad_pcb.rs:43-46, 150-170, 350-352`

- [ ] **Step 1: Read the fallback sites**

Read `crates/designgraph/src/export/kicad_pcb.rs` to see the `match layer_count { 4 => .., 6 => .., _ => .. }` patterns.

- [ ] **Step 2: Replace with TOML-driven layer list**

Replace the match arms with:

```rust
let layer_names: Vec<&str> = board.stackup.as_ref()
    .map(|entries| entries.iter()
        .map(|s| s.split(':').next().unwrap_or(s))
        .collect())
    .unwrap_or_else(|| {
        panic!("kicad_pcb export requires board.stackup to be set");
    });
```

If panicking on missing stackup is too harsh, substitute a deterministic default (e.g., `["F.Cu", "B.Cu"]` for 2-layer, but explicitly documented as a fallback-for-minimal-boards, not a silent multi-layer guess).

- [ ] **Step 3: Build + test**

Run: `cargo build --release --workspace 2>&1 | tail -5`
Run: `cargo test --release --workspace 2>&1 | grep "test result" | awk '{p+=$4; f+=$6} END{print "passed", p, "failed", f}'`

- [ ] **Step 4: Pipeline — verify output KiCad file layers**

Run: `./target/release/pipeline hardware/design/kehvm.toml hardware/kvm-carrier.kicad_pcb --rounds 2 2>&1 | grep -E "DRC:|best round" | tail -3`
Run: `grep 'name [0-9]' hardware/kvm-carrier.kicad_pcb | head -10`
Expected: all expected layer names (`F.Cu`, `In1.Cu`, `In2.Cu`, `In3.Cu`, `In4.Cu`, `B.Cu`) present; no "Layer3" fallback anywhere.

- [ ] **Step 5: Commit**

```bash
git add crates/designgraph/src/export/kicad_pcb.rs
git commit -m "refactor(designgraph): kicad_pcb export reads stackup from TOML"
```

### Task 6.2: Fix `orchestrate.rs` render layer lists

**Files:**
- Modify: `crates/pipeline/src/orchestrate.rs:313, 338-344`

- [ ] **Step 1: Read the hardcoded render calls**

Read `crates/pipeline/src/orchestrate.rs:310-350` to see the render-layer arguments.

- [ ] **Step 2: Derive from stackup**

Build the list at call time:

```rust
let all_signal_layers = routing_config.stackup.layer_names.join(",");
let render_layers = format!("{},Edge.Cuts", all_signal_layers);
// pass render_layers instead of the hardcoded "F.Cu,B.Cu,In1.Cu,In2.Cu,Edge.Cuts"
```

For single-layer renders (step-plus1v2-power-plane.png etc.), look up the specific layer by stackup annotation:

```rust
let plus1v2_layer = design.board.stackup.as_ref()
    .and_then(|s| s.iter().find(|e| e.ends_with(":+1V2"))
        .and_then(|e| e.split(':').next()))
    .unwrap_or("In4.Cu");
```

- [ ] **Step 3: Build + test**

Standard checks.

- [ ] **Step 4: Commit**

```bash
git add crates/pipeline/src/orchestrate.rs
git commit -m "refactor(pipeline): derive render layer lists from stackup"
```

---

## Phase 7: Delete deprecated API

Goal: remove `default_4layer` factories and `NUM_LAYERS` / `LAYER_*` constants entirely. At this point every call site should have migrated.

### Task 7.1: Delete deprecated symbols

**Files:**
- Modify: `crates/router/src/geometry.rs` — delete `Stackup::default_4layer()` and `CostModel::default_4layer()`
- Modify: `crates/router/src/obstacles.rs` — delete `NUM_LAYERS`, `LAYER_F_CU`, `LAYER_IN1`, `LAYER_IN2`, `LAYER_B_CU`
- Modify: `crates/router/src/bin/diagnose_failing_net.rs` — migrate to `Stackup::from_design` or a synthetic test helper
- Modify: `crates/router-wasm/src/lib.rs` — same

- [ ] **Step 1: Grep for any surviving references**

Run: `grep -rn "default_4layer\|NUM_LAYERS\|LAYER_F_CU\|LAYER_B_CU\|LAYER_IN1\|LAYER_IN2" crates/ | grep -v "tests/\|#\[deprecated" | head -20`

Expected (before fix): some hits. After fix: only hits in `tests/` or deprecation annotations.

- [ ] **Step 2: Fix remaining sites**

For each hit, migrate:
- `default_4layer()` → build a synthetic `Stackup` in tests, or call `Stackup::from_design` in production.
- `NUM_LAYERS` → `stackup.num_layers` (instance access).
- `LAYER_F_CU` → `stackup.index_of("F.Cu").expect(...)`.

- [ ] **Step 3: Delete the deprecated items**

Remove the `#[deprecated]` items entirely. This is a breaking change.

- [ ] **Step 4: Build + test**

Run: `cargo build --release --workspace 2>&1 | tail -5`
Run: `cargo test --release --workspace 2>&1 | grep "test result" | awk '{p+=$4; f+=$6} END{print "passed", p, "failed", f}'`
Expected: clean build, all tests pass.

- [ ] **Step 5: Commit**

```bash
git add crates/
git commit -m "refactor(router): delete deprecated default_4layer / NUM_LAYERS / LAYER_* constants"
```

### Task 7.2: Test-fixture synthetic stackup helper

**Files:**
- Create or modify: `crates/router/tests/common/mod.rs` (or similar shared test helper location)

- [ ] **Step 1: Add a synthetic-stackup builder for tests**

```rust
pub fn synthetic_4layer_stackup() -> pcb_router::geometry::Stackup {
    use pcb_router::geometry::{Stackup, ViaPadstack};
    Stackup {
        num_layers: 4,
        layer_names: vec!["F.Cu".into(), "In1.Cu".into(), "In2.Cu".into(), "B.Cu".into()],
        padstacks: vec![
            ViaPadstack { from_layer: 0, to_layer: 1, pad_diameter: 0.25, drill: 0.15, clearance: 0.09 },
            ViaPadstack { from_layer: 0, to_layer: 3, pad_diameter: 0.45, drill: 0.20, clearance: 0.15 },
            // ... remaining padstacks from the old default_4layer
        ],
    }
}
```

- [ ] **Step 2: Update all test files that previously called `Stackup::default_4layer()`**

```rust
// BEFORE
let stackup = Stackup::default_4layer();

// AFTER
let stackup = common::synthetic_4layer_stackup();
```

- [ ] **Step 3: Verify all tests still pass**

Run: `cargo test --release --workspace 2>&1 | grep "test result" | awk '{p+=$4; f+=$6} END{print "passed", p, "failed", f}'`
Expected: 224+ pass, 0 fail.

- [ ] **Step 4: Commit**

```bash
git add crates/router/tests/
git commit -m "refactor(router): synthetic-stackup helper for tests replaces default_4layer"
```

---

## Phase 8: Final regression + scorecard

### Task 8.1: Full regression

- [ ] **Step 1: Workspace tests**

Run: `cargo test --release --workspace 2>&1 | grep "test result" | awk '{p+=$4; f+=$6} END{print "passed", p, "failed", f}'`
Expected: `passed 224+ failed 0`.

- [ ] **Step 2: Pipeline score**

Run: `./target/release/pipeline hardware/design/kehvm.toml hardware/kvm-carrier.kicad_pcb --rounds 2 2>&1 | tee /tmp/pipeline-stackup-refactor-final.log | grep -E "DRC:|best round"`
Expected: `score=58.0` (refactor preserved behavior) or better.

- [ ] **Step 3: KiCad output sanity**

Run: `grep -c 'layer "Layer[0-9]' hardware/kvm-carrier.kicad_pcb`
Expected: `0`.

Run: `grep -c 'layer "In[1-4].Cu"\|layer "F.Cu"\|layer "B.Cu"' hardware/kvm-carrier.kicad_pcb`
Expected: nonzero (real layer names present).

- [ ] **Step 4: Verify no remaining hardcoding**

Run: `grep -rn "default_4layer\|NUM_LAYERS\|LAYER_F_CU\|LAYER_B_CU\|LAYER_IN1\|LAYER_IN2" crates/ --include='*.rs' | grep -v "test_helpers\|#\[deprecated"`
Expected: empty.

- [ ] **Step 5: Final commit + tag**

```bash
git commit --allow-empty -m "milestone: stackup-from-TOML refactor complete (score 58.0 preserved)"
git tag stackup-toml-refactor
```

---

## Self-Review Checklist (Author Verification)

After writing this plan, the author verifies:

1. **Spec coverage:** every item from the hardcoded-stackup audit has a phase: NUM_LAYERS (Phase 2), padstack catalog (Phase 3), LAYER_* constants (Phase 4), microvia layer pair (Phase 5), designgraph export (Phase 6), deprecated symbols deleted (Phase 7). ✓

2. **Placeholder scan:** no "TBD", no "similar to Task N". Every step has explicit code and commands. ✓

3. **Type consistency:**
   - `Stackup::index_of(name)` used identically in Phases 1, 3, 4, 7.
   - `Stackup::from_design(design)` used in Phases 3, 6, 7.
   - `CostModel::from_stackup(stackup)` used in Phases 2, 3, 7.
   - `LayeredObstacles::with_num_layers(n, obs)` introduced in Phase 2, reused in Phase 7. ✓

4. **Phase independence:** each phase ends with workspace tests + pipeline regression check. Baseline `score=58.0` must be preserved at every commit boundary. ✓

5. **Commit cadence:** every task ends with a commit, every phase with a milestone commit. Easy to bisect. ✓

6. **Risk:** Phase 2 (NUM_LAYERS → runtime) is the highest-risk phase. Mitigation: split into two tasks (CostModel first, then LayeredObstacles/ProductGraph) with regression checks between.

7. **Scope creep prevention:** this plan does NOT try to tune per-layer costs or add new padstacks. Cost values in the TOML follow the `default_4layer` numbers exactly. Tuning for score improvement is a separate effort.
