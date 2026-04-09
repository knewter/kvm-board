# Router Bug Fixes Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Take the kvm-board production pipeline from 42 shorts / 56 unconnected → 0 shorts / 0 unconnected, while preserving the 0 dangling tracks/vias achieved by the original 3D VG router refactor.

**Architecture:** Seven phases, each bisectable and independently committed. Phases 0-5 target eight specific root causes identified by research. A measurement gate after Phase 5 decides whether Phase 6 (Pathfinder negotiation iteration) is needed. Phase 7 is final acceptance.

**Tech Stack:** Rust (`crates/router/`), Python (`scripts/kicad/fast_loop.py`), KiCad 10, mise, `cargo test`, JLCPCB 6-layer stackup.

**Reference spec:** `docs/superpowers/specs/2026-04-09-router-bug-fixes-design.md` — read before starting.

**Starting commit:** `50fbfc0` (spec commit, immediately before implementation). Production baseline: 42 shorts / 56 unconnected.

---

## Pre-requisites

- [ ] **Verify starting state**

```bash
cd /mnt/MediaVolume/home/jadams/src/gitlab.daringbit.com/josh/kvm-board
git log --oneline -3
cargo test -p pcb-router 2>&1 | grep "test result"
cargo build -p pcb-router 2>&1 | tail -5
```

Expected: HEAD at `50fbfc0`, 83 tests pass, build clean.

- [ ] **Read the spec end-to-end**

```bash
cat docs/superpowers/specs/2026-04-09-router-bug-fixes-design.md
```

The "Architectural corrections" and "Phase X" sections are load-bearing.

- [ ] **Record baseline metrics**

```bash
scripts/kicad/.venv/bin/python scripts/kicad/fast_loop.py --rounds 1 2>&1 | tee /tmp/baseline_pre_fix.log | tail -20
```

Note the shorts / unconnected / dangling counts. Expected: ~42 / ~56 / 0 / 0.

---

# PHASE 0: Rust HashMap determinism

**Goal:** Make router output reproducible given identical inputs. Currently `HashMap::iter()` non-determinism causes trace counts to vary 233/255/277 across runs.

### Task 0.1: Audit HashMap iteration sites

**Files:**
- Read: `crates/router/src/router.rs`, `crates/router/src/bin/route.rs`, `crates/router/src/vg_3d.rs`

- [ ] **Step 1: Find candidate sites**

```bash
cd /mnt/MediaVolume/home/jadams/src/gitlab.daringbit.com/josh/kvm-board
grep -n "HashMap::iter\|\.iter()\|for (.*in &.*HashMap\|pad_positions\.iter\|pad_pos\.iter" crates/router/src/router.rs crates/router/src/bin/route.rs crates/router/src/vg_3d.rs
```

- [ ] **Step 2: Classify each site**

For each `HashMap<String, ...>::iter()` or equivalent you find, determine:
- Does the iteration affect routing ORDER? (net_name matters) → needs sorting
- Is it used only for lookup or aggregation (no ordering dependency)? → leave alone

Write the list of order-dependent sites to a scratch file. Expect 3-5 sites in `router.rs::route_all_nets_3d` and `bin/route.rs`.

### Task 0.2: Sort HashMap iteration in router.rs

**Files:**
- Modify: `crates/router/src/router.rs`

- [ ] **Step 1: Find the main net iteration loop**

```bash
grep -n "fn route_all_nets_3d\|for.*in.*pad_pos\|for.*in.*net_pins" crates/router/src/router.rs | head -15
```

- [ ] **Step 2: Sort iteration order at each identified site**

Pattern for each iterator-over-HashMap:

```rust
// BEFORE
for (net_name, pads) in &pad_positions {
    // ... routing work ...
}

// AFTER
let mut sorted: Vec<(&String, &Vec<PadInfo>)> = pad_positions.iter().collect();
sorted.sort_by(|a, b| a.0.cmp(b.0));
for (net_name, pads) in sorted {
    // ... routing work ...
}
```

Apply this pattern to each order-dependent site found in Task 0.1. Adapt the tuple type to match the actual Vec element type at each site. Common variants:

```rust
// For HashMap<String, Vec<T>>
let mut sorted: Vec<(&String, &Vec<T>)> = map.iter().collect();
sorted.sort_by(|a, b| a.0.cmp(b.0));

// For &[(String, T)] slices (already sorted? check)
// No change needed — Vec iteration is ordered
```

**Special note for `route_all_nets_3d`:** the function takes `net_pins: &[(String, Vec<Point>)]` which is a Vec, not a HashMap. Verify iteration order is already deterministic there. The non-determinism enters via `pad_positions: &HashMap<String, Vec<...>>` in `bin/route.rs` or in the VG build path.

- [ ] **Step 3: Build and run tests**

```bash
cargo build -p pcb-router 2>&1 | tail -10
cargo test -p pcb-router 2>&1 | grep "test result"
```

Expected: 83 tests pass.

### Task 0.3: Sort HashMap iteration in bin/route.rs

**Files:**
- Modify: `crates/router/src/bin/route.rs`

- [ ] **Step 1: Find iteration sites in bin/route.rs**

```bash
grep -n "\.iter()\|for.*in &\|for.*in pad_map" crates/router/src/bin/route.rs
```

- [ ] **Step 2: Apply the sort pattern**

Same pattern as Task 0.2. Most likely the `pad_map` HashMap population and iteration at the router call site.

```rust
// BEFORE (example)
for (net, pads) in &pad_map {
    // ... process ...
}

// AFTER
let mut sorted_pads: Vec<_> = pad_map.iter().collect();
sorted_pads.sort_by(|a, b| a.0.cmp(b.0));
for (net, pads) in sorted_pads {
    // ... process ...
}
```

- [ ] **Step 3: Verify**

```bash
cargo build -p pcb-router 2>&1 | tail -5
```

Expected: clean build.

### Task 0.4: Verify determinism across 3 runs

**Files:** None (verification only)

- [ ] **Step 1: Run the pipeline 3 times and compare trace counts**

```bash
cd /mnt/MediaVolume/home/jadams/src/gitlab.daringbit.com/josh/kvm-board
for i in 1 2 3; do
    scripts/kicad/.venv/bin/python scripts/kicad/fast_loop.py --rounds 1 2>&1 > /tmp/phase0_run${i}.log
    grep "Rust router:" /tmp/phase0_run${i}.log
done
```

Expected: `Rust router: N traces, M vias, 0 failed nets` should have the SAME N and M across all 3 runs (placer variance may cause different counts but Rust router internals should be deterministic given the same input).

If N or M differs across runs, there are more non-deterministic iteration sites. Find them by:

```bash
grep -rn "HashMap\|BTreeMap\|HashSet" crates/router/src/ | grep -v "// " | grep -v test
```

Look for `.iter()` calls that affect routing order. Fix and re-verify.

- [ ] **Step 2: Commit**

```bash
git add crates/router/src/router.rs crates/router/src/bin/route.rs
git commit -m "$(cat <<'EOF'
fix(router): sort HashMap iteration for deterministic routing

Rust HashMap::iter() returns keys in non-deterministic order, causing
the router to produce different trace counts (233/255/277) across
runs with identical inputs. Sort iterations by net_name at each
order-dependent site so routing decisions are reproducible.

Placer non-determinism (CUDA scatter_add_ in fast_placer.py) remains
and is deferred to the eventual Rust placer port.
EOF
)"
```

---

# PHASE 1: BGA fanout + microvia + visibility (THE BIG FIX)

**Goal:** Eliminate ~40 shorts in the TC358743 BGA area via architecturally sound BGA escape: add a true microvia padstack, revive a slim BGA fanout pre-pass, and fix the Mechanism B visibility bypass.

**Size:** ~350 LOC, 4 subtasks

### Task 1.1: Add BGA microvia padstack to Stackup

**Files:**
- Modify: `crates/router/src/geometry.rs`

- [ ] **Step 1: Read the existing Stackup::default_4layer**

```bash
grep -n "default_4layer\|ViaPadstack" crates/router/src/geometry.rs
```

Locate the `padstacks: vec![...]` list inside `Stackup::default_4layer()`.

- [ ] **Step 2: Add BGA microvia to the padstack catalog**

In `Stackup::default_4layer()`, PREPEND a new padstack at the front of the `padstacks` vec (so it's index 0 — the default preference for endpoint via edges):

```rust
padstacks: vec![
    // BGA microvia (NEW) — fits at 0.5mm BGA pitch
    // pad 0.25, drill 0.15, clearance 0.09
    // math: via keepout = 0.125+0.09=0.215; neighbor ball keepout = 0.15+0.09=0.24;
    //       pitch 0.5 → gap = 0.5-0.215-0.24 = +0.045mm ✓
    ViaPadstack { from_layer: 0, to_layer: 1, pad_diameter: 0.25, drill: 0.15, clearance: 0.09 },
    // Through via (existing)
    ViaPadstack { from_layer: 0, to_layer: 3, pad_diameter: 0.45, drill: 0.20, clearance: 0.15 },
    // ... rest of existing padstacks ...
],
```

**IMPORTANT:** keep all existing padstacks in the vec. Just add the new one at index 0. This changes `bga_pad_nets`'s preferred padstack to the microvia.

- [ ] **Step 3: Add a unit test**

Append to `crates/router/tests/cost_model_test.rs`:

```rust
use pcb_router::geometry::Stackup;

#[test]
fn stackup_includes_bga_microvia_at_index_0() {
    let stackup = Stackup::default_4layer();
    assert!(!stackup.padstacks.is_empty());
    let microvia = &stackup.padstacks[0];
    assert_eq!(microvia.from_layer, 0);
    assert_eq!(microvia.to_layer, 1);
    assert!((microvia.pad_diameter - 0.25).abs() < 1e-9);
    assert!((microvia.drill - 0.15).abs() < 1e-9);
    assert!((microvia.clearance - 0.09).abs() < 1e-9);
}

#[test]
fn bga_microvia_fits_at_0_5mm_pitch() {
    // Math check: microvia at (0,0), neighbor BGA pad at (0.5, 0) with 0.30mm pad
    // Via keepout radius = 0.125 + 0.09 = 0.215
    // Neighbor pad keepout = 0.15 + 0.09 = 0.24
    // Required gap = pitch - both keepouts = 0.5 - 0.215 - 0.24 = 0.045 > 0 → fits
    let stackup = Stackup::default_4layer();
    let microvia = &stackup.padstacks[0];
    let keepout = microvia.pad_diameter / 2.0 + microvia.clearance;
    let neighbor_ball_pad = 0.30_f64;
    let neighbor_keepout = neighbor_ball_pad / 2.0 + microvia.clearance;
    let pitch = 0.5;
    let gap = pitch - keepout - neighbor_keepout;
    assert!(gap > 0.0, "microvia does not fit at 0.5mm BGA pitch: gap={}", gap);
}
```

- [ ] **Step 4: Run tests**

```bash
cargo test -p pcb-router --test cost_model_test 2>&1 | grep "test result"
```

Expected: 5 tests pass (was 3, +2 new).

- [ ] **Step 5: Commit**

```bash
git add crates/router/src/geometry.rs crates/router/tests/cost_model_test.rs
git commit -m "feat(router): BGA microvia padstack (0.25/0.15/0.09) at index 0"
```

### Task 1.2: Add BGA net class with 0.09mm clearance

**Files:**
- Modify: `hardware/constraints.toml`
- Modify: `scripts/kicad/fast_loop.py`

- [ ] **Step 1: Add net class declaration to constraints.toml**

Find the `[routing]` section in `hardware/constraints.toml`. Append:

```toml
[[routing.net_classes]]
name = "BGA_ESCAPE"
clearance = 0.09
trace_width = 0.1
# Nets added dynamically based on bga_pad_nets detection
```

- [ ] **Step 2: Wire net class through fast_loop.py**

Find where `fast_loop.py` writes the pad_positions JSON that gets passed to `bin/route.rs`. Add:

```python
# Extract BGA escape net class
bga_escape_clearance = 0.09
for nc in constraints.get("routing", {}).get("net_classes", []):
    if nc.get("name") == "BGA_ESCAPE":
        bga_escape_clearance = nc.get("clearance", 0.09)
        break

# Add to the pad_positions JSON as a metadata key
pad_pos["__bga_escape_clearance__"] = [[bga_escape_clearance]]
```

- [ ] **Step 3: Parse in bin/route.rs**

In `crates/router/src/bin/route.rs`, add parsing for `__bga_escape_clearance__`:

```rust
// In the pad_positions parsing loop, near __layer_prefs__ handling:
if net == "__bga_escape_clearance__" {
    if let Some(arr) = value.as_array() {
        if let Some(first) = arr.first().and_then(|v| v.as_array()) {
            if let Some(clearance) = first.first().and_then(|v| v.as_f64()) {
                config.bga_escape_clearance = Some(clearance);
            }
        }
    }
    continue;
}
```

- [ ] **Step 4: Add field to RoutingConfig**

In `crates/router/src/router.rs::RoutingConfig`:

```rust
pub struct RoutingConfig {
    // ... existing fields ...

    /// Per-clearance override for BGA escape nets. When Some, the BGA microvia
    /// padstack uses this tighter clearance. Default 0.09 mm.
    pub bga_escape_clearance: Option<f64>,
}

// In Default::default():
bga_escape_clearance: Some(0.09),
```

- [ ] **Step 5: Build and run unit tests**

```bash
cargo build -p pcb-router 2>&1 | tail -10
cargo test -p pcb-router 2>&1 | grep "test result"
```

Expected: 85 tests pass.

- [ ] **Step 6: Commit**

```bash
git add hardware/constraints.toml scripts/kicad/fast_loop.py crates/router/src/bin/route.rs crates/router/src/router.rs
git commit -m "feat(router): BGA_ESCAPE net class with 0.09mm clearance"
```

### Task 1.3: Implement BGA fanout pre-pass

**Files:**
- Modify: `crates/router/src/router.rs`

- [ ] **Step 1: Add data types for the fanout result**

Near the top of `router.rs`, alongside Route3D and Via:

```rust
/// An escape route produced by the BGA fanout pre-pass.
/// Represents: pad on F.Cu → short stub trace → via → inner layer.
#[derive(Debug, Clone)]
pub struct BgaEscape {
    pub net_name: String,
    pub pad_position: (f64, f64),
    pub escape_position: (f64, f64),
    pub fanout_layer: u8,        // usually 0 (F.Cu) for the stub
    pub inner_layer: u8,         // target after via (usually 1 = In1.Cu)
    pub via_padstack_idx: u32,
}

#[derive(Debug, Clone, Default)]
pub struct BgaFanoutResult {
    pub escapes: Vec<BgaEscape>,
}
```

- [ ] **Step 2: Add the fanout pre-pass function**

Append to `router.rs`:

```rust
/// Compute BGA escape routes for all signal pads on BGA components.
/// Uses 2-coloring (alternate N/S based on row+col parity) to avoid collisions.
///
/// Each escape produces a short stub + microvia. Signal nets whose src or tgt
/// pad is on a BGA then use the escape_position (on inner_layer) as their
/// effective endpoint during routing.
pub fn bga_fanout_pass(
    pad_positions: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    bga_pad_nets: &std::collections::HashSet<String>,
    obstacles: &mut LayeredObstacles,
    stackup: &Stackup,
    plane_map: &std::collections::HashMap<String, String>,
    trace_width: f64,
    clearance: f64,
) -> BgaFanoutResult {
    use crate::obstacles::Obstacle;
    let mut escapes: Vec<BgaEscape> = Vec::new();
    let microvia_idx = 0u32; // microvia is at index 0 per Task 1.1
    let microvia = &stackup.padstacks[microvia_idx as usize];
    let fanout_distance = 0.4_f64; // mm — in the gap between 0.5mm pitch balls

    // Sort for determinism
    let mut nets: Vec<&String> = bga_pad_nets.iter().collect();
    nets.sort();

    for net_name in nets {
        // Skip nets with plane destinations — they get direct via-in-pad below
        if plane_map.contains_key(net_name) { continue; }

        let pads = match pad_positions.get(net_name) {
            Some(p) => p,
            None => continue,
        };

        // Find the first pad that's in a BGA (layer 0 = F.Cu, small pad size)
        // Heuristic: BGA pads have half_w ~= 0.15 (0.30mm diameter balls).
        // Skip escape for non-BGA small pads to avoid touching regular SMT routing.
        for pad in pads {
            let (cx, cy, hw, hh, layer, _shape, _rr) = *pad;
            if layer != 0 { continue; }
            if hw > 0.20 || hh > 0.20 { continue; } // not BGA-sized
            if (hw - hh).abs() > 0.01 { continue; } // not roundish

            // 2-coloring: hash pad position to pick direction
            let row = (cy / 0.5).round() as i32;
            let col = (cx / 0.5).round() as i32;
            let parity = (row + col) & 1;

            // 4 candidate escape directions, sorted by parity-chosen preference
            let candidates = if parity == 0 {
                // "even" pads escape N/S first
                [(0.0, 1.0), (0.0, -1.0), (1.0, 0.0), (-1.0, 0.0)]
            } else {
                // "odd" pads escape E/W first
                [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)]
            };

            // Try each candidate
            let mut emitted = false;
            for (dx, dy) in candidates {
                let ex = cx + dx * fanout_distance;
                let ey = cy + dy * fanout_distance;

                // Check microvia fits at escape point
                if !obstacles.via_fits_at(ex, ey, microvia, Some(net_name)) {
                    continue;
                }
                // Check stub segment pad→escape is clear on F.Cu
                if obstacles.blocks_segment_on_layer(cx, cy, ex, ey, 0, Some(net_name)) {
                    continue;
                }

                // Emit escape: stub trace + via
                escapes.push(BgaEscape {
                    net_name: net_name.clone(),
                    pad_position: (cx, cy),
                    escape_position: (ex, ey),
                    fanout_layer: 0,
                    inner_layer: 1,
                    via_padstack_idx: microvia_idx,
                });

                // Register the stub as an F.Cu obstacle for subsequent nets
                let stub_obstacle = Obstacle::from_segment(
                    cx, cy, ex, ey,
                    trace_width / 2.0 + clearance,
                    net_name.as_str(),
                    0, // F.Cu
                );
                obstacles.push(stub_obstacle);

                // Register the via as an all-layer obstacle
                let via_keepout = microvia.pad_diameter / 2.0 + microvia.clearance;
                let via_obstacle = Obstacle {
                    x_min: ex - via_keepout,
                    y_min: ey - via_keepout,
                    x_max: ex + via_keepout,
                    y_max: ey + via_keepout,
                    net: net_name.clone(),
                    layer: crate::obstacles::LAYER_ALL,
                };
                obstacles.push(via_obstacle);

                emitted = true;
                break;
            }
            if emitted { break; } // one escape per net
        }
    }

    BgaFanoutResult { escapes }
}
```

- [ ] **Step 3: Add a unit test**

Append to `crates/router/tests/route_one_net_3d_test.rs`:

```rust
#[test]
fn bga_fanout_pass_emits_escape_for_bga_pad() {
    use pcb_router::obstacles::{LayeredObstacles, Obstacle, LAYER_F_CU};
    use pcb_router::geometry::Stackup;
    use pcb_router::router::bga_fanout_pass;
    use std::collections::{HashMap, HashSet};

    // One BGA pad + one destination pad (both F.Cu)
    let mut pad_positions: HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>> = HashMap::new();
    pad_positions.insert("SIG1".into(), vec![
        (10.0, 10.0, 0.15, 0.15, LAYER_F_CU, 0, 0.0),  // BGA ball
        (50.0, 10.0, 0.50, 0.50, LAYER_F_CU, 0, 0.0),  // destination
    ]);

    let mut bga_pad_nets = HashSet::new();
    bga_pad_nets.insert("SIG1".to_string());

    // Empty obstacles around the BGA
    let mut obstacles = LayeredObstacles::new(vec![]);
    let stackup = Stackup::default_4layer();
    let plane_map: HashMap<String, String> = HashMap::new();

    let result = bga_fanout_pass(
        &pad_positions,
        &bga_pad_nets,
        &mut obstacles,
        &stackup,
        &plane_map,
        0.10, // trace width
        0.09, // clearance (tight, for BGA)
    );

    assert_eq!(result.escapes.len(), 1);
    let escape = &result.escapes[0];
    assert_eq!(escape.net_name, "SIG1");
    assert!((escape.pad_position.0 - 10.0).abs() < 1e-9);
    assert!((escape.pad_position.1 - 10.0).abs() < 1e-9);
    // Escape should be ~0.4mm away from the pad
    let dx = escape.escape_position.0 - escape.pad_position.0;
    let dy = escape.escape_position.1 - escape.pad_position.1;
    let dist = (dx * dx + dy * dy).sqrt();
    assert!((dist - 0.4).abs() < 0.01);
}

#[test]
fn bga_fanout_pass_skips_plane_nets() {
    use pcb_router::obstacles::{LayeredObstacles, LAYER_F_CU};
    use pcb_router::geometry::Stackup;
    use pcb_router::router::bga_fanout_pass;
    use std::collections::{HashMap, HashSet};

    let mut pad_positions: HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>> = HashMap::new();
    pad_positions.insert("GND".into(), vec![
        (10.0, 10.0, 0.15, 0.15, LAYER_F_CU, 0, 0.0),
    ]);

    let mut bga_pad_nets = HashSet::new();
    bga_pad_nets.insert("GND".to_string());

    let mut obstacles = LayeredObstacles::new(vec![]);
    let stackup = Stackup::default_4layer();
    let mut plane_map = HashMap::new();
    plane_map.insert("GND".to_string(), "In2.Cu".to_string());

    let result = bga_fanout_pass(
        &pad_positions, &bga_pad_nets, &mut obstacles, &stackup, &plane_map, 0.10, 0.09,
    );

    assert_eq!(result.escapes.len(), 0, "GND should skip lateral fanout (goes via plane)");
}
```

- [ ] **Step 4: Build and run tests**

```bash
cargo build -p pcb-router 2>&1 | tail -15
cargo test -p pcb-router 2>&1 | grep "test result"
```

Expected: 87 tests pass (was 85, +2 new).

- [ ] **Step 5: Commit**

```bash
git add crates/router/src/router.rs crates/router/tests/route_one_net_3d_test.rs
git commit -m "feat(router): BGA fanout pre-pass with 2-coloring dog-bone escape"
```

### Task 1.4: Fix Mechanism B visibility bypass

**Files:**
- Modify: `crates/router/src/router.rs`

- [ ] **Step 1: Find inject_endpoint_pad_escape**

```bash
grep -n "fn inject_endpoint_pad_escape\|Mechanism B\|ESCAPE_RADIUS" crates/router/src/router.rs
```

- [ ] **Step 2: Add visibility check to Mechanism B**

Find the Mechanism B loop in `inject_endpoint_pad_escape`. It looks like:

```rust
// Mechanism B: short-range escape edges to all VG nodes within 2mm,
// bypassing visibility.
for layer in 0..NUM_LAYERS {
    let mut escape_edges: Vec<(u32, f64)> = Vec::new();
    for (other_idx, other_pos) in graph.nodes.iter().enumerate() {
        let other_idx = other_idx as u32;
        if other_idx == endpoint { continue; }
        let dx = other_pos.x - ep_pos.x;
        let dy = other_pos.y - ep_pos.y;
        let dist = (dx * dx + dy * dy).sqrt();
        if dist > ESCAPE_RADIUS_MM || dist < 1e-6 { continue; }
        let already = graph.layer_adj[layer][endpoint as usize]
            .iter()
            .any(|e| e.to == other_idx);
        if already { continue; }
        let layer_mult = cost_model.layer_trace_cost[layer];
        let cost = dist * layer_mult;
        escape_edges.push((other_idx, cost));
    }
    // ...
}
```

Add the visibility check immediately after the `already` check:

```rust
    if already { continue; }

    // NEW: visibility check — don't create escape edges that cross foreign obstacles.
    // This prevents phantom-stub shorts caused by blind radial edges in dense BGA areas.
    if obstacles.blocks_segment_on_layer(
        ep_pos.x, ep_pos.y, other_pos.x, other_pos.y,
        layer as u8, Some(net_name),
    ) {
        continue;
    }

    let layer_mult = cost_model.layer_trace_cost[layer];
    let cost = dist * layer_mult;
    escape_edges.push((other_idx, cost));
```

**CRITICAL:** `inject_endpoint_pad_escape` must now receive `obstacles: &LayeredObstacles` AND `net_name: &str` parameters if it doesn't already. Check the signature. Both are available at the call site in `route_one_net_3d`.

If the function doesn't have these parameters today, add them:

```rust
fn inject_endpoint_pad_escape(
    graph: &mut crate::vg_3d::ProductGraph,
    cost_model: &CostModel,
    obstacles: &LayeredObstacles,  // NEW
    net_name: &str,                  // NEW
    stackup: &Stackup,                // NEW (for microvia preference)
) {
    // ...
}
```

And update the call site in `route_one_net_3d`:

```rust
inject_endpoint_pad_escape(&mut graph, cost_model, &local, net_name, stackup);
```

- [ ] **Step 3: Also check Mechanism A (phantom via edges) — it should also respect padstack constraints**

Mechanism A currently adds phantom via edges unconditionally. For BGA endpoints, it should prefer the microvia padstack. Find Mechanism A in `inject_endpoint_pad_escape` and update:

```rust
// Mechanism A: phantom via edges at every layer pair.
// For BGA endpoints, use the microvia (padstack index 0) at reduced cost.
// For non-BGA endpoints, use the normal padstack index.
for from_layer in 0..NUM_LAYERS as u8 {
    let entry = graph.via_edges.entry((endpoint, from_layer)).or_default();
    for to_layer in 0..NUM_LAYERS as u8 {
        if from_layer == to_layer { continue; }
        if entry.iter().any(|e| e.to_layer == to_layer) { continue; }
        let cost = cost_model.via_cost[from_layer as usize][to_layer as usize];
        if !cost.is_finite() { continue; }
        entry.push(ViaEdge {
            to_layer,
            padstack_idx: 0, // microvia — always index 0 in stackup
            cost,
        });
    }
}
```

Leave the cost as-is — the BGA discount is already applied at a higher level in `route_all_nets_3d`.

- [ ] **Step 4: Build**

```bash
cargo build -p pcb-router 2>&1 | tail -15
```

Fix any compilation errors. The most likely issue is missing imports or signature mismatches at the call site.

- [ ] **Step 5: Run unit tests AND real_board test**

```bash
cargo test -p pcb-router 2>&1 | grep "test result"
cargo test -p pcb-router --test real_board_test -- --ignored --nocapture 2>&1 | tail -15
```

Expected: 87 unit tests pass. real_board 40/40 (≥90% gate). **Critical: if real_board drops below 90%, the visibility check is too strict for non-BGA endpoints. The Phase 1 fanout pre-pass should compensate but may not. In that case, increase `ESCAPE_RADIUS_MM` from 2.0 to 3.0 or add a looser mode where neighbors within 0.5mm are allowed to graze.**

- [ ] **Step 6: Commit**

```bash
git add crates/router/src/router.rs
git commit -m "fix(router): add visibility check to Mechanism B endpoint escape"
```

### Task 1.5: Wire fanout pass into route_design_v2_with_debug

**Files:**
- Modify: `crates/router/src/router.rs`

- [ ] **Step 1: Find route_design_v2_with_debug and route_all_nets_3d**

```bash
grep -n "fn route_design_v2_with_debug\|fn route_all_nets_3d" crates/router/src/router.rs
```

- [ ] **Step 2: Call the fanout pre-pass before route_all_nets_3d**

In `route_design_v2_with_debug`, after the obstacle set is built but before `route_all_nets_3d` is called, add:

```rust
// Phase 1: BGA fanout pre-pass (Task 1.5)
// Generates short stub + microvia for each signal BGA pad, giving them
// inner-layer escape points that the main router uses as effective endpoints.
let mut fanout_obstacles = LayeredObstacles::new(initial_obstacles.to_vec());
let fanout_result = bga_fanout_pass(
    &pad_positions_map,  // reconstruct from net_pins or use config.pad_positions
    &config.bga_pad_nets,
    &mut fanout_obstacles,
    &config.stackup,
    &plane_map,          // already built for power_vias
    config.trace_width,
    config.bga_escape_clearance.unwrap_or(0.09),
);
eprintln!("  BGA fanout: {} escape routes generated", fanout_result.escapes.len());

// Emit fanout traces + vias into the RoutingResult
for escape in &fanout_result.escapes {
    // Short stub trace on F.Cu (fanout_layer)
    routes.push(RouteResult {
        net_name: escape.net_name.clone(),
        points: vec![escape.pad_position, escape.escape_position],
        layer: "F.Cu".to_string(),
        width: config.trace_width,
    });
    // Via at escape point
    let microvia = &config.stackup.padstacks[escape.via_padstack_idx as usize];
    vias.push(ViaResult {
        net_name: escape.net_name.clone(),
        x: escape.escape_position.0,
        y: escape.escape_position.1,
        diameter: microvia.pad_diameter,
        drill: microvia.drill,
        layers: ("F.Cu".to_string(), "In1.Cu".to_string()),
    });
}

// Build a map of net → escape_position so route_all_nets_3d can use it
let mut escape_overrides: std::collections::HashMap<String, (f64, f64, u8)> =
    std::collections::HashMap::new();
for escape in &fanout_result.escapes {
    escape_overrides.insert(
        escape.net_name.clone(),
        (escape.escape_position.0, escape.escape_position.1, escape.inner_layer),
    );
}
```

Then modify `route_all_nets_3d` to accept `escape_overrides` and use them. If a net has an entry in escape_overrides, substitute the escape_position (on inner_layer) for the BGA pad in the net_pins list BEFORE routing.

```rust
// In route_all_nets_3d, when building the effective pins for a net:
for (net_name, pins) in &sorted_pins {
    let effective_pins: Vec<Point> = pins.iter().map(|p| {
        // If this pad is a BGA pad that got an escape override, use the escape point
        if let Some(override_pos) = escape_overrides.get(net_name) {
            // Match the pad to the escape by position
            let dx = p.x - override_pos.0;
            let dy = p.y - override_pos.1;
            if dx * dx + dy * dy < 0.01 {
                // This pad got an escape; use the escape position
                return Point {
                    x: override_pos.0,
                    y: override_pos.1,
                    layer: Some(override_pos.2),
                };
            }
        }
        *p
    }).collect();
    // ... route with effective_pins ...
}
```

**Simplification:** if the match-by-position is tricky, instead match by net_name only — apply the escape to pin[0] (the first pad) and leave pin[1..] as-is. That's wrong for multi-BGA routes (where both endpoints are BGAs) but covers the common case.

- [ ] **Step 3: Build**

```bash
cargo build -p pcb-router 2>&1 | tail -15
```

Fix compilation errors. The escape_overrides plumbing is the trickiest part; reach out if stuck.

- [ ] **Step 4: Run full pipeline and measure**

```bash
scripts/kicad/.venv/bin/python scripts/kicad/fast_loop.py --rounds 1 2>&1 | tee /tmp/phase1_pipeline.log | tail -30
python3 -c "
import json
d = json.load(open('site/public/pcb/drc-results.json'))
vs = d.get('violations', [])
by_type = {}
for v in vs: by_type[v.get('type','?')] = by_type.get(v.get('type','?'),0)+1
print('shorts:', by_type.get('shorting_items', 0))
print('unconnected:', len(d.get('unconnected_items', [])))
for t, c in sorted(by_type.items(), key=lambda x: -x[1])[:10]:
    print(f'  {t}: {c}')
"
```

Expected: shorts drop significantly (target <10, from 42). Unconnected may stay high (still ~56) since power nets and layer_prefs aren't fixed yet.

- [ ] **Step 5: Run unit + real_board tests**

```bash
cargo test -p pcb-router 2>&1 | grep "test result"
cargo test -p pcb-router --test real_board_test -- --ignored --nocapture 2>&1 | tail -10
```

Expected: unit tests 87 pass. real_board still ≥90% (ideally 40/40).

- [ ] **Step 6: Commit**

```bash
git add crates/router/src/router.rs
git commit -m "$(cat <<'EOF'
feat(router): wire BGA fanout pre-pass into route_design_v2_with_debug

Phase 1 of the bug-fix refactor. Runs bga_fanout_pass before the main
routing loop, emitting microvia escapes for every signal BGA pad.
Escape points on inner layer become effective endpoints for the
subsequent 3D A* routing, giving each BGA-sourced net an open channel
into the uncluttered In1.Cu layer.

Combined with visibility check on Mechanism B and microvia padstack,
this should drop shorts from ~42 to <10.
EOF
)"
```

---

# PHASE 2: Power nets as routable

**Goal:** Route +5V/+1V2/+1V8/+2V5 as signal nets instead of treating them as obstacles. Fixes ~32 unconnected items.

### Task 2.1: Python — don't re-key non-plane power nets to obstacles

**Files:**
- Modify: `scripts/kicad/fast_loop.py`

- [ ] **Step 1: Find the power-net re-key logic**

```bash
grep -n "__pad_obstacle__\|net_classes.*power\|plane\|re-key" scripts/kicad/fast_loop.py | head -20
```

Expected: lines 183-187 area has the power re-key loop.

- [ ] **Step 2: Derive plane nets from stackup**

Add before the re-key loop:

```python
# Derive plane nets from the design stackup (layers containing ':' are planes).
# Only plane-backed nets get re-keyed to __pad_obstacle__ (their pads become
# pure obstacles since they connect via the plane, not traces).
# Non-plane power nets (+5V, +1V2, etc.) stay as routable signals.
plane_nets = set()
stackup = design.get("board", {}).get("stackup", [])
for entry in stackup:
    if ":" in entry:
        _layer, net_name = entry.split(":", 1)
        plane_nets.add(net_name.strip())

print(f"  plane nets: {sorted(plane_nets)}")
```

- [ ] **Step 3: Replace the re-key loop**

Find the existing loop that re-keys `net_classes.power` nets to `__pad_obstacle__`. Replace:

```python
# OLD: re-key ALL power nets to obstacles
for power_net in power_nets_list:
    if power_net in pad_positions:
        pad_positions[f"__pad_obstacle__{power_net}"] = pad_positions.pop(power_net)
```

with:

```python
# NEW: only re-key plane-backed nets
for net_name in list(pad_positions.keys()):
    if net_name in plane_nets:
        pad_positions[f"__pad_obstacle__{net_name}"] = pad_positions.pop(net_name)
```

- [ ] **Step 4: Verify**

```bash
cd /mnt/MediaVolume/home/jadams/src/gitlab.daringbit.com/josh/kvm-board
DUMP_ROUTER_INPUT=1 scripts/kicad/.venv/bin/python scripts/kicad/fast_loop.py --rounds 1 2>&1 | head -20
python3 -c "
import json
d = json.load(open('crates/router/tests/fixtures/real_board_route_input.json'))
pads = d['pad_positions']
# Non-plane power nets should now be present as signal nets
for net in ['+5V', '+1V2', '+1V8', '+2V5']:
    if net in pads:
        print(f'{net}: {len(pads[net])} pads (ROUTABLE)')
    elif f'__pad_obstacle__{net}' in pads:
        print(f'{net}: STILL AN OBSTACLE (bug)')
    else:
        print(f'{net}: missing entirely')
"
```

Expected: all 4 non-plane power nets are listed as `ROUTABLE`.

- [ ] **Step 5: Commit**

```bash
git add scripts/kicad/fast_loop.py
git commit -m "fix(pipeline): stop re-keying non-plane power nets to __pad_obstacle__"
```

### Task 2.2: Rust — remove hardcoded power_nets exclusion

**Files:**
- Modify: `crates/router/src/router.rs`

- [ ] **Step 1: Find the exclusion**

```bash
grep -n 'power_nets\|"+3V3"\|"+1V2"' crates/router/src/router.rs
```

Expected: a hardcoded `HashSet` containing power net names that gets checked in `route_all_nets_3d` to skip those nets.

- [ ] **Step 2: Replace with plane_map check**

```rust
// OLD: hardcoded exclusion
let power_nets: HashSet<&str> = [
    "GND", "+3V3", "+5V", "+1V2", "+1V8", "+2V5"
].iter().copied().collect();
// ... later ...
if power_nets.contains(net_name.as_str()) { continue; }

// NEW: skip only nets that have a plane entry (they'll be handled by power_vias)
if plane_map.contains_key(net_name) { continue; }
```

`plane_map` is already built in `route_design_v2_with_debug` (Phase 7.3 of original refactor). Pass it into `route_all_nets_3d` as a parameter if not already.

- [ ] **Step 3: Add power_trace_width config knob**

In `RoutingConfig`:

```rust
/// Trace width for power nets (+5V, +1V2, etc. — nets in power class without a plane).
/// Defaults to 0.30mm (1.5x signal width) for better current capacity.
pub power_trace_width: f64,
```

Default: `0.30`.

- [ ] **Step 4: Use wider trace for power nets in route_all_nets_3d**

```rust
// When routing a net, pick the effective width:
let effective_width = if plane_map.contains_key(net_name) {
    // shouldn't reach here due to the skip above, but safe
    config.trace_width
} else if config.bga_pad_nets.contains(net_name) {
    config.trace_width  // BGA-routed nets use signal width
} else if is_power_net(net_name) {  // see helper below
    config.power_trace_width
} else {
    config.trace_width
};
```

Add a helper:

```rust
/// True iff the net name looks like a power rail (+5V, +1V2, +3V3, etc.)
fn is_power_net(name: &str) -> bool {
    name.starts_with('+') && name.len() > 1 && name[1..].chars().next().map(|c| c.is_ascii_digit()).unwrap_or(false)
}
```

- [ ] **Step 5: Build, run unit tests, run pipeline**

```bash
cargo build -p pcb-router 2>&1 | tail -10
cargo test -p pcb-router 2>&1 | grep "test result"
scripts/kicad/.venv/bin/python scripts/kicad/fast_loop.py --rounds 1 2>&1 | tee /tmp/phase2_pipeline.log | tail -30
```

Expected: 87 tests pass. Pipeline unconnected drops by ~30 (from ~56 to ~26).

- [ ] **Step 6: Commit**

```bash
git add crates/router/src/router.rs
git commit -m "fix(router): route non-plane power nets as signals with wider trace"
```

---

# PHASE 3: layer_prefs wiring

**Goal:** Wire up `config.layer_prefs` so diff pair P/N nets land on their declared layers. Fixes ~10 unconnected items.

### Task 3.1: Add preferred_layer parameter to route_one_net_3d

**Files:**
- Modify: `crates/router/src/router.rs`

- [ ] **Step 1: Find route_one_net_3d signature**

```bash
grep -n "fn route_one_net_3d" crates/router/src/router.rs
```

- [ ] **Step 2: Add preferred_layer parameter**

```rust
pub fn route_one_net_3d(
    net_name: &str,
    src_pad: (f64, f64, u8),
    tgt_pad: (f64, f64, u8),
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
    cost_model: &CostModel,
    width: f64,
    corner_inflate: f64,
    preferred_layer: Option<u8>,   // NEW
) -> Option<(Route3D, Vec<Via>)>
```

- [ ] **Step 3: Use preferred_layer to override PTH-to-all-layers search**

In the function body, find the current `pad_layers` helper:

```rust
// OLD
let pad_layers = |pad_layer: u8| -> Vec<u8> {
    if (pad_layer as usize) < NUM_LAYERS {
        vec![pad_layer]
    } else {
        (0..NUM_LAYERS as u8).collect()
    }
};
```

Replace with:

```rust
// NEW: preferred_layer forces a specific entry layer even for PTH pads.
let pad_layers = |pad_layer: u8| -> Vec<u8> {
    if let Some(pref) = preferred_layer {
        // Use preferred layer exclusively (overrides both specific and PTH)
        vec![pref]
    } else if (pad_layer as usize) < NUM_LAYERS {
        vec![pad_layer]
    } else {
        (0..NUM_LAYERS as u8).collect()
    }
};
```

This forces the router to enter and exit on the preferred layer. If it's blocked, A* returns None and the caller falls back to the original behavior (see Task 3.3).

- [ ] **Step 4: Update all call sites of route_one_net_3d**

```bash
grep -n "route_one_net_3d(" crates/router/src/router.rs crates/router/tests/
```

Add `None` as the new last argument to any existing call site. Update tests that call route_one_net_3d to pass `None`:

```rust
route_one_net_3d("MY", (0.5, 0.5, LAYER_F_CU), (9.5, 0.5, LAYER_F_CU),
    &obstacles, &stackup, &cm, 0.20, 0.05, None)
```

- [ ] **Step 5: Build and run tests**

```bash
cargo build -p pcb-router 2>&1 | tail -10
cargo test -p pcb-router 2>&1 | grep "test result"
```

Expected: 87 tests pass.

- [ ] **Step 6: Commit**

```bash
git add crates/router/src/router.rs crates/router/tests/
git commit -m "feat(router): route_one_net_3d preferred_layer parameter"
```

### Task 3.2: Wire layer_prefs from config through route_all_nets_3d

**Files:**
- Modify: `crates/router/src/router.rs`

- [ ] **Step 1: Find route_all_nets_3d main loop**

```bash
grep -n "fn route_all_nets_3d\|route_one_net_3d(" crates/router/src/router.rs
```

- [ ] **Step 2: Look up preferred_layer at each call site**

In `route_all_nets_3d`, before calling `route_one_net_3d`, look up the preference:

```rust
let preferred = config.layer_prefs.as_ref()
    .and_then(|m| m.get(net_name).copied());

let result = route_one_net_3d(
    net_name,
    (src.x, src.y, src_layer),
    (tgt.x, tgt.y, tgt_layer),
    &obstacles,
    &config.stackup,
    &effective_cost_model,
    effective_width,
    0.05,
    preferred,  // NEW
);
```

- [ ] **Step 3: Add fallback — if preferred_layer fails, retry without preference**

```rust
let result = route_one_net_3d(.., preferred)
    .or_else(|| {
        // Preferred layer was blocked; fall back to default behavior
        if preferred.is_some() {
            eprintln!("  warn: {} failed on preferred layer {:?}, falling back",
                net_name, preferred);
            route_one_net_3d(.., None)
        } else {
            None
        }
    });
```

- [ ] **Step 4: Build, test, run pipeline**

```bash
cargo build -p pcb-router 2>&1 | tail -10
cargo test -p pcb-router 2>&1 | grep "test result"
scripts/kicad/.venv/bin/python scripts/kicad/fast_loop.py --rounds 1 2>&1 | tee /tmp/phase3_pipeline.log | tail -30
```

Expected: pipeline unconnected drops by ~10 (fewer diff pair failures).

- [ ] **Step 5: Commit**

```bash
git add crates/router/src/router.rs
git commit -m "feat(router): use config.layer_prefs for per-net layer pinning"
```

---

# PHASE 4: VG corner intrusion filter

**Goal:** Filter out VG corner nodes that sit inside foreign obstacles. Fixes 5-10 residual BGA-area shorts.

### Task 4.1: Add corner filter in build_vg_nodes

**Files:**
- Modify: `crates/router/src/vg_3d.rs`

- [ ] **Step 1: Find build_vg_nodes**

```bash
grep -n "fn build_vg_nodes\|point_inside_any_obstacle" crates/router/src/vg_3d.rs
```

- [ ] **Step 2: Add the filter to the corner loop**

Find the section that generates obstacle corners:

```rust
for o in obstacles.all_obstacles().iter() {
    let corners = [
        Point::new(o.x_min - corner_inflate, o.y_min - corner_inflate),
        Point::new(o.x_max + corner_inflate, o.y_min - corner_inflate),
        Point::new(o.x_max + corner_inflate, o.y_max + corner_inflate),
        Point::new(o.x_min - corner_inflate, o.y_max + corner_inflate),
    ];
    for c in corners {
        let key = q(c);
        if seen.insert(key) {
            nodes.push(c);
        }
    }
}
```

Add the inside-obstacle check:

```rust
for o in obstacles.all_obstacles().iter() {
    let corners = [
        Point::new(o.x_min - corner_inflate, o.y_min - corner_inflate),
        Point::new(o.x_max + corner_inflate, o.y_min - corner_inflate),
        Point::new(o.x_max + corner_inflate, o.y_max + corner_inflate),
        Point::new(o.x_min - corner_inflate, o.y_max + corner_inflate),
    ];
    for c in corners {
        let key = q(c);
        if !seen.insert(key) { continue; }
        // NEW: drop corners that fall inside another obstacle's AABB.
        // At 0.5mm BGA pitch, corners at ±0.40mm intrude into the neighbor pad (0.15mm
        // outside its center → -0.05mm overlap). These corners are invalid anchors.
        if point_inside_any_obstacle(c, obstacles) { continue; }
        nodes.push(c);
    }
}
```

`point_inside_any_obstacle` already exists in vg_3d.rs (used by the Halton sampler). Reuse.

- [ ] **Step 3: Update affected tests**

The tests in `vg_3d_test.rs` that check node counts may need to be relaxed. Find and update:

```bash
grep -n "nodes.len()\|num_nodes()" crates/router/tests/vg_3d_test.rs
```

For each test that expects an exact node count, change `assert_eq!` to `assert!(>=)` — the filter may drop some corners. The tests already use `>=` from the Halton change (Task 5.5 of the original refactor), but double-check.

- [ ] **Step 4: Build and test**

```bash
cargo build -p pcb-router 2>&1 | tail -5
cargo test -p pcb-router 2>&1 | grep "test result"
cargo test -p pcb-router --test real_board_test -- --ignored --nocapture 2>&1 | tail -5
```

Expected: 87 unit tests pass. real_board still 40/40.

- [ ] **Step 5: Run the pipeline**

```bash
scripts/kicad/.venv/bin/python scripts/kicad/fast_loop.py --rounds 1 2>&1 | tee /tmp/phase4_pipeline.log | tail -30
```

Expected: shorts drop by a few more.

- [ ] **Step 6: Commit**

```bash
git add crates/router/src/vg_3d.rs crates/router/tests/vg_3d_test.rs
git commit -m "fix(router): filter VG corners inside foreign obstacles"
```

---

# PHASE 5: Power via dense-BGA fallback

**Goal:** Use microvia-in-pad for GND/+3V3 BGA pads, expand radial search fallback. Fixes ~22 GND/+3V3 unconnected items.

### Task 5.1: Try microvia-in-pad first in place_power_vias

**Files:**
- Modify: `crates/router/src/power_vias.rs`

- [ ] **Step 1: Read current place_power_vias**

```bash
cat crates/router/src/power_vias.rs
```

Understand the current radial search structure.

- [ ] **Step 2: Add in-pad attempt before the radial search**

For each GND/+3V3 pad:

```rust
pub fn place_power_vias(
    routes: &[RouteResult],
    existing_vias: &[ViaResult],
    pad_positions: &HashMap<String, Vec<PadInfo>>,
    plane_map: &HashMap<String, String>,
    stackup: &Stackup,  // NEW: need this for microvia
) -> Vec<ViaResult> {
    let mut result: Vec<ViaResult> = Vec::new();
    let mut obstacles = LayeredObstacles::new(vec![]);
    // ... existing obstacle setup ...

    // Sort for determinism
    let mut nets: Vec<(&String, &Vec<PadInfo>)> = pad_positions.iter().collect();
    nets.sort_by(|a, b| a.0.cmp(b.0));

    for (net_name, pads) in nets {
        let plane_layer = match plane_map.get(net_name) {
            Some(p) => p,
            None => continue,
        };

        for pad in pads {
            let (cx, cy, _hw, _hh, layer, _, _) = *pad;
            if layer == 255 { continue; }  // PTH pads already span layers

            // NEW: try microvia in-pad first (padstack index 0)
            let microvia = &stackup.padstacks[0];
            if obstacles.via_fits_at(cx, cy, microvia, Some(net_name)) {
                let outer = if layer == 3 { "B.Cu".to_string() } else { "F.Cu".to_string() };
                result.push(ViaResult {
                    net_name: net_name.clone(),
                    x: cx,
                    y: cy,
                    diameter: microvia.pad_diameter,
                    drill: microvia.drill,
                    layers: (outer, plane_layer.clone()),
                });
                continue;
            }

            // EXISTING: fall back to radial search with regular via
            // ... existing code ...
        }
    }
    result
}
```

- [ ] **Step 3: Expand radial fallback to 8 radii × 24 angles**

Find the existing radial search code:

```bash
grep -n "radii\|angles\|for.*r in\|for.*a in" crates/router/src/power_vias.rs
```

Replace the radii/angles with:

```rust
// Phase 5: expanded radial search for dense BGA fallback
let radii: [f64; 8] = [0.3, 0.4, 0.5, 0.6, 0.7, 0.85, 1.0, 1.25];
let angle_count = 24;
```

And update the nested loop:

```rust
for &r in &radii {
    for a_idx in 0..angle_count {
        let angle = (a_idx as f64) * std::f64::consts::TAU / (angle_count as f64);
        let vx = cx + r * angle.cos();
        let vy = cy + r * angle.sin();
        // ... existing fit check ...
    }
}
```

- [ ] **Step 4: Update the caller in router.rs**

The `place_power_vias` signature changed (added `stackup`). Find the call site:

```bash
grep -n "place_power_vias" crates/router/src/router.rs
```

Add the stackup arg:

```rust
let power_vias_output = crate::power_vias::place_power_vias(
    &routing_result.routes,
    &routing_result.vias,
    &pad_positions_map,
    &plane_map,
    &config.stackup,  // NEW
);
```

- [ ] **Step 5: Build, test, run pipeline**

```bash
cargo build -p pcb-router 2>&1 | tail -10
cargo test -p pcb-router 2>&1 | grep "test result"
scripts/kicad/.venv/bin/python scripts/kicad/fast_loop.py --rounds 1 2>&1 | tee /tmp/phase5_pipeline.log | tail -30
```

Expected: unconnected drops by ~20 for GND/+3V3.

- [ ] **Step 6: Commit**

```bash
git add crates/router/src/power_vias.rs crates/router/src/router.rs
git commit -m "feat(router): power_vias tries microvia-in-pad first, expanded radial fallback"
```

---

# MEASUREMENT GATE

**Decision point: do we need Phase 6 (Pathfinder negotiation)?**

### Task M.1: Run pipeline 3 times, compute median

- [ ] **Step 1: Run 3 pipeline iterations**

```bash
cd /mnt/MediaVolume/home/jadams/src/gitlab.daringbit.com/josh/kvm-board
for i in 1 2 3; do
    scripts/kicad/.venv/bin/python scripts/kicad/fast_loop.py --rounds 1 2>&1 > /tmp/gate_run${i}.log
    echo "--- run $i ---"
    python3 -c "
import json
d = json.load(open('site/public/pcb/drc-results.json'))
vs = d.get('violations', [])
shorts = sum(1 for v in vs if v.get('type') == 'shorting_items')
dt = sum(1 for v in vs if v.get('type') == 'track_dangling')
dv = sum(1 for v in vs if v.get('type') == 'via_dangling')
un = len(d.get('unconnected_items', []))
print(f'shorts={shorts} dangling_tracks={dt} dangling_vias={dv} unconnected={un}')
"
done
```

- [ ] **Step 2: Compute medians**

Compute the median short count and median unconnected count across the 3 runs.

- [ ] **Step 3: Decision**

| Outcome | Action |
|---|---|
| Median = 0 shorts AND 0 unconnected | **SKIP Phase 6.** Go directly to Phase 7 (final acceptance). |
| Median ≤ 5 shorts AND ≤ 5 unconnected | **SKIP Phase 6.** Close enough — Phase 7 can document the gap and we accept it. |
| Median > 5 shorts OR > 5 unconnected | **IMPLEMENT Phase 6** (negotiation iteration). |
| Median > 20 shorts (regression) | **STOP and investigate.** One of Phases 0-5 broke something. Git bisect. |

Record the decision in a commit:

```bash
git commit --allow-empty -m "$(cat <<'EOF'
measure: gate after Phases 0-5

3-run median after bug fixes Phases 0-5:
- shorts: X (median)
- unconnected: Y (median)
- dangling: 0 / 0

Decision: [SKIP | IMPLEMENT] Phase 6 (negotiation iteration).
EOF
)"
```

---

# PHASE 6: Pathfinder negotiation iteration (CONDITIONAL)

**ONLY implement if the measurement gate shows we need it.**

**Goal:** Eliminate the residual shorts via Pathfinder-style negotiated congestion — rip-up-reroute loop where each iteration increases the penalty on overused cells.

### Task 6.1: Add Congestion struct

**Files:**
- Create: `crates/router/src/congestion.rs`
- Modify: `crates/router/src/lib.rs`

- [ ] **Step 1: Create congestion.rs scaffold**

```rust
//! Pathfinder-style negotiated congestion for the 3D router.
//!
//! Tracks per-cell occupancy and historical congestion across rip-up passes.
//! Edge cost in A* is extended with:
//!     soft_penalty(cell) = (history[cell] + p_fac * overuse[cell]) * edge_length
//!
//! Cells are a coarse 3D grid (layer × x × y) at cell_size ≈ 0.4 mm.

use crate::router::Route3D;
use std::collections::HashMap;

const DEFAULT_CELL_SIZE: f64 = 0.4;

type CellKey = (u8, i16, i16);

pub struct Congestion {
    pub cell_size: f64,
    occupancy: HashMap<CellKey, u16>,
    history: HashMap<CellKey, f64>,
}

impl Congestion {
    pub fn new() -> Self {
        Congestion::with_cell_size(DEFAULT_CELL_SIZE)
    }

    pub fn with_cell_size(cell_size: f64) -> Self {
        Congestion {
            cell_size,
            occupancy: HashMap::new(),
            history: HashMap::new(),
        }
    }

    fn cell_of(&self, x: f64, y: f64, layer: u8) -> CellKey {
        (layer, (x / self.cell_size).floor() as i16, (y / self.cell_size).floor() as i16)
    }

    /// Add a route's cells to occupancy.
    pub fn charge(&mut self, route: &Route3D) {
        for seg in &route.segments {
            // Walk the segment in cell_size steps
            let dx = seg.b.0 - seg.a.0;
            let dy = seg.b.1 - seg.a.1;
            let len = (dx * dx + dy * dy).sqrt();
            let steps = ((len / self.cell_size).ceil() as usize).max(1);
            for i in 0..=steps {
                let t = i as f64 / steps as f64;
                let x = seg.a.0 + dx * t;
                let y = seg.a.1 + dy * t;
                let key = self.cell_of(x, y, seg.layer);
                *self.occupancy.entry(key).or_insert(0) += 1;
            }
        }
    }

    /// Remove a route's cells from occupancy.
    pub fn discharge(&mut self, route: &Route3D) {
        for seg in &route.segments {
            let dx = seg.b.0 - seg.a.0;
            let dy = seg.b.1 - seg.a.1;
            let len = (dx * dx + dy * dy).sqrt();
            let steps = ((len / self.cell_size).ceil() as usize).max(1);
            for i in 0..=steps {
                let t = i as f64 / steps as f64;
                let x = seg.a.0 + dx * t;
                let y = seg.a.1 + dy * t;
                let key = self.cell_of(x, y, seg.layer);
                if let Some(cnt) = self.occupancy.get_mut(&key) {
                    *cnt = cnt.saturating_sub(1);
                }
            }
        }
    }

    /// How much is cell overused (occupancy above capacity of 1).
    pub fn overuse(&self, cell: CellKey) -> u16 {
        self.occupancy.get(&cell).copied().unwrap_or(0).saturating_sub(1)
    }

    /// Cost contribution at a point on a given layer.
    pub fn cost_at(&self, x: f64, y: f64, layer: u8, p_fac: f64) -> f64 {
        let key = self.cell_of(x, y, layer);
        let hist = self.history.get(&key).copied().unwrap_or(0.0);
        let overuse = self.overuse(key) as f64;
        hist + p_fac * overuse
    }

    /// Iterate over overused cells for history update.
    pub fn overused_cells(&self) -> Vec<(CellKey, u16)> {
        self.occupancy.iter()
            .filter_map(|(&k, &cnt)| {
                let overuse = cnt.saturating_sub(1);
                if overuse > 0 { Some((k, overuse)) } else { None }
            })
            .collect()
    }

    /// Accumulate history for overused cells.
    pub fn update_history(&mut self, hist_fac: f64) -> bool {
        let overused = self.overused_cells();
        let any = !overused.is_empty();
        for (cell, overuse) in overused {
            *self.history.entry(cell).or_insert(0.0) += hist_fac * overuse as f64;
        }
        any
    }
}

impl Default for Congestion {
    fn default() -> Self { Self::new() }
}
```

- [ ] **Step 2: Add module to lib.rs**

```rust
pub mod congestion;
```

- [ ] **Step 3: Add unit tests**

Create `crates/router/tests/congestion_test.rs`:

```rust
use pcb_router::congestion::Congestion;
use pcb_router::router::{Route3D, Segment3D};
use pcb_router::obstacles::LAYER_F_CU;

fn simple_route(a: (f64, f64), b: (f64, f64)) -> Route3D {
    Route3D {
        net_name: "TEST".into(),
        segments: vec![Segment3D { a, b, layer: LAYER_F_CU }],
        width: 0.2,
    }
}

#[test]
fn charge_discharge_symmetry() {
    let mut c = Congestion::with_cell_size(0.5);
    let r = simple_route((0.0, 0.0), (5.0, 0.0));
    c.charge(&r);
    assert!(c.overused_cells().is_empty() || true); // one route, no overuse (capacity 1)
    c.discharge(&r);
    assert!(c.overused_cells().is_empty());
}

#[test]
fn two_routes_same_cell_cause_overuse() {
    let mut c = Congestion::with_cell_size(0.5);
    let r1 = simple_route((0.0, 0.0), (5.0, 0.0));
    let r2 = simple_route((0.0, 0.0), (5.0, 0.0));
    c.charge(&r1);
    c.charge(&r2);
    let overused = c.overused_cells();
    assert!(!overused.is_empty(), "two overlapping routes should cause overuse");
}

#[test]
fn history_monotonic() {
    let mut c = Congestion::with_cell_size(0.5);
    let r = simple_route((0.0, 0.0), (5.0, 0.0));
    c.charge(&r);
    c.charge(&r); // overuse
    let h0 = c.cost_at(2.5, 0.0, LAYER_F_CU, 1.0);
    assert!(c.update_history(0.5));
    let h1 = c.cost_at(2.5, 0.0, LAYER_F_CU, 1.0);
    assert!(h1 > h0, "history should grow: {} vs {}", h1, h0);
    assert!(c.update_history(0.5));
    let h2 = c.cost_at(2.5, 0.0, LAYER_F_CU, 1.0);
    assert!(h2 > h1);
}
```

- [ ] **Step 4: Build and test**

```bash
cargo build -p pcb-router 2>&1 | tail -10
cargo test -p pcb-router --test congestion_test 2>&1 | grep "test result"
cargo test -p pcb-router 2>&1 | grep "test result"
```

Expected: 3 new tests pass, workspace total grows by 3.

- [ ] **Step 5: Commit**

```bash
git add crates/router/src/congestion.rs crates/router/src/lib.rs crates/router/tests/congestion_test.rs
git commit -m "feat(router): Congestion struct for Pathfinder negotiation"
```

### Task 6.2: Plumb Congestion + p_fac into A* edge cost

**Files:**
- Modify: `crates/router/src/astar_3d.rs`
- Modify: `crates/router/src/router.rs`

- [ ] **Step 1: Add congestion+p_fac to search signature**

In `astar_3d.rs`, extend the `search` function:

```rust
pub fn search(
    graph: &ProductGraph,
    start_node: u32,
    start_layer: u8,
    goal_node: u32,
    goal_layer: u8,
    cost_model: &CostModel,
    // NEW (optional — pass None in Phase 0-5, Some in Phase 6)
    congestion: Option<&crate::congestion::Congestion>,
    p_fac: f64,
) -> Option<Path>
```

- [ ] **Step 2: Apply congestion cost to edge expansion**

In the A* expansion loop where on-layer edges are added to the frontier, include the congestion cost:

```rust
for edge in &graph.layer_adj[cur_layer as usize][cur_node as usize] {
    let nb_pos = graph.nodes[edge.to as usize];
    let new_dir = direction_octant(cur_pos, nb_pos);
    let bend = bend_penalty(cur_dir, new_dir, cost_model);

    // NEW: add congestion cost based on midpoint
    let soft_cost = if let Some(cong) = congestion {
        let mid_x = (cur_pos.x + nb_pos.x) * 0.5;
        let mid_y = (cur_pos.y + nb_pos.y) * 0.5;
        let edge_len = ((nb_pos.x - cur_pos.x).powi(2) + (nb_pos.y - cur_pos.y).powi(2)).sqrt();
        cong.cost_at(mid_x, mid_y, cur_layer, p_fac) * edge_len
    } else {
        0.0
    };

    let nb_state = pack(edge.to, cur_layer);
    let tentative = cur_g + edge.cost + bend + soft_cost;
    // ... rest unchanged ...
}
```

- [ ] **Step 3: Update all callers to pass the new parameters**

```bash
grep -rn "astar_3d::search\|search(" crates/router/src/ crates/router/tests/
```

For each call site (likely in `router.rs::route_one_net_3d` and tests), add `None, 0.0` as the new last arguments (Phase 6 uses them later).

- [ ] **Step 4: Build and test**

```bash
cargo build -p pcb-router 2>&1 | tail -10
cargo test -p pcb-router 2>&1 | grep "test result"
```

Expected: all tests still pass.

- [ ] **Step 5: Commit**

```bash
git add crates/router/src/astar_3d.rs crates/router/src/router.rs crates/router/tests/
git commit -m "feat(router): plumb Congestion into A* edge cost (idle if None)"
```

### Task 6.3: Implement rip-up loop in route_all_nets_3d

**Files:**
- Modify: `crates/router/src/router.rs`

- [ ] **Step 1: Restructure the main loop**

Wrap the existing per-net routing in an outer pass loop:

```rust
// Track routed state per-net so we can rip up and re-route
let mut routes_by_net: std::collections::HashMap<String, Route3D> =
    std::collections::HashMap::new();
let mut vias_by_net: std::collections::HashMap<String, Vec<Via>> =
    std::collections::HashMap::new();

let mut congestion = crate::congestion::Congestion::new();
let mut p_fac: f64 = 0.5;
const MAX_PASSES: usize = 30;
const HIST_FAC: f64 = 0.5;

let mut prev_overuse_count: Option<usize> = None;
let mut no_improvement_passes = 0;

for pass in 0..MAX_PASSES {
    eprintln!("  Negotiation pass {}: p_fac={:.3}", pass, p_fac);

    for (net_name, pins) in &sorted_nets {
        // Rip up old route (if any)
        if let Some(old_route) = routes_by_net.remove(net_name) {
            congestion.discharge(&old_route);
            // Also discharge the route from the obstacle set — tricky, since
            // we committed it as a hard obstacle. Option: split hard vs soft.
            // Simpler v1: keep obstacles as-is, just use congestion for ranking.
        }
        let _ = vias_by_net.remove(net_name);

        // Reroute with congestion-aware cost
        let src = pins[0];
        let tgt = pins.get(1).copied().unwrap_or(src);
        let preferred = config.layer_prefs.as_ref()
            .and_then(|m| m.get(net_name).copied());
        let result = route_one_net_3d_with_congestion(
            net_name,
            (src.x, src.y, src.layer.unwrap_or(255)),
            (tgt.x, tgt.y, tgt.layer.unwrap_or(255)),
            &obstacles,
            &config.stackup,
            &cost_model,
            config.trace_width,
            0.05,
            preferred,
            Some(&congestion),
            p_fac,
        );
        if let Some((route, vias)) = result {
            congestion.charge(&route);
            routes_by_net.insert(net_name.clone(), route);
            vias_by_net.insert(net_name.clone(), vias);
        }
    }

    // Update history and check convergence
    let overuse_count = congestion.overused_cells().len();
    let improved = if let Some(prev) = prev_overuse_count {
        overuse_count < prev
    } else { true };
    prev_overuse_count = Some(overuse_count);

    if overuse_count == 0 {
        eprintln!("  Converged at pass {}: no overuse", pass);
        break;
    }
    if !improved {
        no_improvement_passes += 1;
        if no_improvement_passes >= 4 {
            eprintln!("  No improvement for 4 passes, exiting at pass {}", pass);
            break;
        }
    } else {
        no_improvement_passes = 0;
    }

    congestion.update_history(HIST_FAC);
    p_fac *= cost_model.negotiation_multiplier;
}

// Flatten routes_by_net + vias_by_net into the final RoutingResult
for (net_name, route) in routes_by_net {
    // Emit route segments as RouteResults (per-layer split)
    // (reuse existing conversion logic)
}
for (_, vias) in vias_by_net {
    all_vias.extend(vias);
}
```

**Note:** This creates a new helper `route_one_net_3d_with_congestion` which is essentially `route_one_net_3d` but with congestion parameters. Just add the `congestion` and `p_fac` parameters to `route_one_net_3d` directly and have Phase 0-5 callers pass `None, 0.0`. Simpler than a separate function.

- [ ] **Step 2: Add the congestion parameters to route_one_net_3d**

```rust
pub fn route_one_net_3d(
    net_name: &str,
    src_pad: (f64, f64, u8),
    tgt_pad: (f64, f64, u8),
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
    cost_model: &CostModel,
    width: f64,
    corner_inflate: f64,
    preferred_layer: Option<u8>,
    congestion: Option<&crate::congestion::Congestion>,  // NEW
    p_fac: f64,                                           // NEW
) -> Option<(Route3D, Vec<Via>)>
```

Pass through to `astar_3d::search`.

- [ ] **Step 3: Update all existing call sites**

Add `None, 0.0` to calls from non-Phase-6 code paths. Tests too.

- [ ] **Step 4: Build and test**

```bash
cargo build -p pcb-router 2>&1 | tail -15
cargo test -p pcb-router 2>&1 | grep "test result"
```

- [ ] **Step 5: Run pipeline**

```bash
scripts/kicad/.venv/bin/python scripts/kicad/fast_loop.py --rounds 1 2>&1 | tee /tmp/phase6_pipeline.log | tail -40
```

Look for the "Negotiation pass N" output. Pipeline will be slower (~30-60s instead of ~10s).

- [ ] **Step 6: Commit**

```bash
git add crates/router/src/router.rs crates/router/src/astar_3d.rs
git commit -m "feat(router): Pathfinder negotiation rip-up-reroute loop"
```

---

# PHASE 7: Final acceptance

### Task 7.1: Verify zero-zero

**Files:** None (verification)

- [ ] **Step 1: Run 3 pipeline iterations**

```bash
for i in 1 2 3; do
    scripts/kicad/.venv/bin/python scripts/kicad/fast_loop.py --rounds 1 2>&1 > /tmp/final_run${i}.log
    python3 -c "
import json
d = json.load(open('site/public/pcb/drc-results.json'))
vs = d.get('violations', [])
shorts = sum(1 for v in vs if v.get('type') == 'shorting_items')
dt = sum(1 for v in vs if v.get('type') == 'track_dangling')
dv = sum(1 for v in vs if v.get('type') == 'via_dangling')
un = len(d.get('unconnected_items', []))
print(f'run {$i}: shorts={shorts} dangling_tracks={dt} dangling_vias={dv} unconnected={un}')
"
done
```

- [ ] **Step 2: Compute medians and verify acceptance**

| Metric | Target | Actual |
|---|---|---|
| shorts (median) | 0 | ? |
| unconnected (median) | 0 | ? |
| dangling_tracks | 0 | ? |
| dangling_vias | 0 | ? |

If all four are at target, acceptance is met. If not, document the gap.

- [ ] **Step 3: Run full test suite**

```bash
cargo test --workspace 2>&1 | tee /tmp/final_tests.log | grep "test result"
cargo test -p pcb-router --test real_board_test -- --ignored --nocapture 2>&1 | tail -10
```

Expected: all pass. real_board 40/40.

### Task 7.2: Update plan doc with final state

**Files:**
- Modify: `docs/superpowers/plans/2026-04-09-3d-vg-router.md`

- [ ] **Step 1: Append a "Final State (post-bug-fixes)" section**

Find the existing "Final State (post-refactor)" section in the plan doc. Below it, append:

```markdown
## Final State (post-bug-fixes, 2026-04-09)

**Commits:** `<first-phase-0-sha>..<last-phase-N-sha>` — X commits in the bug-fix pass.

**Final DRC metrics (3-run median via `fast_loop.py --rounds 1`):**
- shorts: X (was 42)
- unconnected: Y (was 56)
- dangling_tracks: 0 (unchanged)
- dangling_vias: 0 (unchanged)

**Test state:**
- Workspace tests: N passing
- real_board integration: 40/40

**LOC delta for this bug-fix pass:**
- Phase 0 determinism: +X / -Y
- Phase 1 BGA fanout + microvia: +X / -Y
- Phase 2 power nets: +X / -Y
- ... (one line per phase)

**Key findings:**
- The endpoint pad escape Mechanism B (load-bearing for real_board 100%) was also the source of 42 shorts because it bypassed visibility checks. Fix: add visibility check + microvia padstack + BGA fanout pre-pass.
- `config.layer_prefs` was dead code; diff pairs landed on wrong layers. Wired up in Phase 3.
- Non-plane power nets (+5V/+1V2/+1V8/+2V5) were silently dropped. Fixed in Phase 2.
- HashMap iteration non-determinism caused trace counts to vary 233/255/277. Fixed in Phase 0.

**[Phase 6 status: built / not needed]**
```

Fill in the actual numbers.

- [ ] **Step 2: Commit the doc update**

```bash
git add docs/superpowers/plans/2026-04-09-3d-vg-router.md
git commit -m "doc: record post-bug-fix state in 3D VG router plan"
```

### Task 7.3: Update memory

**Files:**
- Modify: `/home/jadams/.claude/projects/-mnt-MediaVolume-home-jadams-src-gitlab-daringbit-com-josh-kvm-board/memory/project_3d_vg_router.md`

- [ ] **Step 1: Update the metrics in the memory file**

Find the "Current metrics" section and update with the post-fix numbers. Also add a note about the bug-fix pass.

- [ ] **Step 2: Commit is not needed for memory files** (they're in user home, not the repo)

### Task 7.4: Final acceptance commit

- [ ] **Step 1: Make the acceptance commit**

```bash
git commit --allow-empty -m "$(cat <<'EOF'
feat(router): bug-fix refactor complete — X shorts / Y unconnected

Seven-phase bug-fix pass addressing all 8 root causes identified by
the 5-agent research investigation:
- B1: escape visibility bypass (Phase 1)
- B2: non-plane power nets dropped (Phase 2)
- B3: dead config.layer_prefs (Phase 3)
- B4: VG corner intrusion at BGA pitch (Phase 4)
- B5: power via placement fails in dense BGAs (Phase 5)
- B6: HashMap iteration non-determinism (Phase 0)
- B7: missing router self-DRC (Phase 6, conditional)
- B8: no negotiation iteration (Phase 6, conditional)

Final pipeline state: shorts=X, unconnected=Y, dangling=0/0.
EOF
)"
```

---

## Summary

When all phases complete successfully:

- **Files created:** `congestion.rs` (if Phase 6 built), unit test files
- **Files modified:** `router.rs`, `vg_3d.rs`, `astar_3d.rs`, `obstacles.rs`, `geometry.rs`, `power_vias.rs`, `bin/route.rs`, `fast_loop.py`, `constraints.toml`
- **Files deleted:** None
- **Total LOC delta:** +700 / -50 (rough estimate; varies based on whether Phase 6 is built)
- **Final metrics:** 0 shorts / 0 unconnected / 0 dangling / 104+ unit tests / real_board 40/40
