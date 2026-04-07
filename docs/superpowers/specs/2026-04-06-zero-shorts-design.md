# Zero DRC Shorts — Integrated Design Spec

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Eliminate all 199 DRC shorts by fixing BGA fanout, adding routing rules, and implementing placement feedback.

**Architecture:** Three phases in dependency order — BGA fanout produces fixed non-crossing escape traces, routing rules prevent diff-pair and PTH violations, placement feedback moves components out of routing corridors.

**Current state:** 0 failed nets, 199 shorts, 96 tests. Shorts breakdown: 108 BGA escape, 30 routing rules, 50 placement.

---

## Phase 1: BGA Fanout as Fixed Obstacles (~108 shorts)

### Problem

The TC358743 BGA has ~20 signal nets escaping through a 4mm×4mm body. The general router's `net_excluded` override lets traces cross inside the body, creating 63 body shorts + 45 fanout-zone shorts.

### Solution

Move BGA escape routing entirely out of the general router. The fanout produces fixed, non-crossing escape traces painted as hard component obstacles.

### 1a. Channel-Aware Escape Assignment

At 0.5mm pitch with 0.25mm ball diameter, inter-ball channels are 0.25mm wide. Each signal pin is assigned to a specific escape channel based on quadrant:
- Top rows escape up, bottom rows escape down
- Left columns escape left, right columns escape right

Within each direction group, pins sharing the same channel get layer-separated: first pin on F.Cu, second on B.Cu. The existing graph 2-coloring in `bga_fanout.rs` handles this.

### 1b. Paint Escape Traces as Component Obstacles

Currently BGA escape traces go into `trace_blocked[]` (soft, overridden by `net_excluded`). Change to paint them into `blocked[]` (hard component obstacles). The general router treats them identically to pads and courtyards — no net can cross them, not even with `net_excluded`.

**File:** `crates/router/src/router.rs` — in `merge_fanout_into_result()` or the grid painting step. When painting BGA fanout traces onto `iter_grid`, use `block_cell()` instead of `block_trace_cell()`.

### 1c. Shrink net_excluded for BGA Nets

For nets with BGA escape points, the routing source is the escape VIA at the body boundary — not the pad inside the body. The `net_excluded` zone (currently 2mm radius around each pin) should NOT extend inside the BGA body for these nets. The escape via IS the entry point.

**File:** `crates/router/src/grid_router.rs` — in the per-net escape setup, skip `exclude_for_net()` for pins that have a corresponding escape point from the BGA fanout.

### Expected Impact

- 63 body shorts → 0 (traces can't enter body)
- 45 fanout-zone shorts → 0 (escape traces are fixed non-crossing obstacles)
- Total: ~108 shorts eliminated

---

## Phase 2: Routing Rules (~30 shorts)

### Problem

The router has no concept of diff pairs needing layer separation, and doesn't avoid PTH pad fields on layers where the pad physically exists.

### 2a. Diff Pair Layer Assignment

Ethernet differential pairs cross each other on B.Cu (20 shorts). Fix: assign preferred layers per net class:
- ETH_TXP, ETH_TXN → prefer F.Cu
- ETH_RXP, ETH_RXN → prefer B.Cu

Implementation: add a `preferred_layer: Option<u8>` field to the per-net routing context. When set, the wrong-layer penalty applies to ALL moves (not just non-preferred direction). This forces ETH_TX to stay on F.Cu and ETH_RX to stay on B.Cu — they can't cross.

**File:** `crates/router/src/grid_router.rs` — add preferred layer check in the direction penalty section. New config field in `RoutingConfig`.

Net-to-layer mapping comes from the design TOML constraints or from pattern matching on net names (ETH_TX* → layer 0, ETH_RX* → layer 1).

### 2b. PTH Pad All-Layer Blocking

Through-hole pads (connectors J4, J8, J10) are plated copper on ALL layers. Currently we only block the pad's declared layer. Traces on B.Cu pass through J4's GND pins (20 shorts) and J8's shield pins (19 shorts).

Implementation: in `extract_pad_positions()` or the obstacle painting step, detect PTH pads (those with `drill > 0` in the footprint) and paint them as blocked on ALL layers, not just their declared layer.

**File:** `scripts/kicad/fast_loop.py` — in `extract_pad_positions()`, add PTH detection. Or: in `crates/router/src/obstacles.rs`, when extracting obstacles from footprints, expand PTH pad obstacles to all layers.

### 2c. Power Component BGA Escape Corridor

pwr.C12 at (153, 81.5) sits in the BGA escape path, causing 11 shorts. Rather than moving it in the placer, add a BGA escape corridor exclusion zone — a rectangular keepout extending from the BGA body outward in each escape direction, where non-BGA-associated components get extra penalty.

This is a placement constraint, not a routing change. Add it to the cartouche-style density exclusion in the placer.

**File:** `scripts/kicad/placer/fast_grad.py` — add BGA escape corridor zones to the `exclusion_zones` parameter.

### Expected Impact

- 20 ETH crossing shorts → 0
- 19 USB-C PTH shorts → 0
- 20 ESP32 J4 PTH shorts → ~0
- 11 power cap shorts → 0
- Total: ~50 shorts eliminated (some overlap with Phase 1)

---

## Phase 3: Placement Feedback (~50 shorts)

### Problem

The placer doesn't know which board areas are routing corridors. It places decoupling caps and passives in paths that traces need, forcing crossings.

### 3a. Routing Congestion Heatmap

After each routing round, export the grid's `trace_blocked` array as a 2D congestion heatmap. Each cell's value = sum of `trace_blocked` across all layers.

**File:** `crates/router/src/grid_router.rs` — add a function `export_congestion_heatmap()` that returns a `Vec<Vec<f32>>` (2D grid of congestion values, normalized 0.0-1.0).

### 3b. Heatmap as Placer Density Penalty

Feed the routing congestion heatmap to the analytical placer as additional "virtual density." Cells with many traces act as if they're already occupied by components, pushing movable components away.

**File:** `scripts/kicad/placer/fast_grad.py` — in `density_bell_grad()`, add the congestion heatmap to the density grid before computing the penalty. High-congestion cells get density = 1.0, same as the cartouche exclusion.

**File:** `scripts/kicad/fast_loop.py` — after routing, extract the heatmap from the router's stderr or from a JSON output file. Pass it to the placer for the next round.

### 3c. Convergence

The placement↔routing feedback loop already runs multiple rounds (currently 3). With congestion feedback:
- Round 0: place freely, route, extract heatmap
- Round 1: place with heatmap penalty, route (fewer congestion-area shorts)
- Round 2: updated heatmap, place again (converges)

### Expected Impact

- Components move out of routing corridors
- ~50 placement-caused shorts eliminated
- May create slightly longer wirelengths (tradeoff: shorter traces vs fewer crossings)

---

## Implementation Order

1. **Phase 2b: PTH all-layer blocking** — simplest fix, immediate impact (~39 shorts)
2. **Phase 1b: BGA escape as component obstacles** — eliminates body crossings (~108 shorts)
3. **Phase 1c: Shrink net_excluded for BGA nets** — complementary to 1b
4. **Phase 2a: Diff pair layer assignment** — eliminates ETH crossings (~20 shorts)
5. **Phase 2c: BGA escape corridor exclusion** — placement fix (~11 shorts)
6. **Phase 3: Congestion heatmap feedback** — placement fix (~50 shorts)

Total: ~700 LOC across router, fanout, placer, and pipeline.

---

## Files Affected

| File | Action | Phase |
|------|--------|-------|
| `crates/router/src/grid_router.rs` | Modify: net_excluded shrink, congestion export | 1c, 3a |
| `crates/router/src/bga_fanout.rs` | Modify: channel-aware escape | 1a |
| `crates/router/src/router.rs` | Modify: paint fanout as hard obstacles | 1b |
| `crates/router/src/obstacles.rs` | Modify: PTH all-layer detection | 2b |
| `scripts/kicad/fast_loop.py` | Modify: PTH pad extraction, congestion feedback | 2b, 3b |
| `scripts/kicad/placer/fast_grad.py` | Modify: congestion heatmap density | 3b |

---

## Success Criteria

- `shorting_items` in DRC JSON = 0
- `tracks_crossing` in DRC JSON = 0
- Failed nets = 0
- Routing time < 60 seconds
- 96+ tests passing
- `--skip-route` baseline = 0 shorts (control)
