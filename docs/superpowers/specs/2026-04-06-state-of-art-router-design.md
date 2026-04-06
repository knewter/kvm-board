# State-of-the-Art PCB Router — Design Spec

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Eliminate all same-layer shorts and failed nets — achieving 0 shorts, 0 crossings, 0 failed nets.

**Architecture:** 5-phase hybrid approach combining H/V layer enforcement, ordered BGA escape, KiCadRoutingTools-style net ordering, VPR PathFinder convergence, and CBS local repair.

**Current state:** 0 failed / 199 shorts (Config A) or 43 failed / 92 shorts (Config B). Both are unacceptable.

**Target state:** 0 failed, 0 shorts, 0 crossings, <15s routing, 4-layer board (F.Cu signal, In1.Cu GND, In2.Cu +3V3, B.Cu signal).

---

## Phase 1: H/V Layer Direction Enforcement

**Problem:** Same-layer crossings account for ~150 of 199 shorts. Two horizontal traces on F.Cu can cross a vertical trace on F.Cu — the 10% direction penalty is too weak to prevent this.

**Solution:** Strong direction preference — 5x ORTHO penalty for wrong-direction traces. F.Cu = horizontal preferred, B.Cu = vertical preferred. Not strictly enforced (traces CAN go wrong direction at high cost) so pins at any orientation can still connect.

**Files:** `crates/router/src/grid_router.rs`

**Changes:**
- Line ~897 (`dir_penalty` calculation): Change from `ORTHO_COST / 10` (10% penalty) to `ORTHO_COST * 5` (500% penalty, exceeds via cost)
- This makes routing in the wrong direction more expensive than placing a via and switching layers
- Via cost is 3x ORTHO (30). Wrong-direction cost is 5x ORTHO (50). So the router will via to the other layer rather than route in the wrong direction.

**Expected impact:** ~80% of same-layer crossings eliminated. Two horizontal traces on F.Cu simply can't cross. Two traces going in different directions will be on different layers.

**Test:** Route a design where two perpendicular traces must cross. Verify the router uses a via + layer transition instead of same-layer crossing.

---

## Phase 2: Ordered BGA Escape with Non-Crossing Constraints

**Problem:** 26 of 199 shorts are in the BGA IC area. BGA signal pins escape on F.Cu and B.Cu but the escape routes cross each other because there's no ordering or crossing check.

**Solution:** Route BGA escape pins in ring order (outermost first) with explicit crossing detection:

1. **Ring classification:** Classify each signal pin by ring (0 = perimeter, 1 = second ring, ...).
2. **Escape direction assignment:** Each pin gets a cardinal direction (up/down/left/right) based on quadrant. Already implemented.
3. **Crossing graph construction:** For each pair of same-layer escape routes, check if they would cross (two line segments crossing test). Build an adjacency graph of crossing pairs.
4. **Layer assignment:** For each crossing pair, assign one to F.Cu and the other to B.Cu. This is a 2-coloring problem on the crossing graph (bipartite check). If the graph is not bipartite, use a greedy approximation.
5. **Ordered routing:** Route pins from outermost ring inward. Within each ring, route in the assigned layer order.

**Files:** `crates/router/src/bga_fanout.rs`

**Changes:**
- Add `crossing_graph()` function that checks all pairs of escape routes for segment intersection
- Add `assign_layers_no_crossing()` that 2-colors the crossing graph
- Modify `fanout_bga()` to use the crossing-free layer assignment instead of the current inner/outer heuristic
- Add segment intersection test (2D line segment crossing)

**Expected impact:** 0 shorts from BGA escape. Every escape route is on a layer where it doesn't cross any other escape route.

**Test:** Create a 4x4 BGA test with known crossing escapes. Verify layer assignment eliminates all crossings.

---

## Phase 3: Net Ordering with Crossing Minimization (KiCadRoutingTools-style)

**Problem:** Net routing order affects crossing count. Currently we sort by Manhattan distance (longest first). KiCadRoutingTools uses a sophisticated ordering that minimizes crossings.

**Solution:** Implement the full KiCadRoutingTools net ordering pipeline:

### 3a. MPS (Maximum Planar Subgraph) Ordering

For each pair of nets, determine if their shortest paths would cross. Build a "crossing graph" where nodes are nets and edges connect crossing net pairs. Find an ordering that minimizes the number of crossings — this is equivalent to finding a maximum planar subgraph.

The practical algorithm:
1. For each net, compute the bounding box of its pins
2. Two nets "potentially cross" if their bounding boxes overlap AND their pin connections form an X pattern (one net goes left-right while the other goes up-down through the same area)
3. Sort nets topologically: route non-crossing nets first, then handle crossing nets with the crossing group's ordering

### 3b. Chip Boundary Unrolling

For BGA/IC components with many pins, "unroll" the chip boundary into a linear sequence. Pins are ordered clockwise around the chip perimeter. Nets connecting to adjacent pins in the unrolled sequence should be routed adjacently. This prevents interleaving that causes crossings.

### 3c. Target Swap Optimization (Hungarian Algorithm)

When a net has multiple possible target pads (e.g., bypass caps that can connect to any of several GND pads), use the Hungarian algorithm to find the optimal pad-to-net assignment that minimizes total crossing count.

For our board, this applies to:
- Decoupling cap connections (many caps, multiple pads)
- I2C bus (SCL/SDA can connect to different pins)
- Power filtering nets (AVDD33_FILT has 20 pads — ordering matters)

**Files:** New file `crates/router/src/net_ordering.rs`

**Changes:**
- Add `struct CrossingGraph` with net-pair crossing detection
- Add `mps_ordering()` that returns nets in crossing-minimizing order
- Add `chip_boundary_unroll()` for BGA/IC pin ordering
- Add `target_swap()` using the Hungarian algorithm for multi-pad nets
- Modify `route_design_grid()` to use the new ordering instead of simple Manhattan sort

**Expected impact:** 30-50% fewer shorts from improved routing order. Nets that would cross get routed in the order that avoids the crossing (first net claims the direct path, second net goes around).

**Test:** Create a 4-net test case with known optimal ordering. Verify the MPS ordering matches.

---

## Phase 4: Proper PathFinder Convergence (VPR/OrthoRoute Model)

**Problem:** Our PathFinder implementation has two bugs:
1. `pfac` grows unbounded (causes 43 failed nets at high iterations — cost explodes)
2. History cost is disabled (nets don't learn from past congestion)

OrthoRoute's developer found that PCB-specific PathFinder tuning is critical — FPGA parameters don't work for PCBs.

**Solution:** Implement the VPR cost model with OrthoRoute's PCB-specific tuning:

```
cell_cost = base_cost + history_cost * hfac + present_overuse * pfac
```

Where:
- `hfac = 1.0` (constant across all iterations)
- `pfac` starts at `0.5`, grows `*= 1.3` each iteration, **capped at 8.0** (OrthoRoute's critical finding)
- `history_cost += max(0, occupancy - 1)` each iteration (NO cap — linear growth, never reset)
- `present_overuse = max(0, trace_blocked[cell] - 1)` (how many nets share this cell right now)

**Key change from current code:**
- Current: `pfac` grows to 100+ (causes budget exhaustion)
- Fix: Cap at 8.0. This is 8x ORTHO per crossing cell — expensive enough to force via transitions (via = 3x ORTHO) but not so expensive that A* can't find paths
- Current: history disabled (`history_increment = 0`)
- Fix: Enable with increment = 1 per overuse per iteration. No cap. After 15 iterations, a persistently overused cell has history cost of 15 — significant but manageable.

**Files:** `crates/router/src/grid_router.rs`

**Changes:**
- In `present_cost_at()`: implement the VPR cost formula with pfac cap
- In iteration loop: enable history cost accumulation (increment = 1, no cap)
- Add `pfac_cap = 8.0` constant
- Change `pfac_f *= pfac_mult; pfac_f = pfac_f.min(pfac_cap);`

**Expected impact:** Consistent convergence — overused cells become progressively more expensive across iterations, forcing nets to spread apart. No more runaway cost explosion. Resolves the 43 failed nets from Config B.

**Test:** Route a congested 8-net grid pattern. Verify that overuse decreases monotonically across iterations and reaches 0 within 20 iterations.

---

## Phase 5: CBS Local Repair for Remaining Conflicts

**Problem:** After Phases 1-4, a small number of nets (~5-20) may still have same-layer crossings in locally congested areas. These need guaranteed resolution.

**Solution:** Post-routing CBS (Conflict-Based Search) repair pass:

1. **Conflict detection:** Scan all routed trace segments. For each pair of segments on the same layer that cross (segment intersection test), record the conflict as `(net_A, net_B, crossing_cell, layer)`.

2. **Conflict resolution (CBS high-level):** For each conflict:
   a. Try re-routing net_A with the crossing cell blocked (add to A*'s blocked set). Use direction fallback (forward + reverse).
   b. If net_A can't reroute: try re-routing net_B with the crossing cell blocked.
   c. If neither can reroute: try re-routing net_A via the other layer (force via transition near the crossing).
   d. If all fail: mark as unresolvable (should not happen with H/V enforcement).

3. **Iteration:** After resolving one conflict, re-scan for new conflicts (resolving one may create another). Cap at 50 iterations.

4. **Guarantee:** With H/V layer enforcement (Phase 1), the only same-layer crossings are between traces going in the same direction. These can ALWAYS be resolved by routing one of them on the other layer via two vias — which Phase 1's cost model already prefers.

**Files:** New file `crates/router/src/cbs_repair.rs`

**Changes:**
- Add `struct Conflict { net_a: usize, net_b: usize, cell: u32, layer: u8 }`
- Add `detect_conflicts()` that scans all trace segments for same-layer crossings
- Add `resolve_conflict()` that reroutes one net with the crossing cell blocked
- Add `cbs_repair_pass()` that iterates conflict detection + resolution
- Call `cbs_repair_pass()` at the end of `route_design_grid()` after the PathFinder loop

**Expected impact:** Guarantees 0 same-layer crossings. Any remaining crossing from Phases 1-4 is resolved here.

**Test:** Create a test with two forced same-layer crossings. Verify CBS resolves both by layer transitions.

---

## Implementation Order

1. Phase 1 (H/V enforcement) — 20 LOC, immediate 80% short reduction
2. Phase 4 (PathFinder fix) — 30 LOC, fixes convergence/failures
3. Phase 2 (BGA escape ordering) — 150 LOC, eliminates BGA shorts
4. Phase 3 (net ordering) — 300 LOC, reduces remaining crossings
5. Phase 5 (CBS repair) — 200 LOC, guarantees zero crossings

Total: ~700 LOC of new/modified Rust code across 3 new files + 2 modified files.

---

## Files Affected

| File | Action | LOC |
|------|--------|-----|
| `crates/router/src/grid_router.rs` | Modify: direction penalty, PathFinder cost model | ~50 |
| `crates/router/src/bga_fanout.rs` | Modify: crossing-free layer assignment | ~150 |
| `crates/router/src/net_ordering.rs` | **New**: MPS ordering, chip boundary unrolling, Hungarian | ~300 |
| `crates/router/src/cbs_repair.rs` | **New**: conflict detection + resolution | ~200 |
| `crates/router/src/lib.rs` | Add module declarations | ~5 |

---

## Success Metrics

After all 5 phases:
- `shorting_items` in DRC JSON = 0
- `tracks_crossing` in DRC JSON = 0
- Failed nets = 0
- Routing time < 15 seconds
- 88+ tests passing (existing + ~10 new)
- `--skip-route` baseline confirmed at 0 shorts (control)
