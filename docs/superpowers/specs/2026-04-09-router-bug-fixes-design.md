# Router Bug Fixes — Design Spec

**Date:** 2026-04-09
**Author:** Josh + Claude
**Status:** Draft for review
**Follows from:** `2026-04-09-3d-vg-router-design.md` (the original refactor)

## Problem

After the 3D VG router refactor landed, the production pipeline produces **42 shorts / 56 unconnected / 0 dangling tracks / 0 dangling vias** against the plan's target of **0 shorts / 0 dangling / ≤5 unconnected**. The refactor's primary goal (eliminating dangling items) succeeded, but shorts and unconnected counts moved in the wrong direction.

Five research agents traced these failures to eight independent root causes, ranked by evidence:

| # | Bug | Impact | Source |
|---|---|---|---|
| B1 | `inject_endpoint_pad_escape` Mechanism B adds edges without visibility check | ~40 shorts (ALL in BGA area, tracks ≤2mm = ESCAPE_RADIUS) | `router.rs:254-325`, commit `4bff0b2` |
| B2 | Non-plane power nets (+5V, +1V2, +1V8, +2V5) silently dropped | 32 unconnected | `fast_loop.py:183-187` re-keys to `__pad_obstacle__`; `router.rs:856-859` hardcodes exclusion |
| B3 | `config.layer_prefs` parsed but never read | Diff pairs land on wrong layers, ~10 unconnected | `router.rs:45` (declared), `bin/route.rs:120-195` (parsed), nowhere else |
| B4 | VG corner nodes intrude into neighbor pads at 0.5mm BGA pitch | Residual shorts after B1 fix | `vg_3d.rs::build_vg_nodes` — corners at `pad_center ± 0.40mm` overlap neighbor pads at 0.5mm pitch |
| B5 | Power via placement fails in dense BGAs (4 radii × 12 angles, no fallback) | 22 GND/+3V3 unconnected | `power_vias.rs:20-91` |
| B6 | Rust `HashMap::iter()` non-determinism | Trace counts vary 233/255/277 across runs; ±5 shorts noise | `router.rs:864` and similar |
| B7 | Router reports "0 failed nets" while DRC sees 42 shorts | Iteration loop has no signal to negotiate on | `route_all_nets_3d` returns success without self-DRC |
| B8 | Single-pass routing; no negotiation iteration | Last ~5 shorts can't be resolved without rip-up-reroute | `route_all_nets_3d` lacks outer iteration loop |

**Architecturally correct fix for B1:** The real issue is not just "Mechanism B skips visibility check" — it's that our BGA escape strategy was never physically sound. At 0.5mm BGA pitch, via-in-pad requires a true microvia (0.25mm pad / 0.15mm drill / 0.09mm clearance) which isn't in our padstack catalog. The current `blind_f_in1` (0.30mm pad) collides with neighbors. Without a valid in-pad via, Mechanism B's 2mm lateral "spray" was the only way endpoints escaped dense BGAs, and it created shorts because it bypassed visibility checks.

The fix is to add the microvia padstack AND revive a slim BGA fanout pre-pass (replacing the 1160 LOC `bga_fanout.rs` deleted in Phase 7.2 of the original refactor with ~200 LOC of focused logic).

## Goal

Take the production pipeline from **42 shorts / 56 unconnected** to **0 shorts / 0 unconnected** while preserving the gains of the original refactor (0 dangling, 104 unit tests, real_board 40/40).

**Acceptance metrics (3-run median via `fast_loop.py --rounds 1`):**
- 0 shorts
- 0 unconnected items
- 0 dangling_tracks
- 0 dangling_vias
- `cargo test --workspace` clean
- `real_board_test` still 40/40
- Routing runtime ≤ 30 seconds

## Scope decisions

| # | Decision | Choice |
|---|---|---|
| 1 | Target | Zero shorts + zero unconnected |
| 2 | Sequencing | Quick wins first, measure, negotiation only if still needed |
| 3 | Determinism | Rust HashMap fix only (Python placer determinism deferred to Rust port) |
| 4 | Phase 1 scope | Full: microvia padstack + BGA fanout pre-pass + visibility fix (not split) |
| 5 | Per-net-class clearance | Update KiCad DRC to allow 0.09mm clearance for BGA escape net class |
| 6 | BGA fanout style | New ~200 LOC focused pre-pass in `router.rs`, not reviving deleted `bga_fanout.rs` |

## Architecture

Seven phases, each bisectable and committed independently. A measurement gate after Phase 5 decides whether Phase 6 (negotiation) is needed.

```
Phase 0: Determinism fixes (Rust HashMap)       ~15 LOC  [enables measurement]
   ↓
Phase 1: BGA fanout + microvia + visibility     ~350 LOC [THE BIG FIX]
   ↓   Fixes B1 + B4 via architecturally sound BGA escape.
   ↓
Phase 2: Power nets as routable                 ~30 LOC  [fixes B2]
   ↓   Kills 32 unconnected.
   ↓
Phase 3: layer_prefs wiring                     ~100 LOC [fixes B3]
   ↓   Kills ~10 unconnected, diff pairs on correct layers.
   ↓
Phase 4: VG corner intrusion filter             ~30 LOC  [fixes B4 residual]
   ↓   Filter out corners inside foreign obstacles.
   ↓
Phase 5: Power via dense-BGA fallback           ~60 LOC  [fixes B5]
   ↓   Kills 22 GND/+3V3 unconnected.
   ↓
MEASURE (3 runs, median) → if 0/0, skip to Phase 7
   ↓
Phase 6: Self-DRC + Pathfinder negotiation      ~350 LOC [fixes B7 + B8]
   ↓   Only if Phases 0-5 don't hit zero-zero.
   ↓
Phase 7: Final acceptance + memory updates      ~20 LOC
```

**Why this order:**
- Phase 0 first — determinism enables per-phase attribution of impact
- Phase 1 first among fixes — it targets the largest single failure mode (40 shorts) and its correctness is architecturally required (via-in-pad physics)
- Phases 2-5 are independent and order-insensitive; listed roughly by impact
- Phase 6 is only built if measurement shows it's needed; it's 60% of the total LOC for the final ~5 shorts

## Phase 0: Determinism (Rust HashMap fixes)

**Problem:** Research 3 found that the production pipeline has `HashMap::iter()` in several places whose iteration order affects net-processing order. Because the router's output depends on which nets are routed first (earlier nets commit obstacles for later ones), trace counts vary 233/255/277 across identical-input runs. This noise masks which bug fixes help.

**Fix:** Wherever the router enumerates nets or pads from a `HashMap`, collect into a `Vec` and sort by key before iterating. Concrete sites to fix (from grep `pad_positions\|HashMap::iter\|pad_pos`):
- `router.rs:864` — main net iteration loop in `route_all_nets_3d`
- `bin/route.rs` pad position loader
- `router.rs::detect_bga_pad_nets` — iteration over components
- Any other `HashMap<String, T>` → `Vec` iteration in the routing path

**Pattern:**
```rust
// Before
for (net_name, pads) in &pad_positions { ... }

// After
let mut ordered: Vec<_> = pad_positions.iter().collect();
ordered.sort_by(|a, b| a.0.cmp(b.0));
for (net_name, pads) in ordered { ... }
```

**Validation:** Run pipeline 3 times. Assert identical trace/via counts (modulo placer non-determinism which we accept as a ±2 residual). If trace counts still vary, find more HashMap iteration sites.

**Expected outcome:** Router output reproducible given identical inputs. Placer still has ±2-3 shorts variance from CUDA ops, but much smaller than current ±5.

## Phase 1: BGA fanout + microvia + visibility fix (the big fix)

**Problem:** Three interlocking bugs make BGA escape broken:
1. Our padstack catalog has no true microvia — the smallest is `blind_f_in1` (0.30mm pad) which doesn't fit at 0.5mm BGA pitch
2. Mechanism B of `inject_endpoint_pad_escape` (commit `4bff0b2`) adds edges from BGA pads to all nodes within 2mm WITHOUT visibility checks — because Mechanism A (via drops at pad position) fails with current padstacks, Mechanism B was the only way to escape, and it creates shorts
3. The deleted `bga_fanout.rs` (Phase 7.2) implemented a 2-coloring dog-bone escape but was replaced with "padstack discount" which was architecturally undercooked

**Fix (three parts committed together):**

### Part A: BGA microvia padstack + net-class clearance

Add to `geometry.rs::Stackup::default_4layer`:
```rust
ViaPadstack {
    from_layer: 0, to_layer: 1,
    pad_diameter: 0.25,
    drill: 0.15,
    clearance: 0.09,
},
```

This padstack mathematically fits at 0.5mm BGA pitch:
- via keepout = 0.125 + 0.09 = 0.215mm
- neighbor ball (0.30mm pad) keepout = 0.15 + 0.09 = 0.24mm
- pitch 0.5mm → gap = 0.5 - 0.215 - 0.24 = **+0.045mm** ✓

Update KiCad DRC via a new `BGA_ESCAPE` net class with 0.09mm clearance. Mechanism:
1. Add `[[net_classes.bga_escape]]` section to `hardware/constraints.toml` with `clearance = 0.09, nets = [<list from fanout>]`
2. Extend `designgraph` board export to write this net class into the `.kicad_pcb` so `kicad-cli drc` respects it
3. Verify via manual test: place a 0.25mm microvia manually at a BGA ball position, run DRC, confirm no clearance violation

### Part B: Dedicated BGA fanout pre-pass

New function `bga_fanout_pass(design, config) -> BgaFanoutResult` in `router.rs` (~200-250 LOC). NOT a separate module — coupled to `route_all_nets_3d` types.

Inputs:
- `bga_pad_nets: HashSet<String>` (already detected in `bin/route.rs`)
- `pad_positions: HashMap<String, Vec<PadInfo>>`
- Obstacles so far
- Stackup with microvia padstack

Output:
- `Vec<BgaEscape { net_name, pad_position, escape_position, trace_segment, via }>`

Algorithm per BGA component:
1. Group its pads by (row, column) based on position clustering (BGAs are grids)
2. For each signal pad (skip GND/power — they get via-in-pad directly):
   - Compute 2-coloring: alternate pads go N/S or E/W based on row+col parity
   - Compute escape point: `pad_center + direction * fanout_distance` where `fanout_distance = 0.4mm`
   - Validate escape: `obstacles.via_fits_at(escape_point, &microvia_padstack, Some(net_name))`
   - If valid: emit fanout trace (pad → escape_point on F.Cu, with `bga_escape` net class for tight clearance) + via at escape_point (F.Cu → In1.Cu using microvia)
   - Record the escape_point on In1.Cu as the "effective source" for this net in `route_all_nets_3d`
3. For GND pads: drop via-in-pad directly (no lateral stub needed) → F.Cu pad connects to In2.Cu GND plane via the microvia
4. For non-GND power pads: similar, use In3.Cu for +3V3; defer other power nets to Phase 2 signal routing

The pre-pass runs at the start of `route_design_v2_with_debug`, before the main signal routing loop. Its output vias and traces become obstacles for subsequent nets.

### Part C: Fix Mechanism B visibility (safety net)

For non-BGA endpoints that still need lateral escape (small 0603 caps near connectors, discrete IC pins in tight clusters), keep Mechanism B but add the visibility check:

```rust
// In inject_endpoint_pad_escape, Mechanism B:
for (other_idx, other_pos) in graph.nodes.iter().enumerate() {
    if other_idx == endpoint as usize { continue; }
    let dist = euclidean(ep_pos, *other_pos);
    if dist > ESCAPE_RADIUS_MM || dist < 1e-6 { continue; }

    // NEW: visibility check with net-aware filter
    if obstacles.blocks_segment_on_layer(
        ep_pos.x, ep_pos.y, other_pos.x, other_pos.y,
        layer, Some(net_name),
    ) {
        continue;  // crosses a foreign obstacle, skip
    }

    add_edge(endpoint, other_idx as u32, layer, cost);
}
```

BGA pads that now go through the fanout pre-pass don't rely on Mechanism B anymore — they start from an inner-layer escape point with plenty of free space.

**Expected outcome:**
- ~40 shorts eliminated (Mechanism B spray gone + BGA escape now valid dog-bone)
- No regression on real_board test (strictly more correct)
- 2-3 subtle shorts may remain from Phase 4 corner intrusion or Phase 5 power via congestion

## Phase 2: Power nets as routable (B2)

**Problem:** All 32/56 power-net unconnected items come from +5V/+1V2/+1V8/+2V5 being silently treated as pure obstacles by both Python and Rust.

**Python fix (`scripts/kicad/fast_loop.py`):**

Lines 183-187 currently re-key ALL nets in `net_classes.power` to `__pad_obstacle__*`. Change this to only re-key nets that have a plane layer assignment in `design.board.stackup`:

```python
# Read stackup, find plane layers, extract plane net names
stackup = design["board"].get("stackup", [])
plane_nets = set()
for entry in stackup:
    if ":" in entry:
        layer, net = entry.split(":", 1)
        plane_nets.add(net.strip())
# plane_nets now = {"GND", "+3V3"}

# Re-key ONLY plane nets to __pad_obstacle__
for net_name in list(pad_positions.keys()):
    if net_name in plane_nets:
        pad_positions[f"__pad_obstacle__{net_name}"] = pad_positions.pop(net_name)
```

Non-plane power nets stay as regular entries in `pad_positions` and get routed by the 3D router.

**Rust fix (`router.rs`):**

Delete the hardcoded `power_nets` HashSet at `router.rs:856-859`. Replace with dynamic lookup against `plane_map` (already built in Phase 7.3):

```rust
// Before
let power_nets: HashSet<&str> = ["GND", "+3V3", "+5V", "+1V2", "+1V8", "+2V5"]
    .iter().copied().collect();
if power_nets.contains(net_name.as_str()) { continue; }

// After
if plane_map.contains_key(net_name) { continue; }  // only plane-backed nets are skipped
```

**Wider trace for power nets:** Add a config knob `power_trace_width: f64` (default 0.30mm, vs 0.20mm for signals). In `route_all_nets_3d`, when routing a net that's in `net_classes.power`, use this wider width. Affects trace cost marginally but gives better power integrity.

**Expected outcome:** +5V/+1V2/+1V8/+2V5 all routed as signals. 32 unconnected → 0 for these nets. Potential new concern: wide power traces crossing signal routes may create new shorts — mitigated by Phase 6 negotiation if it matters.

## Phase 3: layer_prefs wiring (B3)

**Problem:** `config.layer_prefs` is declared and parsed but never consumed. 9 diff pairs on this board should land on their declared layers (HDMI F.Cu/In1.Cu broadside, CSI In4.Cu/B.Cu broadside, DDC/I2C F.Cu/In1.Cu broadside). All currently land on wrong layers per research 5's table.

**Fix in `route_one_net_3d`:**

Add an optional `preferred_layer: Option<u8>` parameter:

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

Logic:
1. If `preferred_layer.is_some()` AND `src_pad.2 == LAYER_ALL (255)` (PTH), force src_layer to `preferred_layer` instead of iterating all 4
2. Same for tgt_pad
3. If the pad has a specific layer that differs from `preferred_layer` (e.g., an F.Cu SMT pad but preferred In1.Cu for broadside N), use `inject_endpoint_pad_escape` Mechanism A to add a phantom via edge pad_layer → preferred_layer at the endpoint, then search from `(node, preferred_layer)` as the effective start
4. Add a cost penalty for off-preferred-layer routing: in the A* cost, multiply edge cost by 1.2 when `layer != preferred_layer`. Router still can leave the preferred layer if it's blocked.

**Caller update in `route_all_nets_3d`:**

```rust
let preferred = config.layer_prefs.as_ref()
    .and_then(|m| m.get(net_name).copied());
route_one_net_3d(net_name, src, tgt, &obstacles, stackup, cost_model, width, 0.05, preferred)
```

**Expected outcome:** Diff pair N nets like HDMID0N now pin to In1.Cu (empty layer with 595 visible edges in diagnostic output). ~10 unconnected items drop. Signal integrity improved (broadside impedance matches stackup design).

## Phase 4: VG corner intrusion filter (B4)

**Problem:** `vg_3d.rs::build_vg_nodes` places corner nodes at `pad_center ± (half_pad + inflate + corner_inflate) = ±0.40mm`. At 0.5mm BGA pitch, the neighbor pad extends 0.15mm out from its center toward this pad → intrusion of 0.40 - (0.5 - 0.15) = **0.05mm INSIDE neighbor pad body**. Corners so placed are invalid anchors — any edge through them crosses neighbor copper.

**Fix in `vg_3d.rs::build_vg_nodes`:**

After generating each candidate corner, filter out corners inside any obstacle:

```rust
for c in corners {
    let key = q(c);
    if !seen.insert(key) { continue; }
    if point_inside_any_obstacle(c, obstacles) { continue; }  // NEW
    nodes.push(c);
}
```

`point_inside_any_obstacle` already exists in `vg_3d.rs` (used by the Halton sampler). Reuse.

**Expected outcome:** 5-10 residual BGA-area shorts drop. Very cheap fix.

## Phase 5: Power via dense-BGA fallback (B5)

**Problem:** `power_vias.rs::place_power_vias` tries 4 radii × 12 angles = 48 positions. In dense BGAs (0.4-0.5mm pitch), none fit. 22 GND/+3V3 unconnected items are on BGA pads.

**Fix in `power_vias.rs`:**

1. **Try via-in-pad first** using the Phase 1 microvia padstack. At 0.5mm pitch, microvia fits in-pad (verified mathematically in Phase 1). Most BGA GND pads handled this way.
2. **Expand radial fallback** to 8 radii × 24 angles = 192 positions if in-pad fails
3. **Try smallest-first padstack order**: iterate padstacks from smallest keepout to largest, use first that fits
4. **Add diagnostic log** when all positions fail for a pad — helps future debugging

**Expected outcome:** 22 GND/+3V3 unconnected → 0. Combined with Phase 2, all power nets fully connected.

## Measurement gate

After Phase 5 commits, run:

```bash
for i in 1 2 3; do
    scripts/kicad/.venv/bin/python scripts/kicad/fast_loop.py --rounds 1 2>&1 > /tmp/fix_phase5_run${i}.log
done
# Compute median shorts and unconnected across the 3 runs
```

Decision:
- **Median = 0/0:** skip Phase 6, go to Phase 7 acceptance
- **Median > 0/0:** implement Phase 6 (negotiation iteration)
- **Median much worse than starting (e.g., >50 shorts):** stop and investigate regression before Phase 6

## Phase 6: Self-DRC + Pathfinder negotiation (conditional)

**Only built if the measurement gate shows residual shorts.**

### Part A: Router self-DRC

In `route_all_nets_3d`, after all routing completes, run a geometric self-check:
- For each pair of (trace, trace), (trace, via), (via, via) from different nets, compute actual Euclidean distance
- If distance < clearance, record as a short in the `failed` list
- The returned `RoutingResult.failed` now accurately reflects DRC shorts, not just "A* returned None"

This surfaces the previously-hidden shorts to the iteration loop.

### Part B: Pathfinder negotiated congestion

Per research 2's concrete outline (Pathfinder / VPR-style):

1. **Congestion struct** (`router.rs` or new `congestion.rs`):
```rust
pub struct Congestion {
    /// Per-cell occupancy count across all nets routed so far
    occupancy: HashMap<(u8, i16, i16), u16>,  // (layer, grid_x, grid_y) → count
    /// Monotonically accumulating historical congestion
    history: HashMap<(u8, i16, i16), f64>,
    cell_size: f64,  // ~0.4mm
}

impl Congestion {
    pub fn charge(&mut self, route: &Route3D);
    pub fn discharge(&mut self, route: &Route3D);
    pub fn overuse(&self, cell: (u8, i16, i16)) -> u16;
    pub fn cost_at(&self, pos: Point, layer: u8, p_fac: f64) -> f64;
}
```

2. **Hard vs soft obstacles** (`obstacles.rs`):
   - Pads, board outline, keepouts, copper pours = **hard** (always infinite cost)
   - Committed traces and vias = **soft** (contribute to `Congestion.occupancy`, not to hard obstacles)

3. **A* edge cost extension** (`astar_3d.rs`):
```rust
let base_edge_cost = octilinear_length * layer_trace_cost[layer];
let mid = midpoint(a, b);
let cell = congestion.cell_of(mid, layer);
let soft_penalty = (congestion.history_at(cell) + p_fac * congestion.overuse(cell) as f64) * octilinear_length;
let total_cost = base_edge_cost + bend_penalty + soft_penalty;
```

The `p_fac` (present congestion factor) grows each pass. The `history` term accumulates across passes.

4. **Rip-up loop** in `route_all_nets_3d`:
```rust
let mut congestion = Congestion::new(0.4);
let mut p_fac = 0.5;
let mut routes: HashMap<String, Route3D> = HashMap::new();
let mut vias: HashMap<String, Vec<Via>> = HashMap::new();
const HIST_FAC: f64 = 0.5;
const MAX_PASSES: usize = 30;

for pass in 0..MAX_PASSES {
    let mut any_overuse = false;

    for (net_name, pins) in &sorted_nets {
        // Rip up old route
        if let Some(old) = routes.remove(net_name) {
            congestion.discharge(&old);
        }
        if let Some(old_vias) = vias.remove(net_name) {
            // discharge vias too
        }

        // Reroute
        if let Some((route, route_vias)) = route_one_net_3d_with_congestion(
            net_name, .., &congestion, p_fac
        ) {
            congestion.charge(&route);
            routes.insert(net_name.clone(), route);
            vias.insert(net_name.clone(), route_vias);
        }
    }

    // Update history on overused cells
    for (cell, overuse) in congestion.overused_cells() {
        *congestion.history.entry(cell).or_insert(0.0) += HIST_FAC * overuse as f64;
        any_overuse = true;
    }

    if !any_overuse {
        eprintln!("Converged at pass {}", pass);
        break;
    }

    p_fac *= cost_model.negotiation_multiplier;  // 1.5
}
```

5. **Convergence criteria** (FreeRouting-style):
   - Exit if no overuse → clean routing
   - Exit if no improvement (measured by overuse count) for 4 consecutive passes
   - Exit at MAX_PASSES = 30

**Expected outcome:** Last 5 shorts eliminated within 10-20 passes. Routing runtime goes from ~10s to ~100-200s per pipeline invocation (tradeoff).

**Risks:**
- Oscillation between corridors — mitigated by monotonic history
- Divergence if `hist_fac` too large — start small, tune if needed
- Runtime explosion if cell grid is wrong size — start at 0.4mm and tune

## Phase 7: Final acceptance

1. Run pipeline 3 times, compute median
2. Assert: 0 shorts, 0 unconnected, 0 dangling_tracks, 0 dangling_vias
3. Assert: `cargo test --workspace` clean
4. Assert: `real_board_test` 40/40
5. Update `docs/superpowers/plans/2026-04-09-3d-vg-router.md` with "Post-fix state" section
6. Update `project_3d_vg_router.md` memory with final metrics
7. Single acceptance commit with comprehensive message

## Testing strategy

Per-phase:
- Each Rust phase adds unit tests (except Phase 0 which is determinism-only)
- Phase 1 adds BGA fanout tests: valid escape point selection, 2-coloring collision avoidance, microvia clearance check
- Phase 2 adds power-net routing tests: non-plane power nets routed, plane nets still excluded
- Phase 3 adds layer_prefs tests: PTH pin forced to preferred, SMD pad with different preferred gets phantom via
- Phase 4 adds corner filter tests: corners inside foreign obstacles rejected
- Phase 5 adds power via tests: microvia-in-pad at BGA, wider radial search fallback
- Phase 6 adds congestion tests: charge/discharge symmetry, history monotonicity, convergence on a synthetic crowded graph

Full-pipeline after each phase:
- `cargo test --workspace` must pass
- `real_board_test -- --ignored` must pass (≥90% gate; currently 100%)
- `scripts/kicad/fast_loop.py --rounds 1` must run without crash
- DRC metrics recorded for comparison

## Risks

1. **Phase 1 microvia clearance conflicts with general clearance** — KiCad DRC may reject the 0.09mm microvia clearance if the board's general clearance is 0.15mm. Mitigation: net class with override clearance. If KiCad can't be configured this way, fall back to a less-aggressive microvia (0.30mm pad / 0.15mm clearance) and accept fewer BGA escape options.

2. **BGA fanout pre-pass regresses real_board** — the synthetic fixture was generated by the old `bga_fanout.rs` and baked escape vias into its obstacle set. Adding new fanout vias on top may create conflicts. Mitigation: re-dump the fixture after Phase 1.

3. **Phase 2 wider power traces create new shorts** — power routes are fatter and take more board area. Phase 6 negotiation should absorb this, but if Phase 6 isn't needed (Phases 0-5 hit zero-zero), residual shorts from power width become blockers. Mitigation: start power_trace_width at 0.25mm (modest), not 0.40mm.

4. **Phase 3 layer_prefs penalty too soft** — if the 1.2× off-preferred multiplier is too weak, the router still uses the wrong layer when a path is available. Mitigation: tune to 1.5× or 2× if diagnostic shows diff pairs still on wrong layer.

5. **Phase 6 runtime explosion** — if the congestion grid or rip-up loop is inefficient, pipeline runtime goes from 10s to minutes. Mitigation: per-pass runtime budget, early exit on convergence, cell size tuning.

## Out of scope

- Moving the placer to Rust (noted as future work; uses temporary Rust HashMap determinism fix only)
- Broadside diff pair joint routing — Option A (layer_prefs wiring in Phase 3) is sufficient for this board
- HDI / sequential lamination features beyond the single BGA microvia padstack
- Length matching for diff pairs (cosmetic, no DRC impact)
- Full re-implementation of `bga_fanout.rs`'s channel escape — the 200 LOC slim version in Phase 1 is sufficient
- Automated cost model tuning — manual tuning in Phase 9.1 of the original refactor is good enough

## References

- `docs/superpowers/specs/2026-04-09-3d-vg-router-design.md` — original 3D VG router refactor spec
- `docs/superpowers/plans/2026-04-09-3d-vg-router.md` — original refactor plan
- `/tmp/research1_drc_run{1,2,3}.json` — DRC JSON snapshots proving the 42 shorts cluster in the TC358743 BGA area
- `/tmp/research2_negotiation.md` — SOTA rip-up-reroute report (Pathfinder, FreeRouting, etc.)
- `/tmp/research3_feedback.md` — placer-router feedback loop analysis
- `/tmp/research4_power.md` — power net routing failures
- `/tmp/research5_broadside.md` — broadside diff pair options
- Research 1 smoking gun: 42 of 48 short-track lengths ≤2mm = `ESCAPE_RADIUS_MM` in `inject_endpoint_pad_escape`
- Commit `4bff0b2` — the original introduction of the endpoint pad escape (Mechanism A + B)
- Commit `43fe4eb` — deletion of `bga_fanout.rs` (Phase 7.2 of original refactor, reverted architecturally by this spec's Phase 1)
