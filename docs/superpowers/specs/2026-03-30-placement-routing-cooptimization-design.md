# Placement-Routing Co-Optimization — Design Spec

**Date:** 2026-03-30
**Status:** Approved
**Goal:** Reduce DRC violations from 327 to <10 non-BGA shorts, 0 non-BGA unconnected, all signal nets connected.

## Problem Statement

The current PCB pipeline is single-pass: place → fanout → route → DRC. Each step optimizes locally and creates constraints the next step can't undo. The router doesn't know where zone copper will form. The placer doesn't know which nets will fail routing. The fanout doesn't coordinate with placement. This produces 71 shorts, 71 unconnected items, and 327 total DRC violations.

The fix is a tight feedback loop: place → route → measure failures → feed back into placement → re-place → re-route. Two or three rounds is usually enough to converge.

## Architecture

```
iterate.py (orchestrator)
  │
  for round in range(max_rounds=5):
  │   ├── layout_board.py place(feedback)     # analytical Nesterov + zone/fanout awareness
  │   ├── kicad:route:auto                    # 6-step routing pipeline
  │   ├── kicad-cli pcb drc --refill-zones    # evaluate
  │   ├── violations = parse_drc()
  │   ├── if violations >= best: break        # convergence check
  │   └── feedback = extract_feedback()       # write /tmp/routing_feedback.json
  │
  └── output: best round's kvm-carrier-routed.kicad_pcb
```

Each tool (placer, router, DRC) remains independent. The iteration script passes feedback between them via a JSON file at `/tmp/routing_feedback.json`.

## Change 1: Board Widening (110 → 120mm)

**File:** `board_config.py`
**Change:** `width: 110 → 120`

The J1/J2 module header corridor widens from 25mm to 35mm. All downstream geometry recalculates automatically:
- Placement regions stretch proportionally (zone hints use relative positioning)
- Module headers shift with board edges (J1/J2 right edge, J3/J4 left edge)
- Edge connectors reposition (J9 ETH at flush-right shifts right 10mm)
- Board outline, zones, silkscreen, cartouche all derive from `cfg.width`

No code changes beyond the one config value.

## Change 2: GPU Acceleration

**File:** `placer/analytical.py`

Add device selection at init:
```python
self.device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
```

Move all tensors to device at creation: positions, velocities, pin indices, pad offsets, density grid, DCT eigenvalues, RUDY grid. Move results back to CPU at end of `place()` for kipy IPC.

All PyTorch ops (DCT via `torch.fft.dctn`, LSE via `torch.logsumexp`, tensor math) already support CUDA. No custom kernels needed. Falls back to CPU transparently.

Use `torch.cuda.synchronize()` before timing measurements to get accurate GPU compute times.

Expected: 5000 iterations from ~10s (CPU) to <1s (GPU). Routing (45s/round) dominates the iteration loop, not placement.

## Change 3: Zone Supply Reduction in RUDY

**File:** `placer/congestion.py`

Precompute a per-bin supply reduction mask from zone-connected pad positions. Zone copper between pads reduces available routing channels.

```python
# In RUDYEstimator.__init__():
self.zone_supply_mask = precompute_zone_supply_reduction(zone_pads, grid)

# In update() every 50 iters:
supply = base_supply * self.zone_supply_mask  # element-wise, precomputed
demand = compute_demand(positions, netlist)    # recomputed each update
congestion = demand / supply
```

Computed once at initialization — zone pads are on fixed components (connectors, through-hole) and don't move during placement.

**Zone pad identification:** Same power net exclusion list used by `netlist.py` (GND, +3V3, +1V2, +1V8, +2V5, +5V, HDMI_5V). Filtered from `pcb_data.pads_by_net`.

**Supply reduction model:** Each zone-connected pad with area A and clearance C effectively blocks a circle of radius `sqrt(A)/2 + C` of routing space. Per-bin, sum the blocked area and compute:
```python
zone_fill_fraction = total_blocked_area / bin_area
bin_supply_mask[y, x] = 1.0 - zone_fill_fraction * zone_clearance_factor
```

Where `zone_clearance_factor = 2.0` (each mm^2 of zone pad blocks ~2mm^2 of routing space due to clearance halo). Clamp to `[0.1, 1.0]` — never fully zero (some routing is always possible with vias).

## Change 4: Fanout-Aware Placement

**File:** `placer/bga.py`

Replace the unused annular keep-out penalty with escape corridor soft exclusions.

**Corridor computation:** For each BGA pad on U5, determine its escape direction (up/down/left/right) using the same assignment logic as `bga_fanout.py` (vertical primary with rebalancing). Each escape route needs a corridor:
- Start: pad position
- Direction: escape direction
- Length: `exit_margin + jog_length` (~1mm)
- Width: `track_width + 2 * clearance` (~0.5mm)

**Soft exclusion:** Set `rho_target *= 0.2` in density bins overlapping escape corridors. This strongly discourages component placement in escape paths while allowing it if there's genuinely nowhere else.

**Scope:** Only U5 (the only BGA). Escape directions are deterministic from BGA grid geometry and `--primary-escape vertical`. Computed once at `AnalyticalPlacer.__init__()`.

The escape direction assignment logic is replicated from `bga_fanout.py`'s `assign_pair_escapes()` — not a full fanout run, just the direction vectors. This avoids coupling the placer to the fanout tool at runtime.

## Change 5: Routing Feedback Extraction

**File:** `scripts/kicad/iterate.py` (feedback extraction) + `placer/analytical.py` (feedback consumption)

Three feedback signals, written to `/tmp/routing_feedback.json` after each DRC evaluation:

### 5a. Failed Net Weights

For every net with an unconnected pad or a short, record the net name. The placer multiplies that net's HPWL weight by 3x on the next round, pulling its components closer.

```json
{
  "failed_net_weights": {"CSI_D0P": 3.0, "DDC_SDA": 3.0, ...}
}
```

**Capping:** If a net failed in the previous round too, its weight is `min(previous * 3.0, 5.0)`. A net failing twice is constrained by geometry (BGA escape, long path), not component distance. Over-weighting it distorts the entire placement.

**Implementation:** `wl.py` gets a `net_weights` tensor (default 1.0) multiplied into the per-net LSE loss before summation. The feedback loader in `analytical.py` populates this tensor from the JSON.

### 5b. Congestion Heatmap

Build a per-bin congestion map (same grid as RUDY) from actual routing failures. Parse `failed_multipoint` pad positions from the router's JSON_SUMMARY, map to density grid bins.

```json
{
  "congestion_bins": [[x_bin, y_bin, severity], ...],
  "bin_size_mm": 1.0
}
```

Fed into `DensityFieldPenalty.modulate_target()` — same interface already used by RUDY, now with ground-truth routing data blended with RUDY estimates.

### 5c. Zone-Pad Conflict Soft Exclusions

From DRC shorts, extract positions where signal traces short to zone copper. These become soft exclusions in the density field: `rho_target *= 0.3` in a Gaussian with 3-5mm radius around each conflict point.

```json
{
  "zone_conflicts": [[x_mm, y_mm, radius_mm], ...]
}
```

**Implementation:** New method `DensityFieldPenalty.add_soft_exclusions(conflicts)` applies Gaussian ρ_target reduction. Unlike the hard exclusions (which zero the target), soft exclusions make those bins less attractive while still allowing placement.

The radius is 3-5mm (not 1mm) — large enough to actually redirect routing, not just push the trace 1mm sideways into an adjacent conflict.

## Change 6: Placement-Routing Iteration Loop

**File:** `scripts/kicad/iterate.py` (new, ~100 lines)

Thin orchestrator that runs the placement-routing loop:

```python
best_violations = float('inf')
best_round = 0
feedback = None

for round_num in range(max_rounds):  # max_rounds = 5
    # Place (with feedback from previous round)
    run_placement(feedback)

    # Route (full 6-step pipeline)
    run_routing()

    # Evaluate
    violations = run_drc()

    # Convergence check
    if violations >= best_violations:
        # No improvement — restore previous round's result
        restore_best_round(best_round)
        break

    best_violations = violations
    best_round = round_num
    save_round_snapshot(round_num)

    # Extract feedback for next round
    feedback = extract_feedback(drc_results, previous_feedback)
```

**Round snapshots:** Each round's placed board and routed board are saved as `kvm-carrier-round-N.kicad_pcb`. The best round's output becomes the final `kvm-carrier-routed.kicad_pcb`.

**Feedback accumulation:** `extract_feedback()` receives the previous round's feedback to implement the net weight capping (3x per round, 5x max).

**`mise.toml` integration:** New task `kicad:build` calls `iterate.py`. The existing `kicad:route:auto` remains for single-pass routing when iteration isn't needed.

## Dependency Order

```
Change 1 (board widening)     — standalone, no code deps
Change 2 (GPU)                — standalone, no code deps
Change 3 (zone RUDY)          — needs zone pad data from netlist extraction
Change 4 (fanout corridors)   — needs escape direction logic from bga_fanout
Change 5 (feedback extraction)— needs DRC parsing + placer feedback interface
Change 6 (iteration loop)     — depends on all of 1-5
```

Changes 1-4 are independently testable: run single-pass placement and check if placement quality improves (fewer overlaps, better HPWL, components out of escape corridors). Change 5 needs a routing pass to produce feedback. Change 6 ties everything together.

## Success Criteria

- <10 shorts total (all in BGA area — irreducible at 0.3mm via / 0.5mm pitch)
- <10 unconnected items (all GND/+3V3 BGA pads that zones can't reach)
- All signal nets connected (CSI_D0, DDC_SDA, HDMID0N, AVDD33_FILT — currently failing)
- Pipeline converges in 2-3 rounds (max 5)
- Total iteration time <5min (placement <5s/round on GPU, routing ~45s/round, DRC ~10s/round)

## Non-Goals

- Zero BGA fanout shorts (requires via-in-pad or microvia geometry change)
- Cosmetic DRC violations (silk, text, solder mask, lib mismatch)
- Length matching optimization (CSI_D0 13.8mm mismatch accepted, Ethernet 2.2mm accepted)
- Timing-driven placement (no clock tree, no setup/hold constraints)
