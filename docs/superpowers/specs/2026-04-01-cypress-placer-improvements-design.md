# Cypress-Style Placer Improvements

## Goal

Reduce unconnected items from 37 to under 25 by porting two techniques from Cypress (ISPD 2025 Best Paper, NVIDIA) into our analytical placer.

## Background

The placer's HPWL objective compresses the layout around BGAs, leaving no routing channels. RUDY congestion estimation is too coarse for a 4-layer PCB — it uniformly distributes demand across bounding boxes. The Cypress paper showed that net crossings are the right congestion metric for PCBs, and macro halos create routing channels around large components.

Our previous attempts at macro halos failed because we inflated sizes without shifting positions, and used a non-standard gradual deflation approach. Cypress uses fixed halos applied once at initialization.

## Change 1: Fixed Macro Halos

**What:** Inflate BGA/QFN component widths and heights by `2 * halo_mm` at initialization, before the density term is created. Also shift initial positions by `-halo_mm` in each axis so the component center stays at the correct location.

**Where:** `scripts/kicad/placer/analytical.py`, in `__init__()` between component geometry setup and density term creation.

**Config:** `board_config.py` gets `analytical_macro_halo_mm: float = 2.0`. Set to 0 to disable.

**Details:**
- Only inflate components identified as BGA/QFN (the `bga_indices` list, currently 3 components: U5, U6, X2)
- The density term sees inflated sizes → pushes neighbors away
- Legalization uses real sizes (the inflation is only in the density term's width/height tensors)
- The position shift ensures the inflated component is centered on the real position, not offset

**Why fixed not gradual:** Cypress ships fixed halos. Our gradual approach caused the density solver to never converge because the target kept changing. Fixed halos give the solver a stable optimization landscape.

**Fallback:** If 2mm causes legalization failures (as 3mm and 1.5mm did previously), reduce to 1mm. The position shift (which we didn't do before) may be the key difference.

## Change 2: Net Crossing Penalty

**What:** A differentiable loss term that penalizes nets whose source-sink segments cross. Replaces RUDY congestion modulation as the routability signal in the placement objective.

**Where:** New file `scripts/kicad/placer/net_crossing.py` + integration in `analytical.py`'s optimization loop.

**Algorithm (from Cypress C++ source, ported to pure Python/PyTorch):**

1. Decompose each net into source-sink pin pairs. Source = first pin, sinks = all other pins. Multi-pin nets produce multiple segments.

2. For each pair of segments (i, j) from different nets:
   - Compute parametric intersection (t, u) using line-line intersection formula
   - Apply bell function: `crossing = bell(t - 0.5) * bell(u - 0.5)`
   - Bell function: smooth bump that's 1.0 at center, 0.0 outside [-0.5, 0.5]
     ```
     bell(x) = 1 - λx² if |x| ≤ 0.5
             = μ(σ - |x|)² if 0.5 < |x| ≤ 1
             = 0 otherwise
     ```
   - Default parameters from Cypress: λ=2, μ=2, σ=1

3. Sum all crossings → `loss_xing`

4. Gradient is analytical (bell function derivative is piecewise polynomial), computed inline.

**Integration:**
```python
total_loss = loss_wl + w_dn * loss_dn + w_nr * loss_nr + w_xing * loss_xing
```

**Weight schedule:** `w_xing = 0` until overflow < 0.25, then ramps linearly to `w_xing_max` over 500 iterations. This prevents the crossing penalty from fighting density spreading during early iterations.

**Config:** `board_config.py` gets `analytical_net_crossing_weight: float = 1.0` and `analytical_net_crossing_overflow_threshold: float = 0.25`.

**Performance:** 78 components, ~180 nets, ~300 source-sink segments → ~45K segment pairs. Each pair is a few arithmetic ops. At ~1ms per iteration on CPU, negligible compared to the FFT density solve.

## What Gets Removed

- RUDY congestion modulation of density target (lines 421-430 in analytical.py). The `_rudy` estimator and `_compute_net_bboxes` are removed.
- BGA escape corridor soft exclusions (lines 253-262). Replaced by the macro halo which achieves the same goal more directly.

## What Stays

- HPWL (log-sum-exp wirelength) — unchanged
- DCT density penalty — unchanged except it sees inflated BGA sizes
- Near-constraint penalty — unchanged
- BGA escape penalty term — unchanged (penalizes components inside BGA radius)

## Files Changed

- `scripts/kicad/placer/analytical.py` — macro halos in __init__, net crossing in loop, remove RUDY
- `scripts/kicad/placer/net_crossing.py` — new file, NetCrossing module
- `scripts/kicad/board_config.py` — new config fields
- `scripts/kicad/placer/congestion.py` — remove RUDYEstimator (dead code after RUDY removal)

## Testing

Run the full pipeline (`mise run kicad:gen && mise run kicad:layout && mise run kicad:route:auto`) 3 times before and after. Compare median unconnected count. Target: median ≤ 25 (from current median ~38).

Also verify: 0 shorts maintained, legalization succeeds (zero overlaps), placement time < 60s.

## Success Criteria

- 0 shorts
- Median unconnected ≤ 25 across 3 runs
- Legalization: zero overlaps
- No regression in routing step success rates

## References

- Cypress source: github.com/NVlabs/Cypress (Apache 2.0)
- Net crossing: `dreamplace/ops/net_crossing/src/net_crossing.cpp`
- Macro halo: `dreamplace/PlaceDB.py` lines 836-856
- Paper: "Cypress: A GPU-Accelerated PCB Placer" (ISPD 2025)
