# Placer V4: GPU-Accelerated Analytical Placement

**Date:** 2026-03-28
**Status:** Design
**Replaces:** Placer V3 (greedy per-group feasible-region search with HPWL scoring)
**Sub-project:** 1 of 2 (Placer V4 + Global Router)

## Problem

The V3 placer scores candidates independently per group and places them sequentially. Placement order determines quality — early groups get good spots, late groups get leftovers. The placer has no congestion awareness, so it produces layouts where components block routing channels (56% route completion). It doesn't optimize rotation and can't reason globally about all components simultaneously.

## Design Goals

- **Global optimization.** All movable component positions optimized simultaneously, not sequentially.
- **Routing-aware.** Congestion estimation during placement prevents unroutable configurations.
- **GPU-accelerated.** Core computation (HPWL, density, congestion) runs on GPU via PyTorch tensors. CPU fallback for machines without GPU.
- **100mm board in 30-60 seconds.** Production-quality placement at interactive speed.
- **Preserve the constraint vocabulary.** Same `constraints.py` API — edge, group, near, module, exclusion. The placer just solves them better.

## Algorithm: Nesterov Gradient Descent on Differentiable Objective

### State

A `(N, 2)` float32 tensor of `(x, y)` positions for all N components. Each component has a `movable` flag — anchored components (edge connectors, module headers, exclusion zones) have fixed positions and receive zero gradients.

Rotations are NOT in the optimization tensor. They are discrete (0°/90°/180°/270°) and handled by an outer search loop.

### Objective

```
L = w_wl * WL(pos)      +  w_dn * DN(pos)      +  w_cg * CG(pos)      +  w_bg * BG(pos)      +  w_nr * NR(pos)
    ─────────────────       ──────────────────      ──────────────────      ──────────────────      ──────────────────
    wirelength (LSE)        density (E-field)       congestion (RUDY*)     BGA escape              near-constraints
```
*RUDY is non-differentiable — it modulates DN spatially rather than contributing its own gradient. See Term 3.

All four terms are PyTorch Modules implementing a common protocol:

```python
class PlacementTerm(Protocol):
    weight: float
    def forward(self, positions: Tensor) -> Tensor:
        """Return scalar loss. Autograd handles gradients."""
        ...
    def report(self) -> dict:
        """Return current value, gradient norm, and term-specific diagnostics."""
        ...
```

### Term 1: Wirelength — Log-Sum-Exp HPWL

For each net with K pins at positions gathered from the component tensor:

```
WL_net = (1/γ) * [log(Σ exp(γ·xᵢ)) + log(Σ exp(-γ·xᵢ))
                 + log(Σ exp(γ·yᵢ)) + log(Σ exp(-γ·yᵢ))]
```

- `γ` (smoothing): starts at `1 / max_board_dim` and increases 2× every `gamma_step` iterations (default 200). All positions in the analytical placer are internally in **microns** (mm × 1000) so the math matches DREAMPlace's validated regime. For a 110mm board: max_board_dim = 110000µm, γ = 9.1e-6, typical net span ~30000µm → γ·span ≈ 0.27 at start (smooth exploration), increasing to ~4.3 after 8 doublings (sharp refinement). Positions are converted mm→µm on entry to the analytical engine and µm→mm on exit.
- Power nets (GND, +3V3, +1V2, +1V8, +2V5, +5V, HDMI_5V) excluded — they connect via copper planes, not traces.
- Pin positions = component position + rotation-dependent pad offset. Pad offsets pre-computed for each rotation assignment and stored as a fixed tensor.

**Implementation:** Pre-build a `net_pin_index` mapping (net → list of (component_idx, pad_dx, pad_dy)). One vectorized forward pass gathers pin positions, computes LSE per net, sums.

### Term 2: Density — Electric Field

Divide the board into an M×M grid where M = ceil(max(board_w, board_h) / bin_size), default bin_size = 1mm.

Each component distributes its area across nearby bins using a bell-shaped basis function (not hard assignment — this makes it differentiable):

```
ψ(x, xᵢ, wᵢ) = {  1 - 2a²/wᵢ²           if |a| ≤ wᵢ/2
                 {  2(|a| - wᵢ)²/wᵢ²      if wᵢ/2 < |a| ≤ wᵢ
                 {  0                       otherwise
where a = x - xᵢ
```

Density at each bin: `ρ(bx, by) = Σ ψ(bx, xᵢ, wᵢ) · ψ(by, yᵢ, hᵢ)` for all components i.

Penalty: computed via 2D Poisson equation solved with FFT (the "ePlace" formulation). The electric potential φ gives smooth gradients that push overlapping components apart. The loss is:

```
DN = Σᵢ qᵢ · φ(xᵢ, yᵢ)
```

where qᵢ = component i's area (its "charge").

**Overflow feedback (critical):** After each iteration, compute:
```
overflow = Σ max(0, ρ(cell) - ρ_target) / Σ ρ(cell)
```
If overflow > target_overflow (e.g. 0.1), multiply `w_dn` by 1.1. If overflow < 0.5 × target_overflow, multiply `w_dn` by 0.95 (slow decay to let wirelength optimization make progress). This bidirectional feedback lets the optimizer oscillate between "spread out" and "pull together" phases, producing better final results than monotonic increase. Ramping too fast flings components to edges. Never decaying locks in a spread-but-long-wirelength solution.

### Term 3: Congestion — RUDY (Non-Differentiable, Spatial Modulator)

RUDY is NOT a direct differentiable loss term. Instead, it modulates the density penalty spatially.

**Each iteration:**
1. Compute net bounding boxes from current (detached) positions.
2. For each net, splat uniform demand `1 / (bbox_w × bbox_h)` across all bins inside the bbox.
3. Supply per bin = `(bin_size × num_routing_layers × 2) / (track_pitch)` where track_pitch = track_width + clearance.
4. Congestion ratio per bin = demand / supply.
5. Where congestion > 1.0, inflate the target density `ρ_target` for those bins (reduce allowed component density in congested areas).

This is the DREAMPlace approach — congestion doesn't have its own gradient. It steers the density penalty to push components away from routing bottlenecks. Simpler and more robust than trying to differentiate through RUDY's discrete cell-membership decisions.

**Why this works for U5:** High routing demand around the TC358743 BGA → congestion > 1.0 in those bins → density target lowered → components pushed away from BGA escape routes → routing channels open up.

### Term 4: BGA Escape Penalty

For each BGA component (identified by pad count > 16 and grid pad pattern):

**V1 (ship first — annular keep-out):**
Quadratic penalty for any movable component within the escape annulus:
```
BG = Σ max(0, R_escape - dist(compᵢ, BGA_center))²
```
Where `R_escape = BGA_radius + via_pitch × num_pad_rows`. Over-reserves space but simple.

**V2 (refine later — sector-aware):**
For each BGA pad needing an escape via, compute the angular sector from BGA center through that pad outward. Penalize components blocking those specific sectors, not the entire annulus. Reduces wasted area on small boards.

Start with V1. Graduate to V2 if the board can't afford the annular dead zone.

### Term 5: Near-Constraint Penalty

For each `near(ref_A, target_B, max_distance)` constraint:

```
NR = Σ max(0, dist(pos_A, pos_B) - max_distance)²
```

Differentiable quadratic penalty that activates only when the distance exceeds `max_distance`. During optimization, the HPWL term already pulls connected components together — this term handles the case where two components share no net but must stay close (e.g. a decoupling cap near its IC).

### Exclusion Zones in the Density Map

Exclusion zones (cartouche, mounting holes, keep-outs) are NOT a separate penalty term. Instead, set `ρ_target = 0` for all density bins overlapping an exclusion zone. The density penalty then pushes everything out of those zones with effectively infinite weight — no separate exclusion penalty needed. This integrates cleanly with the existing density machinery.

### Optimization Loop

```
1.  Extract netlist, build net_pin_index tensors
2.  Initialize positions:
      - Anchored components: fixed at constraint-determined positions
      - Movable components: center of board (analytic start)
      - Also try warm-start from current KiCad placement, pick better result
3.  Set γ = 1/max_board_dim, w_dn = initial_density_weight
4.  Identify rotation-sensitive components (ICs, BGAs — asymmetric pads)
5.  For rotation_round in range(3):
      a. For each rotation-sensitive IC, evaluate all 4 rotations, pick best individual HPWL
         (first round: try all 4 for BGAs specifically)
      b. Recompute pad offset tensors for current rotation assignment
      c. For iter in range(max_iterations):  # ~2000-5000
           i.   Nesterov lookahead: y = pos + β * velocity
           ii.  L = w_wl*WL(y) + w_dn*DN(y) + w_bg*BG(y) + w_nr*NR(y)
           iii. grads = autograd.backward(L)  # gradient at lookahead, not current pos
           iv.  Zero grads for fixed components
           v.   For clamped components (at board edge): zero outward gradient component
           vi.  Nesterov update: velocity = β*velocity - lr*grads; pos = pos + velocity
           vii. Clamp positions to board bounds
           viii.Log per-term loss + gradient norms every 50 iters (diagnostic)
           vii. Every 50 iters: recompute RUDY, modulate ρ_target per bin
           viii.Every 200 iters: increase γ by ~2×
           ix.  Compute overflow, adjust w_dn via feedback
      d. Record (positions, total_cost) for this rotation assignment
      e. If total_cost didn't improve vs previous round, stop rotation search
6.  Pick best rotation assignment
7.  Legalize: run existing push-apart legalizer (placer/legalize.py)
8.  Measure post-legalization wirelength degradation (diagnostic)
9.  Write positions back to KiCad via kipy
```

**Warm-start vs cold-start:** Run both. Use whichever produces lower total objective. Log which wins — if cold-start consistently wins, the V3 greedy solution was in a bad basin.

### Rotation Search Detail

- "Rotation-sensitive" = any component where the pad layout is asymmetric (different connections on different sides). Symmetric packages (0402, 0603 resistors/caps) are rotation-invariant.
- For K rotation-sensitive components (typically K < 15 on this board), evaluate each independently per round. Track total objective improvement per round; stop if < 1% improvement.
- Future optimization: for the first round, enumerate all 4 rotations for the 2-3 BGAs/QFNs specifically (the highest-impact components).

### Projected Gradient Descent

For components clamped to board bounds:
```python
# After computing gradients:
for i in clamped_components:
    if pos[i, 0] <= 0 and grads[i, 0] < 0:  # at left edge, grad pushes left
        grads[i, 0] = 0
    if pos[i, 0] >= board_w and grads[i, 0] > 0:  # at right edge, grad pushes right
        grads[i, 0] = 0
    # same for y
```

Standard projected gradient descent. Prevents wasting gradient steps fighting the boundary clamp.

## What Gets Replaced

| V3 Code | V4 Disposition |
|---------|---------------|
| `placer/feasible.py` | Deleted. Analytical placement doesn't sample candidate positions. |
| `placer/density.py` | Replaced by `placer/density_field.py` (electric field + FFT). |
| `placer/groups.py` | Deleted. All components placed simultaneously, not per-group. |
| `placer/near.py` | Retained as fallback fixer. HPWL handles proximity naturally, but `near.py` runs post-legalization to fix any near-constraint violations that legalization introduced. |
| `placer/regions.py` | Simplified. Zone hints become initial position biases, not placement constraints. |
| `placer/netlist.py` | Extended to build PyTorch index tensors for efficient net-level computation. |

## What Stays

| Code | Role in V4 |
|------|-----------|
| `constraints.py` | Unchanged. Same constraint vocabulary. |
| `board_config.py` | Unchanged. Board dimensions, stackup, theme. |
| `layout_board.py` | Orchestrator. Phase 2 calls `analytical.place()` instead of per-group loop. |
| `placer/occupied.py` | Used by legalization phase (Phase 3). |
| `placer/legalize.py` | Post-analytic legalization — resolves remaining overlaps, snaps to grid. |
| `placer/edge.py` | Edge connector placement (Phase 1b) — anchored components, unchanged. |
| `placer/silkscreen.py` | Cartouche + labels (Phase 4) — unchanged. |
| `placer/verify.py` | Post-placement verification — unchanged. |

## New Modules

| Module | Purpose | ~Lines |
|--------|---------|--------|
| `placer/analytical.py` | Top-level analytical placement engine. Owns the optimization loop, γ/w_dn scheduling, rotation search. | ~300 |
| `placer/wl.py` | Log-sum-exp HPWL PyTorch Module. Builds net_pin_index, computes differentiable wirelength. | ~150 |
| `placer/density_field.py` | Electric-field density PyTorch Module. Bell-shaped basis functions, 2D FFT Poisson solve, overflow computation. | ~250 |
| `placer/congestion.py` | RUDY congestion estimator. Non-differentiable, modulates density target per bin. | ~100 |
| `placer/bga.py` | BGA escape penalty PyTorch Module. Annular keep-out (V1), sector-aware (V2). | ~80 |
| `placer/near_penalty.py` | Near-constraint soft penalty PyTorch Module. Quadratic penalty for exceeding max_distance. | ~50 |

## GPU Abstraction

All placement terms are standard PyTorch Modules. GPU vs CPU is a single `device` parameter:

```python
device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
engine = AnalyticalPlacer(board_config, constraints, netlist, device=device)
positions = engine.place()
```

No CUDA kernels, no raw GPU code. PyTorch handles device placement. The FFT in density_field uses `torch.fft.fft2` which auto-dispatches to cuFFT on GPU.

**Performance estimate:** For N=78 components, M=110 density bins, ~70 nets:
- CPU: ~2000 iterations in ~30 seconds (acceptable)
- GPU: ~5000 iterations in ~10 seconds (enables higher quality)

## Constraint Mapping

How existing constraint types map to the analytical formulation:

| Constraint | V3 Mechanism | V4 Mechanism |
|-----------|-------------|-------------|
| `c.module()` | Fixed position, Phase 1a | Fixed position (zero gradient) |
| `c.edge()` | Fixed position, Phase 1b | Fixed position (zero gradient) |
| `c.group(zone=...)` | Group placed in named zone | Zone hint → initial position bias. HPWL naturally keeps grouped components close. |
| `c.near(target, max_distance)` | Expanding ring search | Soft penalty term during analytical placement: `max(0, dist(A,B) - max_d)²` added to objective, keeping them close throughout optimization. Post-legalization fallback fixer via `near.py` for any violations legalization introduces (should rarely trigger). |
| `c.exclude()` | Subtracted from feasible region | Set `ρ_target = 0` in overlapping density bins. Density gradient pushes components out. |
| `c.manufacturing()` | Clearance margins | Density penalty prevents overlap. Clearance enforced in legalization. |

**Group handling:** V3 grouped components and placed them as a unit. V4 places all components individually. However, `GroupConstraint` still matters — it defines which components should be treated as a cluster for legalization (keep them together when resolving overlaps). The `stack` and `spacing` fields are used during legalization to arrange group members, not during analytical placement.

## Configuration Surface

| Parameter | Location | Default |
|-----------|----------|---------|
| `max_iterations` | `BoardConfig` | 3000 |
| `initial_gamma` | Computed | `1 / max(board_w_um, board_h_um)` (internal units are microns) |
| `gamma_schedule` | Every `gamma_step` iters (default 200) | `γ *= 2.0` |
| `target_overflow` | `BoardConfig` | 0.10 |
| `density_bin_size` | `BoardConfig` | 1.0 mm |
| `rudy_interval` | `BoardConfig` | 50 iterations |
| `hpwl_weight` | `BoardConfig` | 1.0 |
| `initial_density_weight` | `BoardConfig` | 0.01 |
| `bga_escape_weight` | `BoardConfig` | 0.5 |
| `near_constraint_weight` | `BoardConfig` | 1.0 |
| `rotation_rounds` | `BoardConfig` | 3 |
| `device` | Auto-detected | `'cuda'` if available, else `'cpu'` |

## Testing Strategy

1. **Unit tests per term:** Verify HPWL gradient numerically (finite differences vs autograd). Same for density. Test on small synthetic netlists (4-5 components, 3-4 nets).
2. **Convergence test:** Run on KVM board constraints, verify objective decreases monotonically (modulo γ/w_dn schedule changes).
3. **Quality test:** Compare V4 wirelength and congestion vs V3. V4 should produce shorter total HPWL and lower max-bin congestion.
4. **Routing test:** Run autorouter after V4 placement, compare completion rate vs V3's 56%.
5. **Regression test:** V4 must produce zero-overlap, zero-edge-violation placement (verified by KiCad bounding boxes, same as V3).
6. **GPU/CPU functional parity test:** Same input must produce placements with objective values within 1% and identical constraint satisfaction on GPU vs CPU. Bitwise parity is not expected (FMA, reduction order, cuFFT differ from CPU).
7. **Cold-start vs warm-start:** Log which initialization produces better objective, verify both are valid.

## Success Criteria

- Route completion ≥ 80% (up from 56%) on the KVM board
- Zero overlaps after legalization
- Placement completes in < 60 seconds on CPU, < 15 seconds on GPU
- All existing constraints respected (edge connectors on correct edges, modules at correct positions)
