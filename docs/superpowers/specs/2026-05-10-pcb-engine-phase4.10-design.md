# PCB Engine — Phase 4.10 (kvm Wall Breakers + Placer Math Maturation) Design

**Date**: 2026-05-10
**Author**: Josh + Claude
**Status**: Spec — implementation plans follow

## Context

After Phase 4.9 cleaned up the inner DRC feedback loop, the
`docs/superpowers/specs/2026-05-10-pcb-engine-vs-sota-positioning.md`
positioning doc and our memory entries together identified four
independent moves that, together, attack both the kvm 0/3 plateau and
the placer-math gaps versus DREAMPlace / RePlAce SOTA. Phase 4.10
ships all four under a single umbrella because they share a common
goal (make Phase 4.7's place→route→place loop produce monotonic
improvement on real boards) but they're architecturally orthogonal —
each lands as its own commit, its own test, its own bench data point.

Moves:

- **A. Rotation-aware routability gradient** — RUDY + density now
  contribute `dtheta`. Per `feedback_u5_rotation_45_works_but_placer_gradient_blind.md`,
  HPWL alone is too small a rotation signal to overcome the
  `RotationCost` regularizer at θ=0; routability needs to push too.
  Memory: U5=45° unblocks the column-2 BGA escape; the pipeline
  propagates rotation end-to-end (`feedback_u5_rotation_45_works_but_placer_gradient_blind.md`)
  but the optimizer never moves U5 there.

- **B. Lipschitz / BB-Nesterov adaptive step + overflow-based early
  stopping** — DREAMPlace 2.0 pattern. Replaces the placer's fixed
  `lr: f64` with an adaptive step computed from gradient history.
  Adds `max_iters` early-exit when overflow stops decreasing.

- **C. HDI microvia padstacks for inner-layer transitions** —
  `crates/router/geometry.rs` Stackup currently has F.Cu→In1.Cu
  microvia and In1.Cu→B.Cu stacked microvia. It does NOT have
  F→In2.Cu, F→In3.Cu, F→In4.Cu, or In1→In_n microvias, so the router
  cannot construct an "F → In_n → B" stacked-microvia path that
  bypasses the 0.45 mm thru-via wall at column-2 of U5. Per
  `feedback_diff_pair_n_padstack_wall.md`: this is the only
  algorithmic move that breaks the 0.5 mm BGA-pitch hole-to-hole DRC
  wall.

- **D. Feedback::PinSwap orchestrator wiring + feasibility gate** —
  the `pcb-world` `Feedback::PinSwap { component, pad_a, pad_b, reason }`
  variant exists but `crates/pcb-engine/src/orchestrator.rs:237`
  defers it ("not applied in Phase 4.7 MVP"). The legacy router has
  its own `pad_swap.rs` opt-in mechanism that, on kvm, regressed 4→6
  failed nets (memory `feedback_pinswap_proves_capacity_wall.md`) and
  was reverted by the safety gate. Phase 4.10 wires the orchestrator
  path so Phase 2 escape can REQUEST a pin swap when the geometry
  warrants, with the same "strict-decrease or revert" semantics, plus
  a designgraph-declared "interchangeable pads" annotation so we don't
  attempt swaps the silicon doesn't support.

## Goals

1. **Move A**: at least 50% of failed-net attempts on kvm produce a
   non-zero `|dtheta|` gradient at U5 across an optimizer iteration —
   verifiable via a placer instrumentation hook.
2. **Move B**: optimizer converges to ≤95% of fixed-LR final energy
   in ≤50% of fixed-LR iterations on the synthetic 4-net diff-pair
   fixture.
3. **Move C**: kvm Phase 4 attempts at least one stacked-microvia
   F→In_n→B path on a column-2 BGA pin in round 0; verifiable via
   `RoutingResult.vias` containing two stacked microvias on the same
   net within 0.05 mm.
4. **Move D**: Phase 2 escape allocator emits at least one
   `Feedback::PinSwap` on kvm when a P-pin's escape is infeasible
   AND the orchestrator applies it, AND if Phase 4 fails MORE after
   the swap, the orchestrator reverts (strict-decrease semantics).

## Non-goals

- Phase 4.10 does NOT promise breaking the kvm 0/3 plateau. Move C
  enables the algorithmic path; whether the BGA wall actually
  collapses depends on Phase 4.7 cross-stage iteration choosing to
  use HDI vias on the right nets. We don't gate on coverage.
- Phase 4.10 does NOT touch the global router (Phase 3) or the
  detailed router (`crates/router/`) topology. Move C is a catalog
  extension; Moves A/B/D are placer + orchestrator only.
- No GPU placement (DREAMPlace's FFT density solve) — determinism
  rules it out, per the master spec's contract.
- No RL / NN-based optimization — the SOTA positioning doc explicitly
  rejects this for our scale.

## Components

### Move A — Rotation-aware routability gradient

**Files:**
- Modify: `crates/pcb-placer-v2/src/cost/rudy.rs` (add `dtheta`)
- Modify: `crates/pcb-placer-v2/src/cost/density.rs` (add `dtheta`)
- Optional: `crates/pcb-placer-v2/src/cost/rotation.rs` — soften the
  `1 − cos(θ)` regularizer to support discrete preferred orientations
  (0, 45, 90, 135, …) instead of only 0.

The HPWL gradient already computes `dtheta` correctly
(`crates/pcb-placer-v2/src/cost/hpwl.rs:56-67`). The gap is that RUDY
(routability density) and Density (component overlap pressure)
currently return `dtheta = 0`, so when RUDY/Density dominate (which
they do near congested BGAs), the optimizer ignores rotation freedom.

For RUDY: the cost is `Σ over gcells (overflow²)` where overflow
depends on net bounding boxes, which depend on pin world positions,
which depend on `θ`. Apply the same chain-rule pattern HPWL uses:

```rust
let (s, c) = comp.theta.sin_cos();
let dpinx_dtheta = -s * off.dx - c * off.dy;
let dpiny_dtheta = c * off.dx - s * off.dy;
cg.dtheta += d_overflow_dpinx * dpinx_dtheta + d_overflow_dpiny * dpiny_dtheta;
```

For Density: similar, but the energy is the integral of overlap
between component bounding boxes, so the rotation derivative needs
the bbox-corner positions to rotate.

For RotationCost (`rotation.rs`): currently `(1 - cos θ)` pulls
strictly toward 0. Change to multi-modal: `min(1 - cos(θ - kπ/4))` for
k=0..7 (preferred orientations every 45°). The minimum stays at 0
energy at any of those angles, so 45° doesn't get penalized.

**Test (placer integration):** small synthetic 1-net + 1-rotation-free
component world. Set component pad_offsets to be highly asymmetric
(e.g. one pin at (+5, 0), another at (0, +5)). Run the optimizer for
50 iterations. With the fix, |dtheta| at iteration 25 should exceed
0.01 (component is rotating). Without the fix, |dtheta| stays ~0.
Asserts the gradient signal is alive.

**Risk:** rotating density and RUDY gradients changes the optimizer's
trajectory across all boards, not just kvm. Synthetic fixture tests
catch obvious regressions; the kvm bench is the integration test.

### Move B — BB-Nesterov + overflow-based early stopping

**Files:**
- Modify: `crates/pcb-placer-v2/src/optimizer.rs`

Replace the current `NesterovOptimizer { lr, momentum, max_iters }`
with one that computes the step size adaptively. The Barzilai-Borwein
formula given previous iterate `(x_{k-1}, g_{k-1})` and current
`(x_k, g_k)`:

```
s_k = x_k - x_{k-1}
y_k = g_k - g_{k-1}
α_k = (s_k · s_k) / (s_k · y_k)   [BB1]
   or = (s_k · y_k) / (y_k · y_k)  [BB2]
```

DREAMPlace uses a clipped BB1 with bounds `α_k ∈ [α_min, α_max]`. We
follow the same shape.

Early-stopping: track total `density_overflow` per iteration. When
overflow stops decreasing for 50 consecutive iterations OR drops
below a threshold (`overflow_terminate = 0.10` per `project_sota_research.md`),
exit with the current state.

**Test:**

```rust
#[test]
fn bb_nesterov_converges_faster_than_fixed_lr() {
    let cost = build_synthetic_cost();  // synthetic 4-net world
    let fixed = NesterovOptimizer::fixed_lr(0.01, 0.9, 1000).run(&mut state.clone(), &cost);
    let adaptive = NesterovOptimizer::adaptive_bb(0.9, 1000).run(&mut state.clone(), &cost);
    assert!(adaptive.iters < fixed.iters / 2, "BB should halve iter count");
    assert!((adaptive.final_energy - fixed.final_energy).abs() < 0.05 * fixed.final_energy);
}

#[test]
fn overflow_early_stops_when_below_threshold() {
    // ... assert iters ends below max_iters when overflow drops fast.
}
```

**Risk:** BB step can be unstable on early iterations. Mitigation:
clip to `[1e-5, 1e-1]` and warm-start with fixed LR for first 5 iters.

### Move C — HDI microvia padstacks

**Files:**
- Modify: `crates/router/src/geometry.rs` Stackup catalog enumeration
- Modify: `hardware/design/kehvm.toml` `[[stackup_vias]]` entries

The router's Stackup catalog already supports per-span padstack
picking (`pick_padstack_for_span`). The gap is that `kehvm.toml`
doesn't declare F.Cu→In_n.Cu microvias for n ∈ {2, 3, 4} or
In_m.Cu→In_n.Cu microvias. Adding entries:

```toml
[[stackup_vias]]
name = "Stacked microvia F-In2 (HDI)"
from = "F.Cu"
to = "In2.Cu"
pad_diameter = 0.23
drill = 0.10
clearance = 0.07

[[stackup_vias]]
name = "Stacked microvia In2-In3 (HDI)"
from = "In2.Cu"
to = "In3.Cu"
pad_diameter = 0.23
drill = 0.10
clearance = 0.07

# ... and so on for In3-In4, In4-B, F-In3, F-In4 (each as a
# separate explicit padstack — the router's pick_padstack_for_span
# treats each span as independent)
```

The `pick_padstack_for_span` function (in `crates/pcb-escape/` per
`feedback_padstack_per_span.md`) will then automatically use the new
spans when emitting vias. No router code change needed beyond
verifying `geometry.rs::Stackup::from_design` enumerates them
correctly.

**Test:** unit test in `crates/router/tests/` asserting that, given
the new catalog, `pick_padstack_for_span("F.Cu", "B.Cu", &stackup)`
prefers the cheaper stacked-microvia route (cost = 4 * 1.5 = 6 for 4
hops) over the 0.45 mm thru-via (cost = `via_cost[0][5] = 1.5 * 25 = 37.5`).
Already covered by existing `astar_prefers_stacked_microvias_over_through_via_for_full_layer_span`
test pattern; extend to the new spans.

**Risk:** adding many new spans makes the via-edge graph larger,
which slows A* per-net. Acceptable: the existing 0.45 mm thru-via
remains as fallback, and the cost model still penalizes deep stacks.

**Fab dependency:** these padstacks require an HDI fab tier
(JLCPCB JLC0416H or PCBWay HDI). Cost decision belongs to the user.
The catalog change is safe to land; physical fabrication would need
a fab-tier flag in the build.

### Move D — Feedback::PinSwap orchestrator wiring

**Files:**
- Modify: `crates/pcb-engine/src/orchestrator.rs::apply_feedback` —
  implement the deferred `PinSwap` arm.
- Modify: `crates/pcb-escape/src/stage.rs` — emit `PinSwap` Feedback
  variants when escape allocation finds a P/N asymmetry.
- Modify: `crates/designgraph/src/model/component.rs` — extend
  `Component` with `swappable_pad_groups: Vec<Vec<String>>` so
  designs declare which pads are interchangeable (e.g. HDMI diff-pair
  P/N pad pairs).
- Modify: `hardware/design/kehvm.toml` — declare swappable pad
  groups per memory `feedback_avdd_filt_bga_pin_contention.md` and
  HDMI/CSI diff-pair convention.

The legacy router's `pad_swap.rs` already exists with safety
semantics ("strictly decrease or revert"). Phase 4.10's job:

1. **Schema**: extend DesignGraph to declare swappable pad groups.
2. **Phase 2 escape emits PinSwap**: when escape allocator finds a
   pin in `swappable_pad_groups` with infeasible candidates, emit
   `Feedback::PinSwap { component, pad_a, pad_b, reason }`.
3. **Orchestrator applies**: in `apply_feedback`, swap the pad/net
   assignment in the world's pad records, then re-run subsequent
   stages.
4. **Strict-decrease safety**: orchestrator checkpoints the world
   before applying. If after the next round, `failed_count` does not
   strictly decrease, revert the swap (matches legacy semantics).

**Test:** synthetic 2-net diff-pair world where one pin is blocked.
Phase 2 escape detects the asymmetry, emits `Feedback::PinSwap`.
Orchestrator applies it. After application, the previously-blocked
pin is unblocked (its net moved to the other pad).

**Risk:** circular swaps (orchestrator swaps A↔B, then escape decides
to swap B↔A in the next round, infinite loop). Mitigation: track
applied-swaps in `HintHistory`-style structure; reject the inverse if
recently applied.

## Acceptance gate

- All 4 unit tests pass (Move A, B, C, D each).
- kvm Phase 4.7 cross-stage smoke completes with all 4 outer rounds.
- Move A: `|dtheta|` at iteration 25 of Phase 1 exceeds 0.01 on at
  least one rotation-free component on kvm.
- Move B: BB-Nesterov reaches the existing fixed-LR final energy in
  ≤50% of iterations on the synthetic fixture.
- Move C: at least one Phase 4 round on kvm emits a stacked-microvia
  via via the new spans.
- Move D: at least one PinSwap is emitted-and-applied OR
  emitted-and-reverted on kvm; the latter is acceptable per
  `feedback_pinswap_proves_capacity_wall.md` (kvm wall is structural,
  pin-swap won't help, mechanism still proven correct).

The kvm 0/0 coverage is **not** a Phase 4.10 gate. The design's job is
to give the architecture the algorithmic moves needed; whether the
fab-tier wall yields is a manufacturing decision.

## Implementation order

Each step is an independent commit + bench (where applicable):

1. **4.10.A**: Rotation-aware RUDY + Density (~1 day; per-board
   bench).
2. **4.10.B**: BB-Nesterov + early stopping (~½ day; synthetic-fixture
   bench is enough since placer time is small).
3. **4.10.C**: HDI microvia padstack catalog entries (~½ day; kvm
   Phase 4 bench to confirm new spans are picked).
4. **4.10.D**: PinSwap orchestrator + designgraph schema + Phase 2
   emission + safety gate (~3 days because it touches schema,
   orchestrator, and Phase 2; the most invasive of the four).

After all four: rerun `phase4_7_kvm_smoke` to validate cross-stage
loop with the new degrees of freedom. That's the empirical
architectural proof.

## Risks (whole-phase)

- **Rotation-aware gradients can destabilize the placer.** Synthetic
  fixture catches obvious regressions; integration is via kvm bench.
- **PinSwap circular thrash.** History-tracking prevents inverse-swap
  immediately; ultimate safety is "strict-decrease or revert".
- **HDI padstacks unused.** If the router's via cost model never
  picks them on kvm because column-2 also blocks the F→In_n hop,
  Move C lands without breaking the wall. That's acceptable — the
  catalog is correct; routing finds it useless on this specific
  board geometry. Different boards (or U5=45° via Move A) may use it.

## Out of scope (deferred)

- Phase 4.9.7 exporter completeness (unrelated; tracked as task #120)
- Sketch-router-style user corridor input (memory: SOTA positioning
  doc move #5; deferred to Phase 4.11 candidate)
- AutoDMP-style placer-knob auto-tuning (SOTA Move #6; deferred)
- Continuous (any-angle) routing (SOTA Move; out of scope)

## Sources

- [SOTA positioning doc](2026-05-10-pcb-engine-vs-sota-positioning.md)
- Memory: `feedback_u5_rotation_45_works_but_placer_gradient_blind.md`,
  `feedback_pinswap_proves_capacity_wall.md`,
  `feedback_diff_pair_n_padstack_wall.md`,
  `feedback_padstack_per_span.md`
- DREAMPlace 2.0 paper for BB-Nesterov pattern
