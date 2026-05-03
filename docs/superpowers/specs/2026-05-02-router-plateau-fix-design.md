# Router plateau fix — design

**Date:** 2026-05-02
**Owner:** Josh
**Goal:** Break the router out of the 0S/4–10U plateau on `pipeline:zero 42 1 2000` by fixing five architectural mistakes in priority order.

## Background

The router has bounced between 0S/4U and 0S/10U for weeks. The session high `0S/4U` (`bench-logs/pipeline-zero-42-r1-i2000-v3-cluster-pair-closure.log`) and the latest `0S/8U` are both downstream of the same architectural defects. A detailed review of `route_all.rs`, `bga_fanout.rs`, `coupled_pair.rs`, and `rescue.rs` plus the `bench-logs/pipeline-zero-42-r1-i2000-bga-reservation-signal-only.log` benchmark identified six mistakes (A–F). This spec covers A–E. F is deferred.

The recurring failed-net set across recent benchmarks — `CSI_D1N`, `HDMID0N`, `HDMID1N`, `HDMICN`, `DDC_SDA`, `I2C_SDA` — is dominated by HDMI/CSI diff-pair partners and shows that the same geometric constraints, not random noise, gate progress.

## Scope

Five steps, one commit each, each followed by `pipeline:zero 42 1 2000` benchmark. Stop and reassess on regression.

| Step | Subject | Files |
|---|---|---|
| A | Pathfinder pass selection always uses score | `route_all.rs` |
| B | Delete hardening pass; `MAX_PASSES = 1` | `route_all.rs` |
| E | rescue.rs:2469 raw push → pair-closure helper | `rescue.rs` |
| C | Proactive escape congestion analysis (layer-assignment focused) | new `escape_congestion.rs`, `bga_fanout.rs`, `route_design.rs` |
| D | Coupled diff-pair re-enabled with pad-endpoint relaxation | `coupled_pair.rs`, `route_all.rs` |

**Out of scope:** any change to the placer, DRC tool, KiCad export, or the bench scripts; a real coarse global router (mistake F, deferred).

## Architecture

The router pipeline today (post-handoff state at commit `2616a67`):

```
DesignGraph → BGA fanout → coarse_routing → route_all_nets_3d_with_overrides
                ↓                                ↓
         BgaFanoutResult                pathfinder loop (5 soft + 1 hardening)
                                         ↓
                                 ordering attempts (3) ─→ ripup ─→ rescue ─→ shove
```

After this spec, the pipeline becomes:

```
DesignGraph → BGA fanout → coarse_routing → escape_congestion (NEW)
                ↓                                ↓
       BgaFanoutResult              relocated BgaEscape set
                                         ↓
                            route_all_nets_3d_with_overrides
                              ↓ (per declared diff-pair: coupled_pair, D)
                              ↓ (per other net: independent route_one_net)
                                         ↓
                            single pathfinder pass (best-by-score)
                                         ↓
                          ordering attempts (3) ─→ ripup ─→ rescue ─→ shove
```

## Step A — Pathfinder pass selection

### Problem
`route_all.rs:2417-2436`:
```rust
let force_hardening_best = std::env::var("ROUTER_FORCE_HARDENING_BEST")
    .map(|value| value != "0").unwrap_or(true);
let pick_this = if soft_obstacles && force_hardening_best {
    is_hardening_pass
} else { score < best_score };
```

Default selects the hardening pass even when its score is much worse. The latest log shows pass 4 (`routed=33 failed=12 score=120004`) selected over pass 2 (`routed=41 failed=3 score=30111`).

The unit test `pathfinder_pass_selection_score_prefers_connectivity_before_conflict_cleanup` (`router_tests.rs:7247`) verifies the score function but not the actual selection branch.

### Change
Remove `force_hardening_best`, the env-var read, and the dead branch. Replace with:
```rust
let pick_this = score < best_score;
```

`route_pass_selection_score(failed_count, drc_conflicts) = failed_count * 10_000 + drc_conflicts` is unchanged.

### Test
New unit test `pathfinder_selects_lower_score_pass_over_hardening`: synthesise the actual selection control flow with two recorded passes (one hardening, one soft), assert the lower-score pass is picked. Different from the existing test, which only exercises the score function.

### Expected
0S/8U → ~0S/3-5U. Mechanical.

## Step B — Delete the hardening pass

### Problem
Memory `project_3d_vg_router.md` and `feedback_pathfinder_broken.md` (12 days old) document that pass 0 is consistently best on this design and that multi-pass negotiation regresses. The current 5-soft + 1-hardening loop wastes ~80% of routing runtime and exists primarily to feed the regression-prone hardening pass.

### Change
- `MAX_PASSES = 1` unconditionally.
- Delete: `is_hardening_pass`, `pass_uses_soft_obstacles`, `best_soft_committed_routes_for_hardening`, `best_soft_score_for_hardening`, `hardening_guide_strength`, `hardening_reference_bias`, `hardening_order` env handling, env vars `ROUTER_HARDENING_GUIDE_STRENGTH`, `ROUTER_HARDENING_ORDER`, `ROUTER_FORCE_HARDENING_BEST`.
- Delete the entire hardening branch in the per-net routing loop (`is_hardening_pass`-conditioned reference-bias path, ~200 LOC).
- Keep: pathfinder soft-obstacle congestion cost, `congestion.update_history`, p_fac initial value (0.5), the outer ordering-attempts loop (random-order multi-attempt remains useful and cheap with single-pass mode).

### Test
`pathfinder_runs_single_pass_when_max_passes_is_one`: assert pass loop body executes exactly once given a routable synthetic input.

### Expected
Minor metric move; ~5× faster runtime; ~200 LOC removed.

## Step E — rescue.rs:2469 pair closure

### Problem
Validation-discovered blocker path uses raw `ordered_blockers.push(blocker)` instead of `pin_access_add_ordered_blocker_with_pair_closure`. When validation finds a P-side blocker, the rescue rebuilds only that side; the partner net's route still blocks the rescue.

Other call sites (`rescue.rs:1866, 1874, 2063, 2654`) use the helper correctly.

### Change
Replace raw push at `rescue.rs:2469` with the helper, passing the `allow_blocker` predicate from enclosing scope.

### Test
`rescue_pair_closure_includes_partner_for_validation_blocker`: synthetic case, validation discovers HDMID0P as blocker, assert ordered_blockers contains both HDMID0P and HDMID0N after the call.

### Risk
Helper rebuilds partner during rescue; if partner already routed cleanly, rebuild may fail. Mitigation: use the existing `allow_blocker` predicate pattern (which other call sites already use) to skip partners whose existing route is non-blocking.

## Step C — Proactive escape congestion analysis

### Problem
BGA escape positions are computed once in `bga_fanout::bga_fanout_pass` and never relocate. If the deterministic fanout assigns HDMID0P's escape via to a position that occupies the only legal corridor for HDMID1N, every downstream stage (detail routing, ripup, rescue, shove) fights that geometry forever. Recurring failed-net set across recent benchmarks is dominated by exactly these pair-collision symptoms.

### SOTA reference
- Cadence Allegro FanOut Manager: per-ball escape direction and layer assignment as part of constraint-driven autorouting. Iterative redistribution.
- Mentor Xpedition AutoActive: escape relocation during global routing.
- For 0.5mm-pitch BGA on this design, our current strategy is **POFV (via-on-pad)** rather than dog-bone — escape_position = pad center. POFV is itself SOTA for fine pitch. Direction-of-departure from the via is already 8-direction × 7-radii via `pin_access_v3_offset_candidates`. The remaining knob is **layer assignment**: which inner layer the via drops to (`In1.Cu` vs `B.Cu`), and stacked vs single-jump microvia.

### Change

New module `crates/router/src/escape_congestion.rs`.

**Public API:**
```rust
pub struct EscapeOption {
    pub escape_position: (f64, f64),
    pub fanout_layer: u8,
    pub inner_layer: u8,
    pub stacked_to_layer: Option<u8>,
    pub via_padstack_idx: u32,
    pub stacked_via_padstack_idx: Option<u32>,
    pub direction: Option<EscapeDirection>, // Some only for non-POFV lateral
}

pub struct BallCandidates {
    pub net_name: String,
    pub pad_position: (f64, f64),
    pub options: Vec<EscapeOption>,
}

pub fn enumerate_escape_candidates(
    fanout_result: &BgaFanoutResult,
    config: &RoutingConfig,
    obstacles: &[Obstacle],
) -> Vec<BallCandidates>;

pub fn relocate_escapes(
    candidates: &[BallCandidates],
    coarse_topology: &CoarseRoutingResult,
    diff_pairs: &[(String, String, f64)],
    config: &RoutingConfig,
) -> Vec<BgaEscape>;
```

**Algorithm:**
1. **Enumerate per ball:** for each escape in `fanout_result`, generate alternatives across the variable axes that `bga_fanout_pass` itself iterates over: `inner_layer ∈ {accessible inner signal layers}`, `via_padstack_idx ∈ {accessible padstacks for that layer span}`, `stacked_to_layer ∈ {None, deeper accessible layer}`. For POFV escapes (escape_position = pad_position), direction is fixed; for lateral-fallback escapes, also enumerate 8 compass directions × accessible layers, with 45° preferred per SOTA dog-bone practice.
2. **Filter:** reject any candidate that fails the same geometric feasibility checks `bga_fanout_pass` performs (via fits given obstacle clearance, padstack span valid in stackup). Reuse the existing helpers from `bga_fanout.rs` rather than reimplementing.
3. **Cost function for an assignment:**
   - **Direction cost:** angle between via→first-trace-direction and coarse-routing topology hint.
   - **Layer congestion cost:** for each inner layer, count escape vias terminating in each U5 quadrant; charge `congestion²` to discourage layer hot-spots.
   - **Pairwise via clearance cost:** penalty if two selected escapes lie within `2·(via_radius + clearance + crossing_trace_half_width)` on the same layer.
   - **Diff-pair layer matching:** bonus if pair partners' escapes share `inner_layer`; penalty if they diverge.
4. **Optimization:** greedy initial assignment by direction-cost preference, then **pairwise swap**: for any two balls (i, j), try every pair of candidate selections; if total cost improves, accept. Iterate to fixpoint.
5. **Determinism:** sort candidates by (net_name, pad_position) lexicographically; sort swap iteration by (i, j); no `HashMap` iteration order. Required by project-wide reproducibility.
6. **Safety net:** if optimized cost is not strictly less than the original assignment's cost, return the original `Vec<BgaEscape>` unchanged.

**Integration:** in `route_design.rs`, between `bga_fanout::bga_fanout_pass` call and the call to `route_all_nets_3d_with_overrides`. Replaces `fanout_result.escapes` with the relocated set; downstream code unchanged.

### Tests
- `escape_relocation_resolves_diff_pair_partner_collision` — synthetic 4-ball BGA, two pair partners' initial escapes collide on same layer/column. Assert relocated escapes don't overlap.
- `escape_relocation_respects_coarse_topology` — net wants to go east; assert east candidate chosen even when west is also legal.
- `escape_relocation_is_deterministic` — byte-identical output across two runs with same input.
- `escape_relocation_returns_original_when_no_improvement` — random seed where greedy can't beat initial; assert function returns input unchanged.

### Risk
Heuristic weights matter. Wrong weights move things worse. Primary mitigation: "not-strictly-better → return original" gate. Secondary: if step C benchmark regresses vs step E baseline, halt and tune weights before advancing.

### Determinism check
After step C lands, run `pipeline:zero 42 1 2000` twice with the same git SHA. Assert two `bench-results/*.json` files differ only in `unix_ts`. If not, fix nondeterminism (likely a `HashMap`) before continuing.

### Scope
~400 LOC new module + ~30 LOC integration in `route_design.rs`.

## Step D — Coupled diff-pair re-enabled with pad-endpoint relaxation

### Problem
`coupled_pair.rs` exists with P-leader twin-legality A* but is disabled by default at `route_all.rs:242`:
```rust
let coupled_diff_pair_enabled = std::env::var("ROUTER_COUPLED_DIFF_PAIR")
    .map(|v| v == "1").unwrap_or(false);
```
The comment explains: the twin-legality predicate over-constrains P near pad endpoints, where pin position is fixed and no valid twin position exists at the strict gap. This causes search failure before the route reaches the endpoint.

### SOTA reference
KiCad PNS coupled mode and Cadence Allegro CDS auto-router both relax the gap requirement near endpoints — the pair "fans out" loosely near pads, then locks to coupled gap in the middle. This is the standard fix for the over-constraint our `coupled_pair.rs` hit.

### Change
Modify `coupled_pair.rs::route_coupled_pair_3d`:
- New parameter (or `RoutingConstraints::diff_pair.endpoint_relaxation` config field): `R_relax: f64` (default `4 × BGA_pitch = 4 × 0.5mm = 2.0mm`), `gap_relaxed_max_factor: f64` (default `3.0`).
- Inside the legality predicate: compute distance from current P node to nearer endpoint. If `< R_relax`, accept any N-twin position with `gap ∈ [gap_min, gap × gap_relaxed_max_factor]`. Outside, strict gap.
- Twin position must still pass DRC clearance to obstacles and to the P route.

In `route_all.rs`: remove the `ROUTER_COUPLED_DIFF_PAIR` env-var gate; coupled mode becomes default for any net pair declared in `config.diff_pairs`.

If coupled routing fails for a pair (no legal P with valid N-twin even with relaxation), fall back to existing independent P-then-N routing. Additive — never worse than current behaviour.

### Tests
- `coupled_pair_endpoint_relaxation_succeeds_with_offset_pads` — synthetic 2-ball BGA, pads stagger such that strict-gap twin search fails at start. Assert routing succeeds with relaxation.
- `coupled_pair_strict_gap_in_middle_segment` — assert middle of a routed pair maintains strict gap (relaxation only at endpoints).
- `coupled_pair_partner_clearance_respected` — N-twin must clear obstacles and P route at all selected positions, including in relaxed zone.

### Risk
Relaxation could allow N to route too far from P near pads, creating crosstalk. Mitigation: relaxation is geometry-only for now. SI-sensitive nets get tightenable per-net `endpoint_relaxation` config later.

### Scope
~80 LOC for relaxation logic + ~20 LOC for endpoint distance precomputation per net + config field.

## Verification protocol

**Per-step gate:**
1. New unit test for the step passes.
2. `cargo fmt --all`.
3. `TMPDIR=$PWD/.tmp cargo test -p pcb-router --lib` — all ~228 tests green.
4. `TMPDIR=$PWD/.tmp cargo check -p pcb-router -p pcb-pipeline`.
5. `mise run pipeline:zero 42 1 2000 2>&1 | tee bench-logs/pipeline-zero-42-r1-i2000-step<X>-<short-name>.log`.
6. `jq '{failed_nets, counts_by_kind, failure_record_count}' /tmp/kvm-bench/<run-id>/board.router_failures.json`.
7. Score recorded in commit message.

**Stop condition:** if a step's benchmark score is worse than the prior step's, halt and reassess. Do not advance.

**Determinism check:** required after step C — same SHA, two runs, assert byte-identical results aside from `unix_ts`.

**Final acceptance after step D:**
- 0S maintained (no regression in shorts).
- Unconnected ≤ 4U.
- Stretch: 0S/0U.

## Commit format

```
router: step <X> — <one-line summary>

<2-3 lines on what changed>

bench: bench-logs/pipeline-zero-42-r1-i2000-step<X>-<short-name>.log
result: 0S/<U>U, <traces> traces, <vias> vias, <runtime>s
prior: 0S/<U>U from step <X-1>
```

## Out of scope (deferred)

- Mistake F (real coarse global router OR commitment to PNS-shove as central primitive). Re-evaluate after step D benchmark.
- Placer changes.
- DRC tool changes.
- Bench script changes.

## References

- Latest benchmark: `bench-logs/pipeline-zero-42-r1-i2000-bga-reservation-signal-only.log`
- Latest result: `bench-results/2616a67-s42-r1-i2000-1777781545.json`
- Prior session high: `bench-logs/pipeline-zero-42-r1-i2000-v3-cluster-pair-closure.log` (0S/4U)
- Memory: `project_3d_vg_router.md`, `feedback_pathfinder_broken.md`, `feedback_router_pns_pattern.md`, `feedback_no_half_measures.md`, `feedback_commit_regularly.md`
- Prior architecture spec: `docs/superpowers/specs/2026-04-09-3d-vg-router-design.md`, `docs/superpowers/specs/2026-04-06-state-of-art-router-design.md`
