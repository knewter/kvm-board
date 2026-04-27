# Routability-Driven PCB Placement, Routing, and Board Minimization

**Date:** 2026-04-26
**Status:** Draft for implementation
**Scope:** Generic PCB automation pipeline, validated on `hardware/design/kehvm.toml`

## Goal

Make the PCB pipeline converge on the smallest manufacturable board that satisfies placement, routing, connectivity, and DRC constraints without board-specific net-name hacks.

The system must work for arbitrary DesignGraph/TOML boards. The kehVM board is the benchmark fixture, not a special case.

## Current Milestone

The current promoted kehVM board is fully placed and routed at:

- Board size: `102.7 x 91.4 mm`
- Stackup: `F.Cu`, `In1.Cu`, `In2.Cu:GND`, `In3.Cu:+3V3`, `In4.Cu:+1V2`, `B.Cu`
- Validation: `mise run kicad:finalize` reached `0 DRC violations, 0 unconnected`

The next shrink target tested is `102.0 x 90.0 mm`. It appears physically close to routable, but not with the current architecture.

Recent `102.0 x 90.0 mm` benchmark points:

- Baseline best observed in this round: about `11 DRC / 25 unconnected`
- `KVM_PRE_ROUTE_POWER_VIAS=all`: `32 DRC / 30 unconnected`, `761s`
- `KVM_PRE_ROUTE_POWER_VIAS=bga`: `37 DRC / 45 unconnected`, `718s`

Interpretation: hard-precommitting plane drops makes routing worse. The right SOTA direction is not "make more geometry fixed earlier"; it is coordinated escape planning, soft reservations, negotiated congestion, and rip-up/reroute.

## SOTA / Competitor Takeaways

Primary sources consulted:

- KiCad PNS router: interactive routing with shove/walk-around behavior, not immutable first-pass geometry.
- FreeRouting: separate fanout, autoroute, and optimization phases with cost tuning.
- Altium Situs: topological autorouting strategy rather than pure local A*.
- JITX: physical-design flow can reposition components after routing feedback.
- Pathfinder/VPR-style negotiated congestion: conflicts are allowed early and penalized iteratively instead of causing immediate permanent failure.
- BGA-focused tools: fanout is an explicit coordinated phase, not an incidental byproduct of general routing.

Core principles to adopt:

- Use a single spatial/constraint oracle for pads, tracks, vias, keepouts, planes, board edges, and temporary reservations.
- Treat early routing/fanout as planned but reversible until committed by a global pass.
- Route dense packages through an escape allocator that handles signals, diff pairs, and plane-backed pads together.
- Use negotiated congestion and rip-up/reroute instead of one-shot hard blocking.
- Feed router failures back into placement using congestion regions and pin-access failures, not only failed-net HPWL weights.
- Use board shrink as an outer optimization loop, with pass/fail determined only by full pipeline validation.

## Non-Negotiable Requirements

- No hard-coded net names, refs, pad names, component names, or board-specific coordinates.
- Plane-backed nets are discovered from stackup annotations like `In3.Cu:+3V3`.
- Dense-package handling is based on footprint geometry and pad pitch, not reference names.
- Edge connectors and mechanical keepouts are derived from constraints and footprint geometry.
- Every optimization has a measurable score: DRC count, unconnected count, shorts/crossings, failed nets, runtime, board area.
- The clean `102.7 x 91.4 mm` board remains the fallback known-good milestone until a smaller board validates at `0/0`.

## Target Architecture

```
TOML/DesignGraph
  -> constraint normalization
  -> routability-aware global placement
  -> macro/edge/legalization with congestion estimates
  -> package escape allocation
  -> global route / topological guide
  -> detailed route with negotiated congestion
  -> plane access commit
  -> cleanup / rip-up / patch route
  -> DRC + feedback extraction
  -> board-size optimizer
```

Each stage outputs machine-readable diagnostics so the next stage can learn from failure.

## Workstream 1: Unified Spatial / Constraint Oracle

### Problem

The router still has scattered collision logic. Power vias, fanout, A*, rescue, and DRC cleanup do not all query the same representation. This causes blind spots such as via-vs-track conflicts, duplicate via stacks, and cleanup-only correctness.

### Design

Create a first-class `SpatialOracle` API used by all route planning:

- Objects: pad, track segment, via span, zone/plane access, keepout, board edge, courtyard, temporary reservation.
- Queries: segment-vs-object, via-vs-object, pad-access clearance, endpoint reachability.
- Layers: full physical stack awareness plus signal-layer projection.
- Ownership: every object has `net`, `source`, `stage`, and `committed` metadata.
- Same-net behavior: same-net objects are traversable only when they are actually electrically connected or explicitly part of the same route tree.

### Implementation Tasks

- Add `ObjectSource` and `CommitState` metadata to the existing spatial objects.
- Convert routes/vias/fanout/power-vias into oracle objects through one adapter.
- Replace ad-hoc power-via duplicate checks with "served pad" queries against committed same-net route trees.
- Add tests for symmetric track-via collision, duplicate same-site via rejection, and blind/buried layer spans.

## Workstream 2: Coordinated Package Escape Allocator

### Problem

Current BGA escape is split: signal fanout runs first, plane access runs later, and diff-pair twinning mostly fails (`0/7` twins accepted in recent runs). Precommitting all plane access made this worse by turning many candidate paths into hard obstacles.

### Design

Add a generic escape allocator for dense footprints:

- Detect dense packages by pad pitch/count/area.
- Classify pads into signal, diff-pair, plane-backed, non-plane power, and no-connect.
- Generate candidate escapes for each pad: in-pad microvia, dogbone, escape-to-channel, plane-drop, deferred/no-op for PTH.
- Solve allocation as a small local optimization:
  - minimize crossings
  - preserve diff-pair adjacency
  - preserve plane-access reachability
  - avoid blocking scarce channels
  - prefer shorter via spans
- Emit soft reservations first, then commit only the chosen escape set.

### Implementation Tasks

- Build `DensePackage` extraction from pad positions.
- Add `EscapeCandidate` and `EscapeAllocation` structs.
- Merge current BGA signal fanout and plane-access candidate planning into one allocator.
- Replace hard pre-route power-via env experiments with allocator-driven soft reservations.
- Add tests with generic 4x4, 6x6, and 0.5mm-pitch fixtures.

## Workstream 3: Pair-Aware and Bus-Aware Routing

### Problem

Differential pairs currently fall back to independent A* too often. That produces shorts, crossings, and poor endpoint access around dense packages.

### Design

Route pair/bus groups as constrained multi-net objects:

- Diff pairs route as a pair graph where candidate edges carry separation, skew, and obstacle costs.
- If one side is routed first, the second side uses a true corridor/twin planner rather than best-effort offset.
- Parallel buses use pin-order preservation and crossing minimization.
- Fallback routes remain legal, but increase cost and feed placement/routing feedback.

### Implementation Tasks

- Promote diff-pair constraints from route metadata into the escape allocator.
- Add pair corridor scoring to the detailed router.
- Add diagnostics: twins accepted, fallbacks, skew estimate, pair crossing count.
- Require shrink benchmarks to report diff-pair fallback count.

## Workstream 4: Negotiated Congestion / Rip-Up

### Problem

Current routing tends to either hard-block early geometry or rescue after conflicts. That is weaker than Pathfinder-style negotiated congestion where conflicts are allowed early, then penalized until the solution spreads out.

### Design

Use iterative negotiated congestion across route trees:

- Route all nets with soft obstacle costs.
- Detect overused/conflicting geometry.
- Increase present/history cost for conflicting objects/regions.
- Rip up and reroute affected route trees, not the whole board.
- Stop when DRC-proxy conflicts reach zero or no score improves.

### Implementation Tasks

- Add conflict objects for segment crossings, via-track proximity, via-pad proximity, and endpoint isolation.
- Add history cost to the spatial oracle or congestion map.
- Replace post-route sweep deletion as the primary fix with rip-up/reroute of affected owners.
- Keep deletion sweeps only as final safety validation.

## Workstream 5: Routability-Driven Placement

### Problem

At smaller sizes, the analytical placer produces placements that are then heavily changed by legalization. Recent runs show aggregate legalization movement over `800mm`, sometimes over `1100mm`. That means the final placement is no longer the placement optimized by the analytical objective.

### Design

Make placement optimize routability before detailed routing:

- Add RUDY-like routing demand/supply maps for arbitrary boards.
- Reduce supply around dense package escape corridors, edge connectors, mechanical keepouts, and cartouche zones.
- Use failed route diagnostics as congestion feedback, not just failed-net HPWL weights.
- Add macro clusters for logical groups, with soft shape constraints rather than pairwise-only attraction.
- Legalization must be routability-preserving: minimize displacement subject to no overlaps and edge constraints.

### Implementation Tasks

- Extend feedback JSON with congestion bins, failed endpoint bins, via-drop failures, diff-pair fallbacks, and legalizer displacement.
- Feed congestion bins into density target modulation in `place_from_designgraph.py`.
- Add a cluster legalization phase before greedy component legalization.
- Fail or penalize placements with unresolved overlaps instead of sending them to routing.

## Workstream 6: Board-Size Optimization Loop

### Problem

The benchmark script tests sizes but does not yet drive a robust search around the feasible boundary. Small boards sometimes fail from placement instability rather than true infeasibility.

### Design

Use an outer optimizer:

- Start from known-good board.
- Binary-search or coordinate-search width/height.
- For each size, run multiple placement seeds/rounds if the first attempt is dirty.
- Classify failure as placement overlap, escape failure, detailed route congestion, plane access, DRC cleanup, or mechanical/courtyard.
- Promote the smallest validated `0/0` board only after full finalization and site asset generation.

### Implementation Tasks

- Add a benchmark result classifier.
- Add repeat count/seeds for candidate sizes.
- Save best clean candidate plus best dirty candidate per area.
- Add a shrink report with failure category histograms.

## Workstream 7: Cleanup and DRC Integration

### Problem

DRC cleanup currently fixes some symptoms after routing. That is useful, but not sufficient for shrinking because cleanup cannot reliably create routability.

### Design

Move cleanup knowledge upstream:

- DRC categories become router/placer feedback features.
- Duplicate via and same-site via prevention happens before export.
- Cartouche/silkscreen constraints are part of placement constraints, not post-processing surprises.
- DRC cleanup remains idempotent and bounded.

### Implementation Tasks

- Add DRC classification to `benchmark_board_sizes.py`.
- Add duplicate-via prevention to router output.
- Add site/render asset validation to finalization tasks.

## Implementation Order

1. Add benchmark failure classifier and current-milestone documentation.
2. Add served-pad / duplicate-via prevention in power-via placement.
3. Add congestion/endpoint feedback into placement scoring.
4. Add dense-package extraction and escape candidate model.
5. Integrate signal/diff-pair/plane escape allocator for dense packages.
6. Add negotiated congestion over route trees.
7. Add shrink optimizer repeats/seeds and promote smallest validated board.

This order keeps the current board clean while improving the ability to diagnose and route the next smaller board.

## Implementation Progress

- Added benchmark failure classification to separate connectivity, plane access, detailed routing conflict, dangling geometry, via geometry, cleanup, placement, dense-package escape, and pipeline-execution failures.
- Added experimental DRC-derived routing pressure zones for placement feedback, gated by `KVM_ROUTING_FEEDBACK_ZONES=1`. The zones are generated from KiCad DRC item positions and stackup-derived plane nets, then fed into the next placement pass as soft density pressure. This is generic and does not depend on kehVM net/ref/coordinate names. The first `102.0 x 90.0 mm` two-round benchmark regressed to `19 DRC / 25 unconnected`, so this remains off by default until the feedback model beats baseline.
- Added experimental farther BGA plane-exit candidates, gated by `KVM_POWER_VIA_EXPANDED_EXITS=1`. The first `102.5 x 91.2 mm` benchmark regressed from `6 DRC / 20 unconnected` to `38 DRC / 23 unconnected`, so longer escape stubs are not safe as a default without a coordinated escape allocator.
- Added generic dense-package extraction in the router. Dense regions are now identified as small-pad pitch clusters, not as a single board-wide BGA bounding box. `power_vias` uses these package regions for escape-then-plane decisions while preserving the existing default exit policy.
- Added structured routing metrics to shrink benchmark results: diff-pair twins/fallbacks, dense-package escape coverage, plane-access via outcomes, ordering attempts, and rip-up recovery.
- Fixed shrink-benchmark metric extraction so it reads per-round router logs under `state/round-*-router-*.log`, not only `run.log`. This exposed the current tight-board blocker more accurately: the `102.5 x 91.2 mm` coupling run is primarily plane-access constrained, with persistent diff-pair fallback and router-failed nets.
- Added an opt-in diff-pair reference-corridor A* bias, gated by `DIFF_PAIR_COUPLING=1`, plus diagnostics for coupling-biased branches. On `102.5 x 91.2 mm`, the initial coupling run reached `9 DRC / 24 unconnected` with `7` diff-pair fallbacks, `1` coupling-biased branch, and `17` failed plane-access vias. A follow-up P-before-N hardening-order variant increased coupling-biased branches to `5`, but regressed to `27 DRC / 25 unconnected` with `7` fallbacks. Keep this off by default; it confirms that local pair bias is insufficient and that the next SOTA-sized improvement needs coordinated dense-package signal/pair/plane escape allocation.
- Re-verified the promoted board with `mise run kicad:finalize`; it passed on pass 1 with `0 DRC violations / 0 unconnected`.
- Fixed hardening-pass net ordering so soft-pass "success" means all branches routed, not merely that some partial geometry was emitted. On `102.5 x 91.2 mm`, this moved the default boundary result to `15 DRC / 18 unconnected`, with router-failed nets down to `3` and plane-access failures down to `7`; still dirty, but directionally better than the prior post-refactor boundary run.
- Tested full-span plane-access reservations behind `KVM_PLANE_ACCESS_RESERVATION_SPAN=full`. It reduced power-via placement failures from `7` to `3`, but regressed the board to `20 DRC / 28 unconnected` because hard reservations blocked too much detailed routing. Keep default reservations in lightweight endpoint mode; the SOTA next step is to make full-span plane-access protection a soft negotiated-congestion cost, not a hard obstacle.
- Added opt-in soft Pathfinder history for plane-access via spans, gated by `KVM_PLANE_ACCESS_SOFT_HISTORY=1`. On `102.5 x 91.2 mm`, strength `0.35` landed at `11 DRC / 22 unconnected`; strength `0.10` landed at `32 DRC / 22 unconnected`. This remains experimental: the cost signal reduces some shorts but shifts too many failures into incomplete routes.
- Ran a default two-round `102.5 x 91.2 mm` benchmark after the hardening-order fix: `6 DRC / 18 unconnected`. This shows placement/routing feedback helps materially, but the remaining blocker is still coordinated plane/diff-pair escape around the dense package.
- Fixed a post-route power-via correctness bug where stubs emitted earlier in `power_vias` were not added to the same-pass obstacle set, allowing later plane vias to short them. The follow-up two-round `102.5 x 91.2 mm` benchmark reached `3 DRC / 21 unconnected`: fewer shorts, but still not clean because plane-access completion and diff-pair escape remain unresolved.
- Ran a default three-round `102.5 x 91.2 mm` benchmark after the power-stub fix: `7 DRC / 24 unconnected`. More feedback rounds alone do not monotonically improve this boundary; the optimizer needs better local conflict repair, not just another placement round.
- Added opt-in final geometry sanitization (`KVM_FINAL_GEOMETRY_SANITIZER=1`) for trace-via and trace-trace conflicts. The two-round `102.5 x 91.2 mm` experiment regressed to `10 DRC / 25 unconnected`; destructive cleanup trades shorts for too many opens and must remain diagnostic-only.
- Added opt-in rescue-candidate geometry validation (`KVM_RESCUE_GEOMETRY_VALIDATION=1`) that rejects rescue/patch routes which would collide with existing vias or same-layer traces. The two-round `102.5 x 91.2 mm` experiment regressed to `13 DRC / 23 unconnected`; unilateral rejection is not enough. The SOTA next step is a transactional conflict repair that reroutes the failed net and its one or two exact blocker nets together, keeping the transaction only if proxy/DRC score improves.
- Rebuilt with both experimental validators gated off by default and smoke-tested a one-round `102.5 x 91.2 mm` run: `10 DRC / 21 unconnected`, still primary `plane_access`.
- Extended the existing opt-in transactional `ROUTER_FAILURE_REPAIR=1` path to validate trace-via and trace-trace conflicts. A one-round `102.5 x 91.2 mm` run improved to `1 DRC / 23 unconnected`, but the two-round run regressed to `9 DRC / 22 unconnected`. Keep it off by default; the transaction guard works, but candidate selection and blocker rebuild need to become more targeted before it is stable.
- Refactored DRC net feedback so default feedback remains short-only but ignores all stackup plane plus declared power/ground nets generically, rather than special-casing net names. Added opt-in `KVM_DRC_GEOMETRY_FEEDBACK=1` for clearance/crossing DRCs and `KVM_DRC_UNCONNECTED_FEEDBACK=1` for KiCad unconnected items. The richer feedback regressed on `102.5 x 91.2 mm` (`6 DRC / 19 unconnected` before supply filtering, `13 DRC / 24 unconnected` after filtering), so it remains experimental. The gated default two-round run landed at `7 DRC / 16 unconnected`, still primary `plane_access`; next work should target coordinated plane-access/diff-pair escape repair rather than more placement-weight feedback.
- Added an opt-in targeted post-rescue trace-via sweep (`KVM_POST_RESCUE_TRACE_VIA_SWEEP=1`) that only drops traces from nets rescued in the current pass when they collide with existing foreign vias. It catches one class of rescue-created plane-via shorts without enabling broad final sanitization, but the first `102.5 x 91.2 mm` two-round experiment regressed to `19 DRC / 25 unconnected`; keep it diagnostic-only until rescue candidate selection and rollback scoring can account for newly opened nets.
- Added an opt-in rescue proxy-score guard (`KVM_RESCUE_PROXY_SCORE_GUARD=1`) to compare failed-net plus proxy-DRC score before keeping rescue changes. The first default-enabled experiment regressed to `15 DRC / 31 unconnected`, showing the current proxy scorer does not predict KiCad DRC well enough around plane-access vias; keep the old failed-count rollback as default.
- Kept hard pre-route plane-via commitment out of the default path because the benchmark data showed it regressed both DRC count and unconnected count.

## Acceptance Criteria

Generic acceptance:

- No board-specific names or coordinates in router/placer logic.
- New tests use synthetic boards/components plus the kehVM benchmark.
- Existing clean board remains `0 DRC / 0 unconnected`.
- Every new pass emits diagnostics consumable by benchmark classification.

kehVM shrink acceptance:

- Maintain `102.7 x 91.4 mm` as clean fallback.
- Find a smaller clean board than `102.7 x 91.4 mm`, or produce a classified proof of the blocking category for the next step.
- For `102.0 x 90.0 mm`, reduce from the current dirty boundary toward zero with monotonic category improvements.

## Explicitly Rejected Approach

Hard-precommitting every plane drop before signal routing is rejected. It increased failures and runtime because it blocked scarce dense-package channels without negotiated recovery. Plane access must be planned with signal escape and committed only through a coordinated allocator.
