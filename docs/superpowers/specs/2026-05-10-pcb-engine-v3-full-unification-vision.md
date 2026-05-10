# pcb-engine v3 — Full Place/Route Co-Optimization (Vision Doc)

**Date**: 2026-05-10
**Status**: Vision / scoping doc — NOT a spec to implement. Captures what
"true unified engine" would mean architecturally, vs what we have today.

## What we have today (v2 = pcb-engine Phase 0–5)

**Round-fluid feedback**, not net-fluid. The orchestrator owns the round
boundary; the router and placer remain batch-call functions.

```
v2 outer loop (Phase 4.7):
  for outer_round in 0..N:
    place        = Phase1PlaceStage::run(&mut world, &dg, &knobs)
    escape       = Phase2EscapeStage::run(&mut world, &dg)
    global_route = Phase3GlobalRouteStage::run(&mut world, &dg)
    detailed     = Phase4DetailedRouterStage::run(&mut world)
                     for inner_round in 0..M:
                       result = route_design_v2(&dg, &config)     ← BATCH
                       drc    = kicad-cli ...                     ← BATCH
                       hints  = select_hints(drc, ...)
                       config.{guided,short,direct,net_comp}_hints = hints
    feedback = build_feedback_from_result(&world, &result)
    apply_feedback(&mut world, feedback)
    world.remove_where(stage ∈ {Place, Escape, GlobalRoute, DetailedRoute})
```

Information flows between place and route ONLY at outer-round boundaries.
Inside a single Phase 4 call, the router is opaque — placer can't react
when CSI_D1P fails routing; it has to wait until the whole inner-round
finishes, then read the failure list, then re-place everyone.

**Costs of this**:
- Wasted work on nets the router would have failed anyway given current placement
- Wasted work on placement that the router could have suggested moving
- Long outer-round wall time (~25-60 min per Phase 4 inner round)
- Slow convergence (memory: `feedback_seed_sweep_proves_structural_wall.md`
  shows seeds 43-50 all hit identical 0S/3U — the wall is geometric not
  search-budget-driven, BUT the convergence to that wall is slow because
  feedback only flows at round boundaries)

**Memory & SOTA context**:
- Memory `project_router_rewrite.md`: a previous attempt at router rewrite
  regressed (score 37→58); the orchestrator-level approach was chosen as
  lower-risk.
- SOTA positioning doc (`2026-05-10-pcb-engine-vs-sota-positioning.md`)
  confirms: no OSS PCB tool has net-fluid feedback; commercial Cadence
  claims it but publishes no algorithm; AlphaChip's claims are contested
  per the "False Dawn" paper. v2 is genuinely ahead of OSS land at the
  cross-stage-feedback level.

## What v3 = true co-optimization looks like

The router and placer become **continuous force fields** running
concurrently in the same loop, not sequential stages.

```
v3 (vision):
  loop until convergence:
    place_step()   = take one Nesterov / BB step on placement,
                     reading: pad world positions, BGA escape congestion,
                              failure-heatmap from in-flight routing
    escape_step()  = update escape allocation incrementally for components
                     that moved (only the dirty set)
    route_step()   = take one PathFinder iteration on one net (or a small
                     batch); routes that fail emit a force pushing
                     surrounding components apart (recorded in failure-heatmap)
    check_convergence()
```

The key invariant: **no batch synchronous calls between stages**. Every
stage is a step-callable iterator that:
1. Reads the shared world state.
2. Takes one incremental step.
3. Optionally emits a force / heatmap delta consumed by other stages.
4. Returns control to the orchestrator immediately.

The orchestrator schedules step calls to balance progress across stages.
When the place force field stabilizes for K steps and the route force
field stabilizes for K steps, the system has converged. Output the world.

## Five architecture changes v3 needs

### 1. Step-callable routing

Replace `route_design_v2(&dg, &config) -> RoutingResult` with:

```rust
pub struct Router {
    state: RouterState,
    pending_nets: VecDeque<NetId>,
    failed_nets: HashSet<NetId>,
}

impl Router {
    pub fn new(dg: &DesignGraph, world: &SpatialWorld) -> Self { ... }

    /// Take one routing step. Returns events emitted this step.
    pub fn step(&mut self, world: &mut SpatialWorld) -> Vec<RouteEvent>;

    pub fn is_converged(&self) -> bool;
}

pub enum RouteEvent {
    NetRouted { net: NetId, route: NetRoute },
    NetFailed { net: NetId, reason: FailureReason, locale: ((f64,f64), (f64,f64)) },
    CongestionHotspot { gcell: GCellCoord, severity: f64 },
}
```

`step()` is bounded work (one net's A* pass, or one PathFinder iteration,
or one ripup). The router can be interrupted, queried, and resumed.

This is the **big** architectural change. `crates/router/` currently
holds all its state in stack frames inside `route_design_v2`. We'd
either:

- **a)** Refactor route_design_v2 into a state machine (high-risk rewrite;
  memory's project_router_rewrite shows this is hard).
- **b)** Run route_design_v2 in a separate thread + use a channel to
  bounded-step it (lower risk, async semantics). Sacrifices determinism
  unless we synchronize step granularity precisely.

### 2. Streaming placement

`Phase1PlaceStage::run` becomes an iterator. Each step is one
Nesterov / BB iteration. Already mostly close — the current Nesterov loop
in `pcb-placer-v2/src/optimizer.rs` is iter-based. Wrap it as
`pub fn step()`.

### 3. Failure-heatmap as a continuous-time signal

Today: `world.gcell_grid().bump_history(c, amount)` is applied between
Phase 4.7 outer rounds. In v3: every `RouteEvent::NetFailed` emits a
heatmap bump immediately; placer sees the delta on its next step.

The placer's failure-heatmap cost term (`pcb-placer-v2/src/cost/failure_heatmap.rs`)
already exists. v3 just wires it to be live-updated instead of
round-snapshot-updated.

### 4. Escape allocator incremental updates

`Phase2EscapeStage::run` today is "for each dense package, recompute the
allocation from scratch." In v3, when a component moves (placer step),
only that component's pad escape candidates need re-enumeration.

Add `Phase2EscapeStage::step(world, dirty_components)` that walks only
the dirty set. The legacy router's `bga_fanout.rs` already does
per-pad fanout incrementally; v3 just exposes the per-component entry
point.

### 5. Orchestrator scheduling

```rust
pub struct CoOptimizer {
    placer: PlacerState,
    escape: EscapeState,
    router: RouterState,
    world: SpatialWorld,
}

impl CoOptimizer {
    pub fn run(&mut self, max_steps: usize) -> Report {
        for _ in 0..max_steps {
            // Round-robin or priority-queue. Cheap stages step often; expensive
            // ones less. Empirically tune.
            self.placer.step(&mut self.world);
            self.escape.step_dirty(&mut self.world);
            for _ in 0..4 {  // router cheap-ish per step
                let events = self.router.step(&mut self.world);
                for ev in events {
                    self.world.consume_route_event(ev);  // bumps heatmaps
                }
            }
            if self.is_converged() { break; }
        }
        self.finalize_report()
    }
}
```

The schedule is empirical. Get something working, profile, retune.

## What v3 buys

1. **Speed**: no wasted full-Phase-4 re-runs on placements the router
   already knows are infeasible. Memory `feedback_layer_split_redistributes_failure.md`
   documents cases where Phase 4 spent ~50% of its time on nets that the
   placement made unroutable; in v3 the placer would have moved
   components mid-route in response.

2. **Quality**: more degrees of freedom in the convergence. The placer
   can find configurations that v2's outer-loop convergence guard
   (`if failed >= last_failed { stop }`) would have rejected as a
   plateau but that further placer pressure would have escaped.

3. **Cleaner abstractions**: every stage exposes the same trait
   (`Step + Convergence`). The orchestrator becomes simpler. New stages
   (length-tuning, impedance-control) plug in without rewriting the
   loop.

## What v3 costs

1. **Big router refactor** (`crates/router/`'s route_design_v2 becomes
   state-machine or threaded). Memory: prior rewrite attempt regressed.
   High risk.

2. **Determinism harder to preserve.** v2 has byte-identical golden
   files; v3's step interleaving could be deterministic but only with
   careful schedule design (no real clocks, no thread races).

3. **Debugging harder.** v2's Phase-N stages have clear boundaries
   (you can read intermediate `world` states). v3's continuous evolution
   means you read time-series, not snapshots.

4. **Estimated effort**: 6-12 weeks for one engineer if the router
   refactor is option-b (thread + channels). Longer if option-a
   (state-machine rewrite).

## Speedwise: v3 vs v2

The biggest v2-vs-v3 speed delta isn't algorithmic — it's that v3 stops
wasting work on stale placements. Concretely:

- v2 today on kvm Phase 4.7: 4h-8h per bench, of which ~80% is the
  router routing nets that the placement makes infeasible (the
  failed-net set is mostly stable across rounds).
- v3 estimated: ~10-30 min per bench, because the placer would move
  the obstructing components within 100s of router steps (~1 sec of
  router work, ~1 sec of placer work, cycle).

That's a ~10× speedup AT EQUAL OR BETTER QUALITY, assuming convergence
holds. Compared to legacy `pipeline:zero` (9 min/round, 1 round, no
feedback), v3 would be **comparable wall time AT MUCH HIGHER QUALITY**.

That's the v3 promise. v2 is the bridge: it proves the architectural
ideas (cross-stage feedback emits useful information, placer responds
to heatmap, hint volume can be bounded) without committing to the
router refactor.

## Why we haven't built v3 yet

1. **v2 was the cheaper validation**: prove the cross-stage feedback
   idea works at round granularity before committing to net granularity.
   ✓ proven on this morning's Phase 4.7 outer round 0: 13 failed nets /
   72.3% coverage, vs Phase 4 standalone's 22 / 55.3%. Architecture
   delivers improvement.

2. **Memory `project_router_rewrite.md`**: a previous attempt at a
   router rewrite (April 2026) regressed. The team chose to keep the
   existing router + invest in the orchestrator. v3 needs a different
   approach (thread + channels, not full rewrite) to mitigate the
   regression risk.

3. **The kvm structural wall is fab-tier** (memory
   `feedback_diff_pair_n_padstack_wall.md`): 0.45 mm thru-vias at
   0.5 mm BGA pitch violate hole-to-hole DRC. v3 won't fix this either;
   only HDI microvia padstacks (Phase 4.10 Move C) or different placement /
   BGA pitch can. v3's speedup doesn't unlock new coverage on kvm
   without those other moves.

## Concrete v3 milestones (if you decide to greenlight)

### v3.0: streaming placer

`PlacerStream::step(&mut self, &mut world) -> StepReport`. Cleanup
the existing Nesterov loop into a step iterator. Backward-compatible
shim: `Phase1PlaceStage::run` becomes "step until convergence."

~1 week. Low risk.

### v3.1: streaming router

Wrap `route_design_v2` in a separate thread + bidirectional channel.
Each `step()` blocks until the router reports one event (net routed /
failed / congestion). Caller can also send `Command::PauseAndQuery`
to read intermediate state.

~2-3 weeks. Medium risk (channel-based determinism is tricky).

### v3.2: failure-heatmap live update

When `Router::step` returns `RouteEvent::NetFailed`, the orchestrator
bumps the world's gcell history immediately. Placer reads the bumped
heatmap on its next step. ~3 days.

### v3.3: CoOptimizer scheduler

Round-robin scheduler with priority weighting. Empirical tuning to
balance placer / router step rates.

~1-2 weeks of tuning on real boards.

### v3.4: incremental escape allocator

Phase 2 escape becomes per-component-dirty-set. ~1 week.

### v3.5: end-to-end determinism contract

Restore byte-identical golden files under the new architecture.
Step-interleaving must be a pure function of inputs.

~1 week. Most painful task; necessary for our CI contract.

**Total**: 6-10 weeks one engineer at typical pace. Highest-risk pieces
are v3.1 (router refactor) and v3.5 (determinism).

## Recommended path forward

Right now (post-Phase 4.9):
- **Keep building on v2** for the immediate wins. Phase 4.10 (rotation
  HPWL, BB-Nesterov, HDI padstacks, PinSwap) addresses real gaps within
  v2's architecture.
- **Phase 4.7 cross-stage feedback** already proves "the placer reacts
  to routing" works at round granularity. Don't underrate it — that's
  ahead of every OSS PCB tool.

If/when v2's plateau becomes the blocker (e.g., we want sub-15-minute
bench wall on kvm with high coverage), v3 is the answer. Until then,
v2 is paying off.

## Out of scope (would also need separate specs)

- **RL / NN-based placement** (MaskPlace / ChiPFormer / AlphaChip
  family). Not on the roadmap; SOTA positioning doc rejects it for
  our scale.
- **Continuous (any-angle) trace routing** (Altium Situs-style). Our
  router is octilinear by design.
- **Timing-driven routing** (DREAMPlace 4.0 territory). PCB designs
  rarely need this; commercial Cadence Allegro X has it.
- **Multi-board hierarchical optimization** (panel + carrier). Out of
  scope; per-board is enough.

## Sources

- v2 architecture: `docs/superpowers/specs/2026-05-06-unified-place-route-engine-design.md`
- SOTA comparison: `docs/superpowers/specs/2026-05-10-pcb-engine-vs-sota-positioning.md`
- Phase 4.9 architecture work: `docs/superpowers/specs/2026-05-10-pcb-engine-phase4.9-layer-b-maturation-design.md`
- Failure analysis: `feedback_diff_pair_n_padstack_wall.md`,
  `feedback_layer_split_redistributes_failure.md`,
  `feedback_seed_sweep_proves_structural_wall.md`
- Prior rewrite risk: `project_router_rewrite.md`
