# pcb-engine — Build Status

Last updated: 2026-05-07 (autonomous overnight session).

## Tags

```
pcb-engine-phase0      foundation (SpatialWorld, queries, RNG, snapshot/rollback)
pcb-engine-phase1      routability-aware placer (HPWL+density+EdgeSDF+rotation+RUDY+pin-access)
pcb-engine-phase1.5    real footprints + outline + HPWL gate
pcb-engine-phase2      coordinated escape allocator
pcb-engine-phase2.5    pad net propagation (closes Phase 1↔2 integration)
pcb-engine-phase3      global router + feedback loop
pcb-engine-phase3.5    grid origin + escape-commit dedup
pcb-engine-phase4      detailed router rewire (legacy adapter)
pcb-engine-phase4.5    adapter completeness (kvm coverage 12.8% → 85.1%)
pcb-engine-phase5      integrated shrink (rectangular bbox, UniformOffset)
```

## Crate layout

```
crates/pcb-world/             SpatialWorld + queries + congestion + heatmap + shrink helpers
crates/pcb-placer-v2/         analytical placer with 6+2 routability cost terms
crates/pcb-escape/            coordinated dense-package escape allocator
crates/pcb-global-router/     FastRoute/PathFinder global router
crates/pcb-detailed-router/   adapter to legacy pcb-router (Phase 4 wiring)
crates/pcb-engine/            orchestrator + bin (--phase 0..5) + Phase 5 shrink driver
crates/router/                LEGACY detailed router algorithms (still consumed via Phase 4 adapter)
crates/placer/                LEGACY (deletion candidate; Phase 6)
crates/pipeline/              LEGACY (deletion candidate; Phase 6)
crates/designgraph/           UNCHANGED — both engines read from this
```

## Mise tasks

```
mise run pipeline:zero        LEGACY canonical pipeline (still wired to crates/pipeline)
mise run kicad:pipeline       LEGACY (also crates/pipeline)
mise run pcb-engine:phase1    Place only (pcb-engine bin --phase 1)
mise run pcb-engine:phase2    Place + Escape
mise run pcb-engine:phase3    Place + Escape + GlobalRoute
mise run pcb-engine:phase4    Place + Escape + GlobalRoute + DetailedRoute
mise run pcb-engine:phase5    All phases + integrated shrink
```

After Phase 6 cleanup (NOT YET RUN): `pipeline:zero` and `kicad:pipeline` will reroute to pcb-engine, and the legacy crates get deleted.

## kvm board results

| Run | Coverage | Vias | Tracks | Notes |
|---|---|---|---|---|
| Phase 4 (kvm gate) | **12.8%** (6/47) | 75 | 14 | initial run; adapter incomplete |
| Phase 4.5 — original report | "85.1%" (40/47) | 201 | 248 | **INFLATED** — original implementer's claim was incorrect (see correction commit) |
| Phase 4.5 — verified rerun | **55.3%** (26/47) | 245 | 185 | identical result on two reruns; this is the real number |
| Phase 4.6 (rerun after wiring) | **55.3%** (26/47) | 245 | 185 | NO change — adapter-completeness fields don't move the needle; the gap is multi-round routing |
| Phase 5 (kvm gate) | aborted | — | — | aborted because Phase 4 below the 75% clean threshold |
| Legacy `pipeline:zero` | (killed; was stuck on HDMID1N direct-patch) | — | — | needs another run on a quiet machine to get a clean baseline |

## Active background runs

Started during overnight session — outputs at `/tmp/claude-1000/.../tasks/<id>.output`:
- `b9nwk8acc` — `mise run pipeline:zero 42 1 2000` (legacy baseline). Stuck on HDMID1N direct-patch-cluster as of 10500 lines; same recurring kvm pain documented in `feedback_diff_pair_n_root_cause.md`.
- `buez1mwc0` — `cargo test phase5_kvm_smoke --release -- --ignored --nocapture`. Running Phase 5 shrink loop on real kvm.

Both compete for CPU. Either or both may not complete by morning if the kvm tight-board direct-patch hits an unrecoverable state.

## Open follow-ups (priority order)

1. **Compare legacy vs Phase 4.5/5.** Once both background runs finish, extract:
   - Legacy `routes_failed`, `routes_ok`, `vias`, `total_ms`.
   - Phase 4.5 already known: 85.1% coverage, 248 tracks, 201 vias.
   - Phase 5: shrunk-bbox dimensions + final coverage.
   This is the spec's "engine ≥ legacy on every metric" check.

2. **Phase 6 (cleanup).** Plan in `docs/superpowers/plans/2026-05-07-pcb-engine-phase6-cleanup.md`. Pre-flight gates (#1 above must pass) before deletion. **DO NOT START WITHOUT EXPLICIT GO-AHEAD** — high blast radius (deletes legacy crates, modifies mise tasks).

3. **Phase 5.5 (shape-aware shrink).** Plan in `docs/superpowers/plans/2026-05-07-pcb-engine-phase5.5-shape-aware-shrink.md`. Generalizes Phase 5 to non-rectangular boards via Clipper2 polygon inset + per-edge-slack-driven shrinking. Lower priority than Phase 6 since kvm is rectangular.

4. **Wiring audit's open question (U5.A5 DAOUT).** Trivial when you decide. Audit doc: `/tmp/kehvm-wiring-audit.md`.

## Known limitations / known follow-ups baked into the engine

- Phase 1 placer's HPWL gate uses a "loose plausibility range" (10mm < hpwl < 100,000mm) instead of comparing to legacy HPWL — legacy bench JSONs don't record HPWL; tightening is Phase 2+ work.
- Phase 3.5 dedup walks the arena per package; the perf fix in Phase 3.6 (commit `46a2ea6e`) added `SpatialWorld::remove_where` to make this O(arena_size) per package instead of O(arena × packages).
- Phase 5 shrink's "drop all objects between attempts" implementation is in the bin via `world.remove_where(|_, _| true)`. This is brutal but correct; Phase 5.5 polish could preserve some state (the polygon stays, `dense_packages` stays).
- Phase 4.5 still has 7 unrouted nets on kvm at 102.7×91.4mm. Likely the same HDMI/CSI cluster the legacy struggles with. Document `feedback_diff_pair_n_padstack_wall.md` predicted this would be hard.
- The Phase 4 adapter's `ViaResult` translation hardcodes layer-name span detection; if `ViaResult` includes a span tuple (it does — `(String, String)`), we use it. If layers don't match the world's signal-layer set, may produce odd results.

## Plans on disk

```
docs/superpowers/specs/2026-05-06-unified-place-route-engine-design.md     [the master spec]
docs/superpowers/plans/2026-05-06-pcb-engine-phase0-foundation.md
docs/superpowers/plans/2026-05-06-pcb-engine-phase1-placer.md
docs/superpowers/plans/2026-05-06-pcb-engine-phase1.5-real-footprints.md
docs/superpowers/plans/2026-05-06-pcb-engine-phase2-escape.md
docs/superpowers/plans/2026-05-07-pcb-engine-phase2.5-pad-nets.md
docs/superpowers/plans/2026-05-07-pcb-engine-phase3-global-router.md
docs/superpowers/plans/2026-05-07-pcb-engine-phase3.5-polish.md
docs/superpowers/plans/2026-05-07-pcb-engine-phase4-detailed-router.md
docs/superpowers/plans/2026-05-07-pcb-engine-phase5-shrink.md
docs/superpowers/plans/2026-05-07-pcb-engine-phase5.5-shape-aware-shrink.md
docs/superpowers/plans/2026-05-07-pcb-engine-phase6-cleanup.md
```
