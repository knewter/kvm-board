# pcb-engine

Unified PCB place-and-route engine. Replaces the loose `pcb-placer` + `pcb-pipeline` split with one orchestrator over a shared `SpatialWorld` model.

## CLI usage

```
cargo run --release -p pcb-engine --bin pcb-engine -- \
  --phase <0|1|2|3|4|5> \
  --seed <SEED> \
  --design <hardware/design/your-board.toml> \
  [--footprint-dir <PATH>]... \
  --out <output.kicad_pcb>
```

Phase numbers:

| Phase | What runs | Typical kvm runtime |
|---|---|---|
| 0 | Scaffold no-op (sanity check) | <1s |
| 1 | Routability-aware placer | ~130s |
| 2 | Phase 1 + escape allocator | ~131s |
| 3 | Phase 2 + global router (PathFinder) | ~132s |
| 4 | Phase 3 + legacy detailed router | ~5min |
| 5 | Phase 4 + integrated shrink (up to 12 attempts) | up to ~60min |

Footprint dirs default to `/usr/share/kicad/footprints` and `~/.local/share/kicad/footprints` if not specified. Pass `--footprint-dir` once per directory to override.

## Mise tasks

```
mise run pcb-engine:phase1 [SEED]    # Phase 1 only
mise run pcb-engine:phase2 [SEED]    # +escape
mise run pcb-engine:phase3 [SEED]    # +global router
mise run pcb-engine:phase4 [SEED]    # +detailed router
mise run pcb-engine:phase5 [SEED]    # +shrink
```

Output goes to `/tmp/kvm-bench/<phase>-<timestamp>/board.kicad_pcb`.

## Architecture

```
┌─────────────────────────────────────────────────────────────┐
│  pcb-world :: SpatialWorld                                  │
│  • Components, Pads, Tracks, Vias, PlaneDrops, Reservations │
│  • G-cell grid (per-cell + per-edge demand/history)         │
│  • Failure heatmap                                          │
│  • Board edge polygon + SDF                                 │
│  • Snapshot/rollback                                        │
└─────────────────────────────────────────────────────────────┘
       ▲              ▲              ▲              ▲
       │              │              │              │
   pcb-placer-v2   pcb-escape   pcb-global-router  pcb-detailed-router
   (analytical    (BGA/connector  (FastRoute +    (adapter to
    placer +       escape         PathFinder       legacy
    routability    allocator)     loop)            crates/router)
    cost terms)
       ▲              ▲              ▲              ▲
       └──────────────┴──────────────┴──────────────┘
                              │
                       pcb-engine
                       (Orchestrator + Bin + Phase 5 driver)
```

All five solver stages implement `pcb_world::StageTrait` and read/mutate one `SpatialWorld`. Phase 5 wraps stages 1-4 in a shrink loop with snapshot/rollback per attempt.

## Library API

```rust
use pcb_engine::{Orchestrator, OrchestratorConfig};
use pcb_engine::phase5::{run_phase5_shrink, Phase5Report};
```

The `phase5` module exposes:
- `run_phase5_shrink(world, dg, footprint_dirs, knobs, budget) -> Phase5Report`
- `run_phases_1_through_4_inline(world, dg, footprint_dirs, knobs) -> (bool, f64)`

Both are deterministic given `(dg, seed, knobs)`.

## Development

- See `docs/superpowers/specs/2026-05-06-unified-place-route-engine-design.md` for the master spec.
- See `docs/pcb-engine-status.md` for current build status + open follow-ups.
- See `docs/superpowers/plans/2026-05-0[67]-pcb-engine-phase*.md` for per-phase implementation plans.
- Tags `pcb-engine-phase{0..5}` mark each completed phase.

## Tests

```
cargo test --workspace                                       # All unit tests (fast, <1min)
cargo test -p pcb-detailed-router --test kvm_smoke_test \    # Phase 4 kvm gate (~5min)
  --release -- --ignored --nocapture
cargo test -p pcb-detailed-router --test kvm_phase5_smoke_test \   # Phase 5 kvm gate (~60min)
  --release -- --ignored --nocapture
```

The kvm gates require KiCad's standard footprint libraries installed on the system.
