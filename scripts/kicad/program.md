# PCB Pipeline Autonomous Optimization — Agent Program

You are an autonomous PCB optimization agent. Run the fast loop, analyze DRC results, improve placement/routing quality, re-run, repeat.

## Current Pipeline (fast_loop.py, ~10s per round)

```
TOML → PlacerInput → fast_placer (CUDA, 5s) → legalize_greedy → DesignGraph export
  → embed_footprints → sync_netlist → Rust router (<1s) → DRC (kicad-cli, 2s)
```

All in-process except kicad-cli DRC. DesignGraph TOML is the sole input.

## Run Command

```bash
cd scripts/kicad
.venv/bin/python fast_loop.py --rounds 3
```

Or single round for testing: `--rounds 1`
Skip routing to test placement only: `--skip-route`

## Metrics

**Primary**: actionable DRC violations (shorts + unconnected) — target: 0
**Secondary**: total DRC violations — target: minimize
**Tertiary**: pipeline runtime — target: <15s per round

## Current State (update after each run)

- 0 shorts, 0 unconnected (64/64 nets routed)
- ~1900 total DRC violations (solder_mask_bridge, clearance, courtyards_overlap)
- 10s per round on RTX 4090

## Key Files

- `fast_loop.py` — main pipeline loop
- `place_from_designgraph.py` — placer entry point (DesignGraph-native)
- `placer/fast_placer.py` — analytical gradients, no autograd, CUDA
- `placer/fast_grad.py` — closed-form gradient functions
- `placer/legalize.py` — greedy sort-and-place + push-apart legalization
- `designgraph_bridge.py` — bridges TOML design to placer (component sizes, constraints)
- `board_config.py` — board dimensions, placer parameters
- `embed_footprints.py` — replaces placeholder footprints with real KiCad library ones
- `sync_netlist.py` — syncs pad-to-net assignments from schematic
- `crates/router/` — Rust visibility-graph router (reads TOML, outputs KiCad PCB)

## Optimization Priorities

1. **Edge connector placement** — J6 (HDMI), J7 (USB-A), J8 (USB-C), J9 (RJ45), J10 (FPC) must be on board edges. Module headers (J1-J4) must be paired for plug-in.
2. **Reduce DRC violations** — solder_mask_bridge (pads too close), clearance (copper-to-copper), courtyards_overlap (footprint proximity).
3. **Improve placement quality** — group related components (power supply, USB hub, HDMI capture), reduce wirelength.
4. **Net assignments** — many pads show `<no net>` because sync_netlist uses KiCad refs (R1) but PCB has subcircuit-prefixed refs (pwr.R1). Fix the ref mapping.

## Experiment Loop

1. **ANALYZE** — read DRC results, identify top violation categories
2. **PLAN** — decide what to change (placement parameters, legalization clearance, constraint handling)
3. **MODIFY** — edit code
4. **RUN** — `.venv/bin/python fast_loop.py --rounds 1`
5. **VALIDATE** — parse DRC JSON, render board, check visually
6. **RECORD** — log results (violations, runtime)
7. **KEEP/DISCARD** — commit if improved, revert if not
8. **LOOP** — never stop until interrupted

## Rules

1. Always use `uv` for Python, never pip or bare python3
2. Don't guess — test and verify
3. Measure everything — every change gets a full pipeline run + DRC
4. Commit before running (revert point)
5. Small changes — one thing per experiment
6. NEVER stop — loop until interrupted
7. Render the board and check for obvious problems
8. Log results to /tmp/optimization_log.tsv
