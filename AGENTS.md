# PCB Design Automation — Agent Instructions

## Python Rules

**ALWAYS use `uv` for Python.** Never use `pip`, `pip install`, `python -m pip`, or bare `python3`. Use:
- `uv run script.py` — run a script with dependencies
- `uv pip install <pkg>` — install into current venv
- `uv venv` — create virtualenvs
- Inline script dependencies use `# /// script` metadata (PEP 723)

## Philosophy

Treat PCB design like software engineering. The user provides aesthetic direction and functional feedback. Everything else is automated. No manual KiCad steps except reviewing renders.

## PCB Pipeline

```
gen_schematics.py → sync_netlist.py → layout_board.py → route_board.py → kicad-cli drc → kicad-cli render
(circuit + constraints)  (sch→pcb nets)    (placement)       (routing)        (validation)     (output)
```

All steps are scripted. `mise run kicad:build` runs the full pipeline end-to-end.

- **`gen_schematics.py`** — generates all `.kicad_sch` files from Python; defines placement constraints via `kvm_constraints()`
- **`sync_netlist.py`** — syncs pad-to-net assignments from schematic to PCB (no pcbnew needed)
- **`layout_board.py`** — file-based PCB editor (`PCBEditor`); reads constraints, executes placement pipeline
- **`run_routing_pipeline.py`** — multi-step routing: BGA fanout → diff pairs → power → single-ended → fallback
- **`convergence.py`** — automatic placement↔routing↔DRC feedback loop
- **`validate_board.py`** — programmatic DRC + overlap detection + renders
- **`add_power_vias.py`** — per-GND-pad vias + power plane via drops (runs pre-routing)

## Rust Crates

- **`crates/designgraph/`** — unified data model: TOML→DesignGraph→KiCad export. PyO3 bindings.
- **`crates/router/`** — visibility-graph router with A* + congestion negotiation.

Build: `cargo build --workspace`
Test: `cargo test --workspace`
Python bindings: `cd crates/designgraph && maturin develop --features python` (use uv-managed Python)

## Key Files

- `hardware/design/kehvm.toml` — hierarchical TOML board definition (7 subcircuits)
- `hardware/constraints.toml` — placement constraints + routing steps
- `scripts/kicad/board_config.py` — board dimensions, layer stackup, placer parameters
- `scripts/kicad/placer/analytical.py` — PyTorch analytical placer (Nesterov GD)
- `scripts/kicad/placer/silkscreen.py` — collision-aware label placement
- `scripts/kicad/program.md` — autonomous optimization loop protocol

## Board Specifications

- 120mm × 92mm, 4-layer
- F.Cu / B.Cu: Signal routing + GND pour
- In1.Cu: GND plane (solid copper)
- In2.Cu: +3V3 plane
- Per-GND-pad vias connect F.Cu pads to In1.Cu plane

## Anti-Patterns — Do NOT

- Use `pip` or `python3` directly — always `uv run` or `uv pip`
- Hard-code pin positions — use `_extract_pin_positions()` from symbol library
- Edit `.kicad_pcb` files manually — use `PCBEditor` or routing tools
- Skip netlist sync after schematic changes — run `sync_netlist.py`
- Use blanket GND stitching grids — use per-pad targeted vias
- Run routing without pre-placing GND/power vias
- Place labels without collision checking
