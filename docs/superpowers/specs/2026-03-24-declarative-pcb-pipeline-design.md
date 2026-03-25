# Declarative PCB Pipeline Design Spec

## Overview

Replace the manual KiCad placement/routing workflow with a fully automated, code-first pipeline. The user provides circuit definition with placement constraints and aesthetic preferences. Everything from schematic generation to routed board is automated via `mise run kicad:build`.

## Goals

- `gen_schematics.py` is the single source of truth for circuit AND placement intent
- Changing board size recalculates all placement automatically (no hardcoded coordinates)
- Full pipeline: gen schematics → place components → create zones → route → DRC → render
- USGC-style silkscreen driven by board theme config
- Agent-refinable: an LLM agent can modify the circuit definition and re-run the pipeline

## Constraint Language

Components in `gen_schematics.py` get placement metadata:

- **edge(ref, side, align)** — connector on board edge (top/bottom/left/right), with alignment mode (pcb_edge_marker, flush, inset)
- **group(name, refs, zone, stack, spacing)** — components placed together as a unit in a named zone
- **near(ref, target, max_distance)** — proximity constraint (caps near their IC)
- **module(name, headers, spacing, edge)** — dual-header socket with known inter-header spacing
- **label(ref, text)** — USGC-style silkscreen label

## Pipeline Architecture

```
gen_schematics.py → .kicad_sch → layout_board.py → .kicad_pcb → KiCadRoutingTools → DRC → render
```

### layout_board.py — Smart Placer

Phases:
1. Board outline + module sockets (fixed anchors)
2. Compute zones from board size + module positions
3. Edge connectors (footprint-geometry-aware, auto-rotation)
4. Component groups (packed into assigned zones)
5. Near constraints (proximity placement)
6. Unplaced components (fill remaining space)
7. Zones (GND/power planes, pours)
8. Silkscreen (cartouche + labels from constraints)
9. Zone fill
10. Verify (all pads inside board, no overlaps)

### Board Config

```python
BOARD = {
    "width": 100, "height": 80, "layers": 4,
    "origin": (98, 55),
    "stackup": {"F.Cu": "signal+GND", "In1.Cu": "GND", "In2.Cu": "+3V3", "B.Cu": "signal+GND"},
    "theme": {"font": "JetBrains Mono", "name": "kehVM", "rev": "0.1",
              "url": "KVM.DBA.WTF", "style": "usgc"},
}
```

### Routing

KiCadRoutingTools (Rust A* autorouter) routes signal nets. Power nets handled by copper pours + stitching vias.

### Validation

`kicad-cli pcb drc --format json --exit-code-violations`

## Mise Tasks

- `kicad:gen` — generate schematics
- `kicad:layout` — smart placement
- `kicad:route` — autoroute signal nets
- `kicad:drc` — design rule check
- `kicad:render` — 3D render
- `kicad:build` — full pipeline

## Available APIs

- **kipy** — placement, track/via creation, zone creation, zone fill (requires KiCad running or `kicad-cli api-server`)
- **KiCadRoutingTools** — Rust A* CLI autorouter, edits .kicad_pcb directly
- **kicad-cli** — DRC, rendering, Gerber export, headless API server

## Aesthetic

All silkscreen follows `docs/design-aesthetic.md` (USGC industrial-catalog functionalism). Engineering cartouche with ruled lines in bottom-right clear zone. JetBrains Mono, uppercase tracked labels, KV-xx part numbers.
