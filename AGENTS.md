# PCB Design Automation — Agent Instructions

## Philosophy

Treat PCB design like software engineering. The user provides aesthetic direction and functional feedback. Everything else is automated. No manual KiCad steps except reviewing renders.

## PCB Pipeline

```
Circuit definition (code) → Netlist → Placement (kipy/pcbnew) → Zones → Fill → Route → DRC → Render → User review
```

All steps are scripted. Target: `mise run kicad:build` runs the full pipeline.

## Available APIs

### kipy (KiCad IPC API) — works now
- Real-time communication with running KiCad instance via `from kipy import KiCad`
- Placement, zone creation, board outline, silkscreen text, zone refill
- Item queries, bounding boxes, footprint updates
- **Cannot** do: Specctra export/import, interactive routing, DRC

### pcbnew Python module — requires kicad-git rebuild
- Direct board manipulation without running KiCad GUI
- `pcbnew.ExportSpecctraDSN()`, `pcbnew.ImportSpecctraSES()`
- Full routing API, DRC, netlist loading
- **Enable with**: rebuild kicad-git adding `-DKICAD_SCRIPTING_WXPYTHON=ON` to cmake (patched PKGBUILD in `kicad-git/`)

### Freerouting (Java autorouter) — fallback
- `mise run kicad:route` — Specctra DSN/SES exchange
- Use `-mt 1` (multi-threaded optimization has bugs)
- Known issues: NullPointerExceptions on inner layer vias, ~80-85% completion typical
- Good for initial pass, hand-route remainder

## Smart Placement Rules

When placing components, ALWAYS:

1. **Read footprint geometry first** — `board.get_item_bounding_box(fp)` and pad positions to calculate placement. NEVER guess Y/X values.
2. **Edge connectors**: Find pad min/max positions, ensure all pads ≥0.3mm inside board edge. Check for PCB Edge markers (grep kicad_pcb for `"PCB Edge"` text, compute offset from footprint center accounting for rotation).
3. **Rotation awareness**: After rotating 180°, pad Y offsets flip. Re-verify all pad positions.
4. **Module sockets**: Dual-row headers (2x13, 2x20), space by module width (~25mm for ESP32/DuoS).
5. **Clearance**: ≥2mm between connector bounding boxes and nearest components. After placing connectors, shift component groups down/away to clear.
6. **Zones**: Always create GND plane (In1.Cu), power plane (In2.Cu), GND pour (F.Cu, B.Cu).
7. **Fill zones**: Call `board.refill_zones()` after zone creation.
8. **Verify programmatically**: After ALL placement, check every pad is inside board outline. Print violations. Never ask user to visually verify what can be checked in code.

## Silkscreen (USGC Aesthetic)

Follow `docs/design-aesthetic.md`. For PCB silkscreen specifically:

- **JetBrains Mono** always
- **Uppercase** labels with letter-spacing
- **USGC part-number convention**: `KV-01 HDMI IN`, `KV-02 PWR`, etc.
- **Engineering cartouche** in bottom-right: ruled box with title (kehVM), description, REV, DATE cells
- Board name must be visible when modules are seated (not under socketed modules)
- Back silkscreen: board name + `KVM.DBA.WTF` + `OPEN HARDWARE`

## Board Specifications

- 100mm × 80mm, 4-layer
- F.Cu / B.Cu: Signal routing + GND pour
- In1.Cu: GND plane (solid copper pour)
- In2.Cu: +3V3 plane (dominant power rail)
- Board origin offset on A4 page: (98, 55) mm

## Key Files

- `scripts/kicad/place_components.py` — Full placement pipeline via kipy IPC
- `kicad-git/PKGBUILD` — Patched AUR PKGBUILD with Python scripting enabled
- `mise.toml` — Task definitions including `kicad:route`, `kicad:pcbnew`, `kicad:cli`

## Iteration Pattern

1. Modify placement script
2. Run script (kipy talks to live KiCad)
3. Verify programmatically (pad positions, bounding boxes, clearances)
4. Render with `kicad-cli pcb render` to confirm visually
5. Only show user when confident — minimize back-and-forth

## Anti-Patterns — Do NOT

- Guess connector positions — calculate from footprint pad geometry
- Place components without checking overlap with connectors
- Create zones without filling them
- Rely on Freerouting for power nets — use copper pours
- Ask user to press B, export DSN, or do manual steps — automate it
- Show user screenshots for every small change — batch verify first
- Use Freerouting as sole routing solution — it has bugs, prepare for partial results

## Future Direction (kache/autocuro-inspired)

1. **Code-first circuit definition** — define components, nets, placement constraints in Python (circuitd pattern). Replace schematic editor for iteration speed.
2. **pcbnew scripting for routing** — use KiCad's built-in router via Python API instead of Freerouting. Eliminates DSN/SES roundtrip and all Freerouting bugs.
3. **LLM-assisted placement** — feed datasheets + design notes to agent, auto-group components, apply layout rules via IPC.
4. **Full pipeline**: `mise run kicad:build` does everything from netlist to routed board with DRC passing.
