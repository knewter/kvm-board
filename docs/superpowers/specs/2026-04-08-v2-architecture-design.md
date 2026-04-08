# V2 Pipeline Architecture: Unified Rust Place-and-Route

## Goal

Replace the current multi-language, multi-process pipeline with a unified Rust binary that does placement, BGA fanout, routing, and power via placement in one process. Eliminate grid-based routing entirely in favor of continuous-coordinate visibility-graph routing with push-and-shove. Fix the 8 remaining failed BGA nets. Reduce total codebase by ~3500 lines.

## Current State

- **0 shorts, 8 failed nets** (HDMICN, XTAL_IN, DDC_SDA/SCL, I2C_SDA/SCL, AVDD12_FILT, AVDD33_FILT)
- Pipeline takes ~1400s (3 rounds × ~400s routing)
- Grid router (3147 lines) requires 2 post-processing passes to fix quantization errors
- Two Python placer implementations (GPU, ~1150 lines combined) for 53 components
- 446 lines of dead convergence code
- Python↔Rust boundary via JSON files and subprocess

## Architecture

### New Rust Binary (`crates/router/src/bin/route.rs`)

Single binary that accepts a design TOML + constraints TOML and produces a routed KiCad PCB:

```
route kehvm.toml --constraints constraints.toml --output board.kicad_pcb \
      --failed-nets "CSI_D1N,DDC_SDA" --net-weights "CSI_D1N:5.0"
```

Internally:
1. SA placement (`placer.rs`)
2. BGA fanout (first routing phase in `router_engine.rs`)
3. General routing (VG + push-and-shove in `router_engine.rs`)
4. Power via drops (`power_vias.rs`)
5. KiCad PCB export

### 1. Placer (`placer.rs`, ~400 lines)

Simulated annealing on CPU. Objectives:
- HPWL wirelength
- Overlap penalty (drives legalization)
- Net crossing penalty (Cypress-style Bezier parameter)
- RUDY congestion estimation

Moves: random displacement, random rotation (0/90/180/270), random swap. Geometric cooling schedule. Hard constraints for fixed components, board boundary, BGA keepouts.

Target: <1s for 53 components. No GPU, no PyTorch.

### 2. Router Engine (`router_engine.rs`, ~1200 lines)

Continuous-coordinate visibility-graph router with push-and-shove.

**Obstacle model**: Minkowski-inflated rectangles (`Rect` with net and layer). Pads, vias, and routed traces are all `Rect` obstacles. No grid arrays, no `blocked_vias`, no `trace_blocked`.

**Spatial index**: R-tree (`rstar` crate) for O(log N + k) obstacle queries. Replaces flat `Vec` scan and grid cell arrays.

**Search**: A* on VG nodes (obstacle corners + pin positions). Same algorithm as current `route_vg()` in `continuous_router.rs`.

**Push-and-shove**: When VG A* fails, try displacing existing traces laterally (FreeRouting-style forced insertion). For each blocking trace:
1. Compute minimum lateral displacement to clear the proposed path
2. Check if displaced trace still clears all other obstacles
3. If yes, displace and route. Recursive up to depth 5.

**PathFinder negotiation**: History cost on VG edges (not grid cells). Nets that share space get increasing cost. Rip-up-and-reroute with failed-first ordering + congestion-aware sort.

**Via placement**: Continuous coordinates. Via is a circle obstacle inflated by clearance, added to R-tree. Clearance checked geometrically against all nearby obstacles — no grid-based exclusion zones.

**Multi-layer**: Layer-aware obstacle filtering. Via transitions checked against all layers. Layer preferences from config.

**Parallel routing**: Rayon for independent net batches (non-overlapping bounding boxes). VG construction + A* per net is embarrassingly parallel when nets don't interact.

### 3. BGA Fanout (integrated into router_engine.rs)

First phase of routing, not a separate module. Fixes for the 8 failed nets:

**Net classification**: `classify_net()` checks if a net has pins on components outside the BGA. Nets like AVDD33_FILT connecting to external ferrite beads → Signal, not Power. Rule: if `upper.starts_with("AVDD")` but net has external component pins → Signal.

**Diff pair co-routing**: Detect P/N pairs by net name pattern. Both pins escape same direction, same layer, controlled spacing. Pre-assign all pair escapes before generating routes (KiCadRoutingTools `assign_pair_escapes` pattern).

**Cumulative via stagger**: Per-direction exit counter. Each escape via offset by `exit_count * (via_diameter + clearance)`. No binary odd/even — every via gets a unique position.

**Channel occupancy**: Track `(channel, layer)` usage. Prevent two non-pair signals from sharing same channel+layer. KiCadRoutingTools pattern.

**Layer list from config**: Signal layers from `RoutingConfig.signal_layers`, not hardcoded. Current code assigns to In1.Cu (GND plane) — fixed by using config.

### 4. Power Vias (`power_vias.rs`, ~300 lines)

Port `add_power_vias.py` to Rust. Runs after routing completes:
- GND pad vias: for each GND SMD pad, place via to GND plane (In2.Cu)
- GND stitching: 15mm grid connecting zone fills to GND plane
- Power via drops: at +3V3/+1V2/+2V5 SMD pads, via to power plane (In3.Cu)

Clearance checking uses the same R-tree spatial index as the router. No stale-PCB re-parse needed since everything is in the same process.

### 5. Pipeline Orchestrator (`fast_loop.py`, simplified)

```python
for round in range(3):
    # 1. Place + route (single Rust binary call)
    result = subprocess.run([
        "route", design_toml, "--constraints", constraints_toml,
        "--output", pcb_path,
        "--failed-nets", ",".join(failed_nets),
        "--net-weights", encode_weights(weights),
    ])

    # 2. Embed footprints + 3D models (still Python — KiCad library parsing)
    embed_footprints_in_pcb(pcb_path)
    add_models_to_pcb(pcb_path)

    # 3. DRC
    drc = run_kicad_drc(pcb_path)

    # 4. Feedback
    failed_nets, weights = extract_feedback(drc)
    if not failed_nets:
        break

    # 5. Render
    render(pcb_path)
```

### Files Deleted (~5985 lines)

| File | Lines | Reason |
|---|---|---|
| `grid_router.rs` | 3147 | Replaced by `router_engine.rs` |
| `continuous_router.rs` | 405 | Absorbed into `router_engine.rs` |
| `trace_nudge.rs` | 334 | No longer needed (no grid quantization) |
| `add_power_vias.py` | 504 | Moved to Rust `power_vias.rs` |
| `analytical.py` | 649 | Superseded by Rust SA placer |
| `fast_placer.py` | 268 | Superseded by Rust SA placer |
| `fast_grad.py` | 232 | Superseded by Rust SA placer |
| `convergence.py` | 446 | Dead code (never called from fast_loop.py) |

### Files Created (~2500 lines)

| File | Lines | Purpose |
|---|---|---|
| `placer.rs` | ~400 | SA placement with orientation optimization |
| `router_engine.rs` | ~1200 | VG router with push-and-shove + PathFinder |
| `power_vias.rs` | ~300 | GND/power via placement |
| `bin/route.rs` expansion | ~600 | Unified place+route CLI |

### Dependencies

**Added**:
- `rstar` — R-tree spatial index
- `rand` — SA placer random moves
- `rayon` — already present, for parallel net routing

**Removed** (from pipeline, not crate):
- PyTorch/CUDA — no longer needed for placement
- NumPy — no longer needed

### Testing

**Unit tests**:
- `placer.rs`: SA converges, orientation works, constraints respected
- `router_engine.rs`: VG pathfinding, push-and-shove, PathFinder convergence, via clearance
- BGA fanout: diff pair co-routing, cumulative stagger, AVDD_FILT classification, channel occupancy

**Integration test**:
- Place + route kehvm.toml, assert 0 shorts and ≤3 failed nets

### Success Criteria

- 0 shorts (maintain current achievement)
- ≤3 failed nets (down from 8)
- Total pipeline time <60s (down from ~1400s)
- Codebase reduced by ~3500 lines
- No Python/GPU dependency for core place+route
