# Placer V2 — Occupied-Rectangles Architecture

## Problem

The V1 placer uses zone subdivision: board -> zones -> shrunk zones -> subdivided slices. Each group gets a fraction of a fraction. With connectors eating 19mm from top, cartouche eating 22mm from bottom-right, and 5+ groups sharing the center, slices become too small. Clearances are hardcoded. Components never rotate. Space under socketed modules is wasted.

## Solution

Replace zone subdivision with a running `PlacementState` that tracks occupied rectangles. Every placement phase adds to the same state. Groups find free space dynamically via maximal-rectangles search. Manufacturing constraints, component rotation, and height clearance are first-class concerns.

## Core Data Model — `placer/occupied.py`

```python
@dataclass
class OccupiedRect:
    x: float
    y: float
    w: float
    h: float
    name: str
    max_height: float | None = None  # None = solid block; value = roof clearance (mm)

class PlacementState:
    board_w: float
    board_h: float
    mfg: ManufacturingConstraint
    occupied: list[OccupiedRect]

    def place(self, name, x, y, w, h, max_height=None) -> OccupiedRect
    def is_free(self, x, y, w, h, component_height=None) -> bool
    def find_free_rect(
        self,
        min_w: float,
        min_h: float,
        component_height: float | None = None,
        preferred_region: tuple[float, float, float, float] | None = None,
        margin: float | None = None,  # None = use mfg.min_component_clearance
    ) -> tuple[float, float, float, float] | None
    def free_rects(
        self,
        min_w: float = 0,
        min_h: float = 0,
        component_height: float | None = None,
    ) -> list[tuple[float, float, float, float]]
```

### Behaviors

- `is_free()` checks all occupied rects. A rect with `max_height=3.0` does not block a component with `component_height=1.6` — it fits under the roof.
- `find_free_rect()` uses a maximal-rectangles algorithm. When `preferred_region` is set, searches that region first and falls back to the full board. Margin defaults to `mfg.min_component_clearance`.
- `free_rects()` returns all maximal free rectangles for debugging and visualization.
- `place()` adds an occupied rect and returns it.

### Height clearance

Socketed modules (ESP32, Duo S) create "roofed" space. The module body occupies the area between its headers but with a `max_height` — short SMD components (0402 caps, 0603 resistors) can be placed underneath, tall components cannot.

```python
# Module headers block everything
state.place("J_ESP32_L", x, y, w, h)
state.place("J_ESP32_R", x, y, w, h)
# Module body: roofed at 3mm clearance
state.place("ESP32_body", x, y, w, h, max_height=3.0)

state.is_free(x, y, 2, 1, component_height=1.6)  # True — 0402 fits
state.is_free(x, y, 2, 1, component_height=8.0)   # False — electrolytic doesn't
```

Default component heights by package (conservative estimates):
- 0402/0603: 0.5mm
- 0805/1206: 1.0mm
- SOT-23/SOT-223: 1.5mm
- SOIC-8/TSSOP: 2.0mm
- QFP/QFN: 1.5mm
- Electrolytic caps: 8.0mm
- Through-hole connectors: 10.0mm

These defaults can be overridden per footprint.

## Constraint System Extensions

### General exclusion anchoring

`exclude()` gains anchoring modes so reservations auto-compute from board geometry:

```python
# Raw coordinates (already works)
c.exclude("keep_out_1", x1=10, y1=10, x2=20, y2=20)

# Corner-anchored
c.exclude("cartouche", corner="bottom_right", width=30, height=22, margin=1.0)

# Edge-anchored — spans full edge with a depth
c.exclude("connector_clearance", edge="top", depth=5.0)

# Relative to a ref
c.exclude("usb_clearance", around="J3", margin=5.0)
```

All anchoring modes resolve to an `ExclusionZone` with absolute coordinates at placement time, once board dimensions and ref positions are known. The `ExclusionZone` dataclass gains optional fields:

```python
@dataclass
class ExclusionZone:
    name: str
    # Absolute bounds (filled in by resolver if using anchoring)
    x1: float | None = None
    y1: float | None = None
    x2: float | None = None
    y2: float | None = None
    # Anchoring (optional, alternative to absolute coords)
    corner: str | None = None       # "bottom_right", "top_left", etc.
    edge: str | None = None         # "top", "bottom", "left", "right"
    around: str | None = None       # ref designator
    width: float | None = None
    height: float | None = None
    depth: float | None = None      # for edge-anchored
    margin: float = 0.0
```

A resolver function converts anchored exclusions to absolute coords given `BoardConfig` and placed ref positions. This runs once, early in the pipeline.

### Manufacturing constraints

```python
c.manufacturing(
    # Placement rules
    min_component_clearance=0.5,     # mm between courtyards
    min_edge_clearance=0.3,          # mm from board edge to nearest pad
    min_via_to_edge=0.5,             # mm from board edge to nearest via

    # Routing rules (passed through to router)
    min_trace_width=0.15,            # mm
    min_trace_clearance=0.15,        # mm
    min_via_diameter=0.45,           # mm
    min_via_drill=0.2,              # mm
    min_annular_ring=0.13,           # mm

    # Fab preset (sets defaults, individual overrides still apply)
    fab="jlcpcb",
)
```

```python
@dataclass
class ManufacturingConstraint:
    min_component_clearance: float = 0.5
    min_edge_clearance: float = 0.3
    min_via_to_edge: float = 0.5
    min_trace_width: float = 0.15
    min_trace_clearance: float = 0.15
    min_via_diameter: float = 0.45
    min_via_drill: float = 0.2
    min_annular_ring: float = 0.13
    fab: str | None = None
```

Fab presets (`jlcpcb`, `pcbway`, etc.) provide defaults. Explicit values override preset defaults. `PlacementState` receives the manufacturing constraint at construction and uses `min_component_clearance` as the default margin for all free-space searches.

### Component orientation

The placer is free to rotate components unless constrained:

```python
# Edge connectors — rotation derived from side (already works)
c.edge("J1", side="top", ...)

# Groups — orientation per group or unconstrained
c.group("power", refs=["U3", "U4"], zone="center",
        stack="vertical", orientation="prefer_0")

c.group("passives", refs=["R1", "R2", "C5", "C6"], zone="center",
        stack="vertical")  # orientation=None → placer chooses
```

Orientation options:
- **`None`** (default) — placer picks from `[0, 90, 180, 270]` for best fit
- **`"fixed"`** — don't rotate
- **`"prefer_0"` / `"prefer_90"` / `"prefer_180"` / `"prefer_270"`** — try this first, allow others if it doesn't fit

The `GroupConstraint` dataclass gains:

```python
@dataclass
class GroupConstraint:
    name: str
    refs: list[str]
    zone: str
    stack: str
    spacing: float = 4.0
    orientation: str | None = None  # None, "fixed", "prefer_0", "prefer_90", etc.
```

**Rotation strategy for groups:**

1. Compute group bounding box at each candidate rotation (rotate all group passives the same way — 4 options)
2. For mixed-size groups, also try rotating individual large ICs vs small passives
3. Pick the rotation combo that best fits the available free rect
4. For `"prefer_X"`, try preferred first, explore others only on failure

Heuristic, not exhaustive: for N passives, try 4 uniform rotations, not 4^N combos.

## Group Placement — `placer/groups.py` rewrite

```python
def place_group(
    group: GroupConstraint,
    state: PlacementState,
    fp_sizes: dict[str, tuple[float, float]],
    component_heights: dict[str, float] | None = None,
) -> list[tuple[str, float, float, float]]:  # [(ref, x, y, rotation), ...]
```

Algorithm:

1. Determine candidate rotations from `group.orientation`.
2. For each candidate, compute the group bounding box (stacked with `group.spacing`).
3. Compute `preferred_region` from `group.zone`:
   - `"under_module:ESP32"` -> rect between ESP32 headers (from module positions in state)
   - `"center"` -> rect between innermost module headers
   - `"top_strip"` -> full width, top 20mm (or configurable)
   - Any other name -> look up named region
4. Call `state.find_free_rect(min_w, min_h, preferred_region=..., component_height=...)`.
5. If no fit with preferred rotation, try other rotations.
6. If no fit in preferred region, try full board.
7. Stack components within the found rect using existing horizontal/vertical logic.
8. Register each component individually via `state.place(ref, x, y, w, h)`.

Zone names become region-computing functions, not pre-computed `PlacementZone` objects. They resolve from current board state and module positions.

## Near-Constraint Placement — `placer/near.py` update

Minimal change — already does radial search with occupied-rect avoidance:

```python
def place_near(
    target_pos: tuple[float, float],
    fp_size: tuple[float, float],
    max_distance: float,
    state: PlacementState,          # replaces occupied: list[tuple]
    component_height: float = 2.0,
) -> tuple[float, float] | None:
```

`_overlaps_any()` becomes `not state.is_free(...)`. Ring search and angular sampling unchanged.

## Layout Orchestration — `layout_board.py` changes

| Phase | V1 | V2 |
|-------|----|----|
| 1 | Board outline | Unchanged |
| 2 | Read geometry | Unchanged, also extract component heights |
| 3 | Place modules | `state.place()` headers + `state.place(body, max_height=...)` |
| 3b | Compute cartouche, raw exclusion | Resolve anchored exclusions -> `state.place()` |
| 4 | `compute_zones()` | **Deleted** |
| 5 | Place edge connectors | Same, plus `state.place()` each connector |
| 5b | Shrink zones by subtracting connectors | **Deleted** |
| 6 | Subdivide zones, `place_group()` per slice | `place_group()` with `state.find_free_rect()` |
| 7 | `place_near()` with ad-hoc occupied list | `place_near()` with `state` |
| 8 | Copper zones | Unchanged |
| 9 | Silkscreen | Reads cartouche bounds from `state` by name lookup |
| 10 | Verify | Unchanged, can also cross-check against `state` |

Phases 4 and 5b are eliminated. Zone computation and shrinking are replaced by the running `PlacementState`.

## Files Changed

| File | Action | Description |
|------|--------|-------------|
| `placer/occupied.py` | NEW | `OccupiedRect`, `PlacementState`, maximal-rectangles algorithm |
| `placer/groups.py` | REWRITE | Use `PlacementState`, rotation search, region-based zone resolution |
| `placer/near.py` | UPDATE | Replace `occupied` list with `PlacementState` |
| `placer/zones.py` | DEPRECATE | Region-computing functions move into `PlacementState` or a small resolver |
| `constraints.py` | EXTEND | Anchored exclusions, `ManufacturingConstraint`, `orientation` on groups |
| `layout_board.py` | SIMPLIFY | Remove phases 4/5b, thread `PlacementState` through all phases |
| `board_config.py` | UNCHANGED | |
| `placer/edge.py` | UNCHANGED | |
| `placer/silkscreen.py` | MINOR | Read cartouche bounds from state instead of separate zone |
| `placer/verify.py` | MINOR | Optionally cross-check against `PlacementState` |

## What Stays the Same

- `edge.py` — geometry-aware edge placement is orthogonal to space management
- `silkscreen.py` — rendering logic unchanged, just receives cartouche bounds differently
- `verify.py` — pad-bounds and overlap checks unchanged
- `board_config.py` — dimensions, stackup, theme unchanged
- The fluent builder pattern on `Constraints`
- The 10-phase structure of `layout_board.py` (phases renumber but the flow is the same)

## Future (not in this spec)

Phases 2-4 from the original V2 design doc (arbitrary shape reservation, decorative routing, copper art, trace density zones) build on top of this foundation. `PlacementState` is designed to support them:
- SVG import -> polygon -> occupied rect (bounding box)
- Decorative route waypoints stored as constraints, passed to router
- Copper art rendered to layers via kipy
