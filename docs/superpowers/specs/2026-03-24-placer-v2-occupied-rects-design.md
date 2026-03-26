# Placer V2 — Occupied-Rectangles Architecture

## Problem

The V1 placer uses zone subdivision: board -> zones -> shrunk zones -> subdivided slices. Each group gets a fraction of a fraction. With connectors eating 19mm from top, cartouche eating 22mm from bottom-right, and 5+ groups sharing the center, slices become too small. Clearances are hardcoded. Components never rotate. Space under socketed modules is wasted.

## Solution

Replace zone subdivision with a running `PlacementState` that tracks occupied rectangles. Every placement phase adds to the same state. Groups find free space dynamically via maximal-rectangles search. Manufacturing constraints, component rotation, and height clearance are first-class concerns.

## Core Data Model — `placer/occupied.py`

```python
@dataclass
class OccupiedRect:
    """A rectangle of occupied space on the board.

    (x, y) is the top-left corner. All coordinates in mm relative to board origin.
    """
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
    def get(self, name: str) -> OccupiedRect | None
```

### Coordinate convention

All `(x, y)` values are top-left corner, mm relative to board origin. `w` extends rightward, `h` extends downward. This is consistent with V1's `near.py` occupied-rect format and KiCad's coordinate system.

### Behaviors

- `is_free()` checks all occupied rects. A rect with `max_height=3.0` does not block a component with `component_height=1.6` — it fits under the roof.
- `find_free_rect()` uses a maximal-rectangles algorithm. When `preferred_region` is set, it filters the maximal-rectangles list to those fully contained within the preferred region and picks the best fit. If none qualify, it falls back to the full board's maximal rectangles. Margin defaults to `mfg.min_component_clearance`.
- `free_rects()` returns all maximal free rectangles for debugging and visualization.
- `place()` adds an occupied rect and returns it.
- `get()` retrieves an occupied rect by name — used by silkscreen to find cartouche bounds, etc.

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

Module body dimensions: x-span comes from `ModuleConstraint.spacing` (distance between header center-lines), y-span covers the full extent of the header pads. The `max_height` (roof clearance) is declared per module via a new field on `ModuleConstraint`:

```python
@dataclass
class ModuleConstraint:
    name: str
    headers: list[str]
    spacing: float
    edge: str
    body_clearance: float = 3.0  # mm of vertical clearance under the module
```

### Component heights — `placer/occupied.py`

A `get_component_height(ref, fp_name)` utility function returns the component height in mm. It pattern-matches on the footprint name:

```python
_HEIGHT_DEFAULTS = {
    "0402": 0.5, "0603": 0.5,
    "0805": 1.0, "1206": 1.0,
    "SOT-23": 1.5, "SOT-223": 1.5,
    "SOIC": 2.0, "TSSOP": 2.0,
    "QFP": 1.5, "QFN": 1.5,
    "Electrolytic": 8.0,
    "PinHeader": 10.0, "PinSocket": 10.0,
}

def get_component_height(ref: str, fp_name: str) -> float:
    """Match footprint name against known patterns. Default 5.0mm (conservative)."""
```

The orchestrator calls this in phase 2 (geometry scan) and builds a `dict[str, float]` passed to `place_group()` and `place_near()`.

## Constraint System Extensions

### Exclusion zones — two-phase design

To avoid making `ExclusionZone.x1/y1/x2/y2` optional (which would break all downstream code), anchored exclusions use a separate dataclass that resolves into a standard `ExclusionZone`:

```python
@dataclass
class AnchoredExclusion:
    """An exclusion defined relative to board geometry or a ref. Resolved to
    ExclusionZone before placement begins."""
    name: str
    corner: str | None = None       # "bottom_right", "top_left", etc.
    edge: str | None = None         # "top", "bottom", "left", "right"
    around: str | None = None       # ref designator
    width: float | None = None
    height: float | None = None
    depth: float | None = None      # for edge-anchored
    margin: float = 0.0

@dataclass
class ExclusionZone:
    """A resolved exclusion with absolute coordinates. Unchanged from V1."""
    name: str
    x1: float
    y1: float
    x2: float
    y2: float
```

The `exclude()` builder method on `Constraints` accepts both forms:

```python
def exclude(
    self,
    name: str,
    *,
    # Absolute coords (existing API)
    x1: float | None = None, y1: float | None = None,
    x2: float | None = None, y2: float | None = None,
    # Anchoring (new)
    corner: str | None = None,
    edge: str | None = None,
    around: str | None = None,
    width: float | None = None,
    height: float | None = None,
    depth: float | None = None,
    margin: float = 0.0,
) -> "Constraints":
    if x1 is not None and y1 is not None and x2 is not None and y2 is not None:
        self._exclusions.append(ExclusionZone(name=name, x1=x1, y1=y1, x2=x2, y2=y2))
    else:
        self._anchored.append(AnchoredExclusion(name=name, corner=corner, edge=edge,
            around=around, width=width, height=height, depth=depth, margin=margin))
    return self
```

Usage:

```python
# Absolute (existing API, unchanged)
c.exclude("keep_out_1", x1=10, y1=10, x2=20, y2=20)

# Anchored (new)
c.exclude("cartouche", corner="bottom_right", width=30, height=22, margin=1.0)
c.exclude("connector_clearance", edge="top", depth=5.0)
c.exclude("usb_clearance", around="J3", margin=5.0)
```

When all four absolute coords are provided, an `ExclusionZone` is stored directly. Otherwise, an `AnchoredExclusion` is stored. `Constraints` stores both in separate lists (`_exclusions` and `_anchored`). Existing `c.exclude()` calls with absolute coords continue to work unmodified.

**Resolution:** A `resolve_exclusions(anchored, board_config, placed_positions) -> list[ExclusionZone]` function runs at the start of the placement pipeline (phase 3b, after modules and edge connectors are placed so ref positions are known). It converts all `AnchoredExclusion` entries to `ExclusionZone` entries. After resolution, only `ExclusionZone` objects exist — downstream code never sees `AnchoredExclusion`.

A validation assertion fires if any `AnchoredExclusion` with `around=` references a ref that hasn't been placed yet.

### Manufacturing constraints

```python
c.manufacturing(
    min_component_clearance=0.5,     # mm between courtyards
    min_edge_clearance=0.3,          # mm from board edge to nearest pad
    min_via_to_edge=0.5,             # mm from board edge to nearest via
    min_trace_width=0.15,            # mm
    min_trace_clearance=0.15,        # mm
    min_via_diameter=0.45,           # mm
    min_via_drill=0.2,               # mm
    min_annular_ring=0.13,           # mm
    fab="jlcpcb",                    # optional preset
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

The `Constraints` class gains:

```python
_manufacturing: ManufacturingConstraint | None = field(default=None, repr=False)

def manufacturing(self, **kwargs) -> "Constraints":
    self._manufacturing = ManufacturingConstraint(**kwargs)
    return self

def mfg(self) -> ManufacturingConstraint:
    """Return manufacturing constraints, or defaults if not set."""
    return self._manufacturing or ManufacturingConstraint()
```

### Component orientation

The placer is free to rotate components unless constrained:

```python
# Edge connectors — rotation derived from side (already works)
c.edge("J1", side="top", ...)

# Groups — orientation per group or unconstrained
c.group("power", refs=["U3", "U4"], zone="center",
        stack="vertical", orientation="prefer_0")

c.group("passives", refs=["R1", "R2", "C5", "C6"], zone="center",
        stack="vertical")  # orientation=None -> placer chooses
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

## Region Resolution — `placer/regions.py`

Zone names from `GroupConstraint.zone` resolve to rectangular regions via a resolver function. This replaces V1's `zones.py`.

```python
def resolve_region(
    zone_name: str,
    state: PlacementState,
    constraints: Constraints,
    board: BoardConfig,
) -> tuple[float, float, float, float] | None:
    """Resolve a zone name to a (x, y, w, h) rectangle, or None if unknown.

    Returns top-left corner + dimensions.
    """
```

### Built-in zone names

**`"under_module:{name}"`** — The rectangle between a module's two headers.
- Parse module name from the zone string (e.g. `"under_module:ESP32"` -> `"ESP32"`)
- Look up the `ModuleConstraint` from `constraints.modules()` to get the header ref designators
- Look up those header refs in `state` by name (e.g. `state.get("J5")`, `state.get("J6")`) to get their occupied rects
- x-span: from right edge of left header to left edge of right header (or vice versa depending on edge)
- y-span: from top of header pads to bottom of header pads
- This space has a roof (`max_height` from `ModuleConstraint.body_clearance`)

**`"center"`** — The corridor between the innermost headers of all left-edge and right-edge modules.
- Iterate `constraints.modules()` to get all module header refs and their edge assignments
- Look up each header ref in `state` by name to get its occupied rect
- Left boundary: rightmost right-edge of any left-side module header
- Right boundary: leftmost left-edge of any right-side module header
- y-span: full board height
- If no modules exist, falls back to the full board

**`"top_strip"`** — Full board width, top 20mm.
- `(0, 0, board.width, 20.0)`

**`"bottom_strip"`** — Full board width, bottom 20mm.
- `(0, board.height - 20.0, board.width, 20.0)`

**Custom names** — Look up a named occupied rect via `state.get(name)`. If found, return its bounds. This allows constraints to reference exclusions or other named regions.

**Fallback** — If a zone name doesn't match any pattern, `resolve_region()` returns `None`. The caller (group placement) treats this as "no preferred region" and searches the full board.

## Group Placement — `placer/groups.py` rewrite

```python
def place_group(
    group: GroupConstraint,
    state: PlacementState,
    fp_sizes: dict[str, tuple[float, float]],
    constraints: Constraints,
    board: BoardConfig,
    component_heights: dict[str, float] | None = None,
) -> list[tuple[str, float, float, float]]:  # [(ref, x, y, rotation), ...]
```

Algorithm:

1. Determine candidate rotations from `group.orientation`.
2. For each candidate, compute the group bounding box (stacked with `group.spacing`).
3. Call `resolve_region(group.zone, state, constraints, board)` to get `preferred_region`.
4. Call `state.find_free_rect(min_w, min_h, preferred_region=..., component_height=...)`.
5. If no fit with preferred rotation, try other rotations.
6. If no fit in preferred region, try full board (preferred_region=None).
7. Stack components within the found rect using existing horizontal/vertical logic.
8. Register each component individually via `state.place(ref, x, y, w, h)`.

### Failure behavior

If no rotation and no region (including full board) can fit the group, `place_group()` raises `PlacementError`:

```python
class PlacementError(Exception):
    """Raised when a group cannot be placed on the board."""
    def __init__(self, group_name, required_w, required_h, free_rects):
        self.group_name = group_name
        self.required = (required_w, required_h)
        self.free_rects = free_rects  # what was available
```

The error includes the group name, required dimensions at each rotation attempt, and the current `free_rects()` dump. This gives enough diagnostic information to understand why placement failed.

The orchestrator in `layout_board.py` catches `PlacementError` and reports it as a pipeline failure with the diagnostic dump. It does not silently skip groups.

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
| 2 | Read geometry | Unchanged, also build `component_heights` dict via `get_component_height()` |
| 3 | Place modules | `state.place()` headers + `state.place(body, max_height=mod.body_clearance)` |
| 3b | Compute cartouche, raw exclusion | Resolve anchored exclusions -> `state.place()` each |
| 4 | `compute_zones()` | **Deleted** |
| 5 | Place edge connectors | Same geometry logic, `state.place()` each connector in `layout_board.py` (`edge.py` unchanged) |
| 5b | Shrink zones by subtracting connectors | **Deleted** — edge connectors registered via `state.place()` automatically prevent group overlap |
| 6 | Subdivide zones, `place_group()` per slice | `place_group()` with `state.find_free_rect()` and `resolve_region()` |
| 7 | `place_near()` with ad-hoc occupied list | `place_near()` with `state` |
| 8 | Copper zones | Unchanged |
| 9 | Silkscreen | `state.get("cartouche")` for cartouche bounds; rest unchanged |
| 10 | Verify | Unchanged, can also cross-check against `state` |

Phases 4 and 5b are eliminated. Zone computation and shrinking are replaced by the running `PlacementState`. The explicit zone-shrinking safety net from V1 phase 5b is subsumed by the occupied-rect model: `find_free_rect()` will never return space that overlaps a placed connector.

**`PlacementState` is constructed once** at the start of the pipeline (after phase 1, when board dimensions are known) and threaded through all subsequent phases.

## Files Changed

| File | Action | Description |
|------|--------|-------------|
| `placer/occupied.py` | NEW | `OccupiedRect`, `PlacementState`, `PlacementError`, maximal-rectangles algorithm, `get_component_height()` |
| `placer/regions.py` | NEW | `resolve_region()` — replaces `zones.py` zone computation |
| `placer/groups.py` | REWRITE | Use `PlacementState`, rotation search, `resolve_region()` for zone names |
| `placer/near.py` | UPDATE | Replace `occupied` list with `PlacementState` |
| `placer/zones.py` | DELETE | Replaced by `regions.py` |
| `constraints.py` | EXTEND | `AnchoredExclusion`, `ManufacturingConstraint`, `orientation` on `GroupConstraint`, `body_clearance` on `ModuleConstraint`, `manufacturing()` and `mfg()` on `Constraints` |
| `layout_board.py` | SIMPLIFY | Remove phases 4/5b, thread `PlacementState` through all phases, build component heights in phase 2 |
| `board_config.py` | UNCHANGED | |
| `placer/edge.py` | UNCHANGED | Edge geometry computation unchanged; `state.place()` calls happen in `layout_board.py` |
| `placer/silkscreen.py` | MINOR | Use `state.get("cartouche")` for bounds instead of separate zone |
| `placer/verify.py` | MINOR | Optionally cross-check against `PlacementState` |

## What Stays the Same

- `edge.py` — geometry-aware edge placement is orthogonal to space management
- `silkscreen.py` — rendering logic unchanged, just receives cartouche bounds differently
- `verify.py` — pad-bounds and overlap checks unchanged
- `board_config.py` — dimensions, stackup, theme unchanged
- `ExclusionZone` dataclass — unchanged, all fields remain required floats
- The fluent builder pattern on `Constraints`
- The 10-phase structure of `layout_board.py` (phases 4/5b become no-ops but the flow is the same)

## Edge Cases

- **Board with no modules:** `resolve_region("center", ...)` returns the full board. `"under_module:X"` returns `None` (no preferred region, searches full board).
- **Single group:** Works normally — `find_free_rect()` returns the largest available space.
- **All groups targeting same zone:** Groups are placed in declaration order. Each group's `place()` calls update the state, so subsequent groups see the reduced free space and automatically find the next available rect.
- **Exclusion with `around=` referencing unplaced ref:** `resolve_exclusions()` raises `ValueError` with a clear message. Exclusion resolution runs after modules and edge connectors are placed (phase 3b), so those refs are available. If a group ref is referenced, the constraint declaration is invalid.

## Testing Strategy

- **Unit tests for `PlacementState`**: `is_free()`, `place()`, `find_free_rect()`, `free_rects()`, `get()`, height clearance interactions, margin behavior
- **Unit tests for `resolve_region()`**: all built-in zone names, no-module fallback, unknown names return None
- **Unit tests for `resolve_exclusions()`**: corner/edge/around anchoring, mixed absolute + anchored
- **Unit tests for updated `place_group()`**: rotation search, preferred region fallback, `PlacementError` on failure
- **Unit tests for updated `place_near()`**: same coverage as V1, but using `PlacementState`
- **Integration test**: run the full V1 constraint set (`kvm_constraints()`) through V2 pipeline, verify all components placed within board bounds with no overlaps

## Future (not in this spec)

Phases 2-4 from the original V2 design doc (arbitrary shape reservation, decorative routing, copper art, trace density zones) build on top of this foundation. `PlacementState` is designed to support them:
- SVG import -> polygon -> occupied rect (bounding box)
- Decorative route waypoints stored as constraints, passed to router
- Copper art rendered to layers via kipy
