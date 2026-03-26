# Placer V2 — Occupied-Rectangles Architecture + Visual Design Constraints

## Problem

The V1 placer uses zone subdivision: board → zones → shrunk zones → subdivided slices. This cascading shrinking means each group gets a fraction of a fraction. With connectors eating 19mm from top, cartouche eating 22mm from bottom-right, and 5+ groups sharing the center, slices become too small to fit anything.

## Solution: Occupied Rectangles

Replace zone subdivision with a bin-packing approach:

```mermaid
graph TD
    A[Start: empty board] --> B[Place modules → add to occupied list]
    B --> C[Place edge connectors → add to occupied]
    C --> D[Register exclusion zones → add to occupied]
    D --> E{For each group}
    E --> F[Find largest free rectangle not overlapping any occupied rect]
    F --> G[Place group components in free rect]
    G --> H[Add placed components to occupied list]
    H --> E
    E --> I{For each near-constraint}
    I --> J[Spiral out from target, skip occupied rects]
    J --> K[Place component, add to occupied]
    K --> I
    I --> L[Zones + silkscreen + verify]
```

### Key data structure

```python
@dataclass
class OccupiedRect:
    x: float; y: float; w: float; h: float
    name: str  # what occupies it (ref, exclusion name, etc.)
    layer: str = "all"  # which layers it blocks

class PlacementState:
    occupied: list[OccupiedRect]

    def find_free_rect(self, min_w, min_h, preferred_zone=None) -> Rect:
        """Find largest free rectangle, optionally biased toward a zone."""

    def is_free(self, x, y, w, h) -> bool:
        """Check if a rectangle is free of conflicts."""

    def place(self, ref, x, y, w, h):
        """Mark area as occupied."""
```

### Advantages
- No zone computation needed (emergent from what's placed)
- Groups automatically find available space
- Exclusion zones are just pre-placed occupied rects
- No cascading shrinkage
- Naturally handles irregular shapes

## Visual Design Constraints

### 1. Reserved shapes (polygons, SVGs)

Arbitrary shapes that the placer treats as occupied space:

```python
# Reserve a logo area
c.reserve_shape("logo", svg_path="assets/logo.svg",
                x=50, y=70, scale=0.5, layer="F.SilkS")

# Reserve a polygon
c.reserve_polygon("art", points=[(10,60), (30,60), (20,75)],
                  layer="F.Cu")

# Tile an area with a pattern
c.tile_pattern("hatching", svg_path="assets/crosshatch.svg",
               region={"x1": 60, "y1": 50, "x2": 90, "y2": 70},
               spacing=2.0, layer="F.SilkS")
```

The placer treats these as occupied rects (bounding box) so components avoid them.

### 2. Decorative trace routing

Force specific nets through visual paths:

```python
# Route this net through a specific waypoint path
c.route_path("USB_D+", waypoints=[(30, 40), (50, 40), (50, 60)])

# Route net to follow a curve (Bezier)
c.route_curve("HDMID0P", control_points=[(x1,y1), (cx,cy), (x2,y2)])

# Force a net to route through a decorative zone
c.route_through("SDA", zone="art_area")
```

### 3. Copper art

Exposed copper shapes on the board surface:

```python
# Logo in exposed copper (no solder mask)
c.copper_art("logo", svg_path="assets/logo.svg",
             x=80, y=65, layer="F.Cu",
             expose=True)  # opens solder mask

# Ground plane cutout (negative space art)
c.ground_cutout("pattern", svg_path="assets/pattern.svg",
                x=50, y=50, layer="In1.Cu")
```

### 4. Trace density zones

Areas where routing should be dense/sparse for visual effect:

```python
# Dense routing zone (traces packed tight)
c.routing_density("dense_area", region=..., density="high")

# Sparse zone (wide spacing, clean look)
c.routing_density("clean_area", region=..., density="low")
```

### 5. Impedance-aware decorative routing

Use controlled impedance traces that form patterns while maintaining signal integrity:

```python
# Route USB differential pair through a spiral pattern
c.decorative_differential("USB_D+", "USB_D-",
                          pattern="spiral", center=(50, 50), radius=10)
```

## Implementation Phases

### Phase 1: Occupied-rectangles placer (fixes current issues)
- Replace zone subdivision with OccupiedRect bin packing
- All placement phases add to occupied list
- Groups find free space dynamically
- Exclusion zones are pre-placed occupied rects

### Phase 2: Arbitrary shape reservation
- SVG import → polygon → occupied rect (bounding box for placement avoidance)
- Render shapes to silkscreen/copper layers via kipy
- Tile patterns across regions

### Phase 3: Decorative routing constraints
- Route waypoints/curves for specific nets
- Copper art (exposed copper shapes)
- Ground plane cutouts

### Phase 4: Visual design integration
- Trace density zones
- Impedance-aware decorative routing
- Full pipeline: design constraints → placement → routing → art → DRC

## Mermaid: Full Pipeline Architecture

```mermaid
graph LR
    subgraph "Circuit Definition"
        A[gen_schematics.py] --> B[Components + Nets]
        A --> C[Placement Constraints]
        A --> D[Visual Design Constraints]
    end

    subgraph "Board Config"
        E[board_config.py] --> F[Dimensions]
        E --> G[Stackup]
        E --> H[Theme]
    end

    subgraph "Layout Engine"
        I[Occupied Rect State] --> J[Place Modules]
        J --> K[Place Edge Connectors]
        K --> L[Register Exclusions + Art]
        L --> M[Place Groups via bin-packing]
        M --> N[Place Near-constraints]
        N --> O[Create Copper Zones]
        O --> P[Apply Visual Constraints]
        P --> Q[Generate Silkscreen]
        Q --> R[Verify Placement]
    end

    subgraph "Routing"
        S[KiCadRoutingTools] --> T[Signal Routing]
        T --> U[Decorative Route Paths]
        U --> V[Copper Art Generation]
    end

    subgraph "Validation"
        W[kicad-cli DRC] --> X[Render]
        X --> Y[User Review]
    end

    B --> I
    C --> I
    D --> I
    F --> I
    R --> S
    V --> W
```

## Files to Change

- `scripts/kicad/placer/occupied.py` — NEW: OccupiedRect, PlacementState
- `scripts/kicad/placer/groups.py` — REWRITE: use PlacementState instead of zones
- `scripts/kicad/placer/near.py` — UPDATE: use PlacementState.is_free()
- `scripts/kicad/placer/zones.py` — DEPRECATE: replaced by occupied rects
- `scripts/kicad/placer/shapes.py` — NEW: SVG import, polygon rendering, tiling
- `scripts/kicad/placer/art.py` — NEW: copper art, ground cutouts, decorative routing
- `scripts/kicad/layout_board.py` — SIMPLIFY: use PlacementState throughout
- `scripts/kicad/constraints.py` — EXTEND: add reserve_shape, copper_art, route_path, etc.
