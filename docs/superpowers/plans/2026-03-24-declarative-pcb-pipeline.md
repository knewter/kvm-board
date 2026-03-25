# Declarative PCB Pipeline Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace manual KiCad PCB workflow with a fully automated, constraint-driven pipeline that goes from Python circuit definition to routed, validated, rendered board in one command.

**Architecture:** `gen_schematics.py` defines circuit + placement constraints → `layout_board.py` reads constraints + footprint geometry to compute placement → KiCadRoutingTools autoroutes signal nets → `kicad-cli` validates and renders. All Python scripts use `uv run` with inline metadata.

**Tech Stack:** Python (uv), kipy (KiCad IPC API), KiCadRoutingTools (Rust A* autorouter), kicad-cli (DRC/render)

**Spec:** `docs/superpowers/specs/2026-03-24-declarative-pcb-pipeline-design.md`

---

## File Structure

```
scripts/kicad/
├── gen_schematics.py      # MODIFY — add placement constraints to component definitions
├── constraints.py         # CREATE — constraint data model (edge, group, near, module, label)
├── layout_board.py        # CREATE — smart placer (replaces place_components.py)
├── board_config.py        # CREATE — board dimensions, stackup, theme
├── placer/
│   ├── __init__.py        # CREATE — placer package
│   ├── zones.py           # CREATE — compute named zones from board size + modules
│   ├── edge.py            # CREATE — edge connector placement (geometry-aware)
│   ├── groups.py          # CREATE — group placement into zones
│   ├── near.py            # CREATE — proximity constraint solver
│   ├── silkscreen.py      # CREATE — USGC cartouche + labels
│   └── verify.py          # CREATE — pad-in-board, overlap checks
├── place_components.py    # DELETE after migration (replaced by layout_board.py)
├── sexpr.py               # KEEP — S-expression parser
├── custom_symbols.py      # KEEP — custom KiCad symbols
mise.toml                  # MODIFY — add kicad:layout, kicad:build tasks
AGENTS.md                  # MODIFY — update with new pipeline
```

---

### Task 1: Constraint Data Model

**Files:**
- Create: `scripts/kicad/constraints.py`
- Test: `scripts/kicad/tests/test_constraints.py`

- [ ] **Step 1: Write failing test for constraint definitions**

```python
# scripts/kicad/tests/test_constraints.py
"""Tests for PCB placement constraint data model."""
from constraints import Constraints, EdgeConstraint, GroupConstraint, NearConstraint, ModuleConstraint

def test_edge_constraint():
    c = Constraints()
    c.edge("J6", side="top", align="pcb_edge_marker", label="KV-01 HDMI IN")
    assert c.get("J6").side == "top"
    assert c.get("J6").label == "KV-01 HDMI IN"

def test_group_constraint():
    c = Constraints()
    c.group("power_3v3", refs=["U1","C2","C3","C4"], zone="under_module:ESP32", stack="vertical", spacing=8)
    g = c.get_group("power_3v3")
    assert "U1" in g.refs
    assert g.zone == "under_module:ESP32"

def test_module_constraint():
    c = Constraints()
    c.module("ESP32", headers=["J3","J4"], spacing=25, edge="left")
    m = c.get_module("ESP32")
    assert m.spacing == 25
    assert m.edge == "left"

def test_near_constraint():
    c = Constraints()
    c.near("C16", target="U5", max_distance=3)
    n = c.get("C16")
    assert n.target == "U5"
    assert n.max_distance == 3

def test_all_refs():
    c = Constraints()
    c.edge("J6", side="top")
    c.near("C1", target="J6", max_distance=5)
    assert set(c.all_refs()) == {"J6", "C1"}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cd scripts/kicad && uv run pytest tests/test_constraints.py -v`
Expected: FAIL — module not found

- [ ] **Step 3: Implement constraints.py**

```python
# scripts/kicad/constraints.py
# /// script
# requires-python = ">=3.12"
# ///
"""PCB placement constraint definitions.

Constraints describe WHERE components should go on the board, not what they are
electrically. They travel alongside the circuit definition in gen_schematics.py.
"""
from dataclasses import dataclass, field

@dataclass
class EdgeConstraint:
    ref: str
    side: str  # top, bottom, left, right
    align: str = "pcb_edge_marker"  # pcb_edge_marker, flush, inset
    label: str = ""
    rotation: float | None = None  # override auto-rotation

@dataclass
class GroupConstraint:
    name: str
    refs: list[str]
    zone: str = "center"  # under_module:ESP32, between_headers:DuoS, center, etc.
    stack: str = "vertical"  # vertical, horizontal
    spacing: float = 4.0  # mm between components

@dataclass
class NearConstraint:
    ref: str
    target: str
    max_distance: float = 3.0  # mm

@dataclass
class ModuleConstraint:
    name: str
    headers: list[str]
    spacing: float = 25.0  # mm between header centers
    edge: str = "left"  # which board edge

@dataclass
class LabelConstraint:
    ref: str
    text: str

class Constraints:
    def __init__(self):
        self._edges: dict[str, EdgeConstraint] = {}
        self._groups: dict[str, GroupConstraint] = {}
        self._near: dict[str, NearConstraint] = {}
        self._modules: dict[str, ModuleConstraint] = {}

    def edge(self, ref, side, align="pcb_edge_marker", label="", rotation=None):
        self._edges[ref] = EdgeConstraint(ref=ref, side=side, align=align, label=label, rotation=rotation)

    def group(self, name, refs, zone="center", stack="vertical", spacing=4.0):
        self._groups[name] = GroupConstraint(name=name, refs=refs, zone=zone, stack=stack, spacing=spacing)

    def near(self, ref, target, max_distance=3.0):
        self._near[ref] = NearConstraint(ref=ref, target=target, max_distance=max_distance)

    def module(self, name, headers, spacing=25.0, edge="left"):
        self._modules[name] = ModuleConstraint(name=name, headers=headers, spacing=spacing, edge=edge)

    def get(self, ref):
        return self._edges.get(ref) or self._near.get(ref)

    def get_group(self, name):
        return self._groups.get(name)

    def get_module(self, name):
        return self._modules.get(name)

    def all_refs(self):
        refs = set(self._edges.keys()) | set(self._near.keys())
        for g in self._groups.values():
            refs.update(g.refs)
        for m in self._modules.values():
            refs.update(m.headers)
        return refs

    def edges(self): return self._edges.values()
    def groups(self): return self._groups.values()
    def near_constraints(self): return self._near.values()
    def modules(self): return self._modules.values()
```

- [ ] **Step 4: Run tests, verify pass**

Run: `cd scripts/kicad && uv run pytest tests/test_constraints.py -v`
Expected: All 5 tests PASS

- [ ] **Step 5: Commit**

```bash
git add scripts/kicad/constraints.py scripts/kicad/tests/
git commit -m "feat(hardware): constraint data model for declarative PCB placement"
```

---

### Task 2: Board Config

**Files:**
- Create: `scripts/kicad/board_config.py`
- Test: `scripts/kicad/tests/test_board_config.py`

- [ ] **Step 1: Write failing test**

```python
# scripts/kicad/tests/test_board_config.py
from board_config import BoardConfig

def test_default_config():
    cfg = BoardConfig()
    assert cfg.width == 100
    assert cfg.height == 80
    assert cfg.layers == 4

def test_origin_centers_on_a4():
    cfg = BoardConfig(width=100, height=80)
    # A4 is 297x210, board should be roughly centered
    assert 90 <= cfg.origin_x <= 110
    assert 50 <= cfg.origin_y <= 70

def test_custom_size():
    cfg = BoardConfig(width=120, height=90)
    assert cfg.width == 120
    assert cfg.origin_x != BoardConfig().origin_x  # recalculated

def test_theme():
    cfg = BoardConfig()
    assert cfg.theme["name"] == "kehVM"
    assert cfg.theme["font"] == "JetBrains Mono"

def test_stackup():
    cfg = BoardConfig()
    assert "In1.Cu" in cfg.stackup
    assert cfg.stackup["In1.Cu"]["net"] == "GND"
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cd scripts/kicad && uv run pytest tests/test_board_config.py -v`

- [ ] **Step 3: Implement board_config.py**

```python
# scripts/kicad/board_config.py
# /// script
# requires-python = ">=3.12"
# ///
"""Board configuration — dimensions, stackup, theme.

Change width/height here and re-run the pipeline. Everything recalculates.
"""
from dataclasses import dataclass, field

@dataclass
class BoardConfig:
    width: float = 100.0   # mm
    height: float = 80.0   # mm
    layers: int = 4
    page: str = "A4"       # A4 = 297x210mm

    # Auto-calculated origin to center board on page
    @property
    def origin_x(self):
        page_w = {"A4": 297, "A3": 420}[self.page]
        return (page_w - self.width) / 2

    @property
    def origin_y(self):
        page_h = {"A4": 210, "A3": 297}[self.page]
        return (page_h - self.height) / 2 - 10  # offset for title block

    stackup: dict = field(default_factory=lambda: {
        "F.Cu":   {"type": "signal", "net": None, "pour": "GND"},
        "In1.Cu": {"type": "plane",  "net": "GND"},
        "In2.Cu": {"type": "plane",  "net": "+3V3"},
        "B.Cu":   {"type": "signal", "net": None, "pour": "GND"},
    })

    theme: dict = field(default_factory=lambda: {
        "name": "kehVM",
        "rev": "0.1",
        "date": "2026-03",
        "url": "KVM.DBA.WTF",
        "font": "JetBrains Mono",
        "style": "usgc",
        "back_text": ["kehVM", "KVM.DBA.WTF", "OPEN HARDWARE"],
    })
```

- [ ] **Step 4: Run tests, verify pass**

Run: `cd scripts/kicad && uv run pytest tests/test_board_config.py -v`

- [ ] **Step 5: Commit**

```bash
git add scripts/kicad/board_config.py scripts/kicad/tests/test_board_config.py
git commit -m "feat(hardware): board config — dimensions, stackup, USGC theme"
```

---

### Task 3: Zone Computation

**Files:**
- Create: `scripts/kicad/placer/__init__.py`
- Create: `scripts/kicad/placer/zones.py`
- Test: `scripts/kicad/tests/test_zones.py`

- [ ] **Step 1: Write failing test**

```python
# scripts/kicad/tests/test_zones.py
from board_config import BoardConfig
from constraints import Constraints
from placer.zones import compute_zones

def test_zones_with_modules():
    cfg = BoardConfig(width=100, height=80)
    con = Constraints()
    con.module("ESP32", headers=["J3","J4"], spacing=25, edge="left")
    con.module("DuoS", headers=["J1","J2"], spacing=25, edge="right")

    # Mock footprint data: each header is 6mm wide, 34-52mm tall
    fp_data = {
        "J3": {"width": 6, "height": 52}, "J4": {"width": 6, "height": 52},
        "J1": {"width": 6, "height": 34}, "J2": {"width": 6, "height": 34},
    }
    zones = compute_zones(cfg, con, fp_data)

    assert "under_module:ESP32" in zones
    assert "under_module:DuoS" in zones
    assert "center" in zones
    assert "bottom_right_clear" in zones

    # Center zone should be between inner headers
    center = zones["center"]
    assert center.x1 > 30  # past ESP32 inner header
    assert center.x2 < 70  # before DuoS inner header

def test_zones_resize_with_board():
    cfg_small = BoardConfig(width=80, height=60)
    cfg_large = BoardConfig(width=120, height=100)
    con = Constraints()
    con.module("ESP32", headers=["J3","J4"], spacing=25, edge="left")
    fp_data = {"J3": {"width": 6, "height": 52}, "J4": {"width": 6, "height": 52}}

    z_small = compute_zones(cfg_small, con, fp_data)
    z_large = compute_zones(cfg_large, con, fp_data)

    assert z_large["center"].x2 > z_small["center"].x2
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cd scripts/kicad && uv run pytest tests/test_zones.py -v`

- [ ] **Step 3: Implement zones.py**

Create `scripts/kicad/placer/__init__.py` (empty) and `scripts/kicad/placer/zones.py`:

```python
# scripts/kicad/placer/zones.py
"""Compute named placement zones from board config and module constraints.

Zones are rectangular regions where component groups can be placed.
They recalculate when board size changes.
"""
from dataclasses import dataclass

@dataclass
class PlacementZone:
    name: str
    x1: float  # mm, relative to board origin
    y1: float
    x2: float
    y2: float

    @property
    def width(self): return self.x2 - self.x1
    @property
    def height(self): return self.y2 - self.y1
    @property
    def center_x(self): return (self.x1 + self.x2) / 2
    @property
    def center_y(self): return (self.y1 + self.y2) / 2

def compute_zones(cfg, constraints, fp_data):
    """Compute named zones from board dimensions and module positions.

    Returns dict of {zone_name: PlacementZone}.
    """
    W, H = cfg.width, cfg.height
    zones = {}

    # Compute module header positions first
    module_bounds = {}
    for mod in constraints.modules():
        hdr_w = max(fp_data[h]["width"] for h in mod.headers)
        hdr_h = max(fp_data[h]["height"] for h in mod.headers)

        if mod.edge == "left":
            outer_x = hdr_w / 2 + 1  # 1mm from edge
            inner_x = outer_x + mod.spacing
            center_y = H / 2
            module_bounds[mod.name] = {
                "outer_x": outer_x, "inner_x": inner_x + hdr_w / 2,
                "y1": center_y - hdr_h / 2, "y2": center_y + hdr_h / 2,
            }
            # Zone under module
            zones[f"under_module:{mod.name}"] = PlacementZone(
                name=f"under_module:{mod.name}",
                x1=outer_x + hdr_w / 2 + 1,
                y1=center_y - hdr_h / 2,
                x2=inner_x - hdr_w / 2 - 1,
                y2=center_y + hdr_h / 2,
            )
        elif mod.edge == "right":
            outer_x = W - hdr_w / 2 - 1
            inner_x = outer_x - mod.spacing
            center_y = H / 2
            module_bounds[mod.name] = {
                "outer_x": outer_x, "inner_x": inner_x - hdr_w / 2,
                "y1": center_y - hdr_h / 2, "y2": center_y + hdr_h / 2,
            }
            zones[f"under_module:{mod.name}"] = PlacementZone(
                name=f"under_module:{mod.name}",
                x1=inner_x + hdr_w / 2 + 1,
                y1=center_y - hdr_h / 2,
                x2=outer_x - hdr_w / 2 - 1,
                y2=center_y + hdr_h / 2,
            )

    # Center corridor — between innermost headers
    left_bound = 0
    right_bound = W
    top_bound = 0
    bottom_bound = H
    for name, mb in module_bounds.items():
        if mb["inner_x"] > left_bound and mb["inner_x"] < W / 2:
            left_bound = mb["inner_x"] + 2
        if mb["inner_x"] < right_bound and mb["inner_x"] > W / 2:
            right_bound = mb["inner_x"] - 2

    zones["center"] = PlacementZone("center", left_bound, 0, right_bound, H)
    zones["top_strip"] = PlacementZone("top_strip", 0, 0, W, 20)
    zones["bottom_right_clear"] = PlacementZone("bottom_right_clear",
        right_bound, H * 0.7, W, H)

    return zones
```

- [ ] **Step 4: Run tests, verify pass**

Run: `cd scripts/kicad && uv run pytest tests/test_zones.py -v`

- [ ] **Step 5: Commit**

```bash
git add scripts/kicad/placer/
git commit -m "feat(hardware): zone computation — auto-calculates placement regions from board size"
```

---

### Task 4: Edge Connector Placer

**Files:**
- Create: `scripts/kicad/placer/edge.py`
- Test: `scripts/kicad/tests/test_edge_placer.py`

- [ ] **Step 1: Write failing test**

```python
# scripts/kicad/tests/test_edge_placer.py
from placer.edge import compute_edge_position

def test_top_edge_pcb_marker():
    """Component with PCB Edge marker at footprint y=3.5, rotated 180°."""
    fp_info = {
        "pad_min_y_offset": -3.5,  # pads extend 3.5mm above center
        "pad_max_y_offset": 5.0,
        "pcb_edge_offset": 3.5,    # PCB Edge marker at 3.5mm from center in footprint coords
        "bbox_min_y_offset": -5.0,
        "bbox_max_y_offset": 8.0,
    }
    pos = compute_edge_position(side="top", align="pcb_edge_marker",
                                fp_info=fp_info, board_height=80)
    # PCB Edge marker should land at y=0 (board edge)
    assert abs(pos.y - 3.5) < 0.1  # center at 3.5 so marker at 3.5-3.5=0
    assert pos.rotation == 180

def test_top_edge_flush():
    """RJ45-style: body fully on board, no overhang."""
    fp_info = {
        "pad_min_y_offset": -2.0,
        "pad_max_y_offset": 15.0,
        "pcb_edge_offset": None,
        "bbox_min_y_offset": -5.0,
        "bbox_max_y_offset": 17.0,
    }
    pos = compute_edge_position(side="top", align="flush",
                                fp_info=fp_info, board_height=80)
    # Entire bounding box should be inside board
    assert pos.y + fp_info["bbox_min_y_offset"] >= -0.1
    assert pos.rotation == 180

def test_pads_always_inside():
    """All pads must be inside board regardless of alignment mode."""
    fp_info = {
        "pad_min_y_offset": -2.0,
        "pad_max_y_offset": 5.0,
        "pcb_edge_offset": None,
        "bbox_min_y_offset": -8.0,
        "bbox_max_y_offset": 10.0,
    }
    pos = compute_edge_position(side="top", align="pcb_edge_marker",
                                fp_info=fp_info, board_height=80)
    pad_min_y = pos.y + fp_info["pad_min_y_offset"]
    assert pad_min_y >= 0.2  # at least 0.2mm inside
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cd scripts/kicad && uv run pytest tests/test_edge_placer.py -v`

- [ ] **Step 3: Implement edge.py**

```python
# scripts/kicad/placer/edge.py
"""Edge connector placement — geometry-aware, auto-rotation."""
from dataclasses import dataclass

@dataclass
class EdgePosition:
    x: float
    y: float
    rotation: float

def compute_edge_position(side, align, fp_info, board_width=100, board_height=80):
    """Compute connector position so pads are inside board with correct orientation.

    Args:
        side: "top", "bottom", "left", "right"
        align: "pcb_edge_marker" (overhang allowed), "flush" (fully on board)
        fp_info: dict with pad/bbox/pcb_edge offsets relative to footprint center
        board_width, board_height: board dimensions in mm

    Returns:
        EdgePosition with x, y (relative to board origin), rotation in degrees.
    """
    if side == "top":
        rotation = 180
        if align == "pcb_edge_marker" and fp_info.get("pcb_edge_offset"):
            # Position so PCB Edge marker aligns with y=0
            y = fp_info["pcb_edge_offset"]
        elif align == "flush":
            # Position so entire bbox is inside board
            y = -fp_info["bbox_min_y_offset"] + 0.5
        else:
            # Default: position so pads are 0.3mm inside edge
            y = -fp_info["pad_min_y_offset"] + 0.3

        # Safety check: ensure all pads inside
        pad_min = y + fp_info["pad_min_y_offset"]
        if pad_min < 0.2:
            y += (0.2 - pad_min)

        return EdgePosition(x=0, y=y, rotation=rotation)

    elif side == "bottom":
        rotation = 0
        if align == "flush":
            y = board_height - fp_info["bbox_max_y_offset"] - 0.5
        else:
            y = board_height - fp_info["pad_max_y_offset"] - 0.3

        pad_max = y + fp_info["pad_max_y_offset"]
        if pad_max > board_height - 0.2:
            y -= (pad_max - (board_height - 0.2))

        return EdgePosition(x=0, y=y, rotation=rotation)

    # left/right similar pattern...
    elif side == "left":
        rotation = 90
        x = -fp_info["pad_min_y_offset"] + 0.3  # treating y offsets as x after rotation
        return EdgePosition(x=x, y=0, rotation=rotation)

    elif side == "right":
        rotation = 270
        x = board_width + fp_info["pad_min_y_offset"] - 0.3
        return EdgePosition(x=x, y=0, rotation=rotation)
```

- [ ] **Step 4: Run tests, verify pass**

Run: `cd scripts/kicad && uv run pytest tests/test_edge_placer.py -v`

- [ ] **Step 5: Commit**

```bash
git add scripts/kicad/placer/edge.py scripts/kicad/tests/test_edge_placer.py
git commit -m "feat(hardware): geometry-aware edge connector placement"
```

---

### Task 5: Group Placer + Near Constraint Solver

**Files:**
- Create: `scripts/kicad/placer/groups.py`
- Create: `scripts/kicad/placer/near.py`
- Test: `scripts/kicad/tests/test_group_placer.py`

- [ ] **Step 1: Write failing tests**

```python
# scripts/kicad/tests/test_group_placer.py
from placer.zones import PlacementZone
from placer.groups import place_group
from placer.near import place_near

def test_vertical_group_fits_in_zone():
    zone = PlacementZone("test", x1=10, y1=10, x2=25, y2=60)
    fp_sizes = {"U1": (9, 7), "C1": (2, 1), "C2": (2, 1), "C3": (4, 2)}
    positions = place_group(
        refs=["U1","C1","C2","C3"],
        zone=zone,
        fp_sizes=fp_sizes,
        stack="vertical",
        spacing=4,
    )
    # All positions inside zone
    for ref, (x, y) in positions.items():
        assert zone.x1 <= x <= zone.x2, f"{ref} x={x} outside zone"
        assert zone.y1 <= y <= zone.y2, f"{ref} y={y} outside zone"

def test_group_too_large_raises():
    zone = PlacementZone("tiny", x1=0, y1=0, x2=5, y2=5)
    fp_sizes = {"U1": (9, 7)}  # 9mm wide, won't fit in 5mm zone
    try:
        place_group(refs=["U1"], zone=zone, fp_sizes=fp_sizes)
        assert False, "Should have raised"
    except ValueError as e:
        assert "fit" in str(e).lower()

def test_near_placement():
    target_pos = (50, 35)  # U5 is at center
    fp_size = (2, 1)  # small cap
    occupied = [(48, 34, 4, 3), (52, 34, 4, 3)]  # some occupied rectangles
    pos = place_near(target_pos=target_pos, fp_size=fp_size,
                     max_distance=3, occupied=occupied)
    dx = abs(pos[0] - target_pos[0])
    dy = abs(pos[1] - target_pos[1])
    assert (dx**2 + dy**2)**0.5 <= 3.5  # within max_distance (with tolerance)
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cd scripts/kicad && uv run pytest tests/test_group_placer.py -v`

- [ ] **Step 3: Implement groups.py and near.py**

See spec for algorithm: groups stack vertically/horizontally in zone, centered. Near solver tries positions in expanding rings around target, avoiding occupied rectangles.

- [ ] **Step 4: Run tests, verify pass**

- [ ] **Step 5: Commit**

```bash
git add scripts/kicad/placer/groups.py scripts/kicad/placer/near.py scripts/kicad/tests/test_group_placer.py
git commit -m "feat(hardware): group placer and near-constraint solver"
```

---

### Task 6: Silkscreen Generator

**Files:**
- Create: `scripts/kicad/placer/silkscreen.py`
- Test: `scripts/kicad/tests/test_silkscreen.py`

- [ ] **Step 1: Write failing test**

```python
# scripts/kicad/tests/test_silkscreen.py
from board_config import BoardConfig
from placer.silkscreen import compute_cartouche, compute_labels

def test_cartouche_in_clear_zone():
    cfg = BoardConfig()
    clear_zone = {"x1": 62, "y1": 65, "x2": 99, "y2": 79}
    cart = compute_cartouche(cfg.theme, clear_zone)
    assert cart["title"] == "kehVM"
    assert cart["box"]["x1"] >= clear_zone["x1"]
    assert cart["box"]["y2"] <= clear_zone["y2"]

def test_labels_from_constraints():
    from constraints import Constraints
    c = Constraints()
    c.edge("J6", side="top", label="KV-01 HDMI IN")
    c.edge("J9", side="top", label="KV-04 ETH")
    placed = {"J6": (15, 3.5), "J9": (82, 9)}
    labels = compute_labels(c, placed)
    assert any(l["text"] == "KV-01 HDMI IN" for l in labels)
```

- [ ] **Step 2-4: Implement silkscreen.py, test, pass**

Cartouche layout: box with ruled lines, title row, description row, REV|DATE cells. All positions computed from the clear zone rectangle — no hardcoded coordinates.

- [ ] **Step 5: Commit**

```bash
git add scripts/kicad/placer/silkscreen.py scripts/kicad/tests/test_silkscreen.py
git commit -m "feat(hardware): USGC silkscreen generator — cartouche + labels"
```

---

### Task 7: Verification Module

**Files:**
- Create: `scripts/kicad/placer/verify.py`
- Test: `scripts/kicad/tests/test_verify.py`

- [ ] **Step 1: Write failing test**

```python
# scripts/kicad/tests/test_verify.py
from placer.verify import check_pads_in_board, check_overlaps

def test_pad_outside_board_detected():
    board = {"width": 100, "height": 80}
    pads = [{"ref": "J6", "x": -1.0, "y": 5.0}]  # outside left edge
    violations = check_pads_in_board(pads, board)
    assert len(violations) == 1
    assert "J6" in violations[0]

def test_all_pads_inside_passes():
    board = {"width": 100, "height": 80}
    pads = [{"ref": "C1", "x": 10, "y": 20}, {"ref": "C2", "x": 50, "y": 40}]
    violations = check_pads_in_board(pads, board)
    assert len(violations) == 0

def test_overlap_detected():
    placed = [
        {"ref": "U1", "x": 10, "y": 10, "w": 9, "h": 7},
        {"ref": "C1", "x": 12, "y": 12, "w": 2, "h": 1},  # overlaps U1
    ]
    overlaps = check_overlaps(placed)
    assert len(overlaps) >= 1
```

- [ ] **Step 2-4: Implement, test, pass**

- [ ] **Step 5: Commit**

```bash
git add scripts/kicad/placer/verify.py scripts/kicad/tests/test_verify.py
git commit -m "feat(hardware): placement verification — pad bounds + overlap checks"
```

---

### Task 8: Layout Board Orchestrator

**Files:**
- Create: `scripts/kicad/layout_board.py`
- Modify: `scripts/kicad/gen_schematics.py` — add constraint definitions

This is the main script that ties everything together. It connects to KiCad via kipy and runs all placement phases.

- [ ] **Step 1: Add constraints to gen_schematics.py**

Add a `def kvm_constraints()` function at the end of gen_schematics.py that returns a `Constraints` object with all placement metadata for the KVM board. This is the declarative layout definition.

- [ ] **Step 2: Implement layout_board.py**

The orchestrator:
1. Reads constraints from `gen_schematics.kvm_constraints()`
2. Reads board config from `board_config.py`
3. Connects to KiCad via kipy (or `kicad-cli api-server`)
4. Reads footprint geometry from the board
5. Runs placer phases: outline → modules → zones → edges → groups → near → silkscreen → zones → fill → verify
6. Reports results

- [ ] **Step 3: Test end-to-end with KiCad running**

Run: `cd scripts/kicad && uv run layout_board.py`
Expected: Board placed, all pads inside, no overlaps, zones filled

- [ ] **Step 4: Commit**

```bash
git add scripts/kicad/layout_board.py scripts/kicad/gen_schematics.py
git commit -m "feat(hardware): layout_board.py orchestrator — full declarative placement"
```

---

### Task 9: KiCadRoutingTools Integration

**Files:**
- Modify: `mise.toml` — update kicad:route task
- Create: `scripts/kicad/route_board.py` — wrapper that invokes KiCadRoutingTools

- [ ] **Step 1: Install KiCadRoutingTools**

```bash
git clone https://github.com/drandyhaas/KiCadRoutingTools.git .tools/KiCadRoutingTools
cd .tools/KiCadRoutingTools && cargo build --release  # build Rust accelerator
```

- [ ] **Step 2: Create route_board.py wrapper**

Script that:
1. Calls KiCadRoutingTools CLI with the board file
2. Filters out power nets (handled by zones)
3. Reports routing results

- [ ] **Step 3: Update mise.toml with new tasks**

Add `kicad:layout`, `kicad:drc`, `kicad:build` tasks. Update `kicad:route` to use KiCadRoutingTools.

```toml
[tasks."kicad:layout"]
description = "Run smart placer on PCB (requires KiCad running)"
run = "uv run scripts/kicad/layout_board.py"

[tasks."kicad:drc"]
description = "Run DRC on PCB"
run = "kicad-cli pcb drc hardware/kvm-carrier.kicad_pcb --format json --exit-code-violations --refill-zones"

[tasks."kicad:build"]
description = "Full PCB pipeline: gen → layout → route → DRC → render"
depends = ["kicad:gen", "kicad:layout", "kicad:route", "kicad:drc", "kicad:render"]
```

- [ ] **Step 4: Test full pipeline**

Run: `mise run kicad:build`

- [ ] **Step 5: Commit**

```bash
git add mise.toml scripts/kicad/route_board.py
git commit -m "feat(hardware): full kicad:build pipeline — gen → layout → route → DRC → render"
```

---

### Task 10: Update AGENTS.md + Delete Old Script

**Files:**
- Modify: `AGENTS.md`
- Delete: `scripts/kicad/place_components.py`

- [ ] **Step 1: Update AGENTS.md** with new pipeline, constraint language, mise tasks

- [ ] **Step 2: Delete place_components.py** (replaced by layout_board.py)

- [ ] **Step 3: Commit**

```bash
git rm scripts/kicad/place_components.py
git add AGENTS.md
git commit -m "chore: replace place_components.py with declarative layout pipeline"
```
