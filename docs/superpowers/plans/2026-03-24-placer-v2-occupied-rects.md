# Placer V2 — Occupied-Rectangles Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace zone-subdivision placement with occupied-rectangle bin packing, adding height clearance, manufacturing constraints, component rotation, and general exclusion anchoring.

**Architecture:** A `PlacementState` object tracks all occupied rectangles and provides `is_free()` / `find_free_rect()` queries. Zone names resolve to regions dynamically via `resolve_region()`. Groups find free space through maximal-rectangles search with preferred-region bias. All hardcoded clearances move to `ManufacturingConstraint`.

**Tech Stack:** Python 3.11+, pytest, dataclasses. No new dependencies.

**Spec:** `docs/superpowers/specs/2026-03-24-placer-v2-occupied-rects-design.md`

**Working directory:** `.worktrees/declarative-pcb-pipeline/`

**Test runner:** `cd scripts/kicad && uv run pytest tests/ -v`

---

## File Structure

| File | Action | Responsibility |
|------|--------|----------------|
| `scripts/kicad/constraints.py` | EXTEND | Add `AnchoredExclusion`, `ManufacturingConstraint`, `orientation` on `GroupConstraint`, `body_clearance` on `ModuleConstraint`, new builder methods on `Constraints` |
| `scripts/kicad/placer/occupied.py` | NEW | `OccupiedRect`, `PlacementState`, `PlacementError`, `get_component_height()` |
| `scripts/kicad/placer/regions.py` | NEW | `resolve_region()`, `resolve_exclusions()` |
| `scripts/kicad/placer/groups.py` | REWRITE | Use `PlacementState` + `resolve_region()`, rotation search, `PlacementError` on failure |
| `scripts/kicad/placer/near.py` | UPDATE | Replace `occupied` list param with `PlacementState` |
| `scripts/kicad/placer/silkscreen.py` | MINOR | Accept `PlacementState` for cartouche bounds lookup |
| `scripts/kicad/placer/verify.py` | MINOR | Optional cross-check against `PlacementState` |
| `scripts/kicad/placer/zones.py` | DELETE | Replaced by `regions.py` |
| `scripts/kicad/layout_board.py` | SIMPLIFY | Thread `PlacementState`, remove phases 4/5b |
| `scripts/kicad/tests/test_constraints.py` | EXTEND | Tests for new constraint types and builder methods |
| `scripts/kicad/tests/test_occupied.py` | NEW | Tests for `PlacementState`, height clearance, maximal rects |
| `scripts/kicad/tests/test_regions.py` | NEW | Tests for `resolve_region()` and `resolve_exclusions()` |
| `scripts/kicad/tests/test_group_placer.py` | REWRITE | Tests for V2 `place_group()` with `PlacementState` |
| `scripts/kicad/tests/test_zones.py` | DELETE | Replaced by `test_regions.py` |

---

### Task 1: Extend constraints.py — new dataclasses and builder methods

**Files:**
- Modify: `scripts/kicad/constraints.py`
- Modify: `scripts/kicad/tests/test_constraints.py`

- [ ] **Step 1: Write failing tests for ManufacturingConstraint**

Add to `scripts/kicad/tests/test_constraints.py`:

```python
from constraints import (
    ManufacturingConstraint, AnchoredExclusion,
    Constraints, GroupConstraint, ModuleConstraint,
)


class TestManufacturingConstraint:
    def test_defaults(self):
        m = ManufacturingConstraint()
        assert m.min_component_clearance == 0.5
        assert m.min_edge_clearance == 0.3
        assert m.min_trace_width == 0.15
        assert m.fab is None

    def test_override(self):
        m = ManufacturingConstraint(min_component_clearance=1.0, fab="jlcpcb")
        assert m.min_component_clearance == 1.0
        assert m.fab == "jlcpcb"
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `cd scripts/kicad && uv run pytest tests/test_constraints.py::TestManufacturingConstraint -v`
Expected: FAIL — `ManufacturingConstraint` not importable

- [ ] **Step 3: Implement ManufacturingConstraint dataclass**

Add to `scripts/kicad/constraints.py` after the `ExclusionZone` class:

```python
@dataclass
class ManufacturingConstraint:
    """Manufacturing rules that drive placement clearances and routing parameters."""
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

- [ ] **Step 4: Run tests to verify they pass**

Run: `cd scripts/kicad && uv run pytest tests/test_constraints.py::TestManufacturingConstraint -v`
Expected: PASS

- [ ] **Step 5: Write failing tests for AnchoredExclusion**

```python
class TestAnchoredExclusion:
    def test_corner_anchored(self):
        a = AnchoredExclusion(name="cart", corner="bottom_right", width=30, height=22, margin=1.0)
        assert a.corner == "bottom_right"
        assert a.width == 30
        assert a.margin == 1.0
        assert a.edge is None

    def test_edge_anchored(self):
        a = AnchoredExclusion(name="top_clear", edge="top", depth=5.0)
        assert a.edge == "top"
        assert a.depth == 5.0
        assert a.corner is None

    def test_around_anchored(self):
        a = AnchoredExclusion(name="usb_clear", around="J3", width=14, height=6, margin=5.0)
        assert a.around == "J3"
        assert a.width == 14
        assert a.height == 6
        assert a.margin == 5.0
```

- [ ] **Step 6: Implement AnchoredExclusion dataclass**

Add to `scripts/kicad/constraints.py` after `ExclusionZone`:

```python
@dataclass
class AnchoredExclusion:
    """An exclusion defined relative to board geometry or a ref.
    Resolved to ExclusionZone before placement begins."""
    name: str
    corner: str | None = None
    edge: str | None = None
    around: str | None = None
    width: float | None = None
    height: float | None = None
    depth: float | None = None
    margin: float = 0.0
```

- [ ] **Step 7: Run tests, verify pass**

Run: `cd scripts/kicad && uv run pytest tests/test_constraints.py::TestAnchoredExclusion -v`

- [ ] **Step 8: Write failing tests for new fields on GroupConstraint and ModuleConstraint**

```python
class TestGroupConstraintOrientation:
    def test_default_orientation_is_none(self):
        g = GroupConstraint(name="g", refs=["R1"], zone="center", stack="vertical")
        assert g.orientation is None

    def test_prefer_0(self):
        g = GroupConstraint(name="g", refs=["R1"], zone="center", stack="vertical", orientation="prefer_0")
        assert g.orientation == "prefer_0"

    def test_fixed(self):
        g = GroupConstraint(name="g", refs=["R1"], zone="center", stack="vertical", orientation="fixed")
        assert g.orientation == "fixed"


class TestModuleConstraintBodyClearance:
    def test_default_body_clearance(self):
        m = ModuleConstraint(name="ESP32", headers=["J1", "J2"], spacing=25, edge="left")
        assert m.body_clearance == 3.0

    def test_custom_body_clearance(self):
        m = ModuleConstraint(name="DuoS", headers=["J3", "J4"], spacing=30, edge="right", body_clearance=5.0)
        assert m.body_clearance == 5.0
```

- [ ] **Step 9: Add `orientation` to GroupConstraint, `body_clearance` to ModuleConstraint**

In `scripts/kicad/constraints.py`, add field to `GroupConstraint`:
```python
    orientation: str | None = None  # None, "fixed", "prefer_0", "prefer_90", etc.
```

Add field to `ModuleConstraint`:
```python
    body_clearance: float = 3.0  # mm of vertical clearance under the module
```

- [ ] **Step 10: Run tests, verify pass**

Run: `cd scripts/kicad && uv run pytest tests/test_constraints.py::TestGroupConstraintOrientation tests/test_constraints.py::TestModuleConstraintBodyClearance -v`

- [ ] **Step 11: Write failing tests for new Constraints builder methods**

```python
class TestConstraintsManufacturing:
    def test_manufacturing_builder(self):
        c = Constraints().manufacturing(min_component_clearance=1.0, fab="jlcpcb")
        assert c.mfg().min_component_clearance == 1.0
        assert c.mfg().fab == "jlcpcb"

    def test_mfg_defaults_when_not_set(self):
        c = Constraints()
        assert c.mfg().min_component_clearance == 0.5
        assert c.mfg().fab is None

    def test_manufacturing_returns_self_for_chaining(self):
        c = Constraints()
        result = c.manufacturing(fab="pcbway")
        assert result is c


class TestConstraintsExcludeAnchored:
    def test_absolute_exclude_unchanged(self):
        c = Constraints().exclude("z", x1=10, y1=10, x2=20, y2=20)
        exs = list(c.exclusions())
        assert len(exs) == 1
        assert exs[0].x1 == 10

    def test_corner_anchored_stored_separately(self):
        c = Constraints().exclude("cart", corner="bottom_right", width=30, height=22)
        assert len(list(c.exclusions())) == 0
        assert len(list(c.anchored_exclusions())) == 1
        a = list(c.anchored_exclusions())[0]
        assert a.corner == "bottom_right"

    def test_mixed_absolute_and_anchored(self):
        c = (Constraints()
             .exclude("z1", x1=0, y1=0, x2=10, y2=10)
             .exclude("z2", corner="top_left", width=5, height=5))
        assert len(list(c.exclusions())) == 1
        assert len(list(c.anchored_exclusions())) == 1

    def test_group_orientation_in_builder(self):
        c = Constraints().group("g", refs=["R1"], zone="center", stack="vertical", orientation="prefer_90")
        g = c.get_group("g")
        assert g.orientation == "prefer_90"

    def test_module_body_clearance_in_builder(self):
        c = Constraints().module("ESP32", headers=["J1", "J2"], spacing=25, edge="left", body_clearance=4.0)
        m = c.get_module("ESP32")
        assert m.body_clearance == 4.0
```

- [ ] **Step 12: Implement builder methods**

Update `Constraints` class in `scripts/kicad/constraints.py`:

Add field:
```python
    _anchored: list[AnchoredExclusion] = field(default_factory=list, repr=False)
    _manufacturing: ManufacturingConstraint | None = field(default=None, repr=False)
```

Replace `exclude()` method:
```python
    def exclude(
        self,
        name: str,
        *,
        x1: float | None = None, y1: float | None = None,
        x2: float | None = None, y2: float | None = None,
        corner: str | None = None,
        edge: str | None = None,
        around: str | None = None,
        width: float | None = None,
        height: float | None = None,
        depth: float | None = None,
        margin: float = 0.0,
    ) -> "Constraints":
        """Add an exclusion zone — absolute or anchored."""
        abs_coords = [x1, y1, x2, y2]
        has_some_abs = any(v is not None for v in abs_coords)
        has_all_abs = all(v is not None for v in abs_coords)
        has_anchor = any(v is not None for v in [corner, edge, around])
        if has_all_abs and has_anchor:
            raise ValueError(f"Exclusion '{name}': provide absolute coords OR anchoring, not both")
        if has_some_abs and not has_all_abs:
            raise ValueError(f"Exclusion '{name}': must provide all four of x1,y1,x2,y2 or none")
        if has_all_abs:
            self._exclusions.append(ExclusionZone(name=name, x1=x1, y1=y1, x2=x2, y2=y2))
        else:
            self._anchored.append(AnchoredExclusion(
                name=name, corner=corner, edge=edge, around=around,
                width=width, height=height, depth=depth, margin=margin))
        return self
```

Add new builder methods:
```python
    def manufacturing(self, **kwargs) -> "Constraints":
        """Set manufacturing constraints."""
        self._manufacturing = ManufacturingConstraint(**kwargs)
        return self

    def mfg(self) -> ManufacturingConstraint:
        """Return manufacturing constraints, or defaults if not set."""
        return self._manufacturing or ManufacturingConstraint()
```

Add `anchored_exclusions()` iterator:
```python
    def anchored_exclusions(self) -> Iterator[AnchoredExclusion]:
        """Iterate over all AnchoredExclusions."""
        return iter(self._anchored)
```

Update `group()` builder to accept `orientation`:
```python
    def group(
        self,
        name: str,
        *,
        refs: list[str],
        zone: str,
        stack: str,
        spacing: float = 4.0,
        orientation: str | None = None,
    ) -> "Constraints":
        self._groups.append(GroupConstraint(
            name=name, refs=refs, zone=zone, stack=stack,
            spacing=spacing, orientation=orientation))
        return self
```

Update `module()` builder to accept `body_clearance`:
```python
    def module(
        self,
        name: str,
        *,
        headers: list[str],
        spacing: float,
        edge: str,
        body_clearance: float = 3.0,
    ) -> "Constraints":
        self._modules.append(ModuleConstraint(
            name=name, headers=headers, spacing=spacing,
            edge=edge, body_clearance=body_clearance))
        return self
```

- [ ] **Step 13: Run ALL constraint tests**

Run: `cd scripts/kicad && uv run pytest tests/test_constraints.py -v`
Expected: ALL PASS (existing + new)

- [ ] **Step 14: Commit**

```bash
git add scripts/kicad/constraints.py scripts/kicad/tests/test_constraints.py
git commit -m "feat(constraints): add ManufacturingConstraint, AnchoredExclusion, orientation, body_clearance"
```

---

### Task 2: Create placer/occupied.py — PlacementState core

**Files:**
- Create: `scripts/kicad/placer/occupied.py`
- Create: `scripts/kicad/tests/test_occupied.py`

- [ ] **Step 1: Write failing tests for OccupiedRect and PlacementState basics**

Create `scripts/kicad/tests/test_occupied.py`:

```python
# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest"]
# ///
"""Tests for PlacementState — occupied-rectangle bin packing."""

import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import pytest
from constraints import ManufacturingConstraint
from placer.occupied import OccupiedRect, PlacementState, PlacementError, get_component_height


class TestOccupiedRect:
    def test_fields(self):
        r = OccupiedRect(x=10, y=20, w=5, h=3, name="U1")
        assert r.x == 10 and r.y == 20
        assert r.w == 5 and r.h == 3
        assert r.name == "U1"
        assert r.max_height is None

    def test_max_height(self):
        r = OccupiedRect(x=0, y=0, w=10, h=10, name="body", max_height=3.0)
        assert r.max_height == 3.0


class TestPlacementStatePlace:
    def test_place_adds_rect(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        r = state.place("U1", 10, 10, 5, 3)
        assert isinstance(r, OccupiedRect)
        assert len(state.occupied) == 1

    def test_place_with_max_height(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        r = state.place("body", 10, 10, 20, 50, max_height=3.0)
        assert r.max_height == 3.0


class TestPlacementStateGet:
    def test_get_existing(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        state.place("U1", 10, 10, 5, 3)
        r = state.get("U1")
        assert r is not None
        assert r.name == "U1"

    def test_get_missing(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        assert state.get("U99") is None


class TestPlacementStateIsFree:
    def test_empty_board_is_free(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        assert state.is_free(10, 10, 5, 5) is True

    def test_overlapping_rect_not_free(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        state.place("U1", 10, 10, 10, 10)
        assert state.is_free(15, 15, 5, 5) is False

    def test_adjacent_rect_is_free(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        state.place("U1", 10, 10, 10, 10)
        assert state.is_free(20, 10, 5, 5) is True

    def test_outside_board_not_free(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        assert state.is_free(98, 10, 5, 5) is False

    def test_height_clearance_short_component_fits(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        state.place("body", 10, 10, 20, 20, max_height=3.0)
        assert state.is_free(15, 15, 5, 5, component_height=1.0) is True

    def test_height_clearance_tall_component_blocked(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        state.place("body", 10, 10, 20, 20, max_height=3.0)
        assert state.is_free(15, 15, 5, 5, component_height=8.0) is False

    def test_solid_block_ignores_component_height(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        state.place("U1", 10, 10, 10, 10)  # no max_height = solid
        assert state.is_free(12, 12, 3, 3, component_height=0.5) is False
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `cd scripts/kicad && uv run pytest tests/test_occupied.py -v`
Expected: FAIL — module not found

- [ ] **Step 3: Implement OccupiedRect, PlacementState basics (place, get, is_free)**

Create `scripts/kicad/placer/occupied.py`:

```python
"""Occupied-rectangle bin packing for PCB component placement.

PlacementState tracks all occupied space on the board and provides
free-space queries via maximal-rectangles algorithm.
"""

from __future__ import annotations

from dataclasses import dataclass, field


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
    max_height: float | None = None


class PlacementError(Exception):
    """Raised when a group cannot be placed on the board."""
    def __init__(self, group_name: str, required_w: float, required_h: float,
                 free_rects: list[tuple[float, float, float, float]]):
        self.group_name = group_name
        self.required = (required_w, required_h)
        self.free_rects = free_rects
        super().__init__(
            f"Cannot place group '{group_name}': needs {required_w:.1f}x{required_h:.1f}mm, "
            f"{len(free_rects)} free rects available"
        )


class PlacementState:
    """Tracks occupied rectangles and provides free-space queries."""

    def __init__(self, board_w: float, board_h: float, mfg: "ManufacturingConstraint"):
        from constraints import ManufacturingConstraint as _MC
        self.board_w = board_w
        self.board_h = board_h
        self.mfg = mfg
        self.occupied: list[OccupiedRect] = []

    def place(self, name: str, x: float, y: float, w: float, h: float,
              max_height: float | None = None) -> OccupiedRect:
        """Register an occupied rectangle and return it."""
        rect = OccupiedRect(x=x, y=y, w=w, h=h, name=name, max_height=max_height)
        self.occupied.append(rect)
        return rect

    def get(self, name: str) -> OccupiedRect | None:
        """Retrieve an occupied rect by name."""
        for r in self.occupied:
            if r.name == name:
                return r
        return None

    def is_free(self, x: float, y: float, w: float, h: float,
                component_height: float | None = None) -> bool:
        """Check if a rectangle is free of conflicts.

        Args:
            x, y: top-left corner
            w, h: dimensions
            component_height: if set, rects with max_height >= component_height
                              are not considered blocking
        """
        # Must be within board bounds
        if x < 0 or y < 0 or x + w > self.board_w or y + h > self.board_h:
            return False

        for r in self.occupied:
            # Height clearance: if the occupied rect has a roof and the component fits under
            if (r.max_height is not None
                    and component_height is not None
                    and component_height <= r.max_height):
                continue

            # AABB overlap test
            if x < r.x + r.w and x + w > r.x and y < r.y + r.h and y + h > r.y:
                return False

        return True
```

- [ ] **Step 4: Run tests to verify they pass**

Run: `cd scripts/kicad && uv run pytest tests/test_occupied.py -v`
Expected: PASS

- [ ] **Step 5: Write failing tests for find_free_rect and free_rects**

Add to `tests/test_occupied.py`:

```python
class TestFindFreeRect:
    def test_empty_board_returns_full_board(self):
        state = PlacementState(100, 80, ManufacturingConstraint(min_component_clearance=0))
        rect = state.find_free_rect(10, 10)
        assert rect is not None
        x, y, w, h = rect
        assert w >= 10 and h >= 10

    def test_finds_space_beside_occupied(self):
        state = PlacementState(100, 80, ManufacturingConstraint(min_component_clearance=0))
        state.place("U1", 0, 0, 50, 80)
        rect = state.find_free_rect(10, 10)
        assert rect is not None
        x, y, w, h = rect
        # Must not overlap U1
        assert x >= 50 or x + w <= 0

    def test_returns_none_when_no_space(self):
        state = PlacementState(20, 20, ManufacturingConstraint(min_component_clearance=0))
        state.place("full", 0, 0, 20, 20)
        assert state.find_free_rect(5, 5) is None

    def test_preferred_region_used_when_available(self):
        state = PlacementState(100, 80, ManufacturingConstraint(min_component_clearance=0))
        state.place("left", 0, 0, 30, 80)
        rect = state.find_free_rect(10, 10, preferred_region=(60, 0, 40, 80))
        assert rect is not None
        x, y, w, h = rect
        assert x >= 60

    def test_falls_back_when_preferred_full(self):
        state = PlacementState(100, 80, ManufacturingConstraint(min_component_clearance=0))
        state.place("blocker", 60, 0, 40, 80)  # fills preferred region
        rect = state.find_free_rect(10, 10, preferred_region=(60, 0, 40, 80))
        assert rect is not None
        x, y, w, h = rect
        assert x < 60  # found space outside preferred region

    def test_margin_respected(self):
        state = PlacementState(100, 80, ManufacturingConstraint(min_component_clearance=2.0))
        state.place("U1", 40, 30, 10, 10)
        rect = state.find_free_rect(10, 10)
        assert rect is not None
        x, y, w, h = rect
        # The found rect must not overlap U1 + 2mm margin on each side
        # U1 occupies [40,50] x [30,40], margin zone is [38,52] x [28,42]
        u1_margin = (38, 28, 14, 14)
        mx, my, mw, mh = u1_margin
        overlaps = not (x >= mx + mw or x + w <= mx or y >= my + mh or y + h <= my)
        assert not overlaps, f"Rect ({x},{y},{w},{h}) overlaps U1 margin zone"

    def test_height_clearance_in_search(self):
        state = PlacementState(100, 80, ManufacturingConstraint(min_component_clearance=0))
        state.place("roof", 0, 0, 100, 80, max_height=3.0)
        # Short component should find space under roof
        rect = state.find_free_rect(10, 10, component_height=1.0)
        assert rect is not None
        # Tall component should not
        rect = state.find_free_rect(10, 10, component_height=8.0)
        assert rect is None


class TestFreeRects:
    def test_empty_board_one_rect(self):
        state = PlacementState(100, 80, ManufacturingConstraint(min_component_clearance=0))
        rects = state.free_rects()
        assert len(rects) >= 1
        # Should contain the full board
        assert any(w >= 99 and h >= 79 for _, _, w, h in rects)

    def test_one_occupied_splits_space(self):
        state = PlacementState(100, 80, ManufacturingConstraint(min_component_clearance=0))
        state.place("U1", 40, 30, 20, 20)
        rects = state.free_rects()
        assert len(rects) > 1

    def test_min_size_filter(self):
        state = PlacementState(100, 80, ManufacturingConstraint(min_component_clearance=0))
        state.place("big", 0, 0, 95, 75)
        rects = state.free_rects(min_w=10, min_h=10)
        # Remaining space is small strips, should be filtered out
        for _, _, w, h in rects:
            assert w >= 10 and h >= 10
```

- [ ] **Step 6: Run tests, verify they fail**

Run: `cd scripts/kicad && uv run pytest tests/test_occupied.py::TestFindFreeRect tests/test_occupied.py::TestFreeRects -v`

- [ ] **Step 7: Implement maximal-rectangles algorithm, find_free_rect, free_rects**

Add to `scripts/kicad/placer/occupied.py` in `PlacementState`:

```python
    def _blockers(self, component_height: float | None = None,
                   margin: float = 0) -> list[tuple[float, float, float, float]]:
        """Return blocking rects, filtered by height clearance, optionally inflated by margin."""
        result = []
        for r in self.occupied:
            if (r.max_height is not None
                    and component_height is not None
                    and component_height <= r.max_height):
                continue
            result.append((r.x - margin, r.y - margin,
                           r.w + 2 * margin, r.h + 2 * margin))
        return result

    def free_rects(
        self,
        min_w: float = 0,
        min_h: float = 0,
        component_height: float | None = None,
    ) -> list[tuple[float, float, float, float]]:
        """Return all maximal free rectangles on the board."""
        blockers = self._blockers(component_height)
        return _maximal_free_rects(blockers, self.board_w, self.board_h, min_w, min_h)

    def find_free_rect(
        self,
        min_w: float,
        min_h: float,
        component_height: float | None = None,
        preferred_region: tuple[float, float, float, float] | None = None,
        margin: float | None = None,
    ) -> tuple[float, float, float, float] | None:
        """Find a free rectangle large enough for the given dimensions.

        Applies margin around occupied rects. If preferred_region is set,
        filters for rects inside it first, then falls back to the full board.
        """
        if margin is None:
            margin = self.mfg.min_component_clearance

        blockers = self._blockers(component_height, margin)
        maximal = _maximal_free_rects(blockers, self.board_w, self.board_h, min_w, min_h)

        if not maximal:
            return None

        def _score(rect: tuple[float, float, float, float]) -> float:
            x, y, w, h = rect
            area = w * h
            if preferred_region:
                px, py, pw, ph = preferred_region
                if x >= px and y >= py and x + w <= px + pw and y + h <= py + ph:
                    return area + 1_000_000
                ox = max(0, min(x + w, px + pw) - max(x, px))
                oy = max(0, min(y + h, py + ph) - max(y, py))
                return area + ox * oy
            return area

        return max(maximal, key=_score)
```

Add as a module-level helper in `occupied.py` (outside the class):

```python
def _maximal_free_rects(
    blockers: list[tuple[float, float, float, float]],
    board_w: float,
    board_h: float,
    min_w: float = 0,
    min_h: float = 0,
) -> list[tuple[float, float, float, float]]:
    """Maximal-rectangles algorithm: split board against blockers, keep maximal results."""
    free: list[tuple[float, float, float, float]] = [(0, 0, board_w, board_h)]

    for bx, by, bw, bh in blockers:
        new_free = []
        for fx, fy, fw, fh in free:
            if fx >= bx + bw or fx + fw <= bx or fy >= by + bh or fy + fh <= by:
                new_free.append((fx, fy, fw, fh))
                continue
            if fx < bx:
                new_free.append((fx, fy, bx - fx, fh))
            if fx + fw > bx + bw:
                new_free.append((bx + bw, fy, fx + fw - bx - bw, fh))
            if fy < by:
                new_free.append((fx, fy, fw, by - fy))
            if fy + fh > by + bh:
                new_free.append((fx, by + bh, fw, fy + fh - by - bh))
        free = new_free

    maximal = []
    for i, (ax, ay, aw, ah) in enumerate(free):
        contained = False
        for j, (bx, by, bw, bh) in enumerate(free):
            if i != j and bx <= ax and by <= ay and bx + bw >= ax + aw and by + bh >= ay + ah:
                contained = True
                break
        if not contained and aw >= min_w and ah >= min_h:
            maximal.append((ax, ay, aw, ah))

    return maximal
```

- [ ] **Step 8: Run tests to verify pass**

Run: `cd scripts/kicad && uv run pytest tests/test_occupied.py -v`
Expected: PASS

- [ ] **Step 9: Write failing tests for get_component_height**

Add to `tests/test_occupied.py`:

```python
class TestGetComponentHeight:
    def test_0402_package(self):
        assert get_component_height("C1", "C_0402_1005Metric") == 0.5

    def test_soic_package(self):
        assert get_component_height("U1", "SOIC-8_3.9x4.9mm") == 2.0

    def test_pin_header(self):
        assert get_component_height("J1", "PinHeader_2x13_P2.54mm") == 10.0

    def test_unknown_defaults_to_5(self):
        assert get_component_height("X1", "SomeWeirdPackage") == 5.0
```

- [ ] **Step 10: Implement get_component_height**

Add to `scripts/kicad/placer/occupied.py`:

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

_DEFAULT_HEIGHT = 5.0


def get_component_height(ref: str, fp_name: str) -> float:
    """Estimate component height from footprint name. Default 5.0mm."""
    for pattern, height in _HEIGHT_DEFAULTS.items():
        if pattern in fp_name:
            return height
    return _DEFAULT_HEIGHT
```

- [ ] **Step 11: Run all occupied tests**

Run: `cd scripts/kicad && uv run pytest tests/test_occupied.py -v`
Expected: ALL PASS

- [ ] **Step 12: Commit**

```bash
git add scripts/kicad/placer/occupied.py scripts/kicad/tests/test_occupied.py
git commit -m "feat(placer): add PlacementState with maximal-rectangles bin packing"
```

---

### Task 3: Create placer/regions.py — zone name resolution

**Files:**
- Create: `scripts/kicad/placer/regions.py`
- Create: `scripts/kicad/tests/test_regions.py`

- [ ] **Step 1: Write failing tests for resolve_region**

Create `scripts/kicad/tests/test_regions.py`:

```python
# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest"]
# ///
"""Tests for region resolution — replaces zone computation."""

import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import pytest
from board_config import BoardConfig
from constraints import Constraints, ManufacturingConstraint
from placer.occupied import PlacementState
from placer.regions import resolve_region, resolve_exclusions


def _cfg():
    """Shared BoardConfig for all region tests."""
    return BoardConfig()


def _state(cfg=None):
    """PlacementState with dimensions matching the BoardConfig."""
    if cfg is None:
        cfg = _cfg()
    return PlacementState(cfg.width, cfg.height, ManufacturingConstraint())


class TestResolveRegionTopStrip:
    def test_top_strip(self):
        cfg = _cfg()
        state = _state(cfg)
        r = resolve_region("top_strip", state, Constraints(), cfg)
        assert r is not None
        x, y, w, h = r
        assert y == 0
        assert h == 20.0
        assert w == pytest.approx(cfg.width)

    def test_bottom_strip(self):
        cfg = _cfg()
        state = _state(cfg)
        r = resolve_region("bottom_strip", state, Constraints(), cfg)
        assert r is not None
        x, y, w, h = r
        assert y == pytest.approx(cfg.height - 20.0)
        assert h == 20.0


class TestResolveRegionCenter:
    def test_center_no_modules_full_board(self):
        cfg = _cfg()
        state = _state(cfg)
        r = resolve_region("center", state, Constraints(), cfg)
        assert r is not None
        x, y, w, h = r
        assert x == 0 and y == 0
        assert w == pytest.approx(cfg.width)
        assert h == pytest.approx(cfg.height)

    def test_center_with_two_modules(self):
        cfg = _cfg()
        c = (Constraints()
             .module("ESP32", headers=["J10", "J11"], spacing=25, edge="left")
             .module("DuoS", headers=["J20", "J21"], spacing=30, edge="right"))
        state = _state(cfg)
        # Place headers as the layout_board would
        state.place("J10", 0, 0, 2, 50)     # left outer
        state.place("J11", 25, 0, 2, 50)    # left inner
        state.place("J21", cfg.width - 32, 0, 2, 50)  # right inner
        state.place("J20", cfg.width - 2, 0, 2, 50)   # right outer
        r = resolve_region("center", state, c, cfg)
        assert r is not None
        x, y, w, h = r
        # Center should be between J11 right edge and J21 left edge
        assert x == pytest.approx(27)  # J11.x + J11.w
        assert x + w == pytest.approx(cfg.width - 32)  # J21.x


class TestResolveRegionUnderModule:
    def test_under_module_left(self):
        cfg = _cfg()
        c = Constraints().module("ESP32", headers=["J10", "J11"], spacing=25, edge="left")
        state = _state(cfg)
        state.place("J10", 0, 0, 2, 50)
        state.place("J11", 25, 0, 2, 50)
        r = resolve_region("under_module:ESP32", state, c, cfg)
        assert r is not None
        x, y, w, h = r
        # Between the two headers
        assert x == pytest.approx(2)   # J10.x + J10.w
        assert x + w == pytest.approx(25)  # J11.x

    def test_unknown_module_returns_none(self):
        cfg = _cfg()
        state = _state(cfg)
        r = resolve_region("under_module:NOPE", state, Constraints(), cfg)
        assert r is None


class TestResolveRegionCustomName:
    def test_named_occupied_rect(self):
        cfg = _cfg()
        state = _state(cfg)
        state.place("my_zone", 10, 20, 30, 40)
        r = resolve_region("my_zone", state, Constraints(), cfg)
        assert r == (10, 20, 30, 40)

    def test_unknown_name_returns_none(self):
        cfg = _cfg()
        state = _state(cfg)
        r = resolve_region("no_such_zone", state, Constraints(), cfg)
        assert r is None
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `cd scripts/kicad && uv run pytest tests/test_regions.py -v`

- [ ] **Step 3: Implement resolve_region**

Create `scripts/kicad/placer/regions.py`:

```python
"""Region resolution — converts zone names to rectangular regions.

Replaces V1's zones.py. Zone names resolve dynamically from PlacementState
and Constraints rather than being pre-computed.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from board_config import BoardConfig
    from constraints import Constraints
    from placer.occupied import PlacementState

_TOP_STRIP_HEIGHT = 20.0
_BOTTOM_STRIP_HEIGHT = 20.0


def resolve_region(
    zone_name: str,
    state: "PlacementState",
    constraints: "Constraints",
    board: "BoardConfig",
) -> tuple[float, float, float, float] | None:
    """Resolve a zone name to a (x, y, w, h) rectangle, or None if unknown."""

    if zone_name == "top_strip":
        return (0, 0, board.width, _TOP_STRIP_HEIGHT)

    if zone_name == "bottom_strip":
        return (0, board.height - _BOTTOM_STRIP_HEIGHT, board.width, _BOTTOM_STRIP_HEIGHT)

    if zone_name == "center":
        return _resolve_center(state, constraints, board)

    if zone_name.startswith("under_module:"):
        mod_name = zone_name.split(":", 1)[1]
        return _resolve_under_module(mod_name, state, constraints)

    # Custom name: look up in occupied rects
    r = state.get(zone_name)
    if r is not None:
        return (r.x, r.y, r.w, r.h)

    return None


def _resolve_center(
    state: "PlacementState",
    constraints: "Constraints",
    board: "BoardConfig",
) -> tuple[float, float, float, float]:
    """Center corridor between innermost module headers."""
    left_right_edge: float | None = None   # rightmost right edge of left-side headers
    right_left_edge: float | None = None   # leftmost left edge of right-side headers

    for mod in constraints.modules():
        for href in mod.headers:
            r = state.get(href)
            if r is None:
                continue
            if mod.edge == "left":
                edge = r.x + r.w
                if left_right_edge is None or edge > left_right_edge:
                    left_right_edge = edge
            elif mod.edge == "right":
                edge = r.x
                if right_left_edge is None or edge < right_left_edge:
                    right_left_edge = edge

    x1 = left_right_edge if left_right_edge is not None else 0
    x2 = right_left_edge if right_left_edge is not None else board.width
    return (x1, 0, x2 - x1, board.height)


def _resolve_under_module(
    mod_name: str,
    state: "PlacementState",
    constraints: "Constraints",
) -> tuple[float, float, float, float] | None:
    """Region between a module's two headers."""
    mod = constraints.get_module(mod_name)
    if mod is None:
        return None

    rects = [state.get(h) for h in mod.headers]
    if any(r is None for r in rects):
        return None

    r0, r1 = rects[0], rects[1]
    # Sort by x position
    left = r0 if r0.x < r1.x else r1
    right = r1 if r0.x < r1.x else r0

    x1 = left.x + left.w
    x2 = right.x
    y1 = min(left.y, right.y)
    y2 = max(left.y + left.h, right.y + right.h)
    return (x1, y1, x2 - x1, y2 - y1)
```

- [ ] **Step 4: Run tests to verify pass**

Run: `cd scripts/kicad && uv run pytest tests/test_regions.py -v`

- [ ] **Step 5: Write failing tests for resolve_exclusions**

Add to `tests/test_regions.py`:

```python
class TestResolveExclusions:
    def test_corner_bottom_right(self):
        cfg = BoardConfig()
        c = Constraints().exclude("cart", corner="bottom_right", width=30, height=22, margin=1.0)
        result = resolve_exclusions(list(c.anchored_exclusions()), cfg, {})
        assert len(result) == 1
        ez = result[0]
        assert ez.name == "cart"
        assert ez.x2 == pytest.approx(cfg.width - 1.0)
        assert ez.y2 == pytest.approx(cfg.height - 1.0)
        assert ez.x2 - ez.x1 == pytest.approx(30)
        assert ez.y2 - ez.y1 == pytest.approx(22)

    def test_corner_top_left(self):
        cfg = BoardConfig()
        c = Constraints().exclude("logo", corner="top_left", width=15, height=10, margin=2.0)
        result = resolve_exclusions(list(c.anchored_exclusions()), cfg, {})
        ez = result[0]
        assert ez.x1 == pytest.approx(2.0)
        assert ez.y1 == pytest.approx(2.0)
        assert ez.x2 - ez.x1 == pytest.approx(15)

    def test_edge_top(self):
        cfg = BoardConfig()
        c = Constraints().exclude("top_clear", edge="top", depth=5.0)
        result = resolve_exclusions(list(c.anchored_exclusions()), cfg, {})
        ez = result[0]
        assert ez.x1 == 0
        assert ez.y1 == 0
        assert ez.x2 == pytest.approx(cfg.width)
        assert ez.y2 == pytest.approx(5.0)

    def test_around_ref(self):
        cfg = _cfg()
        # J3 is a 14x6 connector, add 5mm margin around it
        c = Constraints().exclude("usb_clear", around="J3", width=14, height=6, margin=5.0)
        placed = {"J3": (50.0, 40.0)}  # center position
        result = resolve_exclusions(list(c.anchored_exclusions()), cfg, placed)
        ez = result[0]
        # Exclusion = component bbox + margin on each side
        assert ez.x1 == pytest.approx(50.0 - 14/2 - 5.0)  # 38.0
        assert ez.y1 == pytest.approx(40.0 - 6/2 - 5.0)   # 32.0
        assert ez.x2 == pytest.approx(50.0 + 14/2 + 5.0)   # 62.0
        assert ez.y2 == pytest.approx(40.0 + 6/2 + 5.0)    # 48.0

    def test_around_ref_no_size_uses_margin_only(self):
        cfg = _cfg()
        c = Constraints().exclude("point_clear", around="J3", margin=5.0)
        placed = {"J3": (50.0, 40.0)}
        result = resolve_exclusions(list(c.anchored_exclusions()), cfg, placed)
        ez = result[0]
        # No width/height specified — margin from center point
        assert ez.x1 == pytest.approx(45.0)
        assert ez.y1 == pytest.approx(35.0)
        assert ez.x2 == pytest.approx(55.0)
        assert ez.y2 == pytest.approx(45.0)

    def test_around_unplaced_ref_raises(self):
        cfg = _cfg()
        c = Constraints().exclude("bad", around="J99", margin=5.0)
        with pytest.raises(ValueError, match="J99"):
            resolve_exclusions(list(c.anchored_exclusions()), cfg, {})
```

- [ ] **Step 6: Implement resolve_exclusions**

Add to `scripts/kicad/placer/regions.py`:

```python
from constraints import ExclusionZone, AnchoredExclusion


def resolve_exclusions(
    anchored: list["AnchoredExclusion"],
    board: "BoardConfig",
    placed_positions: dict[str, tuple[float, float]],
) -> list["ExclusionZone"]:
    """Convert anchored exclusions to absolute ExclusionZones."""
    from constraints import ExclusionZone

    result = []
    for a in anchored:
        if a.corner is not None:
            ez = _resolve_corner(a, board)
        elif a.edge is not None:
            ez = _resolve_edge(a, board)
        elif a.around is not None:
            ez = _resolve_around(a, placed_positions)
        else:
            raise ValueError(f"AnchoredExclusion '{a.name}' has no anchor type set")
        result.append(ez)
    return result


def _resolve_corner(a: "AnchoredExclusion", board: "BoardConfig") -> "ExclusionZone":
    from constraints import ExclusionZone
    w = a.width or 0
    h = a.height or 0
    m = a.margin

    if "right" in a.corner:
        x2 = board.width - m
        x1 = x2 - w
    else:
        x1 = m
        x2 = x1 + w

    if "bottom" in a.corner:
        y2 = board.height - m
        y1 = y2 - h
    else:
        y1 = m
        y2 = y1 + h

    return ExclusionZone(name=a.name, x1=x1, y1=y1, x2=x2, y2=y2)


def _resolve_edge(a: "AnchoredExclusion", board: "BoardConfig") -> "ExclusionZone":
    from constraints import ExclusionZone
    depth = a.depth or 0

    if a.edge == "top":
        return ExclusionZone(name=a.name, x1=0, y1=0, x2=board.width, y2=depth)
    elif a.edge == "bottom":
        return ExclusionZone(name=a.name, x1=0, y1=board.height - depth, x2=board.width, y2=board.height)
    elif a.edge == "left":
        return ExclusionZone(name=a.name, x1=0, y1=0, x2=depth, y2=board.height)
    elif a.edge == "right":
        return ExclusionZone(name=a.name, x1=board.width - depth, y1=0, x2=board.width, y2=board.height)
    else:
        raise ValueError(f"Unknown edge '{a.edge}' in exclusion '{a.name}'")


def _resolve_around(
    a: "AnchoredExclusion",
    placed: dict[str, tuple[float, float]],
) -> "ExclusionZone":
    from constraints import ExclusionZone
    if a.around not in placed:
        raise ValueError(
            f"AnchoredExclusion '{a.name}' references unplaced ref '{a.around}'"
        )
    cx, cy = placed[a.around]
    m = a.margin
    # Half-extents of the component (0 if not specified)
    hw = (a.width or 0) / 2
    hh = (a.height or 0) / 2
    return ExclusionZone(name=a.name,
                         x1=cx - hw - m, y1=cy - hh - m,
                         x2=cx + hw + m, y2=cy + hh + m)
```

- [ ] **Step 7: Run all region tests**

Run: `cd scripts/kicad && uv run pytest tests/test_regions.py -v`
Expected: ALL PASS

- [ ] **Step 8: Commit**

```bash
git add scripts/kicad/placer/regions.py scripts/kicad/tests/test_regions.py
git commit -m "feat(placer): add resolve_region and resolve_exclusions"
```

---

### Task 4: Rewrite placer/groups.py — PlacementState + rotation

**Files:**
- Modify: `scripts/kicad/placer/groups.py`
- Modify: `scripts/kicad/tests/test_group_placer.py`

- [ ] **Step 1: Write new failing tests for V2 place_group**

Rewrite `scripts/kicad/tests/test_group_placer.py` (V1 near tests are dropped here — they are re-added with the new API in Task 5):

```python
# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest"]
# ///
"""Tests for V2 group placer — uses PlacementState."""

import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import pytest
from board_config import BoardConfig
from constraints import Constraints, GroupConstraint, ManufacturingConstraint
from placer.occupied import PlacementState, PlacementError
from placer.groups import place_group


def _state(w=100, h=80):
    return PlacementState(w, h, ManufacturingConstraint(min_component_clearance=0))


def _cfg(w=100, h=80):
    return BoardConfig(width=w, height=h)


class TestPlaceGroupBasic:
    def test_vertical_group_places_all(self):
        state = _state()
        grp = GroupConstraint(name="test", refs=["U1", "C1", "C2"], zone="center",
                              stack="vertical", spacing=4)
        fp_sizes = {"U1": (9, 7), "C1": (2, 1), "C2": (2, 1)}
        result = place_group(grp, state, fp_sizes, Constraints(), _cfg())
        assert len(result) == 3
        refs = [r[0] for r in result]
        assert set(refs) == {"U1", "C1", "C2"}

    def test_vertical_order_top_to_bottom(self):
        state = _state()
        grp = GroupConstraint(name="test", refs=["A", "B", "C"], zone="center",
                              stack="vertical", spacing=2)
        fp_sizes = {"A": (4, 4), "B": (4, 4), "C": (4, 4)}
        result = place_group(grp, state, fp_sizes, Constraints(), _cfg())
        ys = {r[0]: r[2] for r in result}
        assert ys["A"] < ys["B"] < ys["C"]

    def test_horizontal_order_left_to_right(self):
        state = _state()
        grp = GroupConstraint(name="test", refs=["R1", "R2", "R3"], zone="center",
                              stack="horizontal", spacing=3)
        fp_sizes = {"R1": (2, 1), "R2": (2, 1), "R3": (2, 1)}
        result = place_group(grp, state, fp_sizes, Constraints(), _cfg())
        xs = {r[0]: r[1] for r in result}
        assert xs["R1"] < xs["R2"] < xs["R3"]

    def test_components_registered_in_state(self):
        state = _state()
        grp = GroupConstraint(name="test", refs=["U1"], zone="center",
                              stack="vertical", spacing=0)
        fp_sizes = {"U1": (5, 5)}
        place_group(grp, state, fp_sizes, Constraints(), _cfg())
        assert state.get("U1") is not None

    def test_avoids_existing_occupied(self):
        state = _state()
        state.place("blocker", 40, 30, 20, 20)
        grp = GroupConstraint(name="test", refs=["U1"], zone="center",
                              stack="vertical", spacing=0)
        fp_sizes = {"U1": (5, 5)}
        result = place_group(grp, state, fp_sizes, Constraints(), _cfg())
        # U1 should not overlap blocker
        ref, x, y, rot = result[0]
        u1_rect = state.get("U1")
        assert u1_rect is not None
        # No AABB overlap with blocker
        assert (u1_rect.x >= 60 or u1_rect.x + u1_rect.w <= 40 or
                u1_rect.y >= 50 or u1_rect.y + u1_rect.h <= 30)


class TestPlaceGroupFailure:
    def test_raises_placement_error_when_no_space(self):
        state = _state(w=10, h=10)
        state.place("full", 0, 0, 10, 10)
        grp = GroupConstraint(name="big", refs=["U1"], zone="center",
                              stack="vertical", spacing=0)
        fp_sizes = {"U1": (5, 5)}
        with pytest.raises(PlacementError, match="big"):
            place_group(grp, state, fp_sizes, Constraints(), _cfg(10, 10))


class TestPlaceGroupRotation:
    def test_unconstrained_picks_best_fit(self):
        # Narrow vertical slot: 8mm wide, 60mm tall
        state = _state()
        state.place("left", 0, 0, 46, 80)
        state.place("right", 54, 0, 46, 80)
        # Group of wide components: 10x3 each — won't fit at 0 rotation
        # but at 90 rotation they become 3x10 which fits in 8mm width
        grp = GroupConstraint(name="test", refs=["R1", "R2"], zone="center",
                              stack="vertical", spacing=2, orientation=None)
        fp_sizes = {"R1": (10, 3), "R2": (10, 3)}
        result = place_group(grp, state, fp_sizes, Constraints(), _cfg())
        # Should succeed (with rotation)
        assert len(result) == 2

    def test_fixed_orientation_no_rotation(self):
        state = _state()
        grp = GroupConstraint(name="test", refs=["R1"], zone="center",
                              stack="vertical", spacing=0, orientation="fixed")
        fp_sizes = {"R1": (5, 3)}
        result = place_group(grp, state, fp_sizes, Constraints(), _cfg())
        ref, x, y, rot = result[0]
        assert rot == 0


class TestPlaceGroupPreferredRegion:
    def test_prefers_specified_zone(self):
        state = _state()
        c = Constraints().module("ESP32", headers=["J10", "J11"], spacing=25, edge="left")
        state.place("J10", 0, 0, 2, 50)
        state.place("J11", 25, 0, 2, 50)
        grp = GroupConstraint(name="caps", refs=["C1"], zone="under_module:ESP32",
                              stack="vertical", spacing=0)
        fp_sizes = {"C1": (2, 1)}
        result = place_group(grp, state, fp_sizes, c, _cfg())
        ref, x, y, rot = result[0]
        # Should be between the headers (x: 2 to 25)
        assert 2 <= x <= 25
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `cd scripts/kicad && uv run pytest tests/test_group_placer.py -v`

- [ ] **Step 3: Rewrite placer/groups.py**

```python
"""Group placer V2 — uses PlacementState for occupied-rectangle bin packing.

Finds free space dynamically, supports component rotation, and resolves
zone names to preferred regions.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

from placer.occupied import PlacementState, PlacementError
from placer.regions import resolve_region

if TYPE_CHECKING:
    from board_config import BoardConfig
    from constraints import Constraints, GroupConstraint


def place_group(
    group: "GroupConstraint",
    state: PlacementState,
    fp_sizes: dict[str, tuple[float, float]],
    constraints: "Constraints",
    board: "BoardConfig",
    component_heights: dict[str, float] | None = None,
) -> list[tuple[str, float, float, float]]:
    """Place a group of components using PlacementState free-space search.

    Returns list of (ref, x, y, rotation) tuples where (x, y) is center position.
    Registers each component in state.
    """
    if not group.refs:
        return []

    preferred = resolve_region(group.zone, state, constraints, board)

    # Determine candidate rotations
    rotations = _candidate_rotations(group.orientation)

    max_h = None
    if component_heights:
        max_h = max((component_heights.get(r, 5.0) for r in group.refs), default=None)

    best_result = None

    # Try preferred region first, then full board. Deduplicate if preferred is None.
    search_regions = [preferred, None] if preferred is not None else [None]
    for search_region in search_regions:
        for rot in rotations:
            sizes = _rotated_sizes(group.refs, fp_sizes, rot)
            bbox_w, bbox_h = _group_bbox(group.refs, sizes, group.stack, group.spacing)

            rect = state.find_free_rect(
                bbox_w, bbox_h,
                component_height=max_h,
                preferred_region=search_region,
            )
            if rect is not None:
                best_result = (rect, rot, sizes)
                break
        if best_result is not None:
            break

    if best_result is None:
        # Compute diagnostic info
        sizes_0 = _rotated_sizes(group.refs, fp_sizes, 0)
        bbox_w, bbox_h = _group_bbox(group.refs, sizes_0, group.stack, group.spacing)
        raise PlacementError(
            group.name, bbox_w, bbox_h,
            state.free_rects(component_height=max_h),
        )

    rect, rot, sizes = best_result
    rx, ry, rw, rh = rect

    positions = _stack_in_rect(group.refs, sizes, group.stack, group.spacing, rx, ry, rw, rh)

    result = []
    for ref, (cx, cy) in positions.items():
        w, h = sizes[ref]
        # Register as top-left in state
        state.place(ref, cx - w / 2, cy - h / 2, w, h)
        result.append((ref, cx, cy, rot))

    return result


def _candidate_rotations(orientation: str | None) -> list[int]:
    """Return list of rotations to try, in priority order."""
    if orientation == "fixed":
        return [0]
    if orientation is not None and orientation.startswith("prefer_"):
        preferred = int(orientation.split("_")[1])
        others = [r for r in [0, 90, 180, 270] if r != preferred]
        return [preferred] + others
    return [0, 90, 180, 270]


def _rotated_sizes(
    refs: list[str],
    fp_sizes: dict[str, tuple[float, float]],
    rotation: int,
) -> dict[str, tuple[float, float]]:
    """Return fp_sizes with dimensions swapped for 90/270 rotation."""
    result = {}
    for ref in refs:
        w, h = fp_sizes[ref]
        if rotation in (90, 270):
            result[ref] = (h, w)
        else:
            result[ref] = (w, h)
    return result


def _group_bbox(
    refs: list[str],
    sizes: dict[str, tuple[float, float]],
    stack: str,
    spacing: float,
) -> tuple[float, float]:
    """Compute bounding box of a group when stacked."""
    n = len(refs)
    if stack == "vertical":
        total_h = sum(sizes[r][1] for r in refs) + spacing * max(0, n - 1)
        max_w = max(sizes[r][0] for r in refs)
        return (max_w, total_h)
    else:
        total_w = sum(sizes[r][0] for r in refs) + spacing * max(0, n - 1)
        max_h = max(sizes[r][1] for r in refs)
        return (total_w, max_h)


def _stack_in_rect(
    refs: list[str],
    sizes: dict[str, tuple[float, float]],
    stack: str,
    spacing: float,
    rx: float, ry: float, rw: float, rh: float,
) -> dict[str, tuple[float, float]]:
    """Stack components within a rectangle. Returns {ref: (center_x, center_y)}."""
    n = len(refs)
    positions = {}

    if stack == "vertical":
        total_h = sum(sizes[r][1] for r in refs) + spacing * max(0, n - 1)
        start_y = ry + (rh - total_h) / 2
        cx = rx + rw / 2
        current_y = start_y

        for i, ref in enumerate(refs):
            w, h = sizes[ref]
            positions[ref] = (cx, current_y + h / 2)
            if i < n - 1:
                current_y += h + spacing
    else:
        total_w = sum(sizes[r][0] for r in refs) + spacing * max(0, n - 1)
        start_x = rx + (rw - total_w) / 2
        cy = ry + rh / 2
        current_x = start_x

        for i, ref in enumerate(refs):
            w, h = sizes[ref]
            positions[ref] = (current_x + w / 2, cy)
            if i < n - 1:
                current_x += w + spacing

    return positions
```

- [ ] **Step 4: Run tests to verify pass**

Run: `cd scripts/kicad && uv run pytest tests/test_group_placer.py -v`
Expected: ALL PASS

- [ ] **Step 5: Commit**

```bash
git add scripts/kicad/placer/groups.py scripts/kicad/tests/test_group_placer.py
git commit -m "feat(placer): rewrite groups.py for PlacementState + rotation"
```

---

### Task 5: Update placer/near.py — use PlacementState

**Files:**
- Modify: `scripts/kicad/placer/near.py`
- Modify: `scripts/kicad/tests/test_group_placer.py` (near tests live here in V1)

- [ ] **Step 1: Write new failing near tests using PlacementState**

Add to `scripts/kicad/tests/test_group_placer.py`:

```python
from placer.near import place_near


class TestNearPlacerV2:
    def test_near_finds_position(self):
        state = _state()
        pos = place_near((50, 35), (2, 1), 3.0, state)
        assert pos is not None

    def test_near_target_exact_when_free(self):
        state = _state()
        pos = place_near((20, 20), (2, 2), 5.0, state)
        assert pos is not None
        dist = ((pos[0] - 20) ** 2 + (pos[1] - 20) ** 2) ** 0.5
        assert dist <= 5.0

    def test_near_avoids_occupied(self):
        state = _state()
        state.place("blocker", 49, 34, 4, 4)
        pos = place_near((50, 35), (2, 1), 5.0, state)
        assert pos is not None
        # Verify no overlap with blocker
        px, py = pos[0] - 1, pos[1] - 0.5
        assert px + 2 <= 49 or px >= 53 or py + 1 <= 34 or py >= 38

    def test_near_returns_none_when_impossible(self):
        state = _state(w=20, h=20)
        state.place("full", 0, 0, 20, 20)
        pos = place_near((10, 10), (2, 2), 0.5, state)
        assert pos is None

    def test_near_height_clearance(self):
        state = _state()
        state.place("roof", 45, 30, 10, 10, max_height=3.0)
        # Short component should find position under roof
        pos = place_near((50, 35), (2, 1), 3.0, state, component_height=1.0)
        assert pos is not None
```

- [ ] **Step 2: Run tests, verify they fail**

Run: `cd scripts/kicad && uv run pytest tests/test_group_placer.py::TestNearPlacerV2 -v`

- [ ] **Step 3: Update near.py**

Rewrite `scripts/kicad/placer/near.py`:

```python
"""Near-constraint solver — place a component close to a target position.

Searches in expanding rings around the target, returning the first position
that doesn't overlap any occupied space in PlacementState.
"""

from __future__ import annotations

import math

from placer.occupied import PlacementState


def place_near(
    target_pos: tuple[float, float],
    fp_size: tuple[float, float],
    max_distance: float,
    state: PlacementState,
    component_height: float = 2.0,
) -> tuple[float, float] | None:
    """Find a position near target that doesn't overlap occupied rectangles.

    Args:
        target_pos: (x, y) of target component center.
        fp_size: (width, height) of component to place.
        max_distance: maximum mm from target center.
        state: PlacementState tracking all occupied space.
        component_height: height of component for roof clearance checks.

    Returns:
        (x, y) center position, or None if no valid position found.
    """
    tx, ty = target_pos
    fw, fh = fp_size

    step = 1.0
    angle_step = math.radians(15)

    # Check target position itself first
    if _check_free(tx, ty, fw, fh, state, component_height):
        return (tx, ty)

    radius = step
    while radius <= max_distance + 1e-9:
        num_angles = max(8, int(2 * math.pi * radius / step))
        for i in range(num_angles):
            angle = 2 * math.pi * i / num_angles
            cx = tx + radius * math.cos(angle)
            cy = ty + radius * math.sin(angle)
            if _check_free(cx, cy, fw, fh, state, component_height):
                dist = math.hypot(cx - tx, cy - ty)
                if dist <= max_distance + 1e-9:
                    return (cx, cy)
        radius += step

    return None


def _check_free(
    cx: float, cy: float, fw: float, fh: float,
    state: PlacementState, component_height: float,
) -> bool:
    """Check if placing a component centered at (cx, cy) is free."""
    return state.is_free(cx - fw / 2, cy - fh / 2, fw, fh,
                         component_height=component_height)
```

- [ ] **Step 4: Run all tests**

Run: `cd scripts/kicad && uv run pytest tests/test_group_placer.py -v`
Expected: ALL PASS (old near tests removed, new V2 tests pass)

- [ ] **Step 5: Commit**

```bash
git add scripts/kicad/placer/near.py scripts/kicad/tests/test_group_placer.py
git commit -m "feat(placer): update near.py to use PlacementState"
```

---

### Task 6: Update silkscreen.py and verify.py (minor)

**Files:**
- Modify: `scripts/kicad/placer/silkscreen.py`
- Modify: `scripts/kicad/placer/verify.py`
- Modify: `scripts/kicad/tests/test_silkscreen.py`
- Modify: `scripts/kicad/tests/test_verify.py`

- [ ] **Step 1: Read current silkscreen.py to understand cartouche bounds interface**

Read `scripts/kicad/placer/silkscreen.py` — identify where `clear_zone` is used for cartouche and what shape it expects. The V2 change: accept either a `PlacementZone`-like object or a simple dict/tuple for the clear zone.

- [ ] **Step 2: Update silkscreen.py compute_cartouche to accept tuple bounds**

The `compute_cartouche(theme, clear_zone)` function currently expects `clear_zone` to be a `PlacementZone`. Update it to also accept a dict `{"x1": float, "y1": float, "x2": float, "y2": float}` or keep it as-is if the orchestrator can construct a compatible object.

Most likely approach: have `layout_board.py` look up `state.get("cartouche")` and convert to the existing `clear_zone` format. This means silkscreen.py itself may not need changes — the orchestrator adapts.

- [ ] **Step 3: Run existing silkscreen tests to verify no breakage**

Run: `cd scripts/kicad && uv run pytest tests/test_silkscreen.py -v`

- [ ] **Step 4: Run existing verify tests**

Run: `cd scripts/kicad && uv run pytest tests/test_verify.py -v`

- [ ] **Step 5: Commit if any changes needed**

```bash
git add scripts/kicad/placer/silkscreen.py scripts/kicad/placer/verify.py
git commit -m "refactor(placer): adapt silkscreen/verify for PlacementState"
```

---

### Task 7: Simplify layout_board.py — thread PlacementState

**Files:**
- Modify: `scripts/kicad/layout_board.py`

This is the integration task. `layout_board.py` is 903 lines and requires a running KiCad instance for full testing. The changes are:

- [ ] **Step 1: Read layout_board.py phases 3-7 in full**

Understand the current kipy calls, how footprint data is collected, and where zone subdivision happens.

- [ ] **Step 2: Add PlacementState construction after phase 1**

After board outline is created, construct:
```python
from placer.occupied import PlacementState, get_component_height
from placer.regions import resolve_region, resolve_exclusions

state = PlacementState(cfg.width, cfg.height, constraints.mfg())
```

- [ ] **Step 3: Update phase 2 — build component_heights dict**

After reading geometry, add:
```python
component_heights = {}
for ref, fp in fp_lookup.items():
    fp_name = str(fp)  # or however footprint name is accessed
    component_heights[ref] = get_component_height(ref, fp_name)
```

- [ ] **Step 4: Update phase 3 — register module headers and bodies in state**

After placing each module header:
```python
w, h = get_fp_size_mm(board, fp)
state.place(ref, x - w/2, y - h/2, w, h)
```

After both headers of a module are placed, register the body:
```python
mod = constraints.get_module(mod_name)
# Compute body rect between headers
# ... (use header positions from state)
state.place(f"{mod_name}_body", body_x, body_y, body_w, body_h,
            max_height=mod.body_clearance)
```

- [ ] **Step 5: Update phase 3b — resolve anchored exclusions, register in state**

```python
placed_positions = {ref: (x, y) for ref, (x, y) in ...}
resolved = resolve_exclusions(list(constraints.anchored_exclusions()), cfg, placed_positions)
for ez in list(constraints.exclusions()) + resolved:
    state.place(ez.name, ez.x1, ez.y1, ez.x2 - ez.x1, ez.y2 - ez.y1)
```

- [ ] **Step 6: Delete phase 4 (compute_zones) and phase 5b (zone shrinking)**

Remove calls to `compute_zones()` and the zone-shrinking logic. Remove the import of `compute_zones` from `placer.zones`.

- [ ] **Step 7: Update phase 5 — register edge connectors in state**

After placing each edge connector:
```python
w, h = get_fp_size_mm(board, fp)
state.place(ref, x - w/2, y - h/2, w, h)
```

- [ ] **Step 8: Update phase 6 — use new place_group API**

Replace the zone-subdivision loop with:
```python
from placer.groups import place_group

for grp in constraints.groups():
    result = place_group(grp, state, fp_sizes, constraints, cfg, component_heights)
    for ref, cx, cy, rotation in result:
        fp = fp_lookup[ref]
        place_footprint(board, fp, cx, cy, rotation, cfg)
```

- [ ] **Step 9: Update phase 7 — use new place_near API**

```python
from placer.near import place_near

for nc in constraints.near_constraints():
    target_pos = placed_positions[nc.target]
    fp = fp_lookup[nc.ref]
    fp_size = get_fp_size_mm(board, fp)
    ch = component_heights.get(nc.ref, 2.0)
    pos = place_near(target_pos, fp_size, nc.max_distance, state, component_height=ch)
    if pos:
        place_footprint(board, fp, pos[0], pos[1], 0, cfg)
        w, h = fp_size
        state.place(nc.ref, pos[0] - w/2, pos[1] - h/2, w, h)
```

- [ ] **Step 10: Update phase 9 — get cartouche bounds from state**

```python
cart_rect = state.get("cartouche")
if cart_rect:
    clear_zone = {
        "x1": cart_rect.x, "y1": cart_rect.y,
        "x2": cart_rect.x + cart_rect.w, "y2": cart_rect.y + cart_rect.h,
    }
    # compute_cartouche already accepts a dict with x1/y1/x2/y2 keys
```

No `PlacementZone` import needed — `compute_cartouche` already takes a plain dict.

- [ ] **Step 11: Run full test suite**

Run: `cd scripts/kicad && uv run pytest tests/ -v`
Expected: ALL PASS

- [ ] **Step 12: Commit**

```bash
git add scripts/kicad/layout_board.py
git commit -m "feat(layout): thread PlacementState through all phases, remove zone subdivision"
```

---

### Task 8: Delete zones.py and test_zones.py

**Files:**
- Delete: `scripts/kicad/placer/zones.py`
- Delete: `scripts/kicad/tests/test_zones.py`

- [ ] **Step 1: Verify no remaining imports of zones.py**

Run: `cd scripts/kicad && grep -r "from placer.zones\|import zones" --include="*.py" | grep -v __pycache__`
Expected: No results — `groups.py` was rewritten (Task 4), `layout_board.py` was updated (Task 7).

- [ ] **Step 2: Delete the files**

```bash
git rm scripts/kicad/placer/zones.py scripts/kicad/tests/test_zones.py
```

- [ ] **Step 3: Run full test suite to verify nothing breaks**

Run: `cd scripts/kicad && uv run pytest tests/ -v`
Expected: ALL PASS

- [ ] **Step 4: Commit**

```bash
git commit -m "refactor(placer): delete zones.py, replaced by regions.py"
```

---

### Task 9: Final cleanup and integration verification

- [ ] **Step 1: Run full test suite**

```bash
cd scripts/kicad && uv run pytest tests/ -v --tb=short
```

- [ ] **Step 2: Verify no stale imports**

```bash
cd scripts/kicad && grep -r "from placer.zones" --include="*.py" | grep -v __pycache__
```
Expected: No results (zones.py deleted, all imports updated)

```bash
cd scripts/kicad && grep -r "compute_zones" --include="*.py" | grep -v __pycache__
```
Expected: No results

- [ ] **Step 3: Verify PlacementZone is no longer referenced**

```bash
cd scripts/kicad && grep -r "PlacementZone" --include="*.py" | grep -v __pycache__
```
Expected: No results — `zones.py` deleted, silkscreen uses plain dicts.

- [ ] **Step 4: Commit any cleanup**

```bash
git add -A && git commit -m "chore: final cleanup — remove stale zone references"
```

- [ ] **Step 5: Run test count comparison**

```bash
cd scripts/kicad && uv run pytest tests/ -v --co -q | tail -1
```
Expected: Test count should be similar to or greater than the V1 count of 262.
