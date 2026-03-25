# Placer V3: Constraint-Solving Placement Algorithm — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the greedy bin-packing placer with a three-phase constraint solver that guarantees zero overlaps and spreads components across the board.

**Architecture:** Phase 1 places anchored components (modules, edges, near-constraints). Phase 2 places remaining components using density-weighted feasible-region centroids. Phase 3 iteratively resolves all overlaps via minimum-displacement push-apart. Labels are first-class collision objects throughout.

**Tech Stack:** Python 3.12+, uv, pytest, kipy (KiCad IPC API)

**Spec:** `docs/superpowers/specs/2026-03-25-placer-v3-constraint-solver-design.md`

**Working directory:** `.worktrees/declarative-pcb-pipeline/scripts/kicad/`

**Test runner:** `cd .worktrees/declarative-pcb-pipeline/scripts/kicad && uv run pytest tests/ -v`

---

## File Structure

```
scripts/kicad/
├── placer/
│   ├── occupied.py       # MODIFY — add label rects, remove find_free_rect + _maximal_free_rects
│   ├── density.py        # CREATE — density grid for phase 2
│   ├── feasible.py       # CREATE — feasible region computation for phase 2
│   ├── legalize.py       # CREATE — phase 3 overlap resolver
│   ├── groups.py         # MODIFY — use feasible-region centroid instead of find_free_rect
│   ├── edge.py           # MODIFY — derive constants from ManufacturingConstraint
│   ├── near.py           # KEEP — no changes (topo sort lives in layout_board.py)
│   ├── regions.py        # MODIFY — remove hardcoded strip heights
│   ├── silkscreen.py     # KEEP — no changes
│   └── verify.py         # KEEP — no changes (legalize.py handles enforcement)
├── board_config.py       # MODIFY — add density_grid_cell_size, max_legalization_iterations
├── constraints.py        # KEEP — no changes
├── layout_board.py       # MODIFY — restructure into 3 phases, remove hardcoded hacks
└── tests/
    ├── test_occupied.py  # MODIFY — update for label rects, remove find_free_rect tests
    ├── test_density.py   # CREATE
    ├── test_feasible.py  # CREATE
    ├── test_legalize.py  # CREATE
    └── (existing tests unchanged)
```

---

### Task 1: Add Label Rects to PlacementState

**Files:**
- Modify: `.worktrees/declarative-pcb-pipeline/scripts/kicad/placer/occupied.py`
- Modify: `.worktrees/declarative-pcb-pipeline/scripts/kicad/tests/test_occupied.py`

Labels must be first-class collision objects. Add a `label_rects` list and a `place_label()` method to `PlacementState`. Labels are stored as `OccupiedRect` with an additional `parent_ref` field so they move with their parent component during legalization.

- [ ] **Step 1: Write failing tests for label rect tracking**

Add to `tests/test_occupied.py`:

```python
class TestLabelRects:
    def test_place_label(self):
        s = PlacementState(100, 80, ManufacturingConstraint())
        s.place("U1", 10, 10, 5, 3)
        s.place_label("U1", dx=0, dy=-3, w=4, h=1.5)
        assert len(s.label_rects) == 1
        lr = s.label_rects[0]
        assert lr.parent_ref == "U1"
        # Label should be at component center + offset
        # U1 center is (12.5, 11.5), label center at (12.5, 8.5)
        # label top-left: (12.5 - 2, 8.5 - 0.75) = (10.5, 7.75)
        assert abs(lr.x - 10.5) < 0.01
        assert abs(lr.y - 7.75) < 0.01

    def test_is_free_checks_labels(self):
        s = PlacementState(100, 80, ManufacturingConstraint())
        s.place("U1", 10, 10, 5, 3)
        s.place_label("U1", dx=0, dy=-3, w=4, h=1.5)
        # Something overlapping the label should not be free
        assert s.is_free(10, 7, 4, 2) is False

    def test_move_component_moves_label(self):
        s = PlacementState(100, 80, ManufacturingConstraint())
        s.place("U1", 10, 10, 5, 3)
        s.place_label("U1", dx=0, dy=-3, w=4, h=1.5)
        s.move("U1", 20, 10)  # shift right by 10mm
        lr = s.label_rects[0]
        assert abs(lr.x - 20.5) < 0.01  # label moved too

    def test_all_rects_includes_labels(self):
        s = PlacementState(100, 80, ManufacturingConstraint())
        s.place("U1", 10, 10, 5, 3)
        s.place_label("U1", dx=0, dy=-3, w=4, h=1.5)
        all_r = s.all_rects()
        assert len(all_r) == 2  # body + label
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `cd .worktrees/declarative-pcb-pipeline/scripts/kicad && uv run pytest tests/test_occupied.py::TestLabelRects -v`
Expected: FAIL — `place_label` not defined

- [ ] **Step 3: Implement label rect support in occupied.py**

Add a `LabelRect` dataclass:

```python
@dataclass
class LabelRect:
    parent_ref: str
    dx: float  # offset from parent center x
    dy: float  # offset from parent center y
    w: float
    h: float
    # Computed absolute position (updated by place_label and move)
    x: float = 0.0
    y: float = 0.0
```

Add to `PlacementState.__init__`:
```python
self.label_rects: list[LabelRect] = []
```

Add method `place_label(self, parent_ref, dx, dy, w, h)`:
- Look up parent rect, compute label (x, y) from parent center + offset, store `LabelRect`.

Add method `move(self, name, new_x, new_y)`:
- Update the named `OccupiedRect`'s position. Update all `LabelRect` entries whose `parent_ref == name`.

Add method `all_rects(self)`:
- Return `self.occupied + [OccupiedRect(x=lr.x, y=lr.y, w=lr.w, h=lr.h, name=f"{lr.parent_ref}_label") for lr in self.label_rects]`

Modify `is_free()` to also check against `self.label_rects` (same AABB overlap check, no height clearance for labels).

- [ ] **Step 4: Run tests to verify they pass**

Run: `cd .worktrees/declarative-pcb-pipeline/scripts/kicad && uv run pytest tests/test_occupied.py -v`
Expected: ALL PASS (new + existing)

- [ ] **Step 5: Commit**

```bash
cd .worktrees/declarative-pcb-pipeline
git add scripts/kicad/placer/occupied.py scripts/kicad/tests/test_occupied.py
git commit -m "feat(placer): add label rects to PlacementState — labels as first-class collision objects"
```

---

### Task 2: Density Grid

**Files:**
- Create: `.worktrees/declarative-pcb-pipeline/scripts/kicad/placer/density.py`
- Create: `.worktrees/declarative-pcb-pipeline/scripts/kicad/tests/test_density.py`

A coarse grid over the board where each cell tracks how much area is occupied. Used by Phase 2 to weight centroids toward empty regions.

- [ ] **Step 1: Write failing tests**

```python
# tests/test_density.py
import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from constraints import ManufacturingConstraint
from placer.occupied import PlacementState
from placer.density import DensityGrid


class TestDensityGrid:
    def test_empty_board_all_zero(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        grid = DensityGrid(state, cell_size=10.0)
        assert grid.density_at(50, 40) == 0.0

    def test_occupied_cell_has_density(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        state.place("U1", 0, 0, 10, 10)  # fills exactly one 10x10 cell
        grid = DensityGrid(state, cell_size=10.0)
        assert grid.density_at(5, 5) > 0.5  # mostly filled
        assert grid.density_at(50, 40) == 0.0  # empty cell

    def test_partial_overlap(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        state.place("U1", 5, 5, 10, 10)  # overlaps 4 cells
        grid = DensityGrid(state, cell_size=10.0)
        d = grid.density_at(5, 5)
        assert 0.0 < d < 1.0  # partially filled

    def test_weight_at_inverse_density(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        state.place("U1", 0, 0, 10, 10)
        grid = DensityGrid(state, cell_size=10.0)
        w_empty = grid.weight_at(50, 40)
        w_full = grid.weight_at(5, 5)
        assert w_empty > w_full  # empty areas get higher weight

    def test_custom_cell_size(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        grid = DensityGrid(state, cell_size=5.0)
        assert grid.cols == 20 and grid.rows == 16
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `cd .worktrees/declarative-pcb-pipeline/scripts/kicad && uv run pytest tests/test_density.py -v`
Expected: FAIL — module not found

- [ ] **Step 3: Implement density.py**

```python
# placer/density.py
"""Density grid — tracks occupied area per cell for space-filling placement."""
from __future__ import annotations
import math
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from placer.occupied import PlacementState


class DensityGrid:
    """Coarse grid over the board. Each cell tracks ratio of occupied area.

    Parameters
    ----------
    state: PlacementState — source of occupied rects.
    cell_size: Grid cell edge length in mm.
    """

    def __init__(self, state: "PlacementState", cell_size: float = 5.0):
        self.cell_size = cell_size
        self.board_w = state.board_w
        self.board_h = state.board_h
        self.cols = math.ceil(state.board_w / cell_size)
        self.rows = math.ceil(state.board_h / cell_size)
        self._grid = [[0.0] * self.cols for _ in range(self.rows)]
        self._compute(state)

    def _compute(self, state: "PlacementState"):
        """Fill grid cells with occupied area ratios."""
        all_rects = state.all_rects()
        cs = self.cell_size
        for r in all_rects:
            # Find cells that this rect overlaps
            col_start = max(0, int(r.x / cs))
            col_end = min(self.cols, math.ceil((r.x + r.w) / cs))
            row_start = max(0, int(r.y / cs))
            row_end = min(self.rows, math.ceil((r.y + r.h) / cs))
            for row in range(row_start, row_end):
                for col in range(col_start, col_end):
                    # Compute intersection area
                    cx1 = max(r.x, col * cs)
                    cy1 = max(r.y, row * cs)
                    cx2 = min(r.x + r.w, (col + 1) * cs)
                    cy2 = min(r.y + r.h, (row + 1) * cs)
                    area = max(0, cx2 - cx1) * max(0, cy2 - cy1)
                    cell_area = cs * cs
                    self._grid[row][col] += area / cell_area

    def density_at(self, x: float, y: float) -> float:
        """Return density (0.0–1.0+) at board position (x, y)."""
        col = min(self.cols - 1, max(0, int(x / self.cell_size)))
        row = min(self.rows - 1, max(0, int(y / self.cell_size)))
        return self._grid[row][col]

    def weight_at(self, x: float, y: float) -> float:
        """Return placement weight at (x, y). Higher = more desirable."""
        return 1.0 / (1.0 + self.density_at(x, y))
```

- [ ] **Step 4: Run tests to verify they pass**

Run: `cd .worktrees/declarative-pcb-pipeline/scripts/kicad && uv run pytest tests/test_density.py -v`
Expected: ALL PASS

- [ ] **Step 5: Commit**

```bash
cd .worktrees/declarative-pcb-pipeline
git add scripts/kicad/placer/density.py scripts/kicad/tests/test_density.py
git commit -m "feat(placer): density grid — tracks occupied area per cell for space-filling placement"
```

---

### Task 3: Feasible Region Computation

**Files:**
- Create: `.worktrees/declarative-pcb-pipeline/scripts/kicad/placer/feasible.py`
- Create: `.worktrees/declarative-pcb-pipeline/scripts/kicad/tests/test_feasible.py`

Given a required (w, h), compute where on the board a component can legally go — subtracting occupied rects (inflated by clearance), exclusion zones, and board edge margin. Then pick the density-weighted centroid of the feasible region.

- [ ] **Step 1: Write failing tests**

```python
# tests/test_feasible.py
import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from constraints import ManufacturingConstraint
from placer.occupied import PlacementState
from placer.feasible import find_placement_position


class TestFindPlacementPosition:
    def test_empty_board_returns_center(self):
        state = PlacementState(100, 80, ManufacturingConstraint(min_component_clearance=0, min_edge_clearance=0))
        pos = find_placement_position(state, w=10, h=10, cell_size=5.0)
        assert pos is not None
        x, y = pos
        # Should be near board center on an empty board
        assert 30 < x < 70
        assert 20 < y < 60

    def test_avoids_occupied(self):
        state = PlacementState(100, 80, ManufacturingConstraint(min_component_clearance=2.0, min_edge_clearance=0))
        state.place("blocker", 40, 30, 20, 20)  # center of board blocked
        pos = find_placement_position(state, w=10, h=10, cell_size=5.0)
        assert pos is not None
        x, y = pos
        # Should not overlap blocker + 2mm clearance
        bx, by, bw, bh = 38, 28, 24, 24  # blocker inflated by clearance
        assert x + 5 <= bx or x - 5 >= bx + bw or y + 5 <= by or y - 5 >= by + bh

    def test_respects_exclusion_zones(self):
        state = PlacementState(100, 80, ManufacturingConstraint(min_component_clearance=0, min_edge_clearance=0))
        exclusions = [{"x1": 60, "y1": 60, "x2": 100, "y2": 80}]
        pos = find_placement_position(state, w=10, h=10, cell_size=5.0, exclusions=exclusions)
        assert pos is not None
        x, y = pos
        # Center should not be in exclusion zone
        assert not (x - 5 >= 60 and y - 5 >= 60)

    def test_prefers_zone_hint(self):
        state = PlacementState(100, 80, ManufacturingConstraint(min_component_clearance=0, min_edge_clearance=0))
        # Hint: prefer left half of board
        pos = find_placement_position(state, w=10, h=10, cell_size=5.0,
                                       zone_hint=(0, 0, 50, 80))
        assert pos is not None
        x, y = pos
        assert x < 50

    def test_falls_back_when_zone_hint_full(self):
        state = PlacementState(100, 80, ManufacturingConstraint(min_component_clearance=0, min_edge_clearance=0))
        state.place("blocker", 0, 0, 50, 80)  # entire left half blocked
        pos = find_placement_position(state, w=10, h=10, cell_size=5.0,
                                       zone_hint=(0, 0, 50, 80))
        assert pos is not None
        x, y = pos
        assert x >= 50  # fell back to right half

    def test_returns_none_when_no_space(self):
        state = PlacementState(20, 20, ManufacturingConstraint(min_component_clearance=0, min_edge_clearance=0))
        state.place("full", 0, 0, 20, 20)
        pos = find_placement_position(state, w=10, h=10, cell_size=5.0)
        assert pos is None

    def test_spreads_across_board(self):
        """Two sequential placements should not land in the same spot."""
        state = PlacementState(100, 80, ManufacturingConstraint(min_component_clearance=1.0, min_edge_clearance=0))
        pos1 = find_placement_position(state, w=10, h=10, cell_size=5.0)
        assert pos1 is not None
        state.place("first", pos1[0] - 5, pos1[1] - 5, 10, 10)
        pos2 = find_placement_position(state, w=10, h=10, cell_size=5.0)
        assert pos2 is not None
        dist = ((pos1[0] - pos2[0])**2 + (pos1[1] - pos2[1])**2)**0.5
        assert dist > 5  # must be meaningfully apart
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `cd .worktrees/declarative-pcb-pipeline/scripts/kicad && uv run pytest tests/test_feasible.py -v`
Expected: FAIL — module not found

- [ ] **Step 3: Implement feasible.py**

The algorithm:
1. Sample candidate positions on a grid (step = cell_size) across the board.
2. For each candidate, check if placing a rect of (w, h) centered there would be free (no overlap with occupied rects inflated by clearance, no overlap with exclusion zones, within board bounds minus edge clearance).
3. Score each valid candidate by `density_grid.weight_at(x, y)`.
4. If a `zone_hint` is given, first try candidates within the hint. Fall back to full board if none are valid.
5. Return the highest-scoring candidate position, or None.

```python
# placer/feasible.py
"""Feasible region computation — finds valid placement positions using density weighting."""
from __future__ import annotations
from typing import Optional, TYPE_CHECKING

if TYPE_CHECKING:
    from placer.occupied import PlacementState

from placer.density import DensityGrid


def find_placement_position(
    state: "PlacementState",
    w: float,
    h: float,
    cell_size: float = 5.0,
    exclusions: Optional[list[dict]] = None,
    zone_hint: Optional[tuple[float, float, float, float]] = None,
    component_height: Optional[float] = None,
) -> Optional[tuple[float, float]]:
    """Find the best position to place a rect of (w, h) on the board.

    Returns (cx, cy) center position, or None if no valid position exists.
    """
    grid = DensityGrid(state, cell_size=cell_size)
    margin = state.mfg.min_edge_clearance
    excl = exclusions or []

    # Generate candidate positions on a grid
    step = cell_size
    half_w, half_h = w / 2, h / 2

    def _candidates_in_region(rx, ry, rw, rh):
        """Yield (cx, cy) candidate centers within a region."""
        x = rx + half_w
        while x + half_w <= rx + rw:
            y = ry + half_h
            while y + half_h <= ry + rh:
                yield (x, y)
                y += step
            x += step

    def _is_valid(cx, cy):
        """Check if placing (w, h) centered at (cx, cy) is valid."""
        x1, y1 = cx - half_w, cy - half_h
        # Board bounds with edge clearance
        if x1 < margin or y1 < margin:
            return False
        if x1 + w > state.board_w - margin or y1 + h > state.board_h - margin:
            return False
        # Occupied rects check (includes labels via is_free)
        if not state.is_free(x1, y1, w, h, component_height=component_height):
            return False
        # Exclusion zones
        for ez in excl:
            ex1, ey1, ex2, ey2 = ez["x1"], ez["y1"], ez["x2"], ez["y2"]
            if not (x1 >= ex2 or x1 + w <= ex1 or y1 >= ey2 or y1 + h <= ey1):
                return False
        return True

    def _best_in(candidates):
        """Return the highest-weighted valid candidate, or None."""
        best_pos = None
        best_weight = -1.0
        for cx, cy in candidates:
            if _is_valid(cx, cy):
                wt = grid.weight_at(cx, cy)
                if wt > best_weight:
                    best_weight = wt
                    best_pos = (cx, cy)
        return best_pos

    # Try zone hint first
    if zone_hint is not None:
        zx, zy, zw, zh = zone_hint
        result = _best_in(_candidates_in_region(zx, zy, zw, zh))
        if result is not None:
            return result

    # Full board search
    return _best_in(_candidates_in_region(0, 0, state.board_w, state.board_h))
```

- [ ] **Step 4: Run tests to verify they pass**

Run: `cd .worktrees/declarative-pcb-pipeline/scripts/kicad && uv run pytest tests/test_feasible.py -v`
Expected: ALL PASS

- [ ] **Step 5: Commit**

```bash
cd .worktrees/declarative-pcb-pipeline
git add scripts/kicad/placer/feasible.py scripts/kicad/tests/test_feasible.py
git commit -m "feat(placer): feasible region computation — density-weighted position finding"
```

---

### Task 4: Legalization — Iterative Overlap Resolver

**Files:**
- Create: `.worktrees/declarative-pcb-pipeline/scripts/kicad/placer/legalize.py`
- Create: `.worktrees/declarative-pcb-pipeline/scripts/kicad/tests/test_legalize.py`

Phase 3: detect all overlaps, push apart with minimum displacement, repeat until zero violations or stall.

- [ ] **Step 1: Write failing tests**

```python
# tests/test_legalize.py
import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import pytest
from constraints import ManufacturingConstraint
from placer.occupied import PlacementState
from placer.legalize import legalize, LegalizationError


class TestLegalize:
    def test_no_overlaps_noop(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        state.place("A", 10, 10, 5, 5)
        state.place("B", 30, 30, 5, 5)
        result = legalize(state)
        assert result.ok is True
        assert result.iterations == 0

    def test_resolves_simple_overlap(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        state.place("A", 10, 10, 10, 10)
        state.place("B", 15, 15, 10, 10)  # overlaps A
        result = legalize(state)
        assert result.ok is True
        # Verify no overlap remains
        a = state.get("A")
        b = state.get("B")
        no_overlap = (a.x + a.w <= b.x or b.x + b.w <= a.x or
                      a.y + a.h <= b.y or b.y + b.h <= a.y)
        assert no_overlap

    def test_resolves_triple_overlap(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        state.place("A", 10, 10, 10, 10)
        state.place("B", 15, 10, 10, 10)
        state.place("C", 12, 15, 10, 10)
        result = legalize(state)
        assert result.ok is True

    def test_components_stay_on_board(self):
        state = PlacementState(50, 50, ManufacturingConstraint())
        state.place("A", 0, 0, 10, 10)
        state.place("B", 5, 5, 10, 10)  # overlaps
        result = legalize(state)
        assert result.ok is True
        for r in state.occupied:
            assert r.x >= 0 and r.y >= 0
            assert r.x + r.w <= 50 and r.y + r.h <= 50

    def test_label_overlap_moves_parent(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        state.place("A", 10, 10, 10, 10)
        state.place("B", 10, 18, 10, 10)
        state.place_label("A", dx=0, dy=5, w=4, h=1.5)  # label hangs below A, overlaps B
        result = legalize(state)
        assert result.ok is True

    def test_impossible_layout_raises(self):
        state = PlacementState(10, 10, ManufacturingConstraint())
        state.place("A", 0, 0, 10, 10)
        state.place("B", 0, 0, 10, 10)  # identical position, board too small
        with pytest.raises(LegalizationError):
            legalize(state, max_iterations=50)

    def test_stall_detection(self):
        """If overlap area doesn't decrease for stall_window iterations, bail."""
        state = PlacementState(15, 15, ManufacturingConstraint())
        state.place("A", 0, 0, 10, 10)
        state.place("B", 3, 3, 10, 10)
        state.place("C", 6, 6, 10, 10)
        # On a 15x15 board this may or may not converge, but should not hang
        try:
            result = legalize(state, max_iterations=200, stall_window=20)
        except LegalizationError:
            pass  # expected if board too small
```

- [ ] **Step 2: Run tests to verify they fail**

Run: `cd .worktrees/declarative-pcb-pipeline/scripts/kicad && uv run pytest tests/test_legalize.py -v`
Expected: FAIL — module not found

- [ ] **Step 3: Implement legalize.py**

```python
# placer/legalize.py
"""Phase 3: Iterative overlap resolver — guarantees zero overlaps or fails with diagnostic."""
from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from placer.occupied import PlacementState, OccupiedRect


class LegalizationError(Exception):
    """Raised when legalization cannot resolve all overlaps."""
    def __init__(self, remaining_violations: list[tuple[str, str, float]], iterations: int):
        self.remaining_violations = remaining_violations
        self.iterations = iterations
        names = ", ".join(f"{a}+{b}" for a, b, _ in remaining_violations[:5])
        super().__init__(
            f"Legalization failed after {iterations} iterations. "
            f"{len(remaining_violations)} overlap(s) remain: {names}. "
            f"Board may be too small or constraints conflict."
        )


@dataclass
class LegalizationResult:
    ok: bool
    iterations: int
    total_displacement: float


def legalize(
    state: "PlacementState",
    max_iterations: int = 200,
    stall_window: int = 20,
) -> LegalizationResult:
    """Resolve all overlaps in state by minimum-displacement push-apart.

    Modifies state.occupied and state.label_rects in place.
    """
    total_displacement = 0.0
    overlap_history: list[float] = []

    for iteration in range(max_iterations):
        violations = _find_all_overlaps(state)
        if not violations:
            return LegalizationResult(ok=True, iterations=iteration, total_displacement=total_displacement)

        total_overlap = sum(area for _, _, area in violations)
        overlap_history.append(total_overlap)

        # Stall detection
        if len(overlap_history) > stall_window:
            recent = overlap_history[-stall_window:]
            if min(recent) >= overlap_history[-stall_window - 1] - 0.01:
                raise LegalizationError(
                    [(a.name, b.name, area) for a, b, area in violations],
                    iteration,
                )

        for rect_a, rect_b, _ in violations:
            disp = _push_apart(rect_a, rect_b, state)
            total_displacement += disp

        # Update label positions after all pushes
        _sync_labels(state)

    # max_iterations reached
    violations = _find_all_overlaps(state)
    if violations:
        raise LegalizationError(
            [(a.name, b.name, area) for a, b, area in violations],
            max_iterations,
        )
    return LegalizationResult(ok=True, iterations=max_iterations, total_displacement=total_displacement)


def _find_all_overlaps(state):
    """Return list of (rect_a, rect_b, overlap_area) for all overlapping pairs."""
    all_rects = state.all_rects()
    violations = []
    for i in range(len(all_rects)):
        for j in range(i + 1, len(all_rects)):
            a, b = all_rects[i], all_rects[j]
            ox = min(a.x + a.w, b.x + b.w) - max(a.x, b.x)
            oy = min(a.y + a.h, b.y + b.h) - max(a.y, b.y)
            if ox > 0 and oy > 0:
                violations.append((a, b, ox * oy))
    return violations


def _push_apart(a, b, state):
    """Push rects a and b apart along the minimum-displacement axis. Returns displacement."""
    ox = min(a.x + a.w, b.x + b.w) - max(a.x, b.x)
    oy = min(a.y + a.h, b.y + b.h) - max(a.y, b.y)
    if ox <= 0 or oy <= 0:
        return 0.0

    # Resolve the label → parent indirection
    a_target = _resolve_parent(a, state)
    b_target = _resolve_parent(b, state)

    if a_target is b_target:
        return 0.0  # same parent, skip

    if ox < oy:
        shift = ox / 2 + 0.1
        a_target.x = max(0, a_target.x - shift)
        b_target.x = min(state.board_w - b_target.w, b_target.x + shift)
        return shift * 2
    else:
        shift = oy / 2 + 0.1
        a_target.y = max(0, a_target.y - shift)
        b_target.y = min(state.board_h - b_target.h, b_target.y + shift)
        return shift * 2


def _resolve_parent(rect, state):
    """If rect is a label proxy, return its parent OccupiedRect. Otherwise return rect."""
    if rect.name.endswith("_label"):
        parent_ref = rect.name[:-6]  # strip "_label"
        parent = state.get(parent_ref)
        if parent is not None:
            return parent
    return rect


def _sync_labels(state):
    """Update label absolute positions from parent positions + offsets."""
    for lr in state.label_rects:
        parent = state.get(lr.parent_ref)
        if parent is None:
            continue
        pcx = parent.x + parent.w / 2
        pcy = parent.y + parent.h / 2
        lr.x = pcx + lr.dx - lr.w / 2
        lr.y = pcy + lr.dy - lr.h / 2
```

- [ ] **Step 4: Run tests to verify they pass**

Run: `cd .worktrees/declarative-pcb-pipeline/scripts/kicad && uv run pytest tests/test_legalize.py -v`
Expected: ALL PASS

- [ ] **Step 5: Commit**

```bash
cd .worktrees/declarative-pcb-pipeline
git add scripts/kicad/placer/legalize.py scripts/kicad/tests/test_legalize.py
git commit -m "feat(placer): legalize.py — iterative overlap resolver with stall detection"
```

---

### Task 5: Remove find_free_rect + Hardcoded Constants

**Files:**
- Modify: `.worktrees/declarative-pcb-pipeline/scripts/kicad/placer/occupied.py`
- Modify: `.worktrees/declarative-pcb-pipeline/scripts/kicad/placer/regions.py`
- Modify: `.worktrees/declarative-pcb-pipeline/scripts/kicad/board_config.py`
- Modify: `.worktrees/declarative-pcb-pipeline/scripts/kicad/tests/test_occupied.py`

- [ ] **Step 1: Add config fields to board_config.py**

Add to `BoardConfig` dataclass:

```python
density_grid_cell_size: float = 5.0  # mm
max_legalization_iterations: int = 200
legalization_stall_window: int = 20
```

- [ ] **Step 2: Run existing board_config tests**

Run: `cd .worktrees/declarative-pcb-pipeline/scripts/kicad && uv run pytest tests/test_board_config.py -v`
Expected: PASS (new fields have defaults, existing tests unaffected)

- [ ] **Step 3: Remove find_free_rect and _maximal_free_rects from occupied.py**

Delete `_maximal_free_rects()` function (lines 117-175), `find_free_rect()` method (lines 285-334), and `free_rects()` method (lines 275-283). Keep `_HEIGHT_DEFAULTS` and `get_component_height` for now (used by layout_board.py for height clearance — can be moved to config later).

- [ ] **Step 4: Remove find_free_rect tests from test_occupied.py**

Delete `TestFindFreeRect` and `TestFreeRects` classes entirely.

- [ ] **Step 5: Remove hardcoded strip heights from regions.py**

Delete `_TOP_STRIP_HEIGHT = 20.0` and `_BOTTOM_STRIP_HEIGHT = 20.0`. Modify `resolve_region()`:
- `"top_strip"` → return `(0, 0, board.width, board.height * 0.25)` (proportional)
- `"bottom_strip"` → return `(0, board.height * 0.75, board.width, board.height * 0.25)`

- [ ] **Step 6: Run all tests**

Run: `cd .worktrees/declarative-pcb-pipeline/scripts/kicad && uv run pytest tests/ -v`
Expected: ALL PASS

- [ ] **Step 7: Commit**

```bash
cd .worktrees/declarative-pcb-pipeline
git add scripts/kicad/placer/occupied.py scripts/kicad/placer/regions.py scripts/kicad/board_config.py scripts/kicad/tests/test_occupied.py
git commit -m "refactor(placer): remove find_free_rect, hardcoded strip heights; add config fields"
```

---

### Task 6: Rewrite groups.py to Use Feasible Region

**Files:**
- Modify: `.worktrees/declarative-pcb-pipeline/scripts/kicad/placer/groups.py`
- Modify: `.worktrees/declarative-pcb-pipeline/scripts/kicad/tests/test_group_placer.py`

Replace the `find_free_rect` call in `place_group()` with `find_placement_position()` from `feasible.py`.

- [ ] **Step 1: Update test_group_placer.py**

Update the existing tests to work without `find_free_rect`. The public API of `place_group()` stays the same (takes group, state, fp_sizes, constraints, board, returns positions). Add a test that verifies groups spread out:

```python
def test_two_groups_spread_apart():
    """Two groups placed sequentially should not land on top of each other."""
    state = PlacementState(100, 80, ManufacturingConstraint(min_component_clearance=1.0))
    fp_sizes = {"A": (5, 3), "B": (5, 3), "C": (5, 3), "D": (5, 3)}
    board = BoardConfig()
    constraints = Constraints()

    g1 = GroupConstraint(name="g1", refs=["A", "B"], zone="center", stack="vertical")
    g2 = GroupConstraint(name="g2", refs=["C", "D"], zone="center", stack="vertical")

    r1 = place_group(g1, state, fp_sizes, constraints, board)
    r2 = place_group(g2, state, fp_sizes, constraints, board)

    # Groups should not overlap
    for _, cx1, cy1, _ in r1:
        for _, cx2, cy2, _ in r2:
            dist = ((cx1 - cx2)**2 + (cy1 - cy2)**2)**0.5
            assert dist > 5  # meaningfully apart
```

- [ ] **Step 2: Run tests to see current state**

Run: `cd .worktrees/declarative-pcb-pipeline/scripts/kicad && uv run pytest tests/test_group_placer.py -v`
Expected: Likely FAIL because `find_free_rect` was removed in Task 5

- [ ] **Step 3: Rewrite place_group()**

Replace the `state.find_free_rect(...)` call with `find_placement_position(...)` from `feasible.py`. Keep `_stack_in_rect`, `_group_bbox`, `_rotated_sizes`, `_candidate_rotations` unchanged. The key change:

```python
from placer.feasible import find_placement_position
from placer.regions import resolve_region

# In place_group():
preferred = resolve_region(group.zone, state, constraints, board)
bbox_w, bbox_h = _group_bbox(group.refs, sizes, group.stack, group.spacing)

# Convert exclusions from state for feasible region computation
exclusions = [{"x1": ez.x1, "y1": ez.y1, "x2": ez.x2, "y2": ez.y2}
              for ez in constraints.exclusions()]

pos = find_placement_position(
    state, w=bbox_w, h=bbox_h,
    cell_size=board.density_grid_cell_size,
    exclusions=exclusions,
    zone_hint=preferred,
    component_height=max_h,
)
if pos is None:
    raise PlacementError(group.name, (bbox_w, bbox_h), [])

cx, cy = pos
rx, ry = cx - bbox_w / 2, cy - bbox_h / 2
positions = _stack_in_rect(group.refs, sizes, group.stack, group.spacing, rx, ry, bbox_w, bbox_h)
```

- [ ] **Step 4: Run tests to verify they pass**

Run: `cd .worktrees/declarative-pcb-pipeline/scripts/kicad && uv run pytest tests/test_group_placer.py -v`
Expected: ALL PASS

- [ ] **Step 5: Commit**

```bash
cd .worktrees/declarative-pcb-pipeline
git add scripts/kicad/placer/groups.py scripts/kicad/tests/test_group_placer.py
git commit -m "refactor(placer): groups.py uses feasible-region centroid instead of find_free_rect"
```

---

### Task 7: Remove Hardcoded Hacks from layout_board.py + Edge Connector Cleanup

**Files:**
- Modify: `.worktrees/declarative-pcb-pipeline/scripts/kicad/layout_board.py`

This task removes the remaining hardcoded values from the orchestrator.

- [ ] **Step 1: Remove PCB Edge J6 hack**

In `get_footprint_info()` (around line 163), replace:
```python
pcb_edge_y = 3.5 if ref == "J6" else None
```
with actual footprint geometry detection. Search for text items in the footprint with content matching "PCB Edge" or "PCB_Edge" and compute the Y offset from the footprint center:
```python
pcb_edge_y = None
# Search footprint text items for PCB Edge marker
for text_item in fp.text_items if hasattr(fp, 'text_items') else []:
    if "PCB" in str(text_item.value) and "Edge" in str(text_item.value):
        pcb_edge_y = text_item.position.y / 1e6 - cy
        break
```
If kipy doesn't expose per-footprint text items, fall back to reading from the `.kicad_pcb` file with the sexpr parser — but try the API first.

- [ ] **Step 2: Replace hardcoded edge connector constants**

In `phase_5_edge_connectors()`, replace:
- `margin = 2.0` → `margin = constraints.mfg().min_edge_clearance + 1.5` (clearance + reasonable connector margin)
- `connector_depth = max(widths) + 5` → `connector_depth = max(widths) + constraints.mfg().min_component_clearance * 2`

- [ ] **Step 3: Run full test suite**

Run: `cd .worktrees/declarative-pcb-pipeline/scripts/kicad && uv run pytest tests/ -v`
Expected: ALL PASS

- [ ] **Step 4: Commit**

```bash
cd .worktrees/declarative-pcb-pipeline
git add scripts/kicad/layout_board.py
git commit -m "fix(placer): remove hardcoded J6 PCB Edge hack, derive edge constants from ManufacturingConstraint"
```

---

### Task 8: Restructure layout_board.py into Three Phases

**Files:**
- Modify: `.worktrees/declarative-pcb-pipeline/scripts/kicad/layout_board.py`

Restructure `main()` to clearly separate the three phases. Add Phase 1c (near-constraint topological sort) and Phase 3 (legalization call).

- [ ] **Step 1: Add topological sort for near-constraints**

In `main()`, after Phase 1b (edge connectors), add Phase 1c:

```python
# Phase 1c: Near-constrained components
# Build dependency graph and topological sort
from graphlib import TopologicalSorter

near_deps = {}
for nc in constraints.near_constraints():
    near_deps.setdefault(nc.ref, set()).add(nc.target)

ts = TopologicalSorter(near_deps)
near_order = list(ts.static_order())

for ref in near_order:
    nc = constraints.get(ref)
    if nc is None or not isinstance(nc, NearConstraint):
        continue
    target_rect = state.get(nc.target)
    if target_rect is None:
        print(f"  WARNING: near-constraint target {nc.target} not placed, skipping {nc.ref}")
        continue
    target_pos = (target_rect.x + target_rect.w / 2, target_rect.y + target_rect.h / 2)
    fp_size = fp_sizes.get(nc.ref, (2, 1))
    pos = place_near(target_pos, fp_size, nc.max_distance, state)
    if pos:
        # place footprint + register in state
        ...
```

- [ ] **Step 2: Add Phase 3 legalization call**

After all placement phases and before copper zone creation, add:

```python
# Phase 3: Legalization
print("\n=== Phase 3: Legalization ===")
from placer.legalize import legalize, LegalizationError
try:
    result = legalize(state,
                      max_iterations=cfg.max_legalization_iterations,
                      stall_window=cfg.legalization_stall_window)
    print(f"  Legalization OK — {result.iterations} iterations, {result.total_displacement:.1f}mm total displacement")
    # Update kipy footprint positions from state
    for r in state.occupied:
        if r.name in fp_lookup:
            cx = r.x + r.w / 2
            cy = r.y + r.h / 2
            place_footprint(board, fp_lookup[r.name], cx, cy, 0, cfg)  # rotation preserved from earlier
except LegalizationError as e:
    print(f"  LEGALIZATION FAILED: {e}")
    print("  Continuing with current positions for diagnostic render.")
```

- [ ] **Step 3: Register labels in PlacementState during placement**

After each component placement (in phases 1a, 1b, 1c, and 2), also register the component's reference label:

```python
# After placing a component and calling register_in_state():
label_rect = get_ref_label_rect(board, fp, cfg)
if label_rect:
    lx, ly, lw, lh = label_rect
    comp_rect = state.get(ref)
    if comp_rect:
        ccx = comp_rect.x + comp_rect.w / 2
        ccy = comp_rect.y + comp_rect.h / 2
        lcx = lx + lw / 2
        lcy = ly + lh / 2
        state.place_label(ref, dx=lcx - ccx, dy=lcy - ccy, w=lw, h=lh)
```

- [ ] **Step 4: Test with KiCad running (manual)**

Run: `cd .worktrees/declarative-pcb-pipeline/scripts/kicad && uv run layout_board.py`
Expected: Pipeline completes with Phase 3 legalization pass, zero overlaps

- [ ] **Step 5: Commit**

```bash
cd .worktrees/declarative-pcb-pipeline
git add scripts/kicad/layout_board.py
git commit -m "feat(placer): three-phase pipeline — anchor, free-place, legalize"
```

---

### Task 9: Integration Test + Cleanup

**Files:**
- Create: `.worktrees/declarative-pcb-pipeline/scripts/kicad/tests/test_integration.py`

An offline integration test that runs the full placement algorithm with mock footprint data (no KiCad running required).

- [ ] **Step 1: Write integration test**

```python
# tests/test_integration.py
"""Integration test — runs full placement pipeline with mock data."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from constraints import ManufacturingConstraint, Constraints
from board_config import BoardConfig
from placer.occupied import PlacementState
from placer.groups import place_group
from placer.feasible import find_placement_position
from placer.legalize import legalize


def test_full_pipeline_no_overlaps():
    """Simulate placing ~20 components and verify zero overlaps."""
    cfg = BoardConfig(width=100, height=80)
    c = Constraints()
    c.manufacturing(min_component_clearance=0.5, min_edge_clearance=0.3)
    c.module("ESP32", headers=["J3", "J4"], spacing=25, edge="left")
    c.module("DuoS", headers=["J1", "J2"], spacing=25, edge="right")
    c.group("power_3v3", refs=["U1", "C2", "C3"], zone="under_module:ESP32",
            stack="vertical", spacing=4)
    c.group("tc358743", refs=["U5", "X1", "R4", "R5"], zone="center",
            stack="vertical", spacing=4)
    c.group("usb_hub", refs=["U6", "X2", "R8"], zone="under_module:DuoS",
            stack="vertical", spacing=4)

    state = PlacementState(cfg.width, cfg.height, c.mfg())

    # Phase 1a: place module headers (mock: 6mm wide, 34-52mm tall)
    fp_sizes = {
        "J3": (6, 52), "J4": (6, 52), "J1": (6, 34), "J2": (6, 34),
        "U1": (9, 7), "C2": (2, 1), "C3": (2, 1),
        "U5": (7, 7), "X1": (5, 2), "R4": (2, 1), "R5": (2, 1),
        "U6": (8, 7), "X2": (5, 2), "R8": (2, 1),
    }
    # Simplified module placement
    state.place("J3", 1, 14, 6, 52)
    state.place("J4", 26, 14, 6, 52)
    state.place("J2", 68, 23, 6, 34)
    state.place("J1", 93, 23, 6, 34)

    # Phase 2: place groups
    for g in c.groups():
        place_group(g, state, fp_sizes, c, cfg)

    # Phase 3: legalize
    result = legalize(state)
    assert result.ok is True

    # Verify no overlaps remain
    rects = state.all_rects()
    for i in range(len(rects)):
        for j in range(i + 1, len(rects)):
            a, b = rects[i], rects[j]
            ox = min(a.x + a.w, b.x + b.w) - max(a.x, b.x)
            oy = min(a.y + a.h, b.y + b.h) - max(a.y, b.y)
            assert ox <= 0 or oy <= 0, f"Overlap: {a.name} and {b.name}"

    # Verify all on board
    for r in rects:
        assert r.x >= 0 and r.y >= 0, f"{r.name} off board: ({r.x}, {r.y})"
        assert r.x + r.w <= cfg.width and r.y + r.h <= cfg.height, \
            f"{r.name} exceeds board: ({r.x + r.w}, {r.y + r.h})"


def test_adversarial_overcrowded_board():
    """Board too small for components — should fail gracefully."""
    from placer.legalize import LegalizationError
    import pytest

    state = PlacementState(20, 20, ManufacturingConstraint())
    # Pack 4 big components into tiny board
    state.place("A", 0, 0, 12, 12)
    state.place("B", 5, 5, 12, 12)
    state.place("C", 8, 8, 12, 12)
    with pytest.raises(LegalizationError):
        legalize(state, max_iterations=100)
```

- [ ] **Step 2: Run integration test**

Run: `cd .worktrees/declarative-pcb-pipeline/scripts/kicad && uv run pytest tests/test_integration.py -v`
Expected: ALL PASS

- [ ] **Step 3: Run full test suite**

Run: `cd .worktrees/declarative-pcb-pipeline/scripts/kicad && uv run pytest tests/ -v`
Expected: ALL PASS

- [ ] **Step 4: Commit**

```bash
cd .worktrees/declarative-pcb-pipeline
git add scripts/kicad/tests/test_integration.py
git commit -m "test(placer): integration test — full pipeline with mock data, adversarial overcrowding"
```

---

### Task 10: Final Verification with KiCad

**Files:** No new files. Manual verification.

- [ ] **Step 1: Run full pipeline with live KiCad**

Ensure KiCad is running with the KVM carrier board open and IPC API enabled.

Run: `cd .worktrees/declarative-pcb-pipeline/scripts/kicad && uv run layout_board.py`

Expected output:
```
=== Phase 1: Anchor Placement ===
  ... module headers placed ...
  ... edge connectors placed ...
  ... near-constraints placed ...
=== Phase 2: Free Placement ===
  ... groups placed with density-weighted centroids ...
=== Phase 3: Legalization ===
  Legalization OK — N iterations, X.Xmm total displacement
=== Copper Zones ===
  ... zones created and filled ...
=== Verification ===
  0 pad violations, 0 overlaps
```

- [ ] **Step 2: Render and visually inspect**

Run: `kicad-cli pcb render .worktrees/declarative-pcb-pipeline/hardware/kvm-carrier.kicad_pcb -o /tmp/kvm-v3-render.png`

Check: components spread across board, no visible overlaps, cartouche in bottom-right, labels readable.

- [ ] **Step 3: Run DRC**

Run: `kicad-cli pcb drc .worktrees/declarative-pcb-pipeline/hardware/kvm-carrier.kicad_pcb --format json --exit-code-violations --refill-zones`

Expected: 0 violations (or only pre-existing routing violations from unrouted nets).

- [ ] **Step 4: Commit final state**

```bash
cd .worktrees/declarative-pcb-pipeline
git add -A
git commit -m "feat(placer): V3 constraint-solving placement algorithm — complete

Three-phase pipeline:
- Phase 1: anchor placement (modules, edges, near-constraints)
- Phase 2: density-weighted feasible-region centroid (space-filling)
- Phase 3: iterative overlap resolver (zero-overlap guarantee)

Removes all hardcoded coordinates. Every constant from config/constraints."
```
