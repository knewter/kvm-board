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

    Samples candidate center positions on a grid (step = cell_size) across the
    board. For each candidate, checks that placing the rect centered there would
    be free: within board bounds (minus edge clearance), no overlap with
    occupied rects including clearance gap (tested by expanding the rect by
    min_component_clearance and calling PlacementState.is_free), and no overlap
    with explicit exclusion zones.

    Scores each valid candidate by DensityGrid.weight_at() (inverse of local
    density), which steers placements toward emptier regions of the board.
    Ties in weight are broken by proximity to the board center, which spreads
    components evenly on sparse boards and picks the center on empty boards.

    If zone_hint=(x, y, w, h) is given, candidates within that region are
    tried first. Falls back to the full board if no valid candidate is found
    in the hint.

    Returns (cx, cy) center position, or None if no valid position exists.
    """
    grid = DensityGrid(state, cell_size=cell_size)
    edge_margin = state.mfg.min_edge_clearance
    comp_clearance = state.mfg.min_component_clearance
    excl = exclusions or []

    step = cell_size
    half_w, half_h = w / 2, h / 2
    board_cx = state.board_w / 2
    board_cy = state.board_h / 2

    def _candidates_in_region(rx: float, ry: float, rw: float, rh: float):
        x = rx + half_w
        while x + half_w <= rx + rw:
            y = ry + half_h
            while y + half_h <= ry + rh:
                yield (x, y)
                y += step
            x += step

    def _is_valid(cx: float, cy: float) -> bool:
        x1, y1 = cx - half_w, cy - half_h
        # Board edge clearance — component body must stay inside margin
        if x1 < edge_margin or y1 < edge_margin:
            return False
        if x1 + w > state.board_w - edge_margin or y1 + h > state.board_h - edge_margin:
            return False
        # Component-to-component clearance: inflate the rect by comp_clearance
        # on each side and test that expanded zone is free of other components.
        # PlacementState.is_free checks against occupied rects + label rects.
        cx1 = x1 - comp_clearance
        cy1 = y1 - comp_clearance
        cw = w + 2 * comp_clearance
        ch = h + 2 * comp_clearance
        if not state.is_free(cx1, cy1, cw, ch, component_height=component_height):
            return False
        # Explicit exclusion zones — reject if component body overlaps any
        for ez in excl:
            ex1, ey1, ex2, ey2 = ez["x1"], ez["y1"], ez["x2"], ez["y2"]
            if not (x1 >= ex2 or x1 + w <= ex1 or y1 >= ey2 or y1 + h <= ey1):
                return False
        return True

    def _best_in(candidates) -> Optional[tuple[float, float]]:
        best_pos: Optional[tuple[float, float]] = None
        best_weight = -1.0
        best_dist2 = float("inf")
        for cx, cy in candidates:
            if _is_valid(cx, cy):
                wt = grid.weight_at(cx, cy)
                dist2 = (cx - board_cx) ** 2 + (cy - board_cy) ** 2
                # Primary: highest weight (lowest density).
                # Tiebreak: closest to board center.
                if wt > best_weight or (wt == best_weight and dist2 < best_dist2):
                    best_weight = wt
                    best_dist2 = dist2
                    best_pos = (cx, cy)
        return best_pos

    # Try zone hint first
    if zone_hint is not None:
        zx, zy, zw, zh = zone_hint
        result = _best_in(_candidates_in_region(zx, zy, zw, zh))
        if result is not None:
            return result

    # Fall back to full board
    return _best_in(_candidates_in_region(0, 0, state.board_w, state.board_h))
