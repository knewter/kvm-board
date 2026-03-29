"""Feasible region computation — finds valid placement positions.

Scores candidates by a combination of:
  1. Density weighting (spread components across the board)
  2. HPWL (minimize wirelength to connected components)

The balance between density and HPWL is controlled by hpwl_weight.
"""
from __future__ import annotations
from typing import Optional, TYPE_CHECKING

if TYPE_CHECKING:
    from placer.occupied import PlacementState
    from placer.netlist import Netlist

from placer.density import DensityGrid


def find_placement_position(
    state: "PlacementState",
    w: float,
    h: float,
    cell_size: float = 5.0,
    exclusions: Optional[list[dict]] = None,
    zone_hint: Optional[tuple[float, float, float, float]] = None,
    component_height: Optional[float] = None,
    netlist: Optional["Netlist"] = None,
    refs: Optional[list[str]] = None,
    placed_positions: Optional[dict[str, tuple[float, float]]] = None,
    hpwl_weight: float = 2.0,
) -> Optional[tuple[float, float]]:
    """Find the best position to place a rect of (w, h) on the board.

    Scores candidates by:
      density_score / (1 + hpwl_weight * normalized_hpwl)

    Where density_score favors empty areas and hpwl_penalty favors
    positions that minimize total wirelength to connected components.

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
    board_diag = (state.board_w ** 2 + state.board_h ** 2) ** 0.5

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
        if x1 < edge_margin or y1 < edge_margin:
            return False
        if x1 + w > state.board_w - edge_margin or y1 + h > state.board_h - edge_margin:
            return False
        cx1 = x1 - comp_clearance
        cy1 = y1 - comp_clearance
        cw = w + 2 * comp_clearance
        ch = h + 2 * comp_clearance
        if not state.is_free(cx1, cy1, cw, ch, component_height=component_height):
            return False
        for ez in excl:
            ex1, ey1, ex2, ey2 = ez["x1"], ez["y1"], ez["x2"], ez["y2"]
            if not (x1 >= ex2 or x1 + w <= ex1 or y1 >= ey2 or y1 + h <= ey1):
                return False
        return True

    def _score(cx: float, cy: float) -> float:
        """Score a candidate position. Higher is better."""
        density = grid.weight_at(cx, cy)

        # HPWL: minimize wirelength to connected components
        if netlist and refs and placed_positions:
            hpwl = netlist.hpwl_for_group(refs, (cx, cy), placed_positions)
            # Normalize HPWL by board diagonal so it's scale-independent
            norm_hpwl = hpwl / board_diag if board_diag > 0 else 0
            score = density / (1.0 + hpwl_weight * norm_hpwl)
        else:
            # No netlist — fall back to density + center tiebreak
            dist2 = (cx - board_cx) ** 2 + (cy - board_cy) ** 2
            center_bonus = 1.0 / (1.0 + dist2 / (board_diag ** 2))
            score = density + center_bonus * 0.01
        return score

    def _best_in(candidates) -> Optional[tuple[float, float]]:
        best_pos: Optional[tuple[float, float]] = None
        best_score = -1.0
        for cx, cy in candidates:
            if _is_valid(cx, cy):
                s = _score(cx, cy)
                if s > best_score:
                    best_score = s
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
