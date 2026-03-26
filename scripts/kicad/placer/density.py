"""Density grid — tracks occupied area per cell for space-filling placement."""
from __future__ import annotations
import math
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from placer.occupied import PlacementState


class DensityGrid:
    """Coarse grid over the board. Each cell tracks ratio of occupied area."""

    def __init__(self, state: "PlacementState", cell_size: float = 5.0):
        self.cell_size = cell_size
        self.board_w = state.board_w
        self.board_h = state.board_h
        self.cols = math.ceil(state.board_w / cell_size)
        self.rows = math.ceil(state.board_h / cell_size)
        self._grid = [[0.0] * self.cols for _ in range(self.rows)]
        self._compute(state)

    def _compute(self, state: "PlacementState"):
        all_rects = state.all_rects()
        cs = self.cell_size
        for r in all_rects:
            col_start = max(0, int(r.x / cs))
            col_end = min(self.cols, math.ceil((r.x + r.w) / cs))
            row_start = max(0, int(r.y / cs))
            row_end = min(self.rows, math.ceil((r.y + r.h) / cs))
            for row in range(row_start, row_end):
                for col in range(col_start, col_end):
                    cx1 = max(r.x, col * cs)
                    cy1 = max(r.y, row * cs)
                    cx2 = min(r.x + r.w, (col + 1) * cs)
                    cy2 = min(r.y + r.h, (row + 1) * cs)
                    area = max(0, cx2 - cx1) * max(0, cy2 - cy1)
                    cell_area = cs * cs
                    self._grid[row][col] += area / cell_area

    def density_at(self, x: float, y: float) -> float:
        col = min(self.cols - 1, max(0, int(x / self.cell_size)))
        row = min(self.rows - 1, max(0, int(y / self.cell_size)))
        return self._grid[row][col]

    def weight_at(self, x: float, y: float) -> float:
        d = self.density_at(x, y)
        return 1.0 / (1.0 + d * d * 4)
