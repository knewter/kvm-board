"""Zone computation for the declarative PCB pipeline.

Calculates named rectangular placement regions on the board that recalculate
automatically when board dimensions change.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from board_config import BoardConfig
    from constraints import Constraints

# Height of the top connector strip (mm).
_TOP_STRIP_HEIGHT = 20.0

# Margin to keep between the zone boundary and the header edge (mm).
_HEADER_MARGIN = 1.0

# Height reserved for the bottom-right cartouche area (mm).
_CARTOUCHE_HEIGHT = 30.0


@dataclass
class PlacementZone:
    """A named rectangular region on the board where components can be placed.

    All coordinates are in mm, relative to the board origin (top-left corner).
    """

    name: str
    x1: float  # left edge
    y1: float  # top edge
    x2: float  # right edge
    y2: float  # bottom edge

    @property
    def width(self) -> float:
        return self.x2 - self.x1

    @property
    def height(self) -> float:
        return self.y2 - self.y1

    @property
    def center_x(self) -> float:
        return (self.x1 + self.x2) / 2

    @property
    def center_y(self) -> float:
        return (self.y1 + self.y2) / 2


def _header_width(ref: str, fp_data: dict[str, dict]) -> float:
    """Return the width of a header footprint, defaulting to 2mm if unknown."""
    return fp_data.get(ref, {}).get("width", 2.0)


def compute_zones(
    cfg: "BoardConfig",
    constraints: "Constraints",
    fp_data: dict[str, dict[str, float]],
) -> dict[str, PlacementZone]:
    """Compute all named placement zones for the board.

    Parameters
    ----------
    cfg:
        Board configuration (width, height, etc.).
    constraints:
        Placement constraints including module definitions.
    fp_data:
        Dict of ``{ref: {"width": float, "height": float}}`` for each footprint.

    Returns
    -------
    dict[str, PlacementZone]
        Mapping of zone name → PlacementZone.
    """
    board_w = cfg.width
    board_h = cfg.height

    zones: dict[str, PlacementZone] = {}

    # ------------------------------------------------------------------
    # Per-module zones and header position tracking
    # ------------------------------------------------------------------

    # Track innermost header x-positions for center zone calculation.
    # left_inner_x: rightmost inner edge (x + hw/2) of all left-edge modules
    # right_inner_x: leftmost inner edge (x - hw/2) of all right-edge modules
    left_inner_right_edge: float | None = None   # max of (x_inner + hw/2) for left modules
    right_inner_left_edge: float | None = None   # min of (x_inner - hw/2) for right modules

    # Track the rightmost module's inner header position for bottom_right_clear.
    rightmost_inner_x: float | None = None

    for mod in constraints.modules():
        h0, h1 = mod.headers[0], mod.headers[1]
        hw0 = _header_width(h0, fp_data)
        hw1 = _header_width(h1, fp_data)
        # Use average header width for positioning (they should be identical in practice).
        hw = (hw0 + hw1) / 2

        if mod.edge == "left":
            x_outer = hw / 2
            x_inner = x_outer + mod.spacing
            # under_module zone: between the two headers, excluding header bodies + margin
            x1_zone = x_outer + hw / 2 + _HEADER_MARGIN
            x2_zone = x_inner - hw / 2 - _HEADER_MARGIN

            inner_right_edge = x_inner + hw / 2
            if left_inner_right_edge is None or inner_right_edge > left_inner_right_edge:
                left_inner_right_edge = inner_right_edge

        elif mod.edge == "right":
            x_outer = board_w - hw / 2
            x_inner = x_outer - mod.spacing
            # under_module zone: between the two headers (inner < outer on x axis)
            x1_zone = x_inner + hw / 2 + _HEADER_MARGIN
            x2_zone = x_outer - hw / 2 - _HEADER_MARGIN

            inner_left_edge = x_inner - hw / 2
            if right_inner_left_edge is None or inner_left_edge < right_inner_left_edge:
                right_inner_left_edge = inner_left_edge

            if rightmost_inner_x is None or x_inner > rightmost_inner_x:
                rightmost_inner_x = x_inner

        else:
            # top/bottom edges — no under_module zone defined
            continue

        zone_name = f"under_module:{mod.name}"
        zones[zone_name] = PlacementZone(
            name=zone_name,
            x1=x1_zone,
            y1=0.0,
            x2=x2_zone,
            y2=board_h,
        )

    # ------------------------------------------------------------------
    # center zone — corridor between the innermost headers of all modules
    # ------------------------------------------------------------------
    if left_inner_right_edge is not None and right_inner_left_edge is not None:
        center_x1 = left_inner_right_edge + _HEADER_MARGIN
        center_x2 = right_inner_left_edge - _HEADER_MARGIN
    elif left_inner_right_edge is not None:
        center_x1 = left_inner_right_edge + _HEADER_MARGIN
        center_x2 = board_w
    elif right_inner_left_edge is not None:
        center_x1 = 0.0
        center_x2 = right_inner_left_edge - _HEADER_MARGIN
    else:
        # No modules — center spans the full board
        center_x1 = 0.0
        center_x2 = board_w

    zones["center"] = PlacementZone(
        name="center",
        x1=center_x1,
        y1=0.0,
        x2=center_x2,
        y2=board_h,
    )

    # ------------------------------------------------------------------
    # top_strip — full-width connector strip at top of board
    # ------------------------------------------------------------------
    zones["top_strip"] = PlacementZone(
        name="top_strip",
        x1=0.0,
        y1=0.0,
        x2=board_w,
        y2=_TOP_STRIP_HEIGHT,
    )

    # ------------------------------------------------------------------
    # bottom_right_clear — cartouche area in bottom-right corner
    # ------------------------------------------------------------------
    if rightmost_inner_x is not None:
        # Anchor to the right of the rightmost right-side module's inner header
        hw_ref = _header_width(
            next(
                (h for mod in constraints.modules() if mod.edge == "right" for h in mod.headers),
                "",
            ),
            fp_data,
        )
        brc_x1 = rightmost_inner_x + hw_ref / 2 + _HEADER_MARGIN
    else:
        # No right-side modules — use right half of board
        brc_x1 = board_w / 2

    zones["bottom_right_clear"] = PlacementZone(
        name="bottom_right_clear",
        x1=brc_x1,
        y1=board_h - _CARTOUCHE_HEIGHT,
        x2=board_w,
        y2=board_h,
    )

    return zones
