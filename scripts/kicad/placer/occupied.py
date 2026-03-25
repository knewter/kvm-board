"""Occupied-rectangle bin packing for declarative PCB placement.

Tracks placed component bounding boxes and their occupied regions.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from constraints import ManufacturingConstraint


# ---------------------------------------------------------------------------
# Data types
# ---------------------------------------------------------------------------

@dataclass
class LabelRect:
    """A silkscreen label bounding rectangle, linked to a parent component.

    Parameters
    ----------
    parent_ref:
        Name of the parent OccupiedRect this label belongs to.
    dx, dy:
        Offset from parent center to label center, in mm.
    w, h:
        Width and height of the label bounding box in mm.
    x, y:
        Computed absolute top-left corner (updated by place_label and move).
    """

    parent_ref: str
    dx: float
    dy: float
    w: float
    h: float
    x: float = 0.0
    y: float = 0.0


@dataclass
class OccupiedRect:
    """A placed component's bounding rectangle.

    Parameters
    ----------
    x, y:
        Top-left corner in mm.
    w, h:
        Width and height in mm.
    name:
        Component reference or logical name.
    max_height:
        If set, shorter components may overlap this rect (height clearance).
        None means the rect is a solid blocker at any height.
    """

    x: float
    y: float
    w: float
    h: float
    name: str
    max_height: Optional[float] = None
    fixed: bool = False  # if True, legalization will not move this rect


class PlacementError(Exception):
    """Raised when a component group cannot be placed.

    Attributes
    ----------
    group_name:
        Name of the group that failed placement.
    required:
        (w, h) tuple of the space needed.
    free_rects:
        List of available free rectangles at the time of failure.
    """

    def __init__(
        self,
        group_name: str,
        required: tuple[float, float],
        free_rects: list[tuple[float, float, float, float]],
    ):
        self.group_name = group_name
        self.required = required
        self.free_rects = free_rects
        super().__init__(
            f"No space for group {group_name!r}: need {required[0]:.1f}x{required[1]:.1f}mm, "
            f"{len(free_rects)} free rect(s) available"
        )


# ---------------------------------------------------------------------------
# Component height lookup
# ---------------------------------------------------------------------------

_HEIGHT_DEFAULTS: dict[str, float] = {
    "0402": 0.5,
    "0603": 0.5,
    "0805": 1.0,
    "1206": 1.0,
    "SOT-23": 1.5,
    "SOT-223": 1.5,
    "SOIC": 2.0,
    "SSOP": 2.0,
    "TSSOP": 2.0,
    "QFP": 1.5,
    "QFN": 1.5,
    "Crystal": 1.5,
    "Oscillator": 2.0,
    "LED": 1.0,
    "Inductor": 2.0,
    "L_": 2.0,
    "Electrolytic": 8.0,
    "PinHeader": 10.0,
    "PinSocket": 10.0,
    "USB_": 5.0,
    "HDMI": 6.0,
    "RJ45": 13.0,
}


def get_component_height(ref: str, fp_name: str) -> float:
    """Estimate component height from footprint name pattern matching.

    Returns the matched height in mm, or 5.0 mm for unknown packages.
    """
    for pattern, height in _HEIGHT_DEFAULTS.items():
        if pattern in fp_name:
            return height
    return 5.0


# ---------------------------------------------------------------------------
# PlacementState
# ---------------------------------------------------------------------------

class PlacementState:
    """Tracks occupied rectangles and finds free space on the board.

    Parameters
    ----------
    board_w, board_h:
        Board dimensions in mm.
    mfg:
        Manufacturing constraints (provides min_component_clearance).
    """

    def __init__(self, board_w: float, board_h: float, mfg: ManufacturingConstraint):
        self.board_w = board_w
        self.board_h = board_h
        self.mfg = mfg
        self.occupied: list[OccupiedRect] = []
        self.label_rects: list[LabelRect] = []

    def place(
        self,
        name: str,
        x: float,
        y: float,
        w: float,
        h: float,
        max_height: Optional[float] = None,
        fixed: bool = False,
    ) -> OccupiedRect:
        """Record a placed component and return the OccupiedRect."""
        rect = OccupiedRect(x=x, y=y, w=w, h=h, name=name, max_height=max_height, fixed=fixed)
        self.occupied.append(rect)
        return rect

    def get(self, name: str) -> Optional[OccupiedRect]:
        """Return the OccupiedRect for *name*, or None."""
        for r in self.occupied:
            if r.name == name:
                return r
        return None

    def place_label(
        self,
        parent_ref: str,
        dx: float,
        dy: float,
        w: float,
        h: float,
    ) -> LabelRect:
        """Record a label bounding box relative to a placed component.

        The label center is positioned at the parent component's center
        plus (dx, dy). The stored (x, y) is the label's top-left corner.

        Raises KeyError if *parent_ref* is not a placed component.
        """
        parent = self.get(parent_ref)
        if parent is None:
            raise KeyError(f"No placed component named {parent_ref!r}")
        cx = parent.x + parent.w / 2 + dx
        cy = parent.y + parent.h / 2 + dy
        lr = LabelRect(
            parent_ref=parent_ref,
            dx=dx,
            dy=dy,
            w=w,
            h=h,
            x=cx - w / 2,
            y=cy - h / 2,
        )
        self.label_rects.append(lr)
        return lr

    def move(self, name: str, new_x: float, new_y: float) -> None:
        """Move a placed component and update all its associated label rects.

        Parameters
        ----------
        name:
            Component reference to move.
        new_x, new_y:
            New top-left corner position in mm.

        Raises KeyError if *name* is not a placed component.
        """
        rect = self.get(name)
        if rect is None:
            raise KeyError(f"No placed component named {name!r}")
        rect.x = new_x
        rect.y = new_y
        # Update labels whose parent is this component
        cx = rect.x + rect.w / 2
        cy = rect.y + rect.h / 2
        for lr in self.label_rects:
            if lr.parent_ref == name:
                label_cx = cx + lr.dx
                label_cy = cy + lr.dy
                lr.x = label_cx - lr.w / 2
                lr.y = label_cy - lr.h / 2

    def all_rects(self) -> list[OccupiedRect]:
        """Return all occupied rects including label rects as OccupiedRect objects."""
        label_as_occupied = [
            OccupiedRect(
                x=lr.x,
                y=lr.y,
                w=lr.w,
                h=lr.h,
                name=f"{lr.parent_ref}_label",
            )
            for lr in self.label_rects
        ]
        return self.occupied + label_as_occupied

    def is_free(
        self,
        x: float,
        y: float,
        w: float,
        h: float,
        component_height: Optional[float] = None,
    ) -> bool:
        """Check whether a rectangle is free (no overlap, within board bounds).

        If *component_height* is given, occupied rects with max_height set
        are only blockers when component_height > max_height.
        """
        # Board bounds check
        if x < 0 or y < 0 or x + w > self.board_w or y + h > self.board_h:
            return False

        # AABB overlap check against all occupied rects
        for r in self.occupied:
            # Height clearance: skip blocker if component fits under it
            if (
                component_height is not None
                and r.max_height is not None
                and component_height <= r.max_height
            ):
                continue

            # Check overlap
            if not (x >= r.x + r.w or x + w <= r.x or y >= r.y + r.h or y + h <= r.y):
                return False

        # AABB overlap check against label rects (no height clearance for labels)
        for lr in self.label_rects:
            if not (x >= lr.x + lr.w or x + w <= lr.x or y >= lr.y + lr.h or y + h <= lr.y):
                return False

        return True

