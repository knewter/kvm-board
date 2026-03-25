"""Occupied-rectangle bin packing for declarative PCB placement.

Tracks placed component bounding boxes and finds free space using
maximal-rectangle decomposition.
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
# Maximal free rectangles (module-level helper)
# ---------------------------------------------------------------------------

def _maximal_free_rects(
    blockers: list[tuple[float, float, float, float]],
    board_w: float,
    board_h: float,
    min_w: float = 0.0,
    min_h: float = 0.0,
) -> list[tuple[float, float, float, float]]:
    """Compute maximal free rectangles on board after subtracting blockers.

    Each rect is (x, y, w, h) with (x, y) as top-left corner.
    Uses the standard maximal-rectangles algorithm: start with the full
    board, split any free rect that overlaps a blocker into up to 4
    sub-rects, then remove non-maximal (contained) rects.
    """
    free: list[tuple[float, float, float, float]] = [(0.0, 0.0, board_w, board_h)]

    for bx, by, bw, bh in blockers:
        new_free: list[tuple[float, float, float, float]] = []
        for fx, fy, fw, fh in free:
            # Check AABB overlap
            if fx >= bx + bw or fx + fw <= bx or fy >= by + bh or fy + fh <= by:
                # No overlap — keep as-is
                new_free.append((fx, fy, fw, fh))
                continue

            # Split into up to 4 sub-rects
            # Left strip
            if bx > fx:
                new_free.append((fx, fy, bx - fx, fh))
            # Right strip
            if bx + bw < fx + fw:
                new_free.append((bx + bw, fy, (fx + fw) - (bx + bw), fh))
            # Top strip
            if by > fy:
                new_free.append((fx, fy, fw, by - fy))
            # Bottom strip
            if by + bh < fy + fh:
                new_free.append((fx, by + bh, fw, (fy + fh) - (by + bh)))

        free = new_free

    # Remove contained (non-maximal) rects
    maximal: list[tuple[float, float, float, float]] = []
    for i, (ax, ay, aw, ah) in enumerate(free):
        contained = False
        for j, (bx, by, bw, bh) in enumerate(free):
            if i == j:
                continue
            if bx <= ax and by <= ay and bx + bw >= ax + aw and by + bh >= ay + ah:
                contained = True
                break
        if not contained:
            maximal.append((ax, ay, aw, ah))

    # Filter by minimum size
    if min_w > 0 or min_h > 0:
        maximal = [(x, y, w, h) for x, y, w, h in maximal if w >= min_w and h >= min_h]

    return maximal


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
    ) -> OccupiedRect:
        """Record a placed component and return the OccupiedRect."""
        rect = OccupiedRect(x=x, y=y, w=w, h=h, name=name, max_height=max_height)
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

    def _blockers(
        self,
        component_height: Optional[float] = None,
        margin: float = 0.0,
    ) -> list[tuple[float, float, float, float]]:
        """Return blocking rects as (x, y, w, h), filtered by height and inflated by margin."""
        result: list[tuple[float, float, float, float]] = []
        for r in self.occupied:
            # Height clearance filtering
            if (
                component_height is not None
                and r.max_height is not None
                and component_height <= r.max_height
            ):
                continue
            bx = r.x - margin
            by = r.y - margin
            bw = r.w + 2 * margin
            bh = r.h + 2 * margin
            result.append((bx, by, bw, bh))
        return result

    def free_rects(
        self,
        min_w: float = 0.0,
        min_h: float = 0.0,
        component_height: Optional[float] = None,
    ) -> list[tuple[float, float, float, float]]:
        """Return all maximal free rectangles on the board."""
        blockers = self._blockers(component_height=component_height, margin=0.0)
        return _maximal_free_rects(blockers, self.board_w, self.board_h, min_w, min_h)

    def find_free_rect(
        self,
        w: float,
        h: float,
        preferred_region: Optional[tuple[float, float, float, float]] = None,
        component_height: Optional[float] = None,
    ) -> Optional[tuple[float, float, float, float]]:
        """Find the best free rectangle that fits (w, h).

        Parameters
        ----------
        w, h:
            Required minimum width and height.
        preferred_region:
            (px, py, pw, ph) — bonus score for rects inside this region.
        component_height:
            Component height for clearance filtering.

        Returns None if no space is available.
        """
        margin = self.mfg.min_component_clearance
        blockers = self._blockers(component_height=component_height, margin=margin)
        candidates = _maximal_free_rects(blockers, self.board_w, self.board_h, w, h)

        if not candidates:
            return None

        # If preferred_region is set, try to clip candidates to it first
        if preferred_region is not None:
            px, py, pw, ph = preferred_region
            clipped: list[tuple[float, float, float, float]] = []
            for rx, ry, rw, rh in candidates:
                cx = max(rx, px)
                cy = max(ry, py)
                cx2 = min(rx + rw, px + pw)
                cy2 = min(ry + rh, py + ph)
                cw = cx2 - cx
                ch = cy2 - cy
                if cw >= w and ch >= h:
                    clipped.append((cx, cy, cw, ch))
            if clipped:
                # Return the largest clipped rect
                return max(clipped, key=lambda r: r[2] * r[3])

        # Fallback: return the largest candidate
        def _score(rect: tuple[float, float, float, float]) -> float:
            rx, ry, rw, rh = rect
            return rw * rh

        return max(candidates, key=_score)
