"""Near-constraint solver — place a component close to a target position.

Searches in expanding rings around the target, returning the first position
that doesn't overlap any already-occupied rectangle.
"""

from __future__ import annotations

import math


def place_near(
    target_pos: tuple[float, float],
    fp_size: tuple[float, float],
    max_distance: float,
    occupied: list[tuple[float, float, float, float]],
) -> tuple[float, float] | None:
    """Find a position near target that doesn't overlap occupied rectangles.

    Args:
        target_pos: (x, y) of target component center.
        fp_size: (width, height) of component to place.
        max_distance: maximum mm from target center.
        occupied: list of (x, y, w, h) rectangles already placed, where
                  (x, y) is the top-left corner of each rectangle.

    Returns:
        (x, y) center position, or None if no valid position found within
        max_distance.
    """
    tx, ty = target_pos
    fw, fh = fp_size

    step = 1.0  # ring expansion step in mm
    angle_step = math.radians(15)  # angular resolution within each ring

    # Check the target position itself first (distance = 0).
    if not _overlaps_any(tx, ty, fw, fh, occupied):
        return (tx, ty)

    radius = step
    while radius <= max_distance + 1e-9:
        # Sample candidate positions around a circle of this radius.
        num_angles = max(8, int(2 * math.pi * radius / step))
        for i in range(num_angles):
            angle = 2 * math.pi * i / num_angles
            cx = tx + radius * math.cos(angle)
            cy = ty + radius * math.sin(angle)
            if not _overlaps_any(cx, cy, fw, fh, occupied):
                dist = math.hypot(cx - tx, cy - ty)
                if dist <= max_distance + 1e-9:
                    return (cx, cy)
        radius += step

    return None


def _overlaps_any(
    cx: float,
    cy: float,
    fw: float,
    fh: float,
    occupied: list[tuple[float, float, float, float]],
) -> bool:
    """Return True if a component centered at (cx, cy) with size (fw, fh)
    overlaps any rectangle in occupied.

    Occupied rectangles are given as (x, y, w, h) where (x, y) is the
    top-left corner.
    """
    # Half-extents of the component being placed.
    hw = fw / 2
    hh = fh / 2

    # Component bbox: [cx-hw, cx+hw] x [cy-hh, cy+hh]
    comp_x1 = cx - hw
    comp_x2 = cx + hw
    comp_y1 = cy - hh
    comp_y2 = cy + hh

    for ox, oy, ow, oh in occupied:
        occ_x2 = ox + ow
        occ_y2 = oy + oh
        # Axis-aligned bounding box overlap test.
        if comp_x1 < occ_x2 and comp_x2 > ox and comp_y1 < occ_y2 and comp_y2 > oy:
            return True

    return False
