"""Near-constraint solver — place a component close to a target position.

Searches in expanding rings around the target, using PlacementState for
collision detection (including height-clearance support).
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
        state: PlacementState tracking all occupied regions and board bounds.
        component_height: height of component being placed (mm), used for
                          roof-clearance checks against low-profile zones.

    Returns:
        (x, y) center position, or None if no valid position found within
        max_distance.
    """
    tx, ty = target_pos
    fw, fh = fp_size

    step = 1.0  # ring expansion step in mm

    # Check the target position itself first (distance = 0).
    if _check_free(tx, ty, fw, fh, state, component_height):
        return (tx, ty)

    radius = step
    while radius <= max_distance + 1e-9:
        # Sample candidate positions around a circle of this radius.
        num_angles = max(8, int(2 * math.pi * radius / step))
        for i in range(num_angles):
            angle = 2 * math.pi * i / num_angles
            cx = tx + radius * math.cos(angle)
            cy = ty + radius * math.sin(angle)
            if _check_free(cx, cy, fw, fh, state, component_height):
                if math.hypot(cx - tx, cy - ty) <= max_distance + 1e-9:
                    return (cx, cy)
        radius += step

    return None


def _check_free(
    cx: float,
    cy: float,
    fw: float,
    fh: float,
    state: PlacementState,
    component_height: float,
) -> bool:
    """Return True if a component centered at (cx, cy) with size (fw, fh) is free.

    Delegates to PlacementState.is_free(), converting from center coords to
    top-left corner coords expected by that API.
    """
    return state.is_free(cx - fw / 2, cy - fh / 2, fw, fh, component_height=component_height)
