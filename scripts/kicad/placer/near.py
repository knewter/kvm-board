"""Near-constraint solver — place a component close to a target position.

Searches in expanding rings around the target, using PlacementState for
collision detection (including height-clearance support).
"""

from __future__ import annotations

import math

from placer.occupied import PlacementState


def place_near_candidates(
    target_pos: tuple[float, float],
    fp_size: tuple[float, float],
    max_distance: float,
    state: PlacementState,
    component_height: float = 2.0,
):
    """Yield candidate (x, y) positions near target, closest first.

    Each position has its component body verified as free in state.
    The caller is responsible for additional checks (e.g. label fit)
    before committing.
    """
    tx, ty = target_pos
    fw, fh = fp_size

    step = 1.0

    if _check_free(tx, ty, fw, fh, state, component_height):
        yield (tx, ty)

    radius = step
    while radius <= max_distance + 1e-9:
        num_angles = max(8, int(2 * math.pi * radius / step))
        for i in range(num_angles):
            angle = 2 * math.pi * i / num_angles
            cx = tx + radius * math.cos(angle)
            cy = ty + radius * math.sin(angle)
            if _check_free(cx, cy, fw, fh, state, component_height):
                if math.hypot(cx - tx, cy - ty) <= max_distance + 1e-9:
                    yield (cx, cy)
        radius += step


def place_near(
    target_pos: tuple[float, float],
    fp_size: tuple[float, float],
    max_distance: float,
    state: PlacementState,
    component_height: float = 2.0,
) -> tuple[float, float] | None:
    """Find a position near target that doesn't overlap occupied rectangles.

    Returns the first valid (x, y) center position, or None.
    """
    for pos in place_near_candidates(target_pos, fp_size, max_distance,
                                     state, component_height):
        return pos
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

    Applies manufacturing clearance margin around each occupied rect.
    """
    margin = state.mfg.min_component_clearance
    x = cx - fw / 2
    y = cy - fh / 2

    # Board bounds
    if x < 0 or y < 0 or x + fw > state.board_w or y + fh > state.board_h:
        return False

    for r in state.occupied:
        if (
            component_height is not None
            and r.max_height is not None
            and component_height <= r.max_height
        ):
            continue
        # AABB overlap with margin
        if not (x >= r.x + r.w + margin or x + fw <= r.x - margin
                or y >= r.y + r.h + margin or y + fh <= r.y - margin):
            return False

    return True
