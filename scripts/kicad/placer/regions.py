"""Region resolution — converts zone names to rectangular regions.

Replaces V1's zones.py.
"""
from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from board_config import BoardConfig
    from constraints import Constraints, AnchoredExclusion, ExclusionZone
    from placer.occupied import PlacementState

_TOP_STRIP_HEIGHT = 20.0
_BOTTOM_STRIP_HEIGHT = 20.0


def resolve_region(zone_name, state, constraints, board):
    """Resolve a zone name to a (x, y, w, h) rectangle, or None if unknown.

    Parameters
    ----------
    zone_name:
        Logical zone name — built-in names: "top_strip", "bottom_strip",
        "center", "under_module:<name>"; or a custom name that references
        a rect previously registered in *state*.
    state:
        PlacementState — source of truth for placed rects.
    constraints:
        Constraints — source of truth for module definitions.
    board:
        BoardConfig — board dimensions.

    Returns
    -------
    (x, y, w, h) tuple in mm, or None if the name cannot be resolved.
    """
    if zone_name == "top_strip":
        return (0, 0, board.width, _TOP_STRIP_HEIGHT)

    if zone_name == "bottom_strip":
        return (0, board.height - _BOTTOM_STRIP_HEIGHT, board.width, _BOTTOM_STRIP_HEIGHT)

    if zone_name == "center":
        return _resolve_center(state, constraints, board)

    if zone_name.startswith("under_module:"):
        mod_name = zone_name.split(":", 1)[1]
        return _resolve_under_module(mod_name, state, constraints)

    # Custom name — look up a placed rect in state
    r = state.get(zone_name)
    if r is not None:
        return (r.x, r.y, r.w, r.h)

    return None


def _resolve_center(state, constraints, board):
    """Return the corridor between the innermost module headers.

    When no modules are declared, returns the full board rectangle.
    """
    left_right_edge = None   # rightmost edge of a left-side module header
    right_left_edge = None   # leftmost edge of a right-side module header

    for mod in constraints.modules():
        for href in mod.headers:
            r = state.get(href)
            if r is None:
                continue
            if mod.edge == "left":
                edge = r.x + r.w
                if left_right_edge is None or edge > left_right_edge:
                    left_right_edge = edge
            elif mod.edge == "right":
                edge = r.x
                if right_left_edge is None or edge < right_left_edge:
                    right_left_edge = edge

    x1 = left_right_edge if left_right_edge is not None else 0
    x2 = right_left_edge if right_left_edge is not None else board.width
    return (x1, 0, x2 - x1, board.height)


def _resolve_under_module(mod_name, state, constraints):
    """Return the rectangle between a module's two header rows.

    Returns None if the module is unknown or its headers are not placed.
    """
    mod = constraints.get_module(mod_name)
    if mod is None:
        return None

    rects = [state.get(h) for h in mod.headers]
    if any(r is None for r in rects):
        return None

    r0, r1 = rects[0], rects[1]
    left  = r0 if r0.x < r1.x else r1
    right = r1 if r0.x < r1.x else r0

    x1 = left.x + left.w
    x2 = right.x
    y1 = min(left.y, right.y)
    y2 = max(left.y + left.h, right.y + right.h)
    return (x1, y1, x2 - x1, y2 - y1)


# ---------------------------------------------------------------------------
# Exclusion zone resolution
# ---------------------------------------------------------------------------

def resolve_exclusions(anchored, board, placed_positions):
    """Convert AnchoredExclusion descriptors into concrete ExclusionZone objects.

    Parameters
    ----------
    anchored:
        Iterable of AnchoredExclusion instances.
    board:
        BoardConfig — provides width and height.
    placed_positions:
        Mapping of ref → (cx, cy) centre coordinates for "around" anchors.

    Returns
    -------
    list[ExclusionZone]

    Raises
    ------
    ValueError
        If an "around" anchor references a ref that is not in *placed_positions*.
    """
    from constraints import ExclusionZone  # local import — avoids circular dep at module level

    result = []
    for a in anchored:
        if a.corner is not None:
            result.append(_resolve_corner(a, board))
        elif a.edge is not None:
            result.append(_resolve_edge(a, board))
        elif a.around is not None:
            result.append(_resolve_around(a, placed_positions))
        else:
            raise ValueError(
                f"AnchoredExclusion {a.name!r} has no anchor type (corner/edge/around)"
            )
    return result


def _resolve_corner(a, board):
    from constraints import ExclusionZone

    w = a.width or 0
    h = a.height or 0
    m = a.margin

    if "right" in a.corner:
        x2 = board.width - m
        x1 = x2 - w
    else:  # left
        x1 = m
        x2 = x1 + w

    if "bottom" in a.corner:
        y2 = board.height - m
        y1 = y2 - h
    else:  # top
        y1 = m
        y2 = y1 + h

    return ExclusionZone(name=a.name, x1=x1, y1=y1, x2=x2, y2=y2)


def _resolve_edge(a, board):
    from constraints import ExclusionZone

    d = a.depth or 0

    if a.edge == "top":
        return ExclusionZone(name=a.name, x1=0, y1=0, x2=board.width, y2=d)
    elif a.edge == "bottom":
        return ExclusionZone(name=a.name, x1=0, y1=board.height - d, x2=board.width, y2=board.height)
    elif a.edge == "left":
        return ExclusionZone(name=a.name, x1=0, y1=0, x2=d, y2=board.height)
    elif a.edge == "right":
        return ExclusionZone(name=a.name, x1=board.width - d, y1=0, x2=board.width, y2=board.height)

    raise ValueError(f"Unknown edge {a.edge!r} in AnchoredExclusion {a.name!r}")


def _resolve_around(a, placed):
    from constraints import ExclusionZone

    if a.around not in placed:
        raise ValueError(
            f"AnchoredExclusion {a.name!r} references unplaced ref {a.around!r} — "
            f"add it to placed_positions before resolving exclusions"
        )

    cx, cy = placed[a.around]
    m  = a.margin
    hw = (a.width  or 0) / 2
    hh = (a.height or 0) / 2

    return ExclusionZone(
        name=a.name,
        x1=cx - hw - m,
        y1=cy - hh - m,
        x2=cx + hw + m,
        y2=cy + hh + m,
    )
