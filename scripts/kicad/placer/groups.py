"""Group placer V2 — uses feasible-region centroid for placement."""
from __future__ import annotations
from typing import TYPE_CHECKING
from placer.occupied import PlacementState, PlacementError
from placer.regions import resolve_region
from placer.feasible import find_placement_position
if TYPE_CHECKING:
    from board_config import BoardConfig
    from constraints import Constraints, GroupConstraint


def place_group(
    group,
    state,
    fp_sizes,
    constraints,
    board,
    component_heights=None,
    netlist=None,
    placed_positions=None,
):
    """Place a group of components onto the board using feasible-region placement.

    Parameters
    ----------
    group:
        GroupConstraint — name, refs, zone, stack, spacing, orientation.
    state:
        PlacementState — tracks occupied rectangles; updated in-place.
    fp_sizes:
        dict of {ref: (width_mm, height_mm)}.
    constraints:
        Constraints — used by resolve_region for module/zone lookups.
    board:
        BoardConfig — board dimensions.
    component_heights:
        Optional dict of {ref: height_mm} for clearance filtering.

    Returns
    -------
    list of (ref, cx, cy, rotation) tuples.

    Raises
    ------
    PlacementError
        When no valid position large enough to fit the group can be found.
    """
    if not group.refs:
        return []

    preferred = resolve_region(group.zone, state, constraints, board)
    rotations = _candidate_rotations(group.orientation)

    max_h = None
    if component_heights:
        max_h = max((component_heights.get(r, 5.0) for r in group.refs), default=None)

    cell_size = getattr(board, 'density_grid_cell_size', 5.0)
    exclusions = [
        {"x1": ez.x1, "y1": ez.y1, "x2": ez.x2, "y2": ez.y2}
        for ez in constraints.exclusions()
    ]

    best_result = None
    for rot in rotations:
        sizes = _rotated_sizes(group.refs, fp_sizes, rot)
        bbox_w, bbox_h = _group_bbox(group.refs, sizes, group.stack, group.spacing)

        pos = find_placement_position(
            state, w=bbox_w, h=bbox_h,
            cell_size=cell_size,
            exclusions=exclusions,
            zone_hint=preferred,
            component_height=max_h,
            netlist=netlist,
            refs=group.refs,
            placed_positions=placed_positions,
        )
        if pos is not None:
            best_result = (pos, rot, sizes)
            break

    if best_result is None:
        sizes_0 = _rotated_sizes(group.refs, fp_sizes, 0)
        bbox_w, bbox_h = _group_bbox(group.refs, sizes_0, group.stack, group.spacing)
        raise PlacementError(group.name, (bbox_w, bbox_h), [])

    pos, rot, sizes = best_result
    cx, cy = pos
    bbox_w, bbox_h = _group_bbox(group.refs, sizes, group.stack, group.spacing)
    rx, ry = cx - bbox_w / 2, cy - bbox_h / 2
    rw, rh = bbox_w, bbox_h
    positions = _stack_in_rect(group.refs, sizes, group.stack, group.spacing, rx, ry, rw, rh)

    result = []
    for ref, (cx, cy) in positions.items():
        w, h = sizes[ref]
        # Clamp to board bounds — no component should extend past edges
        cx = max(w / 2, min(state.board_w - w / 2, cx))
        cy = max(h / 2, min(state.board_h - h / 2, cy))
        state.place(ref, cx - w / 2, cy - h / 2, w, h)
        result.append((ref, cx, cy, rot))

    return result


def _candidate_rotations(orientation):
    """Return candidate rotation angles in priority order.

    "fixed"       → [0]
    "prefer_N"    → [N, ...others...]
    None          → [0, 90, 180, 270]
    """
    if orientation == "fixed":
        return [0]
    if orientation is not None and orientation.startswith("prefer_"):
        preferred = int(orientation.split("_")[1])
        return [preferred] + [r for r in [0, 90, 180, 270] if r != preferred]
    return [0, 90, 180, 270]


def _rotated_sizes(refs, fp_sizes, rotation):
    """Return {ref: (w, h)} with w/h swapped for 90° and 270° rotations."""
    result = {}
    for ref in refs:
        w, h = fp_sizes[ref]
        result[ref] = (h, w) if rotation in (90, 270) else (w, h)
    return result


def _group_bbox(refs, sizes, stack, spacing):
    """Return (total_w, total_h) of the axis-aligned group bounding box.

    Uses edge-to-edge spacing between consecutive components.
    """
    n = len(refs)
    if stack == "vertical":
        w = max(sizes[r][0] for r in refs)
        h = sum(sizes[r][1] for r in refs) + spacing * max(0, n - 1)
        return (w, h)
    else:
        w = sum(sizes[r][0] for r in refs) + spacing * max(0, n - 1)
        h = max(sizes[r][1] for r in refs)
        return (w, h)


def _stack_in_rect(refs, sizes, stack, spacing, rx, ry, rw, rh):
    """Compute center positions for each ref stacked inside a free rectangle.

    The group is centred within the rectangle.

    Returns
    -------
    dict of {ref: (cx, cy)}
    """
    n = len(refs)
    positions = {}

    if stack == "vertical":
        total_h = sum(sizes[r][1] for r in refs) + spacing * max(0, n - 1)
        start_y = ry + (rh - total_h) / 2
        cx = rx + rw / 2
        cur_y = start_y
        for i, ref in enumerate(refs):
            w, h = sizes[ref]
            positions[ref] = (cx, cur_y + h / 2)
            if i < n - 1:
                cur_y += h + spacing
    else:
        total_w = sum(sizes[r][0] for r in refs) + spacing * max(0, n - 1)
        start_x = rx + (rw - total_w) / 2
        cy = ry + rh / 2
        cur_x = start_x
        for i, ref in enumerate(refs):
            w, h = sizes[ref]
            positions[ref] = (cur_x + w / 2, cy)
            if i < n - 1:
                cur_x += w + spacing

    return positions
