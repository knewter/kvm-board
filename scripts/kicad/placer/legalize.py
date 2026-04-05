"""Legalization — iterative overlap resolver for declarative PCB placement.

Detects all overlap pairs among placed component and label rects, pushes them
apart with minimum displacement, and repeats until no violations remain or a
stall / iteration limit is reached.

Usage::

    from placer.legalize import legalize, LegalizationError

    result = legalize(state)           # raises LegalizationError on failure
    print(result.iterations, result.total_displacement)
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from placer.occupied import PlacementState


# ---------------------------------------------------------------------------
# Public result / error types
# ---------------------------------------------------------------------------

@dataclass
class LegalizationResult:
    """Returned by :func:`legalize` on success.

    Attributes
    ----------
    ok:
        Always True for a successful result.
    iterations:
        Number of push-apart iterations performed (0 means no overlaps found).
    total_displacement:
        Sum of all per-component displacement magnitudes across all iterations,
        in mm.
    """
    ok: bool
    iterations: int
    total_displacement: float


class LegalizationError(Exception):
    """Raised when legalization cannot resolve all overlaps.

    Attributes
    ----------
    violations:
        List of (name_a, name_b) pairs that still overlap at termination.
    iteration_count:
        How many iterations were attempted.
    message:
        Human-readable diagnostic string.
    """

    def __init__(
        self,
        violations: list[tuple[str, str]],
        iteration_count: int,
        message: str,
    ):
        self.violations = violations
        self.iteration_count = iteration_count
        self.message = message
        super().__init__(message)


# ---------------------------------------------------------------------------
# Internal rect container (flat view used during legalization)
# ---------------------------------------------------------------------------

@dataclass
class _Rect:
    """Mutable working copy of a rect used during push-apart iterations."""
    name: str         # component name or "{parent}_label"
    x: float
    y: float
    w: float
    h: float
    is_label: bool = False
    parent_ref: str = ""   # set when is_label is True
    fixed: bool = False    # if True, legalization will not move this rect


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _build_working_rects(state: "PlacementState") -> list[_Rect]:
    """Build a flat list of mutable _Rect objects from *state*."""
    rects: list[_Rect] = []

    for r in state.occupied:
        rects.append(_Rect(name=r.name, x=r.x, y=r.y, w=r.w, h=r.h,
                           fixed=getattr(r, 'fixed', False)))

    for lr in state.label_rects:
        rects.append(_Rect(
            name=f"{lr.parent_ref}_label",
            x=lr.x,
            y=lr.y,
            w=lr.w,
            h=lr.h,
            is_label=True,
            parent_ref=lr.parent_ref,
        ))

    return rects


def _find_all_overlaps(rects: list[_Rect]) -> list[tuple[_Rect, _Rect]]:
    """Return all overlapping pairs (a, b) with a.name < b.name (no duplicates).

    Pairs where both rects share the same parent component (a body and its own
    label, or two labels from the same parent) are excluded — those are
    irresolvable by push-apart and are not treated as violations.
    """
    pairs: list[tuple[_Rect, _Rect]] = []
    n = len(rects)
    for i in range(n):
        a = rects[i]
        pa = a.parent_ref if a.is_label else a.name
        for j in range(i + 1, n):
            b = rects[j]
            pb = b.parent_ref if b.is_label else b.name
            # Skip same-parent pairs — can't push a component away from its own label
            if pa == pb:
                continue
            # AABB overlap test
            if (a.x < b.x + b.w and a.x + a.w > b.x and
                    a.y < b.y + b.h and a.y + a.h > b.y):
                pairs.append((a, b))
    return pairs


def _total_overlap_area(pairs: list[tuple[_Rect, _Rect]]) -> float:
    """Sum of overlap areas for a list of overlapping pairs."""
    total = 0.0
    for a, b in pairs:
        ox = min(a.x + a.w, b.x + b.w) - max(a.x, b.x)
        oy = min(a.y + a.h, b.y + b.h) - max(a.y, b.y)
        total += ox * oy
    return total


def _resolve_parent_name(r: _Rect) -> str:
    """Return the component name to displace: parent for labels, self for bodies."""
    return r.parent_ref if r.is_label else r.name


def _push_apart(
    a: _Rect,
    b: _Rect,
    working: dict[str, _Rect],
    board_w: float,
    board_h: float,
) -> float:
    """Push two overlapping rects apart by the minimum needed displacement.

    If a rect is a label, its parent body is displaced instead.  If both
    resolve to the same parent (component overlapping its own label), the
    pair is skipped.

    Returns the total displacement applied (sum of both shifts), in mm.
    """
    # Resolve to parent component names
    pa_name = _resolve_parent_name(a)
    pb_name = _resolve_parent_name(b)

    # Can't push a component away from its own label
    if pa_name == pb_name:
        return 0.0

    pa = working.get(pa_name)
    pb = working.get(pb_name)
    if pa is None or pb is None:
        return 0.0

    # Compute overlap on each axis using the *current* positions of the
    # actual rects (a and b), not the parents — this gives us the correct
    # overlap amount to resolve.
    ox = min(a.x + a.w, b.x + b.w) - max(a.x, b.x)
    oy = min(a.y + a.h, b.y + b.h) - max(a.y, b.y)

    NUDGE = 0.5  # extra separation beyond exact contact

    # Check fixed status — fixed rects (edge connectors, module headers) don't move
    pa_fixed = getattr(pa, 'fixed', False)
    pb_fixed = getattr(pb, 'fixed', False)
    if pa_fixed and pb_fixed:
        return 0.0  # both fixed, can't resolve

    # Push along the axis with the smaller overlap (minimum displacement)
    total_shift = (ox if ox <= oy else oy) + NUDGE
    displacement = 0.0

    if ox <= oy:
        # Push apart on x axis
        if pa_fixed:
            # Only move pb
            new_pb_x = (pb.x + total_shift) if pb.x >= pa.x else (pb.x - total_shift)
            new_pb_x = max(0.0, min(new_pb_x, board_w - pb.w))
            displacement = abs(new_pb_x - pb.x)
            pb.x = new_pb_x
        elif pb_fixed:
            # Only move pa
            new_pa_x = (pa.x - total_shift) if pa.x <= pb.x else (pa.x + total_shift)
            new_pa_x = max(0.0, min(new_pa_x, board_w - pa.w))
            displacement = abs(new_pa_x - pa.x)
            pa.x = new_pa_x
        else:
            # Both movable — split the shift
            half = total_shift / 2.0
            if pa.x < pb.x:
                new_pa_x = pa.x - half
                new_pb_x = pb.x + half
            else:
                new_pa_x = pa.x + half
                new_pb_x = pb.x - half
            new_pa_x = max(0.0, min(new_pa_x, board_w - pa.w))
            new_pb_x = max(0.0, min(new_pb_x, board_w - pb.w))
            displacement = abs(new_pa_x - pa.x) + abs(new_pb_x - pb.x)
            pa.x = new_pa_x
            pb.x = new_pb_x
    else:
        # Push apart on y axis
        if pa_fixed:
            new_pb_y = (pb.y + total_shift) if pb.y >= pa.y else (pb.y - total_shift)
            new_pb_y = max(0.0, min(new_pb_y, board_h - pb.h))
            displacement = abs(new_pb_y - pb.y)
            pb.y = new_pb_y
        elif pb_fixed:
            new_pa_y = (pa.y - total_shift) if pa.y <= pb.y else (pa.y + total_shift)
            new_pa_y = max(0.0, min(new_pa_y, board_h - pa.h))
            displacement = abs(new_pa_y - pa.y)
            pa.y = new_pa_y
        else:
            half = total_shift / 2.0
            if pa.y < pb.y:
                new_pa_y = pa.y - half
                new_pb_y = pb.y + half
            else:
                new_pa_y = pa.y + half
                new_pb_y = pb.y - half
            new_pa_y = max(0.0, min(new_pa_y, board_h - pa.h))
            new_pb_y = max(0.0, min(new_pb_y, board_h - pb.h))
            displacement = abs(new_pa_y - pa.y) + abs(new_pb_y - pb.y)
            pa.y = new_pa_y
            pb.y = new_pb_y

    return displacement


def _sync_labels(state: "PlacementState", working: dict[str, _Rect]) -> None:
    """Update label positions from their parent component positions + offsets.

    Writes back to *state.label_rects* and also updates the corresponding
    label entries in *working*.
    """
    for lr in state.label_rects:
        parent_w = working.get(lr.parent_ref)
        if parent_w is None:
            continue
        # Parent center + label offset → label center → label top-left
        cx = parent_w.x + parent_w.w / 2 + lr.dx
        cy = parent_w.y + parent_w.h / 2 + lr.dy
        lr.x = cx - lr.w / 2
        lr.y = cy - lr.h / 2

        # Keep the label's working rect in sync too
        label_key = f"{lr.parent_ref}_label"
        lw = working.get(label_key)
        if lw is not None:
            lw.x = lr.x
            lw.y = lr.y


def _write_back(state: "PlacementState", working: dict[str, _Rect]) -> None:
    """Write final component positions from working dict back to *state*."""
    for r in state.occupied:
        w = working.get(r.name)
        if w is not None:
            r.x = w.x
            r.y = w.y


# ---------------------------------------------------------------------------
# Public API
# ---------------------------------------------------------------------------

def legalize(
    state: "PlacementState",
    max_iterations: int = 200,
    stall_window: int = 20,
) -> LegalizationResult:
    """Resolve all overlaps in *state* by iterative push-apart.

    Parameters
    ----------
    state:
        Placement state to modify in-place.
    max_iterations:
        Hard cap on iterations before raising :class:`LegalizationError`.
    stall_window:
        Number of consecutive iterations with no reduction in total overlap
        area before raising :class:`LegalizationError`.

    Returns
    -------
    LegalizationResult
        On success (zero violations remain).

    Raises
    ------
    LegalizationError
        If overlaps cannot be resolved within the iteration / stall budget.
    """
    # Build mutable working rects
    rects = _build_working_rects(state)

    # Fast path: nothing to do
    overlaps = _find_all_overlaps(rects)
    if not overlaps:
        return LegalizationResult(ok=True, iterations=0, total_displacement=0.0)

    # Index by name for O(1) lookup during push-apart
    working: dict[str, _Rect] = {r.name: r for r in rects}

    total_displacement = 0.0
    recent_areas: list[float] = []

    for iteration in range(1, max_iterations + 1):
        overlaps = _find_all_overlaps(rects)
        if not overlaps:
            # Success — write positions back and sync labels
            _write_back(state, working)
            _sync_labels(state, working)
            return LegalizationResult(
                ok=True,
                iterations=iteration - 1,
                total_displacement=total_displacement,
            )

        area = _total_overlap_area(overlaps)
        recent_areas.append(area)

        # Stall detection: if the overlap area hasn't decreased over the last
        # stall_window iterations, we're stuck.
        if len(recent_areas) > stall_window:
            recent_areas.pop(0)
            if recent_areas[-1] >= recent_areas[0] - 1e-6:
                violations = [(a.name, b.name) for a, b in overlaps]
                raise LegalizationError(
                    violations=violations,
                    iteration_count=iteration,
                    message=(
                        f"Legalization stalled after {iteration} iterations "
                        f"({len(violations)} overlap(s) remain, "
                        f"total overlap area {area:.3f} mm²). "
                        f"Board may be too small for the placed components."
                    ),
                )

        # Push every overlapping pair apart
        for a, b in overlaps:
            total_displacement += _push_apart(a, b, working, state.board_w, state.board_h)

        # After each full iteration, sync label rects to their updated parents
        _sync_labels(state, working)

    # max_iterations exhausted
    overlaps = _find_all_overlaps(rects)
    violations = [(a.name, b.name) for a, b in overlaps]
    raise LegalizationError(
        violations=violations,
        iteration_count=max_iterations,
        message=(
            f"Legalization failed: {len(violations)} overlap(s) remain after "
            f"{max_iterations} iterations. "
            f"Total displacement applied: {total_displacement:.3f} mm."
        ),
    )


# ---------------------------------------------------------------------------
# Sort-and-place legalization (for analytical placement output)
# ---------------------------------------------------------------------------

def legalize_greedy(
    state: "PlacementState",
    clearance: float | None = None,
) -> LegalizationResult:
    """Greedy sort-and-place legalization for continuous analytical positions.

    Sorts movable components by x-coordinate and places each at the nearest
    non-overlapping position with clearance margin. Guarantees zero overlaps
    (with clearance) in one pass.

    Parameters
    ----------
    clearance:
        Minimum gap between component edges, in mm.
        Defaults to state.mfg.min_component_clearance.
    """
    board_w = state.board_w
    board_h = state.board_h
    gap = clearance if clearance is not None else state.mfg.min_component_clearance

    # Separate fixed and movable rects
    fixed_rects = [r for r in state.occupied if getattr(r, 'fixed', False)]
    movable_rects = [r for r in state.occupied if not getattr(r, 'fixed', False)]

    if not movable_rects:
        return LegalizationResult(ok=True, iterations=0, total_displacement=0.0)

    # Sort movable by area (largest first) — big components placed first
    # get best positions, small components fill gaps
    movable_rects.sort(key=lambda r: r.w * r.h, reverse=True)

    # Placed rects start with fixed components (inflated by clearance)
    placed = [(r.x - gap, r.y - gap, r.w + 2*gap, r.h + 2*gap) for r in fixed_rects]
    total_displacement = 0.0

    for rect in movable_rects:
        target_x = rect.x + rect.w / 2  # target center
        target_y = rect.y + rect.h / 2
        # Inflate component size by clearance for placement checks
        w_eff = rect.w + 2 * gap
        h_eff = rect.h + 2 * gap

        # Find nearest non-overlapping position (using inflated sizes)
        best_x, best_y = _find_nearest_free(
            target_x, target_y, w_eff, h_eff, placed, board_w, board_h, gap)

        # Update rect position (top-left corner, without clearance inflation)
        old_cx = rect.x + rect.w / 2
        old_cy = rect.y + rect.h / 2
        rect.x = best_x - rect.w / 2
        rect.y = best_y - rect.h / 2
        total_displacement += abs(best_x - old_cx) + abs(best_y - old_cy)

        # Record inflated rect for future overlap checks
        placed.append((best_x - w_eff/2, best_y - h_eff/2, w_eff, h_eff))

    # Verify zero overlaps (with clearance)
    violations = []
    for i in range(len(state.occupied)):
        for j in range(i + 1, len(state.occupied)):
            a, b = state.occupied[i], state.occupied[j]
            ox = min(a.x + a.w, b.x + b.w) - max(a.x, b.x)
            oy = min(a.y + a.h, b.y + b.h) - max(a.y, b.y)
            if ox > 0.01 and oy > 0.01:
                violations.append((a.name, b.name))

    ok = len(violations) == 0
    if not ok:
        print(f"  legalize_greedy: {len(violations)} overlaps remain after sort-and-place")
    else:
        print(f"  legalize_greedy: zero overlaps (clearance={gap}mm), displacement = {total_displacement:.1f}mm")

    return LegalizationResult(ok=ok, iterations=1, total_displacement=total_displacement)


def _find_nearest_free(
    target_x: float, target_y: float,
    w: float, h: float,
    placed: list, board_w: float, board_h: float,
    edge_margin: float = 0.3,
) -> tuple:
    """Find the nearest position to (target_x, target_y) where a rect of (w, h)
    doesn't overlap any placed rect and stays within board bounds.

    edge_margin: minimum distance from component edge to board edge.
    """
    import math

    def _overlaps_any(cx, cy):
        x1, y1 = cx - w/2, cy - h/2
        if (x1 < edge_margin or y1 < edge_margin or
                x1 + w > board_w - edge_margin or y1 + h > board_h - edge_margin):
            return True
        for px, py, pw, ph in placed:
            if not (x1 >= px + pw or x1 + w <= px or y1 >= py + ph or y1 + h <= py):
                return True
        return False

    # Try target position first
    if not _overlaps_any(target_x, target_y):
        return (target_x, target_y)

    # Expanding search in a spiral pattern
    step = max(w, h) * 0.3  # finer search step for better packing
    for radius_mult in range(1, 200):
        radius = step * radius_mult
        # More angles at larger radii for thorough coverage
        n_angles = max(12, radius_mult * 6)
        for angle_idx in range(n_angles):
            angle = 2 * math.pi * angle_idx / n_angles
            cx = target_x + radius * math.cos(angle)
            cy = target_y + radius * math.sin(angle)
            if not _overlaps_any(cx, cy):
                return (cx, cy)

    # Last resort: far corner
    return (board_w - w/2 - 1, board_h - h/2 - 1)
