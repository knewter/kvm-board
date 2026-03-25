"""Group placer — pack a list of components into a PlacementZone.

Supports vertical (top-to-bottom) and horizontal (left-to-right) stacking
with configurable spacing between component centers.
"""

from __future__ import annotations

from placer.zones import PlacementZone


def place_group(
    refs: list[str],
    zone: PlacementZone,
    fp_sizes: dict[str, tuple[float, float]],
    stack: str = "vertical",
    spacing: float = 4.0,
) -> dict[str, tuple[float, float]]:
    """Place components in a zone, stacking vertically or horizontally.

    Args:
        refs: list of reference designators in placement order.
        zone: PlacementZone to place into.
        fp_sizes: dict of {ref: (width_mm, height_mm)}.
        stack: "vertical" (top to bottom) or "horizontal" (left to right).
        spacing: mm between component centers.

    Returns:
        dict of {ref: (x, y)} center positions.

    Raises:
        ValueError if the group doesn't fit in the zone.
    """
    if not refs:
        return {}

    if stack == "vertical":
        return _place_vertical(refs, zone, fp_sizes, spacing)
    elif stack == "horizontal":
        return _place_horizontal(refs, zone, fp_sizes, spacing)
    else:
        raise ValueError(f"Unknown stack direction: {stack!r}. Use 'vertical' or 'horizontal'.")


def _place_vertical(
    refs: list[str],
    zone: PlacementZone,
    fp_sizes: dict[str, tuple[float, float]],
    spacing: float,
) -> dict[str, tuple[float, float]]:
    """Stack components top-to-bottom inside the zone."""
    # Total height: sum of each component's height, plus spacing gaps between them.
    # Spacing is between centers, so effective gap = spacing - (h_prev/2 + h_next/2).
    # Simpler: accumulate center positions using spacing as the inter-center distance,
    # starting offset by half the first component's height from the top start position.
    #
    # Total span from first center to last center:
    #   sum of heights / 2 for first + last components (half-extents at edges)
    #   + spacing * (n - 1) for inter-component gaps
    #   Actually: total height = h[0]/2 + spacing*(n-1) + h[-1]/2
    #   But to keep it symmetric around zone center we compute total extent:
    #   extent = sum(h[i] for i) + spacing * (n-1)  where this treats spacing as gap between edges
    #
    # The spec says "spacing between component centers", so we use spacing directly as
    # the center-to-center distance increment, which means:
    #   total_height = h[0]/2 + spacing * (n-1) + h[-1]/2
    #
    # For ValueError check we use: would any component bbox fall outside the zone?
    # Check total span: from first_top to last_bottom.
    heights = [fp_sizes[r][1] for r in refs]
    n = len(refs)

    if n == 1:
        total_span = heights[0]
    else:
        total_span = heights[0] / 2 + spacing * (n - 1) + heights[-1] / 2

    if total_span > zone.height:
        raise ValueError(
            f"Group does not fit in zone '{zone.name}': "
            f"required height {total_span:.2f}mm > zone height {zone.height:.2f}mm"
        )

    # Also verify widest component fits horizontally.
    max_width = max(fp_sizes[r][0] for r in refs)
    if max_width > zone.width:
        raise ValueError(
            f"Group does not fit in zone '{zone.name}': "
            f"widest component {max_width:.2f}mm > zone width {zone.width:.2f}mm"
        )

    # Starting y: center the entire span vertically around zone.center_y.
    if n == 1:
        start_y = zone.center_y
    else:
        start_y = zone.center_y - (heights[0] / 2 + spacing * (n - 1) + heights[-1] / 2) / 2 + heights[0] / 2

    positions: dict[str, tuple[float, float]] = {}
    current_y = start_y

    for i, ref in enumerate(refs):
        h = heights[i]
        x = zone.center_x
        y = current_y

        # Clamp to zone bounds (ensure center stays within zone).
        x = max(zone.x1, min(zone.x2, x))
        y = max(zone.y1, min(zone.y2, y))

        positions[ref] = (x, y)

        if i < n - 1:
            current_y += spacing

    return positions


def _place_horizontal(
    refs: list[str],
    zone: PlacementZone,
    fp_sizes: dict[str, tuple[float, float]],
    spacing: float,
) -> dict[str, tuple[float, float]]:
    """Stack components left-to-right inside the zone."""
    widths = [fp_sizes[r][0] for r in refs]
    n = len(refs)

    if n == 1:
        total_span = widths[0]
    else:
        total_span = widths[0] / 2 + spacing * (n - 1) + widths[-1] / 2

    if total_span > zone.width:
        raise ValueError(
            f"Group does not fit in zone '{zone.name}': "
            f"required width {total_span:.2f}mm > zone width {zone.width:.2f}mm"
        )

    # Also verify tallest component fits vertically.
    max_height = max(fp_sizes[r][1] for r in refs)
    if max_height > zone.height:
        raise ValueError(
            f"Group does not fit in zone '{zone.name}': "
            f"tallest component {max_height:.2f}mm > zone height {zone.height:.2f}mm"
        )

    # Starting x: center the span horizontally around zone.center_x.
    if n == 1:
        start_x = zone.center_x
    else:
        start_x = zone.center_x - (widths[0] / 2 + spacing * (n - 1) + widths[-1] / 2) / 2 + widths[0] / 2

    positions: dict[str, tuple[float, float]] = {}
    current_x = start_x

    for i, ref in enumerate(refs):
        w = widths[i]
        x = current_x
        y = zone.center_y

        # Clamp to zone bounds.
        x = max(zone.x1, min(zone.x2, x))
        y = max(zone.y1, min(zone.y2, y))

        positions[ref] = (x, y)

        if i < n - 1:
            current_x += spacing

    return positions
