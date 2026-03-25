"""Placement verification — pad bounds and courtyard overlap checks."""


def check_pads_in_board(pads, board):
    """Check all pads are inside board outline.

    Args:
        pads: list of {"ref": str, "x": float, "y": float}
        board: {"width": float, "height": float}

    Returns:
        list of violation strings, empty if all OK
    """
    width = board["width"]
    height = board["height"]
    violations = []

    for pad in pads:
        ref = pad["ref"]
        x = pad["x"]
        y = pad["y"]

        if x < 0:
            overshoot = abs(x)
            violations.append(
                f"{ref} pad at ({x}, {y}) is {overshoot}mm outside left edge"
            )
        elif x > width:
            overshoot = x - width
            violations.append(
                f"{ref} pad at ({x}, {y}) is {overshoot}mm outside right edge"
            )

        if y < 0:
            overshoot = abs(y)
            violations.append(
                f"{ref} pad at ({x}, {y}) is {overshoot}mm outside top edge"
            )
        elif y > height:
            overshoot = y - height
            violations.append(
                f"{ref} pad at ({x}, {y}) is {overshoot}mm outside bottom edge"
            )

    return violations


def check_overlaps(placed):
    """Check for bounding box overlaps between placed components.

    Args:
        placed: list of {"ref": str, "x": float, "y": float, "w": float, "h": float}
                where x,y is center, w,h is size

    Returns:
        list of overlap descriptions, empty if no overlaps
    """
    overlaps = []

    for i in range(len(placed)):
        for j in range(i + 1, len(placed)):
            a = placed[i]
            b = placed[j]

            # Compute half-extents
            a_left   = a["x"] - a["w"] / 2
            a_right  = a["x"] + a["w"] / 2
            a_top    = a["y"] - a["h"] / 2
            a_bottom = a["y"] + a["h"] / 2

            b_left   = b["x"] - b["w"] / 2
            b_right  = b["x"] + b["w"] / 2
            b_top    = b["y"] - b["h"] / 2
            b_bottom = b["y"] + b["h"] / 2

            # Overlap in each axis (positive means overlap)
            overlap_x = min(a_right, b_right) - max(a_left, b_left)
            overlap_y = min(a_bottom, b_bottom) - max(a_top, b_top)

            if overlap_x > 0 and overlap_y > 0:
                overlaps.append(
                    f"{a['ref']} and {b['ref']} overlap by "
                    f"{overlap_x:.1f}mm x {overlap_y:.1f}mm"
                )

    return overlaps


def verify_placement(pads, placed, board):
    """Run all placement checks and return a summary.

    Args:
        pads:    list of {"ref": str, "x": float, "y": float}
        placed:  list of {"ref": str, "x": float, "y": float, "w": float, "h": float}
        board:   {"width": float, "height": float}

    Returns:
        {
            "pad_violations": list[str],
            "overlaps":       list[str],
            "ok":             bool,   # True if no violations
        }
    """
    pad_violations = check_pads_in_board(pads, board)
    overlaps = check_overlaps(placed)
    return {
        "pad_violations": pad_violations,
        "overlaps": overlaps,
        "ok": len(pad_violations) == 0 and len(overlaps) == 0,
    }
