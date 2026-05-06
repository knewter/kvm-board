"""USGC silkscreen generator — engineering cartouche + connector labels.

Produces layout dicts (positions, sizes, text) for:
  - Engineering cartouche (title block) in the bottom-right clear zone
  - Connector labels near each edge connector
  - Back silkscreen: board name, URL, OPEN HARDWARE tag

All positions are computed from zone bounds — nothing is hardcoded.
Aesthetic follows docs/design-aesthetic.md (JetBrains Mono, uppercase tracked
labels, engineering document style with ruled lines).

Coordinate system: board origin top-left, X right, Y down (KiCad convention).
"""

from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from constraints import Constraints

# ---------------------------------------------------------------------------
# Internal constants
# ---------------------------------------------------------------------------

# Cartouche outer border line width (mm)
_BORDER_WIDTH = 0.2

# Cartouche inner divider line width (mm)
_DIVIDER_WIDTH = 0.15

# Inset from clear_zone boundary to cartouche outer border (mm)
_ZONE_INSET = 0.5

# Proportional row heights within the cartouche body
# Row 0: title row  (board name, large)
# Row 1: description row (description + URL)
# Row 2: bottom row (REV | DATE, split by vertical divider)
_ROW_HEIGHTS = (0.40, 0.32, 0.28)  # must sum to 1.0

# Horizontal split for the bottom row: left fraction goes to REV cell
_BOTTOM_SPLIT = 0.45

# Label offset from connector centre (mm) — how far the silk label sits away
# from the connector on the "outside" of the board
_LABEL_OFFSET = 3.5

# Back silkscreen: spacing between successive text lines (mm)
_BACK_LINE_SPACING = 4.0

# Font sizes
_TITLE_SIZE = 3.0
_BODY_SIZE = 0.8
_LABEL_SIZE = 0.8
_VALUE_SIZE = 1.0

_COMPACT_TITLE_SIZE = 1.8
_COMPACT_BODY_SIZE = 0.8
_COMPACT_LABEL_SIZE = 0.8
_COMPACT_VALUE_SIZE = 0.8
_COMPACT_MIN_SCALE = 1.0
_TEXT_WIDTH_FACTOR = 0.62
_TEXT_PAD_X = 1.0
_TEXT_PAD_Y = 0.35


# ---------------------------------------------------------------------------
# Public API
# ---------------------------------------------------------------------------

def compute_cartouche(theme: dict, clear_zone: dict) -> dict:
    """Compute USGC engineering cartouche layout within *clear_zone*.

    Parameters
    ----------
    theme:
        Theme dict from BoardConfig, containing at minimum:
        ``name``, ``rev``, ``date``, ``url``.
    clear_zone:
        Dict with ``x1``, ``y1``, ``x2``, ``y2`` defining available space.

    Returns
    -------
    dict with keys:
        ``box``   — outer border rect (x1/y1/x2/y2)
        ``lines`` — list of line dicts (x1/y1/x2/y2/width)
        ``texts`` — list of text dicts (text/x/y/size[/bold])
    """
    # Cartouche outer border, inset from the clear zone
    bx1 = clear_zone["x1"] + _ZONE_INSET
    by1 = clear_zone["y1"] + _ZONE_INSET
    bx2 = clear_zone["x2"] - _ZONE_INSET
    by2 = clear_zone["y2"] - _ZONE_INSET

    box_w = bx2 - bx1
    box_h = by2 - by1

    # Row boundaries (absolute Y)
    row0_h = box_h * _ROW_HEIGHTS[0]
    row1_h = box_h * _ROW_HEIGHTS[1]
    row2_h = box_h * _ROW_HEIGHTS[2]

    row0_y1 = by1
    row0_y2 = by1 + row0_h
    row1_y1 = row0_y2
    row1_y2 = row1_y1 + row1_h
    row2_y1 = row1_y2
    row2_y2 = by2  # use the actual border bottom for precision

    # Bottom row split: left cell = REV, right cell = DATE
    split_x = bx1 + box_w * _BOTTOM_SPLIT

    # ------------------------------------------------------------------
    # Lines
    # ------------------------------------------------------------------
    lines: list[dict] = []

    def _line(x1: float, y1: float, x2: float, y2: float, width: float) -> dict:
        return {"x1": x1, "y1": y1, "x2": x2, "y2": y2, "width": width}

    # Outer border (4 edges)
    lines.append(_line(bx1, by1, bx2, by1, _BORDER_WIDTH))  # top
    lines.append(_line(bx1, by2, bx2, by2, _BORDER_WIDTH))  # bottom
    lines.append(_line(bx1, by1, bx1, by2, _BORDER_WIDTH))  # left
    lines.append(_line(bx2, by1, bx2, by2, _BORDER_WIDTH))  # right

    # Horizontal divider between title row and description row
    lines.append(_line(bx1, row0_y2, bx2, row0_y2, _DIVIDER_WIDTH))

    # Horizontal divider between description row and bottom row
    lines.append(_line(bx1, row1_y2, bx2, row1_y2, _DIVIDER_WIDTH))

    # Vertical divider in bottom row (REV | DATE)
    lines.append(_line(split_x, row2_y1, split_x, row2_y2, _DIVIDER_WIDTH))

    # ------------------------------------------------------------------
    # Texts
    # ------------------------------------------------------------------
    texts: list[dict] = []

    def _text(text: str, x: float, y: float, size: float, bold: bool = False,
              h_align: str = "center", v_align: str = "center") -> dict:
        item: dict = {"text": text, "x": x, "y": y, "size": size,
                      "h_align": h_align, "v_align": v_align}
        if bold:
            item["bold"] = True
        return item

    cx = (bx1 + bx2) / 2.0

    # Row 0 — board name, large, bold, centred
    title_y = (row0_y1 + row0_y2) / 2.0
    texts.append(_text(theme["name"], cx, title_y, _TITLE_SIZE, bold=True))

    # Row 1 — description left-aligned, URL right-aligned
    desc_y = (row1_y1 + row1_y2) / 2.0
    subtitle = theme.get("subtitle", theme.get("description", ""))
    if subtitle:
        texts.append(_text(subtitle.upper(), bx1 + 1.0, desc_y, _BODY_SIZE, h_align="left"))
    texts.append(_text(theme["url"], bx2 - 1.0, desc_y, _BODY_SIZE, h_align="right"))

    # Row 2 — left cell: REV label + value; right cell: DATE label + value
    rev_cell_cx = (bx1 + split_x) / 2.0
    rev_label_y = row2_y1 + row2_h * 0.30
    rev_value_y = row2_y1 + row2_h * 0.72
    texts.append(_text("REV", rev_cell_cx, rev_label_y, _LABEL_SIZE))
    texts.append(_text(theme["rev"], rev_cell_cx, rev_value_y, _VALUE_SIZE, bold=True))

    # DATE cell (x: split_x .. bx2)
    date_cell_cx = (split_x + bx2) / 2.0
    date_label_y = row2_y1 + row2_h * 0.30
    date_value_y = row2_y1 + row2_h * 0.72
    texts.append(_text("DATE", date_cell_cx, date_label_y, _LABEL_SIZE))
    texts.append(_text(theme["date"], date_cell_cx, date_value_y, _VALUE_SIZE, bold=True))

    return {"box": {"x1": bx1, "y1": by1, "x2": bx2, "y2": by2}, "lines": lines, "texts": texts}


def compute_compact_cartouche(
    theme: dict,
    board_width: float,
    board_height: float,
    corner: str = "br",
    margin: float = 1.0,
) -> dict:
    """Compute the smallest practical cartouche that still fits its text.

    The title block remains data-driven: long board names, URLs, revisions, or
    dates grow the box; tight boards shrink the font down to a readable floor.
    """

    def text_w(text: str, size: float) -> float:
        return len(str(text)) * size * _TEXT_WIDTH_FACTOR

    name = str(theme.get("name", "Board"))
    subtitle = str(theme.get("subtitle", theme.get("description", ""))).upper()
    url = str(theme.get("url", ""))
    rev = str(theme.get("rev", ""))
    date = str(theme.get("date", ""))

    max_w = max(8.0, board_width - 2.0 * margin)
    max_h = max(6.0, board_height - 2.0 * margin)
    scale = 1.0
    while True:
        title_size = _COMPACT_TITLE_SIZE * scale
        body_size = _COMPACT_BODY_SIZE * scale
        label_size = _COMPACT_LABEL_SIZE * scale
        value_size = _COMPACT_VALUE_SIZE * scale

        title_w = text_w(name, title_size) + 2.0 * _TEXT_PAD_X
        desc_w = (
            text_w(subtitle, body_size)
            + text_w(url, body_size)
            + 3.0 * _TEXT_PAD_X
        )
        rev_cell_w = max(text_w("REV", label_size), text_w(rev, value_size)) + 2.0 * _TEXT_PAD_X
        date_cell_w = max(text_w("DATE", label_size), text_w(date, value_size)) + 2.0 * _TEXT_PAD_X
        bottom_w = max(
            rev_cell_w / _BOTTOM_SPLIT,
            date_cell_w / (1.0 - _BOTTOM_SPLIT),
        )

        title_h = title_size * 1.35 + 2.0 * _TEXT_PAD_Y
        desc_h = body_size * 1.35 + 2.0 * _TEXT_PAD_Y
        bottom_h = (label_size + value_size) * 1.15 + 2.0 * _TEXT_PAD_Y
        body_h = max(
            title_h / _ROW_HEIGHTS[0],
            desc_h / _ROW_HEIGHTS[1],
            bottom_h / _ROW_HEIGHTS[2],
        )

        cart_w = min(max_w, max(title_w, desc_w, bottom_w) + 2.0 * _ZONE_INSET)
        cart_h = min(max_h, body_h + 2.0 * _ZONE_INSET)

        if (cart_w < max_w - 1e-9 and cart_h < max_h - 1e-9) or scale <= _COMPACT_MIN_SCALE:
            break
        scale *= 0.9

    if corner == "br":
        zone = {
            "x1": board_width - cart_w - margin,
            "y1": board_height - cart_h - margin,
            "x2": board_width - margin,
            "y2": board_height - margin,
        }
    elif corner == "bl":
        zone = {"x1": margin, "y1": board_height - cart_h - margin, "x2": margin + cart_w, "y2": board_height - margin}
    elif corner == "tr":
        zone = {"x1": board_width - cart_w - margin, "y1": margin, "x2": board_width - margin, "y2": margin + cart_h}
    else:
        zone = {"x1": margin, "y1": margin, "x2": margin + cart_w, "y2": margin + cart_h}

    cart = compute_cartouche(theme, zone)
    for item in cart["texts"]:
        text = item["text"]
        if text == name:
            item["size"] = round(_COMPACT_TITLE_SIZE * scale, 4)
        elif text in {"REV", "DATE"}:
            item["size"] = round(_COMPACT_LABEL_SIZE * scale, 4)
        elif text in {rev, date}:
            item["size"] = round(_COMPACT_VALUE_SIZE * scale, 4)
        else:
            item["size"] = round(_COMPACT_BODY_SIZE * scale, 4)
    for line in cart["lines"]:
        line["width"] = round(max(0.08, line["width"] * max(0.65, scale)), 4)
    cart["compact"] = {
        "scale": round(scale, 4),
        "width": round(cart["box"]["x2"] - cart["box"]["x1"], 4),
        "height": round(cart["box"]["y2"] - cart["box"]["y1"], 4),
    }
    return cart


def compute_labels(
    constraints: "Constraints",
    placed_positions: dict[str, tuple[float, float]],
    occupied_rects: list[tuple[float, float, float, float]] | None = None,
    board_width: float = 120.0,
    board_height: float = 92.0,
) -> list[dict]:
    """Generate silkscreen connector labels with collision avoidance.

    Parameters
    ----------
    constraints:
        Placement constraints; only EdgeConstraints with non-empty labels are
        processed.
    placed_positions:
        Dict of ``{ref: (x, y)}`` for each placed component.
    occupied_rects:
        List of (x, y, w, h) rects to avoid overlapping (component bodies,
        other labels, etc.). If None, no collision checking is done.
    board_width, board_height:
        Board dimensions for clamping labels inside the board.

    Returns
    -------
    list[dict]
        Each item: ``{"text": ..., "x": ..., "y": ..., "size": ..., "ref": ...}``
    """
    import math as _math

    labels: list[dict] = []
    placed_label_rects: list[tuple[float, float, float, float]] = []

    def _overlaps_any(lx, ly, lw, lh):
        """Check if a label rect overlaps any occupied rect or placed label."""
        for rx, ry, rw, rh in (occupied_rects or []):
            if not (lx + lw < rx or lx > rx + rw or ly + lh < ry or ly > ry + rh):
                return True
        for rx, ry, rw, rh in placed_label_rects:
            if not (lx + lw < rx or lx > rx + rw or ly + lh < ry or ly > ry + rh):
                return True
        return False

    for ec in constraints.edges():
        if not ec.label:
            continue
        if ec.ref not in placed_positions:
            continue

        cx, cy = placed_positions[ec.ref]
        # Estimate label size (chars * font_size * 0.6 width factor)
        lw = len(ec.label) * _BODY_SIZE * 0.6
        lh = _BODY_SIZE * 1.5

        # Primary offset direction based on edge
        offsets = {
            "top":    (0, _LABEL_OFFSET),
            "bottom": (0, -_LABEL_OFFSET),
            "left":   (_LABEL_OFFSET, 0),
            "right":  (-_LABEL_OFFSET, 0),
        }
        dx, dy = offsets.get(ec.side, (0, _LABEL_OFFSET))

        # Try primary position, then radial sweep if it overlaps
        best_pos = None
        best_dist = float('inf')

        candidates = [(cx + dx, cy + dy)]
        # Add radial candidates if collision checking is enabled
        if occupied_rects is not None:
            for dist_mult in [1.0, 1.5, 2.0, 3.0]:
                for angle_deg in range(0, 360, 30):
                    angle = _math.radians(angle_deg)
                    r = _LABEL_OFFSET * dist_mult
                    candidates.append((cx + r * _math.cos(angle), cy + r * _math.sin(angle)))

        for lx, ly in candidates:
            # Clamp to board
            lx = max(lw / 2, min(board_width - lw / 2, lx))
            ly = max(lh / 2, min(board_height - lh / 2, ly))

            rect_x = lx - lw / 2
            rect_y = ly - lh / 2

            if occupied_rects is not None and _overlaps_any(rect_x, rect_y, lw, lh):
                continue

            dist = ((lx - cx) ** 2 + (ly - cy) ** 2) ** 0.5
            if dist < best_dist:
                best_dist = dist
                best_pos = (lx, ly, lw, lh)

        if best_pos:
            lx, ly, lw, lh = best_pos
            labels.append({"text": ec.label, "x": lx, "y": ly, "size": _BODY_SIZE, "ref": ec.ref})
            placed_label_rects.append((lx - lw / 2, ly - lh / 2, lw, lh))
        else:
            # Fallback: place at primary offset even if it overlaps
            lx = cx + dx
            ly = cy + dy
            labels.append({"text": ec.label, "x": lx, "y": ly, "size": _BODY_SIZE, "ref": ec.ref})

    return labels


def compute_back_silkscreen(theme: dict, board_width: float, board_height: float) -> list[dict]:
    """Compute text items for the PCB back silkscreen.

    Items are centred horizontally on the board and distributed vertically
    around the board centre, following the order in ``theme["back_text"]``.

    Parameters
    ----------
    theme:
        Theme dict from BoardConfig.  Uses ``back_text`` list and ``name``.
    board_width:
        PCB width in mm.
    board_height:
        PCB height in mm.

    Returns
    -------
    list[dict]
        Each item: ``{"text": ..., "x": ..., "y": ..., "size": ..., "bold": True/omitted, "layer": "back"}``
    """
    back_texts: list[str] = theme.get("back_text", [theme["name"]])
    board_name = theme["name"]
    cx = board_width / 2.0

    # Sizes for each line
    def _size_for(text: str) -> float:
        if text == board_name:
            return 2.0
        if text == theme.get("url", ""):
            return 1.0
        return 0.8

    total_h = (len(back_texts) - 1) * _BACK_LINE_SPACING
    start_y = board_height / 2.0 - total_h / 2.0

    items: list[dict] = []
    for i, text in enumerate(back_texts):
        y = start_y + i * _BACK_LINE_SPACING
        size = _size_for(text)
        item: dict = {"text": text, "x": cx, "y": y, "size": size, "layer": "back"}
        if text == board_name:
            item["bold"] = True
        items.append(item)

    return items
