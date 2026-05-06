#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = []
# ///
"""Measure how tightly generated PCB content fits inside Edge.Cuts.

The report is geometry-only: it measures current placement, tracks, and vias
without running KiCad. This is useful for board shrink loops because it shows
whether the current layout can be cropped or whether the placer/router must
repack to make progress.
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path


Point = tuple[float, float]
BBox = tuple[float, float, float, float]


@dataclass(frozen=True)
class FootprintExtent:
    ref: str
    bbox: BBox
    at: tuple[float, float, float]


def _bbox(points: list[Point]) -> BBox | None:
    if not points:
        return None
    return (
        min(x for x, _ in points),
        min(y for _, y in points),
        max(x for x, _ in points),
        max(y for _, y in points),
    )


def _merge(a: BBox | None, b: BBox | None) -> BBox | None:
    if a is None:
        return b
    if b is None:
        return a
    return (min(a[0], b[0]), min(a[1], b[1]), max(a[2], b[2]), max(a[3], b[3]))


def _grow(box: BBox | None, amount: float) -> BBox | None:
    if box is None:
        return None
    return (box[0] - amount, box[1] - amount, box[2] + amount, box[3] + amount)


def _rotate(x: float, y: float, degrees: float) -> Point:
    radians = math.radians(degrees)
    return (
        x * math.cos(radians) - y * math.sin(radians),
        x * math.sin(radians) + y * math.cos(radians),
    )


def _rect_points(cx: float, cy: float, width: float, height: float, degrees: float) -> list[Point]:
    points = []
    for dx in (-width / 2.0, width / 2.0):
        for dy in (-height / 2.0, height / 2.0):
            rx, ry = _rotate(dx, dy, degrees)
            points.append((cx + rx, cy + ry))
    return points


def _fmt_box(box: BBox | None) -> dict[str, float] | None:
    if box is None:
        return None
    return {
        "x1": round(box[0], 4),
        "y1": round(box[1], 4),
        "x2": round(box[2], 4),
        "y2": round(box[3], 4),
        "width": round(box[2] - box[0], 4),
        "height": round(box[3] - box[1], 4),
    }


def _margins(inner: BBox | None, outer: BBox | None) -> dict[str, float] | None:
    if inner is None or outer is None:
        return None
    return {
        "left": round(inner[0] - outer[0], 4),
        "top": round(inner[1] - outer[1], 4),
        "right": round(outer[2] - inner[2], 4),
        "bottom": round(outer[3] - inner[3], 4),
    }


def edge_bbox(content: str) -> BBox | None:
    """Edge.Cuts board outline bbox via sexpr (delegates to add_cartouche)."""
    from add_cartouche import board_extents
    try:
        x_min, x_max, y_min, y_max = board_extents(content)
    except SystemExit:
        return None
    if (x_min, x_max, y_min, y_max) == (0.0, 100.0, 0.0, 100.0):
        return None
    return (x_min, y_min, x_max, y_max)


def footprint_extents(content: str) -> list[FootprintExtent]:
    """Per-footprint absolute (board-coord) bbox, walking the sexpr tree.

    Each footprint's at + pad/fp geometry is read structurally rather
    than via order-dependent regex. Corrects the prior `(at ...)`
    regex's "first wins" trap when a property's nested at appears
    before the footprint's own placement.
    """
    from sexpr import Symbol, parse as parse_sexpr_typed

    try:
        tree = parse_sexpr_typed(content)
    except ValueError:
        return []
    if not isinstance(tree, list):
        return []

    def _flt(node):
        try:
            return float(node.name) if isinstance(node, Symbol) else float(node)
        except (ValueError, AttributeError):
            return None

    def _xy(a, b):
        ax, bx = _flt(a), _flt(b)
        return (ax, bx) if ax is not None and bx is not None else None

    footprints: list[FootprintExtent] = []
    for fp_node in tree[1:]:
        if not (isinstance(fp_node, list) and fp_node
                and isinstance(fp_node[0], Symbol) and fp_node[0].name == "footprint"):
            continue

        fp_x = fp_y = fp_rot = 0.0
        has_at = False
        ref = ""
        points: list[Point] = []

        for child in fp_node[2:]:
            if not isinstance(child, list) or not child:
                continue
            tag = child[0]
            if not isinstance(tag, Symbol):
                continue
            if tag.name == "at" and len(child) >= 3:
                pt = _xy(child[1], child[2])
                if pt:
                    fp_x, fp_y = pt
                    has_at = True
                if len(child) >= 4:
                    r = _flt(child[3])
                    if r is not None:
                        fp_rot = r
            elif tag.name == "property" and len(child) >= 3:
                if (isinstance(child[1], str) and child[1] == "Reference"
                        and isinstance(child[2], str)):
                    ref = child[2]
            elif tag.name == "pad":
                if len(child) < 4:
                    continue
                pad_at = pad_size = None
                local_rot = 0.0
                for c in child[4:]:
                    if not isinstance(c, list) or not c:
                        continue
                    ct = c[0]
                    if not isinstance(ct, Symbol):
                        continue
                    if ct.name == "at" and len(c) >= 3 and pad_at is None:
                        pad_at = _xy(c[1], c[2])
                        if len(c) >= 4:
                            r = _flt(c[3])
                            if r is not None:
                                local_rot = r
                    elif ct.name == "size" and len(c) >= 3 and pad_size is None:
                        pad_size = _xy(c[1], c[2])
                if pad_at is None or pad_size is None:
                    continue
                lx, ly = pad_at
                width, height = pad_size
                ox, oy = _rotate(lx, ly, fp_rot)
                for px, py in _rect_points(0.0, 0.0, width, height, fp_rot + local_rot):
                    points.append((fp_x + ox + px, fp_y + oy + py))
            elif tag.name in ("fp_line", "fp_rect"):
                start_pt = end_pt = None
                for c in child[1:]:
                    if not isinstance(c, list) or not c:
                        continue
                    ct = c[0]
                    if not isinstance(ct, Symbol):
                        continue
                    if ct.name == "start" and len(c) >= 3:
                        start_pt = _xy(c[1], c[2])
                    elif ct.name == "end" and len(c) >= 3:
                        end_pt = _xy(c[1], c[2])
                if start_pt and end_pt:
                    if tag.name == "fp_line":
                        for lx, ly in (start_pt, end_pt):
                            ox, oy = _rotate(lx, ly, fp_rot)
                            points.append((fp_x + ox, fp_y + oy))
                    else:  # fp_rect
                        x1, y1 = start_pt
                        x2, y2 = end_pt
                        for lx in (x1, x2):
                            for ly in (y1, y2):
                                ox, oy = _rotate(lx, ly, fp_rot)
                                points.append((fp_x + ox, fp_y + oy))
            elif tag.name == "fp_circle":
                center_pt = end_pt = None
                for c in child[1:]:
                    if not isinstance(c, list) or not c:
                        continue
                    ct = c[0]
                    if not isinstance(ct, Symbol):
                        continue
                    if ct.name == "center" and len(c) >= 3:
                        center_pt = _xy(c[1], c[2])
                    elif ct.name == "end" and len(c) >= 3:
                        end_pt = _xy(c[1], c[2])
                if center_pt and end_pt:
                    cx, cy = center_pt
                    ex, ey = end_pt
                    radius = math.hypot(ex - cx, ey - cy)
                    for lx, ly in ((cx - radius, cy - radius),
                                    (cx + radius, cy + radius)):
                        ox, oy = _rotate(lx, ly, fp_rot)
                        points.append((fp_x + ox, fp_y + oy))

        if not has_at or not ref:
            continue
        box = _bbox(points)
        if box is not None:
            footprints.append(FootprintExtent(ref, box, (fp_x, fp_y, fp_rot)))

    return footprints


def route_bbox(content: str) -> BBox | None:
    """Track + via bbox via sexpr tree walk."""
    from sexpr import Symbol, parse as parse_sexpr_typed

    try:
        tree = parse_sexpr_typed(content)
    except ValueError:
        return None
    if not isinstance(tree, list):
        return None

    def _flt(node):
        try:
            return float(node.name) if isinstance(node, Symbol) else float(node)
        except (ValueError, AttributeError):
            return None

    def _xy(a, b):
        ax, bx = _flt(a), _flt(b)
        return (ax, bx) if ax is not None and bx is not None else None

    box: BBox | None = None
    for node in tree[1:]:
        if not isinstance(node, list) or not node:
            continue
        head = node[0]
        if not isinstance(head, Symbol):
            continue
        if head.name == "segment":
            start_pt = end_pt = None
            width = 0.0
            for child in node[1:]:
                if not isinstance(child, list) or not child:
                    continue
                tag = child[0]
                if not isinstance(tag, Symbol):
                    continue
                if tag.name == "start" and len(child) >= 3:
                    start_pt = _xy(child[1], child[2])
                elif tag.name == "end" and len(child) >= 3:
                    end_pt = _xy(child[1], child[2])
                elif tag.name == "width" and len(child) >= 2:
                    w = _flt(child[1])
                    if w is not None:
                        width = w
            if start_pt and end_pt:
                seg_box = _grow(_bbox([start_pt, end_pt]), width / 2.0)
                box = _merge(box, seg_box)
        elif head.name == "via":
            via_at = None
            via_size = 0.5
            for child in node[1:]:
                if not isinstance(child, list) or not child:
                    continue
                tag = child[0]
                if not isinstance(tag, Symbol):
                    continue
                if tag.name == "at" and len(child) >= 3:
                    via_at = _xy(child[1], child[2])
                elif tag.name == "size" and len(child) >= 2:
                    s = _flt(child[1])
                    if s is not None:
                        via_size = s
            if via_at:
                x, y = via_at
                radius = via_size / 2.0
                box = _merge(box, (x - radius, y - radius, x + radius, y + radius))
    return box


def graphics_bbox(content: str) -> BBox | None:
    """Board-level non-Edge.Cuts drawing bbox, including the cartouche."""
    from sexpr import Symbol, parse as parse_sexpr_typed

    try:
        tree = parse_sexpr_typed(content)
    except ValueError:
        return None
    if not isinstance(tree, list):
        return None

    def _flt(node):
        try:
            return float(node.name) if isinstance(node, Symbol) else float(node)
        except (ValueError, AttributeError):
            return None

    def _xy(a, b):
        ax, bx = _flt(a), _flt(b)
        return (ax, bx) if ax is not None and bx is not None else None

    def _layer_is_edge(node: list) -> bool:
        for child in node[1:]:
            if (
                isinstance(child, list)
                and len(child) >= 2
                and isinstance(child[0], Symbol)
                and child[0].name == "layer"
                and child[1] == "Edge.Cuts"
            ):
                return True
        return False

    box: BBox | None = None
    for node in tree[1:]:
        if not isinstance(node, list) or not node:
            continue
        head = node[0]
        if not isinstance(head, Symbol) or not head.name.startswith("gr_"):
            continue
        if _layer_is_edge(node):
            continue

        points: list[Point] = []
        width = 0.0
        text_size: tuple[float, float] | None = None
        for child in node[1:]:
            if not isinstance(child, list) or not child:
                continue
            tag = child[0]
            if not isinstance(tag, Symbol):
                continue
            if tag.name in {"at", "start", "end", "center", "mid"} and len(child) >= 3:
                pt = _xy(child[1], child[2])
                if pt:
                    points.append(pt)
            elif tag.name == "stroke":
                for stroke_child in child[1:]:
                    if (
                        isinstance(stroke_child, list)
                        and len(stroke_child) >= 2
                        and isinstance(stroke_child[0], Symbol)
                        and stroke_child[0].name == "width"
                    ):
                        w = _flt(stroke_child[1])
                        if w is not None:
                            width = w
            elif tag.name == "effects":
                for effect_child in child[1:]:
                    if (
                        isinstance(effect_child, list)
                        and len(effect_child) >= 3
                        and isinstance(effect_child[0], Symbol)
                        and effect_child[0].name == "font"
                    ):
                        for font_child in effect_child[1:]:
                            if (
                                isinstance(font_child, list)
                                and len(font_child) >= 3
                                and isinstance(font_child[0], Symbol)
                                and font_child[0].name == "size"
                            ):
                                size = _xy(font_child[1], font_child[2])
                                if size:
                                    text_size = size

        node_box = _grow(_bbox(points), width / 2.0)
        if head.name == "gr_text" and points and text_size:
            x, y = points[0]
            sx, sy = text_size
            node_box = _merge(node_box, (x - sx, y - sy, x + sx, y + sy))
        box = _merge(box, node_box)
    return box


def _count_top_level(content: str, tag_name: str) -> int:
    """Count top-level (`<tag_name>` …) blocks in a sexpr file."""
    from sexpr import Symbol, parse as parse_sexpr_typed
    try:
        tree = parse_sexpr_typed(content)
    except ValueError:
        return 0
    if not isinstance(tree, list):
        return 0
    n = 0
    for child in tree[1:]:
        if (isinstance(child, list) and child
                and isinstance(child[0], Symbol) and child[0].name == tag_name):
            n += 1
    return n


def measure(pcb_path: Path, crop_margin: float) -> dict:
    content = pcb_path.read_text()
    board = edge_bbox(content)
    footprints = footprint_extents(content)
    fp_box: BBox | None = None
    for fp in footprints:
        fp_box = _merge(fp_box, fp.bbox)
    rt_box = route_bbox(content)
    gr_box = graphics_bbox(content)
    occupied = _merge(_merge(fp_box, rt_box), gr_box)
    crop = _grow(occupied, crop_margin)

    def edge_refs(which: str) -> list[dict]:
        if not footprints:
            return []
        key = {
            "left": lambda fp: fp.bbox[0],
            "top": lambda fp: fp.bbox[1],
            "right": lambda fp: -fp.bbox[2],
            "bottom": lambda fp: -fp.bbox[3],
        }[which]
        return [
            {
                "ref": fp.ref,
                "bbox": _fmt_box(fp.bbox),
                "at": [round(v, 4) for v in fp.at],
            }
            for fp in sorted(footprints, key=key)[:8]
        ]

    return {
        "pcb": str(pcb_path),
        "board": _fmt_box(board),
        "footprints": _fmt_box(fp_box),
        "routes": _fmt_box(rt_box),
        "graphics": _fmt_box(gr_box),
        "occupied": _fmt_box(occupied),
        "margins": {
            "footprints": _margins(fp_box, board),
            "routes": _margins(rt_box, board),
            "graphics": _margins(gr_box, board),
            "occupied": _margins(occupied, board),
        },
        "crop_with_margin": _fmt_box(crop),
        "edge_refs": {
            "left": edge_refs("left"),
            "top": edge_refs("top"),
            "right": edge_refs("right"),
            "bottom": edge_refs("bottom"),
        },
        "counts": {
            "footprints": len(footprints),
            "segments": _count_top_level(content, "segment"),
            "vias": _count_top_level(content, "via"),
        },
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pcb", type=Path)
    parser.add_argument("--crop-margin", type=float, default=2.0)
    parser.add_argument("--json", action="store_true", help="Emit JSON instead of a short text report")
    args = parser.parse_args()

    result = measure(args.pcb, args.crop_margin)
    if args.json:
        print(json.dumps(result, indent=2))
        return 0

    board = result["board"]
    occupied = result["occupied"]
    margins = result["margins"]["occupied"]
    crop = result["crop_with_margin"]
    print(f"Board: {board['width']:.2f} x {board['height']:.2f} mm")
    print(f"Occupied: {occupied['width']:.2f} x {occupied['height']:.2f} mm")
    print(
        "Margins: "
        f"L {margins['left']:.2f}, T {margins['top']:.2f}, "
        f"R {margins['right']:.2f}, B {margins['bottom']:.2f} mm"
    )
    print(f"Crop with {args.crop_margin:.1f}mm margin: {crop['width']:.2f} x {crop['height']:.2f} mm")
    for side, refs in result["edge_refs"].items():
        names = ", ".join(ref["ref"] for ref in refs[:4])
        print(f"{side.capitalize()} limiters: {names}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
