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
import re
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
    points: list[Point] = []
    for match in re.finditer(
        r'\(gr_line\s+\(start\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\)\s+'
        r'\(end\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\).*?'
        r'\(layer\s+"Edge\.Cuts"\)',
        content,
    ):
        points.append((float(match.group(1)), float(match.group(2))))
        points.append((float(match.group(3)), float(match.group(4))))
    return _bbox(points)


def footprint_extents(content: str) -> list[FootprintExtent]:
    starts = [m.start() for m in re.finditer(r'\(footprint\s+"[^"]*"', content)]
    footprints: list[FootprintExtent] = []

    for idx, start in enumerate(starts):
        end = starts[idx + 1] if idx + 1 < len(starts) else len(content)
        block = content[start:end]
        at = re.search(
            r'^\(footprint[^\n]*\n\s+\(at\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)(?:\s+([-+0-9.eE]+))?\)',
            block,
        )
        ref = re.search(r'\(property\s+"Reference"\s+"([^"]+)"', block[:3000])
        if not at or not ref:
            continue

        fp_x = float(at.group(1))
        fp_y = float(at.group(2))
        fp_rot = float(at.group(3) or 0.0)
        points: list[Point] = []

        for pad in re.finditer(r'\(pad\s+"[^"]+"\s+\w+\s+\w+', block):
            fragment = block[pad.start() : pad.start() + 800]
            pad_at = re.search(
                r'\(at\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)(?:\s+([-+0-9.eE]+))?\)',
                fragment,
            )
            size = re.search(r'\(size\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\)', fragment)
            if not pad_at or not size:
                continue
            lx = float(pad_at.group(1))
            ly = float(pad_at.group(2))
            local_rot = float(pad_at.group(3) or 0.0)
            width = float(size.group(1))
            height = float(size.group(2))
            ox, oy = _rotate(lx, ly, fp_rot)
            for px, py in _rect_points(0.0, 0.0, width, height, fp_rot + local_rot):
                points.append((fp_x + ox + px, fp_y + oy + py))

        for line in re.finditer(
            r'\(fp_line\s+\(start\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\)\s+'
            r'\(end\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\)',
            block,
        ):
            for lx, ly in (
                (float(line.group(1)), float(line.group(2))),
                (float(line.group(3)), float(line.group(4))),
            ):
                ox, oy = _rotate(lx, ly, fp_rot)
                points.append((fp_x + ox, fp_y + oy))

        for rect in re.finditer(
            r'\(fp_rect\s+\(start\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\)\s+'
            r'\(end\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\)',
            block,
        ):
            x1, y1, x2, y2 = map(float, rect.groups())
            for lx in (x1, x2):
                for ly in (y1, y2):
                    ox, oy = _rotate(lx, ly, fp_rot)
                    points.append((fp_x + ox, fp_y + oy))

        for circle in re.finditer(
            r'\(fp_circle\s+\(center\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\)\s+'
            r'\(end\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\)',
            block,
        ):
            cx, cy, ex, ey = map(float, circle.groups())
            radius = math.hypot(ex - cx, ey - cy)
            for lx, ly in ((cx - radius, cy - radius), (cx + radius, cy + radius)):
                ox, oy = _rotate(lx, ly, fp_rot)
                points.append((fp_x + ox, fp_y + oy))

        box = _bbox(points)
        if box is not None:
            footprints.append(FootprintExtent(ref.group(1), box, (fp_x, fp_y, fp_rot)))

    return footprints


def route_bbox(content: str) -> BBox | None:
    box: BBox | None = None
    for seg in re.finditer(
        r'\(segment\s+\(start\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\)\s+'
        r'\(end\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\).*?'
        r'\(width\s+([-+0-9.eE]+)\)',
        content,
    ):
        half_width = float(seg.group(5)) / 2.0
        seg_box = _grow(
            _bbox(
                [
                    (float(seg.group(1)), float(seg.group(2))),
                    (float(seg.group(3)), float(seg.group(4))),
                ]
            ),
            half_width,
        )
        box = _merge(box, seg_box)

    for via in re.finditer(
        r'\(via\b.*?\(at\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\).*?\(size\s+([-+0-9.eE]+)\)',
        content,
        re.S,
    ):
        x = float(via.group(1))
        y = float(via.group(2))
        radius = float(via.group(3)) / 2.0
        box = _merge(box, (x - radius, y - radius, x + radius, y + radius))
    return box


def measure(pcb_path: Path, crop_margin: float) -> dict:
    content = pcb_path.read_text()
    board = edge_bbox(content)
    footprints = footprint_extents(content)
    fp_box: BBox | None = None
    for fp in footprints:
        fp_box = _merge(fp_box, fp.bbox)
    rt_box = route_bbox(content)
    occupied = _merge(fp_box, rt_box)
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
        "occupied": _fmt_box(occupied),
        "margins": {
            "footprints": _margins(fp_box, board),
            "routes": _margins(rt_box, board),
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
            "segments": len(re.findall(r'\(segment\b', content)),
            "vias": len(re.findall(r'\(via\b', content)),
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
