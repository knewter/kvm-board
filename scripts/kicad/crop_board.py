#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = []
# ///
"""Crop a generated KiCad PCB by translating top-level board geometry.

This preserves an already-routed board while reducing Edge.Cuts. It only moves
absolute top-level coordinates: footprint origins, tracks, vias, zones, and
board-level graphics. Footprint-local pad/body geometry is not modified.
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))

from measure_board_fit import edge_bbox  # noqa: E402
from pcb_drc_cleanup import apply_replacements, top_level_blocks  # noqa: E402


def _fmt(value: float) -> str:
    return f"{value:.4f}"


def _update_design_dimensions(design: Path, width: float, height: float) -> None:
    text = design.read_text()
    text, n_width = re.subn(r"(?m)^width\s*=\s*[-+0-9.eE]+", f"width = {width:.1f}", text, count=1)
    text, n_height = re.subn(r"(?m)^height\s*=\s*[-+0-9.eE]+", f"height = {height:.1f}", text, count=1)
    if n_width != 1 or n_height != 1:
        raise ValueError(f"could not update width/height in {design}")
    design.write_text(text)


def _axis_shift(old_min: float, old_size: float, new_size: float, anchor: str) -> float:
    if anchor in {"left", "top"}:
        return -old_min
    if anchor in {"right", "bottom"}:
        return -old_min + (new_size - old_size)
    if anchor == "center":
        return -old_min + (new_size - old_size) / 2.0
    raise ValueError(f"unknown anchor: {anchor}")


def _edge_cuts(width: float, height: float) -> str:
    return f"""
  (gr_line (start 0.0000 0.0000) (end {width:.4f} 0.0000) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
  (gr_line (start {width:.4f} 0.0000) (end {width:.4f} {height:.4f}) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
  (gr_line (start {width:.4f} {height:.4f}) (end 0.0000 {height:.4f}) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
  (gr_line (start 0.0000 {height:.4f}) (end 0.0000 0.0000) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
"""


def _zone_polygon(width: float, height: float) -> str:
    x2 = width - 0.3
    y2 = height - 0.3
    return (
        "(pts\n"
        f"      (xy 0.3 0.3) (xy {x2:.1f} 0.3)\n"
        f"      (xy {x2:.1f} {y2:.1f}) (xy 0.3 {y2:.1f})\n"
        "    )"
    )


def crop_content(content: str, width: float, height: float, anchor_x: str, anchor_y: str) -> str:
    board = edge_bbox(content)
    if board is None:
        raise ValueError("could not find rectangular Edge.Cuts")
    old_x1, old_y1, old_x2, old_y2 = board
    old_width = old_x2 - old_x1
    old_height = old_y2 - old_y1
    dx = _axis_shift(old_x1, old_width, width, anchor_x)
    dy = _axis_shift(old_y1, old_height, height, anchor_y)

    def shift_pair(match: re.Match[str]) -> str:
        return f"{match.group(1)}{_fmt(float(match.group(2)) + dx)} {_fmt(float(match.group(3)) + dy)}"

    def shift_board_graphic(text: str) -> str:
        for field in ("at", "start", "end", "center", "mid"):
            text = re.sub(rf"(\({field}\s+)([-+0-9.eE]+)\s+([-+0-9.eE]+)", shift_pair, text)
        return re.sub(r"(\(xy\s+)([-+0-9.eE]+)\s+([-+0-9.eE]+)", shift_pair, text)

    def shift_block(kind: str, text: str) -> str:
        if kind == "footprint":
            # Locate the footprint's OWN (at …) — at depth 1, not nested
            # inside a property/pad — so we don't move local-coord text
            # anchors when shifting the footprint's placement.
            from pcb_editor import _find_footprint_own_at_span
            span = _find_footprint_own_at_span(text)
            if span is None:
                return text
            at_start, at_end = span
            at_text = text[at_start:at_end]
            shifted = re.sub(
                r"(\(at\s+)([-+0-9.eE]+)\s+([-+0-9.eE]+)",
                shift_pair, at_text, count=1,
            )
            return text[:at_start] + shifted + text[at_end:]
        if kind == "segment":
            text = re.sub(r"(\(start\s+)([-+0-9.eE]+)\s+([-+0-9.eE]+)", shift_pair, text)
            return re.sub(r"(\(end\s+)([-+0-9.eE]+)\s+([-+0-9.eE]+)", shift_pair, text)
        if kind == "via":
            return re.sub(r"(\(at\s+)([-+0-9.eE]+)\s+([-+0-9.eE]+)", shift_pair, text, count=1)
        if kind == "zone":
            text = re.sub(r"\(filled_polygon\b.*?\n\s*\)\n", "", text, flags=re.S)
            return re.sub(r"\(pts\s+\(xy.*?\)\s*\)", _zone_polygon(width, height), text, count=1, flags=re.S)
        if kind.startswith("gr_"):
            if '(layer "Edge.Cuts")' in text:
                return ""
            return shift_board_graphic(text)
        return text

    replacements: list[tuple[int, int, str]] = []
    first_footprint_start: int | None = None
    for block in top_level_blocks(content):
        if block.kind == "footprint" and first_footprint_start is None:
            first_footprint_start = block.start
        replacement = shift_block(block.kind, block.text)
        if replacement != block.text:
            replacements.append((block.start, block.end, replacement))

    content = apply_replacements(content, replacements)
    if first_footprint_start is None:
        insertion = content.rfind(")")
    else:
        removed_before_first = sum(
            (end - start) - len(replacement)
            for start, end, replacement in replacements
            if end <= first_footprint_start
        )
        insertion = first_footprint_start - removed_before_first
    if insertion < 0:
        raise ValueError("could not find insertion point for Edge.Cuts")
    return content[:insertion] + _edge_cuts(width, height) + content[insertion:]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pcb", type=Path)
    parser.add_argument("--design", type=Path, help="Update design TOML dimensions too")
    parser.add_argument("--width", type=float, required=True)
    parser.add_argument("--height", type=float, required=True)
    parser.add_argument("--anchor-x", choices=["left", "right", "center"], default="right")
    parser.add_argument("--anchor-y", choices=["top", "bottom", "center"], default="top")
    parser.add_argument("--check", action="store_true", help="Report only; do not write")
    args = parser.parse_args()

    content = args.pcb.read_text()
    cropped = crop_content(content, args.width, args.height, args.anchor_x, args.anchor_y)
    if not args.check:
        args.pcb.write_text(cropped)
        if args.design:
            _update_design_dimensions(args.design, args.width, args.height)
    print(
        f"cropped {args.pcb} to {args.width:.1f}x{args.height:.1f} "
        f"(anchor-x={args.anchor_x}, anchor-y={args.anchor_y})"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
