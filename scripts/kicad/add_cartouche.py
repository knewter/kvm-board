#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = []
# ///
"""Add the F.SilkS engineering cartouche to a finalized .kicad_pcb.

Uses `placer.silkscreen.compute_cartouche()` — the same function the kvm-board
Python pipeline (`layout_board.py` phase 9) uses — so the cartouche box looks
identical to the one on the kvm-board: border, dividers, board name, URL,
REV / DATE cells. Placed by default in the bottom-right corner of the board,
inside the existing Edge.Cuts.

Idempotent: any previous cartouche entries (uuid 'cartouche-...') are stripped
before writing new ones.

Usage:
    add_cartouche.py <pcb_path> <name> [--rev R] [--date D] [--url U] \\
        [--subtitle S] [--corner br|bl|tr|tl] [--cw N] [--ch N]

Defaults:
    --corner br   bottom-right
    --cw 0.40     cartouche width = 40% of board width
    --ch 0.20     cartouche height = 20% of board height

After running, re-render with scripts/kicad/render_to.sh.
"""
import argparse
import sys
import uuid
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))

from placer.silkscreen import compute_cartouche  # noqa: E402

CARTOUCHE_MARKER = "cartouche-"


def strip_existing_cartouche(text: str) -> str:
    """Remove all (gr_text ...) and (gr_line ...) blocks tagged cartouche-*."""
    out = []
    i = 0
    while i < len(text):
        for opener in ("(gr_text", "(gr_line"):
            if text[i:i + len(opener)] == opener:
                # Find matching close paren
                depth = 0
                j = i
                while j < len(text):
                    if text[j] == "(":
                        depth += 1
                    elif text[j] == ")":
                        depth -= 1
                        if depth == 0:
                            j += 1
                            break
                    j += 1
                block = text[i:j]
                if CARTOUCHE_MARKER in block:
                    # Drop, plus any trailing whitespace/newline
                    while out and out[-1] in (" ", "\t"):
                        out.pop()
                    if out and out[-1] == "\n":
                        out.pop()
                    i = j
                    break
        else:
            out.append(text[i])
            i += 1
            continue
    return "".join(out)


def board_extents(text: str) -> tuple[float, float, float, float]:
    """Compute the (x_min, x_max, y_min, y_max) extents of every Edge.Cuts
    shape in a .kicad_pcb blob.

    Walks the parsed sexpr tree and reads the start/end of every
    `gr_line` and `gr_rect` (and `gr_arc` start/end) on the Edge.Cuts
    layer — regardless of indentation or single-line vs multi-line
    formatting (the prior regex's `\\s*$` anchor missed multi-line
    gr_rect declarations entirely, so a board outline written as
    a single rectangle returned the (0, 100, 0, 100) fallback).
    """
    from sexpr import Symbol, parse as parse_sexpr_typed

    try:
        tree = parse_sexpr_typed(text)
    except ValueError:
        return (0.0, 100.0, 0.0, 100.0)
    if not isinstance(tree, list):
        return (0.0, 100.0, 0.0, 100.0)

    pts: list[tuple[float, float]] = []
    for node in tree:
        if not isinstance(node, list) or not node:
            continue
        head = node[0]
        if not isinstance(head, Symbol) or not head.name.startswith("gr_"):
            continue
        layer = ""
        start_pt = end_pt = None
        for child in node[1:]:
            if not isinstance(child, list) or not child:
                continue
            tag = child[0]
            if not isinstance(tag, Symbol):
                continue
            if tag.name == "layer" and len(child) >= 2 and isinstance(child[1], str):
                layer = child[1]
            elif tag.name == "start" and len(child) >= 3:
                start_pt = _xy_pair(child[1], child[2])
            elif tag.name == "end" and len(child) >= 3:
                end_pt = _xy_pair(child[1], child[2])
        if layer != "Edge.Cuts":
            continue
        if start_pt is not None:
            pts.append(start_pt)
        if end_pt is not None:
            pts.append(end_pt)
    if not pts:
        return (0.0, 100.0, 0.0, 100.0)
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    return (min(xs), max(xs), min(ys), max(ys))


def _xy_pair(a, b) -> tuple[float, float] | None:
    from sexpr import Symbol
    try:
        ax = float(a.name) if isinstance(a, Symbol) else float(a)
        bx = float(b.name) if isinstance(b, Symbol) else float(b)
        return (ax, bx)
    except (ValueError, AttributeError):
        return None


def render_text(item: dict, font: str = "JetBrains Mono") -> str:
    """Render a (gr_text ...) S-expression on F.SilkS."""
    bold = "\n\t\t\t\t(bold yes)" if item.get("bold") else ""
    size = max(float(item["size"]), 0.8)
    thickness = round(max(size * 0.15, 0.15), 3)
    u = f"{CARTOUCHE_MARKER}{uuid.uuid4().hex[:8]}"
    ax = item["x"]
    ay = item["y"]
    ha = item.get("h_align", "center")
    va = item.get("v_align", "center")
    justify_parts = []
    if ha != "center":
        justify_parts.append(ha)
    if va != "center":
        justify_parts.append(va)
    justify = f'\n\t\t\t(justify {" ".join(justify_parts)})' if justify_parts else ""
    return (
        f'\t(gr_text "{item["text"]}"\n'
        f'\t\t(at {ax:.4f} {ay:.4f} 0)\n'
        f'\t\t(layer "F.SilkS")\n'
        f'\t\t(uuid "{u}")\n'
        f'\t\t(effects\n'
        f'\t\t\t(font (face "{font}") (size {size} {size}) (thickness {thickness}){bold}){justify}\n'
        f'\t\t)\n'
        f'\t)\n'
    )


def render_line(line: dict) -> str:
    u = f"{CARTOUCHE_MARKER}{uuid.uuid4().hex[:8]}"
    return (
        f'\t(gr_line\n'
        f'\t\t(start {line["x1"]:.4f} {line["y1"]:.4f})\n'
        f'\t\t(end {line["x2"]:.4f} {line["y2"]:.4f})\n'
        f'\t\t(stroke (width {line["width"]}) (type default))\n'
        f'\t\t(layer "F.SilkS")\n'
        f'\t\t(uuid "{u}")\n'
        f'\t)\n'
    )


def main():
    p = argparse.ArgumentParser()
    p.add_argument("pcb_path")
    p.add_argument("name")
    p.add_argument("--rev", default="0.1")
    p.add_argument("--date", default="2026-04")
    p.add_argument("--url", default="kvm.dba.wtf")
    p.add_argument("--subtitle", default="OPEN HARDWARE")
    p.add_argument("--corner", default="br", choices=["br", "bl", "tr", "tl"])
    p.add_argument("--cw", type=float, default=0.40, help="Cartouche width as fraction of board width")
    p.add_argument("--ch", type=float, default=0.20, help="Cartouche height as fraction of board height")
    args = p.parse_args()

    pcb_path = Path(args.pcb_path)
    text = pcb_path.read_text()
    text = strip_existing_cartouche(text)

    x_min, x_max, y_min, y_max = board_extents(text)
    bw = x_max - x_min
    bh = y_max - y_min

    theme = {
        "name": args.name,
        "rev": args.rev,
        "date": args.date,
        "url": args.url,
        "subtitle": args.subtitle,
        "font": "JetBrains Mono",
    }

    cart_w = bw * args.cw
    cart_h = bh * args.ch
    margin = 1.0
    if args.corner == "br":
        zone = {"x1": x_max - cart_w - margin, "y1": y_max - cart_h - margin,
                "x2": x_max - margin, "y2": y_max - margin}
    elif args.corner == "bl":
        zone = {"x1": x_min + margin, "y1": y_max - cart_h - margin,
                "x2": x_min + cart_w + margin, "y2": y_max - margin}
    elif args.corner == "tr":
        zone = {"x1": x_max - cart_w - margin, "y1": y_min + margin,
                "x2": x_max - margin, "y2": y_min + cart_h + margin}
    else:  # tl
        zone = {"x1": x_min + margin, "y1": y_min + margin,
                "x2": x_min + cart_w + margin, "y2": y_min + cart_h + margin}
    cart = compute_cartouche(theme, zone)

    # Scale text sizes to fit the cartouche box. compute_cartouche assumes a
    # ~40mm-wide cartouche (kvm-board sized); on a small board (e.g. 35x25mm
    # → ~14-19mm cartouche) the default 2mm title overflows. We scale every
    # text item by:
    #   - cartouche width relative to a 40mm baseline
    #   - longest text fitting inside the inner cell (so titles aren't clipped)
    box = cart["box"]
    cart_w = box["x2"] - box["x1"]
    cart_h = box["y2"] - box["y1"]

    # Estimate text width assuming ~0.7mm per character at 1mm font
    def estimated_width(text: str, size: float) -> float:
        return len(text) * size * 0.7

    # Width-based scale: title needs to fit in cartouche width (with margin)
    title_text = args.name
    title_size = next((t["size"] for t in cart["texts"] if t["text"] == title_text), 2.0)
    title_w = estimated_width(title_text, title_size)
    width_scale = (cart_w * 0.85) / title_w if title_w > 0 else 1.0

    # Height-based scale: cartouche height baseline ~16mm, scale linearly
    height_scale = cart_h / 16.0

    # Pick the more conservative scale; never larger than 1.0
    scale = min(1.0, width_scale, height_scale)

    if scale < 0.999:
        for item in cart["texts"]:
            item["size"] = round(item["size"] * scale, 3)
        # Also scale the border line width proportionally to keep borders proportional
        for line in cart["lines"]:
            line["width"] = round(line["width"] * scale, 3)

    blocks = []
    for line in cart["lines"]:
        blocks.append(render_line(line))
    for item in cart["texts"]:
        blocks.append(render_text(item))
    cartouche_block = "".join(blocks)

    last_close = text.rfind(")")
    if last_close == -1:
        print("error: no closing paren found", file=sys.stderr)
        sys.exit(1)
    new_text = text[:last_close] + "\n" + cartouche_block + text[last_close:]
    pcb_path.write_text(new_text)
    print(
        f"added engineering cartouche to {pcb_path}: "
        f"{len(cart['lines'])} lines, {len(cart['texts'])} texts on F.SilkS "
        f"in {args.corner} corner of {bw:.1f}x{bh:.1f}mm board"
    )


if __name__ == "__main__":
    main()
