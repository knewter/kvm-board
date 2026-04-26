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
import re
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
    pts: list[tuple[float, float]] = []
    for m in re.finditer(r'\(gr_line\s+(.+?)\)\s*$', text, re.MULTILINE):
        body = m.group(1)
        if '"Edge.Cuts"' not in body:
            continue
        sm = re.search(r'\(start\s+([-\d.]+)\s+([-\d.]+)\)', body)
        em = re.search(r'\(end\s+([-\d.]+)\s+([-\d.]+)\)', body)
        if sm and em:
            pts.append((float(sm.group(1)), float(sm.group(2))))
            pts.append((float(em.group(1)), float(em.group(2))))
    if not pts:
        return (0.0, 100.0, 0.0, 100.0)
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    return (min(xs), max(xs), min(ys), max(ys))


def render_text(item: dict, font: str = "JetBrains Mono") -> str:
    """Render a (gr_text ...) S-expression on F.SilkS."""
    bold = "\n\t\t\t\t(bold yes)" if item.get("bold") else ""
    size = item["size"]
    thickness = round(size * 0.15, 3)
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

    theme = {
        "name": args.name,
        "rev": args.rev,
        "date": args.date,
        "url": args.url,
        "subtitle": args.subtitle,
        "font": "JetBrains Mono",
    }

    cart = compute_cartouche(theme, zone)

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
