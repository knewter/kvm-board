#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = []
# ///
"""Generate a real .kicad_sch file from a designgraph subcircuit TOML.

Produces label-based schematics: components placed in a grid as generic block
symbols, every pin gets a `(label "<net>")` at its endpoint, and ports become
`(global_label ...)` on the board edges. KiCad infers connectivity from
matching label names (no wires drawn), which is electrically equivalent to a
fully wired schematic and orders of magnitude simpler to generate.

The file opens in KiCad eeschema and exports to SVG via:
    kicad-cli sch export svg <file.kicad_sch> -o <out_dir>

Usage:
    gen_kicad_schematic.py <design_toml> <out_dir>

For a board TOML (with [imports]), one .kicad_sch per imported subcircuit is
written. For a single subcircuit TOML, a single .kicad_sch is written.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import tomllib
import uuid as _uuid
from pathlib import Path

PIN_LEN = 2.54
GRID = 1.27


def uid() -> str:
    return str(_uuid.uuid4())


def color_for_letter(ref: str) -> str:
    letter = "".join(c for c in ref if c.isalpha())[:1]
    return {
        "J": "#a3d977",
        "U": "#8be1ff",
        "Q": "#ffd966",
        "D": "#f88379",
        "R": "#c9a3e6",
        "C": "#e1c89c",
        "L": "#9cd0c1",
        "Y": "#ffa6c8",
    }.get(letter, "#cccccc")


# ─────────────────────────────────────────────────────────────────────
# Block symbol generator — one custom symbol per unique pin count
# ─────────────────────────────────────────────────────────────────────


def make_block_symbol(pin_count: int) -> tuple[str, str, list[tuple[float, float, str]]]:
    """Create a generic block symbol with `pin_count` pins.

    Returns (symbol_name, lib_symbol_text, pin_local_coords).
    pin_local_coords is a list of (local_x, local_y, side) for pin index 0..N-1.
    Use these to compute label positions when placing instances.
    """
    name = f"block_{pin_count}"
    half = pin_count // 2 + (pin_count % 2)
    body_w = 15.24
    body_h = max(2.54 * (half + 1), 5.08)
    half_w = body_w / 2
    half_h = body_h / 2

    # Pin layout: alternate left/right by index, top-to-bottom.
    # Left pins are odd indices (0, 2, 4 ...); right pins are even (1, 3, 5...) — no, simpler:
    # First half (1..ceil(N/2)) on the LEFT, second half on the RIGHT, top-to-bottom.
    pin_lines: list[str] = []
    pin_locals: list[tuple[float, float, str]] = []
    n_left = (pin_count + 1) // 2  # ceil
    n_right = pin_count - n_left

    def y_for(i: int, count: int) -> float:
        # Top-down distribution within ±(half_h - PIN_LEN) range
        if count == 1:
            return 0.0
        span = (count - 1) * 2.54
        top = span / 2
        return top - i * 2.54

    for i in range(n_left):
        pin_num = i + 1
        y = y_for(i, n_left)
        x = -half_w - PIN_LEN  # endpoint outside body, pin extends right (angle 0) into body
        pin_lines.append(
            f'      (pin passive line (at {x:.3f} {y:.3f} 0) (length {PIN_LEN})\n'
            f'        (name "P{pin_num}" (effects (font (size 1.0 1.0))))\n'
            f'        (number "{pin_num}" (effects (font (size 1.0 1.0))))\n'
            f'      )'
        )
        pin_locals.append((x, y, "L"))

    for i in range(n_right):
        pin_num = n_left + i + 1
        y = y_for(i, n_right)
        x = half_w + PIN_LEN  # endpoint outside body on right, pin extends left (angle 180)
        pin_lines.append(
            f'      (pin passive line (at {x:.3f} {y:.3f} 180) (length {PIN_LEN})\n'
            f'        (name "P{pin_num}" (effects (font (size 1.0 1.0))))\n'
            f'        (number "{pin_num}" (effects (font (size 1.0 1.0))))\n'
            f'      )'
        )
        pin_locals.append((x, y, "R"))

    # Body rectangle
    rect = (
        f'      (rectangle\n'
        f'        (start {-half_w:.3f} {-half_h:.3f})\n'
        f'        (end {half_w:.3f} {half_h:.3f})\n'
        f'        (stroke (width 0.254) (type default))\n'
        f'        (fill (type background))\n'
        f'      )'
    )

    sym = f'''  (symbol "designgraph:{name}"
    (pin_names (offset 0.508))
    (exclude_from_sim no)
    (in_bom yes)
    (on_board yes)
    (property "Reference" "U"
      (at 0 {half_h + 2.54:.3f} 0)
      (effects (font (size 1.27 1.27)))
    )
    (property "Value" "Block"
      (at 0 {half_h + 1.27:.3f} 0)
      (effects (font (size 1.27 1.27)))
    )
    (property "Footprint" ""
      (at 0 0 0)
      (effects (font (size 1.27 1.27)) (hide yes))
    )
    (property "Datasheet" ""
      (at 0 0 0)
      (effects (font (size 1.27 1.27)) (hide yes))
    )
    (symbol "{name}_0_1"
{rect}
    )
    (symbol "{name}_1_1"
{chr(10).join(pin_lines)}
    )
  )'''
    return name, sym, pin_locals


# ─────────────────────────────────────────────────────────────────────
# Power port symbols — embedded so we don't need to extract from libs
# ─────────────────────────────────────────────────────────────────────


POWER_SYMBOLS = {
    "GND": '''  (symbol "power_GND"
    (power)
    (pin_names (offset 0) hide)
    (exclude_from_sim no)
    (in_bom yes)
    (on_board yes)
    (property "Reference" "#PWR"
      (at 0 -6.35 0)
      (effects (font (size 1.27 1.27)) (hide yes))
    )
    (property "Value" "GND"
      (at 0 -3.81 0)
      (effects (font (size 1.27 1.27)))
    )
    (symbol "power_GND_0_1"
      (polyline (pts (xy 0 0) (xy 0 -1.27) (xy 1.27 -1.27) (xy 0 -2.54) (xy -1.27 -1.27) (xy 0 -1.27))
        (stroke (width 0) (type default))
        (fill (type none))
      )
    )
    (symbol "power_GND_1_1"
      (pin power_in line (at 0 0 270) (length 0) hide
        (name "GND" (effects (font (size 1.27 1.27))))
        (number "1" (effects (font (size 1.27 1.27))))
      )
    )
  )''',
}


def make_power_symbol(net: str) -> str:
    """Create an inline power symbol for a positive supply (e.g. +3V3, +12V)."""
    safe = net.replace("+", "P").replace(".", "_")
    return f'''  (symbol "power_{safe}"
    (power)
    (pin_names (offset 0) hide)
    (exclude_from_sim no)
    (in_bom yes)
    (on_board yes)
    (property "Reference" "#PWR"
      (at 0 -3.81 0)
      (effects (font (size 1.27 1.27)) (hide yes))
    )
    (property "Value" "{net}"
      (at 0 3.81 0)
      (effects (font (size 1.27 1.27)))
    )
    (symbol "power_{safe}_0_1"
      (polyline (pts (xy -1.016 1.27) (xy 0 2.54) (xy 1.016 1.27) (xy -1.016 1.27))
        (stroke (width 0) (type default))
        (fill (type outline))
      )
    )
    (symbol "power_{safe}_1_1"
      (pin power_in line (at 0 0 90) (length 2.54) hide
        (name "{net}" (effects (font (size 1.27 1.27))))
        (number "1" (effects (font (size 1.27 1.27))))
      )
    )
  )'''


# ─────────────────────────────────────────────────────────────────────
# Schematic file builder
# ─────────────────────────────────────────────────────────────────────


def infer_pins(comp: dict, nets: list[dict]) -> list[str]:
    """Return the pin keys for a component (preferring explicit, else inferred from nets)."""
    pins = comp.get("pins") or {}
    if pins:
        keys = list(pins.keys())
    else:
        seen: set[str] = set()
        keys = []
        for n in nets:
            for p in n.get("pins", []):
                if "." in p:
                    r, num = p.split(".", 1)
                    if r == comp["ref"] and num not in seen:
                        seen.add(num)
                        keys.append(num)
    try:
        return sorted(keys, key=lambda s: int(s))
    except ValueError:
        return sorted(keys)


def build_schematic(sub: dict, sheet_name: str) -> tuple[str, dict[str, list[float]]]:
    components = sub["components"]
    nets = sub["nets"]
    ports = sub["ports"]

    # Determine pin counts in use
    comp_pins: list[list[str]] = [infer_pins(c, nets) for c in components]
    pin_counts = {len(p) for p in comp_pins if p}

    # Build lib_symbols
    block_specs: dict[int, tuple[str, str, list[tuple[float, float, str]]]] = {}
    for pc in sorted(pin_counts):
        block_specs[pc] = make_block_symbol(pc)

    # Detect power nets used
    power_nets_used: set[str] = set()
    for n in nets:
        port = n.get("port") or n.get("name") or ""
        if port == "GND" or port.startswith("+"):
            power_nets_used.add(port)

    lib_block = "  (lib_symbols\n"
    for pc, (_, sym_text, _) in block_specs.items():
        lib_block += sym_text + "\n"
    if "GND" in power_nets_used:
        lib_block += POWER_SYMBOLS["GND"].replace('(symbol "power_GND"', '(symbol "designgraph:power_GND"') + "\n"
    for net in sorted(p for p in power_nets_used if p != "GND"):
        sym = make_power_symbol(net)
        safe = net.replace("+", "P").replace(".", "_")
        lib_block += sym.replace(f'(symbol "power_{safe}"', f'(symbol "designgraph:power_{safe}"', 1) + "\n"
    lib_block += "  )\n"

    # Layout: 3 columns, components stacked vertically, generous spacing
    COL_X = [60.0, 130.0, 200.0]
    ROW_Y0 = 40.0
    ROW_DY = 50.0  # baseline; adjusted per row if components are tall

    placements: dict[str, tuple[float, float, list[tuple[float, float, str]]]] = {}
    comp_bboxes: list[tuple[float, float, float, float]] = []  # (x0, y0, x1, y1)
    ref_bboxes: dict[str, list[float]] = {}  # ref → [x0, y0, x1, y1] in mm
    instance_blocks: list[str] = []
    text_instance_props: list[str] = []

    col_y = [ROW_Y0, ROW_Y0, ROW_Y0]
    for i, comp in enumerate(components):
        ref = comp.get("ref", f"X{i}")
        value = comp.get("value", "")
        mpn = comp.get("mpn", "")
        footprint = comp.get("footprint", "")
        pins = comp_pins[i]
        if not pins:
            continue
        pc = len(pins)
        bare_name, _, pin_locals = block_specs[pc]
        sym_name = f"designgraph:{bare_name}"
        # Pick column = round-robin across 3 columns, rows top-down per column
        col = i % 3
        x = COL_X[col]
        # Body height
        n_left = (pc + 1) // 2
        body_h = max(2.54 * (n_left + 1), 5.08)
        y = col_y[col] + body_h / 2
        col_y[col] += body_h + 15.0  # row spacing

        u = uid()
        instance_blocks.append(
            f'  (symbol\n'
            f'    (lib_id "{sym_name}")\n'
            f'    (at {x:.3f} {y:.3f} 0)\n'
            f'    (unit 1)\n'
            f'    (exclude_from_sim no) (in_bom yes) (on_board yes) (dnp no)\n'
            f'    (uuid "{u}")\n'
            f'    (property "Reference" "{ref}"\n'
            f'      (at {x:.3f} {y - body_h / 2 - 3.81:.3f} 0)\n'
            f'      (effects (font (size 1.27 1.27)))\n'
            f'    )\n'
            f'    (property "Value" "{value}"\n'
            f'      (at {x:.3f} {y - body_h / 2 - 2.16:.3f} 0)\n'
            f'      (effects (font (size 1.27 1.27)))\n'
            f'    )\n'
            f'    (property "Footprint" "{footprint}"\n'
            f'      (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes))\n'
            f'    )\n'
            f'    (property "Datasheet" ""\n'
            f'      (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes))\n'
            f'    )\n'
            f'    (property "MPN" "{mpn}"\n'
            f'      (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes))\n'
            f'    )\n'
            f'  )'
        )

        # Compute absolute pin positions for label placement
        abs_pins = []
        for k, (lx, ly, side) in enumerate(pin_locals):
            # Sheet Y is inverted relative to symbol Y
            abs_x = x + lx
            abs_y = y - ly  # invert
            abs_pins.append((abs_x, abs_y, side, pins[k] if k < len(pins) else str(k + 1)))
        placements[ref] = (x, y, abs_pins)
        bbox = (x - 15.24 / 2, y - body_h / 2, x + 15.24 / 2, y + body_h / 2)
        comp_bboxes.append(bbox)
        ref_bboxes[ref] = [round(v, 3) for v in bbox]

    # Build a pin → (abs_x, abs_y, side) lookup
    pin_lookup: dict[str, tuple[float, float, str]] = {}
    for ref, (cx, cy, abs_pins) in placements.items():
        for ax, ay, side, pin_num in abs_pins:
            pin_lookup[f"{ref}.{pin_num}"] = (ax, ay, side)

    # ── Build wire segments for non-power, non-port nets ─────────────
    # For each net with multiple pins (and which isn't a power/ground/port
    # net handled by a symbol), connect the pins with an L-shaped wire
    # routed via a per-net junction point. The labels (added below) stay
    # too so connectivity is doubly documented.
    wire_blocks: list[str] = []
    junction_blocks: list[str] = []

    def add_wire(x1: float, y1: float, x2: float, y2: float):
        if abs(x1 - x2) < 1e-3 and abs(y1 - y2) < 1e-3:
            return
        u = uid()
        wire_blocks.append(
            f'  (wire (pts (xy {x1:.3f} {y1:.3f}) (xy {x2:.3f} {y2:.3f})) '
            f'(stroke (width 0) (type default)) (uuid "{u}"))'
        )

    def add_junction(x: float, y: float):
        u = uid()
        junction_blocks.append(
            f'  (junction (at {x:.3f} {y:.3f}) (diameter 0.9144) '
            f'(color 0 0 0 0) (uuid "{u}"))'
        )

    def stub_endpoint(ax: float, ay: float, side: str, length: float = 2.54):
        """Return the point a short stub away from the pin in its outward side direction."""
        if side == 'L': return (ax - length, ay)
        if side == 'R': return (ax + length, ay)
        if side == 'U': return (ax, ay - length)
        if side == 'D': return (ax, ay + length)
        return (ax, ay)

    def in_any_bbox(px: float, py: float, pad: float = 1.5) -> bool:
        for (x0, y0, x1, y1) in comp_bboxes:
            if (x0 - pad) <= px <= (x1 + pad) and (y0 - pad) <= py <= (y1 + pad):
                return True
        return False

    def push_clear(cx: float, cy: float, ref_y: float) -> tuple[float, float]:
        """If (cx, cy) lands inside (or near) any component bbox, slide horizontally
        to the nearest clear column gap. Components are placed in 3 columns at
        COL_X with body width 15.24, so the empty gutters are roughly between
        columns. We snap to the nearest 1.27mm grid in clear space."""
        if not in_any_bbox(cx, cy):
            return (cx, cy)
        # Try sliding along X first (preserve the wire row), then Y.
        for delta in range(1, 40):
            for sign in (-1, 1):
                tx = cx + sign * delta * 1.27
                if not in_any_bbox(tx, cy):
                    return (tx, cy)
        # Fallback: slide Y.
        for delta in range(1, 40):
            for sign in (-1, 1):
                ty = cy + sign * delta * 1.27
                if not in_any_bbox(cx, ty):
                    return (cx, ty)
        return (cx, cy)

    # Track nets that got fully wired so we can suppress redundant per-pin labels.
    # Maps net id (id(net) of the dict) → (cx, cy) junction point.
    wired_nets: dict[int, tuple[float, float]] = {}
    for net in nets:
        port = net.get('port', '')
        net_name = net.get('name', '')
        label_name = port if port else net_name
        is_power = label_name == 'GND' or label_name.startswith('+')
        if is_power or port:
            # Power gets symbols. Port-bound nets stay label-only (cross-sheet).
            continue
        net_pins = [p for p in net.get('pins', []) if p in pin_lookup]
        if len(net_pins) < 2:
            continue
        # Compute the junction point: mean of all pin endpoints, rounded to
        # the 1.27mm KiCad grid.
        endpoints = []
        for p in net_pins:
            ax, ay, side = pin_lookup[p]
            sx, sy = stub_endpoint(ax, ay, side, length=2.54)
            endpoints.append((ax, ay, side, sx, sy))
        cx = round(sum(e[3] for e in endpoints) / len(endpoints) / 1.27) * 1.27
        cy = round(sum(e[4] for e in endpoints) / len(endpoints) / 1.27) * 1.27
        cx, cy = push_clear(cx, cy, cy)
        for ax, ay, side, sx, sy in endpoints:
            # 1) short stub from pin in the outward direction
            add_wire(ax, ay, sx, sy)
            # 2) L-bend from stub end to junction (horizontal first, then vertical)
            add_wire(sx, sy, cx, sy)
            add_wire(cx, sy, cx, cy)
        # Junction dot at the centroid (only useful for 3+ pin nets)
        if len(endpoints) >= 3:
            add_junction(cx, cy)
        wired_nets[id(net)] = (cx, cy)

    # Build labels for nets
    label_blocks: list[str] = []
    power_port_blocks: list[str] = []
    # Track placed label bboxes to avoid label↔label collision
    placed_labels: list[tuple[float, float, float, float]] = []  # (x0, y0, x1, y1)

    def reserve_label(cx: float, cy: float, text: str) -> tuple[float, float]:
        """Reserve a slot for a label of `text` at (cx, cy). Walks an
        expanding ring of grid cells; picks the closest slot whose bbox
        clears components and other labels. Falls through to progressively
        looser tolerances if dense placement leaves no comfortable gap."""
        # Approximate bbox: 1.27mm font → roughly 1.0mm tall, 0.7mm per char.
        w = max(0.7 * len(text), 2.0) + 0.8
        h = 1.6

        def fits(bx, by, comp_pad, label_pad):
            # `justify left bottom`, angle 0 → text extends right from the
            # anchor and up from it. The bbox must match the rendered text.
            bx0, by0, bx1, by1 = bx, by - h, bx + w, by
            for (x0, y0, x1, y1) in placed_labels:
                if not (
                    bx1 + label_pad < x0
                    or bx0 - label_pad > x1
                    or by1 + label_pad < y0
                    or by0 - label_pad > y1
                ):
                    return None
            for (x0, y0, x1, y1) in comp_bboxes:
                if not (
                    bx1 + comp_pad < x0
                    or bx0 - comp_pad > x1
                    or by1 + comp_pad < y0
                    or by0 - comp_pad > y1
                ):
                    return None
            return (bx0, by0, bx1, by1)

        # Try progressively looser tolerances. Most labels resolve at the
        # first level; the relaxed tiers are insurance for dense corners.
        for comp_pad, label_pad, max_radius in [
            (1.0, 0.6, 35),  # generous spacing, big search
            (0.2, 0.4, 35),  # touch a component edge if needed
            (-1.5, 0.0, 35), # last resort: encroach on a body
        ]:
            for radius in range(0, max_radius):
                ring_cells = []
                for dy in range(-radius, radius + 1):
                    for dx in range(-radius, radius + 1):
                        if max(abs(dy), abs(dx)) != radius and radius > 0:
                            continue
                        ring_cells.append((dx, dy))
                ring_cells.sort(key=lambda c: (abs(c[0]) + abs(c[1]), abs(c[1]), abs(c[0])))
                for dx, dy in ring_cells:
                    tx = cx + dx * 1.27
                    ty = cy + dy * 1.27
                    box = fits(tx, ty, comp_pad, label_pad)
                    if box is not None:
                        placed_labels.append(box)
                        return (tx, ty)
        placed_labels.append((cx, cy - h, cx + w, cy))
        return (cx, cy)

    def place_pin_label(ax: float, ay: float, side: str, text: str) -> tuple[float, float]:
        """Place a label outward from pin (ax, ay) in the side direction so it
        clears the component body. Walks outward in 1.27mm increments until
        the label bbox no longer overlaps any component or other label, then
        emits a stub wire from the pin to the anchor."""
        w = max(0.7 * len(text), 2.0) + 0.8
        h = 1.6
        if side == 'L':
            dx, dy = -1, 0
        elif side == 'R':
            dx, dy = 1, 0
        elif side == 'U':
            dx, dy = 0, -1
        elif side == 'D':
            dx, dy = 0, 1
        else:
            dx, dy = -1, 0

        def fits(tx, ty):
            # Label bbox extends from the anchor in the OUTWARD direction
            # (toward dx, dy). For L: bbox goes from anchor leftward; for U
            # text rotates 90° CW so the bbox is tall (h wide × w tall).
            if dx < 0:
                bx0, by0, bx1, by1 = tx - w, ty - h / 2, tx, ty + h / 2
            elif dx > 0:
                bx0, by0, bx1, by1 = tx, ty - h / 2, tx + w, ty + h / 2
            elif dy < 0:
                bx0, by0, bx1, by1 = tx - h / 2, ty - w, tx + h / 2, ty
            else:
                bx0, by0, bx1, by1 = tx - h / 2, ty, tx + h / 2, ty + w
            for (x0, y0, x1, y1) in placed_labels:
                if not (bx1 < x0 or bx0 > x1 or by1 < y0 or by0 > y1):
                    return None
            for (x0, y0, x1, y1) in comp_bboxes:
                if not (bx1 < x0 or bx0 > x1 or by1 < y0 or by0 > y1):
                    return None
            return (bx0, by0, bx1, by1)

        for step in range(2, 40):
            tx = ax + dx * step * 1.27
            ty = ay + dy * step * 1.27
            box = fits(tx, ty)
            if box is not None:
                placed_labels.append(box)
                if step > 0:
                    add_wire(ax, ay, tx, ty)
                return (tx, ty)
        # Fallback: 2 grid steps out, ignore collisions.
        tx = ax + dx * 2 * 1.27
        ty = ay + dy * 2 * 1.27
        if dx < 0:
            box = (tx - w, ty - h / 2, tx, ty + h / 2)
        elif dx > 0:
            box = (tx, ty - h / 2, tx + w, ty + h / 2)
        elif dy < 0:
            box = (tx - w / 2, ty - h, tx + w / 2, ty)
        else:
            box = (tx - w / 2, ty, tx + w / 2, ty + h)
        placed_labels.append(box)
        add_wire(ax, ay, tx, ty)
        return (tx, ty)

    for net in nets:
        net_name = net.get("name", "")
        port = net.get("port", "")
        net_pins = [p for p in net.get("pins", []) if "." in p]
        # The displayed label name
        label_name = port if port else net_name
        is_power = label_name == "GND" or label_name.startswith("+")

        # If this net was wired up via L-bends, drop the redundant per-pin
        # labels and place a single label at the junction. The wire makes
        # connectivity visually obvious; one label names the net.
        if id(net) in wired_nets and not is_power and not port:
            cx, cy = wired_nets[id(net)]
            lx, ly = reserve_label(cx, cy - 1.0, label_name)
            u_w = uid()
            label_blocks.append(
                f'  (label "{label_name}"\n'
                f'    (at {lx:.3f} {ly:.3f} 0)\n'
                f'    (effects (font (size 1.27 1.27)) (justify left bottom))\n'
                f'    (uuid "{u_w}")\n'
                f'  )'
            )
            continue

        for p in net_pins:
            if p not in pin_lookup:
                continue
            ax, ay, side = pin_lookup[p]
            if is_power:
                # Place a power port symbol at this pin
                safe = label_name.replace("+", "P").replace(".", "_")
                lib_id = "designgraph:power_GND" if label_name == "GND" else f"designgraph:power_{safe}"
                # Power symbol orientation: GND down (0°), positive up (0°). The pin is on the
                # local Y axis. We just place the symbol at the connection point.
                # For GND below the pin (rotation 0), the symbol's pin (at 0,0) needs to align
                # with our pin. Adjust placement based on side.
                rot = 270 if side == "L" else 90
                # Offset the power symbol slightly outside the pin endpoint
                u2 = uid()
                power_port_blocks.append(
                    f'  (symbol\n'
                    f'    (lib_id "{lib_id}")\n'
                    f'    (at {ax:.3f} {ay:.3f} 0)\n'
                    f'    (unit 1)\n'
                    f'    (exclude_from_sim no) (in_bom yes) (on_board yes) (dnp no)\n'
                    f'    (uuid "{u2}")\n'
                    f'    (property "Reference" "#PWR{u2[:4]}"\n'
                    f'      (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes))\n'
                    f'    )\n'
                    f'    (property "Value" "{label_name}"\n'
                    f'      (at {ax:.3f} {ay - 4.0 if label_name == "GND" else ay + 4.0:.3f} 0)\n'
                    f'      (effects (font (size 1.27 1.27)))\n'
                    f'    )\n'
                    f'  )'
                )
            else:
                # Push the label outward from the pin so it clears the body.
                lx, ly = place_pin_label(ax, ay, side, label_name)
                # Anchor sits OUTSIDE the body; angle/justify points text
                # back along the stub toward the pin so it doesn't extend
                # further outward into other elements.
                # Anchor is at the inner end of the label bbox; text trails
                # outward away from the body in the side direction.
                if side == 'L':
                    angle, justify = 0, "right"
                elif side == 'R':
                    angle, justify = 0, "left"
                elif side == 'U':
                    angle, justify = 270, "left"
                elif side == 'D':
                    angle, justify = 90, "left"
                else:
                    angle, justify = 0, "left"
                if port and port == label_name:
                    u3 = uid()
                    label_blocks.append(
                        f'  (global_label "{label_name}"\n'
                        f'    (shape bidirectional)\n'
                        f'    (at {lx:.3f} {ly:.3f} {angle})\n'
                        f'    (effects (font (size 1.27 1.27)) (justify {justify}))\n'
                        f'    (uuid "{u3}")\n'
                        f'  )'
                    )
                else:
                    u4 = uid()
                    label_blocks.append(
                        f'  (label "{label_name}"\n'
                        f'    (at {lx:.3f} {ly:.3f} {angle})\n'
                        f'    (effects (font (size 1.27 1.27)) (justify {justify}))\n'
                        f'    (uuid "{u4}")\n'
                        f'  )'
                    )

    # Title block
    title = sub.get("name", sheet_name)
    desc = sub.get("description", "")
    # Auto-size paper based on content height
    max_y = max((y + 30 for ref, (x, y, _) in placements.items()), default=200)
    paper = "A3" if max_y > 200 else "A4"

    body = f'''(kicad_sch
  (version 20231120)
  (generator "eeschema")
  (generator_version "9.0")
  (uuid "{uid()}")
  (paper "{paper}")
  (title_block
    (title "{title}")
    (date "2026-04-26")
    (rev "0.1")
    (company "kvm-board.dba.wtf")
    (comment 1 "{desc}")
  )
{lib_block}
{chr(10).join(instance_blocks)}
{chr(10).join(wire_blocks)}
{chr(10).join(junction_blocks)}
{chr(10).join(power_port_blocks)}
{chr(10).join(label_blocks)}
  (sheet_instances
    (path "/" (page "1"))
  )
)
'''
    return body, ref_bboxes


def parse_subcircuit(path: Path) -> dict:
    raw = tomllib.loads(path.read_text())
    sub = raw.get("subcircuit", {})
    return {
        "name": sub.get("name", path.stem),
        "description": sub.get("description", ""),
        "ports": dict(raw.get("ports", {})),
        "components": list(raw.get("component", [])),
        "nets": list(raw.get("net", [])),
    }


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("design_toml")
    p.add_argument("out_dir")
    p.add_argument("--prefix", default=None)
    args = p.parse_args()

    src = Path(args.design_toml)
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)

    raw = tomllib.loads(src.read_text())
    is_board = "imports" in raw
    prefix = args.prefix or raw.get("board", {}).get("name", src.stem)

    sheets: list[dict] = []
    if is_board:
        for sub_key, sub_rel in raw.get("imports", {}).items():
            sub_path = (src.parent / sub_rel).resolve()
            if not sub_path.exists():
                print(f"warn: {sub_path} missing, skipping", file=sys.stderr)
                continue
            sheets.append({"key": sub_key, "path": sub_path})
    elif "subcircuit" in raw:
        sheets.append({"key": src.stem, "path": src})
    else:
        print(f"error: {src} has neither [imports] nor [subcircuit]", file=sys.stderr)
        return 1

    for sheet in sheets:
        sub = parse_subcircuit(sheet["path"])
        text, ref_bboxes = build_schematic(sub, sheet["key"])
        out_file = out / f"{prefix}-{sheet['key']}.kicad_sch"
        out_file.write_text(text)
        bbox_file = out / f"{prefix}-{sheet['key']}.bboxes.json"
        bbox_file.write_text(json.dumps(ref_bboxes, indent=2))
        print(f"  wrote {out_file} ({sub['name']}, {len(sub['components'])} comp, {len(sub['nets'])} nets)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
