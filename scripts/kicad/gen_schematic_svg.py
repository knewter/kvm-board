#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = []
# ///
"""Render a designgraph subcircuit (.toml) as a schematic-style SVG via graphviz.

The Rust designgraph pipeline produces .kicad_pcb files but its kicad_sch
exporter is a placeholder (`pub fn placeholder() {}`). This script fills the
gap with a logical schematic: each component is a box showing refdes / value /
MPN with pins on the edges, and nets are drawn as orthogonal edges between
the pins they connect.

Usage:
    gen_schematic_svg.py <design_toml> <out_dir> [--prefix <name>]

For a hierarchical board TOML (with [imports]), one SVG per imported
subcircuit is written to <out_dir>/<name>-<sub>.svg. For a single subcircuit
TOML, one SVG named <out_dir>/<name>.svg is written.
"""
from __future__ import annotations

import argparse
import hashlib
import shutil
import subprocess
import sys
import tomllib
from pathlib import Path


# Color palette by component letter prefix
PALETTE = {
    "J": ("#a3d977", "#1f3d10"),  # connectors — green
    "U": ("#8be1ff", "#10303f"),  # ICs — cyan
    "Q": ("#ffd966", "#3a2c0a"),  # transistors — amber
    "D": ("#f88379", "#3a140a"),  # diodes/LEDs — red
    "R": ("#c9a3e6", "#251736"),  # resistors — violet
    "C": ("#e1c89c", "#36260f"),  # caps — tan
    "L": ("#9cd0c1", "#10281f"),  # inductors — teal
    "Y": ("#ffa6c8", "#36141f"),  # crystals — pink
}

POWER_NETS = {"+5V", "+3V3", "+12V", "+1V8", "+1V2", "+2V5", "VBAT", "GND",
              "VCC", "VDD", "VSS"}


def color_for(ref: str) -> tuple[str, str]:
    letter = "".join(c for c in ref if c.isalpha())
    return PALETTE.get(letter[:1], ("#cccccc", "#222222"))


def parse_subcircuit(path: Path) -> dict:
    raw = tomllib.loads(path.read_text())
    sub = raw.get("subcircuit", {})
    return {
        "name": sub.get("name", path.stem),
        "description": sub.get("description", ""),
        "ports": dict(raw.get("ports", {})),
        "components": list(raw.get("component", [])),
        "nets": list(raw.get("net", [])),
        "source": str(path),
    }


def build_dot(sub: dict, slug: str) -> str:
    name = sub["name"]
    desc = sub["description"]
    ports = sub["ports"]
    components = sub["components"]
    nets = sub["nets"]

    # Group components by row in the order they appear (~3 per row)
    rows: list[list[dict]] = []
    for i, c in enumerate(components):
        if i % 4 == 0:
            rows.append([])
        rows[-1].append(c)

    lines: list[str] = []
    lines.append(f'digraph "{name}" {{')
    lines.append('  graph [bgcolor="#0e0e14", fontname="JetBrains Mono", fontsize=11, rankdir=LR, compound=true, splines=ortho, nodesep=0.4, ranksep=0.8, pad=0.4]')
    lines.append('  node [shape=plaintext, fontname="JetBrains Mono", fontsize=10]')
    lines.append('  edge [color="#a98ad8", fontname="JetBrains Mono", fontsize=8, fontcolor="#a98ad8", arrowhead=none, penwidth=1.1]')

    # Title block
    safe_desc = desc.replace('"', '\\"')
    lines.append(
        f'  label=<<TABLE BORDER="0" CELLBORDER="0">'
        f'<TR><TD ALIGN="LEFT"><FONT COLOR="#a3d977" POINT-SIZE="14"><B>{name}</B></FONT></TD></TR>'
        f'<TR><TD ALIGN="LEFT"><FONT COLOR="#9090b0" POINT-SIZE="9">{safe_desc}</FONT></TD></TR>'
        f'</TABLE>>'
    )
    lines.append('  labelloc="t"')
    lines.append('  fontcolor="#cccccc"')

    # Component nodes
    for c in components:
        ref = c.get("ref", "?")
        value = c.get("value", "")
        mpn = c.get("mpn", "")
        pins = c.get("pins", {})  # may be missing for passives
        stroke, fill = color_for(ref)

        # Build the component table — refdes header, value, mpn, then pin rows
        node_id = f"comp_{ref}"
        rows_html = []
        # Header row: refdes + value
        rows_html.append(
            f'<TR><TD COLSPAN="2" BGCOLOR="{stroke}" ALIGN="CENTER">'
            f'<FONT COLOR="#0e0e14"><B>{ref}</B>  &#160;{value}</FONT></TD></TR>'
        )
        if mpn:
            rows_html.append(
                f'<TR><TD COLSPAN="2" BGCOLOR="{fill}" ALIGN="CENTER">'
                f'<FONT POINT-SIZE="8" COLOR="#cccccc">{mpn}</FONT></TD></TR>'
            )

        # Determine pins list: prefer explicit; otherwise infer from net entries
        pin_keys: list[str] = []
        if pins:
            pin_keys = list(pins.keys())
        else:
            # Infer pins from nets that mention this ref
            seen: set[str] = set()
            for n in nets:
                for p in n.get("pins", []):
                    if "." in p:
                        r, num = p.split(".", 1)
                        if r == ref and num not in seen:
                            seen.add(num)
                            pin_keys.append(num)
        try:
            pin_keys.sort(key=lambda s: int(s))
        except ValueError:
            pin_keys.sort()

        for pk in pin_keys:
            pname = pins.get(pk, "")
            label_cell = f'<FONT POINT-SIZE="8" COLOR="#909090">{pname}</FONT>' if pname else ""
            rows_html.append(
                f'<TR><TD PORT="p{pk}" BGCOLOR="{fill}" ALIGN="LEFT" CELLPADDING="3">'
                f'<FONT COLOR="#cccccc"><B>{pk}</B></FONT></TD>'
                f'<TD BGCOLOR="{fill}" ALIGN="LEFT">{label_cell}</TD></TR>'
            )

        table = (
            f'<<TABLE BORDER="0" CELLBORDER="0" CELLSPACING="0">'
            + "".join(rows_html)
            + "</TABLE>>"
        )
        lines.append(f'  {node_id} [label={table}]')

    # Edges: for each net, connect every pair of pins. Power/ground nets use
    # virtual rails (anchor nodes) instead of N×N spaghetti.
    rail_nodes: dict[str, str] = {}
    for n in nets:
        net_name = n.get("name", "?")
        port = n.get("port", "")
        net_pins = [p for p in n.get("pins", []) if "." in p]
        net_label = port if port else net_name
        is_power = net_label in POWER_NETS or net_label.startswith("+")

        if is_power:
            rail_id = rail_nodes.get(net_label)
            if rail_id is None:
                rail_id = f"rail_{hashlib.sha1(net_label.encode()).hexdigest()[:8]}"
                rail_nodes[net_label] = rail_id
                color = "#ff8866" if net_label == "GND" else "#ffd966"
                lines.append(
                    f'  {rail_id} [shape=box, style="rounded,filled", '
                    f'fillcolor="#1a1a22", color="{color}", penwidth=1.3, '
                    f'fontcolor="{color}", label=" {net_label} "]'
                )
            for pin in net_pins:
                ref, num = pin.split(".", 1)
                lines.append(f'  comp_{ref}:p{num} -> {rail_id} [color="{color}", fontcolor="{color}", arrowhead=none]')
            continue

        # Signal net: pairwise edges if 2+ pins
        if len(net_pins) >= 2:
            lbl = net_label if net_label not in {"", "?"} else ""
            anchor = net_pins[0]
            ref0, num0 = anchor.split(".", 1)
            for other in net_pins[1:]:
                ref1, num1 = other.split(".", 1)
                lines.append(
                    f'  comp_{ref0}:p{num0} -> comp_{ref1}:p{num1} '
                    f'[label=" {lbl} "]'
                )

    lines.append("}")
    return "\n".join(lines)


def render_dot(dot_src: str, out_path: Path) -> None:
    proc = subprocess.run(
        ["dot", "-Tsvg", "-o", str(out_path)],
        input=dot_src.encode(),
        capture_output=True,
    )
    if proc.returncode != 0:
        raise RuntimeError(
            f"graphviz failed (exit {proc.returncode}): {proc.stderr.decode()}"
        )


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("design_toml", help="board TOML (with [imports]) or single subcircuit TOML")
    p.add_argument("out_dir", help="directory to write SVG files into")
    p.add_argument("--prefix", default=None, help="filename prefix for output SVGs (default: derived from board name)")
    args = p.parse_args()

    if not shutil.which("dot"):
        print("error: graphviz `dot` not found in PATH", file=sys.stderr)
        return 1

    src = Path(args.design_toml)
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)

    raw = tomllib.loads(src.read_text())
    is_board = "imports" in raw or "board" in raw and "subcircuit" not in raw
    prefix = args.prefix or raw.get("board", {}).get("name", src.stem)

    sheets: list[dict] = []
    if is_board:
        imports = raw.get("imports", {})
        for sub_key, sub_rel in imports.items():
            sub_path = (src.parent / sub_rel).resolve()
            if not sub_path.exists():
                print(f"warn: {sub_path} not found, skipping", file=sys.stderr)
                continue
            sheets.append({"key": sub_key, "path": sub_path})
    elif "subcircuit" in raw:
        sheets.append({"key": src.stem, "path": src})
    else:
        print(f"error: {src} has neither [imports] nor [subcircuit]", file=sys.stderr)
        return 1

    written = []
    for sheet in sheets:
        sub = parse_subcircuit(sheet["path"])
        dot_src = build_dot(sub, prefix)
        out_file = out / f"{prefix}-{sheet['key']}.svg"
        render_dot(dot_src, out_file)
        written.append((sheet["key"], sub["name"], out_file))
        print(f"  wrote {out_file} ({sub['name']}, {len(sub['components'])} components, {len(sub['nets'])} nets)")

    return 0


if __name__ == "__main__":
    sys.exit(main())
