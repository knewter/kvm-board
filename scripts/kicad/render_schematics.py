#!/usr/bin/env python3
"""Generate KiCad schematics from TOML design files.

Reads the hierarchical TOML design and produces .kicad_sch files with
auto-laid-out symbols, wires, and labels. No hand-written coordinates needed.

Usage:
    .venv/bin/python render_schematics.py hardware/design/kehvm.toml
    .venv/bin/python render_schematics.py hardware/design/kehvm.toml --output-dir hardware/
"""
from __future__ import annotations

import argparse
import hashlib
import re
import sys
import tomllib
from dataclasses import dataclass, field
from pathlib import Path

# KiCad schematic grid = 1.27mm
GRID = 1.27


def snap(v: float) -> float:
    """Snap to KiCad 1.27mm grid."""
    return round(v / GRID) * GRID


def stable_uuid(seed: str) -> str:
    """Generate a deterministic UUID from a string seed."""
    h = hashlib.sha256(seed.encode()).hexdigest()
    return f"{h[:8]}-{h[8:12]}-4{h[13:16]}-a{h[17:20]}-{h[20:32]}"


def fmt(v: float) -> str:
    """Format coordinate with no trailing zeros."""
    return f"{v:.4f}".rstrip("0").rstrip(".")


@dataclass
class Component:
    ref: str
    value: str
    footprint: str
    symbol: str  # KiCad symbol library reference
    pins: dict[str, str] = field(default_factory=dict)  # pin_num → net_name


@dataclass
class SchematicSheet:
    name: str
    alias: str
    components: list[Component]
    nets: dict[str, list[tuple[str, str]]]  # net_name → [(ref, pin)]
    ports: dict[str, str]  # local_net → global_net


def load_design(design_path: Path) -> tuple[dict, list[SchematicSheet]]:
    """Load design TOML and return (board_info, sheets)."""
    with open(design_path, "rb") as f:
        board = tomllib.load(f)

    sheets = []
    for alias, rel in board.get("imports", {}).items():
        sub_path = design_path.parent / rel
        if not sub_path.exists():
            continue
        with open(sub_path, "rb") as f:
            sub = tomllib.load(f)

        components = []
        for comp in sub.get("component", []):
            # Guess symbol from footprint
            fp = comp.get("footprint", "")
            symbol = _guess_symbol(comp.get("ref", ""), fp, comp.get("value", ""))
            components.append(Component(
                ref=comp["ref"],
                value=comp.get("value", ""),
                footprint=fp,
                symbol=symbol,
            ))

        nets: dict[str, list[tuple[str, str]]] = {}
        ports: dict[str, str] = {}
        for net_def in sub.get("net", []):
            net_name = net_def["name"]
            pin_list = []
            for pin_ref in net_def.get("pins", []):
                parts = pin_ref.rsplit(".", 1)
                if len(parts) == 2:
                    pin_list.append((parts[0], parts[1]))
            nets[net_name] = pin_list
            port = net_def.get("port")
            if port:
                ports[net_name] = port

        sheets.append(SchematicSheet(
            name=sub.get("name", alias),
            alias=alias,
            components=components,
            nets=nets,
            ports=ports,
        ))

    return board, sheets


def _guess_symbol(ref: str, footprint: str, value: str) -> str:
    """Guess KiCad symbol library reference from component info."""
    r = ref[0] if ref else ""
    if r == "R": return "Device:R"
    if r == "C": return "Device:C"
    if r == "L": return "Device:L"
    if r == "D": return "Device:LED" if "led" in value.lower() else "Device:D"
    if r == "Q": return "Device:Q_NPN_BCE"
    if r == "U":
        if "ams1117" in value.lower(): return "Regulator_Linear:AMS1117-3.3"
        if "usb2514" in value.lower(): return "custom:USB2514B"
        if "tc358" in value.lower(): return "custom:TC358743XBG"
        return "Device:IC"
    if r == "J":
        fp_lower = footprint.lower()
        if "pinheader" in fp_lower: return "Connector_Generic:Conn_02x20_Odd_Even"
        if "usb_c" in fp_lower: return "Connector:USB_C_Receptacle_USB2.0"
        if "usb_a" in fp_lower: return "Connector:USB_A"
        if "rj45" in fp_lower: return "Connector:RJ45"
        if "hdmi" in fp_lower: return "Connector:HDMI_A"
        return "Connector_Generic:Conn_01x02"
    if r == "X": return "Device:Crystal"
    if "FB" in ref: return "Device:Ferrite_Bead"
    return "Device:R"  # fallback


def render_sheet(sheet: SchematicSheet, page_size: str = "A4") -> str:
    """Render a schematic sheet to KiCad .kicad_sch format.

    Auto-layouts components in a grid with net labels connecting pins.
    """
    lines = []
    uid = stable_uuid(f"sheet-{sheet.alias}")

    # Header
    lines.append(f'(kicad_sch (version 20231120) (generator "toml-renderer")')
    lines.append(f'  (uuid "{uid}")')
    lines.append(f'  (paper "{page_size}")')
    lines.append("")

    # Library symbols section (simplified)
    lines.append("  (lib_symbols")
    seen_symbols = set()
    for comp in sheet.components:
        if comp.symbol not in seen_symbols:
            seen_symbols.add(comp.symbol)
            lines.append(f'    (symbol "{comp.symbol}" (pin_names (offset 0.254)) (in_bom yes) (on_board yes)')
            lines.append(f'      (symbol "{comp.symbol}_0_1"')
            lines.append(f'        (rectangle (start -1.27 -1.27) (end 1.27 1.27) (stroke (width 0) (type default)) (fill (type background)))')
            lines.append(f"      )")
            lines.append(f"    )")
    lines.append("  )")
    lines.append("")

    # Place components in a grid
    cols = max(1, int(len(sheet.components) ** 0.5) + 1)
    spacing_x = snap(25.0)
    spacing_y = snap(20.0)
    start_x = snap(30.0)
    start_y = snap(30.0)

    for i, comp in enumerate(sheet.components):
        col = i % cols
        row = i // cols
        x = start_x + col * spacing_x
        y = start_y + row * spacing_y
        comp_uid = stable_uuid(f"{sheet.alias}.{comp.ref}")

        lines.append(f'  (symbol (lib_id "{comp.symbol}") (at {fmt(x)} {fmt(y)} 0) (unit 1)')
        lines.append(f'    (in_bom yes) (on_board yes) (dnp no)')
        lines.append(f'    (uuid "{comp_uid}")')
        lines.append(f'    (property "Reference" "{comp.ref}" (at {fmt(x)} {fmt(y - 2.54)} 0)')
        lines.append(f"      (effects (font (size 1.27 1.27)))")
        lines.append(f"    )")
        lines.append(f'    (property "Value" "{comp.value}" (at {fmt(x)} {fmt(y + 2.54)} 0)')
        lines.append(f"      (effects (font (size 1.27 1.27)))")
        lines.append(f"    )")
        lines.append(f'    (property "Footprint" "{comp.footprint}" (at {fmt(x)} {fmt(y)} 0)')
        lines.append(f"      (effects (font (size 1.27 1.27)) hide)")
        lines.append(f"    )")
        lines.append(f"  )")
        lines.append("")

    # Add net labels for each net
    label_y = start_y + ((len(sheet.components) // cols) + 2) * spacing_y
    for i, (net_name, pins) in enumerate(sheet.nets.items()):
        lx = start_x + (i % 8) * spacing_x * 0.6
        ly = label_y + (i // 8) * snap(5.0)
        label_uid = stable_uuid(f"{sheet.alias}.label.{net_name}")

        is_global = net_name in sheet.ports
        if is_global:
            display_name = sheet.ports[net_name]
            lines.append(f'  (global_label "{display_name}" (shape passive) (at {fmt(lx)} {fmt(ly)} 0)')
        else:
            lines.append(f'  (label "{net_name}" (at {fmt(lx)} {fmt(ly)} 0)')

        lines.append(f"    (effects (font (size 1.27 1.27)))")
        lines.append(f'    (uuid "{label_uid}")')
        lines.append(f"  )")

    lines.append(")")
    return "\n".join(lines) + "\n"


def render_top_level(board: dict, sheets: list[SchematicSheet], page_size: str = "A3") -> str:
    """Render the top-level hierarchical schematic."""
    lines = []
    uid = stable_uuid("top-level")

    lines.append(f'(kicad_sch (version 20231120) (generator "toml-renderer")')
    lines.append(f'  (uuid "{uid}")')
    lines.append(f'  (paper "{page_size}")')
    lines.append("")
    lines.append("  (lib_symbols)")
    lines.append("")

    # Title block
    board_info = board.get("board", {})
    lines.append("  (title_block")
    lines.append(f'    (title "{board_info.get("name", "Board")}")')
    lines.append(f'    (rev "{board_info.get("revision", "0.1")}")')
    lines.append(f'    (comment 1 "{board_info.get("description", "")}")')
    lines.append("  )")
    lines.append("")

    # Sheet instances
    cols = max(1, int(len(sheets) ** 0.5) + 1)
    sheet_w = snap(80.0)
    sheet_h = snap(25.0)
    gap_x = snap(10.0)
    gap_y = snap(10.0)
    start_x = snap(30.0)
    start_y = snap(40.0)

    for i, sheet in enumerate(sheets):
        col = i % cols
        row = i // cols
        x = start_x + col * (sheet_w + gap_x)
        y = start_y + row * (sheet_h + gap_y)
        sheet_uid = stable_uuid(f"sheet-block-{sheet.alias}")
        filename = f"{sheet.alias}.kicad_sch"

        lines.append(f"  (sheet (at {fmt(x)} {fmt(y)}) (size {fmt(sheet_w)} {fmt(sheet_h)})")
        lines.append(f"    (stroke (width 0.0001) (type solid) (color 0 0 0 0))")
        lines.append(f"    (fill (color 0 0 0 0.0000))")
        lines.append(f'    (uuid "{sheet_uid}")')
        lines.append(f'    (property "Sheetname" "{sheet.name}" (at {fmt(x)} {fmt(y - 1.27)} 0)')
        lines.append(f"      (effects (font (size 1.27 1.27)))")
        lines.append(f"    )")
        lines.append(f'    (property "Sheetfile" "{filename}" (at {fmt(x)} {fmt(y + sheet_h + 1.27)} 0)')
        lines.append(f"      (effects (font (size 1.27 1.27)))")
        lines.append(f"    )")

        # Sheet pins for ports
        pin_y = y + snap(3.0)
        for port_local, port_global in sheet.ports.items():
            pin_uid = stable_uuid(f"sheetpin-{sheet.alias}-{port_global}")
            lines.append(f'    (pin "{port_global}" input (at {fmt(x)} {fmt(pin_y)} 0)')
            lines.append(f"      (effects (font (size 1.27 1.27)))")
            lines.append(f'      (uuid "{pin_uid}")')
            lines.append(f"    )")
            pin_y += snap(2.0)

        lines.append(f"  )")
        lines.append("")

    lines.append(")")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description="Generate KiCad schematics from TOML design")
    parser.add_argument("design", help="Path to design TOML file")
    parser.add_argument("--output-dir", "-o", default=None,
                        help="Output directory (default: same as design's parent's parent)")
    args = parser.parse_args()

    design_path = Path(args.design).resolve()
    board, sheets = load_design(design_path)

    output_dir = Path(args.output_dir) if args.output_dir else design_path.parent.parent
    output_dir.mkdir(parents=True, exist_ok=True)

    board_info = board.get("board", {})
    board_name = board_info.get("name", design_path.stem).lower().replace(" ", "-")

    # Find project name from .kicad_pro if available
    pro_files = list(output_dir.glob("*.kicad_pro"))
    if pro_files:
        board_name = pro_files[0].stem

    # Render top-level schematic
    top_sch = render_top_level(board, sheets)
    top_path = output_dir / f"{board_name}.kicad_sch"
    top_path.write_text(top_sch)
    print(f"  Written {len(top_sch):,} bytes → {top_path}")

    # Render each sub-sheet
    for sheet in sheets:
        sheet_sch = render_sheet(sheet)
        sheet_path = output_dir / f"{sheet.alias}.kicad_sch"
        sheet_path.write_text(sheet_sch)
        print(f"  Written {len(sheet_sch):,} bytes → {sheet_path}")

    print(f"\nGenerated {len(sheets) + 1} schematics in {output_dir}")


if __name__ == "__main__":
    main()
