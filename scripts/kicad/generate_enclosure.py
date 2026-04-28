#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = [
#   "turbocase==1.8.0",
#   "svgwrite>=1.4",
# ]
# ///
"""Generate a TurboCase enclosure from a KiCad PCB.

The pipeline's source PCB stays untouched. This script writes a derived
``*.turbocase.kicad_pcb`` with the mechanical annotations TurboCase expects:

* User.6: case inner outline
* User.7: lid holes/features
* Height/Footprint properties on edge connectors
* optional synthetic corner mounting-hole footprints from site enclosure data

Then it runs TurboCase to produce OpenSCAD and an optional SVG preview.
"""
from __future__ import annotations

import argparse
import hashlib
import re
import shutil
import subprocess
import sys
import tomllib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable

ROOT = Path(__file__).resolve().parent.parent.parent

USER_LAYER_IDS = {
    "User.6": 55,
    "User.7": 56,
}

GRAPHIC_BLOCK_RE = re.compile(r"\((gr_line|gr_rect|gr_circle|gr_arc|gr_poly)\b")
FOOTPRINT_BLOCK_RE = re.compile(r'\(footprint\s+"([^"]+)"')
PROPERTY_RE = re.compile(r'\(property\s+"([^"]+)"\s+"([^"]*)"')
REF_RE = re.compile(r'\(property\s+"Reference"\s+"([^"]+)"')
AT_RE = re.compile(r'\(at\s+([-+0-9.]+)\s+([-+0-9.]+)(?:\s+([-+0-9.]+))?')
LAYER_RE = re.compile(r'\(layer\s+"([^"]+)"\)')
POINT_RE = re.compile(
    r'\((start|end|mid|center)\s+([-+0-9.]+)\s+([-+0-9.]+)\)'
)
XY_RE = re.compile(r'\(xy\s+([-+0-9.]+)\s+([-+0-9.]+)\)')


@dataclass
class EnclosureConfig:
    margin_mm: float = 3.0
    pcb_thickness_mm: float | None = None
    mount_inset_mm: float | None = None
    mount_dia_mm: float | None = None
    hole_dia_mm: float | None = None
    dimensions_mm: tuple[float, float] | None = None
    edge_refs: set[str] = field(default_factory=set)
    edge_sides: dict[str, str] = field(default_factory=dict)


@dataclass
class PrepareResult:
    prepared_pcb: Path
    case_bounds: tuple[float, float, float, float]
    connector_heights: dict[str, float]
    synthetic_mounts: int


def fmt(value: float) -> str:
    return f"{value:.4f}"


def q(value: str) -> str:
    return value.replace("\\", "\\\\").replace('"', '\\"')


def stable_uuid(seed: str) -> str:
    digest = hashlib.sha256(seed.encode("utf-8")).hexdigest()
    return f"{digest[:8]}-{digest[8:12]}-4{digest[13:16]}-a{digest[17:20]}-{digest[20:32]}"


def find_matching_close(text: str, open_idx: int) -> int:
    depth = 0
    in_string = False
    escaped = False
    for idx in range(open_idx, len(text)):
        ch = text[idx]
        if in_string:
            if ch == "\\" and not escaped:
                escaped = True
                continue
            if ch == '"' and not escaped:
                in_string = False
            escaped = False
            continue
        if ch == '"':
            in_string = True
        elif ch == "(":
            depth += 1
        elif ch == ")":
            depth -= 1
            if depth == 0:
                return idx
    raise ValueError(f"unbalanced S-expression starting at byte {open_idx}")


def iter_blocks(text: str, pattern: re.Pattern[str]) -> Iterable[tuple[int, int, str]]:
    for match in pattern.finditer(text):
        start = match.start()
        end = find_matching_close(text, start) + 1
        yield start, end, text[start:end]


def load_toml(path: Path | None) -> dict:
    if path is None or not path.exists():
        return {}
    with path.open("rb") as handle:
        return tomllib.load(handle)


def infer_project_toml(pcb_path: Path) -> Path | None:
    try:
        rel = pcb_path.resolve().relative_to(ROOT)
    except ValueError:
        return None
    parts = rel.parts
    if parts[:1] == ("hardware",) and pcb_path.name.startswith("kvm-carrier"):
        return ROOT / "site" / "src" / "projects" / "kvm-board.toml"
    if len(parts) >= 4 and parts[:2] == ("hardware", "design"):
        slug = parts[2]
        candidate = ROOT / "site" / "src" / "projects" / f"{slug}.toml"
        return candidate if candidate.exists() else None
    return None


def infer_constraints_toml(pcb_path: Path) -> Path | None:
    try:
        rel = pcb_path.resolve().relative_to(ROOT)
    except ValueError:
        return None
    parts = rel.parts
    if parts[:1] == ("hardware",) and pcb_path.name.startswith("kvm-carrier"):
        return ROOT / "hardware" / "constraints.toml"
    if len(parts) >= 4 and parts[:2] == ("hardware", "design"):
        candidate = ROOT / "hardware" / "design" / parts[2] / "constraints.toml"
        return candidate if candidate.exists() else None
    return None


def config_from_files(project_toml: Path | None, constraints_toml: Path | None) -> EnclosureConfig:
    project = load_toml(project_toml)
    constraints = load_toml(constraints_toml)

    mech = project.get("mech", {}) if isinstance(project.get("mech", {}), dict) else {}
    enc = mech.get("enclosure", {}) if isinstance(mech.get("enclosure", {}), dict) else {}
    dims = mech.get("dimensions_mm")

    cfg = EnclosureConfig()
    if isinstance(enc.get("margin_mm"), (int, float)):
        cfg.margin_mm = float(enc["margin_mm"])
    if isinstance(enc.get("pcb_thickness_mm"), (int, float)):
        cfg.pcb_thickness_mm = float(enc["pcb_thickness_mm"])
    if isinstance(enc.get("mount_inset_mm"), (int, float)):
        cfg.mount_inset_mm = float(enc["mount_inset_mm"])
    if isinstance(enc.get("mount_dia_mm"), (int, float)):
        cfg.mount_dia_mm = float(enc["mount_dia_mm"])
    if isinstance(enc.get("hole_dia_mm"), (int, float)):
        cfg.hole_dia_mm = float(enc["hole_dia_mm"])
    if isinstance(dims, list) and len(dims) >= 2:
        cfg.dimensions_mm = (float(dims[0]), float(dims[1]))

    edge_refs: set[str] = set()
    for edge in constraints.get("edges", []):
        if isinstance(edge, dict) and isinstance(edge.get("ref"), str):
            ref = edge["ref"].rsplit(".", 1)[-1]
            edge_refs.add(ref)
            if isinstance(edge.get("side"), str):
                cfg.edge_sides[ref] = edge["side"]
    cfg.edge_refs = edge_refs
    return cfg


def apply_cli_overrides(cfg: EnclosureConfig, args: argparse.Namespace) -> EnclosureConfig:
    if args.margin is not None:
        cfg.margin_mm = args.margin
    if args.pcb_thickness is not None:
        cfg.pcb_thickness_mm = args.pcb_thickness
    if args.mount_inset is not None:
        cfg.mount_inset_mm = args.mount_inset
    if args.mount_dia is not None:
        cfg.mount_dia_mm = args.mount_dia
    if args.hole_dia is not None:
        cfg.hole_dia_mm = args.hole_dia
    return cfg


def edge_bounds(text: str, fallback_dimensions: tuple[float, float] | None = None) -> tuple[float, float, float, float]:
    """Compute Edge.Cuts bounding box by walking the parsed sexpr tree.

    Layer match is structural — only shapes whose direct (layer "...") child
    is "Edge.Cuts" contribute. gr_circle expands to its bounding box (center
    +/- radius). gr_line/gr_rect/gr_arc contribute their start/end/mid/center
    coords. gr_poly contributes its (xy …) points.
    """
    from sexpr import Symbol, parse as parse_sexpr_typed

    points: list[tuple[float, float]] = []
    try:
        tree = parse_sexpr_typed(text)
    except ValueError:
        tree = None

    def _flt(node):
        try:
            return float(node.name) if isinstance(node, Symbol) else float(node)
        except (ValueError, AttributeError):
            return None

    def _xy(a, b):
        ax, bx = _flt(a), _flt(b)
        return (ax, bx) if ax is not None and bx is not None else None

    if isinstance(tree, list):
        for node in tree:
            if not isinstance(node, list) or not node:
                continue
            head = node[0]
            if not isinstance(head, Symbol) or not head.name.startswith("gr_"):
                continue
            kind = head.name
            if kind not in ("gr_line", "gr_rect", "gr_arc", "gr_circle", "gr_poly"):
                continue
            layer = ""
            center_pt = None
            end_pt = None
            local_pts: list[tuple[float, float]] = []
            for child in node[1:]:
                if not isinstance(child, list) or not child:
                    continue
                tag = child[0]
                if not isinstance(tag, Symbol):
                    continue
                if tag.name == "layer" and len(child) >= 2 and isinstance(child[1], str):
                    layer = child[1]
                elif tag.name in ("start", "end", "mid", "center") and len(child) >= 3:
                    pt = _xy(child[1], child[2])
                    if pt is None:
                        continue
                    if tag.name == "center":
                        center_pt = pt
                    if tag.name == "end" and kind == "gr_circle":
                        end_pt = pt
                    local_pts.append(pt)
                elif tag.name == "pts":
                    for pt_node in child[1:]:
                        if (isinstance(pt_node, list) and pt_node
                                and isinstance(pt_node[0], Symbol)
                                and pt_node[0].name == "xy"
                                and len(pt_node) >= 3):
                            xy = _xy(pt_node[1], pt_node[2])
                            if xy is not None:
                                local_pts.append(xy)
                elif tag.name == "xy" and len(child) >= 3:
                    xy = _xy(child[1], child[2])
                    if xy is not None:
                        local_pts.append(xy)
            if layer != "Edge.Cuts":
                continue
            if kind == "gr_circle" and center_pt and end_pt:
                cx, cy = center_pt
                ex, ey = end_pt
                radius = ((ex - cx) ** 2 + (ey - cy) ** 2) ** 0.5
                points.extend([(cx - radius, cy - radius), (cx + radius, cy + radius)])
                continue
            points.extend(local_pts)

    if not points and fallback_dimensions is not None:
        w, h = fallback_dimensions
        points = [(0.0, 0.0), (w, h)]
    if not points:
        raise ValueError("could not find Edge.Cuts geometry or fallback dimensions")

    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    return min(xs), min(ys), max(xs), max(ys)


def ensure_user_layers(text: str) -> str:
    layers_m = re.search(r"\(\s*layers\b", text)
    if not layers_m:
        return text
    start = layers_m.start()
    end = find_matching_close(text, start)
    block = text[start:end]

    insert_lines: list[str] = []
    for name, layer_id in USER_LAYER_IDS.items():
        if f'"{name}"' not in block:
            insert_lines.append(f'    ({layer_id} "{name}" user)\n')
    if not insert_lines:
        return text
    return text[:end] + "".join(insert_lines) + text[end:]


def insert_before_first_footprint(text: str, items: str) -> str:
    match = FOOTPRINT_BLOCK_RE.search(text)
    if match:
        return text[:match.start()] + items + "\n" + text[match.start():]
    close = text.rfind(")")
    if close < 0:
        raise ValueError("PCB file has no top-level closing paren")
    return text[:close] + items + "\n" + text[close:]


def insert_before_final_paren(text: str, items: str) -> str:
    close = text.rfind(")")
    if close < 0:
        raise ValueError("PCB file has no top-level closing paren")
    return text[:close] + "\n" + items.rstrip() + "\n" + text[close:]


def render_case_outline(bounds: tuple[float, float, float, float], margin: float) -> str:
    x0, y0, x1, y1 = bounds
    ex0, ey0, ex1, ey1 = x0 - margin, y0 - margin, x1 + margin, y1 + margin
    return f'''  (gr_rect
    (start {fmt(ex0)} {fmt(ey0)})
    (end {fmt(ex1)} {fmt(ey1)})
    (stroke (width 0.05) (type default))
    (fill no)
    (layer "User.6")
    (uuid "{stable_uuid(f"turbocase-outline-{ex0}-{ey0}-{ex1}-{ey1}")}")
  )'''


def property_block(name: str, value: str, seed: str) -> str:
    return f'''\t\t(property "{q(name)}" "{q(value)}"
\t\t\t(at 0 0 0)
\t\t\t(unlocked yes)
\t\t\t(layer "F.Fab")
\t\t\t(hide yes)
\t\t\t(uuid "{stable_uuid(seed)}")
\t\t\t(effects
\t\t\t\t(font
\t\t\t\t\t(size 1.27 1.27)
\t\t\t\t\t(thickness 0.15)
\t\t\t\t)
\t\t\t)
\t\t)'''


def set_property(block: str, name: str, value: str, seed: str) -> str:
    prop_m = re.search(rf'\(property\s+"{re.escape(name)}"\s+"([^"]*)"', block)
    if prop_m:
        return block[: prop_m.start(1)] + q(value) + block[prop_m.end(1) :]

    insert = property_block(name, value, seed)
    attr_m = re.search(r"\n\s*\(attr\b", block)
    if attr_m:
        return block[: attr_m.start()] + "\n" + insert + block[attr_m.start() :]

    fp_m = re.search(r"\n\s*\(fp_", block)
    if fp_m:
        return block[: fp_m.start()] + "\n" + insert + block[fp_m.start() :]

    close = block.rfind(")")
    return block[:close] + "\n" + insert + "\n" + block[close:]


def has_property(block: str, name: str) -> bool:
    return re.search(rf'\(property\s+"{re.escape(name)}"\s+"', block) is not None


def footprint_at(block: str) -> tuple[float, float, float]:
    """Return the footprint's OWN (at X Y [rot]) — direct child only."""
    from sexpr import Symbol, parse as parse_sexpr_typed
    try:
        tree = parse_sexpr_typed(block)
    except ValueError:
        return 0.0, 0.0, 0.0
    if not (isinstance(tree, list) and tree
            and isinstance(tree[0], Symbol) and tree[0].name == "footprint"):
        return 0.0, 0.0, 0.0
    for child in tree[2:]:
        if (isinstance(child, list) and child
                and isinstance(child[0], Symbol) and child[0].name == "at"
                and len(child) >= 3):
            try:
                ax = float(child[1].name) if isinstance(child[1], Symbol) else float(child[1])
                ay = float(child[2].name) if isinstance(child[2], Symbol) else float(child[2])
            except (ValueError, AttributeError):
                continue
            arot = 0.0
            if len(child) >= 4:
                try:
                    arot = float(child[3].name) if isinstance(child[3], Symbol) else float(child[3])
                except (ValueError, AttributeError):
                    pass
            return ax, ay, arot
    return 0.0, 0.0, 0.0


def fab_bounds(block: str) -> tuple[float, float, float, float] | None:
    """Bounding box of (fp_line / fp_rect) shapes on F.Fab — tree walk."""
    from sexpr import Symbol, parse as parse_sexpr_typed
    try:
        tree = parse_sexpr_typed(block)
    except ValueError:
        return None
    if not isinstance(tree, list):
        return None

    xs: list[float] = []
    ys: list[float] = []
    for child in tree[2:]:
        if not (isinstance(child, list) and child
                and isinstance(child[0], Symbol) and child[0].name in ("fp_line", "fp_rect")):
            continue
        layer = ""
        start_pt = end_pt = None
        for c in child[1:]:
            if not isinstance(c, list) or not c:
                continue
            ct = c[0]
            if not isinstance(ct, Symbol):
                continue
            if ct.name == "layer" and len(c) >= 2 and isinstance(c[1], str):
                layer = c[1]
            elif ct.name == "start" and len(c) >= 3:
                try:
                    sx = float(c[1].name) if isinstance(c[1], Symbol) else float(c[1])
                    sy = float(c[2].name) if isinstance(c[2], Symbol) else float(c[2])
                    start_pt = (sx, sy)
                except (ValueError, AttributeError):
                    pass
            elif ct.name == "end" and len(c) >= 3:
                try:
                    ex = float(c[1].name) if isinstance(c[1], Symbol) else float(c[1])
                    ey = float(c[2].name) if isinstance(c[2], Symbol) else float(c[2])
                    end_pt = (ex, ey)
                except (ValueError, AttributeError):
                    pass
        if layer != "F.Fab" or not start_pt or not end_pt:
            continue
        xs.extend([start_pt[0], end_pt[0]])
        ys.extend([start_pt[1], end_pt[1]])
    if not xs or not ys:
        return None
    return min(xs), min(ys), max(xs), max(ys)


def local_outward_axis(side: str, rotation: float) -> tuple[str, int]:
    outward = {
        "top": (0.0, -1.0),
        "bottom": (0.0, 1.0),
        "left": (-1.0, 0.0),
        "right": (1.0, 0.0),
    }.get(side)
    if outward is None:
        return "y", 1

    # TurboCase rotates footprint-local connector bounds by -rotation in SCAD.
    # Convert the board-space outward vector back into the footprint-local frame.
    import math

    theta = math.radians(rotation)
    gx, gy = outward
    lx = math.cos(theta) * gx - math.sin(theta) * gy
    ly = math.sin(theta) * gx + math.cos(theta) * gy
    if abs(lx) > abs(ly):
        return "x", 1 if lx > 0 else -1
    return "y", 1 if ly > 0 else -1


def extend_fab_bounds_to_edge(block: str, side: str, extension: float) -> str:
    bounds = fab_bounds(block)
    if bounds is None:
        return block

    min_x, min_y, max_x, max_y = bounds
    _x, _y, rotation = footprint_at(block)
    axis, sign = local_outward_axis(side, rotation)
    if axis == "x" and sign < 0:
        min_x -= extension
    elif axis == "x":
        max_x += extension
    elif sign < 0:
        min_y -= extension
    else:
        max_y += extension

    rect = f'''
\t\t(fp_rect
\t\t\t(start {fmt(min_x)} {fmt(min_y)})
\t\t\t(end {fmt(max_x)} {fmt(max_y)})
\t\t\t(stroke
\t\t\t\t(width 0.01)
\t\t\t\t(type default)
\t\t\t)
\t\t\t(fill no)
\t\t\t(layer "F.Fab")
\t\t\t(uuid "{stable_uuid(f"turbocase-edge-cutout-{min_x}-{min_y}-{max_x}-{max_y}")}")
\t\t)'''
    close = block.rfind(")")
    return block[:close] + rect + "\n" + block[close:]


def height_for_footprint(footprint: str) -> float:
    f = footprint.lower()
    if "terminalblock_phoenix" in f:
        return 10.0
    if "terminal" in f and "horizontal" in f:
        return 8.5
    if "usb_c_receptacle" in f or "type-c" in f:
        return 3.5
    if "hdmi" in f:
        return 6.0
    if "rj45" in f:
        return 13.0
    if "barrel" in f or "jack_dc" in f:
        return 11.0
    if "pinheader" in f or "pinsocket" in f:
        return 8.5
    if "hirose_fh" in f or "fpc" in f or "ffc" in f:
        return 2.5
    if "jst" in f:
        return 7.0
    if "relay" in f:
        return 16.0
    return 2.0


def is_connector_like(footprint: str, ref: str) -> bool:
    if ref.startswith("J"):
        return True
    f = footprint.lower()
    return any(
        key in f
        for key in (
            "connector",
            "usb",
            "hdmi",
            "terminal",
            "pinheader",
            "pinsocket",
            "rj45",
            "jack",
            "hirose",
            "fpc",
            "ffc",
            "jst",
        )
    )


def annotate_connector_heights(text: str, cfg: EnclosureConfig) -> tuple[str, dict[str, float]]:
    replacements: list[tuple[int, int, str]] = []
    heights: dict[str, float] = {}

    for start, end, block in iter_blocks(text, FOOTPRINT_BLOCK_RE):
        name_m = FOOTPRINT_BLOCK_RE.match(block)
        ref_m = REF_RE.search(block)
        if not name_m or not ref_m:
            continue
        footprint = name_m.group(1)
        ref = ref_m.group(1)
        selected = ref in cfg.edge_refs if cfg.edge_refs else is_connector_like(footprint, ref)
        if not selected:
            continue
        height = height_for_footprint(footprint)
        new_block = set_property(
            block,
            "Footprint",
            footprint,
            f"turbocase-footprint-{ref}-{footprint}",
        )
        if not has_property(new_block, "Description"):
            new_block = set_property(
                new_block,
                "Description",
                footprint,
                f"turbocase-description-{ref}-{footprint}",
            )
        new_block = set_property(
            new_block,
            "Height",
            f"{height:g}",
            f"turbocase-height-{ref}-{footprint}",
        )
        side = cfg.edge_sides.get(ref)
        if side:
            new_block = extend_fab_bounds_to_edge(
                new_block,
                side,
                max(6.0, cfg.margin_mm + 4.0),
            )
        replacements.append((start, end, new_block))
        heights[ref] = height

    for start, end, new_block in reversed(replacements):
        text = text[:start] + new_block + text[end:]
    return text, heights


def typec_cutout_rotation(side: str) -> float:
    return {
        "top": 270.0,
        "bottom": 90.0,
        "left": 0.0,
        "right": 180.0,
    }.get(side, 0.0)


def edge_cutout_position(
    x: float,
    y: float,
    side: str,
    board_bounds: tuple[float, float, float, float],
    margin: float,
) -> tuple[float, float]:
    x0, y0, x1, y1 = board_bounds
    if side == "top":
        return x, y0 - margin
    if side == "bottom":
        return x, y1 + margin
    if side == "left":
        return x0 - margin, y
    if side == "right":
        return x1 + margin, y
    return x, y


def render_turbocase_part(ref: str, part_id: str, x: float, y: float, rotation: float) -> str:
    fp_name = f"TurboCase:{part_id}"
    return f'''  (footprint "{fp_name}"
\t\t(at {fmt(x)} {fmt(y)} {fmt(rotation)})
\t\t(layer "F.Cu")
\t\t(property "Reference" "{q(ref)}"
\t\t\t(at 0 0 0)
\t\t\t(layer "F.Fab")
\t\t\t(hide yes)
\t\t\t(uuid "{stable_uuid(f"{ref}-reference")}")
\t\t\t(effects (font (size 1 1) (thickness 0.15)))
\t\t)
\t\t(property "Value" "{q(part_id)}"
\t\t\t(at 0 0 0)
\t\t\t(layer "F.Fab")
\t\t\t(hide yes)
\t\t\t(uuid "{stable_uuid(f"{ref}-value")}")
\t\t\t(effects (font (size 1 1) (thickness 0.15)))
\t\t)
\t\t(attr exclude_from_pos_files exclude_from_bom)
\t\t(uuid "{stable_uuid(f"{ref}-{fp_name}-{x}-{y}-{rotation}")}")
\t)'''


def add_edge_cutout_parts(
    text: str,
    cfg: EnclosureConfig,
    board_bounds: tuple[float, float, float, float],
) -> tuple[str, int]:
    parts: list[str] = []
    for _start, _end, block in iter_blocks(text, FOOTPRINT_BLOCK_RE):
        name_m = FOOTPRINT_BLOCK_RE.match(block)
        ref_m = REF_RE.search(block)
        if not name_m or not ref_m:
            continue
        footprint = name_m.group(1)
        ref = ref_m.group(1)
        side = cfg.edge_sides.get(ref)
        if not side:
            continue

        footprint_l = footprint.lower()
        if "usb_c_receptacle" not in footprint_l and "type-c" not in footprint_l:
            continue

        x, y, _rotation = footprint_at(block)
        cut_x, cut_y = edge_cutout_position(x, y, side, board_bounds, cfg.margin_mm)
        parts.append(
            render_turbocase_part(
                f"TC_{ref}_TYPEC",
                "Cutout_TypeC",
                cut_x,
                cut_y,
                typec_cutout_rotation(side),
            )
        )

    if not parts:
        return text, 0
    return insert_before_final_paren(text, "\n".join(parts)), len(parts)


def normalize_mounting_hole_footprint_names(text: str) -> str:
    return re.sub(r'\(footprint\s+"(MountingHole_[^"]+)"', r'(footprint "MountingHole:\1"', text)


def has_mounting_holes(text: str) -> bool:
    for _start, _end, block in iter_blocks(text, FOOTPRINT_BLOCK_RE):
        name_m = FOOTPRINT_BLOCK_RE.match(block)
        if not name_m:
            continue
        footprint = name_m.group(1).lower()
        if "mountinghole_" in footprint:
            return True
    return False


def screw_name_for_drill(drill: float) -> str:
    candidates = [("M2", 2.0), ("M2.5", 2.5), ("M3", 3.0), ("M4", 4.0), ("M5", 5.0)]
    return min(candidates, key=lambda item: abs(item[1] - drill))[0]


def render_mounting_hole(ref: str, x: float, y: float, drill: float, outer: float) -> str:
    screw = screw_name_for_drill(drill)
    fp_name = f"MountingHole:MountingHole_{drill:g}mm_{screw}"
    radius = outer / 2.0
    return f'''  (footprint "{fp_name}"
\t\t(at {fmt(x)} {fmt(y)} 0)
\t\t(layer "F.Cu")
\t\t(property "Reference" "{ref}"
\t\t\t(at 0 -3 0)
\t\t\t(layer "F.SilkS")
\t\t\t(uuid "{stable_uuid(f"{ref}-reference")}")
\t\t\t(effects (font (size 1 1) (thickness 0.15)))
\t\t)
\t\t(property "Value" "MountingHole"
\t\t\t(at 0 3 0)
\t\t\t(layer "F.Fab")
\t\t\t(uuid "{stable_uuid(f"{ref}-value")}")
\t\t\t(effects (font (size 1 1) (thickness 0.15)))
\t\t)
\t\t(attr exclude_from_pos_files exclude_from_bom)
\t\t(fp_circle
\t\t\t(center 0 0)
\t\t\t(end {fmt(radius)} 0)
\t\t\t(stroke (width 0.05) (type default))
\t\t\t(fill no)
\t\t\t(layer "F.CrtYd")
\t\t\t(uuid "{stable_uuid(f"{ref}-courtyard")}")
\t\t)
\t\t(pad "" np_thru_hole circle
\t\t\t(at 0 0)
\t\t\t(size {fmt(drill)} {fmt(drill)})
\t\t\t(drill {fmt(drill)})
\t\t\t(layers "*.Cu" "*.Mask")
\t\t\t(uuid "{stable_uuid(f"{ref}-pad")}")
\t\t)
\t)'''


def synthetic_mount_items(
    board_bounds: tuple[float, float, float, float],
    cfg: EnclosureConfig,
) -> list[str]:
    if cfg.mount_inset_mm is None:
        return []

    x0, y0, x1, y1 = board_bounds
    inset = cfg.mount_inset_mm
    drill = cfg.hole_dia_mm or 3.2
    outer = cfg.mount_dia_mm or max(drill + 3.0, drill * 2.0)
    min_x = x0 + drill / 2.0
    max_x = x1 - drill / 2.0
    min_y = y0 + drill / 2.0
    max_y = y1 - drill / 2.0

    raw_positions = [
        (x0 + inset, y0 + inset),
        (x1 - inset, y0 + inset),
        (x0 + inset, y1 - inset),
        (x1 - inset, y1 - inset),
    ]

    positions = [
        (min(max(x, min_x), max_x), min(max(y, min_y), max_y))
        for x, y in raw_positions
    ]
    return [
        render_mounting_hole(f"TC_MH{idx}", x, y, drill, outer)
        for idx, (x, y) in enumerate(positions, start=1)
    ]


def prepare_turbocase_pcb(
    pcb_path: Path,
    prepared_pcb: Path,
    cfg: EnclosureConfig,
    mount_source: str = "auto",
) -> PrepareResult:
    text = pcb_path.read_text()
    board_bounds = edge_bounds(text, cfg.dimensions_mm)
    case_bounds = (
        board_bounds[0] - cfg.margin_mm,
        board_bounds[1] - cfg.margin_mm,
        board_bounds[2] + cfg.margin_mm,
        board_bounds[3] + cfg.margin_mm,
    )

    text = ensure_user_layers(text)
    if cfg.pcb_thickness_mm is not None:
        text = re.sub(
            r"\(thickness\s+[-+0-9.]+\)",
            f"(thickness {fmt(cfg.pcb_thickness_mm)})",
            text,
            count=1,
        )
    text = insert_before_first_footprint(text, render_case_outline(board_bounds, cfg.margin_mm))
    text, connector_heights = annotate_connector_heights(text, cfg)
    text, _edge_cutout_parts = add_edge_cutout_parts(text, cfg, board_bounds)
    text = normalize_mounting_hole_footprint_names(text)

    synthetic_mounts = []
    if mount_source not in {"auto", "pcb", "enclosure", "none"}:
        raise ValueError(f"unknown mount source: {mount_source}")
    if mount_source == "enclosure" or (
        mount_source == "auto" and not has_mounting_holes(text)
    ):
        synthetic_mounts = synthetic_mount_items(board_bounds, cfg)
        if synthetic_mounts:
            text = insert_before_final_paren(text, "\n".join(synthetic_mounts))
    elif mount_source == "none":
        synthetic_mounts = []

    prepared_pcb.parent.mkdir(parents=True, exist_ok=True)
    prepared_pcb.write_text(text)
    return PrepareResult(
        prepared_pcb=prepared_pcb,
        case_bounds=case_bounds,
        connector_heights=connector_heights,
        synthetic_mounts=len(synthetic_mounts),
    )


def run_turbocase(
    prepared_pcb: Path,
    output: Path,
    *,
    bottom: float,
    wall: float,
    standoff: float,
    lid: str,
    show_pcb: bool,
) -> None:
    output.parent.mkdir(parents=True, exist_ok=True)
    cmd = [
        sys.executable,
        "-m",
        "turbocase",
        "-v",
        "--layer",
        "User.6",
        "--lid-layer",
        "User.7",
        "--bottom",
        str(bottom),
        "--wall",
        str(wall),
        "--standoff",
        str(standoff),
        "--lid",
        lid,
    ]
    if show_pcb:
        cmd.append("--show-pcb")
    cmd.extend([str(prepared_pcb), str(output)])

    proc = subprocess.run(cmd, text=True, capture_output=True)
    if proc.stdout:
        print(proc.stdout, end="")
    if proc.stderr:
        print(proc.stderr, end="", file=sys.stderr)
    if proc.returncode != 0:
        raise RuntimeError(f"turbocase failed with exit code {proc.returncode}")


def default_output_for(pcb_path: Path) -> Path:
    return ROOT / "enclosure" / f"{pcb_path.stem}.scad"


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pcb_path", type=Path)
    parser.add_argument("-o", "--output", type=Path)
    parser.add_argument("--prepared-pcb", type=Path)
    parser.add_argument("--project-toml", type=Path)
    parser.add_argument("--constraints", type=Path)
    parser.add_argument("--site-dir", type=Path, help="Copy enclosure artifacts here as enclosure.*")
    parser.add_argument("--svg-output", type=Path, help="Optional TurboCase SVG preview path")
    parser.add_argument("--no-svg", action="store_true", help="Skip SVG preview generation")
    parser.add_argument("--no-run", action="store_true", help="Only write the prepared PCB")
    parser.add_argument("--show-pcb", action="store_true", help="Show PCB placeholder by default in SCAD/SVG")
    parser.add_argument("--mounts", choices=["auto", "pcb", "enclosure", "none"], default="auto")
    parser.add_argument("--margin", type=float)
    parser.add_argument("--pcb-thickness", type=float)
    parser.add_argument("--mount-inset", type=float)
    parser.add_argument("--mount-dia", type=float)
    parser.add_argument("--hole-dia", type=float)
    parser.add_argument("--bottom", type=float, default=1.2)
    parser.add_argument("--wall", type=float, default=1.2)
    parser.add_argument("--standoff", type=float, default=5.0)
    parser.add_argument("--lid", choices=["cap", "inner-fit"], default="cap")
    return parser


def main() -> int:
    parser = build_arg_parser()
    args = parser.parse_args()

    pcb_path = args.pcb_path
    if not pcb_path.exists():
        print(f"PCB not found: {pcb_path}", file=sys.stderr)
        return 1

    project_toml = args.project_toml or infer_project_toml(pcb_path)
    constraints_toml = args.constraints or infer_constraints_toml(pcb_path)
    output = args.output or default_output_for(pcb_path)
    prepared = args.prepared_pcb or output.with_suffix(".turbocase.kicad_pcb")
    svg_output = args.svg_output
    if svg_output is None and not args.no_svg:
        svg_output = output.with_suffix(".svg")

    cfg = config_from_files(project_toml, constraints_toml)
    cfg = apply_cli_overrides(cfg, args)

    result = prepare_turbocase_pcb(pcb_path, prepared, cfg, args.mounts)
    print(f"Prepared TurboCase PCB: {result.prepared_pcb}")
    print(
        "  case inner bounds: "
        f"{fmt(result.case_bounds[0])},{fmt(result.case_bounds[1])} -> "
        f"{fmt(result.case_bounds[2])},{fmt(result.case_bounds[3])}"
    )
    print(f"  connector heights: {len(result.connector_heights)}")
    print(f"  synthetic mounts: {result.synthetic_mounts}")

    if not args.no_run:
        run_turbocase(
            prepared,
            output,
            bottom=args.bottom,
            wall=args.wall,
            standoff=args.standoff,
            lid=args.lid,
            show_pcb=args.show_pcb,
        )
        print(f"OpenSCAD: {output}")

        if svg_output is not None:
            run_turbocase(
                prepared,
                svg_output,
                bottom=args.bottom,
                wall=args.wall,
                standoff=args.standoff,
                lid=args.lid,
                show_pcb=args.show_pcb,
            )
            print(f"SVG preview: {svg_output}")

    if args.site_dir is not None and not args.no_run:
        args.site_dir.mkdir(parents=True, exist_ok=True)
        shutil.copy2(output, args.site_dir / "enclosure.scad")
        shutil.copy2(prepared, args.site_dir / "enclosure.turbocase.kicad_pcb")
        if svg_output is not None and svg_output.exists():
            shutil.copy2(svg_output, args.site_dir / "enclosure.svg")
        print(f"Site enclosure artifacts: {args.site_dir}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
