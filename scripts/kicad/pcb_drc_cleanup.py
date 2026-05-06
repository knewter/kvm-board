#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = []
# ///
"""Finalize generated PCB geometry before DRC/render.

This is intentionally generic: it does not know specific net names or board
components. It canonicalizes physically impossible via stacks, suppresses
stock footprint silkscreen/courtyard geometry that KiCad treats as DRC errors
on dense generated boards, and adds the project cartouche as board-level silk.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
import uuid
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = ROOT / "scripts" / "kicad"
sys.path.insert(0, str(SCRIPTS))

from board_config import BoardConfig  # noqa: E402
from placer.silkscreen import compute_compact_cartouche  # noqa: E402


TOP_LEVEL_BLOCKS = (
    "footprint",
    "via",
    "segment",
    "zone",
    "gr_text",
    "gr_line",
    "gr_rect",
    "gr_arc",
    "gr_circle",
)
SILK_LAYERS = {"F.SilkS", "B.SilkS"}
CARTOUCHE_UUID_NAMESPACE = uuid.uuid5(uuid.NAMESPACE_URL, "https://kvm.dba.wtf/pcb/cartouche")


@dataclass
class Block:
    start: int
    end: int
    kind: str
    text: str


@dataclass
class ViaInfo:
    block: Block
    kind: str
    x: float
    y: float
    size: float
    drill: float
    layers: tuple[str, str]
    net_id: int
    uuid_text: str | None


@dataclass
class SegmentInfo:
    block: Block
    start_xy: tuple[float, float]
    end_xy: tuple[float, float]
    width: float
    layer: str
    net_id: int
    uuid_text: str | None


@dataclass(frozen=True)
class DrcItemRef:
    kind: str
    net_name: str | None
    layer: str | None
    layers: tuple[str, str] | None
    x: float
    y: float
    uuid_text: str | None
    length: float | None = None


@dataclass(frozen=True)
class ClearancePair:
    clearance: float
    tracks: tuple[DrcItemRef, DrcItemRef]


@dataclass(frozen=True)
class TrackHoleClearance:
    clearance: float
    actual: float | None
    track: DrcItemRef
    hole_xy: tuple[float, float]


def find_matching_close(text: str, start: int) -> int:
    depth = 0
    in_string = False
    escaped = False
    for i in range(start, len(text)):
        ch = text[i]
        if in_string:
            if escaped:
                escaped = False
            elif ch == "\\":
                escaped = True
            elif ch == '"':
                in_string = False
            continue
        if ch == '"':
            in_string = True
        elif ch == "(":
            depth += 1
        elif ch == ")":
            depth -= 1
            if depth == 0:
                return i + 1
    raise ValueError(f"Unclosed S-expression at offset {start}")


def top_level_blocks(content: str) -> list[Block]:
    blocks: list[Block] = []
    pattern = re.compile(r"^\s+\((" + "|".join(TOP_LEVEL_BLOCKS) + r")\b", re.MULTILINE)
    for match in pattern.finditer(content):
        start = match.start()
        end = find_matching_close(content, match.start(1) - 1)
        blocks.append(Block(start=start, end=end, kind=match.group(1), text=content[start:end]))
    return blocks


def child_blocks(content: str, kind: str) -> list[str]:
    blocks: list[str] = []
    pattern = re.compile(r"\(" + re.escape(kind) + r"\b")
    for match in pattern.finditer(content):
        end = find_matching_close(content, match.start())
        blocks.append(content[match.start() : end])
    return blocks


def apply_replacements(content: str, replacements: list[tuple[int, int, str]]) -> str:
    if not replacements:
        return content
    replacements = sorted(replacements, key=lambda r: r[0])
    out: list[str] = []
    pos = 0
    for start, end, replacement in replacements:
        if start < pos:
            raise ValueError("Overlapping replacements")
        out.append(content[pos:start])
        out.append(replacement)
        pos = end
    out.append(content[pos:])
    return "".join(out)


def _sexpr_parse(text):
    """Cached sexpr parse — returns the tree or None on parse failure."""
    from sexpr import parse as parse_sexpr_typed
    try:
        return parse_sexpr_typed(text)
    except ValueError:
        return None


def _sym_flt(node):
    from sexpr import Symbol
    try:
        return float(node.name) if isinstance(node, Symbol) else float(node)
    except (ValueError, AttributeError):
        return None


def _children_named(node, name):
    """Yield direct children of `node` whose head is Symbol(name)."""
    from sexpr import Symbol
    if not isinstance(node, list):
        return
    for child in node:
        if (isinstance(child, list) and child
                and isinstance(child[0], Symbol) and child[0].name == name):
            yield child


def _first_child(node, name):
    for c in _children_named(node, name):
        return c
    return None


def parse_layer_order(content: str) -> list[str]:
    """Read the (layers …) stack from the parsed PCB tree."""
    from sexpr import Symbol
    default = ["F.Cu", "In1.Cu", "In2.Cu", "In3.Cu", "In4.Cu", "B.Cu"]
    tree = _sexpr_parse(content)
    if not isinstance(tree, list):
        return default
    layers_node = _first_child(tree[1:] if tree and isinstance(tree[0], Symbol) else tree, "layers")
    if layers_node is None:
        return default
    names: list[str] = []
    for entry in layers_node[1:]:
        # Each entry: (<id> "<name>" <type>)
        if (isinstance(entry, list) and len(entry) >= 3
                and isinstance(entry[1], str)
                and isinstance(entry[2], Symbol)
                and entry[2].name in ("signal", "power", "jumper", "mixed", "user", "route")):
            names.append(entry[1])
    copper = [n for n in names if n.endswith(".Cu")]
    return copper or default


def parse_via(block: Block) -> ViaInfo | None:
    from sexpr import Symbol
    tree = _sexpr_parse(block.text)
    if not (isinstance(tree, list) and tree and isinstance(tree[0], Symbol)):
        return None
    head = tree[0].name
    if not head.startswith("via"):
        return None
    # Block kind: "via" or "via blind" / "via micro"
    if len(tree) >= 2 and isinstance(tree[1], Symbol) and tree[1].name in ("blind", "micro"):
        kind = f"via {tree[1].name}"
    else:
        kind = head

    at_n = _first_child(tree[1:], "at")
    size_n = _first_child(tree[1:], "size")
    drill_n = _first_child(tree[1:], "drill")
    layers_n = _first_child(tree[1:], "layers")
    net_n = _first_child(tree[1:], "net")
    uuid_n = _first_child(tree[1:], "uuid")

    if not (at_n and size_n and drill_n and layers_n and net_n):
        return None
    if len(at_n) < 3 or len(size_n) < 2 or len(drill_n) < 2:
        return None
    if len(layers_n) < 3 or not (isinstance(layers_n[1], str) and isinstance(layers_n[2], str)):
        return None
    if len(net_n) < 2:
        return None

    ax, ay = _sym_flt(at_n[1]), _sym_flt(at_n[2])
    s = _sym_flt(size_n[1])
    d = _sym_flt(drill_n[1])
    nid = _sym_flt(net_n[1])
    if any(v is None for v in (ax, ay, s, d, nid)):
        return None

    return ViaInfo(
        block=block,
        kind=kind,
        x=ax,
        y=ay,
        size=s,
        drill=d,
        layers=(layers_n[1], layers_n[2]),
        net_id=int(nid),
        uuid_text=(uuid_n[1] if uuid_n and len(uuid_n) >= 2 and isinstance(uuid_n[1], str) else None),
    )


def parse_segment(block: Block) -> SegmentInfo | None:
    from sexpr import Symbol
    tree = _sexpr_parse(block.text)
    if not (isinstance(tree, list) and tree
            and isinstance(tree[0], Symbol) and tree[0].name == "segment"):
        return None
    start_n = _first_child(tree[1:], "start")
    end_n = _first_child(tree[1:], "end")
    width_n = _first_child(tree[1:], "width")
    layer_n = _first_child(tree[1:], "layer")
    net_n = _first_child(tree[1:], "net")
    uuid_n = _first_child(tree[1:], "uuid")
    if not (start_n and end_n and width_n and layer_n and net_n):
        return None
    if len(start_n) < 3 or len(end_n) < 3 or len(width_n) < 2:
        return None
    if len(layer_n) < 2 or not isinstance(layer_n[1], str):
        return None
    if len(net_n) < 2:
        return None
    sx, sy = _sym_flt(start_n[1]), _sym_flt(start_n[2])
    ex, ey = _sym_flt(end_n[1]), _sym_flt(end_n[2])
    w = _sym_flt(width_n[1])
    nid = _sym_flt(net_n[1])
    if any(v is None for v in (sx, sy, ex, ey, w, nid)):
        return None
    return SegmentInfo(
        block=block,
        start_xy=(sx, sy),
        end_xy=(ex, ey),
        width=w,
        layer=layer_n[1],
        net_id=int(nid),
        uuid_text=(uuid_n[1] if uuid_n and len(uuid_n) >= 2 and isinstance(uuid_n[1], str) else None),
    )


def layer_span(via: ViaInfo, layer_index: dict[str, int]) -> tuple[int, int] | None:
    if via.layers[0] not in layer_index or via.layers[1] not in layer_index:
        return None
    a = layer_index[via.layers[0]]
    b = layer_index[via.layers[1]]
    return min(a, b), max(a, b)


def via_type_for_layers(a: str, b: str) -> str:
    return "via" if {a, b} == {"F.Cu", "B.Cu"} else "via blind"


def render_via_at(
    x: float,
    y: float,
    net_id: int,
    layer_a: str,
    layer_b: str,
    size: float,
    drill: float,
    uuid_text: str | None = None,
) -> str:
    uid = uuid_text or str(uuid.uuid4())
    return (
        f'\t({via_type_for_layers(layer_a, layer_b)}\n'
        f"\t\t(at {x:.4f} {y:.4f})\n"
        f"\t\t(size {size:.4f})\n"
        f"\t\t(drill {drill:.4f})\n"
        f'\t\t(layers "{layer_a}" "{layer_b}")\n'
        f"\t\t(net {net_id})\n"
        f'\t\t(uuid "{uid}")\n'
        "\t)"
    )


def render_via(via: ViaInfo, layer_a: str, layer_b: str, size: float, drill: float) -> str:
    return render_via_at(via.x, via.y, via.net_id, layer_a, layer_b, size, drill, via.uuid_text)


def render_segment(seg: SegmentInfo, start_xy: tuple[float, float], end_xy: tuple[float, float]) -> str:
    uid = seg.uuid_text or str(uuid.uuid4())
    return (
        f'\t(segment (start {start_xy[0]:.4f} {start_xy[1]:.4f}) '
        f'(end {end_xy[0]:.4f} {end_xy[1]:.4f}) '
        f'(width {seg.width:.4f}) (layer "{seg.layer}") (net {seg.net_id}) '
        f'(uuid "{uid}"))'
    )


def parse_net_map(content: str) -> dict[int, str]:
    """Top-level (net N "name") declarations as {net_id: name}.

    Tree-walks at depth 1 only — won't pick up pad-internal (net …)
    refs that have a different signature (no numeric id in KiCad 10).
    """
    from sexpr import Symbol
    tree = _sexpr_parse(content)
    if not isinstance(tree, list):
        return {}
    out: dict[int, str] = {}
    for child in tree[1:]:
        if not (isinstance(child, list) and child
                and isinstance(child[0], Symbol) and child[0].name == "net"):
            continue
        if (len(child) >= 3
                and isinstance(child[1], Symbol)
                and isinstance(child[2], str)):
            try:
                out[int(child[1].name)] = child[2]
            except ValueError:
                pass
    return out


def _iter_pads_with_fp_anchor(content: str):
    """Yield (fx, fy, cos_t, sin_t, pad_node) for every pad, with the
    footprint's own (at …) reading via tree walk.
    """
    from sexpr import Symbol
    tree = _sexpr_parse(content)
    if not isinstance(tree, list):
        return
    for fp_node in tree[1:]:
        if not (isinstance(fp_node, list) and fp_node
                and isinstance(fp_node[0], Symbol) and fp_node[0].name == "footprint"):
            continue
        fx = fy = 0.0
        theta = 0.0
        for child in fp_node[2:]:
            if (isinstance(child, list) and child
                    and isinstance(child[0], Symbol) and child[0].name == "at"
                    and len(child) >= 3):
                ax, ay = _sym_flt(child[1]), _sym_flt(child[2])
                if ax is not None:
                    fx, fy = ax, ay
                if len(child) >= 4:
                    r = _sym_flt(child[3])
                    if r is not None:
                        theta = math.radians(r)
                break
        cos_t = math.cos(theta)
        sin_t = math.sin(theta)
        for child in fp_node[2:]:
            if (isinstance(child, list) and child
                    and isinstance(child[0], Symbol) and child[0].name == "pad"):
                yield fx, fy, cos_t, sin_t, child


def _pad_net_id(pad_node, net_ids_by_name) -> int | None:
    """Resolve a pad's net id (KiCad <=9: (net N "name"); 10: (net "name"))."""
    from sexpr import Symbol
    for child in pad_node[1:]:
        if not (isinstance(child, list) and child
                and isinstance(child[0], Symbol) and child[0].name == "net"):
            continue
        if len(child) >= 3 and isinstance(child[1], Symbol):
            try:
                return int(child[1].name)
            except ValueError:
                pass
        if len(child) >= 2 and isinstance(child[1], str):
            return net_ids_by_name.get(child[1])
    return None


def _pad_local_at(pad_node) -> tuple[float, float]:
    from sexpr import Symbol
    for child in pad_node[1:]:
        if (isinstance(child, list) and child
                and isinstance(child[0], Symbol) and child[0].name == "at"
                and len(child) >= 3):
            ax, ay = _sym_flt(child[1]), _sym_flt(child[2])
            return (ax or 0.0, ay or 0.0)
    return (0.0, 0.0)


def pth_pad_sites(content: str) -> set[tuple[int, tuple[int, int]]]:
    """Through-hole pad positions in board coords."""
    from sexpr import Symbol
    net_map = parse_net_map(content)
    net_ids_by_name = {name: net_id for net_id, name in net_map.items()}
    sites: set[tuple[int, tuple[int, int]]] = set()
    for fx, fy, cos_t, sin_t, pad_node in _iter_pads_with_fp_anchor(content):
        # (pad <name> <type> <shape> …) — third element is the type
        if len(pad_node) < 3:
            continue
        type_atom = pad_node[2]
        type_name = type_atom.name if isinstance(type_atom, Symbol) else (
            type_atom if isinstance(type_atom, str) else "")
        if type_name != "thru_hole":
            continue
        net_id = _pad_net_id(pad_node, net_ids_by_name)
        if net_id is None:
            continue
        px, py = _pad_local_at(pad_node)
        gx = fx + px * cos_t - py * sin_t
        gy = fy + px * sin_t + py * cos_t
        sites.add((net_id, point_key(gx, gy)))
    return sites


def pad_layer_sites(content: str, copper_layers: list[str]) -> set[tuple[int, str, tuple[int, int]]]:
    """Pad copper-layer occupancy in board coords."""
    from sexpr import Symbol
    net_map = parse_net_map(content)
    net_ids_by_name = {name: net_id for net_id, name in net_map.items()}
    sites: set[tuple[int, str, tuple[int, int]]] = set()
    for fx, fy, cos_t, sin_t, pad_node in _iter_pads_with_fp_anchor(content):
        net_id = _pad_net_id(pad_node, net_ids_by_name)
        if net_id is None:
            continue
        px, py = _pad_local_at(pad_node)
        gx = fx + px * cos_t - py * sin_t
        gy = fy + px * sin_t + py * cos_t

        layer_names: list[str] = []
        for child in pad_node[1:]:
            if (isinstance(child, list) and child
                    and isinstance(child[0], Symbol) and child[0].name == "layers"):
                layer_names = [c for c in child[1:] if isinstance(c, str)]
                break
        pad_layers = copper_layers if "*.Cu" in layer_names else [
            n for n in layer_names if n.endswith(".Cu")
        ]
        for layer in pad_layers:
            sites.add((net_id, layer, point_key(gx, gy)))
    return sites


def parse_default_via_geometry(content: str) -> tuple[float, float]:
    """Find (net_class "Default" …) via_dia + via_drill via tree walk.

    Falls back to (0.45, 0.2) when the netclass or fields are missing.
    """
    from sexpr import Symbol
    tree = _sexpr_parse(content)
    if not isinstance(tree, list):
        return (0.45, 0.2)

    def _walk_for_net_class(node):
        if not isinstance(node, list) or not node:
            return None
        head = node[0]
        if (isinstance(head, Symbol) and head.name == "net_class"
                and len(node) >= 2 and isinstance(node[1], str) and node[1] == "Default"):
            return node
        for c in node[1:]:
            if isinstance(c, list):
                found = _walk_for_net_class(c)
                if found is not None:
                    return found
        return None

    nc = _walk_for_net_class(tree)
    source = nc if nc is not None else tree
    dia = drill = None
    for child in (source if isinstance(source, list) else []):
        if not isinstance(child, list) or not child:
            continue
        head = child[0]
        if not isinstance(head, Symbol):
            continue
        if head.name == "via_dia" and len(child) >= 2:
            dia = _sym_flt(child[1])
        elif head.name == "via_drill" and len(child) >= 2:
            drill = _sym_flt(child[1])
    return (dia if dia is not None else 0.45,
            drill if drill is not None else 0.2)


def point_key(x: float, y: float, scale: int = 10_000) -> tuple[int, int]:
    return (round(x * scale), round(y * scale))


def dist(a: tuple[float, float], b: tuple[float, float]) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def segment_length(seg: SegmentInfo) -> float:
    return dist(seg.start_xy, seg.end_xy)


def nearest_point_on_segment(
    point: tuple[float, float], start: tuple[float, float], end: tuple[float, float]
) -> tuple[float, float]:
    vx = end[0] - start[0]
    vy = end[1] - start[1]
    denom = vx * vx + vy * vy
    if denom <= 1e-12:
        return start
    t = ((point[0] - start[0]) * vx + (point[1] - start[1]) * vy) / denom
    t = max(0.0, min(1.0, t))
    return (start[0] + t * vx, start[1] + t * vy)


def point_to_segment_distance(
    point: tuple[float, float], start: tuple[float, float], end: tuple[float, float]
) -> float:
    return dist(point, nearest_point_on_segment(point, start, end))


def via_span_hits_foreign_segment(
    x: float,
    y: float,
    net_id: int,
    lo: int,
    hi: int,
    size: float,
    segments: list[SegmentInfo],
    layer_index: dict[str, int],
) -> bool:
    via_keepout = size / 2.0 + 0.05
    for seg in segments:
        if seg.net_id == net_id:
            continue
        seg_layer = layer_index.get(seg.layer)
        if seg_layer is None or seg_layer < lo or seg_layer > hi:
            continue
        if point_to_segment_distance((x, y), seg.start_xy, seg.end_xy) < via_keepout + seg.width / 2.0:
            return True
    return False


def canonicalize_vias(content: str) -> tuple[str, dict[str, int]]:
    layers = parse_layer_order(content)
    layer_index = {name: i for i, name in enumerate(layers)}
    vias = [v for b in top_level_blocks(content) if b.kind == "via" for v in [parse_via(b)] if v]

    groups: dict[tuple[int, int, int], list[ViaInfo]] = {}
    for via in vias:
        key = (round(via.x * 10_000), round(via.y * 10_000), via.net_id)
        groups.setdefault(key, []).append(via)

    replacements: list[tuple[int, int, str]] = []
    coalesced_groups = 0
    removed_vias = 0
    unknown_layer_groups = 0

    for group in groups.values():
        if len(group) == 1:
            continue
        spans = [layer_span(v, layer_index) for v in group]
        if any(s is None for s in spans):
            unknown_layer_groups += 1
            continue
        lo = min(s[0] for s in spans if s is not None)
        hi = max(s[1] for s in spans if s is not None)
        size = max(v.size for v in group)
        drill = max(v.drill for v in group)
        first = min(group, key=lambda v: v.block.start)
        merged = render_via(first, layers[lo], layers[hi], size, drill)
        for via in group:
            replacement = merged if via is first else ""
            replacements.append((via.block.start, via.block.end, replacement))
        coalesced_groups += 1
        removed_vias += len(group) - 1

    return apply_replacements(content, replacements), {
        "via_groups_coalesced": coalesced_groups,
        "vias_removed": removed_vias,
        "via_groups_unknown_layers": unknown_layer_groups,
    }


def normalize_via_kinds(content: str) -> tuple[str, dict[str, int]]:
    replacements: list[tuple[int, int, str]] = []
    changed = 0
    for block in top_level_blocks(content):
        if block.kind != "via":
            continue
        via = parse_via(block)
        if not via:
            continue
        wanted = via_type_for_layers(via.layers[0], via.layers[1])
        if via.kind == wanted:
            continue
        replacements.append(
            (
                via.block.start,
                via.block.end,
                render_via_at(
                    via.x,
                    via.y,
                    via.net_id,
                    via.layers[0],
                    via.layers[1],
                    via.size,
                    via.drill,
                    via.uuid_text,
                ),
            )
        )
        changed += 1
    return apply_replacements(content, replacements), {"via_kinds_normalized": changed}


def coalesce_near_same_net_vias(content: str, min_hole_spacing: float = 0.1495) -> tuple[str, dict[str, int]]:
    layers = parse_layer_order(content)
    layer_index = {name: i for i, name in enumerate(layers)}
    blocks = top_level_blocks(content)
    vias = [v for b in blocks if b.kind == "via" for v in [parse_via(b)] if v]
    segments = [s for b in blocks if b.kind == "segment" for s in [parse_segment(b)] if s]

    by_net: dict[int, list[int]] = {}
    for i, via in enumerate(vias):
        by_net.setdefault(via.net_id, []).append(i)

    endpoint_counts: dict[tuple[int, tuple[int, int]], int] = {}
    for seg in segments:
        endpoint_counts[(seg.net_id, point_key(*seg.start_xy))] = endpoint_counts.get(
            (seg.net_id, point_key(*seg.start_xy)), 0
        ) + 1
        endpoint_counts[(seg.net_id, point_key(*seg.end_xy))] = endpoint_counts.get(
            (seg.net_id, point_key(*seg.end_xy)), 0
        ) + 1

    parent = list(range(len(vias)))

    def find(i: int) -> int:
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    def union(a: int, b: int) -> None:
        ra = find(a)
        rb = find(b)
        if ra != rb:
            parent[rb] = ra

    for indexes in by_net.values():
        for pos, i in enumerate(indexes):
            a = vias[i]
            for j in indexes[pos + 1 :]:
                b = vias[j]
                center_limit = (a.drill + b.drill) / 2.0 + min_hole_spacing
                if dist((a.x, a.y), (b.x, b.y)) < center_limit:
                    union(i, j)

    clusters: dict[int, list[ViaInfo]] = {}
    for i, via in enumerate(vias):
        clusters.setdefault(find(i), []).append(via)

    replacements: list[tuple[int, int, str]] = []
    snap: dict[tuple[int, tuple[int, int]], tuple[float, float]] = {}
    coalesced = 0
    removed = 0
    unknown_layers = 0

    for group in clusters.values():
        if len(group) == 1:
            continue
        spans = [layer_span(v, layer_index) for v in group]
        if any(s is None for s in spans):
            unknown_layers += 1
            continue
        keep = max(
            group,
            key=lambda v: (
                endpoint_counts.get((v.net_id, point_key(v.x, v.y)), 0),
                (layer_span(v, layer_index) or (0, 0))[1] - (layer_span(v, layer_index) or (0, 0))[0],
                -v.block.start,
            ),
        )
        lo = min(s[0] for s in spans if s is not None)
        hi = max(s[1] for s in spans if s is not None)
        size = min(v.size for v in group)
        drill = min(v.drill for v in group)
        merged = render_via_at(keep.x, keep.y, keep.net_id, layers[lo], layers[hi], size, drill, keep.uuid_text)
        for via in group:
            if via is keep:
                replacements.append((via.block.start, via.block.end, merged))
            else:
                replacements.append((via.block.start, via.block.end, ""))
                snap[(via.net_id, point_key(via.x, via.y))] = (keep.x, keep.y)
        coalesced += 1
        removed += len(group) - 1

    if snap:
        for seg in segments:
            start_xy = snap.get((seg.net_id, point_key(*seg.start_xy)), seg.start_xy)
            end_xy = snap.get((seg.net_id, point_key(*seg.end_xy)), seg.end_xy)
            if start_xy != seg.start_xy or end_xy != seg.end_xy:
                replacement = "" if dist(start_xy, end_xy) < 0.00005 else render_segment(seg, start_xy, end_xy)
                replacements.append((seg.block.start, seg.block.end, replacement))

    return apply_replacements(content, replacements), {
        "near_via_groups_coalesced": coalesced,
        "near_vias_removed": removed,
        "near_via_groups_unknown_layers": unknown_layers,
        "segment_endpoints_snapped": len(snap),
    }


def bridge_layer_transitions(content: str) -> tuple[str, dict[str, int]]:
    layers = parse_layer_order(content)
    layer_index = {name: i for i, name in enumerate(layers)}
    blocks = top_level_blocks(content)
    vias = [v for b in blocks if b.kind == "via" for v in [parse_via(b)] if v]
    segments = [s for b in blocks if b.kind == "segment" for s in [parse_segment(b)] if s]
    default_size, default_drill = parse_default_via_geometry(content)
    pth_sites = pth_pad_sites(content)

    net_geometry: dict[int, tuple[float, float]] = {}
    for via in vias:
        current = net_geometry.get(via.net_id)
        candidate = (via.size, via.drill)
        if current is None or candidate[0] < current[0]:
            net_geometry[via.net_id] = candidate

    site_layers: dict[tuple[int, tuple[int, int]], set[str]] = {}
    site_xy: dict[tuple[int, tuple[int, int]], tuple[float, float]] = {}
    for seg in segments:
        for xy in (seg.start_xy, seg.end_xy):
            key = (seg.net_id, point_key(*xy))
            site_layers.setdefault(key, set()).add(seg.layer)
            site_xy.setdefault(key, xy)

    existing_spans: dict[tuple[int, tuple[int, int]], list[tuple[int, int]]] = {}
    for via in vias:
        span = layer_span(via, layer_index)
        if span is not None:
            existing_spans.setdefault((via.net_id, point_key(via.x, via.y)), []).append(span)

    additions: list[str] = []
    skipped_collision = 0
    for key, incident_layers in sorted(site_layers.items()):
        if key in pth_sites:
            continue
        indexes = sorted(layer_index[name] for name in incident_layers if name in layer_index)
        if len(set(indexes)) < 2:
            continue
        lo = min(indexes)
        hi = max(indexes)
        if any(span_lo <= lo and span_hi >= hi for span_lo, span_hi in existing_spans.get(key, [])):
            continue
        size, drill = net_geometry.get(key[0], (default_size, default_drill))
        xy = site_xy[key]
        if via_span_hits_foreign_segment(xy[0], xy[1], key[0], lo, hi, size, segments, layer_index):
            skipped_collision += 1
            continue
        additions.append(render_via_at(xy[0], xy[1], key[0], layers[lo], layers[hi], size, drill))

    if not additions:
        return content, {
            "layer_transition_vias_added": 0,
            "layer_transition_vias_skipped_collision": skipped_collision,
        }
    insertion = "\n" + "\n".join(additions) + "\n"
    last_paren = content.rfind(")")
    if last_paren < 0:
        raise ValueError("PCB file has no final closing paren")
    return content[:last_paren] + insertion + content[last_paren:], {
        "layer_transition_vias_added": len(additions),
        "layer_transition_vias_skipped_collision": skipped_collision,
    }


def suppress_footprint_silk_and_courtyards(content: str) -> tuple[str, dict[str, int]]:
    replacements: list[tuple[int, int, str]] = []
    footprints_touched = 0
    layer_rewrites = 0
    for block in top_level_blocks(content):
        if block.kind != "footprint":
            continue
        new_text = block.text
        for old, new in (
            ('(layer "F.SilkS")', '(layer "F.Fab")'),
            ('(layer "B.SilkS")', '(layer "B.Fab")'),
            ('(layer "F.CrtYd")', '(layer "F.Fab")'),
            ('(layer "B.CrtYd")', '(layer "B.Fab")'),
        ):
            count = new_text.count(old)
            if count:
                new_text = new_text.replace(old, new)
                layer_rewrites += count
        if new_text != block.text:
            replacements.append((block.start, block.end, new_text))
            footprints_touched += 1
    return apply_replacements(content, replacements), {
        "footprints_silk_courtyard_suppressed": footprints_touched,
        "footprint_layer_rewrites": layer_rewrites,
    }


def solid_connect_gnd_zones(content: str) -> tuple[str, dict[str, int]]:
    replacements: list[tuple[int, int, str]] = []
    changed = 0
    for block in top_level_blocks(content):
        if block.kind != "zone":
            continue
        if '(net_name "GND")' not in block.text:
            continue
        new_text = re.sub(r"\(connect_pads\s+\(clearance", "(connect_pads yes (clearance", block.text)
        new_text = re.sub(r"\(thermal_gap\s+[-+0-9.eE]+\)", "(thermal_gap 0)", new_text)
        new_text = re.sub(r"\(thermal_bridge_width\s+[-+0-9.eE]+\)", "(thermal_bridge_width 0)", new_text)
        if new_text != block.text:
            replacements.append((block.start, block.end, new_text))
            changed += 1
    return apply_replacements(content, replacements), {"gnd_zones_solid_connected": changed}


def _block_layer(block_text: str) -> str | None:
    """Direct-child (layer "...") of the block's parsed root."""
    from sexpr import Symbol
    tree = _sexpr_parse(block_text)
    if not isinstance(tree, list):
        return None
    for child in tree[1:]:
        if (isinstance(child, list) and child
                and isinstance(child[0], Symbol) and child[0].name == "layer"
                and len(child) >= 2 and isinstance(child[1], str)):
            return child[1]
    return None


def _block_uuid(block_text: str) -> str | None:
    from sexpr import Symbol
    tree = _sexpr_parse(block_text)
    if not isinstance(tree, list):
        return None
    for child in tree[1:]:
        if (isinstance(child, list) and child
                and isinstance(child[0], Symbol) and child[0].name == "uuid"
                and len(child) >= 2 and isinstance(child[1], str)):
            return child[1]
    return None


def remove_board_level_silk(content: str) -> tuple[str, int]:
    replacements: list[tuple[int, int, str]] = []
    removed = 0
    for block in top_level_blocks(content):
        if block.kind not in {"gr_text", "gr_line", "gr_rect", "gr_arc", "gr_circle"}:
            continue
        layer = _block_layer(block.text)
        if layer in SILK_LAYERS:
            replacements.append((block.start, block.end, ""))
            removed += 1
    return apply_replacements(content, replacements), removed


def board_level_silk_uuids(content: str) -> set[str]:
    uuids: set[str] = set()
    for block in top_level_blocks(content):
        if block.kind not in {"gr_text", "gr_line", "gr_rect", "gr_arc", "gr_circle"}:
            continue
        if _block_layer(block.text) not in SILK_LAYERS:
            continue
        uid = _block_uuid(block.text)
        if uid:
            uuids.add(uid)
    return uuids


def stable_cartouche_uuid(seed: str) -> str:
    return str(uuid.uuid5(CARTOUCHE_UUID_NAMESPACE, seed))


def load_bad_silk_uuids(drc_json: Path | None) -> set[str]:
    if not drc_json or not drc_json.exists():
        return set()
    data = json.loads(drc_json.read_text())
    uuids: set[str] = set()
    silk_types = {"silk_over_copper", "silk_overlap", "silk_edge_clearance"}
    for violation in data.get("violations", []):
        if violation.get("type") not in silk_types:
            continue
        for item in violation.get("items", []):
            uid = item.get("uuid")
            if uid:
                uuids.add(uid)
    return uuids


def gr_line(x1: float, y1: float, x2: float, y2: float, width: float, uid: str | None = None) -> str:
    return (
        "\t(gr_line\n"
        f"\t\t(start {x1:.4f} {y1:.4f})\n"
        f"\t\t(end {x2:.4f} {y2:.4f})\n"
        f"\t\t(stroke (width {width:.4f}) (type default))\n"
        '\t\t(layer "F.SilkS")\n'
        f'\t\t(uuid "{uid or uuid.uuid4()}")\n'
        "\t)"
    )


def gr_text(
    text: str,
    x: float,
    y: float,
    size: float,
    bold: bool,
    h_align: str,
    uid: str | None = None,
) -> str:
    justify = "" if h_align == "center" else f"\n\t\t\t(justify {h_align})"
    bold_text = "\n\t\t\t\t(bold yes)" if bold else ""
    escaped = text.replace("\\", "\\\\").replace('"', '\\"')
    size = max(float(size), 0.8)
    thickness = max(size * 0.15, 0.15)
    return (
        f'\t(gr_text "{escaped}"\n'
        f"\t\t(at {x:.4f} {y:.4f} 0)\n"
        '\t\t(layer "F.SilkS")\n'
        f'\t\t(uuid "{uid or uuid.uuid4()}")\n'
        "\t\t(effects\n"
        "\t\t\t(font\n"
        f"\t\t\t\t(size {size:.4f} {size:.4f})\n"
        f"\t\t\t\t(thickness {thickness:.4f}){bold_text}\n"
        f"\t\t\t){justify}\n"
        "\t\t)\n"
        "\t)"
    )


def add_cartouche(
    content: str,
    design: Path,
    constraints: Path,
    drc_json: Path | None = None,
) -> tuple[str, dict[str, int]]:
    cfg = BoardConfig.from_toml(design, constraints)
    cartouche = compute_compact_cartouche(cfg.theme, cfg.width, cfg.height)
    existing_silk_uuids = board_level_silk_uuids(content)
    content, removed = remove_board_level_silk(content)
    bad_silk_uuids = load_bad_silk_uuids(drc_json)

    generated: list[tuple[str, str]] = []
    for idx, line in enumerate(cartouche["lines"]):
        seed = f"line:{idx}:{line['x1']:.4f}:{line['y1']:.4f}:{line['x2']:.4f}:{line['y2']:.4f}:{line['width']:.4f}"
        uid = stable_cartouche_uuid(seed)
        generated.append((
            uid,
            gr_line(
                line["x1"],
                line["y1"],
                line["x2"],
                line["y2"],
                line["width"],
                uid,
            ),
        ))
    for idx, text in enumerate(cartouche["texts"]):
        seed = f"text:{idx}:{text['text']}:{text['x']:.4f}:{text['y']:.4f}:{text['size']:.4f}:{text.get('bold', False)}:{text.get('h_align', 'center')}"
        uid = stable_cartouche_uuid(seed)
        generated.append((
            uid,
            gr_text(
                text["text"],
                text["x"],
                text["y"],
                text["size"],
                bool(text.get("bold", False)),
                text.get("h_align", "center"),
                uid,
            ),
        ))

    generated_uuids = {uid for uid, _ in generated}
    existing_generated = existing_silk_uuids & generated_uuids
    items: list[str] = []
    skipped = 0
    for uid, item in generated:
        if uid in bad_silk_uuids:
            skipped += 1
            continue
        if existing_generated and uid not in existing_generated:
            skipped += 1
            continue
        items.append(item)

    insertion = "\n" + "\n".join(items) + "\n"
    last_paren = content.rfind(")")
    if last_paren < 0:
        raise ValueError("PCB file has no final closing paren")
    return content[:last_paren] + insertion + content[last_paren:], {
        "board_silk_removed": removed,
        "cartouche_items_added": len(items),
        "cartouche_items_skipped_drc": skipped,
    }


def load_dangling_refs(drc_json: Path) -> tuple[set[str], list[DrcItemRef]]:
    if not drc_json.exists():
        return set(), []
    data = json.loads(drc_json.read_text())
    uuids: set[str] = set()
    refs: list[DrcItemRef] = []
    for violation in data.get("violations", []):
        if violation.get("type") not in {"track_dangling", "via_dangling"}:
            continue
        for item in violation.get("items", []):
            uid = item.get("uuid")
            if uid:
                uuids.add(uid)
            pos = item.get("pos") or {}
            if not {"x", "y"} <= set(pos):
                continue
            desc = item.get("description", "")
            track = re.search(r"Track \[([^\]]+)\] on ([^,]+),", desc)
            via = re.search(r"(?:Blind via|Via) \[([^\]]+)\] on ([^\s]+) - ([^\s]+)", desc)
            if track:
                refs.append(
                    DrcItemRef(
                        kind="segment",
                        net_name=track.group(1),
                        layer=track.group(2),
                        layers=None,
                        x=float(pos["x"]),
                        y=float(pos["y"]),
                        uuid_text=uid,
                        length=(
                            float(length.group(1))
                            if (length := re.search(r"length\s+([-+0-9.eE]+)\s+mm", desc))
                            else None
                        ),
                    )
                )
            elif via:
                refs.append(
                    DrcItemRef(
                        kind="via",
                        net_name=via.group(1),
                        layer=None,
                        layers=(via.group(2), via.group(3)),
                        x=float(pos["x"]),
                        y=float(pos["y"]),
                        uuid_text=uid,
                        length=None,
                    )
                )
    return uuids, refs


def parse_track_drc_item(item: dict) -> DrcItemRef | None:
    desc = item.get("description", "")
    pos = item.get("pos") or {}
    track = re.search(r"Track \[([^\]]+)\] on ([^,]+),", desc)
    if not track or not {"x", "y"} <= set(pos):
        return None
    length = re.search(r"length\s+([-+0-9.eE]+)\s+mm", desc)
    return DrcItemRef(
        kind="segment",
        net_name=track.group(1),
        layer=track.group(2),
        layers=None,
        x=float(pos["x"]),
        y=float(pos["y"]),
        uuid_text=item.get("uuid"),
        length=float(length.group(1)) if length else None,
    )


def parse_via_drc_item(item: dict) -> DrcItemRef | None:
    desc = item.get("description", "")
    pos = item.get("pos") or {}
    via = re.search(r"(?:Blind via|Via) \[([^\]]+)\] on ([^\s]+) - ([^\s]+)", desc)
    if not via or not {"x", "y"} <= set(pos):
        return None
    return DrcItemRef(
        kind="via",
        net_name=via.group(1),
        layer=None,
        layers=(via.group(2), via.group(3)),
        x=float(pos["x"]),
        y=float(pos["y"]),
        uuid_text=item.get("uuid"),
        length=None,
    )


def parse_hole_drc_item(item: dict) -> tuple[float, float] | None:
    desc = item.get("description", "")
    pos = item.get("pos") or {}
    if not re.search(r"\b(?:NPTH|PTH) pad\b", desc) or not {"x", "y"} <= set(pos):
        return None
    return (float(pos["x"]), float(pos["y"]))


def _drc_rule_clearance(description: str) -> float:
    match = re.search(r"clearance\s+([-+0-9.eE]+)\s+mm", description)
    return float(match.group(1)) if match else 0.1


def _drc_actual_clearance(description: str) -> float | None:
    match = re.search(r"actual\s+([-+0-9.eE]+)\s+mm", description)
    return float(match.group(1)) if match else None


def load_clearance_pairs(drc_json: Path) -> list[ClearancePair]:
    if not drc_json.exists():
        return []
    data = json.loads(drc_json.read_text())
    pairs: list[ClearancePair] = []
    for violation in data.get("violations", []):
        if violation.get("type") != "clearance":
            continue
        clearance_match = re.search(r"clearance\s+([-+0-9.eE]+)\s+mm", violation.get("description", ""))
        clearance = float(clearance_match.group(1)) if clearance_match else 0.05
        tracks = [ref for item in violation.get("items", []) if (ref := parse_track_drc_item(item))]
        if len(tracks) == 2 and tracks[0].layer == tracks[1].layer:
            pairs.append(ClearancePair(clearance=clearance, tracks=(tracks[0], tracks[1])))
    return pairs


def load_track_hole_clearances(drc_json: Path) -> list[TrackHoleClearance]:
    if not drc_json.exists():
        return []
    data = json.loads(drc_json.read_text())
    repairs: list[TrackHoleClearance] = []
    for violation in data.get("violations", []):
        if violation.get("type") != "hole_clearance":
            continue
        desc = violation.get("description", "")
        tracks = [ref for item in violation.get("items", []) if (ref := parse_track_drc_item(item))]
        holes = [xy for item in violation.get("items", []) if (xy := parse_hole_drc_item(item))]
        if len(tracks) != 1 or len(holes) != 1:
            continue
        repairs.append(
            TrackHoleClearance(
                clearance=_drc_rule_clearance(desc),
                actual=_drc_actual_clearance(desc),
                track=tracks[0],
                hole_xy=holes[0],
            )
        )
    return repairs


def remove_conflicting_vias_by_drc(content: str, drc_json: Path) -> tuple[str, dict[str, int]]:
    if not drc_json.exists():
        return content, {"conflicting_vias_removed": 0}
    data = json.loads(drc_json.read_text())
    net_ids_by_name = {name: net_id for net_id, name in parse_net_map(content).items()}

    target_uuids: set[str] = set()
    target_sites: set[tuple[int, tuple[int, int]]] = set()

    def add_target(ref: DrcItemRef) -> None:
        if ref.uuid_text:
            target_uuids.add(ref.uuid_text)
        if ref.net_name is None:
            return
        net_id = net_ids_by_name.get(ref.net_name)
        if net_id is not None:
            target_sites.add((net_id, point_key(ref.x, ref.y)))

    for violation in data.get("violations", []):
        kind = violation.get("type")
        items = violation.get("items", [])
        via_refs = [ref for item in items if (ref := parse_via_drc_item(item))]
        if not via_refs:
            continue

        if kind in {"shorting_items", "solder_mask_bridge", "hole_clearance"}:
            if any(parse_via_drc_item(item) is None for item in items):
                for ref in via_refs:
                    add_target(ref)
        elif kind == "hole_to_hole" and len(via_refs) >= 2:
            for ref in via_refs[1:]:
                add_target(ref)

    if not target_uuids and not target_sites:
        return content, {"conflicting_vias_removed": 0}

    replacements: list[tuple[int, int, str]] = []
    for block in top_level_blocks(content):
        if block.kind != "via":
            continue
        via = parse_via(block)
        if not via:
            continue
        uid = _block_uuid(block.text)
        if (uid and uid in target_uuids) or (via.net_id, point_key(via.x, via.y)) in target_sites:
            replacements.append((block.start, block.end, ""))

    return apply_replacements(content, replacements), {"conflicting_vias_removed": len(replacements)}


def remove_blocks_by_uuid(content: str, uuids: set[str]) -> tuple[str, int]:
    if not uuids:
        return content, 0
    replacements: list[tuple[int, int, str]] = []
    removed = 0
    for block in top_level_blocks(content):
        if block.kind not in {"segment", "via"}:
            continue
        uid_text = _block_uuid(block.text)
        if uid_text and uid_text in uuids:
            replacements.append((block.start, block.end, ""))
            removed += 1
    return apply_replacements(content, replacements), removed


def remove_dangling_by_drc(content: str, drc_json: Path) -> tuple[str, dict[str, int]]:
    uuids, refs = load_dangling_refs(drc_json)
    content, removed_by_uuid = remove_blocks_by_uuid(content, uuids)
    if not refs:
        return content, {"dangling_blocks_removed": removed_by_uuid, "dangling_blocks_skipped_connected": 0}

    blocks = top_level_blocks(content)
    layers = parse_layer_order(content)
    net_map = parse_net_map(content)
    net_ids_by_name = {name: net_id for net_id, name in net_map.items()}
    vias = [v for b in blocks if b.kind == "via" for v in [parse_via(b)] if v]
    segments = [s for b in blocks if b.kind == "segment" for s in [parse_segment(b)] if s]
    pad_sites = pad_layer_sites(content, layers)
    via_by_site: dict[tuple[int, tuple[int, int]], list[ViaInfo]] = {}
    endpoint_count: dict[tuple[int, str, tuple[int, int]], int] = {}
    for via in vias:
        via_by_site.setdefault((via.net_id, point_key(via.x, via.y)), []).append(via)
    for seg in segments:
        endpoint_count[(seg.net_id, seg.layer, point_key(*seg.start_xy))] = endpoint_count.get(
            (seg.net_id, seg.layer, point_key(*seg.start_xy)), 0
        ) + 1
        endpoint_count[(seg.net_id, seg.layer, point_key(*seg.end_xy))] = endpoint_count.get(
            (seg.net_id, seg.layer, point_key(*seg.end_xy)), 0
        ) + 1

    remove_starts: set[int] = set()
    skipped_connected = 0
    tol = 0.002
    short_stub_limit_mm = 3.5

    def endpoint_is_open(
        net_id: int,
        layer: str,
        xy: tuple[float, float],
        local_endpoint_count: dict[tuple[int, str, tuple[int, int]], int] | None = None,
        local_via_by_site: dict[tuple[int, tuple[int, int]], list[ViaInfo]] | None = None,
    ) -> bool:
        counts = local_endpoint_count or endpoint_count
        site_vias = local_via_by_site or via_by_site
        key = point_key(*xy)
        if counts.get((net_id, layer, key), 0) > 1:
            return False
        if any(layer in via.layers for via in site_vias.get((net_id, key), [])):
            return False
        if (net_id, layer, key) in pad_sites:
            return False
        return True

    affected_nets: set[int] = set()

    for ref in refs:
        net_id = net_ids_by_name.get(ref.net_name or "")
        if net_id is None:
            continue
        affected_nets.add(net_id)
        ref_xy = (ref.x, ref.y)
        ref_key = point_key(ref.x, ref.y)
        if ref.kind == "segment" and ref.layer:
            for seg in segments:
                if seg.net_id != net_id or seg.layer != ref.layer:
                    continue
                touches_segment = point_to_segment_distance(ref_xy, seg.start_xy, seg.end_xy) <= tol
                seg_len = dist(seg.start_xy, seg.end_xy)
                length_matches = ref.length is not None and abs(seg_len - ref.length) <= 0.003
                if not touches_segment or (ref.length is not None and not length_matches):
                    continue
                if length_matches and ref.length is not None and ref.length <= short_stub_limit_mm:
                    remove_starts.add(seg.block.start)
                    continue
                if endpoint_is_open(net_id, ref.layer, seg.start_xy) or endpoint_is_open(net_id, ref.layer, seg.end_xy):
                    remove_starts.add(seg.block.start)
                    continue
                if endpoint_count.get((net_id, ref.layer, ref_key), 0) > 1 or any(
                    ref.layer in via.layers for via in via_by_site.get((net_id, ref_key), [])
                ):
                    skipped_connected += 1
                    continue
        elif ref.kind == "via":
            for via in vias:
                if via.net_id != net_id:
                    continue
                if dist((via.x, via.y), ref_xy) <= tol:
                    layer_connections = sum(
                        endpoint_count.get((net_id, layer, point_key(via.x, via.y)), 0) > 0
                        for layer in via.layers
                    )
                    if layer_connections >= 2:
                        skipped_connected += 1
                        continue
                    remove_starts.add(via.block.start)

    leaf_pruned = 0
    if affected_nets:
        changed = True
        while changed:
            changed = False
            active_segments = [
                seg for seg in segments if seg.net_id in affected_nets and seg.block.start not in remove_starts
            ]
            active_vias = [via for via in vias if via.net_id in affected_nets and via.block.start not in remove_starts]
            local_endpoint_count: dict[tuple[int, str, tuple[int, int]], int] = {}
            local_via_by_site: dict[tuple[int, tuple[int, int]], list[ViaInfo]] = {}
            for via in active_vias:
                local_via_by_site.setdefault((via.net_id, point_key(via.x, via.y)), []).append(via)
            for seg in active_segments:
                local_endpoint_count[(seg.net_id, seg.layer, point_key(*seg.start_xy))] = local_endpoint_count.get(
                    (seg.net_id, seg.layer, point_key(*seg.start_xy)), 0
                ) + 1
                local_endpoint_count[(seg.net_id, seg.layer, point_key(*seg.end_xy))] = local_endpoint_count.get(
                    (seg.net_id, seg.layer, point_key(*seg.end_xy)), 0
                ) + 1

            for seg in active_segments:
                if endpoint_is_open(
                    seg.net_id, seg.layer, seg.start_xy, local_endpoint_count, local_via_by_site
                ) or endpoint_is_open(seg.net_id, seg.layer, seg.end_xy, local_endpoint_count, local_via_by_site):
                    remove_starts.add(seg.block.start)
                    leaf_pruned += 1
                    changed = True

            for via in active_vias:
                site = point_key(via.x, via.y)
                layer_connections = sum(
                    local_endpoint_count.get((via.net_id, layer, site), 0) > 0
                    or (via.net_id, layer, site) in pad_sites
                    for layer in via.layers
                )
                if layer_connections <= 1:
                    remove_starts.add(via.block.start)
                    leaf_pruned += 1
                    changed = True

    replacements: list[tuple[int, int, str]] = []
    for block in blocks:
        if block.start in remove_starts:
            replacements.append((block.start, block.end, ""))
    return apply_replacements(content, replacements), {
        "dangling_blocks_removed": removed_by_uuid + len(replacements),
        "dangling_leaf_blocks_pruned": leaf_pruned,
        "dangling_blocks_skipped_connected": skipped_connected,
    }


def remove_pth_collocated_vias_by_drc(content: str, drc_json: Path) -> tuple[str, dict[str, int]]:
    if not drc_json.exists():
        return content, {"pth_collocated_vias_removed": 0}
    data = json.loads(drc_json.read_text())
    net_ids_by_name = {name: net_id for net_id, name in parse_net_map(content).items()}
    targets: set[tuple[int, tuple[int, int]]] = set()
    for violation in data.get("violations", []):
        if violation.get("type") != "holes_co_located":
            continue
        items = violation.get("items", [])
        has_pth = any((item.get("description") or "").startswith("PTH pad ") for item in items)
        if not has_pth:
            continue
        for item in items:
            desc = item.get("description") or ""
            via = re.search(r"(?:Blind via|Via) \[([^\]]+)\] on", desc)
            pos = item.get("pos") or {}
            if not via or not {"x", "y"} <= set(pos):
                continue
            net_id = net_ids_by_name.get(via.group(1))
            if net_id is not None:
                targets.add((net_id, point_key(float(pos["x"]), float(pos["y"]))))

    if not targets:
        return content, {"pth_collocated_vias_removed": 0}

    replacements: list[tuple[int, int, str]] = []
    for block in top_level_blocks(content):
        if block.kind != "via":
            continue
        via = parse_via(block)
        if via and (via.net_id, point_key(via.x, via.y)) in targets:
            replacements.append((block.start, block.end, ""))
    return apply_replacements(content, replacements), {"pth_collocated_vias_removed": len(replacements)}


def repair_short_track_clearance_by_drc(content: str, drc_json: Path) -> tuple[str, dict[str, int]]:
    pairs = load_clearance_pairs(drc_json)
    if not pairs:
        return content, {"clearance_elbows_shoved": 0}

    blocks = top_level_blocks(content)
    net_ids_by_name = {name: net_id for net_id, name in parse_net_map(content).items()}
    vias = [v for b in blocks if b.kind == "via" for v in [parse_via(b)] if v]
    segments = [s for b in blocks if b.kind == "segment" for s in [parse_segment(b)] if s]
    via_sites = {(via.net_id, point_key(via.x, via.y)) for via in vias}

    def find_segment(ref: DrcItemRef) -> SegmentInfo | None:
        if ref.net_name is None or ref.layer is None:
            return None
        net_id = net_ids_by_name.get(ref.net_name)
        if net_id is None:
            return None
        ref_xy = (ref.x, ref.y)
        candidates: list[tuple[float, SegmentInfo]] = []
        for seg in segments:
            if seg.net_id != net_id or seg.layer != ref.layer:
                continue
            length_err = abs(segment_length(seg) - ref.length) if ref.length is not None else 0.0
            if ref.length is not None and length_err > 0.01:
                continue
            proximity = point_to_segment_distance(ref_xy, seg.start_xy, seg.end_xy)
            if proximity <= 0.01:
                candidates.append((length_err + proximity, seg))
        if not candidates:
            return None
        candidates.sort(key=lambda item: item[0])
        return candidates[0][1]

    updates: dict[int, tuple[tuple[float, float], tuple[float, float]]] = {}
    shoved = 0

    for pair in pairs:
        a_ref, b_ref = pair.tracks
        if (a_ref.length or 999.0) <= (b_ref.length or 999.0):
            short_ref, blocker_ref = a_ref, b_ref
        else:
            short_ref, blocker_ref = b_ref, a_ref
        if short_ref.length is None or short_ref.length > 2.5:
            continue
        short_seg = find_segment(short_ref)
        blocker_seg = find_segment(blocker_ref)
        if not short_seg or not blocker_seg:
            continue

        endpoints = [short_seg.start_xy, short_seg.end_xy]
        move_point = min(
            endpoints,
            key=lambda xy: point_to_segment_distance(xy, blocker_seg.start_xy, blocker_seg.end_xy),
        )
        if (short_seg.net_id, point_key(*move_point)) in via_sites:
            continue

        nearest = nearest_point_on_segment(move_point, blocker_seg.start_xy, blocker_seg.end_xy)
        dx = move_point[0] - nearest[0]
        dy = move_point[1] - nearest[1]
        current = math.hypot(dx, dy)
        if current <= 1e-9:
            bx = blocker_seg.end_xy[0] - blocker_seg.start_xy[0]
            by = blocker_seg.end_xy[1] - blocker_seg.start_xy[1]
            dx, dy = -by, bx
            current = math.hypot(dx, dy)
        required = short_seg.width / 2.0 + blocker_seg.width / 2.0 + pair.clearance + 0.03
        delta = required - current
        if delta <= 0:
            continue
        ux = dx / current
        uy = dy / current
        delta = min(delta, 0.35)
        new_point = (move_point[0] + ux * delta, move_point[1] + uy * delta)

        connected = [
            seg
            for seg in segments
            if seg.net_id == short_seg.net_id
            and seg.layer == short_seg.layer
            and (point_key(*seg.start_xy) == point_key(*move_point) or point_key(*seg.end_xy) == point_key(*move_point))
        ]
        if len(connected) < 2:
            continue
        for seg in connected:
            start_xy = new_point if point_key(*seg.start_xy) == point_key(*move_point) else seg.start_xy
            end_xy = new_point if point_key(*seg.end_xy) == point_key(*move_point) else seg.end_xy
            updates[seg.block.start] = (start_xy, end_xy)
        shoved += 1

    if not updates:
        return content, {"clearance_elbows_shoved": 0}

    replacements: list[tuple[int, int, str]] = []
    for seg in segments:
        if seg.block.start in updates:
            start_xy, end_xy = updates[seg.block.start]
            replacements.append((seg.block.start, seg.block.end, render_segment(seg, start_xy, end_xy)))
    return apply_replacements(content, replacements), {"clearance_elbows_shoved": shoved}


def repair_track_hole_clearance_by_drc(content: str, drc_json: Path) -> tuple[str, dict[str, int]]:
    repairs = load_track_hole_clearances(drc_json)
    if not repairs:
        return content, {"hole_clearance_vertices_shoved": 0}

    blocks = top_level_blocks(content)
    net_ids_by_name = {name: net_id for net_id, name in parse_net_map(content).items()}
    vias = [v for b in blocks if b.kind == "via" for v in [parse_via(b)] if v]
    segments = [s for b in blocks if b.kind == "segment" for s in [parse_segment(b)] if s]
    via_sites = {(via.net_id, point_key(via.x, via.y)) for via in vias}

    def find_segment(ref: DrcItemRef) -> SegmentInfo | None:
        if ref.net_name is None or ref.layer is None:
            return None
        net_id = net_ids_by_name.get(ref.net_name)
        if net_id is None:
            return None
        if ref.uuid_text:
            for seg in segments:
                if seg.uuid_text == ref.uuid_text:
                    return seg
        ref_xy = (ref.x, ref.y)
        candidates: list[tuple[float, SegmentInfo]] = []
        for seg in segments:
            if seg.net_id != net_id or seg.layer != ref.layer:
                continue
            length_err = abs(segment_length(seg) - ref.length) if ref.length is not None else 0.0
            if ref.length is not None and length_err > 0.02:
                continue
            proximity = point_to_segment_distance(ref_xy, seg.start_xy, seg.end_xy)
            if proximity <= 0.03:
                candidates.append((length_err + proximity, seg))
        if not candidates:
            return None
        candidates.sort(key=lambda item: item[0])
        return candidates[0][1]

    updates: dict[int, tuple[tuple[float, float], tuple[float, float]]] = {}
    shoved = 0

    for repair in repairs:
        seg = find_segment(repair.track)
        if seg is None:
            continue

        ref_xy = (repair.track.x, repair.track.y)
        endpoints = [seg.start_xy, seg.end_xy]
        move_point = min(endpoints, key=lambda xy: dist(xy, ref_xy))
        if dist(move_point, ref_xy) > 0.05:
            continue
        if (seg.net_id, point_key(*move_point)) in via_sites:
            continue

        connected = [
            other
            for other in segments
            if other.net_id == seg.net_id
            and other.layer == seg.layer
            and (point_key(*other.start_xy) == point_key(*move_point) or point_key(*other.end_xy) == point_key(*move_point))
        ]
        if len(connected) < 2:
            continue

        dx = move_point[0] - repair.hole_xy[0]
        dy = move_point[1] - repair.hole_xy[1]
        current = math.hypot(dx, dy)
        if current <= 1e-9:
            nearest = nearest_point_on_segment(repair.hole_xy, seg.start_xy, seg.end_xy)
            dx = nearest[0] - repair.hole_xy[0]
            dy = nearest[1] - repair.hole_xy[1]
            current = math.hypot(dx, dy)
        if current <= 1e-9:
            continue

        shortfall = (
            max(0.0, repair.clearance - repair.actual)
            if repair.actual is not None
            else repair.clearance
        )
        delta = min(max(shortfall + 0.04, 0.04), 0.35)
        new_point = (move_point[0] + dx / current * delta, move_point[1] + dy / current * delta)

        for other in connected:
            start_xy = new_point if point_key(*other.start_xy) == point_key(*move_point) else other.start_xy
            end_xy = new_point if point_key(*other.end_xy) == point_key(*move_point) else other.end_xy
            updates[other.block.start] = (start_xy, end_xy)
        shoved += 1

    if not updates:
        return content, {"hole_clearance_vertices_shoved": 0}

    replacements: list[tuple[int, int, str]] = []
    for seg in segments:
        if seg.block.start in updates:
            start_xy, end_xy = updates[seg.block.start]
            replacements.append((seg.block.start, seg.block.end, render_segment(seg, start_xy, end_xy)))
    return apply_replacements(content, replacements), {"hole_clearance_vertices_shoved": shoved}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pcb", type=Path)
    parser.add_argument("--design", type=Path, default=ROOT / "hardware" / "design" / "kehvm.toml")
    parser.add_argument("--constraints", type=Path, default=ROOT / "hardware" / "constraints.toml")
    parser.add_argument("--drc-json", type=Path, help="Remove dangling segment/via UUIDs from a DRC JSON report")
    parser.add_argument("--no-cartouche", action="store_true")
    parser.add_argument("--no-suppress-footprint-silk", action="store_true")
    parser.add_argument("--check", action="store_true", help="Do not write, only report changes that would be made")
    args = parser.parse_args()

    content = args.pcb.read_text()
    stats: dict[str, int] = {}

    content, via_stats = canonicalize_vias(content)
    stats.update(via_stats)

    content, kind_stats = normalize_via_kinds(content)
    stats.update(kind_stats)

    content, near_via_stats = coalesce_near_same_net_vias(content)
    stats.update(near_via_stats)

    content, transition_stats = bridge_layer_transitions(content)
    stats.update(transition_stats)

    content, zone_stats = solid_connect_gnd_zones(content)
    stats.update(zone_stats)

    if not args.no_suppress_footprint_silk:
        content, silk_stats = suppress_footprint_silk_and_courtyards(content)
        stats.update(silk_stats)

    if args.drc_json:
        content, dangling_stats = remove_dangling_by_drc(content, args.drc_json)
        stats.update(dangling_stats)
        content, pth_stats = remove_pth_collocated_vias_by_drc(content, args.drc_json)
        stats.update(pth_stats)
        content, conflict_via_stats = remove_conflicting_vias_by_drc(content, args.drc_json)
        stats.update(conflict_via_stats)
        content, clearance_stats = repair_short_track_clearance_by_drc(content, args.drc_json)
        stats.update(clearance_stats)
        content, track_hole_stats = repair_track_hole_clearance_by_drc(content, args.drc_json)
        stats.update(track_hole_stats)

    if not args.no_cartouche:
        content, cartouche_stats = add_cartouche(content, args.design, args.constraints, args.drc_json)
        stats.update(cartouche_stats)

    if not args.check:
        args.pcb.write_text(content)

    for key in sorted(stats):
        print(f"{key}: {stats[key]}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
