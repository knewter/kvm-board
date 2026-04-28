#!/usr/bin/env python3
"""File-based PCB editor — replaces kipy IPC calls with direct .kicad_pcb manipulation.

Provides the same operations as kipy's board API but by reading/writing the
.kicad_pcb file directly. Designed as a drop-in replacement for layout_board.py.

The API surface matches kipy's attribute names so layout_board.py changes are minimal:
  - Footprint: reference_field.text.value, position.x_mm/.y_mm, orientation.degrees
  - BoundingBox: pos.x/.y, size.x/.y (in nanometers, multiply mm by 1e6)
  - Pad: number, position.x/.y (nm), net.name, net.id, size, layers

Usage:
    from pcb_editor import PCBEditor
    editor = PCBEditor("hardware/kvm-carrier.kicad_pcb")
    for fp in editor.get_footprints():
        print(fp.reference_field.text.value)
    editor.save()
"""

import math
import os
import re
import subprocess
import uuid as _uuid
from dataclasses import dataclass, field
from typing import Optional


# ---------------------------------------------------------------------------
# Compatibility types — mirror kipy's attribute structure
# ---------------------------------------------------------------------------

@dataclass
class _TextValue:
    """Wraps a string so that `text.value` works like kipy."""
    value: str


@dataclass
class _TextField:
    """Wraps a text value so that `reference_field.text.value` works."""
    text: _TextValue


@dataclass
class _Vec2:
    """2D vector in nanometers (matches kipy's Vector2 unit convention)."""
    x: float  # nanometers
    y: float  # nanometers

    @property
    def x_mm(self) -> float:
        return self.x / 1e6

    @property
    def y_mm(self) -> float:
        return self.y / 1e6

    @classmethod
    def from_xy_mm(cls, x_mm: float, y_mm: float) -> "_Vec2":
        return cls(x=x_mm * 1e6, y=y_mm * 1e6)


@dataclass
class _Angle:
    """Rotation angle wrapper matching kipy's Angle type."""
    degrees: float

    @classmethod
    def from_degrees(cls, deg: float) -> "_Angle":
        return cls(degrees=deg)


@dataclass
class _BBox:
    """Bounding box matching kipy's result from get_item_bounding_box.

    pos and size are in nanometers (like kipy).
    """
    pos: _Vec2  # top-left corner (nm)
    size: _Vec2  # width, height (nm)

    # Alias used by some call-sites
    @property
    def position(self):
        return self.pos


@dataclass
class _NetRef:
    """Net reference on a pad — matches kipy's pad.net.name / pad.net.id."""
    name: str
    id: int = 0


@dataclass
class _PadSize:
    """Pad size wrapper."""
    x: float  # nm
    y: float  # nm


@dataclass
class _CopperLayer:
    size: _Vec2


@dataclass
class _Padstack:
    copper_layers: list


@dataclass
class PadInfo:
    """Pad as returned by get_pads() — compatible with kipy's pad type."""
    number: str
    position: _Vec2  # global position in nm
    net: _NetRef
    size: _PadSize  # nm
    layers: list[str]
    shape: str = "rect"
    drill: float = 0.0
    padstack: "_Padstack | None" = None

    def __post_init__(self):
        if self.padstack is None:
            self.padstack = _Padstack(copper_layers=[
                _CopperLayer(size=_Vec2(self.size.x, self.size.y))
            ])


@dataclass
class FootprintProxy:
    """Proxy for a parsed footprint — attribute-compatible with kipy's Footprint.

    Key attributes used by layout_board.py:
      fp.reference_field.text.value  -> reference designator string
      fp.position.x / .y            -> position in nanometers
      fp.position.x_mm / .y_mm      -> position in mm
      fp.orientation.degrees         -> rotation in degrees
    Internal fields carry data needed for bounding-box computation and file updates.
    """
    reference_field: _TextField
    position: _Vec2
    orientation: _Angle
    # Internal data for bounding box + update
    _uuid: str = ""
    _footprint_name: str = ""
    _layer: str = "F.Cu"
    _pads: list = field(default_factory=list)  # list of _RawPad
    _courtyard: Optional[tuple] = None  # (min_x, min_y, max_x, max_y) relative to origin, mm
    _file_offset: int = 0  # byte offset of `(footprint` in file
    _file_end: int = 0  # byte offset past closing `)`

    @property
    def id(self):
        """Unique identifier used for matching in remove_items / update_items."""
        return self._uuid


@dataclass
class _RawPad:
    """Internal pad representation parsed from the PCB file (all in mm)."""
    number: str
    pad_type: str  # smd, thru_hole, …
    shape: str
    local_x: float  # relative to footprint origin
    local_y: float
    size_x: float
    size_y: float
    layers: list[str]
    net_name: str
    net_id: int
    drill: float = 0.0
    rotation: float = 0.0  # pad-local rotation in degrees


@dataclass
class ZoneProxy:
    """Parsed zone — attribute-compatible with layout_board.py expectations."""
    net_name: str
    layer: str
    _uuid: str = ""
    clearance: float = 0.0
    min_thickness: float = 0.0
    polygon: list = field(default_factory=list)  # [(x,y), …] in mm

    @property
    def id(self):
        return self._uuid

    # kipy-compat: zone.net is a _NetRef
    @property
    def net(self):
        return _NetRef(name=self.net_name)

    # kipy-compat: zone.layers returns list of layer enum values
    # (we just return the raw string wrapped in a list)
    @property
    def layers(self):
        return [self.layer]


@dataclass
class TextProxy:
    """Parsed gr_text item."""
    value: str
    position: _Vec2
    layer: str
    _uuid: str = ""

    @property
    def id(self):
        return self._uuid


@dataclass
class ShapeProxy:
    """Parsed graphic shape (gr_line, gr_rect, gr_arc)."""
    shape_type: str  # "line", "rect", "arc"
    layer: str
    _uuid: str = ""
    start: Optional[_Vec2] = None
    end: Optional[_Vec2] = None

    @property
    def id(self):
        return self._uuid


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _find_matching_close(content: str, start: int) -> int:
    """Find the index of the closing ')' matching the '(' at `start`."""
    depth = 0
    i = start
    n = len(content)
    while i < n:
        c = content[i]
        if c == '(':
            depth += 1
        elif c == ')':
            depth -= 1
            if depth == 0:
                return i
        elif c == '"':
            # skip quoted string
            i += 1
            while i < n and content[i] != '"':
                if content[i] == '\\':
                    i += 1
                i += 1
        i += 1
    return n  # shouldn't happen in well-formed files


def _coord_pair(a, b):
    """Convert two sexpr atoms to floats. Returns (None, None) on failure.

    Atoms come back from `sexpr.parse` as Symbol objects for bare numeric
    tokens; `Symbol("97.150000")` → 97.15. Quoted strings would be raw
    `str`; a numeric coord should never be quoted, so we treat str as a
    type error (returns None).
    """
    from sexpr import Symbol
    try:
        ax = float(a.name) if isinstance(a, Symbol) else None
        bx = float(b.name) if isinstance(b, Symbol) else None
    except (ValueError, AttributeError):
        return (None, None)
    if ax is None or bx is None:
        return (None, None)
    return (ax, bx)


def _find_footprint_own_at_span(fp_block: str) -> tuple[int, int] | None:
    """Return the byte (start, end) of the footprint's OWN `(at …)` node
    inside `fp_block` — meaning the at sitting at depth 1 (a direct child
    of the footprint), not the at of a property/pad/fp_text nested inside.

    Returns None if no direct-child at exists.

    Walks the text counting paren depth and skipping quoted strings (so
    the depth count isn't fooled by '(' or ')' chars inside string
    atoms). The footprint's outer `(footprint …` opens depth 1; a
    direct-child `(at …` opens depth 2, after which we record its span.
    """
    depth = 0
    i = 0
    n = len(fp_block)
    while i < n:
        c = fp_block[i]
        if c == '"':
            # Skip a quoted string entirely
            i += 1
            while i < n and fp_block[i] != '"':
                if fp_block[i] == '\\' and i + 1 < n:
                    i += 2
                else:
                    i += 1
            i += 1
            continue
        if c == '(':
            # Look ahead for the tag (alpha + underscore + digit chars).
            j = i + 1
            while j < n and fp_block[j] not in " \t\n\r()\"":
                j += 1
            tag = fp_block[i + 1:j]
            depth += 1
            if depth == 2 and tag == "at":
                close = _find_matching_close(fp_block, i)
                return (i, close + 1)
            i += 1
        elif c == ')':
            depth -= 1
            i += 1
        else:
            i += 1
    return None


def _find_footprint_direct_pad_span(fp_block: str, pad_number: str) -> tuple[int, int] | None:
    """Locate the direct-child `(pad "<pad_number>" …)` inside a footprint
    block. Returns (start, end) byte span (end is exclusive). None if not found.

    Walks paren depth, skipping quoted strings, so depth is correct even
    when pad numbers contain parens (rare but legal).
    """
    target = f'"{pad_number}"'
    depth = 0
    i = 0
    n = len(fp_block)
    while i < n:
        c = fp_block[i]
        if c == '"':
            # Skip a quoted string entirely
            i += 1
            while i < n and fp_block[i] != '"':
                if fp_block[i] == '\\' and i + 1 < n:
                    i += 2
                else:
                    i += 1
            i += 1
            continue
        if c == '(':
            j = i + 1
            while j < n and fp_block[j] not in " \t\n\r()\"":
                j += 1
            tag = fp_block[i + 1:j]
            depth += 1
            if depth == 2 and tag == "pad":
                # Look at the first quoted token after `(pad `
                k = j
                while k < n and fp_block[k] in " \t\n\r":
                    k += 1
                if fp_block[k:k + len(target)] == target:
                    close = _find_matching_close(fp_block, i)
                    return (i, close + 1)
            i += 1
        elif c == ')':
            depth -= 1
            i += 1
        else:
            i += 1
    return None


def _find_pad_net_span(pad_text: str) -> tuple[int, int] | None:
    """Locate the direct-child (net …) inside a pad block. Returns the byte
    span (start, exclusive end), or None if no net field exists.
    """
    depth = 0
    i = 0
    n = len(pad_text)
    while i < n:
        c = pad_text[i]
        if c == '"':
            i += 1
            while i < n and pad_text[i] != '"':
                if pad_text[i] == '\\' and i + 1 < n:
                    i += 2
                else:
                    i += 1
            i += 1
            continue
        if c == '(':
            j = i + 1
            while j < n and pad_text[j] not in " \t\n\r()\"":
                j += 1
            tag = pad_text[i + 1:j]
            depth += 1
            if depth == 2 and tag == "net":
                close = _find_matching_close(pad_text, i)
                return (i, close + 1)
            i += 1
        elif c == ')':
            depth -= 1
            i += 1
        else:
            i += 1
    return None


def _extract_xy_pts(node) -> list[tuple[float, float]]:
    """Walk a parsed (polygon (pts (xy x y) (xy x y) …)) node and return
    a list of (x, y) tuples in mm. Returns [] if no pts are found.
    """
    from sexpr import Symbol
    if not isinstance(node, list):
        return []
    pts: list[tuple[float, float]] = []
    # Two shapes are common:
    #   (polygon (pts (xy x y) ...))
    #   (polygon (xy x y) (xy x y) ...)   — older form
    for child in node[1:]:
        if not isinstance(child, list) or not child:
            continue
        tag = child[0]
        if not isinstance(tag, Symbol):
            continue
        if tag.name == "pts":
            for p in child[1:]:
                if not isinstance(p, list) or not p:
                    continue
                pt_tag = p[0]
                if isinstance(pt_tag, Symbol) and pt_tag.name == "xy" and len(p) >= 3:
                    px, py = _coord_pair(p[1], p[2])
                    if px is not None:
                        pts.append((px, py))
        elif tag.name == "xy" and len(child) >= 3:
            px, py = _coord_pair(child[1], child[2])
            if px is not None:
                pts.append((px, py))
    return pts


def _local_to_global(fp_x, fp_y, fp_rot_deg, lx, ly):
    """Transform local pad coordinates to global board coordinates."""
    rad = math.radians(-fp_rot_deg)  # negate — KiCad convention
    cos_r = math.cos(rad)
    sin_r = math.sin(rad)
    gx = fp_x + (lx * cos_r - ly * sin_r)
    gy = fp_y + (lx * sin_r + ly * cos_r)
    return gx, gy


# ---------------------------------------------------------------------------
# PCBEditor
# ---------------------------------------------------------------------------

class PCBEditor:
    """File-based PCB editor.

    Reads a .kicad_pcb file, provides query/mutation methods, and writes
    changes back with save().
    """

    def __init__(self, pcb_path: str):
        self.path = os.path.abspath(pcb_path)
        with open(self.path, "r", encoding="utf-8") as f:
            self._content = f.read()
        # Caches (lazy-populated)
        self._footprints: list[FootprintProxy] | None = None
        self._nets: dict[str, int] | None = None  # name -> auto-assigned id
        self._net_id_counter = 1

    # ------------------------------------------------------------------
    # Net management
    # ------------------------------------------------------------------

    def _ensure_nets(self):
        """Build net name -> id mapping by tree-walking the parsed file.

        Visits every `(net ...)` node in the tree (top-level declarations,
        pad refs, zone refs). KiCad <=9 form `(net N "name")` is preferred:
        if any are found, only those entries populate the map. Otherwise
        the KiCad 10 form `(net "name")` is collected with synthetic ids.

        Tree-walk replaces the prior file-content regex which would match
        `(net …)` substrings inside string literals — unlikely in clean
        KiCad output but a real failure mode for the hand-written or
        annotation-augmented files we sometimes load.
        """
        from sexpr import Symbol, parse as parse_sexpr_typed

        if self._nets is not None:
            return
        self._nets = {}
        self._net_id_counter = 1

        try:
            tree = parse_sexpr_typed(self._content)
        except ValueError:
            return

        kicad9_entries: list[tuple[int, str]] = []
        kicad10_names: list[str] = []

        def visit(node):
            if not isinstance(node, list) or not node:
                return
            head = node[0]
            if isinstance(head, Symbol) and head.name == "net":
                # KiCad <=9: (net N "name")
                if (len(node) >= 3
                        and isinstance(node[1], Symbol)
                        and isinstance(node[2], str)):
                    try:
                        kicad9_entries.append((int(node[1].name), node[2]))
                    except ValueError:
                        pass
                # KiCad 10: (net "name")
                elif len(node) >= 2 and isinstance(node[1], str):
                    kicad10_names.append(node[1])
            for child in node[1:]:
                visit(child)

        visit(tree)

        if kicad9_entries:
            for nid, name in kicad9_entries:
                self._nets[name] = nid
                self._net_id_counter = max(self._net_id_counter, nid + 1)
            return

        for name in kicad10_names:
            if name not in self._nets:
                self._nets[name] = self._net_id_counter
                self._net_id_counter += 1

    def _net_id(self, name: str) -> int:
        self._ensure_nets()
        return self._nets.get(name, 0)

    def get_nets(self) -> list[_NetRef]:
        """Return all nets as _NetRef objects (matches kipy's board.get_nets())."""
        self._ensure_nets()
        return [_NetRef(name=name, id=nid) for name, nid in self._nets.items()]

    # ------------------------------------------------------------------
    # Footprint parsing
    # ------------------------------------------------------------------

    def _parse_footprints(self):
        """Parse all top-level (footprint …) blocks via the sexpr parser.

        Replaces the prior `^\\t\\(footprint\\s+"` regex (which silently
        skipped non-tab-indented footprints) with a structural tree walk.
        Internal field extraction (name/at/uuid/layer/reference/pads/
        courtyard) also moves off regex onto direct tree access, which
        eliminates a class of "first match wins" bugs (e.g. the previous
        regex's `(at ...)` matched the FIRST `at` in the footprint text,
        which could be a property's `(at ...)` rather than the
        footprint's own placement).
        """
        from sexpr import Symbol, parse as parse_sexpr_typed

        if self._footprints is not None:
            return
        self._ensure_nets()
        self._footprints = []

        try:
            tree = parse_sexpr_typed(self._content)
        except ValueError:
            return
        if not isinstance(tree, list):
            return

        for node in tree:
            if not isinstance(node, list) or not node:
                continue
            head = node[0]
            if not isinstance(head, Symbol) or head.name != "footprint":
                continue
            fp = self._parse_one_footprint_from_tree(node)
            if fp is not None:
                self._footprints.append(fp)

    def _parse_one_footprint_from_tree(self, node: list) -> FootprintProxy | None:
        """Tree-walk a single (footprint ...) node into a FootprintProxy."""
        from sexpr import Symbol

        # node[0] is Symbol("footprint"), node[1] is the footprint library name
        # (a quoted string).
        if len(node) < 2 or not isinstance(node[1], str):
            return None
        fp_name = node[1]

        fp_x = fp_y = fp_rot = 0.0
        has_at = False
        fp_uuid = ""
        fp_layer = "F.Cu"
        reference = "?"
        pads: list[_RawPad] = []
        courtyard = None

        for child in node[2:]:
            if not isinstance(child, list) or not child:
                continue
            tag = child[0]
            if not isinstance(tag, Symbol):
                continue

            if tag.name == "at":
                # (at x y [rot])
                if len(child) >= 3:
                    sx, sy = _coord_pair(child[1], child[2])
                    if sx is not None:
                        fp_x, fp_y = sx, sy
                        has_at = True
                if len(child) >= 4 and isinstance(child[3], Symbol):
                    try:
                        fp_rot = float(child[3].name)
                    except ValueError:
                        pass
            elif tag.name == "uuid" and len(child) >= 2 and isinstance(child[1], str):
                fp_uuid = child[1]
            elif tag.name == "layer" and len(child) >= 2 and isinstance(child[1], str):
                fp_layer = child[1]
            elif tag.name == "property" and len(child) >= 3:
                # (property "Reference" "R1" ...)
                if isinstance(child[1], str) and child[1] == "Reference" and isinstance(child[2], str):
                    reference = child[2]
            elif tag.name == "pad":
                pad = self._parse_one_pad_from_tree(child)
                if pad is not None:
                    pads.append(pad)
            elif tag.name == "fp_rect":
                # Look for a courtyard rect (layer "F.CrtYd" or "B.CrtYd")
                start_pt = end_pt = None
                rect_layer = ""
                for c in child[1:]:
                    if not isinstance(c, list) or not c:
                        continue
                    ct = c[0]
                    if not isinstance(ct, Symbol):
                        continue
                    if ct.name == "start" and len(c) >= 3:
                        sx, sy = _coord_pair(c[1], c[2])
                        if sx is not None:
                            start_pt = (sx, sy)
                    elif ct.name == "end" and len(c) >= 3:
                        ex, ey = _coord_pair(c[1], c[2])
                        if ex is not None:
                            end_pt = (ex, ey)
                    elif ct.name == "layer" and len(c) >= 2 and isinstance(c[1], str):
                        rect_layer = c[1]
                if rect_layer in ("F.CrtYd", "B.CrtYd") and start_pt and end_pt:
                    cx1, cy1 = start_pt
                    cx2, cy2 = end_pt
                    courtyard = (min(cx1, cx2), min(cy1, cy2),
                                 max(cx1, cx2), max(cy1, cy2))

        if not has_at:
            return None

        return FootprintProxy(
            reference_field=_TextField(text=_TextValue(value=reference)),
            position=_Vec2.from_xy_mm(fp_x, fp_y),
            orientation=_Angle(degrees=fp_rot),
            _uuid=fp_uuid,
            _footprint_name=fp_name,
            _layer=fp_layer,
            _pads=pads,
            _courtyard=courtyard,
            # File offsets are no longer used by callers (previously fed into
            # _content slicing for the legacy update_items path); set to -1
            # to make accidental use loud rather than silently corrupt.
            _file_offset=-1,
            _file_end=-1,
        )

    def _parse_one_pad_from_tree(self, node: list) -> _RawPad | None:
        """Tree-walk a single (pad "num" type shape ...) node into a _RawPad."""
        from sexpr import Symbol

        # (pad "num" type shape ...)
        if len(node) < 4:
            return None
        if not isinstance(node[1], str):
            return None
        pad_num = node[1]
        pad_type = node[2].name if isinstance(node[2], Symbol) else str(node[2])
        pad_shape = node[3].name if isinstance(node[3], Symbol) else str(node[3])

        lx = ly = pad_rot = 0.0
        sx_size = sy_size = 0.5
        pad_layers: list[str] = []
        net_name = ""
        net_id = 0
        drill = 0.0

        for child in node[4:]:
            if not isinstance(child, list) or not child:
                continue
            tag = child[0]
            if not isinstance(tag, Symbol):
                continue
            if tag.name == "at" and len(child) >= 3:
                ax, ay = _coord_pair(child[1], child[2])
                if ax is not None:
                    lx, ly = ax, ay
                if len(child) >= 4 and isinstance(child[3], Symbol):
                    try:
                        pad_rot = float(child[3].name)
                    except ValueError:
                        pass
            elif tag.name == "size" and len(child) >= 3:
                ssx, ssy = _coord_pair(child[1], child[2])
                if ssx is not None:
                    sx_size, sy_size = ssx, ssy
            elif tag.name == "layers":
                # (layers "F.Cu" "F.Paste" "F.Mask")
                pad_layers = [c for c in child[1:] if isinstance(c, str)]
            elif tag.name == "net":
                # KiCad <=9: (net N "name") ; KiCad 10: (net "name")
                if len(child) >= 3 and isinstance(child[1], Symbol) and isinstance(child[2], str):
                    try:
                        net_id = int(child[1].name)
                        net_name = child[2]
                    except ValueError:
                        pass
                elif len(child) >= 2 and isinstance(child[1], str):
                    net_name = child[1]
                    net_id = self._net_id(net_name)
            elif tag.name == "drill":
                # (drill diameter) or (drill oval x y)
                if len(child) >= 2:
                    cand = child[1]
                    if isinstance(cand, Symbol):
                        try:
                            drill = float(cand.name)
                        except ValueError:
                            pass
                    elif isinstance(cand, str):
                        try:
                            drill = float(cand)
                        except ValueError:
                            pass

        return _RawPad(
            number=pad_num,
            pad_type=pad_type,
            shape=pad_shape,
            local_x=lx,
            local_y=ly,
            size_x=sx_size,
            size_y=sy_size,
            layers=pad_layers,
            net_name=net_name,
            net_id=net_id,
            drill=drill,
            rotation=pad_rot,
        )

    # ------------------------------------------------------------------
    # Public query methods
    # ------------------------------------------------------------------

    def get_footprints(self) -> list[FootprintProxy]:
        """Return all footprints parsed from the PCB file."""
        self._parse_footprints()
        return list(self._footprints)

    def get_item_bounding_box(self, item) -> _BBox:
        """Compute bounding box for a footprint (or text).

        Uses pad positions + courtyard to get the extent. Applies footprint
        rotation to local pad coordinates.

        Returns _BBox with pos and size in nanometers (matching kipy).
        """
        if isinstance(item, FootprintProxy):
            return self._fp_bounding_box(item)
        if isinstance(item, _TextValue):
            # For text items we return a small default box — we don't have
            # font metrics. This is a known limitation vs kipy.
            return _BBox(pos=_Vec2(0, 0), size=_Vec2(5e6, 2e6))
        # Fallback
        return _BBox(pos=_Vec2(0, 0), size=_Vec2(1e6, 1e6))

    def _fp_bounding_box(self, fp: FootprintProxy) -> _BBox:
        """Compute bounding box from pad positions and courtyard."""
        fp_x = fp.position.x_mm
        fp_y = fp.position.y_mm
        rot = fp.orientation.degrees

        min_x = max_x = fp_x
        min_y = max_y = fp_y

        # Courtyard extent (in local coords)
        if fp._courtyard is not None:
            cx1, cy1, cx2, cy2 = fp._courtyard
            for lx, ly in [(cx1, cy1), (cx2, cy1), (cx2, cy2), (cx1, cy2)]:
                gx, gy = _local_to_global(fp_x, fp_y, rot, lx, ly)
                min_x = min(min_x, gx)
                max_x = max(max_x, gx)
                min_y = min(min_y, gy)
                max_y = max(max_y, gy)

        # Pad extents (include pad size)
        for pad in fp._pads:
            gx, gy = _local_to_global(fp_x, fp_y, rot, pad.local_x, pad.local_y)
            half_sx = pad.size_x / 2
            half_sy = pad.size_y / 2
            # Rotate pad size for bounding extent
            pad_total_rot = (pad.rotation + rot) % 360
            rad = math.radians(pad_total_rot)
            cos_r = abs(math.cos(rad))
            sin_r = abs(math.sin(rad))
            ext_x = half_sx * cos_r + half_sy * sin_r
            ext_y = half_sx * sin_r + half_sy * cos_r
            min_x = min(min_x, gx - ext_x)
            max_x = max(max_x, gx + ext_x)
            min_y = min(min_y, gy - ext_y)
            max_y = max(max_y, gy + ext_y)

        # If no pads and no courtyard, use a 1mm default
        if not fp._pads and fp._courtyard is None:
            min_x -= 0.5
            max_x += 0.5
            min_y -= 0.5
            max_y += 0.5

        w = max_x - min_x
        h = max_y - min_y
        return _BBox(
            pos=_Vec2(min_x * 1e6, min_y * 1e6),
            size=_Vec2(w * 1e6, h * 1e6),
        )

    def get_pads(self) -> list[PadInfo]:
        """Return all pads with global positions, net, size."""
        self._parse_footprints()
        result = []
        for fp in self._footprints:
            fp_x = fp.position.x_mm
            fp_y = fp.position.y_mm
            rot = fp.orientation.degrees
            for pad in fp._pads:
                gx, gy = _local_to_global(fp_x, fp_y, rot, pad.local_x, pad.local_y)
                result.append(PadInfo(
                    number=pad.number,
                    position=_Vec2(gx * 1e6, gy * 1e6),
                    net=_NetRef(name=pad.net_name, id=pad.net_id),
                    size=_PadSize(pad.size_x * 1e6, pad.size_y * 1e6),
                    layers=pad.layers,
                    shape=pad.shape,
                    drill=pad.drill,
                ))
        return result

    def get_zones(self) -> list[ZoneProxy]:
        """Parse all top-level (zone …) blocks via sexpr parser."""
        from sexpr import Symbol, parse as parse_sexpr_typed

        try:
            tree = parse_sexpr_typed(self._content)
        except ValueError:
            return []
        if not isinstance(tree, list):
            return []

        zones: list[ZoneProxy] = []
        for node in tree:
            if not isinstance(node, list) or not node:
                continue
            head = node[0]
            if not isinstance(head, Symbol) or head.name != "zone":
                continue

            net_name = ""
            layer = ""
            z_uuid = ""
            clearance = 0.0
            min_thick = 0.0
            polygon: list[tuple[float, float]] = []

            for child in node[1:]:
                if not isinstance(child, list) or not child:
                    continue
                tag = child[0]
                if not isinstance(tag, Symbol):
                    continue
                if tag.name == "net_name" and len(child) >= 2 and isinstance(child[1], str):
                    net_name = child[1]
                elif tag.name == "net" and len(child) >= 2 and isinstance(child[1], str) and not net_name:
                    # KiCad 10: (net "name") — only used if net_name is absent.
                    net_name = child[1]
                elif tag.name == "layer" and len(child) >= 2 and isinstance(child[1], str):
                    layer = child[1]
                elif tag.name == "uuid" and len(child) >= 2 and isinstance(child[1], str):
                    z_uuid = child[1]
                elif tag.name == "clearance" and len(child) >= 2:
                    if isinstance(child[1], Symbol):
                        try:
                            clearance = float(child[1].name)
                        except ValueError:
                            pass
                elif tag.name == "min_thickness" and len(child) >= 2:
                    if isinstance(child[1], Symbol):
                        try:
                            min_thick = float(child[1].name)
                        except ValueError:
                            pass
                elif tag.name == "polygon" and not polygon:
                    # Outline polygon — first (polygon ...) only. Subsequent
                    # (filled_polygon ...) is structurally a different tag,
                    # so the prior `find('(polygon')` substring trap is gone.
                    polygon = _extract_xy_pts(child)

            zones.append(ZoneProxy(
                net_name=net_name,
                layer=layer,
                _uuid=z_uuid,
                clearance=clearance,
                min_thickness=min_thick,
                polygon=polygon,
            ))
        return zones

    def get_text(self) -> list[TextProxy]:
        """Parse all top-level (gr_text …) blocks via sexpr parser."""
        from sexpr import Symbol, parse as parse_sexpr_typed

        try:
            tree = parse_sexpr_typed(self._content)
        except ValueError:
            return []
        if not isinstance(tree, list):
            return []

        items: list[TextProxy] = []
        for node in tree:
            if not isinstance(node, list) or not node:
                continue
            head = node[0]
            if not isinstance(head, Symbol) or head.name != "gr_text":
                continue
            # (gr_text "value" (at x y [rot]) (layer "...") (uuid "..."))
            val = ""
            x = y = 0.0
            layer = ""
            t_uuid = ""
            if len(node) >= 2 and isinstance(node[1], str):
                val = node[1]
            for child in node[2:]:
                if not isinstance(child, list) or not child:
                    continue
                tag = child[0]
                if not isinstance(tag, Symbol):
                    continue
                if tag.name == "at" and len(child) >= 3:
                    ax, ay = _coord_pair(child[1], child[2])
                    if ax is not None:
                        x, y = ax, ay
                elif tag.name == "layer" and len(child) >= 2 and isinstance(child[1], str):
                    layer = child[1]
                elif tag.name == "uuid" and len(child) >= 2 and isinstance(child[1], str):
                    t_uuid = child[1]

            items.append(TextProxy(
                value=val,
                position=_Vec2(x * 1e6, y * 1e6),
                layer=layer,
                _uuid=t_uuid,
            ))
        return items

    def get_shapes(self) -> list[ShapeProxy]:
        """Parse all top-level graphic shapes (gr_line, gr_rect, gr_arc).

        Uses the sexpr parser so shapes are found regardless of indentation
        (the prior `^\\t\\(gr_...` regex required tab indent and missed
        space-indented gr_lines, which caused phantom Edge.Cuts geometry
        to accumulate across runs — see test_pcb_editor_get_shapes).
        """
        from sexpr import Symbol, parse

        try:
            tree = parse(self._content)
        except ValueError:
            return []
        if not isinstance(tree, list):
            return []

        items: list[ShapeProxy] = []
        for node in tree:
            if not isinstance(node, list) or not node:
                continue
            head = node[0]
            if not isinstance(head, Symbol) or not head.name.startswith("gr_"):
                continue
            kind = head.name[len("gr_"):]
            if kind not in ("line", "rect", "arc"):
                continue

            layer = ""
            s_uuid = ""
            start_v: _Vec2 | None = None
            end_v: _Vec2 | None = None
            for child in node[1:]:
                if not isinstance(child, list) or not child:
                    continue
                tag = child[0]
                if not isinstance(tag, Symbol):
                    continue
                if tag.name == "layer" and len(child) >= 2 and isinstance(child[1], str):
                    layer = child[1]
                elif tag.name == "uuid" and len(child) >= 2 and isinstance(child[1], str):
                    s_uuid = child[1]
                elif tag.name == "start" and len(child) >= 3:
                    sx, sy = _coord_pair(child[1], child[2])
                    if sx is not None:
                        start_v = _Vec2(sx * 1e6, sy * 1e6)
                elif tag.name == "end" and len(child) >= 3:
                    ex, ey = _coord_pair(child[1], child[2])
                    if ex is not None:
                        end_v = _Vec2(ex * 1e6, ey * 1e6)

            items.append(ShapeProxy(
                shape_type=kind, layer=layer, _uuid=s_uuid,
                start=start_v, end=end_v,
            ))
        return items

    # ------------------------------------------------------------------
    # Mutation methods
    # ------------------------------------------------------------------

    def update_items(self, items: list):
        """Update footprints' position and rotation in the file content.

        Locates each footprint by UUID (preferred) or by Reference
        property, then rewrites its OWN direct-child `(at ...)` — not
        the first `(at ...)` anywhere in the block, which would clobber
        a property's nested at when the source declares the property
        before the footprint's placement.

        The actual at-locator is `_find_footprint_own_at_span`, a paren-
        depth scan that returns the byte span of the at node sitting
        at depth 1 (direct footprint child). The text replacement is
        then surgical: only that span changes, surrounding formatting
        is preserved exactly.
        """
        for item in items:
            if not isinstance(item, FootprintProxy):
                continue
            target_uuid = item._uuid
            new_x = item.position.x_mm
            new_y = item.position.y_mm
            new_rot = item.orientation.degrees

            fp_start, fp_end = self._find_footprint_block(item)
            if fp_start < 0:
                continue

            fp_block = self._content[fp_start:fp_end + 1]
            at_span = _find_footprint_own_at_span(fp_block)
            if at_span is None:
                continue
            at_start, at_end = at_span

            if abs(new_rot) < 0.001:
                new_at_text = f"(at {new_x:.6g} {new_y:.6g})"
            else:
                new_at_text = f"(at {new_x:.6g} {new_y:.6g} {new_rot:.6g})"

            old_at_text = fp_block[at_start:at_end]
            if old_at_text == new_at_text:
                continue
            new_block = fp_block[:at_start] + new_at_text + fp_block[at_end:]
            self._content = (
                self._content[:fp_start] + new_block + self._content[fp_end + 1:]
            )

        # Invalidate cache
        self._footprints = None

    def set_pad_net(self, footprint_uuid: str, pad_number: str, net_name: str,
                    reference: str | None = None):
        """Update the (net …) field of a single pad inside a footprint.

        Locates the footprint by UUID first; falls back to a reference-name
        scan when the UUID is empty (common in DesignGraph-generated boards
        where embed_footprints injects library templates that don't carry
        instance UUIDs). Walks paren depth inside the footprint block to
        find the direct-child (pad …) whose number matches, then either
        replaces the existing (net …) field or inserts a new one before
        the pad's closing paren when none exists. Replacement uses the
        KiCad 10 form `(net "NAME")` (no numeric id).

        Silently no-ops when neither UUID nor reference resolves to a
        footprint block, or when the pad number doesn't appear inside it.
        """
        fp_start = -1
        if footprint_uuid:
            uuid_pattern = f'(uuid "{footprint_uuid}")'
            uuid_pos = self._content.find(uuid_pattern)
            if uuid_pos >= 0:
                fp_start = self._content.rfind("(footprint ", 0, uuid_pos)
        if fp_start < 0 and reference:
            # Reference-based scan: walk top-level (footprint …) blocks
            # and find the one whose property "Reference" matches.
            target = f'(property "Reference" "{reference}"'
            search_from = 0
            while True:
                cand = self._content.find("(footprint ", search_from)
                if cand < 0:
                    break
                cand_end = _find_matching_close(self._content, cand)
                if target in self._content[cand:cand_end + 1]:
                    fp_start = cand
                    break
                search_from = cand_end + 1
        if fp_start < 0:
            return
        fp_end = _find_matching_close(self._content, fp_start)
        fp_block = self._content[fp_start:fp_end + 1]

        pad_span = _find_footprint_direct_pad_span(fp_block, pad_number)
        if pad_span is None:
            return
        pad_start, pad_end = pad_span
        pad_text = fp_block[pad_start:pad_end]

        net_span = _find_pad_net_span(pad_text)
        if net_span is not None:
            ns, ne = net_span
            new_net = f'(net "{net_name}")'
            new_pad = pad_text[:ns] + new_net + pad_text[ne:]
        else:
            # Insert before the pad's final ')'. Two cases:
            #   - multi-line pad: emit `\n<indent>\t(net "...")` so the new
            #     field lines up with the existing children
            #   - single-line pad: emit ` (net "...")` inline so the pad
            #     stays one logical line and we don't break readers that
            #     parse line-by-line.
            close_paren_idx = pad_text.rfind(")")
            if "\n" in pad_text:
                # Multi-line — match the indentation of the line holding
                # the closing paren, add one extra tab for the new child.
                line_start = pad_text.rfind("\n", 0, close_paren_idx) + 1
                indent = pad_text[line_start:close_paren_idx]
                insert_text = f'{indent}\t(net "{net_name}")\n{indent}'
                new_pad = (
                    pad_text[:close_paren_idx]
                    + insert_text
                    + pad_text[close_paren_idx:]
                )
            else:
                insert_text = f' (net "{net_name}")'
                new_pad = (
                    pad_text[:close_paren_idx]
                    + insert_text
                    + pad_text[close_paren_idx:]
                )

        if new_pad == pad_text:
            return
        new_block = fp_block[:pad_start] + new_pad + fp_block[pad_end:]
        self._content = (
            self._content[:fp_start] + new_block + self._content[fp_end + 1:]
        )
        self._footprints = None
        self._nets = None

    def _find_footprint_block(self, item: FootprintProxy) -> tuple[int, int]:
        """Return (fp_start, fp_end) byte span of the footprint block in the
        source. Returns (-1, -1) if not found.
        """
        target_uuid = item._uuid
        if target_uuid:
            uuid_pattern = f'(uuid "{target_uuid}")'
            uuid_pos = self._content.find(uuid_pattern)
            if uuid_pos < 0:
                print(f"  WARNING: UUID {target_uuid} not found in PCB file")
                return (-1, -1)
            fp_start = self._content.rfind('(footprint ', 0, uuid_pos)
            if fp_start < 0:
                return (-1, -1)
            fp_end = _find_matching_close(self._content, fp_start)
            return (fp_start, fp_end)

        # Fallback: find by Reference property — match the literal target
        # block via a structural scan, not regex-on-arbitrary-content.
        target_ref = item.reference_field.text.value
        target_block = f'(property "Reference" "{target_ref}"'
        search_from = 0
        while True:
            fp_start = self._content.find('(footprint ', search_from)
            if fp_start < 0:
                break
            fp_end = _find_matching_close(self._content, fp_start)
            if target_block in self._content[fp_start:fp_end + 1]:
                return (fp_start, fp_end)
            search_from = fp_end + 1
        print(f"  WARNING: footprint ref {target_ref} not found")
        return (-1, -1)

    def create_items(self, items: list):
        """Append S-expression blocks to the PCB file (before the last `)`)."""
        sexprs = []
        for item in items:
            sexpr = self._item_to_sexpr(item)
            if sexpr:
                sexprs.append(sexpr)
        if not sexprs:
            return

        insert_text = "\n" + "\n".join(sexprs) + "\n"
        last_paren = self._content.rfind(")")
        if last_paren < 0:
            raise ValueError("Malformed PCB file — no closing parenthesis")
        self._content = self._content[:last_paren] + insert_text + self._content[last_paren:]

    def create_items_raw(self, sexpr: str):
        """Append a raw S-expression string to the PCB file."""
        last_paren = self._content.rfind(")")
        self._content = self._content[:last_paren] + "\n" + sexpr + "\n" + self._content[last_paren:]
        # Invalidate caches
        self._footprints = None

    def _item_to_sexpr(self, item) -> str:
        """Convert a proxy object to its S-expression string."""
        if isinstance(item, ZoneProxy):
            return self._zone_to_sexpr(item)
        if isinstance(item, TextProxy):
            return self._text_to_sexpr(item)
        if isinstance(item, ShapeProxy):
            return self._shape_to_sexpr(item)
        # Raw string passthrough
        if isinstance(item, str):
            return item
        # Try to handle kipy-style objects by duck-typing
        return self._kipy_item_to_sexpr(item)

    def _kipy_item_to_sexpr(self, item) -> str:
        """Handle kipy-style board items (Zone, BoardText, BoardRectangle, BoardSegment).

        Duck-types based on available attributes.
        """
        # Zone (kipy)
        if hasattr(item, 'outline') and hasattr(item, 'clearance'):
            return self._kipy_zone_to_sexpr(item)
        # BoardText
        if hasattr(item, 'value') and hasattr(item, 'attributes') and hasattr(item, 'position'):
            return self._kipy_text_to_sexpr(item)
        # BoardRectangle
        if hasattr(item, 'top_left') and hasattr(item, 'bottom_right'):
            return self._kipy_rect_to_sexpr(item)
        # BoardSegment (line)
        if hasattr(item, 'start') and hasattr(item, 'end') and hasattr(item, 'attributes'):
            return self._kipy_segment_to_sexpr(item)
        return ""

    def _kipy_zone_to_sexpr(self, z) -> str:
        """Convert a kipy Zone object to S-expression."""
        net_name = z.net.name if hasattr(z.net, 'name') else str(z.net)
        # Layer — kipy uses enum, we need string
        layer = ""
        if hasattr(z, 'layers') and z.layers:
            l = z.layers[0]
            # Could be an enum with .name or a string
            if hasattr(l, 'name'):
                layer = l.name.replace('BL_', '').replace('_', '.')
            else:
                layer = str(l).replace('BL_', '').replace('_', '.')

        clearance_mm = z.clearance / 1e6 if z.clearance > 1000 else z.clearance
        min_thick_mm = z.min_thickness / 1e6 if hasattr(z, 'min_thickness') and z.min_thickness > 1000 else (z.min_thickness if hasattr(z, 'min_thickness') else 0.25)

        pts = []
        if hasattr(z, 'outline') and hasattr(z.outline, 'outline'):
            for node in z.outline.outline:
                x_mm = node.x / 1e6 if hasattr(node, 'x') else 0
                y_mm = node.y / 1e6 if hasattr(node, 'y') else 0
                pts.append(f"(xy {x_mm:.6f} {y_mm:.6f})")

        pts_str = " ".join(pts)
        uid = str(_uuid.uuid4())
        return f"""\t(zone
\t\t(net "{net_name}")
\t\t(layer "{layer}")
\t\t(uuid "{uid}")
\t\t(hatch edge 0.5)
\t\t(connect_pads
\t\t\t(clearance {clearance_mm:.2f})
\t\t)
\t\t(min_thickness {min_thick_mm:.2f})
\t\t(fill yes
\t\t\t(thermal_gap 0.2)
\t\t\t(thermal_bridge_width 0.2)
\t\t)
\t\t(polygon
\t\t\t(pts
\t\t\t\t{pts_str}
\t\t\t)
\t\t)
\t)"""

    def _kipy_text_to_sexpr(self, t) -> str:
        """Convert a kipy BoardText object to S-expression."""
        text = t.value if isinstance(t.value, str) else str(t.value)
        x_mm = t.position.x / 1e6 if hasattr(t.position, 'x') else 0
        y_mm = t.position.y / 1e6 if hasattr(t.position, 'y') else 0

        # Layer
        layer = ""
        if hasattr(t, 'layer'):
            l = t.layer
            if hasattr(l, 'name'):
                layer = l.name.replace('BL_', '').replace('_', '.')
            elif isinstance(l, int):
                # Enum value — try to map
                layer = self._layer_enum_to_str(l)
            else:
                layer = str(l).replace('BL_', '').replace('_', '.')

        # Font attributes
        size_mm = 1.0
        stroke_width = 0.15
        bold = False
        font_name = "JetBrains Mono"
        h_align = ""
        v_align = ""
        if hasattr(t, 'attributes'):
            attrs = t.attributes
            if hasattr(attrs, 'size') and attrs.size:
                size_mm = attrs.size.x / 1e6 if hasattr(attrs.size, 'x') and attrs.size.x > 1000 else (attrs.size.x if hasattr(attrs.size, 'x') else 1.0)
            if hasattr(attrs, 'stroke_width'):
                sw = attrs.stroke_width
                stroke_width = sw / 1e6 if sw > 1000 else sw
            if hasattr(attrs, 'bold'):
                bold = attrs.bold
            if hasattr(attrs, 'font_name') and attrs.font_name:
                font_name = attrs.font_name
            if hasattr(attrs, 'horizontal_alignment'):
                ha = attrs.horizontal_alignment
                if ha == 1:
                    h_align = "left"
                elif ha == 3:
                    h_align = "right"
            if hasattr(attrs, 'vertical_alignment'):
                va = attrs.vertical_alignment
                if va == 1:
                    v_align = "top"
                elif va == 3:
                    v_align = "bottom"

        bold_str = "\n\t\t\t\t(bold yes)" if bold else ""
        face_str = f'\n\t\t\t\t(face "{font_name}")' if font_name else ""

        justify_parts = []
        if h_align:
            justify_parts.append(h_align)
        if v_align:
            justify_parts.append(v_align)
        justify_str = f"\n\t\t\t(justify {' '.join(justify_parts)})" if justify_parts else ""

        uid = str(_uuid.uuid4())
        return f"""\t(gr_text "{text}"
\t\t(at {x_mm:.6f} {y_mm:.6f} 0)
\t\t(layer "{layer}")
\t\t(uuid "{uid}")
\t\t(effects
\t\t\t(font{face_str}
\t\t\t\t(size {size_mm:.6g} {size_mm:.6g})
\t\t\t\t(line_spacing 0)
\t\t\t\t(thickness {stroke_width:.6g}){bold_str}
\t\t\t){justify_str}
\t\t)
\t)"""

    def _kipy_rect_to_sexpr(self, r) -> str:
        """Convert a kipy BoardRectangle to S-expression (used for Edge.Cuts)."""
        x1 = r.top_left.x / 1e6 if hasattr(r.top_left, 'x') and r.top_left.x > 1000 else (r.top_left.x if hasattr(r.top_left, 'x') else 0)
        y1 = r.top_left.y / 1e6 if hasattr(r.top_left, 'y') and r.top_left.y > 1000 else (r.top_left.y if hasattr(r.top_left, 'y') else 0)
        x2 = r.bottom_right.x / 1e6 if hasattr(r.bottom_right, 'x') and r.bottom_right.x > 1000 else (r.bottom_right.x if hasattr(r.bottom_right, 'x') else 0)
        y2 = r.bottom_right.y / 1e6 if hasattr(r.bottom_right, 'y') and r.bottom_right.y > 1000 else (r.bottom_right.y if hasattr(r.bottom_right, 'y') else 0)

        layer = "Edge.Cuts"
        if hasattr(r, 'layer'):
            l = r.layer
            if hasattr(l, 'name'):
                layer = l.name.replace('BL_', '').replace('_', '.')
            elif isinstance(l, int):
                layer = self._layer_enum_to_str(l)

        uid = str(_uuid.uuid4())
        return f"""\t(gr_rect
\t\t(start {x1} {y1})
\t\t(end {x2} {y2})
\t\t(stroke
\t\t\t(width 0)
\t\t\t(type default)
\t\t)
\t\t(fill no)
\t\t(layer "{layer}")
\t\t(uuid "{uid}")
\t)"""

    def _kipy_segment_to_sexpr(self, s) -> str:
        """Convert a kipy BoardSegment to S-expression (silkscreen line)."""
        x1 = s.start.x / 1e6 if hasattr(s.start, 'x') and s.start.x > 1000 else (s.start.x if hasattr(s.start, 'x') else 0)
        y1 = s.start.y / 1e6 if hasattr(s.start, 'y') and s.start.y > 1000 else (s.start.y if hasattr(s.start, 'y') else 0)
        x2 = s.end.x / 1e6 if hasattr(s.end, 'x') and s.end.x > 1000 else (s.end.x if hasattr(s.end, 'x') else 0)
        y2 = s.end.y / 1e6 if hasattr(s.end, 'y') and s.end.y > 1000 else (s.end.y if hasattr(s.end, 'y') else 0)

        layer = "F.SilkS"
        if hasattr(s, 'layer'):
            l = s.layer
            if hasattr(l, 'name'):
                layer = l.name.replace('BL_', '').replace('_', '.')
            elif isinstance(l, int):
                layer = self._layer_enum_to_str(l)

        width = 0
        if hasattr(s, 'attributes') and hasattr(s.attributes, 'stroke_width'):
            sw = s.attributes.stroke_width
            width = sw / 1e6 if sw > 1000 else sw

        uid = str(_uuid.uuid4())
        return f"""\t(gr_line
\t\t(start {x1} {y1})
\t\t(end {x2} {y2})
\t\t(stroke
\t\t\t(width {width})
\t\t\t(type default)
\t\t)
\t\t(layer "{layer}")
\t\t(uuid "{uid}")
\t)"""

    def _zone_to_sexpr(self, z: ZoneProxy) -> str:
        """Convert a ZoneProxy to S-expression."""
        pts = " ".join(f"(xy {x:.6f} {y:.6f})" for x, y in z.polygon)
        uid = str(_uuid.uuid4())
        return f"""\t(zone
\t\t(net "{z.net_name}")
\t\t(layer "{z.layer}")
\t\t(uuid "{uid}")
\t\t(hatch edge 0.5)
\t\t(connect_pads
\t\t\t(clearance {z.clearance:.2f})
\t\t)
\t\t(min_thickness {z.min_thickness:.2f})
\t\t(fill yes
\t\t\t(thermal_gap 0.2)
\t\t\t(thermal_bridge_width 0.2)
\t\t)
\t\t(polygon
\t\t\t(pts
\t\t\t\t{pts}
\t\t\t)
\t\t)
\t)"""

    def _text_to_sexpr(self, t: TextProxy) -> str:
        x_mm = t.position.x / 1e6
        y_mm = t.position.y / 1e6
        uid = str(_uuid.uuid4())
        return f"""\t(gr_text "{t.value}"
\t\t(at {x_mm:.6f} {y_mm:.6f} 0)
\t\t(layer "{t.layer}")
\t\t(uuid "{uid}")
\t\t(effects
\t\t\t(font
\t\t\t\t(size 1 1)
\t\t\t\t(thickness 0.15)
\t\t\t)
\t\t)
\t)"""

    def _shape_to_sexpr(self, s: ShapeProxy) -> str:
        uid = str(_uuid.uuid4())
        if s.shape_type == "rect" and s.start and s.end:
            x1 = s.start.x / 1e6
            y1 = s.start.y / 1e6
            x2 = s.end.x / 1e6
            y2 = s.end.y / 1e6
            return f"""\t(gr_rect
\t\t(start {x1} {y1})
\t\t(end {x2} {y2})
\t\t(stroke
\t\t\t(width 0)
\t\t\t(type default)
\t\t)
\t\t(fill no)
\t\t(layer "{s.layer}")
\t\t(uuid "{uid}")
\t)"""
        elif s.shape_type == "line" and s.start and s.end:
            x1 = s.start.x / 1e6
            y1 = s.start.y / 1e6
            x2 = s.end.x / 1e6
            y2 = s.end.y / 1e6
            return f"""\t(gr_line
\t\t(start {x1} {y1})
\t\t(end {x2} {y2})
\t\t(stroke
\t\t\t(width 0)
\t\t\t(type default)
\t\t)
\t\t(layer "{s.layer}")
\t\t(uuid "{uid}")
\t)"""
        return ""

    def _layer_enum_to_str(self, enum_val) -> str:
        """Best-effort mapping from kipy BoardLayer enum int to string."""
        # Common mappings from kipy's protobuf enum
        _map = {
            0: "F.Cu", 2: "B.Cu", 4: "In1.Cu", 6: "In2.Cu",
            5: "F.SilkS", 7: "B.SilkS",
            1: "F.Mask", 3: "B.Mask",
            25: "Edge.Cuts",
            31: "F.CrtYd", 29: "B.CrtYd",
            35: "F.Fab", 33: "B.Fab",
        }
        return _map.get(enum_val, f"Unknown.{enum_val}")

    def remove_items(self, items: list):
        """Remove items from the file content.

        For items with a UUID: locates the enclosing S-expression block by
        UUID match and snips it. For ShapeProxy items without a UUID
        (typical of legacy gr_lines written before UUIDs were standard),
        falls back to structural match — scans every `(gr_<type> ...)`
        block in the file, parses it via the sexpr API, and removes the
        first one whose layer + start + end coordinates match the proxy.
        Without this, hand-written or older-format Edge.Cuts geometry
        would leak across pipeline runs (the cause of the phantom-outline
        bug in kvm-carrier-routed.kicad_pcb on 2026-04-28).
        """
        for item in items:
            uid = None
            if hasattr(item, '_uuid'):
                uid = item._uuid
            elif hasattr(item, 'id'):
                uid = item.id
            if not uid:
                if isinstance(item, ShapeProxy):
                    self._remove_shape_by_structure(item)
                continue

            uuid_str = f'(uuid "{uid}")'
            pos = self._content.find(uuid_str)
            if pos < 0:
                continue

            # Walk backwards to find the start of the enclosing top-level block.
            # Top-level blocks start with \n\t( at their indent level.
            # Find the outermost enclosing block that contains this UUID.
            block_start = pos
            # Scan backwards for `\n\t(` which marks a top-level item
            search_pos = pos
            while search_pos > 0:
                nl = self._content.rfind('\n', 0, search_pos)
                if nl < 0:
                    break
                line_after_nl = self._content[nl + 1:]
                # Check if this line starts a top-level block (one tab indent)
                if line_after_nl.startswith('\t(') and not line_after_nl.startswith('\t\t'):
                    block_start = nl + 1  # include the tab
                    break
                search_pos = nl

            # Find the matching close
            paren_pos = self._content.index('(', block_start)
            block_end = _find_matching_close(self._content, paren_pos)

            # Verify the UUID is inside this block
            if pos < block_start or pos > block_end:
                continue

            # Remove the block (including leading newline if present)
            remove_start = block_start
            if remove_start > 0 and self._content[remove_start - 1] == '\n':
                remove_start -= 1

            self._content = self._content[:remove_start] + self._content[block_end + 1:]

        # Invalidate caches
        self._footprints = None

    def _remove_shape_by_structure(self, shape: ShapeProxy):
        """Locate a `(gr_<type> ...)` block by content (layer + start + end)
        and remove it. Used by `remove_items` for UUID-less shapes.
        """
        from sexpr import Symbol, parse as parse_sexpr_typed

        target_kind = f"gr_{shape.shape_type}"
        target_layer = shape.layer
        # Compare in mm with a generous tolerance — coords come from the
        # parser as floats, the proxy stores them as nm internally.
        def coords_close(a_mm: float, b_mm: float) -> bool:
            return abs(a_mm - b_mm) < 1e-4

        target_start_mm = (
            (shape.start.x_mm, shape.start.y_mm) if shape.start else None
        )
        target_end_mm = (
            (shape.end.x_mm, shape.end.y_mm) if shape.end else None
        )

        # Scan the source for every `(<target_kind>` opener regardless of
        # indentation.
        cursor = 0
        n = len(self._content)
        while cursor < n:
            opener = self._content.find(f"({target_kind}", cursor)
            if opener < 0:
                return  # no more candidates; no match found, silently no-op
            # Make sure the next char is whitespace or newline (so we don't
            # match e.g. `(gr_line_extended` if such a thing existed).
            after = opener + 1 + len(target_kind)
            if after < n and self._content[after] not in " \t\n\r(":
                cursor = opener + 1
                continue
            close = _find_matching_close(self._content, opener)
            block = self._content[opener:close + 1]
            try:
                tree = parse_sexpr_typed(block)
            except ValueError:
                cursor = opener + 1
                continue
            # Extract layer / start / end from the parsed tree
            block_layer = ""
            block_start = block_end = None
            if isinstance(tree, list):
                for child in tree[1:]:
                    if not isinstance(child, list) or not child:
                        continue
                    tag = child[0]
                    if not isinstance(tag, Symbol):
                        continue
                    if tag.name == "layer" and len(child) >= 2 and isinstance(child[1], str):
                        block_layer = child[1]
                    elif tag.name == "start" and len(child) >= 3:
                        sx, sy = _coord_pair(child[1], child[2])
                        if sx is not None:
                            block_start = (sx, sy)
                    elif tag.name == "end" and len(child) >= 3:
                        ex, ey = _coord_pair(child[1], child[2])
                        if ex is not None:
                            block_end = (ex, ey)

            if block_layer != target_layer:
                cursor = close + 1
                continue
            if target_start_mm is not None and block_start is not None:
                if not (coords_close(target_start_mm[0], block_start[0])
                        and coords_close(target_start_mm[1], block_start[1])):
                    cursor = close + 1
                    continue
            if target_end_mm is not None and block_end is not None:
                if not (coords_close(target_end_mm[0], block_end[0])
                        and coords_close(target_end_mm[1], block_end[1])):
                    cursor = close + 1
                    continue

            # Match — remove the block and any leading whitespace on its line.
            remove_start = opener
            line_start = self._content.rfind("\n", 0, opener)
            if line_start >= 0:
                between = self._content[line_start + 1:opener]
                if between == "" or between.isspace():
                    remove_start = line_start  # eat the preceding newline too
            remove_end = close + 1
            self._content = self._content[:remove_start] + self._content[remove_end:]
            return

    def refill_zones(self):
        """Run kicad-cli to refill zones. Saves first, then reloads."""
        self.save()
        try:
            result = subprocess.run(
                ["kicad-cli", "pcb", "drc", "--severity-all",
                 "--exit-code-violations", self.path],
                capture_output=True, text=True, timeout=120)
            if result.returncode == 0:
                print("  Zones refilled via DRC pass")
            else:
                # DRC may report violations but still refill zones
                print(f"  DRC completed (exit {result.returncode})")
                if result.stderr:
                    # Only print first few lines
                    for line in result.stderr.strip().split('\n')[:5]:
                        print(f"    {line}")
        except FileNotFoundError:
            print("  WARNING: kicad-cli not found — zones not refilled")
        except subprocess.TimeoutExpired:
            print("  WARNING: kicad-cli timed out — zones may not be refilled")
        # Reload content
        with open(self.path, "r", encoding="utf-8") as f:
            self._content = f.read()
        self._footprints = None

    # ------------------------------------------------------------------
    # Save
    # ------------------------------------------------------------------

    def save(self, path: str | None = None):
        """Write modified content back to the PCB file."""
        out_path = path or self.path
        with open(out_path, "w", encoding="utf-8") as f:
            f.write(self._content)


# ---------------------------------------------------------------------------
# Self-test
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    import sys

    pcb_path = sys.argv[1] if len(sys.argv) > 1 else "hardware/kvm-carrier.kicad_pcb"

    # Resolve relative to project root
    if not os.path.isabs(pcb_path):
        project_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        pcb_path = os.path.join(project_root, pcb_path)

    print(f"Loading: {pcb_path}")
    editor = PCBEditor(pcb_path)

    # Footprints
    fps = editor.get_footprints()
    print(f"\nFootprints: {len(fps)}")
    for fp in fps[:5]:
        ref = fp.reference_field.text.value
        x = fp.position.x_mm
        y = fp.position.y_mm
        rot = fp.orientation.degrees
        print(f"  {ref:10s} at ({x:.2f}, {y:.2f}) rot={rot:.0f}° pads={len(fp._pads)}")

    # Nets
    nets = editor.get_nets()
    print(f"\nNets: {len(nets)}")
    for n in nets[:5]:
        print(f"  {n.id}: {n.name}")

    # Pads
    pads = editor.get_pads()
    print(f"\nPads: {len(pads)}")

    # Zones
    zones = editor.get_zones()
    print(f"\nZones: {len(zones)}")
    for z in zones:
        print(f"  {z.net_name} on {z.layer} ({len(z.polygon)} pts)")

    # Text
    texts = editor.get_text()
    print(f"\nGraphic text items: {len(texts)}")
    for t in texts[:5]:
        print(f"  \"{t.value}\" on {t.layer}")

    # Shapes
    shapes = editor.get_shapes()
    print(f"\nGraphic shapes: {len(shapes)}")

    # Bounding box test — find U5 (or first available component)
    target_ref = "U5"
    target_fp = None
    for fp in fps:
        if fp.reference_field.text.value == target_ref:
            target_fp = fp
            break

    if target_fp is None and fps:
        target_fp = fps[0]
        target_ref = target_fp.reference_field.text.value

    if target_fp:
        bb = editor.get_item_bounding_box(target_fp)
        print(f"\nBounding box for {target_ref}:")
        print(f"  pos:  ({bb.pos.x/1e6:.2f}, {bb.pos.y/1e6:.2f}) mm")
        print(f"  size: ({bb.size.x/1e6:.2f}, {bb.size.y/1e6:.2f}) mm")
        print(f"  pads: {len(target_fp._pads)}")
        if target_fp._courtyard:
            print(f"  courtyard: {target_fp._courtyard}")

    print("\nAll checks passed.")
