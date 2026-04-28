"""TDD: get_zones() and get_text() must work via sexpr parse.

Same `^\\t\\(zone\\b` and `^\\t\\(gr_text\\s` indent assumptions —
silently miss space-indented blocks. Plus the polygon extraction
inside zones uses `text.find('(polygon')` which would match the
substring inside a `(filled_polygon ...)` if it appeared first
without proper boundary checking.
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from pcb_editor import PCBEditor  # noqa: E402


PCB_FIXTURE = """\
(kicad_pcb
\t(version 20240108)
\t(generator pcbnew)
\t(general
\t\t(thickness 1.6)
\t)
\t(paper "A4")
\t(layers
\t\t(0 "F.Cu" signal)
\t\t(31 "B.Cu" signal)
\t\t(44 "Edge.Cuts" user)
\t)
\t(setup)
\t(net 0 "")
\t(net 1 "GND")
\t(zone
\t\t(net 1)
\t\t(net_name "GND")
\t\t(layer "F.Cu")
\t\t(uuid "aaaaaaaa-aaaa-aaaa-aaaa-aaaaaaaaaaaa")
\t\t(clearance 0.25)
\t\t(min_thickness 0.20)
\t\t(polygon
\t\t\t(pts (xy 0 0) (xy 100 0) (xy 100 80) (xy 0 80))
\t\t)
\t)
  (zone
    (net 1)
    (net_name "GND")
    (layer "B.Cu")
    (uuid "bbbbbbbb-bbbb-bbbb-bbbb-bbbbbbbbbbbb")
    (clearance 0.30)
    (min_thickness 0.25)
    (polygon
      (pts (xy 0 0) (xy 100 0) (xy 100 80) (xy 0 80))
    )
  )
\t(gr_text "PCB Title"
\t\t(at 50 5 0)
\t\t(layer "F.SilkS")
\t\t(uuid "11112222-3333-4444-5555-666677778888")
\t)
  (gr_text "Bottom Note"
    (at 50 75 0)
    (layer "B.SilkS")
    (uuid "99998888-7777-6666-5555-444433332222")
  )
)
"""


def _editor(tmp_path):
    pcb_path = tmp_path / "fixture.kicad_pcb"
    pcb_path.write_text(PCB_FIXTURE)
    return PCBEditor(str(pcb_path))


# ----- zones -----

def test_get_zones_finds_both_indent_styles(tmp_path):
    zones = _editor(tmp_path).get_zones()
    layers = sorted(z.layer for z in zones)
    assert layers == ["B.Cu", "F.Cu"]


def test_get_zones_extracts_net_layer_uuid(tmp_path):
    zones = {z.layer: z for z in _editor(tmp_path).get_zones()}
    assert zones["F.Cu"].net_name == "GND"
    assert zones["F.Cu"]._uuid == "aaaaaaaa-aaaa-aaaa-aaaa-aaaaaaaaaaaa"
    assert zones["B.Cu"].net_name == "GND"
    assert zones["B.Cu"]._uuid == "bbbbbbbb-bbbb-bbbb-bbbb-bbbbbbbbbbbb"


def test_get_zones_extracts_clearance_and_min_thickness(tmp_path):
    zones = {z.layer: z for z in _editor(tmp_path).get_zones()}
    assert abs(zones["F.Cu"].clearance - 0.25) < 1e-9
    assert abs(zones["F.Cu"].min_thickness - 0.20) < 1e-9
    assert abs(zones["B.Cu"].clearance - 0.30) < 1e-9
    assert abs(zones["B.Cu"].min_thickness - 0.25) < 1e-9


def test_get_zones_extracts_polygon_outline(tmp_path):
    zones = {z.layer: z for z in _editor(tmp_path).get_zones()}
    poly = zones["F.Cu"].polygon
    assert poly == [(0.0, 0.0), (100.0, 0.0), (100.0, 80.0), (0.0, 80.0)]


# ----- gr_text -----

def test_get_text_finds_both_indent_styles(tmp_path):
    texts = _editor(tmp_path).get_text()
    values = sorted(t.value for t in texts)
    assert values == ["Bottom Note", "PCB Title"]


def test_get_text_extracts_position_layer_uuid(tmp_path):
    texts = {t.value: t for t in _editor(tmp_path).get_text()}
    title = texts["PCB Title"]
    # Position stored in nm internally
    assert abs(title.position.x_mm - 50.0) < 1e-6
    assert abs(title.position.y_mm - 5.0) < 1e-6
    assert title.layer == "F.SilkS"
    assert title._uuid == "11112222-3333-4444-5555-666677778888"
    bottom = texts["Bottom Note"]
    assert bottom.layer == "B.SilkS"
    assert bottom._uuid == "99998888-7777-6666-5555-444433332222"
