"""TDD: extract_placement must use sexpr parsing.

Same regex traps as the others — first-(at)-wins for footprint anchor,
substring layer match, and a `\\(gr_line\\s+(.+?)\\)\\s*$` MULTILINE
regex that silently misses any multi-line gr_line / gr_arc on
Edge.Cuts.
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from extract_placement import parse  # noqa: E402


PCB_FIXTURE = """\
(kicad_pcb
\t(version 20240108)
\t(generator pcbnew)
\t(net 0 "")
\t(gr_line (start 0 0) (end 100 0) (layer "Edge.Cuts"))
\t(gr_line (start 100 0) (end 100 80) (layer "Edge.Cuts"))
\t(gr_line (start 100 80) (end 0 80) (layer "Edge.Cuts"))
\t(gr_line (start 0 80) (end 0 0) (layer "Edge.Cuts"))
\t(footprint "Resistor_SMD:R_0402_1005Metric"
\t\t(layer "F.Cu")
\t\t(uuid "u1")
\t\t(property "Reference" "R1"
\t\t\t(at 0 -1.5 0)
\t\t\t(layer "F.SilkS")
\t\t)
\t\t(at 25 30 0)
\t\t(property "Value" "10k" (at 0 1.5 0))
\t\t(fp_rect (start -0.7 -0.5) (end 0.7 0.5)
\t\t\t(stroke (width 0.05) (type default))
\t\t\t(layer "F.CrtYd")
\t\t)
\t\t(pad "1" smd rect (at -0.5 0) (size 0.5 0.55) (layers "F.Cu"))
\t\t(pad "2" smd rect (at 0.5 0) (size 0.5 0.55) (layers "F.Cu"))
\t)
)
"""


def test_parse_uses_footprint_own_at_not_property_at(tmp_path):
    p = tmp_path / "fp.kicad_pcb"
    p.write_text(PCB_FIXTURE)
    out = parse(str(p))
    r1 = out["components"]["R1"]
    # Footprint at (25, 30); local bbox is centered (~0,0); board-coord
    # center is approximately (25, 30), not (0, -1.5) (which would be the
    # Reference property's nested at).
    assert abs(r1["x"] - 25.0) < 0.1
    assert abs(r1["y"] - 30.0) < 0.1


def test_parse_extracts_value(tmp_path):
    p = tmp_path / "fp.kicad_pcb"
    p.write_text(PCB_FIXTURE)
    out = parse(str(p))
    assert out["components"]["R1"]["value"] == "10k"


def test_parse_board_extents_from_edge_cuts(tmp_path):
    p = tmp_path / "fp.kicad_pcb"
    p.write_text(PCB_FIXTURE)
    out = parse(str(p))
    b = out["board"]
    assert b["x_min"] == 0.0 and b["x_max"] == 100.0
    assert b["y_min"] == 0.0 and b["y_max"] == 80.0
