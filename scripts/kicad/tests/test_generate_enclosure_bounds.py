"""TDD: generate_enclosure.edge_bounds via sexpr.

The current implementation walks blocks via GRAPHIC_BLOCK_RE then
extracts coordinate fields with POINT_RE/XY_RE. The "is this Edge.Cuts"
check uses `'"Edge.Cuts"' in block` substring match — would falsely
include shapes whose body coincidentally contains the string (e.g. a
property "Note" "see Edge.Cuts" comment).

Tree-walking the sexpr makes the layer match structural and gathers
points from the actual coordinate children, regardless of indent.
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from generate_enclosure import edge_bounds  # noqa: E402


PCB_FIXTURE = """\
(kicad_pcb
\t(version 20240108)
\t(layers (44 "Edge.Cuts" user))
\t(gr_line (start 0 0) (end 100 0) (layer "Edge.Cuts"))
\t(gr_line (start 100 0) (end 100 80) (layer "Edge.Cuts"))
\t(gr_line (start 100 80) (end 0 80) (layer "Edge.Cuts"))
\t(gr_line (start 0 80) (end 0 0) (layer "Edge.Cuts"))
)
"""

PCB_WITH_GR_CIRCLE = """\
(kicad_pcb
\t(version 20240108)
\t(layers (44 "Edge.Cuts" user))
\t(gr_circle (center 50 40) (end 60 40) (layer "Edge.Cuts"))
)
"""


def test_edge_bounds_basic():
    x0, y0, x1, y1 = edge_bounds(PCB_FIXTURE)
    assert (x0, y0, x1, y1) == (0.0, 0.0, 100.0, 80.0)


def test_edge_bounds_handles_gr_circle():
    """A circle on Edge.Cuts contributes (cx-r, cy-r) and (cx+r, cy+r)."""
    x0, y0, x1, y1 = edge_bounds(PCB_WITH_GR_CIRCLE)
    # Center (50, 40), radius 10 → bounds 40..60 x 30..50
    assert (x0, y0, x1, y1) == (40.0, 30.0, 60.0, 50.0)


def test_edge_bounds_falls_back_when_no_geometry():
    body = "(kicad_pcb (layers (44 \"Edge.Cuts\" user)))"
    x0, y0, x1, y1 = edge_bounds(body, fallback_dimensions=(50.0, 30.0))
    assert (x0, y0, x1, y1) == (0.0, 0.0, 50.0, 30.0)


def test_edge_bounds_layer_match_is_structural_not_substring():
    """A non-Edge.Cuts shape whose source mentions "Edge.Cuts" inside a
    nested string atom must not be counted.
    """
    body = """\
(kicad_pcb
\t(layers (44 "Edge.Cuts" user))
\t(gr_line (start 5 5) (end 9 9) (layer "Edge.Cuts"))
\t(gr_text "see Edge.Cuts spec" (at 50 50 0) (layer "F.SilkS"))
)
"""
    x0, y0, x1, y1 = edge_bounds(body)
    # Should be just from the one gr_line: 5,5 to 9,9
    assert (x0, y0, x1, y1) == (5.0, 5.0, 9.0, 9.0)
