"""TDD: add_cartouche.board_extents must use sexpr parsing.

The current regex `\\(gr_line\\s+(.+?)\\)\\s*$` with re.MULTILINE only
matches single-line gr_lines (the final `\\s*$` requires the closing
paren to sit at end of line). Multi-line gr_line declarations (which
are what KiCad writes for newer file format versions and what
phase_1_board_outline writes today via gr_rect) are silently ignored.

Same fragility class as the get_shapes regex bug. Tests prove that
we get the correct board extents from BOTH single-line gr_lines and
gr_rect outlines.
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from add_cartouche import board_extents  # noqa: E402


PCB_FOUR_LINES = """\
(kicad_pcb
\t(version 20240108)
\t(generator pcbnew)
\t(layers (44 "Edge.Cuts" user))
  (gr_line (start 0 0) (end 100 0) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
  (gr_line (start 100 0) (end 100 80) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
  (gr_line (start 100 80) (end 0 80) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
  (gr_line (start 0 80) (end 0 0) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
)
"""

PCB_GR_RECT_MULTILINE = """\
(kicad_pcb
\t(version 20240108)
\t(generator pcbnew)
\t(layers (44 "Edge.Cuts" user))
\t(gr_rect
\t\t(start 5 10)
\t\t(end 95 75)
\t\t(stroke (width 0.05) (type default))
\t\t(fill none)
\t\t(layer "Edge.Cuts")
\t)
)
"""


def test_board_extents_from_four_gr_lines():
    x_min, x_max, y_min, y_max = board_extents(PCB_FOUR_LINES)
    assert x_min == 0.0 and x_max == 100.0
    assert y_min == 0.0 and y_max == 80.0


def test_board_extents_from_multiline_gr_rect():
    x_min, x_max, y_min, y_max = board_extents(PCB_GR_RECT_MULTILINE)
    assert x_min == 5.0 and x_max == 95.0
    assert y_min == 10.0 and y_max == 75.0


def test_board_extents_falls_back_when_no_edge_cuts():
    body = "(kicad_pcb (layers (44 \"Edge.Cuts\" user)))"
    # Function's contract: returns (0,100,0,100) when no Edge.Cuts found.
    extents = board_extents(body)
    assert extents == (0.0, 100.0, 0.0, 100.0)
