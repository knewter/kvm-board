"""TDD: designgraph_bridge._parse_footprint_size must use sexpr parsing.

Same family of bugs as the other PCB-side parsers: the regex requires
CrtYd to appear after the end coordinates, ignores layer-checking
structurally (just looks for the substring "CrtYd" after the end),
and the `(pad … (at X Y…))` lazy match could grab the wrong (at …)
when (e.g.) `(roundrect_rratio …)` appears between pad opener and at.
"""
from __future__ import annotations

import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from designgraph_bridge import _parse_footprint_size  # noqa: E402


# Mini SMD resistor footprint — courtyard from -0.7 to 0.7 (W=1.4),
# -0.5 to 0.5 (H=1.0), centered on origin.
RESISTOR_MOD = """\
(footprint "R_0402_1005Metric"
\t(version 20240108)
\t(generator pcbnew)
\t(layer "F.Cu")
\t(fp_rect (start -0.7 -0.5) (end 0.7 0.5)
\t\t(stroke (width 0.05) (type default))
\t\t(layer "F.CrtYd")
\t)
\t(fp_line (start -0.5 -0.25) (end 0.5 -0.25)
\t\t(stroke (width 0.1) (type default))
\t\t(layer "F.SilkS")
\t)
\t(pad "1" smd rect (at -0.51 0)
\t\t(size 0.6 0.65)
\t\t(layers "F.Cu" "F.Paste" "F.Mask")
\t)
\t(pad "2" smd rect (at 0.51 0)
\t\t(size 0.6 0.65)
\t\t(layers "F.Cu" "F.Paste" "F.Mask")
\t)
)
"""

# Through-hole header — origin at pin 1, courtyard offset to one side.
HEADER_MOD = """\
(footprint "PinHeader_1x04_P2.54mm"
\t(layer "F.Cu")
\t(fp_rect (start -1.27 -1.27) (end 1.27 8.89)
\t\t(stroke (width 0.05) (type default))
\t\t(layer "F.CrtYd")
\t)
\t(pad "1" thru_hole oval (at 0 0)
\t\t(size 1.7 1.7)
\t\t(drill 1.0)
\t\t(layers "*.Cu" "*.Mask")
\t)
\t(pad "2" thru_hole oval (at 0 2.54)
\t\t(size 1.7 1.7)
\t\t(drill 1.0)
\t\t(layers "*.Cu" "*.Mask")
\t)
)
"""


def _write(tmp_path: Path, body: str) -> str:
    path = tmp_path / "fp.kicad_mod"
    path.write_text(body)
    return str(path)


def test_resistor_extents_from_courtyard(tmp_path):
    w, h, cx, cy = _parse_footprint_size(_write(tmp_path, RESISTOR_MOD))
    assert abs(w - 1.4) < 1e-6
    assert abs(h - 1.0) < 1e-6
    assert abs(cx) < 1e-6 and abs(cy) < 1e-6


def test_header_extents_offset_from_origin(tmp_path):
    """Pin 1 is at origin; courtyard extends from -1.27 to 1.27 (W=2.54)
    in X and -1.27 to 8.89 (H=10.16) in Y, so the courtyard CENTER is at
    (0, 3.81) — offset from the origin in Y.
    """
    w, h, cx, cy = _parse_footprint_size(_write(tmp_path, HEADER_MOD))
    assert abs(w - 2.54) < 1e-6
    assert abs(h - 10.16) < 1e-6
    assert abs(cx) < 1e-6
    assert abs(cy - 3.81) < 1e-6


def test_falls_back_to_pads_when_no_courtyard(tmp_path):
    """A footprint with no F.CrtYd geometry must fall back to using
    fp_line/fp_rect/pad positions on any layer.
    """
    body = """\
(footprint "Tiny"
\t(layer "F.Cu")
\t(pad "1" smd rect (at -1 -1) (size 0.5 0.5) (layers "F.Cu"))
\t(pad "2" smd rect (at 1 1) (size 0.5 0.5) (layers "F.Cu"))
)
"""
    w, h, cx, cy = _parse_footprint_size(_write(tmp_path, body))
    # Pads at (-1,-1) and (1,1): extent 2x2, center 0,0
    assert abs(w - 2.0) < 1e-6
    assert abs(h - 2.0) < 1e-6
    assert abs(cx) < 1e-6 and abs(cy) < 1e-6
