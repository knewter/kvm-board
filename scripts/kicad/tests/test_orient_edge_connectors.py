"""TDD: orient_edge_connectors.parse_footprint via sexpr.

The original regex approach was vulnerable to:
- Picking up a property's nested `(at …)` instead of the footprint's
  own (same family as cycle 7 update_items bug).
- Matching `'F.CrtYd' in block` substring rather than the structural
  layer field — would incorrectly include a non-CrtYd shape if the
  string "F.CrtYd" appeared anywhere in its body (e.g. a courtyard
  rect comment in another nearby shape's source).
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from orient_edge_connectors import parse_footprint  # noqa: E402


# Connector with property "Reference" declared BEFORE the footprint's own
# (at …) — a regex-based parse_footprint would grab the property's at.
BLOCK_PROPERTY_AT_FIRST = """\
(footprint "Connector_USB:USB_C_Receptacle"
\t(layer "F.Cu")
\t(uuid "01010101-0101-0101-0101-010101010101")
\t(property "Reference" "J6"
\t\t(at 0 -8 90)
\t\t(layer "F.SilkS")
\t)
\t(at 34.2 3.5 180)
\t(fp_rect (start -4.5 -4.0) (end 4.5 4.0)
\t\t(stroke (width 0.05) (type default))
\t\t(layer "F.CrtYd")
\t)
\t(pad "1" smd rect (at -2.0 0) (size 0.4 1) (layers "F.Cu"))
)
"""


def test_parse_footprint_uses_own_at_not_property_at():
    fp = parse_footprint(BLOCK_PROPERTY_AT_FIRST)
    assert fp is not None
    assert fp["x"] == 34.2
    assert fp["y"] == 3.5
    assert fp["rot"] == 180.0
    assert fp["ref"] == "J6"


def test_parse_footprint_courtyard_extents():
    fp = parse_footprint(BLOCK_PROPERTY_AT_FIRST)
    assert fp["lx_min"] == -4.5
    assert fp["lx_max"] == 4.5
    assert fp["ly_min"] == -4.0
    assert fp["ly_max"] == 4.0


def test_parse_footprint_at_span_points_at_footprint_at():
    """The returned at_span should locate the FOOTPRINT's `(at 34.2 3.5 180)`,
    not the property's `(at 0 -8 90)`. Critical for in-place rewrite later.
    """
    fp = parse_footprint(BLOCK_PROPERTY_AT_FIRST)
    span_start, span_end = fp["at_span"]
    target = BLOCK_PROPERTY_AT_FIRST[span_start:span_end]
    assert "34.2" in target
    assert "0 -8" not in target


def test_parse_footprint_returns_none_without_courtyard():
    block = """\
(footprint "X:Y"
\t(layer "F.Cu")
\t(at 10 20 0)
\t(property "Reference" "U1" (at 0 -1 0))
\t(pad "1" smd rect (at -0.5 0) (size 0.5 0.5) (layers "F.Cu"))
)
"""
    assert parse_footprint(block) is None


def test_parse_footprint_layer_match_is_structural_not_substring():
    """A non-courtyard shape whose source text happens to contain the
    string "F.CrtYd" (e.g. as part of a larger token) must NOT be
    counted as courtyard. Tree walk reads the actual (layer …) child.
    """
    block = """\
(footprint "Foo"
\t(layer "F.Cu")
\t(at 0 0 0)
\t(property "Reference" "X1" (at 0 0 0))
\t(fp_rect (start -1 -1) (end 1 1)
\t\t(stroke (width 0.05) (type default))
\t\t(layer "F.SilkS")
\t)
\t(fp_rect (start -2 -2) (end 2 2)
\t\t(stroke (width 0.05) (type default))
\t\t(layer "F.CrtYd")
\t)
)
"""
    fp = parse_footprint(block)
    # Only the (layer "F.CrtYd") rect should be counted.
    assert fp["lx_min"] == -2 and fp["lx_max"] == 2
