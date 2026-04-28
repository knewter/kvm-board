"""TDD: PCBEditor.get_nets() / _ensure_nets() must walk sexpr.

Today the regexes `\\(net\\s+(\\d+)\\s+"([^"]*)"\\)` and
`\\(net\\s+"([^"]+)"\\)` scan the whole file, which is fine when
the document is well-formed — but they can ALSO match `(net ...)`
substrings appearing inside string atoms (e.g. a `(property "Note"
"the (net 99 \\"foo\\")")` literal would falsely register net 99).
Tree-walking is structurally correct and immune to that class of bug.

These tests cover both KiCad <=9 (`(net N "name")`) and KiCad 10
(`(net "name")` only) numbering schemes.
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from pcb_editor import PCBEditor  # noqa: E402


PCB_KICAD9 = """\
(kicad_pcb
\t(version 20240108)
\t(generator pcbnew)
\t(net 0 "")
\t(net 1 "GND")
\t(net 2 "+3V3")
\t(net 7 "DDC_SDA")
\t(footprint "X:Y"
\t\t(uuid "u1")
\t\t(at 10 10 0)
\t\t(property "Reference" "U1" (at 0 0 0))
\t\t(pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "GND"))
\t)
)
"""


PCB_KICAD10 = """\
(kicad_pcb
\t(version 20240108)
\t(generator pcbnew)
\t(footprint "X:Y"
\t\t(uuid "u1")
\t\t(at 10 10 0)
\t\t(property "Reference" "U1" (at 0 0 0))
\t\t(pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net "GND"))
\t\t(pad "2" smd rect (at 1 0) (size 1 1) (layers "F.Cu") (net "VCC"))
\t)
\t(zone (net "GND") (layer "F.Cu") (uuid "z1") (clearance 0.25) (min_thickness 0.2)
\t\t(polygon (pts (xy 0 0) (xy 10 0) (xy 10 10) (xy 0 10)))
\t)
)
"""


def _editor(tmp_path, body):
    pcb_path = tmp_path / "fixture.kicad_pcb"
    pcb_path.write_text(body)
    return PCBEditor(str(pcb_path))


def test_get_nets_kicad9_format(tmp_path):
    nets = _editor(tmp_path, PCB_KICAD9).get_nets()
    by_name = {n.name: n.id for n in nets}
    assert by_name == {"": 0, "GND": 1, "+3V3": 2, "DDC_SDA": 7}


def test_get_nets_kicad10_format_assigns_synthetic_ids(tmp_path):
    nets = _editor(tmp_path, PCB_KICAD10).get_nets()
    names = sorted(n.name for n in nets)
    assert names == ["GND", "VCC"]
    # Synthetic ids must be unique and non-zero
    ids = {n.id for n in nets}
    assert len(ids) == 2
    assert 0 not in ids


def test_net_id_lookup_returns_correct_id(tmp_path):
    editor = _editor(tmp_path, PCB_KICAD9)
    editor._ensure_nets()
    assert editor._net_id("GND") == 1
    assert editor._net_id("DDC_SDA") == 7
    assert editor._net_id("nonexistent") == 0


def test_net_inside_string_literal_does_not_register(tmp_path):
    """Property text containing the literal substring `(net 99 "foo")` must
    NOT be picked up as a real net — that's a regex-only failure mode.
    """
    body = """\
(kicad_pcb
\t(version 20240108)
\t(net 0 "")
\t(net 1 "GND")
\t(footprint "X:Y"
\t\t(uuid "u1")
\t\t(at 10 10 0)
\t\t(property "Note" "the (net 99 \\"phantom\\")" (at 0 0 0))
\t\t(pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "GND"))
\t)
)
"""
    nets = _editor(tmp_path, body).get_nets()
    by_name = {n.name: n.id for n in nets}
    assert by_name == {"": 0, "GND": 1}, (
        f"phantom net leaked from string literal: {by_name}"
    )
