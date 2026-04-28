"""TDD: PCBEditor.get_footprints() must work via sexpr parse, not regex.

Same `^\\t\\(footprint\\s+"` indent assumption as the gr_line bug —
real KiCad files happen to tab-indent footprints today, but
hand-written, generator-emitted, or older-format files don't have to,
and the regex-on-fields approach is fragile (e.g. the `(at ...)` regex
matches the FIRST `(at ...)` anywhere in the footprint block, which
could be a pad's `(at ...)` if the footprint's own `(at ...)` lacks
canonical placement).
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
\t(net 2 "VCC")
\t(footprint "Resistor_SMD:R_0402_1005Metric"
\t\t(layer "F.Cu")
\t\t(uuid "11111111-1111-1111-1111-111111111111")
\t\t(at 25.000 30.000 90.0)
\t\t(property "Reference" "R1"
\t\t\t(at 0 -1.5 0)
\t\t\t(layer "F.SilkS")
\t\t)
\t\t(property "Value" "10k"
\t\t\t(at 0 1.5 0)
\t\t\t(layer "F.Fab")
\t\t)
\t\t(fp_rect (start -0.7 -0.5) (end 0.7 0.5)
\t\t\t(stroke (width 0.05) (type default))
\t\t\t(layer "F.CrtYd")
\t\t)
\t\t(pad "1" smd rect
\t\t\t(at -0.5 0)
\t\t\t(size 0.5 0.55)
\t\t\t(layers "F.Cu" "F.Paste" "F.Mask")
\t\t\t(net 1 "GND")
\t\t)
\t\t(pad "2" smd rect
\t\t\t(at 0.5 0)
\t\t\t(size 0.5 0.55)
\t\t\t(layers "F.Cu" "F.Paste" "F.Mask")
\t\t\t(net 2 "VCC")
\t\t)
\t)
  (footprint "Capacitor_SMD:C_0402_1005Metric"
    (layer "B.Cu")
    (uuid "22222222-2222-2222-2222-222222222222")
    (at 40.000 50.000)
    (property "Reference" "C5"
      (at 0 1.5 0)
      (layer "B.SilkS")
    )
    (pad "1" smd rect
      (at -0.5 0)
      (size 0.5 0.55)
      (layers "B.Cu" "B.Paste" "B.Mask")
      (net 2 "VCC")
    )
    (pad "2" smd rect
      (at 0.5 0)
      (size 0.5 0.55)
      (layers "B.Cu" "B.Paste" "B.Mask")
      (net 1 "GND")
    )
  )
)
"""


def _write_fixture(tmp_path):
    pcb_path = tmp_path / "fixture.kicad_pcb"
    pcb_path.write_text(PCB_FIXTURE)
    return pcb_path


def test_get_footprints_finds_both_indent_styles(tmp_path):
    """Tab-indented R1 + space-indented C5 must both be returned."""
    editor = PCBEditor(str(_write_fixture(tmp_path)))
    fps = editor.get_footprints()
    refs = sorted(fp.reference_field.text.value for fp in fps)
    assert refs == ["C5", "R1"], (
        f"expected ['C5', 'R1'], got {refs} — space-indented footprint missing"
    )


def test_get_footprints_extracts_name_layer_uuid(tmp_path):
    editor = PCBEditor(str(_write_fixture(tmp_path)))
    fps = {fp.reference_field.text.value: fp for fp in editor.get_footprints()}
    assert fps["R1"]._footprint_name == "Resistor_SMD:R_0402_1005Metric"
    assert fps["R1"]._layer == "F.Cu"
    assert fps["R1"]._uuid == "11111111-1111-1111-1111-111111111111"
    assert fps["C5"]._footprint_name == "Capacitor_SMD:C_0402_1005Metric"
    assert fps["C5"]._layer == "B.Cu"
    assert fps["C5"]._uuid == "22222222-2222-2222-2222-222222222222"


def test_get_footprints_uses_top_level_at_not_pad_at(tmp_path):
    """Footprint's own `(at ...)` must win over the first `(at ...)` of any
    nested pad/property — the regex previously matched whichever appeared
    first in the text, which depends on declaration order.
    """
    editor = PCBEditor(str(_write_fixture(tmp_path)))
    fps = {fp.reference_field.text.value: fp for fp in editor.get_footprints()}
    assert abs(fps["R1"].position.x_mm - 25.0) < 1e-6
    assert abs(fps["R1"].position.y_mm - 30.0) < 1e-6
    assert abs(fps["R1"].orientation.degrees - 90.0) < 1e-6
    assert abs(fps["C5"].position.x_mm - 40.0) < 1e-6
    assert abs(fps["C5"].position.y_mm - 50.0) < 1e-6
    assert abs(fps["C5"].orientation.degrees - 0.0) < 1e-6


def test_get_footprints_extracts_pads(tmp_path):
    editor = PCBEditor(str(_write_fixture(tmp_path)))
    fps = {fp.reference_field.text.value: fp for fp in editor.get_footprints()}
    r1_pads = sorted(fps["R1"]._pads, key=lambda p: p.local_x)
    assert len(r1_pads) == 2
    assert r1_pads[0].number == "1" and r1_pads[1].number == "2"
    assert r1_pads[0].net_name == "GND"
    assert r1_pads[1].net_name == "VCC"
    # Pad 1 at local (-0.5, 0)
    assert abs(r1_pads[0].local_x - (-0.5)) < 1e-6
    assert abs(r1_pads[0].local_y - 0.0) < 1e-6


def test_get_footprints_extracts_courtyard(tmp_path):
    editor = PCBEditor(str(_write_fixture(tmp_path)))
    fps = {fp.reference_field.text.value: fp for fp in editor.get_footprints()}
    # R1 has F.CrtYd fp_rect from (-0.7, -0.5) to (0.7, 0.5)
    crt = fps["R1"]._courtyard
    assert crt is not None
    cx1, cy1, cx2, cy2 = crt
    assert abs(cx1 - (-0.7)) < 1e-6
    assert abs(cy1 - (-0.5)) < 1e-6
    assert abs(cx2 - 0.7) < 1e-6
    assert abs(cy2 - 0.5) < 1e-6
    # C5 has no courtyard
    assert fps["C5"]._courtyard is None
