"""TDD: embed_footprints.apply_model_overrides_to_pcb via PCBEditor.

The existing footprint-iterator regex `[ \\t]+\\(footprint "([^"]+)"` is
permissive enough to accept either tab- or space-indented footprints
(unlike the stricter `^\\t\\(footprint` regex in PCBEditor that bit
us in cycle 4), so there's no indent bug to expose. These tests are
regression coverage for the structural rewrite that drops the regex
and routes through PCBEditor.get_footprints().
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from embed_footprints import apply_model_overrides_to_pcb  # noqa: E402


PCB_FIXTURE = """\
(kicad_pcb
\t(version 20240108)
\t(generator pcbnew)
\t(net 0 "")
\t(footprint "Resistor_SMD:R_0402_1005Metric"
\t\t(layer "F.Cu")
\t\t(uuid "11111111-1111-1111-1111-111111111111")
\t\t(at 25 30 0)
\t\t(property "Reference" "R1" (at 0 -1.5 0))
\t\t(model "old/path/r.step"
\t\t\t(offset (xyz 0 0 0))
\t\t\t(scale (xyz 1 1 1))
\t\t\t(rotate (xyz 0 0 0))
\t\t)
\t)
\t(footprint "Capacitor_SMD:C_0402_1005Metric"
\t\t(layer "F.Cu")
\t\t(uuid "22222222-2222-2222-2222-222222222222")
\t\t(at 40 50 0)
\t\t(property "Reference" "C1" (at 0 -1.5 0))
\t)
)
"""


def test_apply_model_overrides_replaces_existing_model_path(tmp_path):
    pcb_path = tmp_path / "fixture.kicad_pcb"
    pcb_path.write_text(PCB_FIXTURE)
    n = apply_model_overrides_to_pcb(str(pcb_path), {"R1": "new/path/r.step"})
    assert n == 1
    out = pcb_path.read_text()
    assert '(model "new/path/r.step"' in out
    assert "old/path/r.step" not in out


def test_apply_model_overrides_inserts_when_missing(tmp_path):
    pcb_path = tmp_path / "fixture.kicad_pcb"
    pcb_path.write_text(PCB_FIXTURE)
    n = apply_model_overrides_to_pcb(str(pcb_path), {"C1": "cap/path.step"})
    assert n == 1
    out = pcb_path.read_text()
    assert '(model "cap/path.step"' in out


def test_apply_model_overrides_no_op_when_no_overrides_match(tmp_path):
    pcb_path = tmp_path / "fixture.kicad_pcb"
    pcb_path.write_text(PCB_FIXTURE)
    before = pcb_path.read_text()
    n = apply_model_overrides_to_pcb(str(pcb_path), {"X99": "irrelevant"})
    assert n == 0
    assert pcb_path.read_text() == before
