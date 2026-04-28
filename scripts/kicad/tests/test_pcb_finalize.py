"""TDD: pcb_finalize.sync_pad_nets must use the structural set_pad_net path
and ensure the top-level (net N "name") declarations exist for every pad
net referenced.

The original was a copy of sync_netlist.update_pcb_nets's line-based
state machine, plus a "find max net id, append new declarations after
last net line" pass — both regex-based.
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from pcb_finalize import sync_pad_nets  # noqa: E402


PCB_FIXTURE = """\
(kicad_pcb
\t(version 20240108)
\t(generator pcbnew)
\t(net 0 "")
\t(net 1 "GND")
\t(footprint "Resistor_SMD:R_0402_1005Metric"
\t\t(layer "F.Cu")
\t\t(uuid "11111111-1111-1111-1111-111111111111")
\t\t(at 25 30 0)
\t\t(property "Reference" "R1" (at 0 -1.5 0))
\t\t(pad "1" smd rect (at -0.5 0) (size 0.5 0.55) (layers "F.Cu") (net 1 "GND"))
\t\t(pad "2" smd rect (at 0.5 0) (size 0.5 0.55) (layers "F.Cu"))
\t)
)
"""


def test_sync_pad_nets_assigns_named_net(tmp_path):
    pcb = tmp_path / "fixture.kicad_pcb"
    pcb.write_text(PCB_FIXTURE)
    sync_pad_nets(pcb, {("R1", "1"): "GND", ("R1", "2"): "+3V3"})

    out = pcb.read_text()
    # Pad 2 should now reference +3V3
    assert '(net "+3V3")' in out


def test_sync_pad_nets_declares_missing_top_level_net(tmp_path):
    pcb = tmp_path / "fixture.kicad_pcb"
    pcb.write_text(PCB_FIXTURE)
    sync_pad_nets(pcb, {("R1", "2"): "BRAND_NEW_NET"})
    out = pcb.read_text()
    # The top-level (net N "BRAND_NEW_NET") must exist for KiCad to
    # consider the netlist well-formed.
    assert '"BRAND_NEW_NET"' in out
    assert "(net 2 \"BRAND_NEW_NET\")" in out or "(net 1 \"BRAND_NEW_NET\")" in out


def test_sync_pad_nets_synthetic_for_unmapped_pad(tmp_path):
    pcb = tmp_path / "fixture.kicad_pcb"
    pcb.write_text(PCB_FIXTURE)
    sync_pad_nets(pcb, {})  # no mappings → both pads get synthetic
    out = pcb.read_text()
    # Synthetic net names should appear in pad refs
    assert "unconnected-(R1-Pad1)" in out
    assert "unconnected-(R1-Pad2)" in out
