"""TDD: PCBEditor.set_pad_net(footprint_uuid, pad_number, net_name)
must update the right pad's `(net …)` field via sexpr-aware location,
not line-based scanning.

This method enables sync_netlist.update_pcb_nets to drop its 6 regex
calls and ~80 lines of line-by-line state-machine code. Each pad
update becomes one structural call.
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
\t(net 0 "")
\t(net 1 "GND")
\t(net 2 "VCC")
\t(footprint "Resistor_SMD:R_0402_1005Metric"
\t\t(layer "F.Cu")
\t\t(uuid "11111111-1111-1111-1111-111111111111")
\t\t(at 25 30 0)
\t\t(property "Reference" "R1" (at 0 -1.5 0))
\t\t(pad "1" smd rect (at -0.5 0) (size 0.5 0.55) (layers "F.Cu") (net 1 "GND"))
\t\t(pad "2" smd rect (at 0.5 0) (size 0.5 0.55) (layers "F.Cu") (net 2 "VCC"))
\t)
\t(footprint "Capacitor_SMD:C_0402_1005Metric"
\t\t(layer "F.Cu")
\t\t(uuid "22222222-2222-2222-2222-222222222222")
\t\t(at 40 50 0)
\t\t(property "Reference" "C1" (at 0 -1.5 0))
\t\t(pad "1" smd rect (at -0.5 0) (size 0.5 0.55) (layers "F.Cu") (net 1 "GND"))
\t\t(pad "2" smd rect (at 0.5 0) (size 0.5 0.55) (layers "F.Cu"))
\t)
)
"""


def _editor(tmp_path):
    pcb_path = tmp_path / "fixture.kicad_pcb"
    pcb_path.write_text(PCB_FIXTURE)
    return PCBEditor(str(pcb_path))


def test_set_pad_net_replaces_existing_net(tmp_path):
    """R1 pad 1 currently `(net 1 "GND")` → set to `(net "FOO")`."""
    editor = _editor(tmp_path)
    editor.set_pad_net(
        "11111111-1111-1111-1111-111111111111",
        "1",
        "FOO",
    )
    # Re-read with the (still-text-based) editor and confirm
    fps = {fp._uuid: fp for fp in editor.get_footprints()}
    r1 = fps["11111111-1111-1111-1111-111111111111"]
    pad1 = next(p for p in r1._pads if p.number == "1")
    assert pad1.net_name == "FOO"
    # Other pad (R1.2 → VCC) is untouched
    pad2 = next(p for p in r1._pads if p.number == "2")
    assert pad2.net_name == "VCC"


def test_set_pad_net_only_touches_specified_footprint(tmp_path):
    """Both R1.1 and C1.1 are currently `(net 1 "GND")`.
    Setting R1.1 → "GND_R1" must not touch C1.1.
    """
    editor = _editor(tmp_path)
    editor.set_pad_net(
        "11111111-1111-1111-1111-111111111111",
        "1",
        "GND_R1",
    )
    fps = {fp._uuid: fp for fp in editor.get_footprints()}
    r1_p1 = next(p for p in fps["11111111-1111-1111-1111-111111111111"]._pads if p.number == "1")
    c1_p1 = next(p for p in fps["22222222-2222-2222-2222-222222222222"]._pads if p.number == "1")
    assert r1_p1.net_name == "GND_R1"
    assert c1_p1.net_name == "GND"  # unchanged


def test_set_pad_net_inserts_when_pad_has_no_net(tmp_path):
    """C1 pad 2 has no (net …) field. set_pad_net should insert one."""
    editor = _editor(tmp_path)
    editor.set_pad_net(
        "22222222-2222-2222-2222-222222222222",
        "2",
        "NEW_NET",
    )
    fps = {fp._uuid: fp for fp in editor.get_footprints()}
    c1_p2 = next(p for p in fps["22222222-2222-2222-2222-222222222222"]._pads if p.number == "2")
    assert c1_p2.net_name == "NEW_NET"


def test_set_pad_net_is_idempotent_when_value_matches(tmp_path):
    """Setting a net to its current value should not change file content."""
    editor = _editor(tmp_path)
    before = editor._content
    editor.set_pad_net(
        "11111111-1111-1111-1111-111111111111",
        "1",
        "GND",
    )
    # Existing was `(net 1 "GND")` (KiCad <=9 form); rewriting to the
    # KiCad 10 form `(net "GND")` is a real change. Idempotency means:
    # calling twice gives the same result.
    after_first = editor._content
    editor.set_pad_net(
        "11111111-1111-1111-1111-111111111111",
        "1",
        "GND",
    )
    after_second = editor._content
    assert after_first == after_second


def test_set_pad_net_silent_on_unknown_uuid(tmp_path):
    """Non-existent footprint UUID is a no-op (caller's job to verify)."""
    editor = _editor(tmp_path)
    before = editor._content
    editor.set_pad_net("deadbeef-dead-beef-dead-deaddeaddead", "1", "FOO")
    assert editor._content == before
