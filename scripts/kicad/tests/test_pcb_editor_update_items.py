"""TDD: PCBEditor.update_items() must update the footprint's own (at …)
exclusively, not a nested property/pad/fp_text (at …) that happens to be
declared first in the source text.

Real KiCad files happen to put the footprint's `(at ...)` first, but our
generators don't have to, and a regex that grabs "the first `(at ...)`
after a newline" is structurally wrong.
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from pcb_editor import PCBEditor  # noqa: E402


# Fixture where R1's property "Reference" `(at 0 -1.5 0)` is declared
# BEFORE the footprint's own placement `(at 25 30 90)`. The regex
# `(\n\s*\(at ...))` would grab the property's at first.
PCB_FIXTURE = """\
(kicad_pcb
\t(version 20240108)
\t(generator pcbnew)
\t(net 0 "")
\t(net 1 "GND")
\t(footprint "Resistor_SMD:R_0402_1005Metric"
\t\t(layer "F.Cu")
\t\t(uuid "11111111-1111-1111-1111-111111111111")
\t\t(property "Reference" "R1"
\t\t\t(at 0 -1.5 0)
\t\t\t(layer "F.SilkS")
\t\t)
\t\t(at 25.000 30.000 90.0)
\t\t(pad "1" smd rect (at -0.5 0) (size 0.5 0.55) (layers "F.Cu") (net 1 "GND"))
\t)
)
"""


def _editor(tmp_path):
    pcb_path = tmp_path / "fixture.kicad_pcb"
    pcb_path.write_text(PCB_FIXTURE)
    return PCBEditor(str(pcb_path))


def test_update_items_moves_footprint_not_property(tmp_path):
    """Reading R1 should give (25, 30, 90); updating its position should
    rewrite the FOOTPRINT's `(at ...)`, not the property's nested at.
    """
    editor = _editor(tmp_path)
    fps = editor.get_footprints()
    assert len(fps) == 1
    r1 = fps[0]
    assert abs(r1.position.x_mm - 25.0) < 1e-6
    assert abs(r1.position.y_mm - 30.0) < 1e-6

    # Move R1 to (50, 60), keep rotation 90
    from pcb_editor import _Vec2, _Angle
    r1.position = _Vec2.from_xy_mm(50.0, 60.0)
    r1.orientation = _Angle(degrees=90.0)
    editor.update_items([r1])

    # The footprint's at should now be 50, 60, 90; the property's at must
    # remain 0, -1.5, 0.
    reloaded = PCBEditor(editor.path)  # path is fine; we haven't saved
    # Bypass save: query the in-memory editor directly
    fps2 = editor.get_footprints()
    assert abs(fps2[0].position.x_mm - 50.0) < 1e-6
    assert abs(fps2[0].position.y_mm - 60.0) < 1e-6

    # Property "Reference" R1's nested (at 0 -1.5 0) must NOT have been
    # mutated. We check directly in the file content.
    content = editor._content
    # The reference property's nested at — find by surrounding context
    assert '(at 0 -1.5 0)' in content, (
        "the property's (at 0 -1.5 0) was overwritten when only the footprint's "
        "own (at ...) should change"
    )


def test_update_items_round_trips_through_save_and_reload(tmp_path):
    editor = _editor(tmp_path)
    fps = editor.get_footprints()
    r1 = fps[0]
    from pcb_editor import _Vec2
    r1.position = _Vec2.from_xy_mm(77.5, 88.25)
    editor.update_items([r1])
    editor.save()

    reloaded = PCBEditor(editor.path)
    fps2 = reloaded.get_footprints()
    assert abs(fps2[0].position.x_mm - 77.5) < 1e-6
    assert abs(fps2[0].position.y_mm - 88.25) < 1e-6


def test_update_items_drops_rotation_when_zero(tmp_path):
    editor = _editor(tmp_path)
    fps = editor.get_footprints()
    r1 = fps[0]
    from pcb_editor import _Vec2, _Angle
    r1.position = _Vec2.from_xy_mm(10.0, 20.0)
    r1.orientation = _Angle(degrees=0.0)
    editor.update_items([r1])

    # When rotation is zero, KiCad convention is to omit it. The serialized
    # at should be `(at 10 20)` not `(at 10 20 0)`.
    assert "(at 10 20)" in editor._content, (
        "rotation 0 should be omitted from (at ...)"
    )
