"""TDD: crop_board's footprint shift must update the footprint's OWN
(at …), not the first (at …) in the source — same trap as cycle 7.

A footprint with a property declared before its own placement would
silently shift the property's text anchor instead of the footprint
when re-cropped, leaving the part visually offset from where the
crop intended.
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from crop_board import crop_content  # noqa: E402


PCB_FIXTURE = """\
(kicad_pcb
\t(version 20240108)
\t(generator pcbnew)
\t(layers (44 "Edge.Cuts" user))
  (gr_line (start 0 0) (end 100 0) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
  (gr_line (start 100 0) (end 100 80) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
  (gr_line (start 100 80) (end 0 80) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
  (gr_line (start 0 80) (end 0 0) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
\t(footprint "Foo:Bar"
\t\t(layer "F.Cu")
\t\t(uuid "u1")
\t\t(property "Reference" "R1"
\t\t\t(at 0 -1.5 0)
\t\t\t(layer "F.SilkS")
\t\t)
\t\t(at 50 40 0)
\t)
)
"""


def test_crop_shifts_footprint_own_at_not_property_at():
    """Crop from 100x80 to 90x80 anchored top-right shifts everything by
    dx = -10. The footprint's own (at 50 40 0) should become (at 40 40 0).
    The property's nested (at 0 -1.5 0) is in LOCAL footprint coords and
    must NOT change — moving it would visually offset the silkscreen.
    """
    out = crop_content(PCB_FIXTURE, width=90.0, height=80.0,
                       anchor_x="right", anchor_y="top")
    # Footprint's at: shifted from 50 to 40 (dx=-10). The crop's _fmt
    # helper formats with 4 decimals, so the actual output is "40.0000".
    assert "(at 40.0000 40.0000 0)" in out, (
        f"footprint at not shifted to 40,40; output:\n{out}"
    )
    # Property's at: unchanged. Local coords don't move with the crop.
    assert "(at 0 -1.5 0)" in out, (
        "property's nested (at 0 -1.5 0) was clobbered — local-coord field "
        "must not move with the crop"
    )
