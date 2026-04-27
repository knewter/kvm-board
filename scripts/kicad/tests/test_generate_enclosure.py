# /// script
# requires-python = ">=3.12"
# dependencies = ["pytest"]
# ///
"""Tests for TurboCase enclosure preparation."""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from generate_enclosure import EnclosureConfig, has_mounting_holes, prepare_turbocase_pcb


MINIMAL_PCB = """(kicad_pcb (version 20240108) (generator "test")
  (general
    (thickness 1.6)
  )
  (layers
    (0 "F.Cu" signal)
    (31 "B.Cu" signal)
    (44 "Edge.Cuts" user)
    (47 "F.CrtYd" user)
    (49 "F.Fab" user)
  )
  (gr_line (start 0 0) (end 20 0) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
  (gr_line (start 20 0) (end 20 10) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
  (gr_line (start 20 10) (end 0 10) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
  (gr_line (start 0 10) (end 0 0) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
  (footprint "USB_C_Receptacle_HRO_TYPE-C-31-M-12"
    (at 10 0 180)
    (layer "F.Cu")
    (property "Reference" "J1"
      (at 0 -5 0)
      (layer "F.Fab")
      (effects (font (size 1 1) (thickness 0.15)))
    )
    (property "Value" "USB_C"
      (at 0 5 0)
      (layer "F.Fab")
      (effects (font (size 1 1) (thickness 0.15)))
    )
    (attr smd)
    (fp_line (start -4.7 -1.9) (end -4.7 3.9) (stroke (width 0.1) (type solid)) (layer "F.Fab"))
    (fp_line (start -4.7 3.9) (end 4.7 3.9) (stroke (width 0.1) (type solid)) (layer "F.Fab"))
    (fp_line (start 4.7 3.9) (end 4.7 -1.9) (stroke (width 0.1) (type solid)) (layer "F.Fab"))
    (fp_line (start 4.7 -1.9) (end -4.7 -1.9) (stroke (width 0.1) (type solid)) (layer "F.Fab"))
  )
)"""


def test_prepare_turbocase_pcb_adds_layers_outline_connector_metadata_and_mounts(tmp_path):
    pcb = tmp_path / "board.kicad_pcb"
    out = tmp_path / "board.turbocase.kicad_pcb"
    pcb.write_text(MINIMAL_PCB)

    cfg = EnclosureConfig(
        margin_mm=2.0,
        mount_inset_mm=3.0,
        mount_dia_mm=4.0,
        hole_dia_mm=2.2,
        edge_refs={"J1"},
    )

    result = prepare_turbocase_pcb(pcb, out, cfg, mount_source="auto")
    text = out.read_text()

    assert result.case_bounds == (-2.0, -2.0, 22.0, 12.0)
    assert result.connector_heights == {"J1": 3.5}
    assert result.synthetic_mounts == 4

    assert '(55 "User.6" user)' in text
    assert '(56 "User.7" user)' in text
    assert '(start -2.0000 -2.0000)' in text
    assert '(end 22.0000 12.0000)' in text
    assert '(property "Footprint" "USB_C_Receptacle_HRO_TYPE-C-31-M-12"' in text
    assert '(property "Description" "USB_C_Receptacle_HRO_TYPE-C-31-M-12"' in text
    assert '(property "Height" "3.5"' in text
    assert '(at 3.0000 3.0000 0)' in text
    assert '(at 17.0000 7.0000 0)' in text
    assert text.count('(footprint "MountingHole:MountingHole_2.2mm_M2"') == 4


def test_has_mounting_holes_accepts_unqualified_embedded_names():
    text = """(kicad_pcb
      (footprint "MountingHole_2.2mm_M2"
        (property "Reference" "MH1")
      )
    )"""

    assert has_mounting_holes(text)


def test_prepare_turbocase_pcb_reuses_embedded_mounting_holes(tmp_path):
    pcb = tmp_path / "board.kicad_pcb"
    out = tmp_path / "board.turbocase.kicad_pcb"
    mount = """
  (footprint "MountingHole_2.2mm_M2"
    (at 3 3 0)
    (layer "F.Cu")
    (property "Reference" "MH1")
    (property "Value" "MountingHole")
    (pad "" np_thru_hole circle
      (at 0 0)
      (size 2.2 2.2)
      (drill 2.2)
      (layers "*.Cu" "*.Mask")
    )
  )
"""
    pcb.write_text(MINIMAL_PCB.rstrip()[:-1] + mount + "\n)")

    cfg = EnclosureConfig(
        margin_mm=2.0,
        mount_inset_mm=3.0,
        mount_dia_mm=4.0,
        hole_dia_mm=2.2,
        edge_refs={"J1"},
    )

    result = prepare_turbocase_pcb(pcb, out, cfg, mount_source="auto")
    text = out.read_text()

    assert result.synthetic_mounts == 0
    assert '(footprint "MountingHole:MountingHole_2.2mm_M2"' in text
    assert "TC_MH" not in text
