import json
import subprocess
from pathlib import Path


SCRIPT = Path(__file__).resolve().parents[1] / "extract_extents.py"


def run_extract(path: Path) -> dict:
    out = subprocess.check_output(["uv", "run", str(SCRIPT), str(path)], text=True)
    return json.loads(out)


def test_extract_extents_includes_empty_npth_mounting_hole(tmp_path):
    pcb = tmp_path / "mount.kicad_pcb"
    pcb.write_text(
        """(kicad_pcb
  (footprint "MountingHole_3.2mm_M3"
    (at 10 10)
    (property "Reference" "MH1")
    (fp_circle
      (center 0 0)
      (end 3.45 0)
      (stroke (width 0.05) (type solid))
      (fill no)
      (layer "F.CrtYd")
    )
    (pad "" np_thru_hole circle
      (at 0 0)
      (size 3.2 3.2)
      (drill 3.2)
      (layers "*.Cu" "*.Mask")
    )
  )
)"""
    )

    extents = run_extract(pcb)

    assert extents["MH1"]["width"] == 6.9
    assert extents["MH1"]["height"] == 6.9


def test_extract_extents_uses_footprint_own_at_not_property_at(tmp_path):
    """When the property "Reference" (with its own (at …)) appears
    BEFORE the footprint's own placement, regex parsers grab the
    property's (at …) and misreport rotation. Tree-walking the
    footprint reads the direct-child (at …) reliably.
    """
    pcb = tmp_path / "fp.kicad_pcb"
    pcb.write_text(
        """(kicad_pcb
  (footprint "Resistor_SMD:R_0402_1005Metric"
    (property "Reference" "R1"
      (at 0 -1.5 0)
      (layer "F.SilkS")
    )
    (at 25 30 90)
    (fp_rect (start -0.7 -0.5) (end 0.7 0.5)
      (stroke (width 0.05) (type default))
      (layer "F.CrtYd")
    )
    (pad "1" smd rect (at -0.5 0) (size 0.5 0.55) (layers "F.Cu"))
  )
)"""
    )
    extents = run_extract(pcb)
    # R1 should be present and dimensions match the union of pad bbox
    # (~1.5 wide at -0.75..0.75 from pad-1 alone) and courtyard
    # (-0.7..0.7). The combined width is 1.45 (max(0.7, 0.75) + max(0.7, 0.75)).
    assert "R1" in extents
    assert abs(extents["R1"]["width"] - 1.45) < 0.01
    assert abs(extents["R1"]["height"] - 1.0) < 0.01


def test_extract_extents_accepts_unquoted_pad_names(tmp_path):
    pcb = tmp_path / "unquoted.kicad_pcb"
    pcb.write_text(
        """(kicad_pcb
  (footprint "Generated"
    (at 0 0)
    (property "Reference" "J1")
    (pad 1 thru_hole circle
      (at 0 0)
      (size 1 1)
      (drill 0.5)
      (layers "*.Cu" "*.Mask")
    )
    (pad 2 thru_hole circle
      (at 4 0)
      (size 1 1)
      (drill 0.5)
      (layers "*.Cu" "*.Mask")
    )
  )
)"""
    )

    extents = run_extract(pcb)

    assert extents["J1"]["width"] == 5.0
    assert extents["J1"]["pads"]["1"] == [0.0, 0.0]
    assert extents["J1"]["pads"]["2"] == [4.0, 0.0]
