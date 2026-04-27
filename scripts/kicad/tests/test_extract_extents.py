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
