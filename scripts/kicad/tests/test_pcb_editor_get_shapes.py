"""TDD: PCBEditor.get_shapes() must return shapes regardless of indentation.

The legacy regex `^\\t\\(gr_(line|rect|arc)\\b` requires a tab at column 0,
so it silently misses gr_lines indented with spaces. That's the root
cause of the duplicate Edge.Cuts outline observed on 2026-04-28: the
input PCB had four space-indented gr_line edges that get_shapes() never
saw, so phase_1_board_outline could not remove them before writing its
own gr_rect on top.
"""
from __future__ import annotations

import os
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from pcb_editor import PCBEditor  # noqa: E402


# Minimal valid-enough .kicad_pcb fragment exhibiting the indentation mix
# from the real `kvm-carrier-routed.kicad_pcb` failure case.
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
\t\t(44 "Edge.Cuts" user)
\t)
\t(setup)
\t(net 0 "")
      (gr_line (start 0.0000 0.0000) (end 102.7000 0.0000) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
  (gr_line (start 102.7000 0.0000) (end 102.7000 91.4000) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
  (gr_line (start 102.7000 91.4000) (end 0.0000 91.4000) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
  (gr_line (start 0.0000 91.4000) (end 0.0000 0.0000) (stroke (width 0.05) (type default)) (layer "Edge.Cuts"))
\t(gr_rect
\t\t(start 97.150000 49.300000)
\t\t(end 199.850000 140.700000)
\t\t(stroke (width 0.05) (type default))
\t\t(fill none)
\t\t(layer "Edge.Cuts")
\t\t(uuid "5ffaaabc-13b7-4c10-9a57-47e1ce40293d")
\t)
)
"""


def _write_fixture(tmp_path: Path) -> Path:
    pcb_path = tmp_path / "fixture.kicad_pcb"
    pcb_path.write_text(PCB_FIXTURE)
    return pcb_path


def test_get_shapes_finds_all_edge_cuts_regardless_of_indent(tmp_path):
    pcb_path = _write_fixture(tmp_path)
    editor = PCBEditor(str(pcb_path))
    shapes = editor.get_shapes()
    edge_cuts = [s for s in shapes if s.layer == "Edge.Cuts"]
    # 4 gr_lines (space-indented) + 1 gr_rect (tab-indented) = 5
    assert len(edge_cuts) == 5, (
        f"expected 5 Edge.Cuts shapes, got {len(edge_cuts)}: "
        f"{[(s.shape_type, s.layer) for s in edge_cuts]}"
    )


def test_get_shapes_distinguishes_line_vs_rect(tmp_path):
    pcb_path = _write_fixture(tmp_path)
    editor = PCBEditor(str(pcb_path))
    shapes = editor.get_shapes()
    edge_cuts = [s for s in shapes if s.layer == "Edge.Cuts"]
    types = sorted(s.shape_type for s in edge_cuts)
    assert types == ["line", "line", "line", "line", "rect"]


def test_get_shapes_extracts_start_and_end_coords(tmp_path):
    # Coordinates come out in nm (KiCad internal units) for parity with
    # the legacy parser — multiplied by 1e6 from mm.
    pcb_path = _write_fixture(tmp_path)
    editor = PCBEditor(str(pcb_path))
    shapes = editor.get_shapes()
    rects = [s for s in shapes if s.shape_type == "rect"]
    assert len(rects) == 1
    rect = rects[0]
    assert rect.start is not None and rect.end is not None
    # Start (97.15, 49.3) mm → (97_150_000, 49_300_000) nm
    assert abs(rect.start.x_mm - 97.15) < 1e-6
    assert abs(rect.start.y_mm - 49.30) < 1e-6
    assert abs(rect.end.x_mm - 199.85) < 1e-6
    assert abs(rect.end.y_mm - 140.70) < 1e-6


def test_get_shapes_returns_uuid_for_rect(tmp_path):
    pcb_path = _write_fixture(tmp_path)
    editor = PCBEditor(str(pcb_path))
    shapes = editor.get_shapes()
    rects = [s for s in shapes if s.shape_type == "rect"]
    assert rects[0]._uuid == "5ffaaabc-13b7-4c10-9a57-47e1ce40293d"


# ---------------------------------------------------------------------------
# remove_items end-to-end (the actual workflow phase_1_board_outline uses)
# ---------------------------------------------------------------------------

def test_remove_items_removes_all_shapes_from_get_shapes(tmp_path):
    """The phase_1_board_outline pipeline does:
       existing = [s for s in board.get_shapes() if s.layer == "Edge.Cuts"]
       board.remove_items(existing)
    For the bug fix to actually work end-to-end, remove_items must be
    able to delete every shape that get_shapes returned — including
    UUID-less, space-indented gr_lines.
    """
    pcb_path = _write_fixture(tmp_path)
    editor = PCBEditor(str(pcb_path))

    edge_cuts_before = [s for s in editor.get_shapes() if s.layer == "Edge.Cuts"]
    assert len(edge_cuts_before) == 5  # established by the prior test

    editor.remove_items(edge_cuts_before)

    edge_cuts_after = [s for s in editor.get_shapes() if s.layer == "Edge.Cuts"]
    assert len(edge_cuts_after) == 0, (
        f"remove_items left {len(edge_cuts_after)} Edge.Cuts shapes behind: "
        f"{[(s.shape_type, s._uuid) for s in edge_cuts_after]}"
    )


def test_remove_items_preserves_non_edge_cuts_geometry(tmp_path):
    """Sanity: removing Edge.Cuts must NOT delete other top-level forms
    like (paper "A4") or (layers ...).
    """
    pcb_path = _write_fixture(tmp_path)
    editor = PCBEditor(str(pcb_path))

    edge_cuts = [s for s in editor.get_shapes() if s.layer == "Edge.Cuts"]
    editor.remove_items(edge_cuts)

    # File must still contain the layers stack and paper size.
    assert '"Edge.Cuts"' in editor._content or "Edge.Cuts" in editor._content
    # Specifically the (layers ...) declaration of Edge.Cuts (layer 44) is preserved
    assert '(44 "Edge.Cuts" user)' in editor._content
    assert '(paper "A4")' in editor._content


def test_remove_items_round_trips_through_save_and_reload(tmp_path):
    """End-to-end: remove → save → reload → no Edge.Cuts shapes."""
    pcb_path = _write_fixture(tmp_path)
    editor = PCBEditor(str(pcb_path))
    edge_cuts = [s for s in editor.get_shapes() if s.layer == "Edge.Cuts"]
    editor.remove_items(edge_cuts)
    editor.save()

    reloaded = PCBEditor(str(pcb_path))
    assert len([s for s in reloaded.get_shapes() if s.layer == "Edge.Cuts"]) == 0
