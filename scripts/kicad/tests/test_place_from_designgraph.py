# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest"]
# ///
"""Tests for DesignGraph placement helpers."""

import os
import sys
from types import SimpleNamespace

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from place_from_designgraph import (
    _group_near_pairs,
    _legalize_edge_connectors,
    _pack_intervals_1d,
    build_netlist_from_toml,
)


def test_pack_intervals_removes_overlap_preserving_order():
    packed = _pack_intervals_1d(
        [(0, 10.0, 5.0), (1, 12.0, 4.0), (2, 13.0, 3.0)],
        axis_min=0.0,
        axis_max=40.0,
        gap=1.0,
    )

    assert packed[0] < packed[1] < packed[2]
    assert packed[1] - packed[0] >= 5.0 + 4.0 + 1.0
    assert packed[2] - packed[1] >= 4.0 + 3.0 + 1.0


def test_pack_intervals_degrades_gap_when_axis_is_tight():
    packed = _pack_intervals_1d(
        [(0, 5.0, 5.0), (1, 6.0, 5.0)],
        axis_min=0.0,
        axis_max=20.0,
        gap=4.0,
    )

    assert packed[0] == 5.0
    assert packed[1] == 15.0


def test_edge_connector_legalizer_moves_only_along_edge_axis():
    pi = SimpleNamespace(
        kicad_refs=["J6", "J8"],
        comp_refs=["J6", "J8"],
        comp_widths=[18.0, 10.0],
        comp_heights=[8.0, 8.0],
        edge_constraints=[
            {"ref": "J6", "side": "top"},
            {"ref": "J8", "side": "top"},
        ],
    )
    cfg = SimpleNamespace(width=40.0, height=30.0, edge_margin=1.0, min_component_clearance=1.0)
    result = {
        "J6": (20.0, 5.0, 180.0),
        "J8": (22.0, 5.0, 180.0),
    }

    _legalize_edge_connectors(result, pi, cfg)

    assert result["J6"][1:] == (5.0, 180.0)
    assert result["J8"][1:] == (5.0, 180.0)
    assert result["J8"][0] - result["J6"][0] >= 18.0 / 2.0 + 10.0 / 2.0 + 1.0


def test_bottom_edge_connector_legalizer_avoids_cartouche_slot():
    pi = SimpleNamespace(
        kicad_refs=["J5", "J10"],
        comp_refs=["J5", "J10"],
        comp_widths=[12.0, 14.0],
        comp_heights=[8.0, 8.0],
        edge_constraints=[
            {"ref": "J5", "side": "bottom"},
            {"ref": "J10", "side": "bottom"},
        ],
        module_constraints=[],
    )
    cfg = SimpleNamespace(width=100.0, height=80.0, edge_margin=1.0, min_component_clearance=1.0)
    result = {
        "J5": (82.0, 75.0, 0.0),
        "J10": (90.0, 75.0, 0.0),
    }

    _legalize_edge_connectors(result, pi, cfg)

    cartouche_start = cfg.width * 0.6 - 1.0
    assert result["J5"][0] + pi.comp_widths[0] / 2.0 <= cartouche_start
    assert result["J10"][0] + pi.comp_widths[1] / 2.0 <= cartouche_start


def test_group_constraints_become_proximity_pairs():
    pi = SimpleNamespace(
        comp_widths=[7.0, 2.0, 2.0],
        comp_heights=[7.0, 1.0, 1.0],
        group_constraints=[
            {"refs": ["U1", "C1", "C2"], "spacing": 1.0},
        ],
    )

    pairs = _group_near_pairs(pi, {"U1": 0, "C1": 1, "C2": 2})

    assert (0, 1) in pairs
    assert (0, 2) in pairs
    assert (1, 2) in pairs
    assert pairs[(0, 1)] >= 3.0


def test_build_netlist_resolves_subcircuit_port_aliases(tmp_path, monkeypatch):
    design_dir = tmp_path / "design"
    design_dir.mkdir()
    (design_dir / "a.toml").write_text(
        """
[subcircuit]
name = "a"

[ports]
LOCAL = "GLOBAL"

[[net]]
name = "LOCAL"
pins = ["U1.1"]
port = "LOCAL"
"""
    )
    (design_dir / "b.toml").write_text(
        """
[subcircuit]
name = "b"

[ports]
OTHER = "GLOBAL"

[[net]]
name = "OTHER"
pins = ["J1.1"]
port = "OTHER"
"""
    )
    board = design_dir / "board.toml"
    board.write_text(
        """
[board]
name = "test"
width = 10
height = 10
layers = 2
stackup = ["F.Cu", "B.Cu"]

[imports]
a = "a.toml"
b = "b.toml"
"""
    )
    monkeypatch.setenv("DESIGN_TOML", str(board))
    pi = SimpleNamespace(comp_refs=["a.U1", "b.J1"])

    netlist = build_netlist_from_toml(pi)

    assert "GLOBAL" in netlist.nets
    assert [pad[0] for pad in netlist.nets["GLOBAL"].pads] == ["a.U1", "b.J1"]
    assert "LOCAL" not in netlist.nets
    assert "OTHER" not in netlist.nets
