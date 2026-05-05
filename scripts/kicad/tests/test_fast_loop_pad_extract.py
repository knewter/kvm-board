from pathlib import Path
from types import SimpleNamespace

from fast_loop import (
    base_routing_net_weights,
    drc_failed_net_weights,
    extract_pad_positions,
    routing_feedback_exclusion_zones,
)


def test_extract_pad_positions_uses_footprint_at_before_reference_property(tmp_path: Path) -> None:
    pcb = tmp_path / "board.kicad_pcb"
    pcb.write_text(
        """
(kicad_pcb
  (footprint "Package_BGA:Test"
    (locked yes)
    (at 40.5 32.25 0)
    (layer "F.Cu")
    (property "Reference" "U5"
      (at 0 -3.5 0)
      (layer "F.Fab")
    )
    (pad "1" smd circle
      (at 1.0 2.0)
      (size 0.35 0.35)
      (layers "F.Cu")
      (net "TEST")
    )
    (pad "2" smd circle
      (at 2.0 2.0)
      (size 0.35 0.35)
      (layers "F.Cu")
      (net "TEST")
    )
  )
)
""".strip()
    )

    pads = extract_pad_positions(str(pcb))

    assert pads["TEST"][0][:2] == [41.5, 34.25]
    assert pads["TEST"][1][:2] == [42.5, 34.25]


def test_extract_pad_positions_uses_kicad_clockwise_rotation(tmp_path: Path) -> None:
    pcb = tmp_path / "board.kicad_pcb"
    pcb.write_text(
        """
(kicad_pcb
  (footprint "TerminalBlock:Test"
    (at 10 20 270)
    (layer "F.Cu")
    (property "Reference" "J1"
      (at 0 0 0)
      (layer "F.Fab")
    )
    (pad "1" thru_hole circle
      (at 2.54 0)
      (size 1.1 1.1)
      (layers "*.Cu" "*.Mask")
      (net "SIG")
    )
    (pad "2" thru_hole circle
      (at 5.08 0)
      (size 1.1 1.1)
      (layers "*.Cu" "*.Mask")
      (net "SIG")
    )
  )
)
""".strip()
    )

    pads = extract_pad_positions(str(pcb))

    assert pads["SIG"][0][:2] == [10.0, 22.54]
    assert pads["SIG"][1][:2] == [10.0, 25.08]
    assert pads["__pad_refs__"][0][:5] == ["SIG", "J1", "1", 10.0, 22.54]


def test_base_routing_net_weights_boosts_diff_pairs_and_bga_signals() -> None:
    pi = SimpleNamespace(comp_refs=["U5", "J1"], bga_indices=[0])
    pin_to_net = {
        ("U5", "A1"): "CSI_D0P",
        ("U5", "A2"): "LOCAL_CTRL",
        ("U5", "A3"): "+1V2",
        ("J1", "1"): "LOCAL_CTRL",
    }
    net_meta = {
        "diff_pairs": [{"positive": ["CSI_D0P"], "negative": ["CSI_D0N"]}],
        "power_nets": {"+1V2"},
        "ground_nets": {"GND"},
    }

    weights = base_routing_net_weights(pin_to_net, pi, net_meta, plane_nets={"+1V2"})

    assert weights["CSI_D0P"] == 6.0
    assert weights["CSI_D0N"] == 6.0
    assert weights["LOCAL_CTRL"] == 3.0
    assert "+1V2" not in weights


def test_extract_pad_positions_treats_npth_as_obstacle(tmp_path: Path) -> None:
    pcb = tmp_path / "board.kicad_pcb"
    pcb.write_text(
        """
(kicad_pcb
  (footprint "Connector:Test"
    (at 10 20 0)
    (property "Reference" "J1"
      (at 0 0 0)
      (layer "F.Fab")
    )
    (pad "" np_thru_hole circle
      (at 1.5 2.5)
      (size 1.0 1.0)
      (layers "*.Cu" "*.Mask")
    )
  )
)
""".strip()
    )

    pads = extract_pad_positions(str(pcb))

    assert pads["__pth_obstacle__J1_"][0][:5] == [11.5, 22.5, 0.5, 0.5, 255]


def test_extract_pad_positions_does_not_leak_next_pad_net_into_npth(tmp_path: Path) -> None:
    pcb = tmp_path / "board.kicad_pcb"
    pcb.write_text(
        """
(kicad_pcb
  (footprint "Connector:Test"
    (at 10 20 0)
    (property "Reference" "J1"
      (at 0 0 0)
      (layer "F.Fab")
    )
    (pad "" np_thru_hole circle
      (at 1.5 2.5)
      (size 1.0 1.0)
      (layers "*.Cu" "*.Mask")
    )
    (pad "S1" thru_hole oval
      (at 3.0 0.0)
      (size 1.0 2.0)
      (layers "*.Cu" "*.Mask")
      (net "GND")
    )
    (pad "S2" thru_hole oval
      (at 4.0 0.0)
      (size 1.0 2.0)
      (layers "*.Cu" "*.Mask")
      (net "GND")
    )
  )
)
""".strip()
    )

    pads = extract_pad_positions(str(pcb))

    assert pads["__pth_obstacle__J1_"][0][:2] == [11.5, 22.5]
    assert pads["GND"][0][:2] == [13.0, 20.0]
    assert pads["GND"][1][:2] == [14.0, 20.0]
    assert all(p[:2] != [11.5, 22.5] for p in pads["GND"])


def test_routing_feedback_exclusion_zones_uses_generic_drc_hotspots() -> None:
    drc = {
        "violations": [
            {
                "type": "shorting_items",
                "items": [
                    {"description": "Track [VCC] on In1.Cu", "pos": {"x": 10.0, "y": 10.0}},
                    {"description": "Via [GND]", "pos": {"x": 11.0, "y": 10.5}},
                ],
            },
            {
                "type": "silk_overlap",
                "items": [
                    {"description": "Graphic item", "pos": {"x": 50.0, "y": 50.0}},
                ],
            },
        ],
        "unconnected_items": [
            {
                "items": [
                    {"description": "Track [VCC] on F.Cu", "pos": {"x": 20.0, "y": 20.0}},
                    {"description": "Pad A1 [VCC] of U1", "pos": {"x": 21.0, "y": 20.5}},
                ],
            },
            {
                "items": [
                    {"description": "Track [SIG] on F.Cu", "pos": {"x": 70.0, "y": 70.0}},
                    {"description": "Pad 1 [SIG] of J1", "pos": {"x": 71.0, "y": 70.5}},
                ],
            },
        ],
    }

    zones = routing_feedback_exclusion_zones(
        drc,
        plane_nets={"VCC"},
        board_w=100.0,
        board_h=80.0,
        max_zones=3,
        grid_mm=3.0,
        radius_mm=1.0,
    )
    centers = [(x + w / 2.0, y + h / 2.0) for x, y, w, h in zones]

    assert len(zones) <= 3
    assert any(abs(cx - 10.5) < 2.0 and abs(cy - 10.25) < 2.0 for cx, cy in centers)
    assert any(abs(cx - 20.5) < 2.0 and abs(cy - 20.25) < 2.0 for cx, cy in centers)
    assert all(not (abs(cx - 50.0) < 2.0 and abs(cy - 50.0) < 2.0) for cx, cy in centers)


def test_drc_failed_net_weights_use_clearance_crossing_and_unconnected_items() -> None:
    drc = {
        "violations": [
            {
                "type": "clearance",
                "items": [
                    {"description": "Blind via [GND] on F.Cu - In2.Cu"},
                    {"description": "Track [/hdmi/AVDD12_FILT] on In1.Cu"},
                ],
            },
            {
                "type": "tracks_crossing",
                "items": [
                    {"description": "Track [SIG_A] on F.Cu"},
                    {"description": "Track [SIG_B] on B.Cu"},
                ],
            },
            {
                "type": "silk_overlap",
                "items": [{"description": "Reference field of R1"}],
            },
        ],
        "unconnected_items": [
            {
                "items": [
                    {"description": "Pad 1 [LOCAL_CTRL] of U1"},
                    {"description": "Track [LOCAL_CTRL] on F.Cu"},
                ],
            }
        ],
    }

    weights = drc_failed_net_weights(
        drc,
        ignored_nets={"GND", "+3V3"},
        include_geometry=True,
        include_unconnected=True,
    )

    assert weights["/hdmi/AVDD12_FILT"] == 4.0
    assert weights["SIG_A"] == 4.5
    assert weights["SIG_B"] == 4.5
    assert weights["LOCAL_CTRL"] == 3.5
    assert "GND" not in weights


def test_drc_failed_net_weights_defaults_to_short_feedback_only() -> None:
    drc = {
        "violations": [
            {
                "type": "shorting_items",
                "items": [{"description": "Track [SIG_SHORT] on F.Cu"}],
            },
            {
                "type": "clearance",
                "items": [{"description": "Track [SIG_CLEARANCE] on F.Cu"}],
            },
        ],
        "unconnected_items": [
            {
                "items": [{"description": "Pad 1 [SIG_OPEN] of U1"}],
            }
        ],
    }

    weights = drc_failed_net_weights(drc, ignored_nets=set())

    assert weights == {"SIG_SHORT": 5.0}


def test_drc_failed_net_weights_ignore_synthetic_and_supply_nets() -> None:
    drc = {
        "violations": [
            {
                "type": "shorting_items",
                "items": [
                    {"description": "Track [+3V3] on F.Cu"},
                    {"description": "Track [+5V] on F.Cu"},
                    {"description": "Track [unconnected-(U1-Pad1)] on F.Cu"},
                    {"description": "Track [Net-(U2-Pad3)] on F.Cu"},
                    {"description": "Track [SIG] on F.Cu"},
                ],
            }
        ],
    }

    weights = drc_failed_net_weights(drc, ignored_nets={"+3V3", "+5V"})

    assert weights == {"SIG": 5.0}
