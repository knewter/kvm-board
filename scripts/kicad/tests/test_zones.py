# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest"]
# ///
"""Tests for zone computation — declarative PCB pipeline, Task 3."""

import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import pytest
from board_config import BoardConfig
from constraints import Constraints
from placer.zones import PlacementZone, compute_zones


# ---------------------------------------------------------------------------
# Fixtures
# ---------------------------------------------------------------------------

def _two_module_constraints() -> Constraints:
    """ESP32 on left edge, DuoS on right edge."""
    return (
        Constraints()
        .module("ESP32", headers=["J10", "J11"], spacing=25.0, edge="left")
        .module("DuoS", headers=["J20", "J21"], spacing=30.0, edge="right")
    )


def _fp_data() -> dict:
    """Footprint dimensions: each header is 2mm wide, 20mm tall."""
    return {
        "J10": {"width": 2.0, "height": 20.0},
        "J11": {"width": 2.0, "height": 20.0},
        "J20": {"width": 2.0, "height": 20.0},
        "J21": {"width": 2.0, "height": 20.0},
    }


# ---------------------------------------------------------------------------
# PlacementZone dataclass
# ---------------------------------------------------------------------------

class TestPlacementZoneProperties:
    def test_width(self):
        z = PlacementZone(name="test", x1=10.0, y1=5.0, x2=40.0, y2=25.0)
        assert z.width == pytest.approx(30.0)

    def test_height(self):
        z = PlacementZone(name="test", x1=10.0, y1=5.0, x2=40.0, y2=25.0)
        assert z.height == pytest.approx(20.0)

    def test_center_x(self):
        z = PlacementZone(name="test", x1=10.0, y1=5.0, x2=40.0, y2=25.0)
        assert z.center_x == pytest.approx(25.0)

    def test_center_y(self):
        z = PlacementZone(name="test", x1=10.0, y1=5.0, x2=40.0, y2=25.0)
        assert z.center_y == pytest.approx(15.0)

    def test_name_stored(self):
        z = PlacementZone(name="my_zone", x1=0.0, y1=0.0, x2=10.0, y2=10.0)
        assert z.name == "my_zone"

    def test_zero_width_zone(self):
        z = PlacementZone(name="z", x1=5.0, y1=0.0, x2=5.0, y2=10.0)
        assert z.width == pytest.approx(0.0)

    def test_center_x_symmetric(self):
        z = PlacementZone(name="z", x1=0.0, y1=0.0, x2=100.0, y2=80.0)
        assert z.center_x == pytest.approx(50.0)

    def test_center_y_symmetric(self):
        z = PlacementZone(name="z", x1=0.0, y1=0.0, x2=100.0, y2=80.0)
        assert z.center_y == pytest.approx(40.0)


# ---------------------------------------------------------------------------
# compute_zones — return type and required keys
# ---------------------------------------------------------------------------

class TestComputeZonesReturnType:
    def test_returns_dict(self):
        cfg = BoardConfig()
        c = _two_module_constraints()
        result = compute_zones(cfg, c, _fp_data())
        assert isinstance(result, dict)

    def test_values_are_placement_zones(self):
        cfg = BoardConfig()
        c = _two_module_constraints()
        result = compute_zones(cfg, c, _fp_data())
        for v in result.values():
            assert isinstance(v, PlacementZone)

    def test_zone_name_matches_key(self):
        cfg = BoardConfig()
        c = _two_module_constraints()
        result = compute_zones(cfg, c, _fp_data())
        for k, v in result.items():
            assert v.name == k


# ---------------------------------------------------------------------------
# Named zones exist
# ---------------------------------------------------------------------------

class TestRequiredZonesExist:
    def _zones(self):
        return compute_zones(BoardConfig(), _two_module_constraints(), _fp_data())

    def test_under_module_esp32_exists(self):
        assert "under_module:ESP32" in self._zones()

    def test_under_module_duos_exists(self):
        assert "under_module:DuoS" in self._zones()

    def test_center_exists(self):
        assert "center" in self._zones()

    def test_top_strip_exists(self):
        assert "top_strip" in self._zones()

    def test_bottom_right_clear_exists(self):
        assert "bottom_right_clear" in self._zones()


# ---------------------------------------------------------------------------
# under_module:ESP32 geometry (left edge, spacing=25mm, header_width=2mm)
# ---------------------------------------------------------------------------
#
# Left module layout:
#   outer header centre: x = header_width/2 = 1.0
#   inner header centre: x = outer_x + spacing = 1.0 + 25.0 = 26.0
#   under_module x1 = outer_x + header_width/2 + 1mm margin = 1.0 + 1.0 + 1.0 = 3.0
#   under_module x2 = inner_x - header_width/2 - 1mm margin = 26.0 - 1.0 - 1.0 = 24.0
#   under_module y1 = 0, y2 = board_height (full height, constrained by header height later)
#
class TestUnderModuleESP32:
    def _zone(self) -> PlacementZone:
        return compute_zones(BoardConfig(), _two_module_constraints(), _fp_data())["under_module:ESP32"]

    def test_x1_excludes_outer_header_plus_margin(self):
        # outer header centre=1, half-width=1, +1mm margin → x1=3
        z = self._zone()
        assert z.x1 == pytest.approx(3.0)

    def test_x2_excludes_inner_header_plus_margin(self):
        # inner header centre=26, half-width=1, -1mm margin → x2=24
        z = self._zone()
        assert z.x2 == pytest.approx(24.0)

    def test_x1_less_than_x2(self):
        z = self._zone()
        assert z.x1 < z.x2

    def test_width_positive(self):
        z = self._zone()
        assert z.width > 0

    def test_y_spans_board(self):
        cfg = BoardConfig()
        z = compute_zones(cfg, _two_module_constraints(), _fp_data())["under_module:ESP32"]
        assert z.y1 == pytest.approx(0.0)
        assert z.y2 == pytest.approx(cfg.height)


# ---------------------------------------------------------------------------
# under_module:DuoS geometry (right edge, spacing=30mm, board_width=100mm)
# ---------------------------------------------------------------------------
#
# Right module layout:
#   outer header centre: x = board_width - header_width/2 = 100 - 1 = 99.0
#   inner header centre: x = outer_x - spacing = 99.0 - 30.0 = 69.0
#   under_module x1 = inner_x + header_width/2 + 1mm margin = 69.0 + 1.0 + 1.0 = 71.0
#   under_module x2 = outer_x - header_width/2 - 1mm margin = 99.0 - 1.0 - 1.0 = 97.0
#
class TestUnderModuleDuoS:
    def _zone(self) -> PlacementZone:
        return compute_zones(BoardConfig(), _two_module_constraints(), _fp_data())["under_module:DuoS"]

    def test_x1_is_inside_inner_header(self):
        z = self._zone()
        assert z.x1 == pytest.approx(71.0)

    def test_x2_is_inside_outer_header(self):
        z = self._zone()
        assert z.x2 == pytest.approx(97.0)

    def test_x1_less_than_x2(self):
        z = self._zone()
        assert z.x1 < z.x2

    def test_y_spans_board(self):
        cfg = BoardConfig()
        z = compute_zones(cfg, _two_module_constraints(), _fp_data())["under_module:DuoS"]
        assert z.y1 == pytest.approx(0.0)
        assert z.y2 == pytest.approx(cfg.height)


# ---------------------------------------------------------------------------
# center zone — corridor between innermost headers
# ---------------------------------------------------------------------------
#
# ESP32 inner header centre: x=26, right edge: 26 + 1 = 27
# DuoS  inner header centre: x=69, left  edge: 69 - 1 = 68
# center x1 = 27 + 1mm margin = 28
# center x2 = 68 - 1mm margin = 67
#
class TestCenterZone:
    def _zone(self) -> PlacementZone:
        return compute_zones(BoardConfig(), _two_module_constraints(), _fp_data())["center"]

    def test_x1_is_past_esp32_inner_header(self):
        # ESP32 inner_x=26, half=1, margin=1 → 28
        z = self._zone()
        assert z.x1 == pytest.approx(28.0)

    def test_x2_is_before_duos_inner_header(self):
        # DuoS inner_x=69, half=1, margin=1 → 67
        z = self._zone()
        assert z.x2 == pytest.approx(67.0)

    def test_center_zone_has_positive_width(self):
        z = self._zone()
        assert z.width > 0

    def test_y_spans_board(self):
        cfg = BoardConfig()
        z = compute_zones(cfg, _two_module_constraints(), _fp_data())["center"]
        assert z.y1 == pytest.approx(0.0)
        assert z.y2 == pytest.approx(cfg.height)


# ---------------------------------------------------------------------------
# top_strip zone
# ---------------------------------------------------------------------------

class TestTopStrip:
    def _zone(self) -> PlacementZone:
        return compute_zones(BoardConfig(), _two_module_constraints(), _fp_data())["top_strip"]

    def test_y1_is_zero(self):
        assert self._zone().y1 == pytest.approx(0.0)

    def test_y2_is_20mm(self):
        assert self._zone().y2 == pytest.approx(20.0)

    def test_x1_is_zero(self):
        assert self._zone().x1 == pytest.approx(0.0)

    def test_x2_is_board_width(self):
        cfg = BoardConfig()
        z = compute_zones(cfg, _two_module_constraints(), _fp_data())["top_strip"]
        assert z.x2 == pytest.approx(cfg.width)

    def test_height_is_20mm(self):
        assert self._zone().height == pytest.approx(20.0)


# ---------------------------------------------------------------------------
# bottom_right_clear zone
# ---------------------------------------------------------------------------
#
# "bottom-right area below right-side modules"
# Right-side modules: DuoS — outer header x=99, inner x=69
# The clear zone is to the RIGHT of the board center (x from inner_x of rightmost module)
# and BELOW the module headers (y from board_height - some height based on module)
# We define: x1 = DuoS inner_x + header_width/2 + margin = 71, x2 = board_width = 100
#             y1 = board_height - 30mm, y2 = board_height
# (30mm is a reasonable cartouche height)
#
class TestBottomRightClear:
    def _zones(self):
        return compute_zones(BoardConfig(), _two_module_constraints(), _fp_data())

    def test_exists(self):
        assert "bottom_right_clear" in self._zones()

    def test_x2_is_board_width(self):
        cfg = BoardConfig()
        z = compute_zones(cfg, _two_module_constraints(), _fp_data())["bottom_right_clear"]
        assert z.x2 == pytest.approx(cfg.width)

    def test_y2_is_board_height(self):
        cfg = BoardConfig()
        z = compute_zones(cfg, _two_module_constraints(), _fp_data())["bottom_right_clear"]
        assert z.y2 == pytest.approx(cfg.height)

    def test_x1_is_right_of_center(self):
        cfg = BoardConfig()
        z = compute_zones(cfg, _two_module_constraints(), _fp_data())["bottom_right_clear"]
        assert z.x1 > cfg.width / 2

    def test_positive_area(self):
        z = self._zones()["bottom_right_clear"]
        assert z.width > 0
        assert z.height > 0


# ---------------------------------------------------------------------------
# Board width sensitivity — changing board width changes zone widths
# ---------------------------------------------------------------------------

class TestBoardWidthSensitivity:
    def test_wider_board_widens_center_zone(self):
        cfg_narrow = BoardConfig(width=100.0)
        cfg_wide   = BoardConfig(width=150.0)
        c = _two_module_constraints()
        fp = _fp_data()

        center_narrow = compute_zones(cfg_narrow, c, fp)["center"].width
        center_wide   = compute_zones(cfg_wide,   c, fp)["center"].width

        assert center_wide > center_narrow

    def test_wider_board_widens_top_strip(self):
        cfg_narrow = BoardConfig(width=100.0)
        cfg_wide   = BoardConfig(width=150.0)
        c = _two_module_constraints()
        fp = _fp_data()

        strip_narrow = compute_zones(cfg_narrow, c, fp)["top_strip"].width
        strip_wide   = compute_zones(cfg_wide,   c, fp)["top_strip"].width

        assert strip_wide > strip_narrow

    def test_wider_board_shifts_duos_zone_right(self):
        cfg_narrow = BoardConfig(width=100.0)
        cfg_wide   = BoardConfig(width=150.0)
        c = _two_module_constraints()
        fp = _fp_data()

        x2_narrow = compute_zones(cfg_narrow, c, fp)["under_module:DuoS"].x2
        x2_wide   = compute_zones(cfg_wide,   c, fp)["under_module:DuoS"].x2

        assert x2_wide > x2_narrow

    def test_esp32_zone_unchanged_by_board_width(self):
        """ESP32 is on the left edge — its zone position is independent of board width."""
        cfg_narrow = BoardConfig(width=100.0)
        cfg_wide   = BoardConfig(width=150.0)
        c = _two_module_constraints()
        fp = _fp_data()

        z_narrow = compute_zones(cfg_narrow, c, fp)["under_module:ESP32"]
        z_wide   = compute_zones(cfg_wide,   c, fp)["under_module:ESP32"]

        assert z_narrow.x1 == pytest.approx(z_wide.x1)
        assert z_narrow.x2 == pytest.approx(z_wide.x2)


# ---------------------------------------------------------------------------
# Single-module edge cases
# ---------------------------------------------------------------------------

class TestSingleModule:
    def test_single_left_module_produces_under_module_zone(self):
        c = Constraints().module("ESP32", headers=["J10", "J11"], spacing=25.0, edge="left")
        fp = {"J10": {"width": 2.0, "height": 20.0}, "J11": {"width": 2.0, "height": 20.0}}
        zones = compute_zones(BoardConfig(), c, fp)
        assert "under_module:ESP32" in zones

    def test_single_left_module_no_duos_zone(self):
        c = Constraints().module("ESP32", headers=["J10", "J11"], spacing=25.0, edge="left")
        fp = {"J10": {"width": 2.0, "height": 20.0}, "J11": {"width": 2.0, "height": 20.0}}
        zones = compute_zones(BoardConfig(), c, fp)
        assert "under_module:DuoS" not in zones

    def test_no_modules_still_returns_fixed_zones(self):
        c = Constraints()
        zones = compute_zones(BoardConfig(), c, {})
        assert "top_strip" in zones
        assert "center" in zones
