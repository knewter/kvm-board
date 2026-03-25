# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest"]
# ///
"""Tests for the BoardConfig dataclass."""

import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from board_config import BoardConfig


class TestBoardConfigDefaults:
    def test_default_dimensions_positive(self):
        cfg = BoardConfig()
        assert cfg.width > 0 and cfg.height > 0

    def test_default_layers(self):
        cfg = BoardConfig()
        assert cfg.layers == 4

    def test_default_page(self):
        cfg = BoardConfig()
        assert cfg.page == "A4"


class TestBoardConfigOrigin:
    def test_origin_x_centers_board_on_page(self):
        cfg = BoardConfig()
        # Origin should center the board horizontally on the page
        expected = (297.0 - cfg.width) / 2  # A4 width = 297mm
        assert cfg.origin_x == pytest.approx(expected)

    def test_origin_y_centers_board_on_page(self):
        cfg = BoardConfig()
        # Origin centers vertically with 10mm title block offset
        expected = (210.0 - cfg.height) / 2 - 10  # A4 height = 210mm
        assert cfg.origin_y == pytest.approx(expected)

    def test_origin_x_custom_size(self):
        cfg = BoardConfig(width=50.0, page="A4")
        assert cfg.origin_x == pytest.approx((297.0 - 50.0) / 2)

    def test_origin_y_custom_size(self):
        cfg = BoardConfig(height=60.0, page="A4")
        assert cfg.origin_y == pytest.approx((210.0 - 60.0) / 2 - 10)

    def test_origin_x_a3_page(self):
        cfg = BoardConfig(width=100.0, page="A3")
        assert cfg.origin_x == pytest.approx((420.0 - 100.0) / 2)

    def test_origin_y_a3_page(self):
        cfg = BoardConfig(height=80.0, page="A3")
        assert cfg.origin_y == pytest.approx((297.0 - 80.0) / 2 - 10)


class TestBoardConfigStackup:
    def test_stackup_has_four_layers(self):
        cfg = BoardConfig()
        assert len(cfg.stackup) == 4

    def test_stackup_has_f_cu(self):
        cfg = BoardConfig()
        assert "F.Cu" in cfg.stackup

    def test_stackup_has_b_cu(self):
        cfg = BoardConfig()
        assert "B.Cu" in cfg.stackup

    def test_stackup_in1_is_gnd_plane(self):
        cfg = BoardConfig()
        assert cfg.stackup["In1.Cu"]["type"] == "plane"
        assert cfg.stackup["In1.Cu"]["net"] == "GND"

    def test_stackup_in2_is_3v3_plane(self):
        cfg = BoardConfig()
        assert cfg.stackup["In2.Cu"]["type"] == "plane"
        assert cfg.stackup["In2.Cu"]["net"] == "+3V3"

    def test_stackup_f_cu_is_signal(self):
        cfg = BoardConfig()
        assert cfg.stackup["F.Cu"]["type"] == "signal"

    def test_stackup_f_cu_pour_is_gnd(self):
        cfg = BoardConfig()
        assert cfg.stackup["F.Cu"]["pour"] == "GND"

    def test_stackup_b_cu_pour_is_gnd(self):
        cfg = BoardConfig()
        assert cfg.stackup["B.Cu"]["pour"] == "GND"

    def test_stackup_is_independent_per_instance(self):
        """Mutating one instance's stackup must not affect another."""
        cfg1 = BoardConfig()
        cfg2 = BoardConfig()
        cfg1.stackup["F.Cu"]["pour"] = "VCC"
        assert cfg2.stackup["F.Cu"]["pour"] == "GND"


class TestBoardConfigTheme:
    def test_theme_name(self):
        cfg = BoardConfig()
        assert cfg.theme["name"] == "kehVM"

    def test_theme_font(self):
        cfg = BoardConfig()
        assert cfg.theme["font"] == "JetBrains Mono"

    def test_theme_style(self):
        cfg = BoardConfig()
        assert cfg.theme["style"] == "usgc"

    def test_theme_rev(self):
        cfg = BoardConfig()
        assert cfg.theme["rev"] == "0.1"

    def test_theme_url(self):
        cfg = BoardConfig()
        assert cfg.theme["url"] == "KVM.DBA.WTF"

    def test_theme_back_text(self):
        cfg = BoardConfig()
        assert "kehVM" in cfg.theme["back_text"]
        assert "KVM.DBA.WTF" in cfg.theme["back_text"]
        assert "OPEN HARDWARE" in cfg.theme["back_text"]

    def test_theme_is_independent_per_instance(self):
        """Mutating one instance's theme must not affect another."""
        cfg1 = BoardConfig()
        cfg2 = BoardConfig()
        cfg1.theme["name"] = "other"
        assert cfg2.theme["name"] == "kehVM"


import pytest
