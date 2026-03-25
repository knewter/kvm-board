# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest"]
# ///
"""Tests for PlacementState — occupied-rectangle bin packing."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import pytest
from constraints import ManufacturingConstraint
from placer.occupied import OccupiedRect, LabelRect, PlacementState, PlacementError, get_component_height


class TestOccupiedRect:
    def test_fields(self):
        r = OccupiedRect(x=10, y=20, w=5, h=3, name="U1")
        assert r.x == 10 and r.y == 20 and r.w == 5 and r.h == 3
        assert r.name == "U1" and r.max_height is None
    def test_max_height(self):
        r = OccupiedRect(x=0, y=0, w=10, h=10, name="body", max_height=3.0)
        assert r.max_height == 3.0


class TestPlacementStatePlace:
    def test_place_adds_rect(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        r = state.place("U1", 10, 10, 5, 3)
        assert isinstance(r, OccupiedRect) and len(state.occupied) == 1
    def test_place_with_max_height(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        r = state.place("body", 10, 10, 20, 50, max_height=3.0)
        assert r.max_height == 3.0


class TestPlacementStateGet:
    def test_get_existing(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        state.place("U1", 10, 10, 5, 3)
        assert state.get("U1") is not None and state.get("U1").name == "U1"
    def test_get_missing(self):
        assert PlacementState(100, 80, ManufacturingConstraint()).get("U99") is None


class TestPlacementStateIsFree:
    def test_empty_board_is_free(self):
        assert PlacementState(100, 80, ManufacturingConstraint()).is_free(10, 10, 5, 5) is True
    def test_overlapping_rect_not_free(self):
        s = PlacementState(100, 80, ManufacturingConstraint())
        s.place("U1", 10, 10, 10, 10)
        assert s.is_free(15, 15, 5, 5) is False
    def test_adjacent_rect_is_free(self):
        s = PlacementState(100, 80, ManufacturingConstraint())
        s.place("U1", 10, 10, 10, 10)
        assert s.is_free(20, 10, 5, 5) is True
    def test_outside_board_not_free(self):
        assert PlacementState(100, 80, ManufacturingConstraint()).is_free(98, 10, 5, 5) is False
    def test_height_clearance_short_component_fits(self):
        s = PlacementState(100, 80, ManufacturingConstraint())
        s.place("body", 10, 10, 20, 20, max_height=3.0)
        assert s.is_free(15, 15, 5, 5, component_height=1.0) is True
    def test_height_clearance_tall_component_blocked(self):
        s = PlacementState(100, 80, ManufacturingConstraint())
        s.place("body", 10, 10, 20, 20, max_height=3.0)
        assert s.is_free(15, 15, 5, 5, component_height=8.0) is False
    def test_solid_block_ignores_component_height(self):
        s = PlacementState(100, 80, ManufacturingConstraint())
        s.place("U1", 10, 10, 10, 10)
        assert s.is_free(12, 12, 3, 3, component_height=0.5) is False


class TestLabelRects:
    def test_place_label(self):
        s = PlacementState(100, 80, ManufacturingConstraint())
        s.place("U1", 10, 10, 5, 3)
        s.place_label("U1", dx=0, dy=-3, w=4, h=1.5)
        assert len(s.label_rects) == 1
        lr = s.label_rects[0]
        assert lr.parent_ref == "U1"
        # Label should be at component center + offset
        # U1 center is (12.5, 11.5), label center at (12.5, 8.5)
        # label top-left: (12.5 - 2, 8.5 - 0.75) = (10.5, 7.75)
        assert abs(lr.x - 10.5) < 0.01
        assert abs(lr.y - 7.75) < 0.01

    def test_is_free_checks_labels(self):
        s = PlacementState(100, 80, ManufacturingConstraint())
        s.place("U1", 10, 10, 5, 3)
        s.place_label("U1", dx=0, dy=-3, w=4, h=1.5)
        # Something overlapping the label should not be free
        assert s.is_free(10, 7, 4, 2) is False

    def test_move_component_moves_label(self):
        s = PlacementState(100, 80, ManufacturingConstraint())
        s.place("U1", 10, 10, 5, 3)
        s.place_label("U1", dx=0, dy=-3, w=4, h=1.5)
        s.move("U1", 20, 10)  # shift right by 10mm
        lr = s.label_rects[0]
        assert abs(lr.x - 20.5) < 0.01  # label moved too

    def test_all_rects_includes_labels(self):
        s = PlacementState(100, 80, ManufacturingConstraint())
        s.place("U1", 10, 10, 5, 3)
        s.place_label("U1", dx=0, dy=-3, w=4, h=1.5)
        all_r = s.all_rects()
        assert len(all_r) == 2  # body + label


class TestGetComponentHeight:
    def test_0402_package(self):
        assert get_component_height("C1", "C_0402_1005Metric") == 0.5
    def test_soic_package(self):
        assert get_component_height("U1", "SOIC-8_3.9x4.9mm") == 2.0
    def test_pin_header(self):
        assert get_component_height("J1", "PinHeader_2x13_P2.54mm") == 10.0
    def test_unknown_defaults_to_5(self):
        assert get_component_height("X1", "SomeWeirdPackage") == 5.0
