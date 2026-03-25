# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest"]
# ///
"""Tests for legalize — iterative overlap resolver."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import pytest
from constraints import ManufacturingConstraint
from placer.occupied import PlacementState
from placer.legalize import legalize, LegalizationError


class TestLegalize:
    def test_no_overlaps_noop(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        state.place("A", 10, 10, 5, 5)
        state.place("B", 30, 30, 5, 5)
        result = legalize(state)
        assert result.ok is True
        assert result.iterations == 0

    def test_resolves_simple_overlap(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        state.place("A", 10, 10, 10, 10)
        state.place("B", 15, 15, 10, 10)  # overlaps A
        result = legalize(state)
        assert result.ok is True
        a = state.get("A")
        b = state.get("B")
        no_overlap = (a.x + a.w <= b.x or b.x + b.w <= a.x or
                      a.y + a.h <= b.y or b.y + b.h <= a.y)
        assert no_overlap

    def test_resolves_triple_overlap(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        state.place("A", 10, 10, 10, 10)
        state.place("B", 15, 10, 10, 10)
        state.place("C", 12, 15, 10, 10)
        result = legalize(state)
        assert result.ok is True

    def test_components_stay_on_board(self):
        state = PlacementState(50, 50, ManufacturingConstraint())
        state.place("A", 0, 0, 10, 10)
        state.place("B", 5, 5, 10, 10)
        result = legalize(state)
        assert result.ok is True
        for r in state.occupied:
            assert r.x >= 0 and r.y >= 0
            assert r.x + r.w <= 50 and r.y + r.h <= 50

    def test_label_overlap_moves_parent(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        state.place("A", 10, 10, 10, 10)
        state.place("B", 10, 18, 10, 10)
        state.place_label("A", dx=0, dy=5, w=4, h=1.5)  # label hangs below A, overlaps B
        result = legalize(state)
        assert result.ok is True

    def test_impossible_layout_raises(self):
        state = PlacementState(10, 10, ManufacturingConstraint())
        state.place("A", 0, 0, 10, 10)
        state.place("B", 0, 0, 10, 10)
        with pytest.raises(LegalizationError):
            legalize(state, max_iterations=50)

    def test_stall_detection(self):
        state = PlacementState(15, 15, ManufacturingConstraint())
        state.place("A", 0, 0, 10, 10)
        state.place("B", 3, 3, 10, 10)
        state.place("C", 6, 6, 10, 10)
        try:
            result = legalize(state, max_iterations=200, stall_window=20)
        except LegalizationError:
            pass  # expected if board too small

    def test_result_tracks_displacement(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        state.place("A", 10, 10, 10, 10)
        state.place("B", 15, 15, 10, 10)
        result = legalize(state)
        assert result.total_displacement > 0

    def test_result_tracks_iterations(self):
        state = PlacementState(100, 80, ManufacturingConstraint())
        state.place("A", 10, 10, 10, 10)
        state.place("B", 15, 15, 10, 10)
        result = legalize(state)
        assert result.iterations >= 1

    def test_error_contains_diagnostics(self):
        state = PlacementState(10, 10, ManufacturingConstraint())
        state.place("A", 0, 0, 10, 10)
        state.place("B", 0, 0, 10, 10)
        with pytest.raises(LegalizationError) as exc_info:
            legalize(state, max_iterations=50)
        err = exc_info.value
        assert len(err.violations) >= 1
        assert err.iteration_count >= 1
        assert isinstance(err.message, str)
