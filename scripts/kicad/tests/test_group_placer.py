# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest"]
# ///
"""Tests for group placer and near-constraint solver — declarative PCB pipeline, Task 5."""

import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import pytest
from placer.zones import PlacementZone
from placer.groups import place_group
from placer.near import place_near


class TestVerticalGroup:
    def test_vertical_group_fits(self):
        zone = PlacementZone("test", 10, 10, 25, 60)
        fp_sizes = {"U1": (9, 7), "C1": (2, 1), "C2": (2, 1)}
        positions = place_group(["U1", "C1", "C2"], zone, fp_sizes, "vertical", 4)
        for ref, (x, y) in positions.items():
            assert zone.x1 <= x <= zone.x2
            assert zone.y1 <= y <= zone.y2

    def test_vertical_order_top_to_bottom(self):
        zone = PlacementZone("test", 0, 0, 20, 80)
        fp_sizes = {"A": (4, 4), "B": (4, 4), "C": (4, 4)}
        positions = place_group(["A", "B", "C"], zone, fp_sizes, "vertical", 2)
        assert positions["A"][1] < positions["B"][1] < positions["C"][1]

    def test_vertical_x_is_zone_center(self):
        zone = PlacementZone("test", 10, 10, 30, 80)
        fp_sizes = {"R1": (2, 2)}
        positions = place_group(["R1"], zone, fp_sizes, "vertical", 0)
        assert abs(positions["R1"][0] - zone.center_x) < 1e-6

    def test_single_component_centered(self):
        zone = PlacementZone("test", 0, 0, 20, 20)
        fp_sizes = {"U1": (4, 4)}
        positions = place_group(["U1"], zone, fp_sizes, "vertical", 0)
        assert abs(positions["U1"][0] - 10.0) < 1e-6
        assert abs(positions["U1"][1] - 10.0) < 1e-6


class TestHorizontalGroup:
    def test_horizontal_group(self):
        zone = PlacementZone("test", 10, 10, 60, 25)
        fp_sizes = {"R1": (2, 1), "R2": (2, 1), "R3": (2, 1)}
        positions = place_group(["R1", "R2", "R3"], zone, fp_sizes, "horizontal", 3)
        # Components should be left to right
        assert positions["R1"][0] < positions["R2"][0] < positions["R3"][0]

    def test_horizontal_y_is_zone_center(self):
        zone = PlacementZone("test", 0, 10, 60, 30)
        fp_sizes = {"C1": (2, 2)}
        positions = place_group(["C1"], zone, fp_sizes, "horizontal", 0)
        assert abs(positions["C1"][1] - zone.center_y) < 1e-6

    def test_horizontal_fits_in_zone(self):
        zone = PlacementZone("test", 10, 10, 60, 25)
        fp_sizes = {"R1": (2, 1), "R2": (2, 1), "R3": (2, 1)}
        positions = place_group(["R1", "R2", "R3"], zone, fp_sizes, "horizontal", 3)
        for ref, (x, y) in positions.items():
            assert zone.x1 <= x <= zone.x2
            assert zone.y1 <= y <= zone.y2


class TestGroupTooLarge:
    def test_group_too_large_raises(self):
        zone = PlacementZone("tiny", 0, 0, 5, 5)
        fp_sizes = {"U1": (9, 7)}
        with pytest.raises(ValueError, match="fit"):
            place_group(["U1"], zone, fp_sizes)

    def test_horizontal_too_wide_raises(self):
        zone = PlacementZone("tiny", 0, 0, 5, 5)
        fp_sizes = {"R1": (2, 1), "R2": (2, 1), "R3": (2, 1)}
        with pytest.raises(ValueError, match="fit"):
            place_group(["R1", "R2", "R3"], zone, fp_sizes, "horizontal", 3)


class TestNearPlacer:
    def test_near_finds_position(self):
        pos = place_near((50, 35), (2, 1), 3.0, [])
        assert pos is not None
        assert abs(pos[0] - 50) <= 3.5
        assert abs(pos[1] - 35) <= 3.5

    def test_near_target_exact_when_free(self):
        """With no occupied zones, returns position at or very near target."""
        pos = place_near((20, 20), (2, 2), 5.0, [])
        assert pos is not None
        dist = ((pos[0] - 20) ** 2 + (pos[1] - 20) ** 2) ** 0.5
        assert dist <= 5.0

    def test_near_avoids_occupied(self):
        occupied = [(49, 34, 4, 4)]  # block right next to target
        pos = place_near((50, 35), (2, 1), 5.0, occupied)
        # Should find a position that doesn't overlap
        assert pos is not None
        px, py, pw, ph = pos[0] - 1, pos[1] - 0.5, 2, 1
        ox, oy, ow, oh = occupied[0]
        # No overlap: one axis must be fully separated
        assert px + pw <= ox or px >= ox + ow or py + ph <= oy or py >= oy + oh

    def test_near_returns_none_when_impossible(self):
        """Completely surrounded by occupied space with tight max_distance."""
        # Fill a dense ring so no position within 1mm is free
        occupied = []
        for dx in range(-3, 4):
            for dy in range(-3, 4):
                occupied.append((50 + dx - 5, 50 + dy - 5, 10, 10))
        pos = place_near((50, 50), (2, 2), 0.5, occupied)
        assert pos is None

    def test_near_multiple_occupied(self):
        """Finds a free spot among multiple occupied rectangles."""
        occupied = [
            (48, 34, 4, 2),
            (52, 34, 4, 2),
            (48, 36, 4, 2),
        ]
        pos = place_near((50, 35), (1, 1), 6.0, occupied)
        assert pos is not None
        # Verify no overlap with any occupied rect
        pw, ph = 1, 1
        px, py = pos[0] - pw / 2, pos[1] - ph / 2
        for ox, oy, ow, oh in occupied:
            overlap = not (px + pw <= ox or px >= ox + ow or py + ph <= oy or py >= oy + oh)
            assert not overlap, f"Position {pos} overlaps occupied rect ({ox},{oy},{ow},{oh})"
