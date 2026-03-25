# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest"]
# ///
"""Tests for geometry-aware edge connector placement."""

import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from placer.edge import EdgePosition, FootprintInfo, compute_edge_position


class TestTopEdge:
    def test_top_edge_pcb_marker(self):
        """PCB Edge marker at y=3.5 from center → center placed at y=3.5"""
        fp = FootprintInfo(
            pad_min_y=-3.5, pad_max_y=5.0,
            bbox_min_y=-5.0, bbox_max_y=8.0,
            pcb_edge_y=3.5,
        )
        pos = compute_edge_position("top", "pcb_edge_marker", fp, 100, 80)
        assert abs(pos.y - 3.5) < 0.1
        assert pos.rotation == 180

    def test_top_edge_flush(self):
        """Flush = entire bbox inside board (bbox top at y>=0)"""
        fp = FootprintInfo(
            pad_min_y=-2.0, pad_max_y=15.0,
            bbox_min_y=-5.0, bbox_max_y=17.0,
        )
        pos = compute_edge_position("top", "flush", fp, 100, 80)
        assert pos.y + fp.bbox_min_y >= -0.1  # bbox top inside board
        assert pos.rotation == 180

    def test_pads_always_inside(self):
        """Inset: pads must be at least 0.3mm inside board edge"""
        fp = FootprintInfo(
            pad_min_y=-2.0, pad_max_y=5.0,
            bbox_min_y=-8.0, bbox_max_y=10.0,
        )
        pos = compute_edge_position("top", "inset", fp, 100, 80)
        assert pos.y + fp.pad_min_y >= 0.2
        assert pos.rotation == 180

    def test_top_edge_inset_default(self):
        """Default inset positions pads 0.3mm inside the top edge"""
        fp = FootprintInfo(
            pad_min_y=-1.0, pad_max_y=3.0,
            bbox_min_y=-2.0, bbox_max_y=5.0,
        )
        pos = compute_edge_position("top", "inset", fp, 100, 80)
        # y - 1.0 should be ~0.3
        assert abs((pos.y + fp.pad_min_y) - 0.3) < 0.01
        assert pos.rotation == 180

    def test_top_edge_safety_clamp(self):
        """Safety check: y adjusted upward if pads would fall outside board"""
        # Craft an fp where naive flush would put pads outside
        fp = FootprintInfo(
            pad_min_y=-10.0, pad_max_y=2.0,
            bbox_min_y=-0.5, bbox_max_y=4.0,
        )
        pos = compute_edge_position("top", "flush", fp, 100, 80)
        # Safety check must ensure pad_min inside board (use 1e-9 epsilon for float precision)
        assert pos.y + fp.pad_min_y >= 0.2 - 1e-9

    def test_top_edge_x_centered(self):
        """Top edge connector X should be centered on board"""
        fp = FootprintInfo(pad_min_y=-1.0, pad_max_y=3.0, bbox_min_y=-2.0, bbox_max_y=5.0)
        pos = compute_edge_position("top", "inset", fp, 100, 80)
        assert abs(pos.x - 50.0) < 0.01


class TestBottomEdge:
    def test_bottom_edge(self):
        """Bottom edge: pads inside board, rotation=0"""
        fp = FootprintInfo(
            pad_min_y=-2.0, pad_max_y=5.0,
            bbox_min_y=-3.0, bbox_max_y=8.0,
        )
        pos = compute_edge_position("bottom", "inset", fp, 100, 80)
        assert pos.y + fp.pad_max_y <= 79.8
        assert pos.rotation == 0

    def test_bottom_edge_flush(self):
        """Bottom flush: bbox bottom inside board"""
        fp = FootprintInfo(
            pad_min_y=-2.0, pad_max_y=5.0,
            bbox_min_y=-3.0, bbox_max_y=8.0,
        )
        pos = compute_edge_position("bottom", "flush", fp, 100, 80)
        assert pos.y + fp.bbox_max_y <= 80.1

    def test_bottom_edge_pcb_marker(self):
        """Bottom PCB marker: edge marker lands at board_height"""
        fp = FootprintInfo(
            pad_min_y=-2.0, pad_max_y=5.0,
            bbox_min_y=-3.0, bbox_max_y=8.0,
            pcb_edge_y=3.5,
        )
        pos = compute_edge_position("bottom", "pcb_edge_marker", fp, 100, 80)
        assert abs(pos.y - (80 - 3.5)) < 0.1
        assert pos.rotation == 0

    def test_bottom_edge_x_centered(self):
        """Bottom edge connector X should be centered on board"""
        fp = FootprintInfo(pad_min_y=-1.0, pad_max_y=3.0, bbox_min_y=-2.0, bbox_max_y=5.0)
        pos = compute_edge_position("bottom", "inset", fp, 100, 80)
        assert abs(pos.x - 50.0) < 0.01


class TestLeftEdge:
    def test_left_edge_rotation(self):
        """Left edge connector rotates 90 degrees"""
        fp = FootprintInfo(pad_min_y=-1.0, pad_max_y=3.0, bbox_min_y=-2.0, bbox_max_y=5.0)
        pos = compute_edge_position("left", "inset", fp, 100, 80)
        assert pos.rotation == 90

    def test_left_edge_x_inside_board(self):
        """Left edge: connector pads inside left board edge"""
        fp = FootprintInfo(pad_min_y=-1.0, pad_max_y=3.0, bbox_min_y=-2.0, bbox_max_y=5.0)
        pos = compute_edge_position("left", "inset", fp, 100, 80)
        # On left edge with rotation=90, pad_min_y maps to X axis
        assert pos.x + fp.pad_min_y >= 0.2

    def test_left_edge_y_centered(self):
        """Left edge connector Y should be centered on board"""
        fp = FootprintInfo(pad_min_y=-1.0, pad_max_y=3.0, bbox_min_y=-2.0, bbox_max_y=5.0)
        pos = compute_edge_position("left", "inset", fp, 100, 80)
        assert abs(pos.y - 40.0) < 0.01


class TestRightEdge:
    def test_right_edge_rotation(self):
        """Right edge connector rotates 270 degrees"""
        fp = FootprintInfo(pad_min_y=-1.0, pad_max_y=3.0, bbox_min_y=-2.0, bbox_max_y=5.0)
        pos = compute_edge_position("right", "inset", fp, 100, 80)
        assert pos.rotation == 270

    def test_right_edge_x_inside_board(self):
        """Right edge: connector pads inside right board edge"""
        fp = FootprintInfo(pad_min_y=-1.0, pad_max_y=3.0, bbox_min_y=-2.0, bbox_max_y=5.0)
        pos = compute_edge_position("right", "inset", fp, 100, 80)
        # pad_max_y maps to X axis on right side
        assert pos.x + fp.pad_max_y <= 99.8

    def test_right_edge_y_centered(self):
        """Right edge connector Y should be centered on board"""
        fp = FootprintInfo(pad_min_y=-1.0, pad_max_y=3.0, bbox_min_y=-2.0, bbox_max_y=5.0)
        pos = compute_edge_position("right", "inset", fp, 100, 80)
        assert abs(pos.y - 40.0) < 0.01
