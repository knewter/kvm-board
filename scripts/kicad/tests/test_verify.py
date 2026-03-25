# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest"]
# ///
"""Tests for placement verification — pad bounds and courtyard overlap checks."""

import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from placer.verify import check_pads_in_board, check_overlaps, verify_placement


# ---------------------------------------------------------------------------
# check_pads_in_board
# ---------------------------------------------------------------------------

def test_pad_outside_left():
    pads = [{"ref": "J6", "x": -1.0, "y": 5.0}]
    violations = check_pads_in_board(pads, {"width": 100, "height": 80})
    assert len(violations) == 1
    assert "J6" in violations[0]
    assert "left" in violations[0].lower()


def test_all_pads_inside():
    pads = [{"ref": "C1", "x": 10, "y": 20}, {"ref": "C2", "x": 50, "y": 40}]
    assert check_pads_in_board(pads, {"width": 100, "height": 80}) == []


def test_pad_outside_bottom():
    pads = [{"ref": "J10", "x": 50, "y": 81}]
    violations = check_pads_in_board(pads, {"width": 100, "height": 80})
    assert len(violations) == 1
    assert "bottom" in violations[0].lower()


def test_pad_outside_right():
    pads = [{"ref": "R1", "x": 101.5, "y": 40}]
    violations = check_pads_in_board(pads, {"width": 100, "height": 80})
    assert len(violations) == 1
    assert "R1" in violations[0]
    assert "right" in violations[0].lower()


def test_pad_outside_top():
    pads = [{"ref": "C3", "x": 50, "y": -2.0}]
    violations = check_pads_in_board(pads, {"width": 100, "height": 80})
    assert len(violations) == 1
    assert "C3" in violations[0]
    assert "top" in violations[0].lower()


def test_multiple_pads_multiple_violations():
    pads = [
        {"ref": "J6", "x": -1.0, "y": 5.0},
        {"ref": "J10", "x": 50, "y": 81},
        {"ref": "C1", "x": 10, "y": 20},
    ]
    violations = check_pads_in_board(pads, {"width": 100, "height": 80})
    assert len(violations) == 2


def test_pad_on_edge_is_valid():
    pads = [
        {"ref": "J1", "x": 0, "y": 0},
        {"ref": "J2", "x": 100, "y": 80},
    ]
    assert check_pads_in_board(pads, {"width": 100, "height": 80}) == []


# ---------------------------------------------------------------------------
# check_overlaps
# ---------------------------------------------------------------------------

def test_overlap_detected():
    placed = [
        {"ref": "U1", "x": 10, "y": 10, "w": 9, "h": 7},
        {"ref": "C1", "x": 12, "y": 12, "w": 2, "h": 1},
    ]
    overlaps = check_overlaps(placed)
    assert len(overlaps) >= 1
    assert "U1" in overlaps[0] and "C1" in overlaps[0]


def test_no_overlap():
    placed = [
        {"ref": "U1", "x": 10, "y": 10, "w": 9, "h": 7},
        {"ref": "C1", "x": 30, "y": 30, "w": 2, "h": 1},
    ]
    assert check_overlaps(placed) == []


def test_overlap_touching_edge_is_not_overlap():
    # Components touching exactly at edges don't overlap
    placed = [
        {"ref": "U1", "x": 10, "y": 10, "w": 10, "h": 6},  # right edge at x=15
        {"ref": "C1", "x": 20, "y": 10, "w": 10, "h": 6},  # left edge at x=15
    ]
    assert check_overlaps(placed) == []


def test_overlap_reports_dimensions():
    placed = [
        {"ref": "U1", "x": 10, "y": 10, "w": 10, "h": 8},
        {"ref": "U2", "x": 12, "y": 11, "w": 4, "h": 4},
    ]
    overlaps = check_overlaps(placed)
    assert len(overlaps) == 1
    assert "U1" in overlaps[0]
    assert "U2" in overlaps[0]
    assert "mm" in overlaps[0]


def test_no_overlap_single_component():
    placed = [{"ref": "U1", "x": 10, "y": 10, "w": 9, "h": 7}]
    assert check_overlaps(placed) == []


def test_no_overlap_empty():
    assert check_overlaps([]) == []


def test_overlap_each_pair_reported_once():
    placed = [
        {"ref": "U1", "x": 10, "y": 10, "w": 20, "h": 20},
        {"ref": "C1", "x": 12, "y": 12, "w": 2, "h": 2},
    ]
    overlaps = check_overlaps(placed)
    # Should be exactly one violation for this pair, not two
    assert len(overlaps) == 1


# ---------------------------------------------------------------------------
# verify_placement
# ---------------------------------------------------------------------------

def test_verify_placement_ok():
    result = verify_placement(
        pads=[{"ref": "C1", "x": 10, "y": 10}],
        placed=[{"ref": "C1", "x": 10, "y": 10, "w": 2, "h": 1}],
        board={"width": 100, "height": 80},
    )
    assert result["ok"] is True


def test_verify_placement_fails():
    result = verify_placement(
        pads=[{"ref": "J6", "x": -1, "y": 5}],
        placed=[],
        board={"width": 100, "height": 80},
    )
    assert result["ok"] is False
    assert len(result["pad_violations"]) > 0


def test_verify_placement_structure():
    result = verify_placement(
        pads=[],
        placed=[],
        board={"width": 100, "height": 80},
    )
    assert "pad_violations" in result
    assert "overlaps" in result
    assert "ok" in result
    assert result["ok"] is True


def test_verify_placement_overlap_makes_not_ok():
    result = verify_placement(
        pads=[],
        placed=[
            {"ref": "U1", "x": 10, "y": 10, "w": 9, "h": 7},
            {"ref": "C1", "x": 12, "y": 12, "w": 2, "h": 1},
        ],
        board={"width": 100, "height": 80},
    )
    assert result["ok"] is False
    assert len(result["overlaps"]) > 0
