# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest"]
# ///
"""Tests for routing_feedback.py — DRC and router output → placement feedback."""

import json
import sys
import os
import tempfile

# Allow importing from parent directory (scripts/kicad)
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from routing_feedback import extract_feedback, save_feedback, load_feedback


# ---------------------------------------------------------------------------
# Helper: minimal board dimensions used across tests
# ---------------------------------------------------------------------------
BOARD_W = 100.0
BOARD_H = 80.0
BIN_SIZE = 5.0


class TestExtractFailedNetsFromRouterJson:
    """Failed single-net entries produce correct weights in feedback."""

    def test_failed_single_nets_appear_with_weight_3(self):
        summaries = [
            {"failed_single": ["CSI_D0P", "DDC_SDA"]}
        ]
        fb = extract_feedback(
            router_summaries=summaries,
            drc_shorts=[],
            previous_net_weights={},
            density_bin_size_mm=BIN_SIZE,
            board_w_mm=BOARD_W,
            board_h_mm=BOARD_H,
        )
        weights = fb["failed_net_weights"]
        assert "CSI_D0P" in weights, "CSI_D0P must appear in failed_net_weights"
        assert "DDC_SDA" in weights, "DDC_SDA must appear in failed_net_weights"
        assert weights["CSI_D0P"] == 3.0, f"Expected 3.0, got {weights['CSI_D0P']}"
        assert weights["DDC_SDA"] == 3.0, f"Expected 3.0, got {weights['DDC_SDA']}"

    def test_empty_summaries_produce_empty_weights(self):
        fb = extract_feedback(
            router_summaries=[],
            drc_shorts=[],
            previous_net_weights={},
            density_bin_size_mm=BIN_SIZE,
            board_w_mm=BOARD_W,
            board_h_mm=BOARD_H,
        )
        assert fb["failed_net_weights"] == {}

    def test_multipoint_failed_nets_also_captured(self):
        summaries = [
            {
                "failed_multipoint": [
                    {
                        "net_name": "GND",
                        "failed_pads": [
                            {"component_ref": "U5", "pad_number": "A2", "x": 112.8, "y": 62.3}
                        ],
                    }
                ]
            }
        ]
        fb = extract_feedback(
            router_summaries=summaries,
            drc_shorts=[],
            previous_net_weights={},
            density_bin_size_mm=BIN_SIZE,
            board_w_mm=BOARD_W,
            board_h_mm=BOARD_H,
        )
        assert "GND" in fb["failed_net_weights"]
        assert fb["failed_net_weights"]["GND"] == 3.0


class TestNetWeightCapping:
    """Net weights are capped at net_weight_cap and never exceed it."""

    def test_weight_capped_at_5(self):
        summaries = [{"failed_single": ["CSI_D0P"]}]
        previous = {"CSI_D0P": 3.0}
        fb = extract_feedback(
            router_summaries=summaries,
            drc_shorts=[],
            previous_net_weights=previous,
            density_bin_size_mm=BIN_SIZE,
            board_w_mm=BOARD_W,
            board_h_mm=BOARD_H,
        )
        # 3.0 * 3.0 = 9.0, but cap is 5.0
        assert fb["failed_net_weights"]["CSI_D0P"] == 5.0, (
            f"Expected 5.0 (capped), got {fb['failed_net_weights']['CSI_D0P']}"
        )

    def test_weight_not_capped_when_below_cap(self):
        summaries = [{"failed_single": ["NET_A"]}]
        previous = {"NET_A": 1.0}
        fb = extract_feedback(
            router_summaries=summaries,
            drc_shorts=[],
            previous_net_weights=previous,
            density_bin_size_mm=BIN_SIZE,
            board_w_mm=BOARD_W,
            board_h_mm=BOARD_H,
            net_weight_cap=10.0,
        )
        assert fb["failed_net_weights"]["NET_A"] == 3.0

    def test_custom_cap_respected(self):
        summaries = [{"failed_single": ["NET_B"]}]
        previous = {"NET_B": 2.0}
        fb = extract_feedback(
            router_summaries=summaries,
            drc_shorts=[],
            previous_net_weights=previous,
            density_bin_size_mm=BIN_SIZE,
            board_w_mm=BOARD_W,
            board_h_mm=BOARD_H,
            net_weight_cap=4.0,
        )
        # 2.0 * 3.0 = 6.0, cap at 4.0
        assert fb["failed_net_weights"]["NET_B"] == 4.0


class TestZoneConflictsFromDrcShorts:
    """DRC short violations produce zone_conflict entries with correct coords."""

    def test_single_short_produces_zone_conflict(self):
        shorts = [
            {
                "description": "Items shorting two nets (nets ETH_TXP and GND)",
                "items": [{"pos": {"x": 150.0, "y": 80.0}}],
            }
        ]
        fb = extract_feedback(
            router_summaries=[],
            drc_shorts=shorts,
            previous_net_weights={},
            density_bin_size_mm=BIN_SIZE,
            board_w_mm=BOARD_W,
            board_h_mm=BOARD_H,
        )
        conflicts = fb["zone_conflicts"]
        assert len(conflicts) == 1, f"Expected 1 conflict, got {len(conflicts)}"
        x, y, radius = conflicts[0]
        assert x == 150.0
        assert y == 80.0
        assert radius >= 3.0, f"Radius should be >= 3.0, got {radius}"

    def test_default_radius_is_4(self):
        shorts = [{"items": [{"pos": {"x": 10.0, "y": 20.0}}]}]
        fb = extract_feedback(
            router_summaries=[],
            drc_shorts=shorts,
            previous_net_weights={},
            density_bin_size_mm=BIN_SIZE,
            board_w_mm=BOARD_W,
            board_h_mm=BOARD_H,
        )
        assert fb["zone_conflicts"][0][2] == 4.0

    def test_custom_radius_applied(self):
        shorts = [{"items": [{"pos": {"x": 10.0, "y": 20.0}}]}]
        fb = extract_feedback(
            router_summaries=[],
            drc_shorts=shorts,
            previous_net_weights={},
            density_bin_size_mm=BIN_SIZE,
            board_w_mm=BOARD_W,
            board_h_mm=BOARD_H,
            zone_conflict_radius_mm=6.5,
        )
        assert fb["zone_conflicts"][0][2] == 6.5

    def test_nearby_duplicates_deduplicated(self):
        """Two positions within 1mm (same rounded integer mm) → single conflict."""
        shorts = [
            {
                "items": [
                    {"pos": {"x": 50.1, "y": 30.2}},
                    {"pos": {"x": 50.4, "y": 30.3}},  # rounds to same (50, 30)
                ]
            }
        ]
        fb = extract_feedback(
            router_summaries=[],
            drc_shorts=shorts,
            previous_net_weights={},
            density_bin_size_mm=BIN_SIZE,
            board_w_mm=BOARD_W,
            board_h_mm=BOARD_H,
        )
        assert len(fb["zone_conflicts"]) == 1

    def test_distant_positions_not_deduplicated(self):
        """Two positions >1mm apart → two distinct conflicts."""
        shorts = [
            {
                "items": [
                    {"pos": {"x": 10.0, "y": 10.0}},
                    {"pos": {"x": 50.0, "y": 50.0}},
                ]
            }
        ]
        fb = extract_feedback(
            router_summaries=[],
            drc_shorts=shorts,
            previous_net_weights={},
            density_bin_size_mm=BIN_SIZE,
            board_w_mm=BOARD_W,
            board_h_mm=BOARD_H,
        )
        assert len(fb["zone_conflicts"]) == 2

    def test_empty_drc_shorts_produces_no_conflicts(self):
        fb = extract_feedback(
            router_summaries=[],
            drc_shorts=[],
            previous_net_weights={},
            density_bin_size_mm=BIN_SIZE,
            board_w_mm=BOARD_W,
            board_h_mm=BOARD_H,
        )
        assert fb["zone_conflicts"] == []


class TestSaveAndLoadFeedback:
    """save_feedback / load_feedback round-trip preserves all data."""

    def _make_feedback(self) -> dict:
        return {
            "failed_net_weights": {"CSI_D0P": 3.0, "GND": 5.0},
            "congestion_bins": [[22, 12, 2.0], [5, 7, 2.0]],
            "zone_conflicts": [[150.0, 80.0, 4.0]],
        }

    def test_round_trip_json(self):
        fb = self._make_feedback()
        with tempfile.NamedTemporaryFile(suffix=".json", delete=False) as tmp:
            path = tmp.name

        try:
            save_feedback(fb, path)
            loaded = load_feedback(path)
        finally:
            os.unlink(path)

        assert loaded["failed_net_weights"] == fb["failed_net_weights"]
        assert loaded["congestion_bins"] == fb["congestion_bins"]
        assert loaded["zone_conflicts"] == fb["zone_conflicts"]

    def test_saved_file_is_valid_json(self):
        fb = self._make_feedback()
        with tempfile.NamedTemporaryFile(suffix=".json", delete=False) as tmp:
            path = tmp.name

        try:
            save_feedback(fb, path)
            with open(path) as fh:
                parsed = json.load(fh)
        finally:
            os.unlink(path)

        assert "failed_net_weights" in parsed
        assert "congestion_bins" in parsed
        assert "zone_conflicts" in parsed

    def test_empty_feedback_round_trip(self):
        fb = {"failed_net_weights": {}, "congestion_bins": [], "zone_conflicts": []}
        with tempfile.NamedTemporaryFile(suffix=".json", delete=False) as tmp:
            path = tmp.name

        try:
            save_feedback(fb, path)
            loaded = load_feedback(path)
        finally:
            os.unlink(path)

        assert loaded == fb
