"""Tests for the ConvergenceEngine."""

from __future__ import annotations

import sys
import tempfile
from pathlib import Path
from unittest.mock import MagicMock, patch

import pytest

# Ensure scripts/kicad is importable
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from convergence import ConvergenceEngine, ConvergenceResult, RoundResult


# ---------------------------------------------------------------------------
# Unit tests (Task 3)
# ---------------------------------------------------------------------------


class TestCountShorts:
    def test_count_shorts(self):
        engine = ConvergenceEngine(max_rounds=1)
        drc = {
            "violations": [
                {"type": "shorting_items", "description": "short A"},
                {"type": "shorting_items", "description": "short B"},
                {"type": "clearance_violation", "description": "clearance"},
            ]
        }
        assert engine._count_shorts(drc) == 2

    def test_count_shorts_no_shorts(self):
        engine = ConvergenceEngine(max_rounds=1)
        drc = {
            "violations": [
                {"type": "clearance_violation", "description": "clearance"},
            ]
        }
        assert engine._count_shorts(drc) == 0


class TestCountUnconnected:
    def test_count_unconnected(self):
        engine = ConvergenceEngine(max_rounds=1)
        drc = {
            "unconnected_items": [
                {"description": "unconnected A"},
                {"description": "unconnected B"},
                {"description": "unconnected C"},
            ]
        }
        assert engine._count_unconnected(drc) == 3

    def test_count_unconnected_none(self):
        engine = ConvergenceEngine(max_rounds=1)
        drc = {"unconnected_items": []}
        assert engine._count_unconnected(drc) == 0


class TestCountEmptyDRC:
    def test_count_empty_drc(self):
        engine = ConvergenceEngine(max_rounds=1)
        assert engine._count_shorts({}) == 0
        assert engine._count_unconnected({}) == 0


class TestConvergenceResultSummary:
    def test_summary_contains_expected_strings(self):
        rounds = [
            RoundResult(round_num=0, shorts=2, unconnected=10, violations=12,
                        feedback={}, pcb_path="/tmp/test.kicad_pcb"),
            RoundResult(round_num=1, shorts=0, unconnected=5, violations=5,
                        feedback={}, pcb_path="/tmp/test.kicad_pcb"),
        ]
        result = ConvergenceResult(best_round=1, best_violations=5, rounds=rounds)
        summary = result.summary()

        assert "Best round:" in summary
        assert "1" in summary
        assert "Best violations:" in summary
        assert "5" in summary
        assert "Total rounds:" in summary
        assert "2" in summary
        assert "Round 0:" in summary
        assert "2 shorts" in summary
        assert "10 unconnected" in summary
        assert "Round 1:" in summary
        assert "0 shorts" in summary
        assert "5 unconnected" in summary


class TestExtractFeedback:
    def test_extract_feedback_from_router_log(self):
        engine = ConvergenceEngine(max_rounds=1)

        # Mock DRC with unconnected items containing net names in brackets
        drc = {
            "violations": [],
            "unconnected_items": [
                {
                    "items": [
                        {
                            "description": "Pad 1 of C1 [SIG_A]",
                            "pos": {"x": 10.0, "y": 20.0},
                        }
                    ]
                },
                {
                    "items": [
                        {
                            "description": "Pad 2 of R3 [SIG_B]",
                            "pos": {"x": 30.0, "y": 40.0},
                        }
                    ]
                },
            ],
        }

        # Router log with JSON_SUMMARY lines
        router_log = (
            "some preamble\n"
            'JSON_SUMMARY: {"failed_single": ["NET_X"], '
            '"failed_multipoint": [{"net_name": "NET_Y", '
            '"failed_pads": [{"component_ref": "U1", "pad_number": "3", '
            '"x": 50.0, "y": 60.0}]}]}\n'
            "some epilogue\n"
        )

        feedback = engine._extract_feedback(drc, router_log, None)

        assert "failed_net_weights" in feedback
        assert "congestion_bins" in feedback
        assert "zone_conflicts" in feedback

        # NET_X, NET_Y from router log; SIG_A, SIG_B from DRC unconnected
        weights = feedback["failed_net_weights"]
        assert "NET_X" in weights
        assert "NET_Y" in weights
        assert "SIG_A" in weights
        assert "SIG_B" in weights

        # Congestion bins should have entries for positions from
        # both router summary pads and DRC unconnected positions
        assert len(feedback["congestion_bins"]) > 0


# ---------------------------------------------------------------------------
# Integration tests — mock pipeline (Task 6)
# ---------------------------------------------------------------------------


def _make_round_result(round_num: int, shorts: int, unconnected: int) -> RoundResult:
    """Helper to build a RoundResult with given violation counts."""
    return RoundResult(
        round_num=round_num,
        shorts=shorts,
        unconnected=unconnected,
        violations=shorts + unconnected,
        feedback={
            "failed_net_weights": {},
            "congestion_bins": [],
            "zone_conflicts": [],
        },
        pcb_path="/tmp/mock.kicad_pcb",
    )


class TestEngineHandlesCleanDRC:
    def test_engine_handles_clean_drc(self, tmp_path):
        """When the first round returns 0 violations, engine stops after 1 round."""
        engine = ConvergenceEngine(max_rounds=5)
        engine._tmpdir = str(tmp_path)

        clean_result = _make_round_result(0, shorts=0, unconnected=0)

        engine._run_round = MagicMock(return_value=clean_result)
        engine._save_snapshot = MagicMock()
        engine._restore_snapshot = MagicMock()
        engine._cleanup = MagicMock()
        engine._log_round = MagicMock()
        engine._write_state = MagicMock()
        engine._load_design_graph = MagicMock()

        result = engine.solve()

        assert result.best_violations == 0
        assert result.best_round == 0
        assert len(result.rounds) == 1
        engine._run_round.assert_called_once()
        engine._restore_snapshot.assert_not_called()


class TestEngineStopsOnRegression:
    def test_engine_stops_on_regression(self, tmp_path):
        """Engine restores best round when violations regress."""
        engine = ConvergenceEngine(max_rounds=5)
        engine._tmpdir = str(tmp_path)

        # Round 0: 10 violations, Round 1: 5 violations, Round 2: 8 (regression)
        results = [
            _make_round_result(0, shorts=2, unconnected=8),
            _make_round_result(1, shorts=1, unconnected=4),
            _make_round_result(2, shorts=3, unconnected=5),  # regression
        ]
        engine._run_round = MagicMock(side_effect=results)
        engine._save_snapshot = MagicMock()
        engine._restore_snapshot = MagicMock()
        engine._cleanup = MagicMock()
        engine._log_round = MagicMock()
        engine._write_state = MagicMock()
        engine._load_design_graph = MagicMock()

        result = engine.solve()

        assert result.best_round == 1
        assert result.best_violations == 5
        assert len(result.rounds) == 3
        engine._restore_snapshot.assert_called_once_with(1)


class TestEngineStopsOnZeroViolations:
    def test_engine_stops_on_zero_violations(self, tmp_path):
        """Engine stops immediately when a round hits 0 violations."""
        engine = ConvergenceEngine(max_rounds=5)
        engine._tmpdir = str(tmp_path)

        clean_result = _make_round_result(0, shorts=0, unconnected=0)

        engine._run_round = MagicMock(return_value=clean_result)
        engine._save_snapshot = MagicMock()
        engine._restore_snapshot = MagicMock()
        engine._cleanup = MagicMock()
        engine._log_round = MagicMock()
        engine._write_state = MagicMock()
        engine._load_design_graph = MagicMock()

        result = engine.solve()

        assert result.best_violations == 0
        assert len(result.rounds) == 1
        # Should NOT have called run_round more than once
        assert engine._run_round.call_count == 1
        engine._save_snapshot.assert_called_once_with(0)
