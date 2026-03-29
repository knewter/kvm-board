# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest", "torch"]
# ///
"""Tests for NearConstraintPenalty — quadratic penalty when pairs exceed max distance."""

import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import torch
import pytest
from placer.near_penalty import NearConstraintPenalty


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _make_near(
    pairs: list[list[int]],
    max_distances_um: list[float],
) -> NearConstraintPenalty:
    return NearConstraintPenalty(
        pairs=torch.tensor(pairs, dtype=torch.int64),
        max_distances_um=torch.tensor(max_distances_um, dtype=torch.float32),
    )


# ---------------------------------------------------------------------------
# No penalty within distance
# ---------------------------------------------------------------------------

class TestNoPenaltyWithinDistance:
    def test_exactly_at_max_distance_zero_penalty(self):
        """Components at exactly the max distance must produce zero penalty."""
        near = _make_near([[0, 1]], [10_000.0])
        positions = torch.tensor([
            [0.0, 0.0],
            [10_000.0, 0.0],
        ], dtype=torch.float32)
        penalty = near(positions)
        assert penalty.item() == pytest.approx(0.0, abs=1e-4)

    def test_within_max_distance_zero_penalty(self):
        """Components closer than max distance must produce zero penalty."""
        near = _make_near([[0, 1]], [10_000.0])
        positions = torch.tensor([
            [0.0, 0.0],
            [5_000.0, 0.0],
        ], dtype=torch.float32)
        penalty = near(positions)
        assert penalty.item() == pytest.approx(0.0, abs=1e-6)

    def test_coincident_components_zero_penalty(self):
        """Two components at the same position must produce zero penalty."""
        near = _make_near([[0, 1]], [5_000.0])
        positions = torch.tensor([
            [10_000.0, 20_000.0],
            [10_000.0, 20_000.0],
        ], dtype=torch.float32)
        penalty = near(positions)
        assert penalty.item() == pytest.approx(0.0, abs=1e-6)


# ---------------------------------------------------------------------------
# Penalty when exceeded
# ---------------------------------------------------------------------------

class TestPenaltyWhenExceeded:
    def test_exceeded_distance_positive_penalty(self):
        """Components beyond max distance must produce a positive penalty."""
        near = _make_near([[0, 1]], [5_000.0])
        positions = torch.tensor([
            [0.0, 0.0],
            [10_000.0, 0.0],   # 10 mm away, limit is 5 mm
        ], dtype=torch.float32)
        penalty = near(positions)
        assert penalty.item() > 0.0, (
            f"Expected positive penalty for exceeded distance, got {penalty.item()}"
        )

    def test_penalty_formula_quadratic(self):
        """Penalty must equal (dist - max_dist)² when exceeded."""
        max_dist = 5_000.0
        near = _make_near([[0, 1]], [max_dist])
        positions = torch.tensor([
            [0.0, 0.0],
            [8_000.0, 0.0],    # 8000 µm, exceeds 5000 µm by 3000 µm
        ], dtype=torch.float32)
        penalty = near(positions).item()
        expected = (8_000.0 - 5_000.0) ** 2   # = 9_000_000
        assert penalty == pytest.approx(expected, rel=1e-4)

    def test_farther_apart_higher_penalty(self):
        """Increasing the separation (beyond max) must increase the penalty."""
        near = _make_near([[0, 1]], [5_000.0])

        pos_close = torch.tensor([[0.0, 0.0], [6_000.0, 0.0]], dtype=torch.float32)
        pos_far   = torch.tensor([[0.0, 0.0], [15_000.0, 0.0]], dtype=torch.float32)

        penalty_close = near(pos_close).item()
        penalty_far = near(pos_far).item()

        assert penalty_far > penalty_close, (
            f"penalty_far ({penalty_far:.2f}) should exceed penalty_close ({penalty_close:.2f})"
        )

    def test_2d_distance_used(self):
        """Penalty must be based on Euclidean (L2) distance, not Manhattan."""
        max_dist = 5_000.0
        near = _make_near([[0, 1]], [max_dist])

        # Diagonal placement: dist = sqrt(6000² + 8000²) = 10 000 µm
        positions = torch.tensor([
            [0.0, 0.0],
            [6_000.0, 8_000.0],
        ], dtype=torch.float32)
        penalty = near(positions).item()
        expected = (10_000.0 - 5_000.0) ** 2
        assert penalty == pytest.approx(expected, rel=1e-4)


# ---------------------------------------------------------------------------
# Multiple pairs
# ---------------------------------------------------------------------------

class TestMultiplePairs:
    def test_penalties_accumulate_across_pairs(self):
        """Total penalty must be the sum of individual pair penalties."""
        near = _make_near([[0, 1], [1, 2]], [5_000.0, 5_000.0])
        positions = torch.tensor([
            [0.0, 0.0],
            [8_000.0, 0.0],    # 8000 from comp 0, exceeds 5000
            [8_000.0, 9_000.0],  # 9000 from comp 1, exceeds 5000
        ], dtype=torch.float32)
        penalty = near(positions).item()
        expected = (8_000.0 - 5_000.0) ** 2 + (9_000.0 - 5_000.0) ** 2
        assert penalty == pytest.approx(expected, rel=1e-4)

    def test_mixed_violated_and_satisfied(self):
        """Only violated pairs should contribute to penalty."""
        near = _make_near([[0, 1], [1, 2]], [10_000.0, 5_000.0])
        positions = torch.tensor([
            [0.0, 0.0],
            [5_000.0, 0.0],    # 5000 from comp 0 — within limit (10000)
            [12_000.0, 0.0],   # 7000 from comp 1 — exceeds limit (5000)
        ], dtype=torch.float32)
        penalty = near(positions).item()
        expected = (7_000.0 - 5_000.0) ** 2   # only second pair violated
        assert penalty == pytest.approx(expected, rel=1e-4)

    def test_independent_max_distances_per_pair(self):
        """Each pair uses its own max_distance independently."""
        near = _make_near([[0, 1], [0, 2]], [3_000.0, 8_000.0])
        positions = torch.tensor([
            [0.0, 0.0],
            [5_000.0, 0.0],    # 5000 µm from comp 0, limit=3000 → excess 2000
            [7_000.0, 0.0],    # 7000 µm from comp 0, limit=8000 → no penalty
        ], dtype=torch.float32)
        penalty = near(positions).item()
        expected = (5_000.0 - 3_000.0) ** 2
        assert penalty == pytest.approx(expected, rel=1e-4)


# ---------------------------------------------------------------------------
# Zero pairs (edge case)
# ---------------------------------------------------------------------------

class TestZeroPairs:
    def test_no_pairs_zero_penalty(self):
        """With no pairs defined, penalty must be zero."""
        near = NearConstraintPenalty(
            pairs=torch.zeros(0, 2, dtype=torch.int64),
            max_distances_um=torch.zeros(0, dtype=torch.float32),
        )
        positions = torch.tensor([[0.0, 0.0], [10_000.0, 0.0]], dtype=torch.float32)
        penalty = near(positions)
        assert penalty.item() == pytest.approx(0.0)


# ---------------------------------------------------------------------------
# Gradient pulls together
# ---------------------------------------------------------------------------

class TestGradientPullsTogether:
    def test_gradient_pulls_components_toward_each_other(self):
        """Gradient on components beyond max_dist must point toward each other.

        For penalty = (dist - max_dist)²:
            grad w.r.t pos_a = 2 * excess * (pos_a - pos_b) / dist

        This is positive along the direction from B to A, meaning gradient
        descent moves A toward B (and B toward A), reducing the distance.
        We verify the gradient sign is correct along the separation axis.
        """
        near = _make_near([[0, 1]], [5_000.0])

        # Comp 0 at origin, comp 1 at +x=10000
        positions = torch.tensor([
            [0.0, 0.0],
            [10_000.0, 0.0],
        ], dtype=torch.float32, requires_grad=True)

        penalty = near(positions)
        penalty.backward()

        grad = positions.grad
        # grad[0] should be negative in x (comp 0 pushed toward comp 1, in +x direction)
        # → grad is negative so -grad is positive → gradient descent moves toward comp 1
        assert grad[0, 0].item() < 0.0, (
            f"grad[0,x] should be negative (pulls toward comp 1), got {grad[0,0].item()}"
        )
        # grad[1] should be positive in x (comp 1 pushed toward comp 0, in -x direction)
        # → grad is positive so -grad is negative → gradient descent moves toward comp 0
        assert grad[1, 0].item() > 0.0, (
            f"grad[1,x] should be positive (pulls toward comp 0), got {grad[1,0].item()}"
        )

    def test_gradient_zero_within_distance(self):
        """Gradient must be zero for pairs within max distance (clamp at 0)."""
        near = _make_near([[0, 1]], [10_000.0])
        positions = torch.tensor([
            [0.0, 0.0],
            [5_000.0, 0.0],
        ], dtype=torch.float32, requires_grad=True)

        penalty = near(positions)
        penalty.backward()

        assert positions.grad.abs().sum().item() == pytest.approx(0.0, abs=1e-6)

    def test_gradient_shape_matches_positions(self):
        """Gradient tensor must have the same shape as positions."""
        near = _make_near([[0, 1], [0, 2]], [5_000.0, 5_000.0])
        positions = torch.tensor([
            [0.0, 0.0],
            [10_000.0, 0.0],
            [0.0, 10_000.0],
        ], dtype=torch.float32, requires_grad=True)

        penalty = near(positions)
        penalty.backward()

        assert positions.grad.shape == positions.shape


# ---------------------------------------------------------------------------
# Report
# ---------------------------------------------------------------------------

class TestReport:
    def test_report_keys(self):
        """report() must return a dict with the expected keys."""
        near = _make_near([[0, 1]], [5_000.0])
        positions = torch.tensor([[0.0, 0.0], [1_000.0, 0.0]], dtype=torch.float32)
        near(positions)
        rep = near.report()
        assert set(rep.keys()) == {"value", "num_pairs", "weight"}

    def test_report_num_pairs(self):
        """report()['num_pairs'] must equal the number of pairs given."""
        near = _make_near([[0, 1], [1, 2], [0, 2]], [5_000.0, 5_000.0, 5_000.0])
        positions = torch.zeros(3, 2, dtype=torch.float32)
        near(positions)
        assert near.report()["num_pairs"] == 3

    def test_report_value_updates(self):
        """report()['value'] must reflect the most recent forward() result."""
        near = _make_near([[0, 1]], [5_000.0])
        positions = torch.tensor([[0.0, 0.0], [8_000.0, 0.0]], dtype=torch.float32)
        val = near(positions).item()
        assert abs(near.report()["value"] - val) < 1e-4
