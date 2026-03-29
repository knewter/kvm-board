# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest", "torch"]
# ///
"""Tests for DensityFieldPenalty — ePlace electric-field density penalty module."""

import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import torch
import pytest
from placer.density_field import DensityFieldPenalty


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

BOARD_W = 100_000.0  # 100 mm in µm
BOARD_H = 80_000.0   # 80 mm in µm
BIN_MM = 5.0         # 5 mm bins — coarse enough to be fast in tests
COMP_W = 3_000.0     # 3 mm component width in µm
COMP_H = 2_000.0     # 2 mm component height in µm


def _make_module(
    num_comps: int = 4,
    target_density: float = 0.5,
    bin_size_mm: float = BIN_MM,
) -> DensityFieldPenalty:
    """Build a DensityFieldPenalty with identical square components."""
    comp_w = torch.full((num_comps,), COMP_W, dtype=torch.float32)
    comp_h = torch.full((num_comps,), COMP_H, dtype=torch.float32)
    return DensityFieldPenalty(
        board_w_um=BOARD_W,
        board_h_um=BOARD_H,
        comp_widths_um=comp_w,
        comp_heights_um=comp_h,
        bin_size_mm=bin_size_mm,
        target_density=target_density,
    )


def _spread_positions() -> torch.Tensor:
    """Four components spread across the board — low density everywhere."""
    return torch.tensor(
        [
            [20_000.0, 20_000.0],
            [80_000.0, 20_000.0],
            [20_000.0, 60_000.0],
            [80_000.0, 60_000.0],
        ],
        dtype=torch.float32,
        requires_grad=True,
    )


def _stacked_positions() -> torch.Tensor:
    """Four components at the same location — maximum overlap."""
    return torch.tensor(
        [
            [50_000.0, 40_000.0],
            [50_000.0, 40_000.0],
            [50_000.0, 40_000.0],
            [50_000.0, 40_000.0],
        ],
        dtype=torch.float32,
        requires_grad=True,
    )


# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------


class TestOutputIsScalar:
    def test_output_is_scalar(self):
        """forward() must return a 0-dimensional (scalar) tensor."""
        mod = _make_module()
        pos = _spread_positions()
        loss = mod(pos)
        assert loss.dim() == 0, f"Expected scalar (dim=0), got dim={loss.dim()}"


class TestGradientExists:
    def test_gradient_exists(self):
        """Backward pass must produce a non-None, non-zero gradient on positions.

        Use target_density=0.0 so every bin is in excess and the Poisson
        potential is strictly positive — guaranteeing a non-zero gradient
        even for spread components.
        """
        mod = _make_module(target_density=0.0)
        pos = _spread_positions()
        loss = mod(pos)
        loss.backward()

        assert pos.grad is not None, "pos.grad should not be None after backward()"
        assert pos.grad.abs().sum().item() > 0.0, (
            "Gradient should be non-zero for spread components when target_density=0"
        )

    def test_gradient_shape_matches_positions(self):
        """Gradient tensor must have the same shape as the positions tensor."""
        mod = _make_module(target_density=0.0)
        pos = _spread_positions()
        loss = mod(pos)
        loss.backward()

        assert pos.grad is not None
        assert pos.grad.shape == pos.shape, (
            f"Gradient shape {pos.grad.shape} != positions shape {pos.shape}"
        )


class TestOverlappingIncreasesLoss:
    def test_overlapping_increases_loss(self):
        """Two components stacked at the same position should give a higher loss
        than the same components spread apart."""
        # Use target_density=0 so any density immediately generates excess.
        mod = _make_module(num_comps=4, target_density=0.0)

        pos_spread = _spread_positions()
        pos_stack = _stacked_positions()

        loss_spread = mod(pos_spread).item()
        loss_stack = mod(pos_stack).item()

        assert loss_stack > loss_spread, (
            f"Expected stacked loss ({loss_stack:.6f}) > spread loss ({loss_spread:.6f})"
        )


class TestOverflowComputation:
    def test_overflow_positive_when_overlapping(self):
        """Stacking all components in one bin must produce overflow > 0."""
        mod = _make_module(num_comps=4, target_density=0.5)
        pos = _stacked_positions()
        mod(pos)
        rep = mod.report()
        assert rep["overflow"] > 0.0, (
            f"Expected overflow > 0 for overlapping components, got {rep['overflow']}"
        )

    def test_overflow_zero_or_low_when_sparse(self):
        """Spread components with generous target density should yield low overflow."""
        # target_density=1.0 means bins can be 100% full without overflow.
        mod = _make_module(num_comps=4, target_density=1.0)
        pos = _spread_positions()
        mod(pos)
        rep = mod.report()
        assert rep["overflow"] < 0.1, (
            f"Expected near-zero overflow for sparse placement, got {rep['overflow']}"
        )


class TestExclusionZone:
    def test_exclusion_increases_loss(self):
        """A component placed inside an exclusion zone (ρ_target=0) should
        experience a much higher penalty than in a normal region."""
        # Place a single component at the board centre.
        comp_w = torch.tensor([COMP_W], dtype=torch.float32)
        comp_h = torch.tensor([COMP_H], dtype=torch.float32)

        # Module without exclusion
        mod_normal = DensityFieldPenalty(
            board_w_um=BOARD_W,
            board_h_um=BOARD_H,
            comp_widths_um=comp_w,
            comp_heights_um=comp_h,
            bin_size_mm=BIN_MM,
            target_density=0.7,
        )

        # Module with centre excluded
        mod_excl = DensityFieldPenalty(
            board_w_um=BOARD_W,
            board_h_um=BOARD_H,
            comp_widths_um=comp_w,
            comp_heights_um=comp_h,
            bin_size_mm=BIN_MM,
            target_density=0.7,
        )
        # Exclude the central 20 mm × 20 mm region
        mod_excl.set_exclusion(40_000.0, 30_000.0, 60_000.0, 50_000.0)

        # Component at board centre
        pos = torch.tensor([[50_000.0, 40_000.0]], dtype=torch.float32, requires_grad=True)

        loss_normal = mod_normal(pos).item()
        loss_excl = mod_excl(pos).item()

        assert loss_excl > loss_normal, (
            f"Exclusion zone should increase loss: excl={loss_excl:.6f} "
            f"vs normal={loss_normal:.6f}"
        )


class TestReport:
    def test_report_returns_required_keys(self):
        """report() must return a dict containing value, overflow, and grid_shape."""
        mod = _make_module()
        pos = _spread_positions()
        mod(pos)
        rep = mod.report()
        for key in ("value", "overflow", "grid_shape"):
            assert key in rep, f"report() missing key '{key}'"

    def test_report_grid_shape_correct(self):
        """grid_shape must be (My, Mx) consistent with the board / bin sizes."""
        mod = _make_module(bin_size_mm=5.0)
        pos = _spread_positions()
        mod(pos)
        rep = mod.report()
        My_expected = math.ceil(BOARD_H / (5.0 * 1_000.0))
        Mx_expected = math.ceil(BOARD_W / (5.0 * 1_000.0))
        assert rep["grid_shape"] == (My_expected, Mx_expected), (
            f"Expected grid_shape ({My_expected}, {Mx_expected}), got {rep['grid_shape']}"
        )

    def test_report_value_updates_after_forward(self):
        """report()['value'] must reflect the most recent forward() result."""
        mod = _make_module()
        pos = _spread_positions()
        loss = mod(pos).item()
        assert abs(mod.report()["value"] - loss) < 1e-4, (
            f"report value {mod.report()['value']:.6f} != last loss {loss:.6f}"
        )

    def test_report_overflow_nonnegative(self):
        """overflow must always be ≥ 0."""
        mod = _make_module()
        pos = _spread_positions()
        mod(pos)
        assert mod.report()["overflow"] >= 0.0


# ---------------------------------------------------------------------------
# Import for math.ceil in test
# ---------------------------------------------------------------------------
import math  # noqa: E402 — placed after class definitions intentionally
