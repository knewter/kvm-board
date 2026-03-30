# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest", "torch"]
# ///
"""Tests for WirelengthLSE — differentiable log-sum-exp HPWL module."""

import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import torch
import pytest
from placer.wl import WirelengthLSE


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _make_wl(num_comps: int = 3, gamma: float = 1.0) -> tuple[WirelengthLSE, torch.Tensor]:
    """Build a minimal WirelengthLSE instance with two 2-pin nets.

    Components:
        0 → U1  1 → U2  2 → U3

    Net 0 (CLK): pin on comp 0, pin on comp 1 — zero offsets for simplicity.
    Net 1 (DATA): pin on comp 1, pin on comp 2 — zero offsets.
    """
    # (num_nets=2, max_pins=2)
    pin_comp_idx = torch.tensor([[0, 1], [1, 2]], dtype=torch.int64)
    pin_offset_x = torch.zeros(2, 2, dtype=torch.float32)
    pin_offset_y = torch.zeros(2, 2, dtype=torch.float32)
    net_mask = torch.ones(2, 2, dtype=torch.bool)

    wl = WirelengthLSE(
        pin_comp_idx=pin_comp_idx,
        pin_offset_x=pin_offset_x,
        pin_offset_y=pin_offset_y,
        net_mask=net_mask,
        gamma=gamma,
        board_dim_um=(100_000.0, 80_000.0),
    )

    # Positions in microns: three components along x axis, all at y=0
    pos = torch.tensor([[0.0, 0.0], [10_000.0, 0.0], [20_000.0, 0.0]],
                       dtype=torch.float32, requires_grad=True)
    return wl, pos


# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------

class TestOutputIsScalar:
    def test_output_is_scalar(self):
        """forward() must return a 0-dimensional (scalar) tensor."""
        wl, pos = _make_wl()
        loss = wl(pos)
        assert loss.dim() == 0, f"Expected scalar (dim=0), got dim={loss.dim()}"


class TestGradientExists:
    def test_gradient_exists(self):
        """Backward pass must produce a non-zero gradient on positions."""
        wl, pos = _make_wl()
        loss = wl(pos)
        loss.backward()

        assert pos.grad is not None, "pos.grad should not be None after backward()"
        assert pos.grad.abs().sum().item() > 0.0, "Gradient should be non-zero"

    def test_gradient_shape_matches_positions(self):
        """Gradient tensor must have the same shape as the positions tensor."""
        wl, pos = _make_wl()
        loss = wl(pos)
        loss.backward()

        assert pos.grad.shape == pos.shape, (
            f"Gradient shape {pos.grad.shape} != positions shape {pos.shape}"
        )


class TestMovingApartIncreasesLoss:
    def test_moving_apart_increases_loss(self):
        """Placing components far apart should produce a higher loss than close together."""
        pin_comp_idx = torch.tensor([[0, 1]], dtype=torch.int64)
        pin_offset_x = torch.zeros(1, 2, dtype=torch.float32)
        pin_offset_y = torch.zeros(1, 2, dtype=torch.float32)
        net_mask = torch.ones(1, 2, dtype=torch.bool)

        wl = WirelengthLSE(
            pin_comp_idx=pin_comp_idx,
            pin_offset_x=pin_offset_x,
            pin_offset_y=pin_offset_y,
            net_mask=net_mask,
            gamma=1.0,
            board_dim_um=(100_000.0, 80_000.0),
        )

        # Close: both at the same location
        pos_close = torch.tensor([[0.0, 0.0], [0.0, 0.0]],
                                 dtype=torch.float32, requires_grad=False)
        # Far: 50 mm apart (50 000 µm)
        pos_far = torch.tensor([[0.0, 0.0], [50_000.0, 0.0]],
                                dtype=torch.float32, requires_grad=False)

        loss_close = wl(pos_close).item()
        loss_far = wl(pos_far).item()

        assert loss_far > loss_close, (
            f"Expected loss_far ({loss_far:.2f}) > loss_close ({loss_close:.2f})"
        )

    def test_symmetric_placement_same_loss(self):
        """Mirroring both components about the origin should give the same loss."""
        pin_comp_idx = torch.tensor([[0, 1]], dtype=torch.int64)
        pin_offset_x = torch.zeros(1, 2, dtype=torch.float32)
        pin_offset_y = torch.zeros(1, 2, dtype=torch.float32)
        net_mask = torch.ones(1, 2, dtype=torch.bool)

        wl = WirelengthLSE(
            pin_comp_idx=pin_comp_idx,
            pin_offset_x=pin_offset_x,
            pin_offset_y=pin_offset_y,
            net_mask=net_mask,
            gamma=1.0,
            board_dim_um=(100_000.0, 80_000.0),
        )

        pos_a = torch.tensor([[-5_000.0, 0.0], [5_000.0, 0.0]], dtype=torch.float32)
        pos_b = torch.tensor([[5_000.0, 0.0], [-5_000.0, 0.0]], dtype=torch.float32)

        loss_a = wl(pos_a).item()
        loss_b = wl(pos_b).item()

        assert abs(loss_a - loss_b) < 1e-2, (
            f"Symmetric placements should have equal loss: {loss_a:.4f} vs {loss_b:.4f}"
        )


class TestMaskingPaddingPins:
    def test_padding_pins_do_not_affect_result(self):
        """Masked-out (padding) pins must not change the wirelength value."""
        # Net with 2 real pins, 1 padding pin
        pin_comp_idx = torch.tensor([[0, 1, 0]], dtype=torch.int64)  # col 2 is padding
        pin_offset_x = torch.zeros(1, 3, dtype=torch.float32)
        pin_offset_y = torch.zeros(1, 3, dtype=torch.float32)

        # Only the first two slots are valid
        net_mask_partial = torch.tensor([[True, True, False]], dtype=torch.bool)
        # All three slots valid — as a control
        net_mask_full = torch.ones(1, 3, dtype=torch.bool)

        pos = torch.tensor([[0.0, 0.0], [10_000.0, 0.0], [99_000.0, 0.0]],
                           dtype=torch.float32)

        wl_partial = WirelengthLSE(
            pin_comp_idx=pin_comp_idx,
            pin_offset_x=pin_offset_x,
            pin_offset_y=pin_offset_y,
            net_mask=net_mask_partial,
            gamma=1.0,
            board_dim_um=(100_000.0, 80_000.0),
        )
        wl_full = WirelengthLSE(
            pin_comp_idx=pin_comp_idx,
            pin_offset_x=pin_offset_x,
            pin_offset_y=pin_offset_y,
            net_mask=net_mask_full,
            gamma=1.0,
            board_dim_um=(100_000.0, 80_000.0),
        )

        loss_partial = wl_partial(pos).item()
        loss_full = wl_full(pos).item()

        # With the third pin unmasked the bounding box is larger → loss must increase
        assert loss_full > loss_partial, (
            "Including an extra far pin should increase the loss"
        )


class TestReport:
    def test_report_keys(self):
        """report() must return a dict with the expected keys."""
        wl, pos = _make_wl()
        wl(pos)  # populate _last_value

        rep = wl.report()

        expected_keys = {"value", "num_nets", "gamma", "weight", "board_dim_um"}
        assert set(rep.keys()) == expected_keys, (
            f"report() keys {set(rep.keys())} != expected {expected_keys}"
        )

    def test_report_num_nets(self):
        """report()['num_nets'] must equal the number of nets given to the module."""
        wl, pos = _make_wl()
        wl(pos)

        assert wl.report()["num_nets"] == 2

    def test_report_value_updates_after_forward(self):
        """report()['value'] must reflect the result of the most recent forward()."""
        wl, pos = _make_wl()

        loss = wl(pos).item()
        assert abs(wl.report()["value"] - loss) < 1e-4

    def test_report_gamma(self):
        """report()['gamma'] must equal the gamma passed to the constructor."""
        wl, pos = _make_wl(gamma=5.0)
        wl(pos)

        assert wl.report()["gamma"] == pytest.approx(5.0)


class TestNetWeights:
    def test_default_net_weights_are_ones(self):
        """net_weights buffer must exist and be all 1.0 after construction."""
        pin_comp_idx = torch.tensor([[0, 1]], dtype=torch.int64)
        pin_offset_x = torch.zeros(1, 2, dtype=torch.float32)
        pin_offset_y = torch.zeros(1, 2, dtype=torch.float32)
        net_mask = torch.ones(1, 2, dtype=torch.bool)

        wl = WirelengthLSE(
            pin_comp_idx=pin_comp_idx,
            pin_offset_x=pin_offset_x,
            pin_offset_y=pin_offset_y,
            net_mask=net_mask,
            gamma=1.0,
            board_dim_um=(100_000.0, 80_000.0),
        )

        assert hasattr(wl, "net_weights"), "WirelengthLSE must have a net_weights buffer"
        assert wl.net_weights.shape == (1,), (
            f"Expected shape (1,), got {wl.net_weights.shape}"
        )
        assert torch.all(wl.net_weights == 1.0), (
            f"Default net_weights should be all 1.0, got {wl.net_weights}"
        )

    def test_per_net_weights(self):
        """Increasing a net's weight must increase the total loss."""
        # 2-net, 2-pin-per-net setup (same as _make_wl helper)
        pin_comp_idx = torch.tensor([[0, 1], [1, 2]], dtype=torch.int64)
        pin_offset_x = torch.zeros(2, 2, dtype=torch.float32)
        pin_offset_y = torch.zeros(2, 2, dtype=torch.float32)
        net_mask = torch.ones(2, 2, dtype=torch.bool)

        wl = WirelengthLSE(
            pin_comp_idx=pin_comp_idx,
            pin_offset_x=pin_offset_x,
            pin_offset_y=pin_offset_y,
            net_mask=net_mask,
            gamma=1.0,
            board_dim_um=(100_000.0, 80_000.0),
        )

        pos = torch.tensor(
            [[0.0, 0.0], [10_000.0, 0.0], [20_000.0, 0.0]],
            dtype=torch.float32,
        )

        # Baseline: uniform weights (all 1.0)
        loss_uniform = wl(pos).item()

        # Increase weight on net 0 to 3.0
        wl.set_net_weights(torch.tensor([3.0, 1.0]))
        loss_weighted = wl(pos).item()

        assert loss_weighted > loss_uniform, (
            f"Expected loss_weighted ({loss_weighted:.2f}) > loss_uniform ({loss_uniform:.2f})"
        )
