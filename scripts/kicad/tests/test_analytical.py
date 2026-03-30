# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest", "torch"]
# ///
"""Tests for the analytical placement engine."""
from __future__ import annotations

import sys
import os

import torch
import pytest

# Ensure the scripts/kicad directory is on the path
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from placer.analytical import AnalyticalPlacer
from placer.netlist import Netlist, NetInfo


class TestAnalyticalPlacer:
    """Tests for AnalyticalPlacer."""

    def _make_simple(self) -> tuple[Netlist, list[str]]:
        """5-component test case with 3 signal nets.

        Components: A, B, C, D, E
        Nets: N1(A-B), N2(B-C), N3(C-D)
        E is unconnected.
        """
        nl = Netlist()
        nl.nets["N1"] = NetInfo(name="N1", pads=[("A", 0, 0), ("B", 20, 0)])
        nl.nets["N2"] = NetInfo(name="N2", pads=[("B", 20, 0), ("C", 40, 0)])
        nl.nets["N3"] = NetInfo(name="N3", pads=[("C", 40, 0), ("D", 60, 20)])
        nl.ref_nets = {
            "A": {"N1"},
            "B": {"N1", "N2"},
            "C": {"N2", "N3"},
            "D": {"N3"},
            "E": set(),
        }
        nl.ref_positions = {
            "A": (0, 0),
            "B": (20, 0),
            "C": (40, 0),
            "D": (60, 20),
            "E": (80, 40),
        }
        refs = ["A", "B", "C", "D", "E"]
        return nl, refs

    def _make_placer(
        self,
        max_iterations: int = 200,
        fixed_mask: list[bool] | None = None,
        **kwargs,
    ) -> AnalyticalPlacer:
        nl, refs = self._make_simple()
        n = len(refs)
        if fixed_mask is None:
            fixed_mask = [False] * n

        placer = AnalyticalPlacer(
            board_w_mm=100.0,
            board_h_mm=80.0,
            comp_refs=refs,
            comp_widths_mm=[5.0] * n,
            comp_heights_mm=[5.0] * n,
            fixed_mask=fixed_mask,
            netlist=nl,
            near_pairs=[],
            near_max_dists=[],
            bga_indices=[],
            bga_radii_mm=[],
            bga_escape_mm=[],
            exclusions=[],
            max_iterations=max_iterations,
            device=torch.device("cpu"),
            **kwargs,
        )
        return placer

    def test_produces_positions(self):
        """place() returns (5, 2) tensor."""
        placer = self._make_placer(max_iterations=100)
        result = placer.place()
        assert result.shape == (5, 2), f"Expected (5, 2), got {result.shape}"

    def test_positions_within_board(self):
        """All positions must be within board bounds [0, W] x [0, H]."""
        placer = self._make_placer(max_iterations=200)
        result = placer.place()
        assert (result[:, 0] >= 0.0).all(), "Some x positions are negative"
        assert (result[:, 0] <= 100.0).all(), "Some x positions exceed board width"
        assert (result[:, 1] >= 0.0).all(), "Some y positions are negative"
        assert (result[:, 1] <= 80.0).all(), "Some y positions exceed board height"

    def test_connected_components_placed_closer(self):
        """After optimisation, connected components A-B should be closer than A-E."""
        placer = self._make_placer(max_iterations=500)
        result = placer.place()

        # A=0, B=1, E=4
        dist_ab = (result[0] - result[1]).norm().item()
        dist_ae = (result[0] - result[4]).norm().item()
        assert dist_ab < dist_ae, (
            f"Connected A-B ({dist_ab:.1f}mm) should be closer than "
            f"unconnected A-E ({dist_ae:.1f}mm)"
        )

    def test_fixed_components_dont_move(self):
        """A fixed component should stay at its initial position."""
        placer = self._make_placer(
            max_iterations=200,
            fixed_mask=[True, False, False, False, False],
        )
        # Set A to (10, 20) mm
        placer.initial_positions_mm[0] = torch.tensor([10.0, 20.0])
        result = placer.place()

        assert abs(result[0, 0].item() - 10.0) < 0.01, (
            f"Fixed component A x moved: {result[0, 0].item():.4f} != 10.0"
        )
        assert abs(result[0, 1].item() - 20.0) < 0.01, (
            f"Fixed component A y moved: {result[0, 1].item():.4f} != 20.0"
        )

    def test_objective_decreases(self):
        """Loss should decrease over the course of optimisation."""
        placer = self._make_placer(max_iterations=200)
        placer.place()
        assert len(placer.loss_history) == 200
        # Compare first vs last (use a window average for robustness)
        first_avg = sum(placer.loss_history[:10]) / 10
        last_avg = sum(placer.loss_history[-10:]) / 10
        assert last_avg < first_avg, (
            f"Loss did not decrease: first_avg={first_avg:.2f}, last_avg={last_avg:.2f}"
        )

    def test_diagnostics_recorded(self):
        """Diagnostics should be recorded at regular intervals."""
        placer = self._make_placer(max_iterations=200)
        placer.place()
        # At least 2 diagnostic entries (start + one or more intervals)
        assert len(placer.diagnostics) >= 2, (
            f"Expected at least 2 diagnostics, got {len(placer.diagnostics)}"
        )
        # Check all expected keys
        expected_keys = {"iteration", "total_loss", "wl", "density", "bga", "near",
                         "overflow", "w_dn", "gamma"}
        for diag in placer.diagnostics:
            assert expected_keys.issubset(diag.keys()), (
                f"Missing keys: {expected_keys - diag.keys()}"
            )

    def test_device_selection_cpu(self):
        """AnalyticalPlacer defaults to CPU when no CUDA available or when explicitly set."""
        placer = self._make_placer(max_iterations=10)
        assert placer.device == torch.device("cpu")

    def test_device_auto_selects(self):
        """When device=None, placer auto-selects CUDA if available, else CPU."""
        nl, refs = self._make_simple()
        n = len(refs)
        placer = AnalyticalPlacer(
            board_w_mm=100.0,
            board_h_mm=80.0,
            comp_refs=refs,
            comp_widths_mm=[5.0] * n,
            comp_heights_mm=[5.0] * n,
            fixed_mask=[False] * n,
            netlist=nl,
            near_pairs=[],
            near_max_dists=[],
            bga_indices=[],
            bga_radii_mm=[],
            bga_escape_mm=[],
            exclusions=[],
            max_iterations=10,
            device=None,  # auto-select
        )
        expected = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
        assert placer.device == expected

    def test_tensors_on_device(self):
        """Internal tensors should be on the configured device."""
        placer = self._make_placer(max_iterations=10)
        assert placer.initial_positions_mm.device == torch.device("cpu")
        assert placer._comp_widths_um.device == torch.device("cpu")
        assert placer._comp_heights_um.device == torch.device("cpu")
        assert placer._fixed_mask.device == torch.device("cpu")

    def test_near_constraint_pulls_together(self):
        """Components with near-constraints should end up close together."""
        nl, refs = self._make_simple()
        n = len(refs)
        placer = AnalyticalPlacer(
            board_w_mm=100.0,
            board_h_mm=80.0,
            comp_refs=refs,
            comp_widths_mm=[5.0] * n,
            comp_heights_mm=[5.0] * n,
            fixed_mask=[False] * n,
            netlist=nl,
            near_pairs=[(0, 4)],       # A and E should be near
            near_max_dists=[10.0],      # within 10mm
            bga_indices=[],
            bga_radii_mm=[],
            bga_escape_mm=[],
            exclusions=[],
            max_iterations=500,
            w_nr=5.0,                   # strong near weight
            device=torch.device("cpu"),
        )
        result = placer.place()
        dist_ae = (result[0] - result[4]).norm().item()
        # Should be reasonably close (within ~20mm given the constraint + other terms)
        assert dist_ae < 30.0, (
            f"Near-constrained A-E distance ({dist_ae:.1f}mm) too large"
        )

    def test_cold_start_convergence(self):
        """Placer converges from random initial positions (not warm start)."""
        placer = self._make_placer(max_iterations=5000)
        # Randomize initial positions (cold start)
        placer.initial_positions_mm = torch.rand(placer.initial_positions_mm.shape) * 50.0 + 10.0
        result = placer.place()
        assert (result[:, 0] >= 0).all(), "x positions out of bounds (negative)"
        assert (result[:, 0] <= 100.0).all(), "x positions out of bounds (>100)"
        assert (result[:, 1] >= 0).all(), "y positions out of bounds (negative)"
        assert (result[:, 1] <= 80.0).all(), "y positions out of bounds (>80)"
        # Loss should still decrease
        first_avg = sum(placer.loss_history[:10]) / 10
        last_avg = sum(placer.loss_history[-10:]) / 10
        assert last_avg < first_avg, "Loss did not decrease from cold start"

    def test_feedback_changes_placement(self):
        """Routing feedback should produce measurably different positions."""
        placer1 = self._make_placer(max_iterations=500)
        pos1 = placer1.place()

        placer2 = self._make_placer(
            max_iterations=500,
            routing_feedback={
                "failed_net_weights": {"N1": 5.0, "N2": 5.0},
                "congestion_bins": [],
                "zone_conflicts": [[50.0, 40.0, 5.0]],
            },
        )
        placer2.initial_positions_mm = pos1.clone()  # warm start from round 1
        pos2 = placer2.place()

        displacement = (pos2 - pos1).norm(dim=1).mean()
        assert displacement > 0.1, (
            f"Feedback should move positions (avg displacement: {displacement:.3f}mm)"
        )
