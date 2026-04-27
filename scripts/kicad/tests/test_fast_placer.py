# /// script
# requires-python = ">=3.11"
# dependencies = ["pytest", "torch"]
# ///
"""Tests for fast analytical placer helpers."""

import os
import sys

import torch

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from placer.fast_placer import pair_bundle_normalization


def test_pair_bundle_normalization_scales_repeated_two_pin_pairs():
    pin_comp_idx = torch.tensor(
        [
            [0, 1, 0],
            [1, 0, 0],
            [0, 2, 0],
            [0, 1, 2],
        ],
        dtype=torch.int64,
    )
    net_mask = torch.tensor(
        [
            [True, True, False],
            [True, True, False],
            [True, True, False],
            [True, True, True],
        ],
        dtype=torch.bool,
    )

    assert pair_bundle_normalization(pin_comp_idx, net_mask) == [0.5, 0.5, 1.0, 1.0]
