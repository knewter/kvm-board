#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = []
# ///
"""CLI entry point for the ConvergenceEngine.

Usage:
    uv run scripts/kicad/converge.py [--max-rounds N] [--lr-scale F] [--max-iter N]
    mise run kicad:converge
"""

from __future__ import annotations

import argparse
import sys

from convergence import ConvergenceEngine


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Run placement-routing convergence loop"
    )
    parser.add_argument(
        "--max-rounds",
        type=int,
        default=5,
        help="Maximum number of convergence rounds (default: 5)",
    )
    parser.add_argument(
        "--lr-scale",
        type=float,
        default=0.7,
        help="Learning rate scale for feedback rounds (default: 0.7)",
    )
    parser.add_argument(
        "--max-iter",
        type=int,
        default=3000,
        help="Max placer iterations for feedback rounds (default: 3000)",
    )
    args = parser.parse_args()

    engine = ConvergenceEngine(
        max_rounds=args.max_rounds,
        lr_scale_feedback=args.lr_scale,
        placer_max_iter_feedback=args.max_iter,
    )

    result = engine.solve()
    print()
    print(result.summary())

    return 0 if result.best_violations == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
