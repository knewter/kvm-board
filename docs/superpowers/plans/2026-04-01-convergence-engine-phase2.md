# Convergence Engine (Phase 2) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Formalize the placement↔routing↔DRC feedback loop into a Python class that operates on the DesignGraph, replacing the ad-hoc `iterate.py` script with automatic convergence.

**Architecture:** A `ConvergenceEngine` Python class wraps the existing analytical placer and routing pipeline. It loads the design from DesignGraph (via PyO3), runs placement, exports to KiCad for routing, reads back results, extracts feedback, and iterates until violations stabilize. The existing `routing_feedback.py` module is reused as-is. The existing placer (`analytical.py`) and router (`run_routing_pipeline.py`) are called as subprocesses initially, with the DesignGraph providing the data bridge.

**Tech Stack:** Python 3.12, PyTorch (analytical placer), designgraph (Rust/PyO3), existing routing pipeline.

---

### Task 1: ConvergenceEngine Class Skeleton

**Files:**
- Create: `scripts/kicad/convergence.py`
- Test: `scripts/kicad/tests/test_convergence.py`

- [ ] **Step 1: Create the engine class**

Create `scripts/kicad/convergence.py`:

```python
"""Convergence engine — automatic placement↔routing↔DRC feedback loop.

Replaces iterate.py with a structured class that operates on the DesignGraph.
Each round: place → export → route → DRC → extract feedback → repeat.
Keeps the best round and restores it if subsequent rounds regress.
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import tempfile
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent
HARDWARE = ROOT / "hardware"


@dataclass
class RoundResult:
    """Results from one convergence round."""
    round_num: int
    shorts: int = 0
    unconnected: int = 0
    violations: int = 0
    feedback: dict = field(default_factory=dict)
    pcb_path: str = ""


class ConvergenceEngine:
    """Automatic placement↔routing↔DRC feedback loop.

    Usage:
        engine = ConvergenceEngine(max_rounds=5)
        results = engine.solve()
        print(f"Best: round {results.best_round} with {results.best_violations} violations")
    """

    def __init__(
        self,
        max_rounds: int = 5,
        lr_scale_feedback: float = 0.7,
        placer_max_iter_feedback: int = 3000,
    ):
        self.max_rounds = max_rounds
        self.lr_scale_feedback = lr_scale_feedback
        self.placer_max_iter_feedback = placer_max_iter_feedback
        self.rounds: list[RoundResult] = []
        self.best_violations = float("inf")
        self.best_round = -1
        self._feedback_path = Path(tempfile.mktemp(suffix=".json"))
        self._drc_path = Path(tempfile.mktemp(suffix=".json"))
        self._snapshot_dir = Path(tempfile.mkdtemp(prefix="convergence_"))

    def solve(self) -> ConvergenceResult:
        """Run the convergence loop. Returns the best result."""
        feedback: dict | None = None

        for round_num in range(self.max_rounds):
            result = self._run_round(round_num, feedback)
            self.rounds.append(result)

            if result.violations < self.best_violations:
                self.best_violations = result.violations
                self.best_round = round_num
                self._save_snapshot(round_num)
            elif round_num > 0:
                # Regression — restore best and stop
                self._restore_snapshot(self.best_round)
                break

            if result.violations == 0:
                break

            feedback = result.feedback

        self._cleanup()
        return ConvergenceResult(
            best_round=self.best_round,
            best_violations=int(self.best_violations),
            rounds=self.rounds,
        )

    def _run_round(self, round_num: int, feedback: dict | None) -> RoundResult:
        """Execute one placement→routing→DRC round."""
        result = RoundResult(round_num=round_num)

        # 1. Placement (skip round 0 — use existing layout)
        if round_num > 0:
            self._run_placement(feedback)

        # 2. Routing
        router_log = self._run_routing()

        # 3. DRC
        drc = self._run_drc()

        # 4. Count violations
        result.shorts = self._count_shorts(drc)
        result.unconnected = self._count_unconnected(drc)
        result.violations = result.shorts + result.unconnected

        # 5. Extract feedback for next round
        if result.violations > 0:
            result.feedback = self._extract_feedback(drc, router_log, feedback)

        return result

    def _run_placement(self, feedback: dict | None) -> None:
        """Run the analytical placer with optional routing feedback."""
        env = os.environ.copy()
        if feedback:
            import routing_feedback as rf
            rf.save_feedback(feedback, str(self._feedback_path))
            env["ROUTING_FEEDBACK"] = str(self._feedback_path)
        env["PLACER_MAX_ITER"] = str(self.placer_max_iter_feedback)
        env["PLACER_LR_SCALE"] = str(self.lr_scale_feedback)
        subprocess.run(
            ["mise", "run", "kicad:layout"],
            cwd=str(ROOT), env=env,
        )

    def _run_routing(self) -> str:
        """Run the routing pipeline, return log output."""
        result = subprocess.run(
            ["mise", "run", "kicad:route:auto"],
            cwd=str(ROOT), capture_output=True, text=True,
        )
        return (result.stdout or "") + "\n" + (result.stderr or "")

    def _run_drc(self) -> dict:
        """Run kicad-cli DRC, return parsed JSON."""
        routed = HARDWARE / "kvm-carrier-routed.kicad_pcb"
        subprocess.run([
            "kicad-cli", "pcb", "drc", str(routed),
            "--format", "json", "--refill-zones",
            "--output", str(self._drc_path),
        ], cwd=str(ROOT))
        if self._drc_path.exists():
            return json.loads(self._drc_path.read_text())
        return {}

    def _count_shorts(self, drc: dict) -> int:
        return sum(1 for v in drc.get("violations", [])
                   if v.get("type") == "shorting_items")

    def _count_unconnected(self, drc: dict) -> int:
        return len(drc.get("unconnected_items", []))

    def _extract_feedback(
        self, drc: dict, router_log: str, previous: dict | None
    ) -> dict:
        """Parse router + DRC output into feedback for the placer."""
        import sys
        sys.path.insert(0, str(Path(__file__).parent))
        import routing_feedback

        router_summaries = []
        for line in router_log.splitlines():
            line = line.strip()
            if line.startswith("JSON_SUMMARY: "):
                try:
                    router_summaries.append(json.loads(line[len("JSON_SUMMARY: "):]))
                except json.JSONDecodeError:
                    pass

        drc_shorts = [v for v in drc.get("violations", [])
                      if v.get("type") == "shorting_items"]
        previous_weights = (previous or {}).get("failed_net_weights", {})
        drc_unconnected = drc.get("unconnected_items", [])

        return routing_feedback.extract_feedback(
            router_summaries=router_summaries,
            drc_shorts=drc_shorts,
            previous_net_weights=previous_weights,
            density_bin_size_mm=1.0,
            board_w_mm=120.0, board_h_mm=92.0,
            drc_unconnected=drc_unconnected,
        )

    def _save_snapshot(self, round_num: int) -> None:
        """Save current PCBs as a snapshot."""
        for name in ("kvm-carrier-fanout.kicad_pcb", "kvm-carrier-routed.kicad_pcb"):
            src = HARDWARE / name
            if src.exists():
                dst = self._snapshot_dir / f"{name}.round{round_num}"
                shutil.copy2(src, dst)

    def _restore_snapshot(self, round_num: int) -> None:
        """Restore a snapshot back to main filenames."""
        for name in ("kvm-carrier-fanout.kicad_pcb", "kvm-carrier-routed.kicad_pcb"):
            src = self._snapshot_dir / f"{name}.round{round_num}"
            if src.exists():
                shutil.copy2(src, HARDWARE / name)

    def _cleanup(self) -> None:
        """Remove temp files."""
        for p in (self._feedback_path, self._drc_path):
            if p.exists():
                p.unlink()
        if self._snapshot_dir.exists():
            shutil.rmtree(self._snapshot_dir, ignore_errors=True)


@dataclass
class ConvergenceResult:
    """Final result of the convergence loop."""
    best_round: int
    best_violations: int
    rounds: list[RoundResult]

    def summary(self) -> str:
        lines = [f"Convergence: best round {self.best_round} with {self.best_violations} violations"]
        for r in self.rounds:
            lines.append(f"  Round {r.round_num}: {r.shorts} shorts, {r.unconnected} unconnected")
        return "\n".join(lines)
```

- [ ] **Step 2: Verify it imports**

```bash
cd scripts/kicad && python -c "from convergence import ConvergenceEngine; print('OK')"
```

- [ ] **Step 3: Commit**

```bash
git add scripts/kicad/convergence.py
git commit -m "feat: ConvergenceEngine class — structured feedback loop"
```

---

### Task 2: CLI Entry Point

**Files:**
- Create: `scripts/kicad/converge.py`
- Modify: `mise.toml`

- [ ] **Step 1: Create CLI wrapper**

Create `scripts/kicad/converge.py`:

```python
#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = []
# ///
"""CLI entry point for the convergence engine.

Usage:
    python converge.py [--max-rounds N] [--lr-scale F]
    mise run kicad:converge
"""
import argparse
import sys
import os

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from convergence import ConvergenceEngine


def main():
    parser = argparse.ArgumentParser(description="Run placement-routing convergence loop")
    parser.add_argument("--max-rounds", type=int, default=5)
    parser.add_argument("--lr-scale", type=float, default=0.7)
    parser.add_argument("--max-iter", type=int, default=3000)
    args = parser.parse_args()

    engine = ConvergenceEngine(
        max_rounds=args.max_rounds,
        lr_scale_feedback=args.lr_scale,
        placer_max_iter_feedback=args.max_iter,
    )

    print(f"=== Convergence Engine (max {args.max_rounds} rounds) ===")
    result = engine.solve()
    print()
    print(result.summary())
    sys.exit(0 if result.best_violations == 0 else 1)


if __name__ == "__main__":
    main()
```

- [ ] **Step 2: Add mise task**

Add to `mise.toml`:

```toml
[tasks."kicad:converge"]
description = "Run placement-routing convergence loop (replaces iterate.py)"
run = "uv run scripts/kicad/converge.py"
```

- [ ] **Step 3: Commit**

```bash
git add scripts/kicad/converge.py mise.toml
git commit -m "feat: convergence CLI + mise task (kicad:converge)"
```

---

### Task 3: Unit Tests for Feedback Extraction

**Files:**
- Create: `scripts/kicad/tests/test_convergence.py`

- [ ] **Step 1: Write tests for the engine's internal methods**

Create `scripts/kicad/tests/test_convergence.py`:

```python
"""Tests for the convergence engine internals."""
import json
import pytest
import sys
import os

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from convergence import ConvergenceEngine, RoundResult, ConvergenceResult


def test_count_shorts():
    engine = ConvergenceEngine()
    drc = {"violations": [
        {"type": "shorting_items", "description": "short 1"},
        {"type": "clearance", "description": "clearance 1"},
        {"type": "shorting_items", "description": "short 2"},
    ]}
    assert engine._count_shorts(drc) == 2


def test_count_unconnected():
    engine = ConvergenceEngine()
    drc = {"unconnected_items": [
        {"description": "item 1"},
        {"description": "item 2"},
        {"description": "item 3"},
    ]}
    assert engine._count_unconnected(drc) == 3


def test_count_empty_drc():
    engine = ConvergenceEngine()
    assert engine._count_shorts({}) == 0
    assert engine._count_unconnected({}) == 0


def test_round_result_violations():
    r = RoundResult(round_num=0, shorts=2, unconnected=5)
    r.violations = r.shorts + r.unconnected
    assert r.violations == 7


def test_convergence_result_summary():
    result = ConvergenceResult(
        best_round=1,
        best_violations=3,
        rounds=[
            RoundResult(round_num=0, shorts=1, unconnected=5, violations=6),
            RoundResult(round_num=1, shorts=0, unconnected=3, violations=3),
        ],
    )
    s = result.summary()
    assert "best round 1" in s
    assert "3 violations" in s
    assert "Round 0:" in s
    assert "Round 1:" in s


def test_extract_feedback_from_router_log():
    engine = ConvergenceEngine()
    drc = {
        "violations": [],
        "unconnected_items": [
            {"items": [{"description": "pad [CSI_D0P] not connected", "pos": {"x": 50.0, "y": 60.0}}]},
        ],
    }
    router_log = 'JSON_SUMMARY: {"failed_single": ["HDMICP"], "failed_multipoint": []}\n'
    feedback = engine._extract_feedback(drc, router_log, None)
    assert "HDMICP" in feedback["failed_net_weights"]
    assert "CSI_D0P" in feedback["failed_net_weights"]
    assert len(feedback["congestion_bins"]) >= 1
```

- [ ] **Step 2: Run tests**

```bash
cd scripts/kicad && python -m pytest tests/test_convergence.py -v
```

Expected: all tests pass.

- [ ] **Step 3: Commit**

```bash
git add scripts/kicad/tests/test_convergence.py
git commit -m "test: convergence engine unit tests"
```

---

### Task 4: DesignGraph Integration Bridge

**Files:**
- Modify: `scripts/kicad/convergence.py`

Add optional DesignGraph support — if the designgraph Python module is available, the engine can load the design from TOML and export to KiCad before the first round. This bridges Phase 1 (DesignGraph) with Phase 2 (convergence).

- [ ] **Step 1: Add DesignGraph loading to the engine**

Add to `ConvergenceEngine.__init__`:

```python
    def __init__(
        self,
        max_rounds: int = 5,
        lr_scale_feedback: float = 0.7,
        placer_max_iter_feedback: int = 3000,
        design_toml: str | None = None,
        constraints_toml: str | None = None,
    ):
        self.max_rounds = max_rounds
        self.lr_scale_feedback = lr_scale_feedback
        self.placer_max_iter_feedback = placer_max_iter_feedback
        self.design_toml = design_toml
        self.constraints_toml = constraints_toml
        self.rounds: list[RoundResult] = []
        self.best_violations = float("inf")
        self.best_round = -1
        self._feedback_path = Path(tempfile.mktemp(suffix=".json"))
        self._drc_path = Path(tempfile.mktemp(suffix=".json"))
        self._snapshot_dir = Path(tempfile.mkdtemp(prefix="convergence_"))
        self._design = None

        # Try loading DesignGraph if TOML path provided
        if design_toml:
            try:
                from designgraph import DesignGraph
                self._design = DesignGraph.from_toml(design_toml)
                if constraints_toml:
                    self._design.load_constraints(constraints_toml)
                print(f"  DesignGraph loaded: {self._design.component_count()} components, "
                      f"{self._design.net_count()} nets")
            except ImportError:
                print("  WARNING: designgraph module not available, using file-based pipeline")
            except Exception as e:
                print(f"  WARNING: DesignGraph load failed: {e}")
```

- [ ] **Step 2: Add DesignGraph export before first round**

Add to `solve()`, before the loop:

```python
    def solve(self) -> ConvergenceResult:
        # If DesignGraph is loaded, export initial KiCad files
        if self._design:
            pcb_path = str(HARDWARE / "kvm-carrier.kicad_pcb")
            self._design.to_kicad_pcb(pcb_path)
            print(f"  Exported DesignGraph → {pcb_path}")

        feedback: dict | None = None
        # ... rest of loop unchanged
```

- [ ] **Step 3: Update CLI to accept --design-toml flag**

Update `converge.py`:

```python
    parser.add_argument("--design-toml", type=str, default=None,
                        help="Path to kehvm.toml (uses DesignGraph for initial export)")
    parser.add_argument("--constraints-toml", type=str, default=None,
                        help="Path to constraints.toml")
```

And pass to engine:

```python
    engine = ConvergenceEngine(
        max_rounds=args.max_rounds,
        lr_scale_feedback=args.lr_scale,
        placer_max_iter_feedback=args.max_iter,
        design_toml=args.design_toml,
        constraints_toml=args.constraints_toml,
    )
```

- [ ] **Step 4: Commit**

```bash
git add scripts/kicad/convergence.py scripts/kicad/converge.py
git commit -m "feat: DesignGraph integration bridge in convergence engine"
```

---

### Task 5: Round Metrics Logging

**Files:**
- Modify: `scripts/kicad/convergence.py`

Add structured metrics logging so the live preview (Phase 4) can consume convergence state.

- [ ] **Step 1: Add metrics output**

Add to `convergence.py`:

```python
import csv
from datetime import datetime


class ConvergenceEngine:
    # ... existing code ...

    def _log_round(self, result: RoundResult) -> None:
        """Log round metrics to CSV and JSON for live preview consumption."""
        metrics_dir = ROOT / "site" / "public" / "pcb"
        metrics_dir.mkdir(parents=True, exist_ok=True)

        # Append to CSV
        csv_path = metrics_dir / "convergence_metrics.csv"
        write_header = not csv_path.exists()
        with open(csv_path, "a", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=[
                "timestamp", "round", "shorts", "unconnected", "violations",
                "failed_nets", "congestion_bins", "zone_conflicts",
            ])
            if write_header:
                writer.writeheader()
            writer.writerow({
                "timestamp": datetime.now().isoformat(),
                "round": result.round_num,
                "shorts": result.shorts,
                "unconnected": result.unconnected,
                "violations": result.violations,
                "failed_nets": len(result.feedback.get("failed_net_weights", {})),
                "congestion_bins": len(result.feedback.get("congestion_bins", [])),
                "zone_conflicts": len(result.feedback.get("zone_conflicts", [])),
            })

        # Write current state JSON (overwritten each round)
        state = {
            "current_round": result.round_num,
            "best_round": self.best_round,
            "best_violations": int(self.best_violations),
            "rounds": [
                {"round": r.round_num, "shorts": r.shorts,
                 "unconnected": r.unconnected, "violations": r.violations}
                for r in self.rounds
            ],
            "status": "running",
        }
        state_path = metrics_dir / "convergence_state.json"
        state_path.write_text(json.dumps(state, indent=2))
```

- [ ] **Step 2: Call _log_round in _run_round**

Add at the end of `_run_round`, before returning:

```python
        self._log_round(result)
        return result
```

And update solve() to write final state:

```python
        # After loop ends:
        state_path = ROOT / "site" / "public" / "pcb" / "convergence_state.json"
        if state_path.exists():
            state = json.loads(state_path.read_text())
            state["status"] = "complete"
            state_path.write_text(json.dumps(state, indent=2))
```

- [ ] **Step 3: Commit**

```bash
git add scripts/kicad/convergence.py
git commit -m "feat: convergence metrics logging (CSV + JSON for live preview)"
```

---

### Task 6: Integration Test — Dry Run

**Files:**
- Modify: `scripts/kicad/tests/test_convergence.py`

Test the engine in "dry run" mode — verify it handles the case where placement/routing/DRC executables aren't available gracefully.

- [ ] **Step 1: Add integration test**

Add to `scripts/kicad/tests/test_convergence.py`:

```python
def test_engine_handles_missing_tools():
    """Engine should not crash if mise/kicad-cli aren't available."""
    engine = ConvergenceEngine(max_rounds=1)

    # Mock the subprocess calls to avoid actually running the pipeline
    import unittest.mock as mock

    # Mock _run_placement to do nothing
    engine._run_placement = mock.MagicMock()

    # Mock _run_routing to return empty log
    engine._run_routing = mock.MagicMock(return_value="")

    # Mock _run_drc to return clean DRC
    engine._run_drc = mock.MagicMock(return_value={
        "violations": [],
        "unconnected_items": [],
    })

    result = engine.solve()
    assert result.best_round == 0
    assert result.best_violations == 0
    assert len(result.rounds) == 1
    assert result.rounds[0].shorts == 0
    assert result.rounds[0].unconnected == 0


def test_engine_stops_on_regression():
    """Engine should stop and restore best round when violations increase."""
    engine = ConvergenceEngine(max_rounds=5)

    call_count = 0
    def mock_run_round(round_num, feedback):
        nonlocal call_count
        call_count += 1
        if round_num == 0:
            return RoundResult(round_num=0, shorts=0, unconnected=10, violations=10)
        elif round_num == 1:
            return RoundResult(round_num=1, shorts=0, unconnected=5, violations=5)
        else:
            # Round 2 regresses
            return RoundResult(round_num=2, shorts=1, unconnected=8, violations=9)

    engine._run_round = mock_run_round
    engine._save_snapshot = mock.MagicMock()
    engine._restore_snapshot = mock.MagicMock()
    engine._cleanup = mock.MagicMock()

    result = engine.solve()
    assert result.best_round == 1
    assert result.best_violations == 5
    engine._restore_snapshot.assert_called_with(1)


def test_engine_stops_on_zero_violations():
    """Engine should stop immediately when violations reach zero."""
    engine = ConvergenceEngine(max_rounds=5)

    def mock_run_round(round_num, feedback):
        return RoundResult(round_num=round_num, shorts=0, unconnected=0, violations=0)

    engine._run_round = mock_run_round
    engine._save_snapshot = mock.MagicMock()
    engine._cleanup = mock.MagicMock()

    result = engine.solve()
    assert result.best_round == 0
    assert result.best_violations == 0
    assert len(result.rounds) == 1
```

- [ ] **Step 2: Run tests**

```bash
cd scripts/kicad && python -m pytest tests/test_convergence.py -v
```

- [ ] **Step 3: Commit**

```bash
git add scripts/kicad/tests/test_convergence.py
git commit -m "test: convergence engine integration tests (mock pipeline)"
```
