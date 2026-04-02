#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = []
# ///
"""ConvergenceEngine — structured placement-routing-DRC feedback loop.

Replaces the procedural iterate.py with a class-based engine that tracks
round results, manages snapshots, and produces a typed ConvergenceResult.
"""

from __future__ import annotations

import csv
import glob
import json
import os
import shutil
import subprocess
import sys
import tempfile
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parent.parent.parent
HARDWARE = ROOT / "hardware"
METRICS_DIR = ROOT / "site" / "public" / "pcb"


@dataclass
class RoundResult:
    """Result of a single convergence round."""

    round_num: int
    shorts: int
    unconnected: int
    violations: int
    feedback: dict
    pcb_path: str


@dataclass
class ConvergenceResult:
    """Aggregate result across all convergence rounds."""

    best_round: int
    best_violations: int
    rounds: list[RoundResult] = field(default_factory=list)

    def summary(self) -> str:
        lines = [
            f"=== Convergence Result ===",
            f"  Best round:      {self.best_round}",
            f"  Best violations: {self.best_violations}",
            f"  Total rounds:    {len(self.rounds)}",
            "",
        ]
        for r in self.rounds:
            lines.append(
                f"  Round {r.round_num}: "
                f"{r.shorts} shorts, {r.unconnected} unconnected, "
                f"{r.violations} total violations"
            )
        return "\n".join(lines)


class ConvergenceEngine:
    """Structured placement-routing convergence loop.

    Runs up to *max_rounds* of placement → routing → DRC, tracking the best
    result and stopping early on regression or zero violations.
    """

    def __init__(
        self,
        max_rounds: int = 5,
        lr_scale_feedback: float = 0.7,
        placer_max_iter_feedback: int = 3000,
        design_toml: str | None = None,
        constraints_toml: str | None = None,
    ) -> None:
        self.max_rounds = max_rounds
        self.lr_scale_feedback = lr_scale_feedback
        self.placer_max_iter_feedback = placer_max_iter_feedback
        self._design_toml = design_toml
        self._constraints_toml = constraints_toml

        # Temp directory for snapshots and intermediate files
        self._tmpdir = tempfile.mkdtemp(prefix="convergence_")
        self._feedback_path = os.path.join(self._tmpdir, "routing_feedback.json")
        self._drc_output = os.path.join(self._tmpdir, "drc_output.json")

        # PCB paths
        self._fanout_pcb = str(HARDWARE / "kvm-carrier-fanout.kicad_pcb")
        self._routed_pcb = str(HARDWARE / "kvm-carrier-routed.kicad_pcb")

    # ------------------------------------------------------------------
    # DesignGraph bridge
    # ------------------------------------------------------------------

    def _load_design_graph(self) -> None:
        """Load DesignGraph from TOML files and export to KiCad PCB.

        This is optional — if the designgraph module is not installed,
        the step is silently skipped.
        """
        if not self._design_toml or not self._constraints_toml:
            return

        try:
            import designgraph  # type: ignore[import-untyped]
        except ImportError:
            print("  designgraph module not available — skipping DesignGraph export")
            return

        print("  Loading DesignGraph from TOML...")
        graph = designgraph.DesignGraph.from_toml(
            self._design_toml, self._constraints_toml
        )
        graph.export_kicad_pcb(self._fanout_pcb)
        print(f"  Exported to {self._fanout_pcb}")

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def solve(self) -> ConvergenceResult:
        """Run the convergence loop and return the best result."""
        best_violations = float("inf")
        best_round = -1
        feedback: dict | None = None
        rounds: list[RoundResult] = []

        print(f"=== Convergence Engine ({self.max_rounds} max rounds) ===")
        print(f"  lr_scale={self.lr_scale_feedback}, max_iter={self.placer_max_iter_feedback}")
        print()

        # Optional: load DesignGraph before first round
        self._load_design_graph()

        try:
            for round_num in range(self.max_rounds):
                print(f"--- Round {round_num} ---")

                result = self._run_round(round_num, feedback)
                rounds.append(result)

                print(f"  Violations: {result.violations} "
                      f"({result.shorts} shorts, {result.unconnected} unconnected)")

                # Log metrics for this round
                self._log_round(result, best_round, int(best_violations)
                                if best_violations != float("inf") else result.violations,
                                rounds, "running")

                # Regression check (rounds > 0 only)
                if round_num > 0 and result.violations >= best_violations:
                    print(f"  No improvement (best was round {best_round} "
                          f"with {best_violations} violations)")
                    print(f"  Restoring round {best_round}...")
                    self._restore_snapshot(best_round)
                    break

                best_violations = result.violations
                best_round = round_num
                self._save_snapshot(round_num)

                if result.violations == 0:
                    print("  Zero violations — converged!")
                    break

                # Prepare feedback for next round
                feedback = result.feedback
                if feedback:
                    print(
                        f"  Feedback: "
                        f"{len(feedback.get('failed_net_weights', {}))} failed nets, "
                        f"{len(feedback.get('congestion_bins', []))} congestion bins, "
                        f"{len(feedback.get('zone_conflicts', []))} zone conflicts"
                    )
                print()

            # Write final "complete" state
            self._write_state(best_round, int(best_violations), rounds, "complete")

        finally:
            self._cleanup()

        print()
        print(f"=== Best result: round {best_round} with {best_violations} violations ===")

        return ConvergenceResult(
            best_round=best_round,
            best_violations=int(best_violations),
            rounds=rounds,
        )

    # ------------------------------------------------------------------
    # Round execution
    # ------------------------------------------------------------------

    def _run_round(self, round_num: int, feedback: dict | None) -> RoundResult:
        """Execute one convergence round: placement → routing → DRC → feedback."""
        if round_num == 0:
            print("  Using existing layout (no placement)")
        else:
            self._run_placement(feedback)

        router_log = self._run_routing()
        drc = self._run_drc()

        shorts = self._count_shorts(drc)
        unconnected = self._count_unconnected(drc)
        violations = shorts + unconnected

        round_feedback = self._extract_feedback(drc, router_log, feedback)

        return RoundResult(
            round_num=round_num,
            shorts=shorts,
            unconnected=unconnected,
            violations=violations,
            feedback=round_feedback,
            pcb_path=self._routed_pcb,
        )

    # ------------------------------------------------------------------
    # Pipeline steps
    # ------------------------------------------------------------------

    def _run_placement(self, feedback: dict | None) -> None:
        """Run placement via mise, injecting feedback as env vars."""
        print("  Running placement...")
        env = os.environ.copy()
        if feedback:
            # Save feedback to temp file and pass path
            sys.path.insert(0, str(Path(__file__).resolve().parent))
            import routing_feedback

            routing_feedback.save_feedback(feedback, self._feedback_path)
            env["ROUTING_FEEDBACK"] = self._feedback_path

        env["PLACER_MAX_ITER"] = str(self.placer_max_iter_feedback)
        env["PLACER_LR_SCALE"] = str(self.lr_scale_feedback)

        result = subprocess.run(
            ["mise", "run", "kicad:layout"],
            cwd=str(ROOT),
            env=env,
        )
        if result.returncode != 0:
            print(f"  WARNING: placement exited with code {result.returncode}")

    def _run_routing(self) -> str:
        """Run routing pipeline, return combined stdout+stderr."""
        print("  Running routing pipeline...")
        result = subprocess.run(
            ["mise", "run", "kicad:route:auto"],
            cwd=str(ROOT),
            capture_output=True,
            text=True,
        )
        log = (result.stdout or "") + "\n" + (result.stderr or "")
        if result.returncode != 0:
            print(f"  WARNING: routing exited with code {result.returncode}")
        return log

    def _run_drc(self) -> dict:
        """Run kicad-cli DRC, return parsed JSON."""
        print("  Running DRC...")
        subprocess.run(
            [
                "kicad-cli", "pcb", "drc",
                self._routed_pcb,
                "--format", "json",
                "--refill-zones",
                "--output", self._drc_output,
            ],
            cwd=str(ROOT),
        )
        if os.path.exists(self._drc_output):
            with open(self._drc_output) as f:
                return json.load(f)
        return {}

    # ------------------------------------------------------------------
    # DRC parsing
    # ------------------------------------------------------------------

    def _count_shorts(self, drc: dict) -> int:
        """Count shorting_items violations from DRC JSON."""
        count = 0
        for violation in drc.get("violations", []):
            if violation.get("type") == "shorting_items":
                count += 1
        return count

    def _count_unconnected(self, drc: dict) -> int:
        """Count unconnected_items from DRC JSON."""
        return len(drc.get("unconnected_items", []))

    # ------------------------------------------------------------------
    # Feedback extraction
    # ------------------------------------------------------------------

    def _extract_feedback(
        self, drc: dict, router_log: str, previous: dict | None
    ) -> dict:
        """Use routing_feedback module to extract feedback for next round."""
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        import routing_feedback

        # Parse JSON_SUMMARY lines from router log
        router_summaries = []
        for line in router_log.splitlines():
            line = line.strip()
            if line.startswith("JSON_SUMMARY: "):
                try:
                    router_summaries.append(json.loads(line[len("JSON_SUMMARY: "):]))
                except json.JSONDecodeError:
                    pass

        # Extract DRC shorts
        drc_shorts = [
            v for v in drc.get("violations", [])
            if v.get("type") == "shorting_items"
        ]

        # Previous net weights
        previous_net_weights = {}
        if previous:
            previous_net_weights = previous.get("failed_net_weights", {})

        # DRC unconnected items
        drc_unconnected = drc.get("unconnected_items", [])

        feedback = routing_feedback.extract_feedback(
            router_summaries=router_summaries,
            drc_shorts=drc_shorts,
            previous_net_weights=previous_net_weights,
            density_bin_size_mm=1.0,
            board_w_mm=120.0,
            board_h_mm=92.0,
            drc_unconnected=drc_unconnected,
        )

        # Save feedback for potential external inspection
        routing_feedback.save_feedback(feedback, self._feedback_path)
        return feedback

    # ------------------------------------------------------------------
    # Metrics logging
    # ------------------------------------------------------------------

    def _log_round(
        self,
        result: RoundResult,
        best_round: int,
        best_violations: int,
        rounds: list[RoundResult],
        status: str,
    ) -> None:
        """Append CSV row and write JSON state for a completed round."""
        METRICS_DIR.mkdir(parents=True, exist_ok=True)

        csv_path = METRICS_DIR / "convergence_metrics.csv"
        write_header = not csv_path.exists()

        fb = result.feedback or {}
        row = {
            "timestamp": datetime.now(timezone.utc).isoformat(),
            "round": result.round_num,
            "shorts": result.shorts,
            "unconnected": result.unconnected,
            "violations": result.violations,
            "failed_nets": len(fb.get("failed_net_weights", {})),
            "congestion_bins": len(fb.get("congestion_bins", [])),
            "zone_conflicts": len(fb.get("zone_conflicts", [])),
        }

        with open(csv_path, "a", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(row.keys()))
            if write_header:
                writer.writeheader()
            writer.writerow(row)

        self._write_state(best_round, best_violations, rounds, status)

    def _write_state(
        self,
        best_round: int,
        best_violations: int,
        rounds: list[RoundResult],
        status: str,
    ) -> None:
        """Write convergence_state.json with current engine state."""
        METRICS_DIR.mkdir(parents=True, exist_ok=True)

        state = {
            "current_round": rounds[-1].round_num if rounds else -1,
            "best_round": best_round,
            "best_violations": best_violations,
            "status": status,
            "rounds": [
                {
                    "round": r.round_num,
                    "shorts": r.shorts,
                    "unconnected": r.unconnected,
                    "violations": r.violations,
                }
                for r in rounds
            ],
        }

        state_path = METRICS_DIR / "convergence_state.json"
        with open(state_path, "w") as f:
            json.dump(state, f, indent=2)

    # ------------------------------------------------------------------
    # Snapshot management
    # ------------------------------------------------------------------

    def _save_snapshot(self, round_num: int) -> None:
        """Copy current PCB files to temp dir as round N snapshot."""
        for pcb in (self._fanout_pcb, self._routed_pcb):
            if os.path.exists(pcb):
                base = os.path.basename(pcb)
                name, ext = os.path.splitext(base)
                dest = os.path.join(self._tmpdir, f"{name}-round{round_num}{ext}")
                shutil.copy2(pcb, dest)

    def _restore_snapshot(self, round_num: int) -> None:
        """Restore round N snapshot back to the working PCB files."""
        for pcb in (self._fanout_pcb, self._routed_pcb):
            base = os.path.basename(pcb)
            name, ext = os.path.splitext(base)
            src = os.path.join(self._tmpdir, f"{name}-round{round_num}{ext}")
            if os.path.exists(src):
                shutil.copy2(src, pcb)

    def _cleanup(self) -> None:
        """Remove temp directory and all snapshot files."""
        if os.path.exists(self._tmpdir):
            shutil.rmtree(self._tmpdir, ignore_errors=True)
