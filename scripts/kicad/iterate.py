#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = []
# ///
"""Legacy Placement-routing iteration loop (still wired to mise via
`kicad:iterate`). Calls the V1 `kicad:route:auto` (KiCadRoutingTools grid
router) per round. The Rust `pipeline:zero` is the canonical convergence
path now — this file is kept for reproducing historical numbers.

Runs placement -> routing -> DRC -> feedback in a loop until convergence.
Keeps the best round (lowest actionable DRC violations) and restores it
if subsequent rounds regress.
"""

from __future__ import annotations

import glob
import json
import os
import shutil
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
HARDWARE = os.path.join(ROOT, "hardware")

MAX_ROUNDS = 5
FEEDBACK_PATH = "/tmp/routing_feedback.json"
DRC_OUTPUT = "/tmp/iterate_drc.json"

FANOUT_PCB = os.path.join(HARDWARE, "kvm-carrier-fanout.kicad_pcb")
ROUTED_PCB = os.path.join(HARDWARE, "kvm-carrier-routed.kicad_pcb")


def run_placement(feedback_path: str | None, is_feedback_round: bool = False) -> None:
    """Run mise run kicad:layout, optionally with ROUTING_FEEDBACK env var.

    For feedback rounds (round > 0), reduce iterations and LR so the placer
    nudges components based on congestion feedback instead of re-solving.
    """
    print("  Running placement...")
    env = os.environ.copy()
    if feedback_path and os.path.exists(feedback_path):
        env["ROUTING_FEEDBACK"] = feedback_path
    if is_feedback_round:
        env["PLACER_MAX_ITER"] = "3000"   # enough iterations to act on feedback
        env["PLACER_LR_SCALE"] = "0.7"    # 70% of normal LR — substantial moves
    result = subprocess.run(
        ["mise", "run", "kicad:layout"],
        cwd=ROOT,
        env=env,
    )
    if result.returncode != 0:
        print(f"  WARNING: placement exited with code {result.returncode}")


def run_routing() -> str:
    """Run mise run kicad:route:auto, return combined stdout+stderr."""
    print("  Running routing pipeline...")
    result = subprocess.run(
        ["mise", "run", "kicad:route:auto"],
        cwd=ROOT,
        capture_output=True,
        text=True,
    )
    log = (result.stdout or "") + "\n" + (result.stderr or "")
    if result.returncode != 0:
        print(f"  WARNING: routing exited with code {result.returncode}")
    return log


def run_drc() -> dict:
    """Run kicad-cli pcb drc, return parsed JSON."""
    print("  Running DRC...")
    subprocess.run(
        [
            "kicad-cli", "pcb", "drc",
            ROUTED_PCB,
            "--format", "json",
            "--refill-zones",
            "--output", DRC_OUTPUT,
        ],
        cwd=ROOT,
    )
    if os.path.exists(DRC_OUTPUT):
        with open(DRC_OUTPUT) as f:
            return json.load(f)
    return {}


def count_actionable_violations(drc: dict) -> int:
    """Count shorts + clearance + unconnected items from DRC JSON."""
    count = 0
    for violation in drc.get("violations", []):
        vtype = violation.get("type", "")
        if vtype in ("shorting_items", "clearance"):
            count += 1
    # Also check unconnected_items as a top-level key (kicad-cli format)
    for item in drc.get("unconnected_items", []):
        count += 1
    return count


def save_round(round_num: int) -> None:
    """Snapshot current PCBs as round N."""
    for pcb in (FANOUT_PCB, ROUTED_PCB):
        if os.path.exists(pcb):
            base, ext = os.path.splitext(pcb)
            dest = f"{base}-round{round_num}{ext}"
            shutil.copy2(pcb, dest)


def restore_round(round_num: int) -> None:
    """Restore round N snapshots back to main filenames."""
    for pcb in (FANOUT_PCB, ROUTED_PCB):
        base, ext = os.path.splitext(pcb)
        src = f"{base}-round{round_num}{ext}"
        if os.path.exists(src):
            shutil.copy2(src, pcb)


def cleanup_rounds() -> None:
    """Remove all round snapshot files."""
    for pattern in (
        os.path.join(HARDWARE, "kvm-carrier-fanout-round*.kicad_pcb"),
        os.path.join(HARDWARE, "kvm-carrier-routed-round*.kicad_pcb"),
    ):
        for f in glob.glob(pattern):
            os.remove(f)


def extract_and_save_feedback(
    drc: dict, router_log: str, previous_feedback: dict | None
) -> dict:
    """Parse router JSON summaries + DRC shorts, produce feedback for next round."""
    # Import here to keep top-level dependency-free
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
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
    if previous_feedback:
        previous_net_weights = previous_feedback.get("failed_net_weights", {})

    # Extract DRC unconnected items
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

    routing_feedback.save_feedback(feedback, FEEDBACK_PATH)
    return feedback


def main() -> None:
    best_violations = float("inf")
    best_round = -1
    feedback: dict | None = None

    print(f"=== Placement-Routing Iteration Loop (max {MAX_ROUNDS} rounds) ===")
    print()

    for round_num in range(MAX_ROUNDS):
        print(f"--- Round {round_num} ---")

        if round_num == 0:
            # Round 0: use the existing board layout as-is.
            # Don't re-run placement — the static pipeline already produced
            # a good layout. Just route + DRC to establish the baseline.
            print("  Using existing layout (no placement)")
        else:
            # Feedback rounds: re-run placement from the previous round's
            # board positions with congestion feedback applied.
            run_placement(FEEDBACK_PATH,
                          is_feedback_round=True)

        # 2. Route
        router_log = run_routing()

        # 3. DRC
        drc = run_drc()
        violations = count_actionable_violations(drc)
        print(f"  Actionable violations: {violations}")

        # 4. Convergence check
        if round_num > 0 and violations >= best_violations:
            print(f"  No improvement (best was round {best_round} with {best_violations} violations)")
            print(f"  Restoring round {best_round}...")
            restore_round(best_round)
            break

        best_violations = violations
        best_round = round_num
        save_round(round_num)

        if violations == 0:
            print("  Zero violations — converged!")
            break

        # 5. Extract feedback for next round
        feedback = extract_and_save_feedback(drc, router_log, feedback)
        print(f"  Feedback: {len(feedback.get('failed_net_weights', {}))} failed nets, "
              f"{len(feedback.get('congestion_bins', []))} congestion bins, "
              f"{len(feedback.get('zone_conflicts', []))} zone conflicts")
        print()

    print()
    print(f"=== Best result: round {best_round} with {best_violations} actionable violations ===")
    print(f"  Fanout: {FANOUT_PCB}")
    print(f"  Routed: {ROUTED_PCB}")

    # Cleanup
    cleanup_rounds()
    if os.path.exists(FEEDBACK_PATH):
        os.remove(FEEDBACK_PATH)
    if os.path.exists(DRC_OUTPUT):
        os.remove(DRC_OUTPUT)


if __name__ == "__main__":
    main()
