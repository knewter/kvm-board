#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = []
# ///
"""Benchmark candidate PCB board sizes in isolated temporary workspaces."""

from __future__ import annotations

import argparse
import json
import re
import shutil
import subprocess
import sys
import time
import tomllib
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
ROOT = SCRIPT_DIR.parent.parent
sys.path.insert(0, str(SCRIPT_DIR))

from measure_board_fit import measure  # noqa: E402


def parse_size(text: str) -> tuple[float, float]:
    match = re.fullmatch(r"\s*([0-9]+(?:\.[0-9]+)?)x([0-9]+(?:\.[0-9]+)?)\s*", text)
    if not match:
        raise argparse.ArgumentTypeError(f"invalid size {text!r}; expected WIDTHxHEIGHT")
    return float(match.group(1)), float(match.group(2))


def base_dimensions(design: Path) -> tuple[float, float]:
    with design.open("rb") as f:
        board = tomllib.load(f).get("board", {})
    return float(board["width"]), float(board["height"])


def default_sizes(width: float, height: float) -> list[tuple[float, float]]:
    candidates = []
    for dw, dh in ((8, 4), (12, 6), (16, 8), (20, 10)):
        candidates.append((round(width - dw, 1), round(height - dh, 1)))
    return [(w, h) for w, h in candidates if w > 40 and h > 40]


def update_dimensions(design: Path, width: float, height: float) -> None:
    text = design.read_text()
    text, n_width = re.subn(r"(?m)^width\s*=\s*[-+0-9.eE]+", f"width = {width:.1f}", text, count=1)
    text, n_height = re.subn(r"(?m)^height\s*=\s*[-+0-9.eE]+", f"height = {height:.1f}", text, count=1)
    if n_width != 1 or n_height != 1:
        raise ValueError(f"could not update [board] width/height in {design}")
    design.write_text(text)


def design_workspace_path(base_design: Path, case_dir: Path) -> Path:
    """Map a repo design path to its copied temp-workspace path."""
    try:
        rel = base_design.relative_to(ROOT / "hardware")
    except ValueError as exc:
        raise ValueError(f"--base-design must live under {ROOT / 'hardware'}") from exc
    return case_dir / "hardware" / rel


def default_output_for_design(design: Path) -> Path:
    """Choose a generated PCB path without board-specific identifiers."""
    if design.name == "main.toml":
        return design.parent / f"{design.parent.name}.kicad_pcb"
    if design.name == "kehvm.toml" and design.parent.name == "design":
        return design.parent.parent / "kvm-carrier.kicad_pcb"
    return design.with_suffix(".kicad_pcb")


def constraints_for_design(design: Path) -> Path:
    local = design.parent / "constraints.toml"
    if local.exists():
        return local
    parent = design.parent.parent / "constraints.toml"
    if parent.exists():
        return parent
    return parent


def best_pipeline_round(summary_path: Path) -> dict:
    if not summary_path.exists():
        return {}
    data = json.loads(summary_path.read_text())
    rounds = data.get("rounds") or []
    best_round = data.get("best_round")
    selected = None
    for item in rounds:
        if item.get("round") == best_round:
            selected = item
            break
    if selected is None and rounds:
        selected = min(rounds, key=lambda item: item.get("score", float("inf")))
    if selected is None:
        selected = {}
    return {
        "best_round": best_round,
        "best_score": data.get("best_score"),
        "total_ms": data.get("total_ms"),
        "drc": selected.get("drc"),
        "routes_ok": selected.get("routes_ok"),
        "routes_failed": selected.get("routes_failed"),
        "vias": selected.get("vias"),
    }


def run_logged(cmd: list[str], log_path: Path, timeout: int, cwd: Path = ROOT) -> int:
    with log_path.open("a") as log:
        log.write(f"\n$ {' '.join(cmd)}\n")
        log.flush()
        result = subprocess.run(
            cmd,
            cwd=cwd,
            stdout=log,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=timeout,
        )
        log.write(f"\n[exit {result.returncode}]\n")
        return result.returncode


def run_drc(pcb: Path, out_json: Path, log_path: Path, timeout: int, exit_code_violations: bool = False) -> int:
    cmd = [
        "kicad-cli",
        "pcb",
        "drc",
        str(pcb),
        "--format",
        "json",
        "--refill-zones",
        "--output",
        str(out_json),
    ]
    if exit_code_violations:
        cmd.append("--exit-code-violations")
    return run_logged(cmd, log_path, timeout)


def drc_summary(path: Path) -> dict:
    if not path.exists():
        return {"violations": None, "unconnected": None, "shorts": None, "types": {}}
    data = json.loads(path.read_text())
    types: dict[str, int] = {}
    for violation in data.get("violations", []):
        kind = violation.get("type", "?")
        types[kind] = types.get(kind, 0) + 1
    return {
        "violations": sum(types.values()),
        "unconnected": len(data.get("unconnected_items", [])),
        "shorts": types.get("shorting_items", 0),
        "types": dict(sorted(types.items(), key=lambda item: (-item[1], item[0]))),
    }


def _append_category(categories: dict[str, dict], name: str, count: int, reason: str) -> None:
    if count <= 0:
        return
    entry = categories.setdefault(name, {"count": 0, "reasons": []})
    entry["count"] += count
    if reason not in entry["reasons"]:
        entry["reasons"].append(reason)


def plane_nets_from_design(design_path: Path | None) -> set[str]:
    if not design_path or not design_path.exists():
        return set()
    with design_path.open("rb") as f:
        board = tomllib.load(f).get("board", {})
    plane_nets: set[str] = set()
    for entry in board.get("stackup", []) or []:
        if not isinstance(entry, str) or ":" not in entry:
            continue
        _layer, net = entry.split(":", 1)
        net = net.strip()
        if net:
            plane_nets.add(net)
    return plane_nets


def _drc_item_nets(item: dict) -> set[str]:
    nets: set[str] = set()
    for child in item.get("items", []):
        for net in re.findall(r"\[([^\]]+)\]", child.get("description", "")):
            if net and net != "<no net>":
                nets.add(net)
    return nets


def classify_failures(
    drc: dict,
    log_path: Path,
    *,
    drc_json_path: Path | None = None,
    design_path: Path | None = None,
) -> dict:
    """Classify why a candidate failed in pipeline terms.

    The classifier is deliberately generic: it looks at DRC classes and
    structured-ish log markers emitted by the placer/router. It does not know
    board refs, net names, or coordinates.
    """
    types = drc.get("types") or {}
    categories: dict[str, dict] = {}

    if drc.get("unconnected"):
        _append_category(
            categories,
            "connectivity",
            int(drc["unconnected"]),
            "KiCad reported unconnected items",
        )

    plane_nets = plane_nets_from_design(design_path)
    if plane_nets and drc_json_path and drc_json_path.exists():
        try:
            drc_data = json.loads(drc_json_path.read_text())
        except json.JSONDecodeError:
            drc_data = {}
        plane_unconnected = 0
        plane_shorts = 0
        for item in drc_data.get("unconnected_items", []):
            if _drc_item_nets(item) & plane_nets:
                plane_unconnected += 1
        for item in drc_data.get("violations", []):
            if item.get("type") == "shorting_items" and (_drc_item_nets(item) & plane_nets):
                plane_shorts += 1
        _append_category(
            categories,
            "plane_access",
            plane_unconnected + plane_shorts,
            "plane-backed nets from the stackup still have unconnected or shorting items",
        )

    routing_conflicts = sum(
        int(types.get(kind, 0))
        for kind in ("shorting_items", "tracks_crossing", "clearance")
    )
    _append_category(
        categories,
        "detailed_routing_conflict",
        routing_conflicts,
        "copper shorts/crossings/clearance DRCs remain",
    )

    dangling = int(types.get("track_dangling", 0)) + int(types.get("via_dangling", 0))
    _append_category(
        categories,
        "dangling_geometry",
        dangling,
        "tracks or vias were emitted without validated connectivity",
    )

    via_geometry = sum(
        int(types.get(kind, 0))
        for kind in ("holes_co_located", "hole_to_hole", "hole_clearance")
    )
    _append_category(
        categories,
        "via_geometry",
        via_geometry,
        "via/hole spacing or duplicate-stack DRCs remain",
    )

    cosmetic = sum(
        int(types.get(kind, 0))
        for kind in ("silk_overlap", "silk_edge_clearance", "silk_over_copper")
    )
    _append_category(
        categories,
        "cosmetic_cleanup",
        cosmetic,
        "silkscreen/text cleanup DRCs remain",
    )

    text = routing_log_text(log_path)

    if "Legalization incomplete" in text:
        _append_category(
            categories,
            "placement_legalization",
            1,
            "placer legalized with unresolved footprint overlaps",
        )

    for match in re.finditer(r"legalize_greedy:\s+(\d+)\s+overlaps remain", text):
        _append_category(
            categories,
            "placement_legalization",
            int(match.group(1)),
            "greedy legalizer reported remaining overlaps",
        )

    diff_fallbacks = 0
    for match in re.finditer(r"Diff pairs:\s+(\d+)\s+twins accepted,\s+(\d+)\s+fell back", text):
        diff_fallbacks += int(match.group(2))
    _append_category(
        categories,
        "pair_routing_fallback",
        diff_fallbacks,
        "differential-pair router fell back to independent A*",
    )

    dense_package_failures = 0
    for match in re.finditer(r"BGA fanout pre-pass:\s+(\d+)\s+escapes emitted \(of\s+(\d+)", text):
        emitted = int(match.group(1))
        expected = int(match.group(2))
        dense_package_failures += max(0, expected - emitted)
    dense_package_failures += len(re.findall(r"BGA fanout: suppressed", text))
    _append_category(
        categories,
        "dense_package_escape",
        dense_package_failures,
        "dense package fanout did not produce durable escapes for all required pads",
    )

    power_summary_failed = 0
    for match in re.finditer(
        r"power_vias:\s+\d+\s+in-pad,\s+\d+\s+escape-then-plane,\s+\d+\s+radial \(\d+\s+stubs\),\s+(\d+)\s+failed",
        text,
    ):
        power_summary_failed += int(match.group(1))
    power_detail_failed = len(re.findall(r"power_vias: failed to place via", text))
    power_failed = power_detail_failed or power_summary_failed
    _append_category(
        categories,
        "plane_access",
        power_failed,
        "plane-backed pads could not all receive valid via access",
    )

    via_sweep_drops = 0
    for match in re.finditer(r"via-sweep\[[^\]]+\]: dropped\s+(\d+)\s+vias", text):
        via_sweep_drops += int(match.group(1))
    _append_category(
        categories,
        "via_track_conflict",
        via_sweep_drops,
        "post-route validation removed vias that collided with foreign copper",
    )

    failed_nets = 0
    for match in re.finditer(r"Failed:\s+([^\n]+)", text):
        names = [name.strip() for name in match.group(1).split(",") if name.strip()]
        failed_nets += len(names)
    _append_category(
        categories,
        "router_failed_nets",
        failed_nets,
        "router reported failed nets before DRC cleanup",
    )

    ordered = dict(sorted(categories.items(), key=lambda item: (-item[1]["count"], item[0])))
    primary = next(iter(ordered), None)
    return {"primary": primary, "categories": ordered}


def pipeline_failure_classification(reason: str) -> dict:
    return {
        "primary": "pipeline_execution",
        "categories": {
            "pipeline_execution": {
                "count": 1,
                "reasons": [reason],
            }
        },
    }


def routing_log_text(log_path: Path) -> str:
    """Read the benchmark log plus per-round router logs when present."""
    chunks: list[str] = []
    seen: set[Path] = set()

    def add(path: Path) -> None:
        resolved = path.resolve()
        if resolved in seen or not path.exists():
            return
        seen.add(resolved)
        chunks.append(path.read_text(errors="replace"))

    add(log_path)
    state_dir = log_path.parent / "state"
    if state_dir.exists():
        for path in sorted(state_dir.glob("round-*-router-*.log")):
            add(path)

    return "\n".join(chunks)


def extract_routing_metrics(log_path: Path) -> dict:
    """Extract router metrics from logs without board-specific names."""
    text = routing_log_text(log_path)
    metrics: dict[str, object] = {}

    diff_twins = 0
    diff_fallbacks = 0
    diff_coupled = 0
    for match in re.finditer(
        r"Diff pairs:\s+(\d+)\s+twins accepted,\s+(\d+)\s+fell back(?: to A\*)?(?:,\s+(\d+)\s+coupling-biased branches)?",
        text,
    ):
        diff_twins += int(match.group(1))
        diff_fallbacks += int(match.group(2))
        diff_coupled += int(match.group(3) or 0)
    if diff_twins or diff_fallbacks:
        metrics["diff_pairs"] = {
            "twins_accepted": diff_twins,
            "fallbacks": diff_fallbacks,
            "coupling_biased_branches": diff_coupled,
        }

    fanout_emitted = 0
    fanout_expected = 0
    for match in re.finditer(r"BGA fanout pre-pass:\s+(\d+)\s+escapes emitted \(of\s+(\d+)", text):
        fanout_emitted += int(match.group(1))
        fanout_expected += int(match.group(2))
    if fanout_emitted or fanout_expected:
        metrics["dense_package_escape"] = {
            "emitted": fanout_emitted,
            "expected": fanout_expected,
            "missing": max(0, fanout_expected - fanout_emitted),
        }

    power_in_pad = 0
    power_escape = 0
    power_radial = 0
    power_failed = 0
    for match in re.finditer(
        r"power_vias:\s+(\d+)\s+in-pad,\s+(\d+)\s+escape-then-plane,\s+(\d+)\s+radial \(\d+\s+stubs\),\s+(\d+)\s+failed",
        text,
    ):
        power_in_pad += int(match.group(1))
        power_escape += int(match.group(2))
        power_radial += int(match.group(3))
        power_failed += int(match.group(4))
    if power_in_pad or power_escape or power_radial or power_failed:
        metrics["plane_access"] = {
            "in_pad": power_in_pad,
            "escape_then_plane": power_escape,
            "radial": power_radial,
            "failed": power_failed,
        }

    ordering_attempts = []
    for match in re.finditer(r"ordering attempt\s+(\d+):\s+(\d+)\s+routed,\s+(\d+)\s+failed,\s+score\s+(\d+)", text):
        ordering_attempts.append(
            {
                "attempt": int(match.group(1)),
                "routed": int(match.group(2)),
                "failed": int(match.group(3)),
                "score": int(match.group(4)),
            }
        )
    if ordering_attempts:
        metrics["ordering_attempts"] = ordering_attempts

    pathfinder_passes = []
    for match in re.finditer(
        r"pathfinder pass\s+(\d+):\s+overuse_cells=(\d+)\s+drc_conflicts=(\d+)\s+routed=(\d+)\s+failed=(\d+)\s+score=(\d+)",
        text,
    ):
        pathfinder_passes.append(
            {
                "pass": int(match.group(1)),
                "overuse_cells": int(match.group(2)),
                "drc_conflicts": int(match.group(3)),
                "routed": int(match.group(4)),
                "failed": int(match.group(5)),
                "score": int(match.group(6)),
            }
        )
    if pathfinder_passes:
        best = min(pathfinder_passes, key=lambda item: item["score"])
        metrics["pathfinder"] = {
            "passes": pathfinder_passes,
            "best": best,
        }

    ripup = []
    for match in re.finditer(
        r"ripup TOTAL:\s+(\d+)\s+recovered across\s+(\d+)\s+iters,\s+(\d+)\s+still failed",
        text,
    ):
        ripup.append(
            {
                "recovered": int(match.group(1)),
                "iterations": int(match.group(2)),
                "still_failed": int(match.group(3)),
            }
        )
    if ripup:
        metrics["ripup"] = ripup

    return metrics


def finalize_candidate(
    pcb: Path,
    design: Path,
    constraints: Path,
    log_path: Path,
    timeout: int,
) -> dict:
    cleanup = ROOT / "scripts" / "kicad" / "pcb_drc_cleanup.py"
    drc_json = pcb.parent / "candidate-drc.json"
    run_logged(
        ["uv", "run", str(cleanup), str(pcb), "--design", str(design), "--constraints", str(constraints)],
        log_path,
        timeout,
    )

    summary = {}
    for pass_num in range(1, 6):
        run_drc(pcb, drc_json, log_path, timeout)
        summary = drc_summary(drc_json)
        with log_path.open("a") as log:
            log.write(
                f"finalize pass {pass_num}: "
                f"{summary['violations']} violations, {summary['unconnected']} unconnected\n"
            )
        if summary["violations"] == 0 and summary["unconnected"] == 0:
            break
        run_logged(
            [
                "uv",
                "run",
                str(cleanup),
                str(pcb),
                "--design",
                str(design),
                "--constraints",
                str(constraints),
                "--drc-json",
                str(drc_json),
            ],
            log_path,
            timeout,
        )

    exit_code = run_drc(pcb, drc_json, log_path, timeout, exit_code_violations=True)
    summary = drc_summary(drc_json)
    summary["exit_code"] = exit_code
    return summary


def copy_hardware(dest: Path) -> None:
    def ignore(_dir: str, names: list[str]) -> set[str]:
        ignored = {"exports", "fp-info-cache.json"}
        generated_suffixes = (
            "-fanout.kicad_pcb",
            "-fanout.kicad_pro",
            "-routed.kicad_pcb",
            "-routed.kicad_pro",
            ".drc.json",
            ".pad_positions.json",
            ".router_failures.json",
        )
        return {
            name
            for name in names
            if name in ignored or name.endswith("-backups") or name.endswith(generated_suffixes)
            or re.search(r"_r\d+\.(?:kicad_pcb|kicad_dru|pad_positions\.json|drc\.json)$", name)
        }

    shutil.copytree(ROOT / "hardware", dest / "hardware", ignore=ignore)


def project_stem(hw_dir: Path) -> str:
    pro_files = sorted(hw_dir.glob("*.kicad_pro"))
    base_pro_files = [
        path
        for path in pro_files
        if not path.stem.endswith(("-fanout", "-routed"))
    ]
    if base_pro_files:
        return base_pro_files[0].stem
    if pro_files:
        return pro_files[0].stem
    return "kvm-carrier"


def run_fast_loop_candidate(
    design: Path,
    pcb: Path,
    state_dir: Path,
    log_path: Path,
    args: argparse.Namespace,
) -> tuple[int, dict]:
    del pcb
    cmd = [
        "uv",
        "run",
        str(SCRIPT_DIR / "fast_loop.py"),
        str(design),
        "--rounds",
        str(args.rounds),
        "--state-dir",
        str(state_dir),
    ]
    if args.skip_route:
        cmd.append("--skip-route")
    if args.clearance is not None:
        cmd.extend(["--clearance", str(args.clearance)])
    return run_logged(cmd, log_path, args.timeout, cwd=SCRIPT_DIR), {}


def run_rust_pipeline_candidate(
    design: Path,
    pcb: Path,
    _state_dir: Path,
    log_path: Path,
    args: argparse.Namespace,
) -> tuple[int, dict]:
    pipeline_bin = args.pipeline_bin
    if not pipeline_bin.exists():
        build_exit = run_logged(
            ["cargo", "build", "--release", "-p", "pcb-pipeline", "--bin", "pipeline"],
            log_path,
            args.timeout,
        )
        if build_exit != 0:
            return build_exit, {"pipeline_build_exit": build_exit}

    summary_path = pcb.parent / "pipeline-summary.json"
    cmd = [
        str(pipeline_bin),
        str(design),
        str(pcb),
        "--rounds",
        str(args.rounds),
        "--seed",
        str(args.seed),
        "--max-iters",
        str(args.max_iters),
        "--json-out",
        str(summary_path),
        "--stage-timing",
        "--no-finalize",
    ]
    if args.area_pressure:
        cmd.extend(["--area-pressure", str(args.area_pressure)])
    exit_code = run_logged(cmd, log_path, args.timeout)
    summary = best_pipeline_round(summary_path)
    summary["summary_json"] = str(summary_path)
    return exit_code, summary


def benchmark_one(
    width: float,
    height: float,
    args: argparse.Namespace,
) -> dict:
    label = f"{width:.1f}x{height:.1f}".replace(".", "p")
    case_dir = args.work_root / label
    if case_dir.exists():
        shutil.rmtree(case_dir)
    case_dir.mkdir(parents=True)
    copy_hardware(case_dir)

    design = design_workspace_path(args.base_design, case_dir)
    constraints = constraints_for_design(design)
    pcb = default_output_for_design(design)
    state_dir = case_dir / "state"
    log_path = case_dir / "run.log"
    update_dimensions(design, width, height)

    started = time.time()
    try:
        if args.engine == "fast-loop":
            pipeline_exit, pipeline_summary = run_fast_loop_candidate(
                design, pcb, state_dir, log_path, args
            )
        else:
            pipeline_exit, pipeline_summary = run_rust_pipeline_candidate(
                design, pcb, state_dir, log_path, args
            )
    except subprocess.TimeoutExpired:
        return {
            "size": {"width": width, "height": height, "area": round(width * height, 2)},
            "status": "timeout",
            "seconds": round(time.time() - started, 1),
            "engine": args.engine,
            "failure_classification": pipeline_failure_classification(f"{args.engine} timed out"),
            "routing_metrics": extract_routing_metrics(log_path),
            "work_dir": str(case_dir),
        }

    if pipeline_exit != 0:
        return {
            "size": {"width": width, "height": height, "area": round(width * height, 2)},
            "status": "pipeline_failed",
            "seconds": round(time.time() - started, 1),
            "engine": args.engine,
            "pipeline_exit": pipeline_exit,
            "pipeline": pipeline_summary,
            "failure_classification": pipeline_failure_classification(
                f"{args.engine} exited with {pipeline_exit}"
            ),
            "routing_metrics": extract_routing_metrics(log_path),
            "work_dir": str(case_dir),
            "log": str(log_path),
        }

    drc = finalize_candidate(pcb, design, constraints, log_path, args.timeout)
    fit = measure(pcb, args.crop_margin) if pcb.exists() else None
    clean = drc.get("violations") == 0 and drc.get("unconnected") == 0
    failure_classification = (
        classify_failures(
            drc,
            log_path,
            drc_json_path=pcb.parent / "candidate-drc.json",
            design_path=design,
        )
        if not clean
        else {"primary": None, "categories": {}}
    )
    return {
        "size": {"width": width, "height": height, "area": round(width * height, 2)},
        "status": "clean" if clean else "dirty",
        "seconds": round(time.time() - started, 1),
        "engine": args.engine,
        "pipeline_exit": pipeline_exit,
        "pipeline": pipeline_summary,
        "drc": drc,
        "failure_classification": failure_classification,
        "routing_metrics": extract_routing_metrics(log_path),
        "fit": fit,
        "work_dir": str(case_dir),
        "log": str(log_path),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base-design", type=Path, default=ROOT / "hardware" / "design" / "kehvm.toml")
    parser.add_argument("--sizes", type=parse_size, nargs="*", help="Candidate sizes like 112x88 108x86")
    parser.add_argument("--rounds", type=int, default=2)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--max-iters", type=int, default=2000)
    parser.add_argument(
        "--area-pressure",
        type=float,
        default=0.0,
        help="Rust placer weight for compacting the movable component outline",
    )
    parser.add_argument("--engine", choices=("rust", "fast-loop"), default="rust")
    parser.add_argument("--pipeline-bin", type=Path, default=ROOT / "target" / "release" / "pipeline")
    parser.add_argument("--timeout", type=int, default=900)
    parser.add_argument("--work-root", type=Path, default=Path("/tmp/kvm-board-shrink"))
    parser.add_argument("--results", type=Path, default=Path("/tmp/kvm-board-shrink-results.json"))
    parser.add_argument("--crop-margin", type=float, default=2.0)
    parser.add_argument("--clearance", type=float, default=None)
    parser.add_argument("--skip-route", action="store_true", help="Placement/DRC only")
    args = parser.parse_args()

    args.base_design = args.base_design.resolve()
    args.pipeline_bin = args.pipeline_bin.resolve()
    args.work_root = args.work_root.resolve()
    args.results = args.results.resolve()
    args.work_root.mkdir(parents=True, exist_ok=True)
    args.results.parent.mkdir(parents=True, exist_ok=True)

    base_w, base_h = base_dimensions(args.base_design)
    sizes = args.sizes or default_sizes(base_w, base_h)

    results = {
        "base_design": str(args.base_design),
        "base_size": {"width": base_w, "height": base_h, "area": round(base_w * base_h, 2)},
        "rounds": args.rounds,
        "skip_route": args.skip_route,
        "area_pressure": args.area_pressure,
        "candidates": [],
    }

    for width, height in sizes:
        print(f"=== {width:.1f} x {height:.1f} mm ===", flush=True)
        candidate = benchmark_one(width, height, args)
        results["candidates"].append(candidate)
        args.results.write_text(json.dumps(results, indent=2))
        drc = candidate.get("drc", {})
        primary = (candidate.get("failure_classification") or {}).get("primary")
        primary_text = f", primary={primary}" if primary else ""
        diff_fallbacks = (
            ((candidate.get("routing_metrics") or {}).get("diff_pairs") or {}).get("fallbacks")
        )
        diff_text = f", dp_fallbacks={diff_fallbacks}" if diff_fallbacks is not None else ""
        print(
            f"{candidate['status']}: "
            f"{drc.get('violations')} DRC, {drc.get('unconnected')} unconnected, "
            f"{candidate['seconds']}s{primary_text}{diff_text}",
            flush=True,
        )

    clean = [c for c in results["candidates"] if c.get("status") == "clean"]
    if clean:
        best = min(clean, key=lambda c: c["size"]["area"])
        results["best_clean"] = best["size"]
        print(
            f"Best clean: {best['size']['width']:.1f} x {best['size']['height']:.1f} mm "
            f"({best['size']['area']:.1f} mm^2)",
            flush=True,
        )
    else:
        print("No clean candidate found.", flush=True)

    args.results.write_text(json.dumps(results, indent=2))
    print(f"Results: {args.results}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
