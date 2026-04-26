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
        )
        return {
            name
            for name in names
            if name in ignored or name.endswith("-backups") or name.endswith(generated_suffixes)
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

    design = case_dir / "hardware" / "design" / args.base_design.name
    constraints = case_dir / "hardware" / "constraints.toml"
    pcb = case_dir / "hardware" / f"{project_stem(case_dir / 'hardware')}.kicad_pcb"
    state_dir = case_dir / "state"
    log_path = case_dir / "run.log"
    update_dimensions(design, width, height)

    cmd = [
        "uv",
        "run",
        "python",
        "fast_loop.py",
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

    started = time.time()
    try:
        fast_loop_exit = run_logged(cmd, log_path, args.timeout, cwd=SCRIPT_DIR)
    except subprocess.TimeoutExpired:
        return {
            "size": {"width": width, "height": height, "area": round(width * height, 2)},
            "status": "timeout",
            "seconds": round(time.time() - started, 1),
            "work_dir": str(case_dir),
        }

    if fast_loop_exit != 0:
        return {
            "size": {"width": width, "height": height, "area": round(width * height, 2)},
            "status": "pipeline_failed",
            "seconds": round(time.time() - started, 1),
            "fast_loop_exit": fast_loop_exit,
            "work_dir": str(case_dir),
            "log": str(log_path),
        }

    drc = finalize_candidate(pcb, design, constraints, log_path, args.timeout)
    fit = measure(pcb, args.crop_margin) if pcb.exists() else None
    clean = drc.get("violations") == 0 and drc.get("unconnected") == 0
    return {
        "size": {"width": width, "height": height, "area": round(width * height, 2)},
        "status": "clean" if clean else "dirty",
        "seconds": round(time.time() - started, 1),
        "fast_loop_exit": fast_loop_exit,
        "drc": drc,
        "fit": fit,
        "work_dir": str(case_dir),
        "log": str(log_path),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base-design", type=Path, default=ROOT / "hardware" / "design" / "kehvm.toml")
    parser.add_argument("--sizes", type=parse_size, nargs="*", help="Candidate sizes like 112x88 108x86")
    parser.add_argument("--rounds", type=int, default=2)
    parser.add_argument("--timeout", type=int, default=900)
    parser.add_argument("--work-root", type=Path, default=Path("/tmp/kvm-board-shrink"))
    parser.add_argument("--results", type=Path, default=Path("/tmp/kvm-board-shrink-results.json"))
    parser.add_argument("--crop-margin", type=float, default=2.0)
    parser.add_argument("--clearance", type=float, default=None)
    parser.add_argument("--skip-route", action="store_true", help="Placement/DRC only")
    args = parser.parse_args()

    args.base_design = args.base_design.resolve()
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
        "candidates": [],
    }

    for width, height in sizes:
        print(f"=== {width:.1f} x {height:.1f} mm ===", flush=True)
        candidate = benchmark_one(width, height, args)
        results["candidates"].append(candidate)
        args.results.write_text(json.dumps(results, indent=2))
        drc = candidate.get("drc", {})
        print(
            f"{candidate['status']}: "
            f"{drc.get('violations')} DRC, {drc.get('unconnected')} unconnected, "
            f"{candidate['seconds']}s",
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
